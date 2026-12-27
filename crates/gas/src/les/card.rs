//! The solver's memory and programs on the graphics card.

use super::{
    Order, SUMS, Scheme, Space, Wind,
    body::Body,
    setup,
    setup::Air,
    space::{SOLID, WALL, Wall},
};
use bytemuck::{Pod, Zeroable};
use rayon::prelude::*;
use wgpu::BufferUsages;

/// The parts of one program: every entry point sees all of them, as in `k3d-render` the common one.
const SHADER: &str = concat!(
    include_str!("shaders/state.wgsl"),
    include_str!("shaders/flux.wgsl"),
    include_str!("shaders/shocks.wgsl"),
    include_str!("shaders/step.wgsl"),
    include_str!("shaders/body.wgsl"),
    include_str!("shaders/noise.wgsl"),
    include_str!("shaders/means.wgsl"),
    include_str!("shaders/budget.wgsl"),
);

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Params {
    pub n: [u32; 3],
    pub dt: f32,
    pub wind: [f32; 3],
    pub keep: f32,
    pub strong: f32,
    pub jump: f32,
    pub noise: f32,
    pub walls: u32,
    pub before: f32,
    pub apart: f32,
    pub axis: [f32; 2],
    pub viscosity: f32,
    /// To a multiple of 16 bytes.
    pub unused: [f32; 3],
}

pub struct Pass {
    pipeline: wgpu::ComputePipeline,
    group: wgpu::BindGroup,
    size: [u32; 3],
}

impl Pass {
    pub fn run(&self, pass: &mut wgpu::ComputePass) {
        if self.size[0] > 0 {
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &self.group, &[]);
            pass.dispatch_workgroups(self.size[0], self.size[1], self.size[2]);
        }
    }
}

pub struct Card {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    /// One per stage in time.
    pub uniforms: Vec<wgpu::Buffer>,
    /// The first holds the flow between the steps.
    pub states: Vec<wgpu::Buffer>,
    pub sense: wgpu::Buffer,
    pub kind: wgpu::Buffer,
    pub tally: wgpu::Buffer,
    pub clock: wgpu::Buffer,
    pub total: wgpu::Buffer,
    pub before: Vec<Pass>,
    pub stages: Vec<Vec<Pass>>,
    pub hurry: Pass,
    pub add_up: Pass,
    /// Uses the memory of the sums.
    pub gauge: Pass,
    pub press: Pass,
    pub pushed: wgpu::Buffer,
    /// Bytes.
    pub memory: u64,
    /// Walls between two free cells.
    pub thin: usize,
    pub walls: Vec<Wall>,
}

impl Card {
    /// With the first parameters, whose step in time is still missing.
    pub fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        space: &Space,
        scheme: &Scheme,
        wind: &Wind,
        body: &dyn Body,
        start: &(dyn Fn([f64; 3]) -> Air + Sync),
    ) -> Result<(Card, Params), String> {
        let n = space.n();
        let cells = space.cells() as u64;
        let limits = device.limits();
        // The budget needs two numbers per cell of it, the state of the flow five.
        let sums = 4 * cells * if scheme.means { SUMS as u64 } else { 2 };
        let largest = sums.max(20 * cells);
        if largest > limits.max_storage_buffer_binding_size.min(limits.max_buffer_size) {
            return Err(format!("{cells} cells need a buffer of {largest} bytes, more than this card allows"));
        }
        let memory = std::cell::Cell::new(0);
        let buffer = |label, size: u64| {
            memory.set(memory.get() + size);
            let usage = BufferUsages::STORAGE | BufferUsages::COPY_SRC | BufferUsages::COPY_DST;
            device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false })
        };
        let filled = |label, bytes: &[u8]| {
            let b = buffer(label, bytes.len() as u64);
            queue.write_buffer(&b, 0, bytes);
            b
        };
        let states: Vec<_> = (0..scheme.stages).map(|_| buffer("les state", 20 * cells)).collect();
        let sense = buffer("les sense", 4 * cells);
        let total = buffer("les sums", sums);
        let tally = buffer("les tally", 16);
        let clock = buffer("les clock", 4);
        let inflow = buffer("les inflow", 48 * (n[1] * n[2]) as u64);
        let cut = space.cut(body);
        let kind = filled("les kind", bytemuck::cast_slice(&cut.kind));
        let walls = cut.mirror.len() / WALL;
        let mirror = filled("les mirror", bytemuck::cast_slice(if walls > 0 { &cut.mirror } else { &[0; WALL] }));
        let behind = buffer("les behind", 52 * walls.max(1) as u64);
        let pushed = buffer("les pushed", 16 * walls.max(1) as u64);
        let reach = if scheme.order == Order::Third { 1 } else { 2 };
        let rows: Vec<_> = space.axes.iter().flat_map(|a| a.rows(reach)).collect();
        let rows = filled("les rows", bytemuck::cast_slice(&rows));
        let profile = filled("les profile", bytemuck::cast_slice(&setup::oncoming(space, wind, body)?));
        let waves = filled("les waves", bytemuck::cast_slice(&setup::waves(wind)));
        // A slice at a time: the memory of the computer is smaller than one may think.
        for x in 0..n[0] {
            let one = n[1] * n[2];
            let slice: Vec<[f32; 5]> = (x * one..(x + 1) * one)
                .into_par_iter()
                .map(|i| setup::conserved(if cut.kind[i] == SOLID { setup::calm([0.0; 3]) } else { start(space.centre(space.cell(i))) }))
                .collect();
            states.iter().for_each(|b| queue.write_buffer(b, (20 * x * one) as u64, bytemuck::cast_slice(&slice)));
            queue.submit([]);
        }

        let [vx, vy, vz] = wind.velocity.map(|v| v as f32);
        let params = Params {
            n: n.map(|v| v as u32),
            dt: 0.0,
            wind: [vx, vy, vz],
            keep: 0.0,
            strong: scheme.strong,
            jump: scheme.jump,
            noise: wind.layer.map_or(0.0, |l| l.noise),
            walls: walls as u32,
            before: (space.axes[0].0[0] - 0.5 * space.axes[0].width(0)) as f32,
            apart: space.axes[0].width(0) as f32,
            axis: [0.0; 2],
            viscosity: wind.viscosity as f32,
            unused: [0.0; 3],
        };
        let uniform = || {
            let usage = BufferUsages::UNIFORM | BufferUsages::COPY_DST;
            device.create_buffer(&wgpu::BufferDescriptor { label: Some("les params"), size: size_of::<Params>() as u64, usage, mapped_at_creation: false })
        };
        let uniforms: Vec<_> = (0..scheme.stages).map(|_| uniform()).collect();

        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("les"), source: wgpu::ShaderSource::Wgsl(SHADER.into()) });
        let constants = [
            ("WRAP", f64::from(u8::from(wind.wrap))),
            ("LIMITED", f64::from(u8::from(scheme.order == Order::Limited))),
            ("LOW", f64::from(u8::from(scheme.low))),
            ("SENSOR", scheme.sensor as u8 as f64),
        ];
        let pass = |entry: &str, used: &[(u32, &wgpu::Buffer)], size: [usize; 3]| {
            let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(entry),
                layout: None,
                module: &module,
                entry_point: Some(entry),
                compilation_options: wgpu::PipelineCompilationOptions { constants: &constants, ..Default::default() },
                cache: None,
            });
            let entries: Vec<_> = used.iter().map(|(binding, b)| wgpu::BindGroupEntry { binding: *binding, resource: b.as_entire_binding() }).collect();
            let group = device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some(entry), layout: &pipeline.get_bind_group_layout(0), entries: &entries });
            Pass { pipeline, group, size: size.map(|v| v as u32) }
        };
        let blocks = [n[1].div_ceil(8), n[2].div_ceil(4), n[0].div_ceil(4)];
        let before = vec![
            pass("tick", &[(0, &uniforms[0]), (10, &clock)], [1; 3]),
            pass("blow", &[(0, &uniforms[0]), (5, &rows), (6, &inflow), (8, &profile), (9, &waves), (10, &clock)], [n[1].div_ceil(8), n[2].div_ceil(8), 1]),
        ];
        // With two stages the second one writes over the start of the step, of which every cell reads only its own; the middle one
        // of three finds a copy of the start where it writes.
        let ways: &[[usize; 2]] = if scheme.stages == 2 { &[[0, 1], [1, 0]] } else { &[[0, 1], [1, 2], [2, 0]] };
        let stages = ways
            .iter()
            .zip(&uniforms)
            .map(|([from, to], u)| {
                let common = [(0, u), (1, &states[*from]), (3, &sense), (4, &kind), (5, &rows), (6, &inflow), (13, &behind)];
                let all: Vec<_> = common.into_iter().chain([(2, &states[*to]), (7, &tally)]).collect();
                vec![
                    pass("fold", &[(0, u), (1, &states[*from]), (11, &mirror), (13, &behind)], [walls.div_ceil(64), 1, 1]),
                    pass("find_shocks", &common, blocks),
                    pass("advance", &all, blocks),
                ]
            })
            .collect();
        let hurry = pass("hurry", &[(0, &uniforms[0]), (1, &states[0]), (4, &kind), (5, &rows), (7, &tally)], blocks);
        let add_up = pass("add_up", &[(0, &uniforms[0]), (1, &states[0]), (5, &rows), (12, &total)], blocks);
        let gauge = pass(
            "gauge",
            &[(0, &uniforms[0]), (1, &states[0]), (3, &sense), (4, &kind), (5, &rows), (6, &inflow), (7, &tally), (12, &total), (13, &behind)],
            blocks,
        );
        let press = pass(
            "press",
            &[(0, &uniforms[0]), (1, &states[0]), (4, &kind), (5, &rows), (14, &pushed)],
            blocks,
        );
        let card = Card {
            device: device.clone(),
            queue: queue.clone(),
            uniforms,
            states,
            sense,
            kind,
            tally,
            clock,
            total,
            before,
            stages,
            hurry,
            add_up,
            gauge,
            memory: memory.get(),
            thin: cut.thin,
            walls: cut.walls,
            pushed,
            press,
        };
        Ok((card, params))
    }
}
