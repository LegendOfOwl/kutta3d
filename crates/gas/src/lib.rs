//! Live flow faster than sound around a body given by its outline: a slice through something endless, or a round body
//! along the wind. Finite volumes on square cells: piecewise linear (MUSCL), fluxes HLLC and HLL, two stages in time
//! (Heun); the body lies between the cells, its skin mirrors the flow. All of it are published methods, written anew:
//!
//! * E. F. Toro, M. Spruce, W. Speares, Restoration of the contact surface in the HLL-Riemann solver, Shock Waves 4, 1994.
//! * B. van Leer, Towards the ultimate conservative difference scheme V, Journal of Computational Physics 32, 1979.
//!
//! No friction, so no boundary layer, no real wake and no drag of a base. Measured against exact answers in
//! `tests/exact.rs`.

pub mod les;
mod outline;
mod picture;

pub use outline::{Outline, depths};
pub use picture::{Look, Picture, Shade};

use bytemuck::{Pod, Zeroable};
use std::sync::mpsc;
use wgpu::{BufferUsages, util::DeviceExt};

/// Ratio of the specific heats of air.
pub const GAMMA: f32 = 1.4;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Symmetry {
    /// Around the axis y = 0; only the upper half is calculated.
    Round,
    /// Endless across the picture, the lower half like the upper one.
    Mirrored,
    /// Endless across the picture, above and below different. y = 0 is the lower edge.
    Open,
}

/// Square cells from x = 0 and y = 0 on.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Grid {
    pub n: [u32; 2],
    pub dx: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Params {
    n: [u32; 2],
    dx: f32,
    dt: f32,
    mach: f32,
    keep: f32,
    round: f32,
    mirror: u32,
}

/// Other ways to calculate than the usual one, only to find out what it does to the picture: `tests/lines.rs` of `k3d-core`.
#[doc(hidden)]
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Method {
    /// Neighbours whose pressures differ by more than this factor get the flux HLL. 0: all of them.
    pub strong: f32,
    /// Every cell the same all over (first order) in place of a slope in it.
    pub flat: bool,
}

impl Default for Method {
    fn default() -> Self {
        Method { strong: 1.8, flat: false }
    }
}

impl Method {
    /// The usual one takes the file as it is, so that nothing here can change it.
    fn shader(self) -> String {
        let mut text = include_str!("euler.wgsl").to_string();
        let mut change = |from: &str, to: &str| {
            assert!(text.contains(from), "{from}");
            text = text.replace(from, to);
        };
        if self.strong != Method::default().strong {
            change("const STRONG = 1.8;", &format!("const STRONG = {:?};", self.strong));
        }
        if self.flat {
            change("0.5 * slope(", "0.0 * slope(");
        }
        text
    }
}

/// Density, velocity and pressure over density and speed of sound of the air ahead.
pub type Air = [f32; 4];

/// Entropy over the gas constant, less that of the air ahead, of what `Snapshot::at` gives. Only shocks add to it, and by them
/// the total pressure falls to exp(-entropy) of what it was.
pub fn entropy([density, _, _, pressure]: Air) -> f32 {
    (pressure.ln() - GAMMA * density.ln()) / (GAMMA - 1.0)
}

/// The flow at one moment, for measuring.
pub struct Snapshot {
    pub grid: Grid,
    pub mach: f32,
    pub time: f32,
    /// Row after row from below.
    pub air: Vec<Air>,
    /// To the skin in cells, negative inside.
    pub depth: std::sync::Arc<Vec<f32>>,
}

impl Snapshot {
    /// Between the cells, only from those outside the body. Pressure over that of the air ahead stands last.
    pub fn at(&self, x: f32, y: f32) -> Option<Air> {
        let [nx, ny] = self.grid.n.map(|n| n as i32);
        let (u, v) = (x / self.grid.dx - 0.5, y / self.grid.dx - 0.5);
        let (i, j) = (u.floor() as i32, v.floor() as i32);
        let (s, t) = (u - u.floor(), v - v.floor());
        let (mut sum, mut weight) = ([0.0; 4], 0.0);
        for (a, b, w) in [(0, 0, (1.0 - s) * (1.0 - t)), (1, 0, s * (1.0 - t)), (0, 1, (1.0 - s) * t), (1, 1, s * t)] {
            let (i, j) = (i + a, (j + b).max(0));
            if i < 0 || i >= nx || j >= ny {
                continue;
            }
            let k = (i + nx * j) as usize;
            if self.depth[k] < 0.0 {
                continue;
            }
            (0..4).for_each(|c| sum[c] += w * self.air[k][c]);
            weight += w;
        }
        (weight > 1e-3).then(|| {
            let [r, u, v, p] = sum.map(|s| s / weight);
            [r, u, v, p * GAMMA]
        })
    }

    /// Pressure over that of the air ahead on the skin at a point of the outline with its outward normal.
    pub fn on_skin(&self, x: f32, y: f32, normal: [f32; 2]) -> Option<f32> {
        // The cells that touch the skin are partly filled; just outside of them the pressure is that of the skin.
        let off = 1.5 * self.grid.dx;
        self.at(x + off * normal[0], y + off * normal[1]).map(|a| a[3])
    }

    pub fn is_sound(&self) -> bool {
        self.air.iter().step_by(37).flatten().all(|v| v.is_finite())
    }
}

pub struct Gas {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pub grid: Grid,
    pub symmetry: Symmetry,
    mach: f32,
    /// Lengths over the speed of sound since the start.
    pub time: f32,
    steps: u64,
    states: [wgpu::Buffer; 3],
    depths: wgpu::Buffer,
    depth: std::sync::Arc<Vec<f32>>,
    params: [wgpu::Buffer; 2],
    shocks: wgpu::ComputePipeline,
    advance: wgpu::ComputePipeline,
    /// For even and odd steps, for both stages: of the two pipelines.
    groups: [[[wgpu::BindGroup; 2]; 2]; 2],
    waiting: Option<(wgpu::Buffer, mpsc::Receiver<bool>, f32, f32)>,
}

impl Gas {
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, grid: Grid, symmetry: Symmetry, mach: f32) -> Gas {
        Gas::with(device, queue, grid, symmetry, mach, Method::default())
    }

    #[doc(hidden)]
    pub fn with(device: &wgpu::Device, queue: &wgpu::Queue, grid: Grid, symmetry: Symmetry, mach: f32, method: Method) -> Gas {
        let cells = u64::from(grid.n[0]) * u64::from(grid.n[1]);
        let buffer = |label, size, usage| device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false });
        let states = [0, 1, 2].map(|_| buffer("gas state", 16 * cells, BufferUsages::STORAGE | BufferUsages::COPY_SRC | BufferUsages::COPY_DST));
        let depths = buffer("gas depth", 4 * cells, BufferUsages::STORAGE | BufferUsages::COPY_DST);
        let strong = buffer("gas shocks", 4 * cells, BufferUsages::STORAGE);
        let params = [0, 1].map(|_| buffer("gas params", size_of::<Params>() as u64, BufferUsages::UNIFORM | BufferUsages::COPY_DST));
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("euler.wgsl"),
            source: wgpu::ShaderSource::Wgsl(method.shader().into()),
        });
        let pipeline = |entry| {
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(entry),
                layout: None,
                module: &module,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                cache: None,
            })
        };
        let (shocks, advance) = (pipeline("find_shocks"), pipeline("advance"));
        let group = |pipeline: &wgpu::ComputePipeline, buffers: &[(u32, &wgpu::Buffer)]| {
            let entries: Vec<_> = buffers.iter().map(|(binding, b)| wgpu::BindGroupEntry { binding: *binding, resource: b.as_entire_binding() }).collect();
            device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("gas"), layout: &pipeline.get_bind_group_layout(0), entries: &entries })
        };
        // First stage from the start into the middle, second one from there to the end, which is the next start.
        let stage = |k: usize, start: usize, src: usize, dst: usize| {
            let common = [(0, &params[k]), (1, &depths), (2, &states[src]), (3, &strong)];
            let all: Vec<_> = common.into_iter().chain([(4, &states[start]), (5, &states[dst])]).collect();
            [group(&shocks, &common), group(&advance, &all)]
        };
        let groups = [(0, 2), (2, 0)].map(|(a, b)| [stage(0, a, a, 1), stage(1, a, 1, b)]);
        let mut gas = Gas {
            device: device.clone(),
            queue: queue.clone(),
            grid,
            symmetry,
            mach,
            time: 0.0,
            steps: 0,
            states,
            depths,
            depth: std::sync::Arc::new(vec![1e3; cells as usize]),
            params,
            shocks,
            advance,
            groups,
            waiting: None,
        };
        gas.queue.write_buffer(&gas.depths, 0, bytemuck::cast_slice(&gas.depth));
        gas.set_mach(mach);
        gas.restart();
        gas
    }

    pub fn mach(&self) -> f32 {
        self.mach
    }

    /// Air can go no faster than this after any expansion, its own sound included.
    fn step_time(&self) -> f32 {
        0.42 * self.grid.dx / (6.0 * (1.0 + 0.2 * self.mach * self.mach)).sqrt()
    }

    /// The wind changes from its side on; the flow goes on from what it is.
    pub fn set_mach(&mut self, mach: f32) {
        self.mach = mach;
        for (keep, buffer) in [0.0, 0.5].into_iter().zip(&self.params) {
            let params = Params {
                n: self.grid.n,
                dx: self.grid.dx,
                dt: self.step_time(),
                mach,
                keep,
                round: f32::from(self.symmetry == Symmetry::Round),
                mirror: u32::from(self.symmetry != Symmetry::Open),
            };
            self.queue.write_buffer(buffer, 0, bytemuck::bytes_of(&params));
        }
    }

    /// Another body. The flow goes on around it.
    pub fn set_body(&mut self, depth: Vec<f32>) {
        assert_eq!(depth.len(), self.depth.len());
        self.queue.write_buffer(&self.depths, 0, bytemuck::cast_slice(&depth));
        self.depth = std::sync::Arc::new(depth);
    }

    /// Wind everywhere, as if the body had just appeared.
    pub fn restart(&mut self) {
        let wind = [1.0f32, self.mach, 0.0, 1.0 / GAMMA / (GAMMA - 1.0) + 0.5 * self.mach * self.mach];
        let all = vec![wind; self.depth.len()];
        self.states.iter().for_each(|b| self.queue.write_buffer(b, 0, bytemuck::cast_slice(&all)));
        (self.time, self.steps) = (0.0, 0);
    }

    pub fn run(&mut self, encoder: &mut wgpu::CommandEncoder, steps: u32) {
        let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some("gas"), timestamp_writes: None });
        let [x, y] = self.grid.n.map(|n| n.div_ceil(8));
        for _ in 0..steps {
            for [shocks, advance] in &self.groups[(self.steps % 2) as usize] {
                for (pipeline, group) in [(&self.shocks, shocks), (&self.advance, advance)] {
                    pass.set_pipeline(pipeline);
                    pass.set_bind_group(0, group, &[]);
                    pass.dispatch_workgroups(x, y, 1);
                }
            }
            self.steps += 1;
            self.time += self.step_time();
        }
    }

    /// Steps until the slowest wave, which struggles against the wind, has crossed the picture this many times.
    pub fn steps_for(&self, crossings: f32) -> u32 {
        (crossings * self.grid.n[0] as f32 * self.grid.dx / (self.mach - 1.0).max(0.2) / self.step_time()).ceil() as u32
    }

    /// Holds the present state, for drawing, and the distances from the skin.
    pub fn buffers(&self) -> [&wgpu::Buffer; 2] {
        [&self.states[if self.steps.is_multiple_of(2) { 0 } else { 2 }], &self.depths]
    }

    /// Ask for a copy of the present state, unless one is on its way.
    pub fn ask(&mut self) {
        if self.waiting.is_some() {
            return;
        }
        let [state, _] = self.buffers();
        let copy = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("gas copy"),
            size: state.size(),
            usage: BufferUsages::MAP_READ | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut encoder = self.device.create_command_encoder(&Default::default());
        encoder.copy_buffer_to_buffer(state, 0, &copy, 0, state.size());
        self.queue.submit([encoder.finish()]);
        let (tell, heard) = mpsc::channel();
        copy.slice(..).map_async(wgpu::MapMode::Read, move |r| {
            let _ = tell.send(r.is_ok());
        });
        self.waiting = Some((copy, heard, self.time, self.mach));
    }

    /// The copy, once it is there. Something has to poll the device.
    pub fn take(&mut self) -> Option<Snapshot> {
        let (_, heard, ..) = self.waiting.as_ref()?;
        let answer = heard.try_recv();
        if matches!(answer, Err(mpsc::TryRecvError::Empty)) {
            return None;
        }
        let (copy, _, time, mach) = self.waiting.take()?;
        if answer != Ok(true) {
            return None;
        }
        let bytes = copy.slice(..).get_mapped_range().ok()?;
        let primitive = |u: &[f32; 4]| {
            let [r, a, b, e] = *u;
            let (u, v) = (a / r, b / r);
            [r, u, v, (GAMMA - 1.0) * (e - 0.5 * r * (u * u + v * v))]
        };
        let air = bytemuck::cast_slice::<u8, [f32; 4]>(&bytes).iter().map(primitive).collect();
        Some(Snapshot { grid: self.grid, mach, time, air, depth: self.depth.clone() })
    }

    /// Run and wait, for tests and pictures without a window. In portions that no driver minds.
    pub fn settle(&mut self, crossings: f32) -> Snapshot {
        let mut left = self.steps_for(crossings);
        while left > 0 {
            let now = left.min(20);
            let mut encoder = self.device.create_command_encoder(&Default::default());
            self.run(&mut encoder, now);
            self.queue.submit([encoder.finish()]);
            let _ = self.device.poll(wgpu::PollType::wait_indefinitely());
            left -= now;
        }
        self.ask();
        let _ = self.device.poll(wgpu::PollType::wait_indefinitely());
        self.take().expect("the copy of the flow")
    }
}

/// A buffer with these contents, for those who draw the flow.
pub fn uniform<T: Pod>(device: &wgpu::Device, value: &T) -> wgpu::Buffer {
    device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some("gas uniform"),
        contents: bytemuck::bytes_of(value),
        usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
    })
}
