//! The flow on even cells in textures of the card, for whoever draws or records it.

use super::Les;
use wgpu::*;

/// Even cells among those of a solver. Lengths in its own.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Even {
    pub n: [u32; 3],
    /// Centre of the first cell, and the width of all.
    pub origin: [f64; 3],
    pub dx: f64,
}

impl Even {
    fn texture(&self, device: &Device, label: &str) -> TextureView {
        let size = Extent3d { width: self.n[0], height: self.n[1], depth_or_array_layers: self.n[2] };
        let usage = TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING;
        let format = TextureFormat::Rgba16Float;
        let all = TextureDescriptor { label: Some(label), size, mip_level_count: 1, sample_count: 1, dimension: TextureDimension::D3, format, usage, view_formats: &[] };
        device.create_texture(&all).create_view(&Default::default())
    }
}

/// A program over even cells that reads the flow.
struct Pass {
    pipeline: ComputePipeline,
    group: BindGroup,
    n: [u32; 3],
}

impl Pass {
    /// `turn`: one over the width of a cell, times the length that rotation is told over. `more`: what this entry point uses besides.
    fn new(les: &Les, even: &Even, entry: &str, turn: f64, mach: f64, more: &[(u32, BindingResource)]) -> Pass {
        let (device, queue) = (&les.card.device, &les.card.queue);
        let filled = |label, bytes: &[u8], usage| {
            let b = device.create_buffer(&BufferDescriptor { label: Some(label), size: bytes.len() as u64, usage: usage | BufferUsages::COPY_DST, mapped_at_creation: false });
            queue.write_buffer(&b, 0, bytes);
            b
        };
        let places: Vec<[u32; 2]> = (0..3)
            .flat_map(|a| {
                let axis = &les.space.axes[a];
                (0..even.n[a]).map(move |i| axis.between(even.origin[a] + even.dx * f64::from(i))).map(|(low, share)| [low as u32, (share as f32).to_bits()])
            })
            .collect();
        let places = filled("les places", bytemuck::cast_slice(&places), BufferUsages::STORAGE);
        let ([nx, ny, nz], [cx, cy, cz]) = (even.n, les.space.n().map(|n| n as u32));
        let grid = [nx, ny, nz, (mach as f32).to_bits(), cx, cy, cz, (turn as f32).to_bits()];
        let grid = filled("les grid", bytemuck::cast_slice(&grid), BufferUsages::UNIFORM);
        let module = device.create_shader_module(ShaderModuleDescriptor { label: Some("les sample"), source: ShaderSource::Wgsl(include_str!("shaders/sample.wgsl").into()) });
        let options = Default::default();
        let pipeline = device.create_compute_pipeline(&ComputePipelineDescriptor { label: Some(entry), layout: None, module: &module, entry_point: Some(entry), compilation_options: options, cache: None });
        let flow = [(0, &grid), (1, &les.card.states[0]), (2, &les.card.kind), (3, &places)].map(|(k, b)| (k, b.as_entire_binding()));
        // What only reads another texture needs no solver.
        let used = if entry == "soften" { &flow[..1] } else { &flow[..] };
        let entries: Vec<_> = used.iter().chain(more).map(|(binding, resource)| BindGroupEntry { binding: *binding, resource: resource.clone() }).collect();
        let group = device.create_bind_group(&BindGroupDescriptor { label: Some(entry), layout: &pipeline.get_bind_group_layout(0), entries: &entries });
        Pass { pipeline, group, n: even.n }
    }

    fn run(&self, encoder: &mut CommandEncoder) {
        let mut pass = encoder.begin_compute_pass(&Default::default());
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(0, &self.group, &[]);
        pass.dispatch_workgroups(self.n[0].div_ceil(8), self.n[1].div_ceil(8), self.n[2].div_ceil(4));
    }
}

/// The flow as it is between two calls of `Les::advance`.
pub struct Sampler {
    /// rgba16float: velocity over that of the wind, pressure coefficient. Others may write into it.
    pub field: TextureView,
    /// rgba16float: rotation over the wind per `unit`, and which air has lost pressure for good, 0 to 1: the wake.
    pub rotation: TextureView,
    passes: [Pass; 2],
}

impl Sampler {
    /// `geo`: a word per even cell, x first, with the distance to the body in cells as half a float in its low half.
    pub fn new(les: &Les, even: &Even, mach: f64, unit: f64, geo: &Buffer) -> Sampler {
        let [field, rotation] = ["les field", "les rotation"].map(|l| even.texture(&les.card.device, l));
        let view = |v| BindingResource::TextureView(v);
        let walls = (4, geo.as_entire_binding());
        let passes = [
            Pass::new(les, even, "sample_field", 0.0, mach, &[walls.clone(), (5, view(&field))]),
            Pass::new(les, even, "sample_rotation", unit / even.dx, mach, &[walls, (6, view(&field)), (7, view(&rotation))]),
        ];
        Sampler { field, rotation, passes }
    }

    pub fn take(&self, encoder: &mut CommandEncoder, rotation: bool) {
        self.passes[..1 + usize::from(rotation)].iter().for_each(|p| p.run(encoder));
    }
}

/// Where the air is squeezed at once, usually on fewer and wider cells that reach farther than those of `Sampler`.
pub struct Shocks {
    /// rgba16float: how strong a shock is, 0 to 1, in the first channel.
    pub strength: TextureView,
    passes: [Pass; 2],
}

impl Shocks {
    pub fn new(les: &Les, even: &Even, mach: f64) -> Shocks {
        let [raw, strength] = ["les shocks as they are", "les shocks"].map(|l| even.texture(&les.card.device, l));
        let view = |v| BindingResource::TextureView(v);
        let passes = [
            Pass::new(les, even, "sample_shocks", 0.0, mach, &[(7, view(&raw))]),
            Pass::new(les, even, "soften", 0.0, mach, &[(6, view(&raw)), (7, view(&strength))]),
        ];
        Shocks { strength, passes }
    }

    pub fn take(&self, encoder: &mut CommandEncoder) {
        self.passes.iter().for_each(|p| p.run(encoder));
    }
}
