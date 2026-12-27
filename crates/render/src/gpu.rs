//! What the layers are built from: bind group layouts, the making of pipelines, render targets, vertex buffers.
//! Nothing here depends on the scene.

use crate::{air, bodies, drops, dye, mean, oil, overlay, post, shocks, smoke, studio, tape, tape_cloud, vortices};
use std::sync::Arc;
use wgpu::*;

pub const HDR: TextureFormat = TextureFormat::Rgba16Float;
pub const DEPTH: TextureFormat = TextureFormat::Depth32Float;
pub const TAU: TextureFormat = TextureFormat::R16Float;
pub const HIT: TextureFormat = TextureFormat::Rg32Float;
/// What egui samples: gamma-encoded values in a plain Unorm texture.
pub const OUT: TextureFormat = TextureFormat::Rgba8Unorm;
pub const MSAA: u32 = 4;
pub const BLOOM_LEVELS: usize = 5;

const ALL: ShaderStages = ShaderStages::VERTEX_FRAGMENT.union(ShaderStages::COMPUTE);

pub fn tex(dim: TextureViewDimension, filterable: bool) -> BindingType {
    BindingType::Texture {
        sample_type: TextureSampleType::Float { filterable },
        view_dimension: dim,
        multisampled: false,
    }
}

pub fn buf(ty: BufferBindingType) -> BindingType {
    BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None }
}

fn layout(dev: &Device, label: &str, vis: ShaderStages, types: &[(u32, BindingType)]) -> BindGroupLayout {
    let entries: Vec<_> = types
        .iter()
        .map(|&(binding, ty)| BindGroupLayoutEntry { binding, visibility: vis, ty, count: None })
        .collect();
    dev.create_bind_group_layout(&BindGroupLayoutDescriptor { label: Some(label), entries: &entries })
}

pub fn group(dev: &Device, l: &BindGroupLayout, res: &[(u32, BindingResource)]) -> BindGroup {
    let entries: Vec<_> = res.iter().map(|(b, r)| BindGroupEntry { binding: *b, resource: r.clone() }).collect();
    dev.create_bind_group(&BindGroupDescriptor { label: None, layout: l, entries: &entries })
}

/// One value of the flow per cell.
pub fn volume_texture(dev: &Device, label: &str, n: [u32; 3], usage: TextureUsages) -> TextureView {
    dev.create_texture(&TextureDescriptor {
        label: Some(label),
        size: Extent3d { width: n[0], height: n[1], depth_or_array_layers: n[2] },
        mip_level_count: 1,
        sample_count: 1,
        dimension: TextureDimension::D3,
        format: TextureFormat::Rgba16Float,
        usage,
        view_formats: &[],
    })
    .create_view(&Default::default())
}

/// One invocation per cell, in groups of 8 x 8 x 4.
pub fn over_cells(p: &mut ComputePass, n: [u32; 3]) {
    p.dispatch_workgroups(n[0].div_ceil(8), n[1].div_ceil(8), n[2].div_ceil(4));
}

/// A target of its own that starts out transparent.
pub fn cleared(view: &TextureView) -> Option<RenderPassColorAttachment<'_>> {
    let ops = Operations { load: LoadOp::Clear(Color::TRANSPARENT), store: StoreOp::Store };
    Some(RenderPassColorAttachment { view, depth_slice: None, resolve_target: None, ops })
}

/// The graphics card with what all renderers on it share.
#[derive(Clone)]
pub struct Card {
    pub dev: Device,
    pub queue: Queue,
    pub l: Arc<Layouts>,
    pub p: Arc<Pipes>,
}

impl Card {
    pub fn new(dev: &Device, queue: &Queue) -> Card {
        let l = layouts(dev);
        let p = pipes(&Maker::new(dev, &l));
        Card { dev: dev.clone(), queue: queue.clone(), l: Arc::new(l), p: Arc::new(p) }
    }
}

/// A vertex buffer refilled every frame.
pub struct Dynamic {
    pub buf: Buffer,
    label: &'static str,
}

impl Dynamic {
    pub fn new(dev: &Device, label: &'static str, size: u64) -> Self {
        let usage = BufferUsages::VERTEX | BufferUsages::COPY_DST;
        Dynamic { buf: dev.create_buffer(&BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false }), label }
    }

    pub fn fill<T: bytemuck::Pod>(&mut self, card: &Card, data: &[T]) -> u32 {
        let bytes: &[u8] = bytemuck::cast_slice(data);
        if bytes.len() as u64 > self.buf.size() {
            *self = Dynamic::new(&card.dev, self.label, (bytes.len() as u64).next_power_of_two());
        }
        if !bytes.is_empty() {
            card.queue.write_buffer(&self.buf, 0, bytes);
        }
        data.len() as u32
    }
}

pub struct Layouts {
    pub globals: BindGroupLayout,
    pub parts: BindGroupLayout,
    pub nodes_rw: BindGroupLayout,
    pub smoke: BindGroupLayout,
    pub tape_take: BindGroupLayout,
    pub tape_play: BindGroupLayout,
    pub cloud_take: BindGroupLayout,
    pub cloud_fill: BindGroupLayout,
    pub cloud_play: BindGroupLayout,
    pub shocks: BindGroupLayout,
    pub stream: BindGroupLayout,
    pub lines_rw: BindGroupLayout,
    pub mean_w: BindGroupLayout,
    pub show_w: BindGroupLayout,
    pub peak_w: BindGroupLayout,
    pub light_w: BindGroupLayout,
    pub cloud_w: BindGroupLayout,
    pub dye_rw: BindGroupLayout,
    pub drops_rw: BindGroupLayout,
    pub dye: BindGroupLayout,
    pub dye_over: BindGroupLayout,
    pub volume: BindGroupLayout,
    pub composite: BindGroupLayout,
    pub post: BindGroupLayout,
    pub last: BindGroupLayout,
}

/// Every layer makes its own.
pub struct Pipes {
    pub air: air::Pipes,
    pub bodies: bodies::Pipes,
    pub drops: drops::Pipes,
    pub dye: dye::Pipes,
    pub mean: mean::Pipes,
    pub oil: oil::Pipes,
    pub overlay: overlay::Pipes,
    pub post: post::Pipes,
    pub shocks: shocks::Pipes,
    pub smoke: smoke::Pipes,
    pub studio: studio::Pipes,
    pub tape: tape::Pipes,
    pub tape_cloud: tape_cloud::Pipes,
    pub vortices: vortices::Pipes,
}

/// Premultiplied "over"; opaque output passes through it unchanged.
pub const OVER: BlendState = BlendState::PREMULTIPLIED_ALPHA_BLENDING;
pub const ADD: BlendState = BlendState {
    color: BlendComponent { src_factor: BlendFactor::One, dst_factor: BlendFactor::One, operation: BlendOperation::Add },
    alpha: BlendComponent::REPLACE,
};

/// Sums in every channel, whatever the order.
pub const SUM: BlendState = BlendState { color: ADD.color, alpha: ADD.color };

/// A pipeline that draws.
#[derive(Clone)]
pub struct Draw<'a> {
    pub label: &'a str,
    /// Name in `sources`.
    pub shader: &'a str,
    pub vs: &'a str,
    pub fs: &'a str,
    /// Besides the globals.
    pub group: Option<&'a BindGroupLayout>,
    pub vertex: Option<VertexBufferLayout<'a>>,
    pub strip: bool,
    pub targets: &'a [(TextureFormat, Option<BlendState>)],
    /// Depth compare and write; `None` for passes without a depth buffer.
    pub depth: Option<(CompareFunction, bool)>,
    pub samples: u32,
}

impl<'a> Draw<'a> {
    /// Something translucent in the main multisampled passes, four corners per instance.
    pub fn in_scene(label: &'a str, vs: &'a str, fs: &'a str, depth: (CompareFunction, bool)) -> Self {
        let targets = &[(HDR, Some(OVER))];
        Draw { label, shader: "scene", vs, fs, group: None, vertex: None, strip: true, targets, depth: Some(depth), samples: MSAA }
    }

    /// One triangle over a whole target of its own.
    pub fn full(label: &'a str, shader: &'a str, fs: &'a str, group: &'a BindGroupLayout, targets: &'a [(TextureFormat, Option<BlendState>)]) -> Self {
        Draw { label, shader, vs: "vs_full", fs, group: Some(group), vertex: None, strip: false, targets, depth: None, samples: 1 }
    }
}

/// What the layers make their pipelines with.
pub struct Maker<'a> {
    dev: &'a Device,
    pub l: &'a Layouts,
    shaders: Vec<(&'static str, ShaderModule)>,
}

impl<'a> Maker<'a> {
    fn new(dev: &'a Device, l: &'a Layouts) -> Self {
        let compile = |(label, src): (&'static str, String)| {
            (label, dev.create_shader_module(ShaderModuleDescriptor { label: Some(label), source: ShaderSource::Wgsl(src.into()) }))
        };
        Maker { dev, l, shaders: sources().into_iter().map(compile).collect() }
    }

    fn shader(&self, name: &str) -> &ShaderModule {
        &self.shaders.iter().find(|s| s.0 == name).unwrap_or_else(|| panic!("no shader {name}")).1
    }

    /// Group 0 is always that of the globals.
    fn layout(&self, label: &str, group: Option<&BindGroupLayout>) -> PipelineLayout {
        let groups: Vec<_> = std::iter::once(&self.l.globals).chain(group).map(Some).collect();
        self.dev.create_pipeline_layout(&PipelineLayoutDescriptor { label: Some(label), bind_group_layouts: &groups, immediate_size: 0 })
    }

    pub fn draw(&self, d: Draw) -> RenderPipeline {
        let layout = self.layout(d.label, d.group);
        let targets: Vec<_> = d
            .targets
            .iter()
            .map(|&(format, blend)| Some(ColorTargetState { format, blend, write_mask: ColorWrites::ALL }))
            .collect();
        let buffers: Vec<_> = d.vertex.into_iter().map(Some).collect();
        self.dev.create_render_pipeline(&RenderPipelineDescriptor {
            label: Some(d.label),
            layout: Some(&layout),
            vertex: VertexState {
                module: self.shader(d.shader),
                entry_point: Some(d.vs),
                compilation_options: Default::default(),
                buffers: &buffers,
            },
            primitive: PrimitiveState {
                topology: if d.strip { PrimitiveTopology::TriangleStrip } else { PrimitiveTopology::TriangleList },
                ..Default::default()
            },
            depth_stencil: d.depth.map(|(cmp, write)| DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(write),
                depth_compare: Some(cmp),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: MultisampleState { count: d.samples, ..Default::default() },
            fragment: Some(FragmentState {
                module: self.shader(d.shader),
                entry_point: Some(d.fs),
                compilation_options: Default::default(),
                targets: &targets,
            }),
            multiview_mask: None,
            cache: None,
        })
    }

    /// The entry point gives the label.
    pub fn compute(&self, entry: &str, shader: &str, group: &BindGroupLayout) -> ComputePipeline {
        self.dev.create_compute_pipeline(&ComputePipelineDescriptor {
            label: Some(entry),
            layout: Some(&self.layout(entry, Some(group))),
            module: self.shader(shader),
            entry_point: Some(entry),
            compilation_options: Default::default(),
            cache: None,
        })
    }
}

/// Of a layer that keeps the depth buffer and hides what is behind it.
pub const OPAQUE: &[(TextureFormat, Option<BlendState>)] = &[(HDR, None)];

const COMMON: &str = include_str!("shaders/common.wgsl");
const SMOKE_CS: &str = include_str!("shaders/smoke.wgsl");

/// Complete WGSL modules.
pub fn sources() -> [(&'static str, String); 27] {
    // The streamline tracer shares the seed function of the smoke.
    let seeds = SMOKE_CS.split("// xyz: position;").next().unwrap();
    let tape = include_str!("shaders/tape.wgsl");
    let cloud = include_str!("shaders/tape_cloud.wgsl");
    let j = |parts: &[&str]| parts.concat();
    [
        ("scene", j(&[COMMON, include_str!("shaders/scene.wgsl")])),
        ("smoke", j(&[COMMON, SMOKE_CS])),
        ("smoke_draw", j(&[COMMON, include_str!("shaders/smoke_draw.wgsl")])),
        ("stream_cs", j(&[COMMON, seeds, include_str!("shaders/stream_cs.wgsl")])),
        ("stream_draw", j(&[COMMON, include_str!("shaders/stream_draw.wgsl")])),
        ("occupancy", j(&[COMMON, include_str!("shaders/occupancy.wgsl")])),
        ("volume", j(&[COMMON, include_str!("shaders/volume.wgsl")])),
        ("peak", j(&[COMMON, include_str!("shaders/peak.wgsl")])),
        ("dye", j(&[COMMON, include_str!("shaders/dye.wgsl")])),
        ("dye_draw", j(&[COMMON, include_str!("shaders/dye_draw.wgsl")])),
        ("dye_over", j(&[COMMON, include_str!("shaders/dye_over.wgsl")])),
        ("light", j(&[COMMON, include_str!("shaders/light.wgsl")])),
        ("cloud", j(&[COMMON, include_str!("shaders/cloud.wgsl")])),
        ("mean", j(&[COMMON, include_str!("shaders/mean.wgsl")])),
        ("air", j(&[COMMON, include_str!("shaders/air.wgsl")])),
        ("air_draw", j(&[COMMON, include_str!("shaders/air_draw.wgsl")])),
        ("oil", j(&[COMMON, include_str!("shaders/oil.wgsl")])),
        ("oil_draw", j(&[COMMON, include_str!("shaders/oil_draw.wgsl")])),
        ("drops", j(&[COMMON, include_str!("shaders/drops.wgsl")])),
        ("drops_draw", j(&[COMMON, include_str!("shaders/drops_draw.wgsl")])),
        ("tape_take", j(&[COMMON, tape, include_str!("shaders/tape_take.wgsl")])),
        ("tape_play", j(&[COMMON, seeds, tape, include_str!("shaders/tape_play.wgsl")])),
        ("tape_cloud_take", j(&[COMMON, cloud, include_str!("shaders/tape_cloud_take.wgsl")])),
        ("tape_cloud_fill", j(&[COMMON, cloud, include_str!("shaders/tape_cloud_fill.wgsl")])),
        ("tape_cloud_play", j(&[COMMON, include_str!("shaders/tape_cloud_play.wgsl")])),
        ("shocks", j(&[COMMON, include_str!("shaders/shocks.wgsl")])),
        ("post", j(&[COMMON, include_str!("shaders/post.wgsl")])),
    ]
}

fn layouts(dev: &Device) -> Layouts {
    use TextureViewDimension::{D2, D3};
    let storage = |read_only| buf(BufferBindingType::Storage { read_only });
    let fs = ShaderStages::FRAGMENT;
    let depth_ms =
        BindingType::Texture { sample_type: TextureSampleType::Depth, view_dimension: D2, multisampled: true };
    let write_3d_as = |format| BindingType::StorageTexture { access: StorageTextureAccess::WriteOnly, format, view_dimension: D3 };
    let write_3d = write_3d_as(TextureFormat::Rgba16Float);
    Layouts {
        globals: layout(
            dev,
            "globals",
            ALL,
            &[
                (0, buf(BufferBindingType::Uniform)),
                (1, BindingType::Sampler(SamplerBindingType::Filtering)),
                (2, tex(D3, true)),
                (3, tex(D3, true)),
                (4, storage(true)),
                (5, storage(true)),
            ],
        ),
        parts: layout(dev, "parts", ShaderStages::VERTEX_FRAGMENT, &[(0, storage(true)), (1, storage(true))]),
        nodes_rw: layout(dev, "nodes", ShaderStages::COMPUTE, &[(0, storage(false))]),
        smoke: layout(
            dev,
            "smoke",
            ShaderStages::VERTEX_FRAGMENT,
            &[(0, storage(true)), (1, tex(D2, true)), (2, tex(D2, false))],
        ),
        tape_take: layout(dev, "tape take", ShaderStages::COMPUTE, &[(0, storage(true)), (1, storage(false)), (2, storage(false))]),
        tape_play: layout(
            dev,
            "tape play",
            ShaderStages::COMPUTE,
            &[(0, storage(false)), (1, storage(true)), (2, storage(true)), (3, storage(true)), (4, buf(BufferBindingType::Uniform)), (5, write_3d)],
        ),
        cloud_take: layout(dev, "tape cloud take", ShaderStages::COMPUTE, &[(0, tex(D3, true)), (1, storage(false))]),
        cloud_fill: layout(dev, "tape cloud fill", ShaderStages::COMPUTE, &[(0, storage(true)), (1, write_3d_as(TextureFormat::Rgba8Unorm))]),
        cloud_play: layout(
            dev,
            "tape cloud play",
            ShaderStages::COMPUTE,
            &[(0, tex(D3, true)), (1, tex(D3, true)), (2, buf(BufferBindingType::Uniform)), (3, write_3d)],
        ),
        shocks: layout(
            dev,
            "shocks",
            fs,
            &[(0, buf(BufferBindingType::Uniform)), (1, tex(D3, true)), (2, tex(D3, true)), (3, depth_ms), (4, tex(D2, true)), (5, tex(D2, false))],
        ),
        lines_rw: layout(dev, "lines", ShaderStages::COMPUTE, &[(0, storage(false)), (1, tex(D3, true))]),
        mean_w: layout(dev, "mean", ShaderStages::COMPUTE, &[(0, tex(D3, true)), (1, write_3d)]),
        stream: layout(dev, "stream", ShaderStages::VERTEX, &[(0, storage(true))]),
        show_w: layout(dev, "show", ShaderStages::COMPUTE, &[(0, write_3d), (1, tex(D3, true))]),
        cloud_w: layout(dev, "cloud", ShaderStages::COMPUTE, &[(0, tex(D3, true)), (1, tex(D3, true)), (2, write_3d)]),
        peak_w: layout(dev, "peak", ShaderStages::COMPUTE, &[(0, write_3d), (1, tex(D3, true))]),
        light_w: layout(dev, "light", ShaderStages::COMPUTE, &[(0, write_3d), (1, tex(D3, true))]),
        drops_rw: layout(
            dev,
            "drops",
            ShaderStages::COMPUTE,
            &[(0, storage(false)), (1, storage(false)), (2, storage(false)), (3, storage(true)), (4, storage(true))],
        ),
        dye_rw: layout(dev, "dye grains", ShaderStages::COMPUTE, &[(0, storage(false)), (1, storage(true)), (2, storage(true))]),
        dye: layout(
            dev,
            "dye",
            ShaderStages::VERTEX_FRAGMENT,
            &[(0, storage(true)), (1, tex(D2, true)), (2, tex(D2, false)), (3, depth_ms), (4, tex(D3, true))],
        ),
        dye_over: layout(dev, "dye over", fs, &[(0, tex(D2, true)), (1, tex(D2, true))]),
        volume: layout(dev, "volume", fs, &[(0, tex(D3, true)), (1, depth_ms), (4, tex(D3, true)), (5, tex(D3, true))]),
        composite: layout(dev, "composite", fs, &[(1, depth_ms), (2, tex(D2, true)), (3, tex(D2, false))]),
        post: layout(dev, "post", fs, &[(0, tex(D2, true))]),
        last: layout(dev, "last", fs, &[(0, tex(D2, true)), (1, tex(D2, true)), (2, tex(D2, true))]),
    }
}

fn pipes(m: &Maker) -> Pipes {
    Pipes {
        air: air::Pipes::new(m),
        bodies: bodies::Pipes::new(m),
        drops: drops::Pipes::new(m),
        dye: dye::Pipes::new(m),
        mean: mean::Pipes::new(m),
        oil: oil::Pipes::new(m),
        overlay: overlay::Pipes::new(m),
        post: post::Pipes::new(m),
        shocks: shocks::Pipes::new(m),
        smoke: smoke::Pipes::new(m),
        studio: studio::Pipes::new(m),
        tape: tape::Pipes::new(m),
        tape_cloud: tape_cloud::Pipes::new(m),
        vortices: vortices::Pipes::new(m),
    }
}

/// Everything whose size follows the output.
pub struct Targets {
    pub w: u32,
    pub h: u32,
    pub out_tex: Texture,
    pub out: TextureView,
    pub color_ms: TextureView,
    pub depth: TextureView,
    pub hdr: TextureView,
    pub vol: TextureView,
    pub hit: TextureView,
    /// Colour and optical depth of the dye, summed.
    pub dye: [TextureView; 2],
    pub dye_over: BindGroup,
    pub mask_ms: TextureView,
    pub mask: TextureView,
    pub bloom: Vec<TextureView>,
    /// Bind groups for the bloom passes: the HDR image, then each level.
    pub post: Vec<BindGroup>,
    pub last: BindGroup,
    pub composite: BindGroup,
}

/// Output pixels per texel of the vortices. Fine structure is worth a full march, except on 4K-class outputs. `fs_volume`
/// makes the same choice.
fn volume_div(w: u32, h: u32) -> u32 {
    if w as f32 * h as f32 > 3.2e6 { 2 } else { 1 }
}

fn target(dev: &Device, label: &str, w: u32, h: u32, samples: u32, format: TextureFormat, extra: TextureUsages) -> Texture {
    dev.create_texture(&TextureDescriptor {
        label: Some(label),
        size: Extent3d { width: w.max(1), height: h.max(1), depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: samples,
        dimension: TextureDimension::D2,
        format,
        usage: TextureUsages::RENDER_ATTACHMENT | extra,
        view_formats: &[],
    })
}

fn volume_targets(dev: &Device, l: &Layouts, w: u32, h: u32, div: u32, depth: &TextureView) -> (TextureView, TextureView, BindGroup) {
    let t = |label, format| {
        target(dev, label, w.div_ceil(div), h.div_ceil(div), 1, format, TextureUsages::TEXTURE_BINDING)
            .create_view(&Default::default())
    };
    let (vol, hit) = (t("volume", HDR), t("volume hit", HIT));
    let view = |v| BindingResource::TextureView(v);
    let g = group(dev, &l.composite, &[(1, view(depth)), (2, view(&vol)), (3, view(&hit))]);
    (vol, hit, g)
}

impl Targets {
    /// Particles in a buffer to draw, and what tells how much fog is in front of them.
    pub fn sprites(&self, card: &Card, particles: &Buffer) -> BindGroup {
        let view = |v| BindingResource::TextureView(v);
        group(&card.dev, &card.l.smoke, &[(0, particles.as_entire_binding()), (1, view(&self.vol)), (2, view(&self.hit))])
    }
}

pub fn targets(dev: &Device, l: &Layouts, w: u32, h: u32) -> Targets {
    let t = |label, w, h, samples, format, extra| target(dev, label, w, h, samples, format, extra);
    let bind = TextureUsages::TEXTURE_BINDING;
    let none = TextureUsages::empty();
    let v = |t: Texture| t.create_view(&Default::default());
    let out_tex = t("output", w, h, 1, OUT, bind | TextureUsages::COPY_SRC);
    let out = out_tex.create_view(&Default::default());
    let r8 = TextureFormat::R8Unorm;
    let hdr = v(t("hdr", w, h, 1, HDR, bind));
    let depth = v(t("depth", w, h, MSAA, DEPTH, bind));
    let (vol, hit, composite) = volume_targets(dev, l, w, h, volume_div(w, h), &depth);
    let mask = v(t("mask", w, h, 1, r8, bind));
    let bloom: Vec<_> =
        (0..BLOOM_LEVELS).map(|i| v(t("bloom", w >> (i + 1), h >> (i + 1), 1, HDR, bind))).collect();
    let view = |v| BindingResource::TextureView(v);
    let dye = [v(t("dye", w, h, 1, HDR, bind)), v(t("dye depth", w, h, 1, TAU, bind))];
    Targets {
        w,
        h,
        post: std::iter::once(&hdr).chain(&bloom).map(|s| group(dev, &l.post, &[(0, view(s))])).collect(),
        last: group(dev, &l.last, &[(0, view(&hdr)), (1, view(&bloom[0])), (2, view(&mask))]),
        dye_over: group(dev, &l.dye_over, &[(0, view(&dye[0])), (1, view(&dye[1]))]),
        dye,
        composite,
        color_ms: v(t("color", w, h, MSAA, HDR, none)),
        mask_ms: v(t("mask msaa", w, h, MSAA, r8, none)),
        out_tex,
        out,
        depth,
        hdr,
        vol,
        hit,
        mask,
        bloom,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shaders_compile_and_pipelines_build() {
        let inst = Instance::new(InstanceDescriptor::new_without_display_handle());
        let Ok(ad) = pollster::block_on(inst.request_adapter(&Default::default())) else { return };
        let (dev, _) = pollster::block_on(ad.request_device(&Default::default())).unwrap();
        let scope = dev.push_error_scope(ErrorFilter::Validation);
        let l = layouts(&dev);
        pipes(&Maker::new(&dev, &l));
        targets(&dev, &l, 1, 1);
        targets(&dev, &l, 333, 77);
        assert!(pollster::block_on(scope.pop()).is_none());
    }
}
