//! Pipelines and render targets: the part that never changes with the scene.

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

pub struct Layouts {
    pub globals: BindGroupLayout,
    pub parts: BindGroupLayout,
    pub nodes_rw: BindGroupLayout,
    pub smoke: BindGroupLayout,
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

pub struct Pipes {
    pub background: RenderPipeline,
    pub floor: RenderPipeline,
    pub body: RenderPipeline,
    pub mask: RenderPipeline,
    pub line: RenderPipeline,
    pub arrow: RenderPipeline,
    pub arrow_ghost: RenderPipeline,
    pub line_hidden: RenderPipeline,
    pub glass: RenderPipeline,
    pub sheet: RenderPipeline,
    pub ink: RenderPipeline,
    pub ink_hidden: RenderPipeline,
    pub slice: RenderPipeline,
    pub stream: RenderPipeline,
    pub oil: RenderPipeline,
    pub smoke: RenderPipeline,
    pub air: RenderPipeline,
    pub air_hidden: RenderPipeline,
    pub air_fill: RenderPipeline,
    pub drops: RenderPipeline,
    pub dye: RenderPipeline,
    pub dye_over: RenderPipeline,
    pub volume: RenderPipeline,
    pub composite: RenderPipeline,
    pub bright: RenderPipeline,
    pub down: RenderPipeline,
    pub up: RenderPipeline,
    pub last: RenderPipeline,
    pub cs_smoke: ComputePipeline,
    pub cs_stream: ComputePipeline,
    pub cs_show: ComputePipeline,
    pub cs_peak: ComputePipeline,
    pub cs_light: ComputePipeline,
    pub cs_mean: ComputePipeline,
    pub cs_guess: ComputePipeline,
    pub cs_carry: ComputePipeline,
    pub cs_dye: ComputePipeline,
    pub cs_oil: ComputePipeline,
    pub cs_air: ComputePipeline,
    pub cs_drops: ComputePipeline,
    pub cs_area: ComputePipeline,
    pub cs_halve: ComputePipeline,
    pub cs_track: ComputePipeline,
}

/// Premultiplied "over"; opaque output passes through it unchanged.
const OVER: BlendState = BlendState::PREMULTIPLIED_ALPHA_BLENDING;
const ADD: BlendState = BlendState {
    color: BlendComponent { src_factor: BlendFactor::One, dst_factor: BlendFactor::One, operation: BlendOperation::Add },
    alpha: BlendComponent::REPLACE,
};

/// Sums in every channel, whatever the order.
const SUM: BlendState = BlendState { color: ADD.color, alpha: ADD.color };

struct Draw<'a> {
    label: &'a str,
    shader: &'a ShaderModule,
    vs: &'a str,
    fs: &'a str,
    groups: &'a [&'a BindGroupLayout],
    vertex: Option<VertexBufferLayout<'a>>,
    strip: bool,
    targets: &'a [(TextureFormat, Option<BlendState>)],
    /// Depth compare and write; `None` for passes without a depth buffer.
    depth: Option<(CompareFunction, bool)>,
    samples: u32,
}

fn draw(dev: &Device, d: Draw) -> RenderPipeline {
    let groups: Vec<_> = d.groups.iter().map(|g| Some(*g)).collect();
    let layout = dev.create_pipeline_layout(&PipelineLayoutDescriptor {
        label: Some(d.label),
        bind_group_layouts: &groups,
        immediate_size: 0,
    });
    let targets: Vec<_> = d
        .targets
        .iter()
        .map(|&(format, blend)| Some(ColorTargetState { format, blend, write_mask: ColorWrites::ALL }))
        .collect();
    let buffers: Vec<_> = d.vertex.into_iter().map(Some).collect();
    dev.create_render_pipeline(&RenderPipelineDescriptor {
        label: Some(d.label),
        layout: Some(&layout),
        vertex: VertexState {
            module: d.shader,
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
            module: d.shader,
            entry_point: Some(d.fs),
            compilation_options: Default::default(),
            targets: &targets,
        }),
        multiview_mask: None,
        cache: None,
    })
}

fn compute(dev: &Device, label: &str, shader: &ShaderModule, groups: &[&BindGroupLayout]) -> ComputePipeline {
    let groups: Vec<_> = groups.iter().map(|g| Some(*g)).collect();
    let layout = dev.create_pipeline_layout(&PipelineLayoutDescriptor {
        label: Some(label),
        bind_group_layouts: &groups,
        immediate_size: 0,
    });
    dev.create_compute_pipeline(&ComputePipelineDescriptor {
        label: Some(label),
        layout: Some(&layout),
        module: shader,
        entry_point: Some(label),
        compilation_options: Default::default(),
        cache: None,
    })
}

const COMMON: &str = include_str!("shaders/common.wgsl");
const SMOKE_CS: &str = include_str!("shaders/smoke.wgsl");

/// Complete WGSL modules.
pub fn sources() -> [(&'static str, String); 21] {
    // The streamline tracer shares the seed function of the smoke.
    let seeds = SMOKE_CS.split("// xyz: position;").next().unwrap();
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
        ("post", j(&[COMMON, include_str!("shaders/post.wgsl")])),
    ]
}

pub fn build(dev: &Device) -> (Layouts, Pipes) {
    use TextureViewDimension::{D2, D3};
    let storage = |read_only| buf(BufferBindingType::Storage { read_only });
    let fs = ShaderStages::FRAGMENT;
    let depth_ms =
        BindingType::Texture { sample_type: TextureSampleType::Depth, view_dimension: D2, multisampled: true };
    let write_3d = BindingType::StorageTexture {
        access: StorageTextureAccess::WriteOnly,
        format: TextureFormat::Rgba16Float,
        view_dimension: D3,
    };
    let l = Layouts {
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
    };
    let m: Vec<ShaderModule> = sources()
        .into_iter()
        .map(|(label, src)| {
            dev.create_shader_module(ShaderModuleDescriptor { label: Some(label), source: ShaderSource::Wgsl(src.into()) })
        })
        .collect();
    let [scene, smoke, smoke_draw, stream_cs, stream_draw, occupancy, volume, peak, dye, dye_draw, dye_over, light, cloud, mean, air, air_draw, oil, oil_draw, drops, drops_draw, post] = &m[..] else { unreachable!() };

    let body_attr = vertex_attr_array![0 => Float32x3, 1 => Snorm16x4, 2 => Unorm8x4];
    let arrow_attr = vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x3];
    let sheet_attr = vertex_attr_array![0 => Float32x3, 1 => Float32x2, 2 => Float32x3];
    let ink_attr = vertex_attr_array![0 => Float32x3, 1 => Float32x4];
    let line_attr = vertex_attr_array![0 => Float32x4, 1 => Float32x4, 2 => Float32x4];
    let slice_attr = vertex_attr_array![0 => Float32x4, 1 => Float32x4];
    let vb = |stride, step_mode, attributes| Some(VertexBufferLayout { array_stride: stride, step_mode, attributes });

    let over: &[_] = &[(HDR, Some(OVER))];
    let plain: &[_] = &[(HDR, None)];
    use CompareFunction::{Always, Greater, GreaterEqual, Less};
    // Defaults for something drawn into the main multisampled pass.
    let main = |label, vs, fs, depth| Draw {
        label,
        shader: scene,
        vs,
        fs,
        groups: &[],
        vertex: None,
        strip: true,
        targets: over,
        depth: Some(depth),
        samples: MSAA,
    };
    let full = |label, shader, fs, groups, targets| Draw {
        label,
        shader,
        vs: "vs_full",
        fs,
        groups,
        vertex: None,
        strip: false,
        targets,
        depth: None,
        samples: 1,
    };
    let g0: &[&BindGroupLayout] = &[&l.globals];
    let with_parts: &[&BindGroupLayout] = &[&l.globals, &l.parts];
    let p = Pipes {
        background: draw(
            dev,
            Draw { groups: g0, strip: false, targets: plain, ..main("background", "vs_full", "fs_background", (Always, false)) },
        ),
        floor: draw(dev, Draw { groups: g0, ..main("floor", "vs_floor", "fs_floor", (Greater, false)) }),
        body: draw(
            dev,
            Draw {
                groups: with_parts,
                vertex: vb(24, VertexStepMode::Vertex, &body_attr),
                strip: false,
                targets: plain,
                ..main("body", "vs_body", "fs_body", (Greater, true))
            },
        ),
        mask: draw(
            dev,
            Draw {
                groups: with_parts,
                vertex: vb(24, VertexStepMode::Vertex, &body_attr),
                strip: false,
                targets: &[(TextureFormat::R8Unorm, None)],
                depth: None,
                ..main("mask", "vs_body", "fs_mask", (Greater, true))
            },
        ),
        line: draw(
            dev,
            Draw {
                groups: g0,
                vertex: vb(48, VertexStepMode::Instance, &line_attr),
                ..main("line", "vs_line", "fs_line", (Greater, false))
            },
        ),
        arrow: draw(
            dev,
            Draw {
                groups: g0,
                vertex: vb(36, VertexStepMode::Vertex, &arrow_attr),
                strip: false,
                targets: plain,
                ..main("arrow", "vs_arrow", "fs_arrow", (Greater, true))
            },
        ),
        arrow_ghost: draw(
            dev,
            Draw {
                groups: g0,
                vertex: vb(36, VertexStepMode::Vertex, &arrow_attr),
                strip: false,
                ..main("arrow ghost", "vs_arrow", "fs_arrow_ghost", (Less, false))
            },
        ),
        line_hidden: draw(
            dev,
            Draw {
                groups: g0,
                vertex: vb(48, VertexStepMode::Instance, &line_attr),
                ..main("line hidden", "vs_line", "fs_line_hidden", (Less, false))
            },
        ),
        glass: draw(
            dev,
            Draw {
                groups: with_parts,
                vertex: vb(24, VertexStepMode::Vertex, &body_attr),
                strip: false,
                ..main("glass", "vs_body", "fs_glass", (Greater, false))
            },
        ),
        sheet: draw(
            dev,
            Draw {
                groups: g0,
                vertex: vb(32, VertexStepMode::Vertex, &sheet_attr),
                strip: false,
                targets: plain,
                ..main("sheet", "vs_sheet", "fs_sheet", (Greater, true))
            },
        ),
        ink: draw(
            dev,
            Draw {
                groups: g0,
                vertex: vb(28, VertexStepMode::Vertex, &ink_attr),
                strip: false,
                ..main("ink", "vs_ink", "fs_ink", (Greater, false))
            },
        ),
        ink_hidden: draw(
            dev,
            Draw {
                groups: g0,
                vertex: vb(28, VertexStepMode::Vertex, &ink_attr),
                strip: false,
                ..main("ink hidden", "vs_ink", "fs_ink_hidden", (Less, false))
            },
        ),
        slice: draw(
            dev,
            Draw {
                groups: g0,
                vertex: vb(32, VertexStepMode::Instance, &slice_attr),
                ..main("slice", "vs_slice", "fs_slice", (GreaterEqual, false))
            },
        ),
        stream: draw(
            dev,
            Draw {
                shader: stream_draw,
                groups: &[&l.globals, &l.stream],
                ..main("stream", "vs_stream", "fs_stream", (Greater, true))
            },
        ),
        oil: draw(
            dev,
            Draw {
                shader: oil_draw,
                groups: &[&l.globals, &l.stream],
                ..main("friction lines", "vs_oil", "fs_oil", (Greater, false))
            },
        ),
        smoke: draw(
            dev,
            Draw {
                shader: smoke_draw,
                groups: &[&l.globals, &l.smoke],
                ..main("smoke", "vs_smoke", "fs_smoke", (Greater, false))
            },
        ),
        air: draw(
            dev,
            Draw {
                shader: air_draw,
                groups: &[&l.globals, &l.smoke],
                ..main("air grid", "vs_air", "fs_air", (Greater, false))
            },
        ),
        drops: draw(
            dev,
            Draw {
                shader: drops_draw,
                groups: &[&l.globals, &l.smoke],
                ..main("drops", "vs_drops", "fs_drops", (Greater, false))
            },
        ),
        air_hidden: draw(
            dev,
            Draw {
                shader: air_draw,
                groups: &[&l.globals, &l.smoke],
                ..main("air grid hidden", "vs_air", "fs_air_hidden", (Less, false))
            },
        ),
        air_fill: draw(
            dev,
            Draw {
                shader: air_draw,
                groups: &[&l.globals, &l.smoke],
                ..main("air cells", "vs_air_fill", "fs_air_fill", (Greater, false))
            },
        ),
        dye: draw(
            dev,
            Draw { vs: "vs_dye", strip: true, ..full("dye", dye_draw, "fs_dye", &[&l.globals, &l.dye], &[(HDR, Some(SUM)), (TAU, Some(SUM))]) },
        ),
        dye_over: draw(
            dev,
            Draw {
                depth: Some((Always, false)),
                samples: MSAA,
                ..full("dye over", dye_over, "fs_dye_over", &[&l.globals, &l.dye_over], over)
            },
        ),
        volume: draw(dev, full("volume", volume, "fs_volume", &[&l.globals, &l.volume], &[(HDR, None), (HIT, None)])),
        composite: draw(
            dev,
            Draw {
                depth: Some((Always, false)),
                samples: MSAA,
                ..full("composite", volume, "fs_composite", &[&l.globals, &l.composite], over)
            },
        ),
        bright: draw(dev, full("bright", post, "fs_bright", &[&l.globals, &l.post], plain)),
        down: draw(dev, full("down", post, "fs_down", &[&l.globals, &l.post], plain)),
        up: draw(dev, full("up", post, "fs_up", &[&l.globals, &l.post], &[(HDR, Some(ADD))])),
        last: draw(dev, full("last", post, "fs_final", &[&l.globals, &l.last], &[(OUT, None)])),
        cs_smoke: compute(dev, "cs_smoke", smoke, &[&l.globals, &l.nodes_rw]),
        cs_stream: compute(dev, "cs_stream", stream_cs, &[&l.globals, &l.lines_rw]),
        cs_air: compute(dev, "cs_air", air, &[&l.globals, &l.lines_rw]),
        cs_drops: compute(dev, "cs_drops", drops, &[&l.globals, &l.drops_rw]),
        cs_area: compute(dev, "cs_area", drops, &[&l.globals, &l.drops_rw]),
        cs_halve: compute(dev, "cs_halve", drops, &[&l.globals, &l.drops_rw]),
        cs_track: compute(dev, "cs_track", drops, &[&l.globals, &l.drops_rw]),
        cs_show: compute(dev, "cs_show", occupancy, &[&l.globals, &l.show_w]),
        cs_dye: compute(dev, "cs_dye", dye, &[&l.globals, &l.dye_rw]),
        cs_oil: compute(dev, "cs_oil", oil, &[&l.globals, &l.dye_rw]),
        cs_peak: compute(dev, "cs_peak", peak, &[&l.globals, &l.peak_w]),
        cs_guess: compute(dev, "cs_guess", cloud, &[&l.globals, &l.cloud_w]),
        cs_carry: compute(dev, "cs_carry", cloud, &[&l.globals, &l.cloud_w]),
        cs_mean: compute(dev, "cs_mean", mean, &[&l.globals, &l.mean_w]),
        cs_light: compute(dev, "cs_light", light, &[&l.globals, &l.light_w]),
    };
    (l, p)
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
    /// Output pixels per texel of `vol` and `hit`.
    pub vol_div: u32,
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

/// Fine structure is worth a full march, except on 4K-class outputs. `fs_volume`
/// makes the same choice.
pub fn volume_div(w: u32, h: u32) -> u32 {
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
    /// Match the vortex layer's resolution to the mode. True if it was remade.
    pub fn set_volume_div(&mut self, dev: &Device, l: &Layouts, div: u32) -> bool {
        if div == self.vol_div {
            return false;
        }
        self.vol_div = div;
        (self.vol, self.hit, self.composite) = volume_targets(dev, l, self.w, self.h, div, &self.depth);
        true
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
    let vol_div = volume_div(w, h);
    let (vol, hit, composite) = volume_targets(dev, l, w, h, vol_div, &depth);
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
        vol_div,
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
        let (l, _) = build(&dev);
        targets(&dev, &l, 1, 1);
        targets(&dev, &l, 333, 77);
        assert!(pollster::block_on(scope.pop()).is_none());
    }
}
