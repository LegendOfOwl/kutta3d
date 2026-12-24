//! Offscreen 3D renderer of the wind tunnel: studio, bodies, slice planes,
//! smoke, streamlines, vortices, arrows. It reads the solver's textures
//! through `Fields` and knows nothing else about it.
//!
//! `Renderer::output` holds gamma-encoded sRGB values in Rgba8Unorm, which is
//! what egui's `register_native_texture` expects.
//!
//! `render` uploads its uniforms through the queue, so encode at most one
//! frame per submission.

mod camera;
mod drops;
mod gpu;
mod palette;
mod view;

pub use camera::{Camera, PITCH_LIMIT};
pub use drops::{Caught, DropKind, DropMotion, Track, TrackPoint, drag_factor};
pub use palette::{Palette, catch_color, field_color, field_range, friction_color};
pub use view::*;

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3, Vec4, vec3};
use gpu::group;
use k3d_geom::mesh::{Material, RenderVertex, TriMesh};
use k3d_geom::types::{Domain, MAX_PARTS, Part};
use std::sync::Arc;
use wgpu::*;

/// What the renderer reads from the solver.
pub struct Fields<'a> {
    pub domain: Domain,
    /// rgba16float: velocity / U, Cp.
    pub macro_view: &'a TextureView,
    /// rgba16float: vorticity * ref_len / U, Q * (ref_len / U)^2.
    pub derived_view: &'a TextureView,
    /// u32 per cell, x + nx*(y + ny*z): wall distance in cells as f16 in the
    /// low half, part id in the high half.
    pub geo: &'a Buffer,
    /// Two u32 per cell, wall shear over the dynamic pressure of the wind as f16 (x, y | z, weight
    /// of the cell in a mean, 0 off the walls). Of any other size: there is none, and what needs it is not drawn.
    pub shear: Option<&'a Buffer>,
}

pub struct Frame<'a> {
    pub camera: Camera,
    pub view: &'a ViewSettings,
    /// World from part, in the order of `set_parts`. Missing ones are identity.
    pub world: &'a [Mat4],
    /// Missing ones are visible.
    pub visible: &'a [bool],
    /// Object index to outline.
    pub selected: Option<usize>,
    /// Lattice steps times inlet speed since the last frame: how far the free
    /// stream moved, in cells. 0 freezes smoke and pulses.
    pub flow_cells: f32,
    /// Reserved for time-based effects; the current ones follow the flow.
    pub time: f32,
    pub arrows: &'a [Arrow],
    /// Friction coefficient at the end of the colour scale, see `friction_range`.
    pub friction_range: f32,
    /// How the particles with weight move, from the size and speed of the real thing.
    pub drops: DropMotion,
    /// Speed of the wind in the unit of the fields: 1, unless they are over another speed.
    pub wind: f32,
    /// Turning rotors, at most `MAX_SPINNERS`.
    pub spinners: &'a [Spinner],
}

pub const MAX_SPINNERS: usize = 4;

/// A turning rotor. Its blades are no walls for the flow, so nothing is painted on them, and smoke leaves their tips.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spinner {
    pub part: usize,
    pub centre: Vec3,
    /// Unit vector; the blades turn right-handed about it.
    pub axis: Vec3,
    /// Along one blade.
    pub blade: Vec3,
    pub radius: f32,
    pub blades: u32,
    /// Angle since the last frame, radians.
    pub turned: f32,
}

/// End of the scale of skin friction for a Reynolds number: about three times that of a flat
/// plate, on round numbers, so that it does not change while the flow runs.
pub fn friction_range(re: f32) -> f32 {
    let re = re.max(1.0);
    let wanted = 3.0 * (0.0592 * re.powf(-0.2)).max(0.664 / re.sqrt());
    let decade = 10f32.powf(wanted.log10().floor());
    decade * [1.0, 1.5, 2.0, 3.0, 5.0, 7.5].into_iter().rfind(|k| k * decade <= wanted * 1.001).unwrap_or(1.0)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arrow {
    pub from: Vec3,
    pub to: Vec3,
    /// sRGB, 0..1.
    pub color: [f32; 3],
}

/// Corner of a panel. The colour is the same at all corners of one panel.
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct SheetVertex {
    pub pos: Vec3,
    /// Across the panel, 0..1, for its outline.
    pub uv: [f32; 2],
    /// sRGB, 0..1.
    pub color: [f32; 3],
}

/// Unlit translucent triangles.
#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct InkVertex {
    pub pos: Vec3,
    /// sRGB and opacity.
    pub color: [f32; 4],
}

/// A straight line of constant width on screen, with or without an arrow head at `to`.
#[derive(Clone, Copy, Debug)]
pub struct Stroke {
    pub from: Vec3,
    pub to: Vec3,
    /// sRGB and opacity.
    pub color: [f32; 4],
    /// Pixels in a picture 900 high.
    pub width: f32,
    pub head: bool,
}

/// Thin graphics over the model, in world units: the results of the fast analysis.
#[derive(Clone, Debug, Default)]
pub struct Overlay {
    /// Triangles that hide what is behind them.
    pub sheet: Vec<SheetVertex>,
    /// Drawn over the smoke, faint behind the model.
    pub fill: Vec<InkVertex>,
    pub strokes: Vec<Stroke>,
    /// Parts drawn as glass, so that the sheet inside shows.
    pub glass: Vec<bool>,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Globals {
    vp: Mat4,
    eye: Vec4,
    right: Vec4,
    up: Vec4,
    fwd: Vec4,
    lo: Vec4,
    hi: Vec4,
    origin: Vec4,
    n: Vec4,
    res: Vec4,
    slice_pos: Vec4,
    slice_op: Vec4,
    slice_field: Vec4,
    rake: Vec4,
    rake_size: Vec4,
    smoke: Vec4,
    smoke2: Vec4,
    stream: Vec4,
    vort: Vec4,
    vort2: Vec4,
    cloud: Vec4,
    dye: Vec4,
    dye2: Vec4,
    post: Vec4,
    misc: Vec4,
    oil: Vec4,
    air: [Vec4; 4],
    drops: [Vec4; 6],
    colors: palette::Uniforms,
    wind: Vec4,
    spinners: [Vec4; 3 * MAX_SPINNERS],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct PartU {
    m: Mat4,
    /// Linear; w: 1 if visible.
    color: Vec4,
    /// x: 1 = the vertices bring their own colours; y, z: roughness and metalness otherwise.
    look: Vec4,
}

/// A vertex buffer refilled every frame.
struct Dynamic {
    buf: Buffer,
    label: &'static str,
}

impl Dynamic {
    fn new(dev: &Device, label: &'static str, size: u64) -> Self {
        let usage = BufferUsages::VERTEX | BufferUsages::COPY_DST;
        Dynamic { buf: dev.create_buffer(&BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false }), label }
    }

    fn fill<T: Pod>(&mut self, dev: &Device, q: &Queue, data: &[T]) -> u32 {
        let bytes: &[u8] = bytemuck::cast_slice(data);
        if bytes.len() as u64 > self.buf.size() {
            *self = Dynamic::new(dev, self.label, (bytes.len() as u64).next_power_of_two());
        }
        if !bytes.is_empty() {
            q.write_buffer(&self.buf, 0, bytes);
        }
        data.len() as u32
    }
}

/// A point on a body where dye seeps out, in the frame of its part.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Debug)]
struct Port {
    pos: Vec3,
    part: f32,
    n: Vec3,
    pad: f32,
}

struct PartGpu {
    mesh: Arc<TriMesh>,
    buf: Option<Buffer>,
    count: u32,
    /// Corners of its box in its own frame.
    bounds: Option<[Vec3; 2]>,
    object: usize,
    color: [f32; 3],
    own_colors: bool,
}

/// How the particle budget is spread: filaments * strands * nodes.
#[derive(Clone, Copy, PartialEq, Debug)]
struct SmokePlan {
    filaments: u32,
    strands: u32,
    nodes: u32,
    inlet: bool,
}

/// Points per streamline.
const STREAM_POINTS: u32 = 448;
const MAX_FILAMENTS: u32 = 2048;
/// Optical depth of one grain at its own size, for a million of them.
const DYE_DEPTH: f32 = 0.32;
/// Half width of a grain in cells.
const DYE_SIZE: f32 = 0.16;

fn smoke_plan(s: &Smoke, r: &Rake, d: &Domain) -> SmokePlan {
    let total = s.particles.clamp(10_000, 1_000_000);
    // One node per ~0.9 cells of flow is as smooth as the field itself.
    let ideal = (smoke_life(d) / 0.9).ceil().max(16.0) as u32;
    if s.inlet {
        let nodes = ideal.min(total / 16);
        return SmokePlan { filaments: total / nodes, strands: 1, nodes, inlet: true };
    }
    let filaments = r.count.clamp(1, MAX_FILAMENTS);
    let nodes = ideal.min(total / filaments).max(4);
    SmokePlan { filaments, strands: (total / (filaments * nodes)).clamp(1, 48), nodes, inlet: false }
}

/// Many enough to cover a wing evenly, few enough that a port gives a thread.
const DYE_PORTS: usize = 9000;

/// Spread the ports over the surface by area.
fn dye_ports(parts: &[&TriMesh]) -> Vec<Port> {
    // Running total of the area, with the corners of each triangle.
    let mut faces: Vec<(f64, usize, [Vec3; 3])> = vec![];
    let mut area = 0.0;
    for (i, m) in parts.iter().enumerate() {
        for t in &m.tri {
            let c = t.map(|k| m.pos[k as usize]);
            let a = (c[1] - c[0]).cross(c[2] - c[0]).length() as f64;
            if a > 0.0 && a.is_finite() {
                area += a;
                faces.push((area, i, c));
            }
        }
    }
    let mut out = Vec::with_capacity(DYE_PORTS);
    for k in 0..if faces.is_empty() { 0 } else { DYE_PORTS } {
        let at = (k as f64 + 0.5) / DYE_PORTS as f64 * area;
        let (_, part, c) = faces[faces.partition_point(|f| f.0 < at).min(faces.len() - 1)];
        // A low-discrepancy point of the square, folded into the triangle.
        let [mut u, mut v] = [0.754_877_666_246_69, 0.569_840_290_998_05].map(|r: f64| ((k + 1) as f64 * r).fract() as f32);
        if u + v > 1.0 {
            (u, v) = (1.0 - u, 1.0 - v);
        }
        let (e, f) = (c[1] - c[0], c[2] - c[0]);
        out.push(Port { pos: c[0] + e * u + f * v, part: part as f32, n: e.cross(f).normalize_or_zero(), pad: 0.0 });
    }
    out
}

/// Life of a smoke particle in cells of flow: the tunnel length plus a
/// reserve for the slow air of the wake.
fn smoke_life(d: &Domain) -> f32 {
    d.n[0] as f32 * 1.3
}

/// How the grid of air is laid out: rows released `fine` apart, in columns that follow each other
/// at the same distance.
#[derive(Clone, Copy, PartialEq, Debug)]
struct AirPlan {
    cols: u32,
    upright: u32,
    level: u32,
    /// Points per mesh.
    sub: u32,
    /// Distance between points, world units.
    fine: f32,
    /// Cells of flow.
    life: f32,
    /// Lowest y and z of the upright sheet, y and first z of the level one.
    at: Vec4,
}

/// Keeps both sheets with the finest mesh well below a millisecond.
const AIR_POINTS: u32 = 160_000;

fn air_plan(a: &AirGrid, d: &Domain) -> AirPlan {
    let (lo, hi) = world_box(d);
    let mesh = a.spacing.clamp(0.05, 2.0) * d.ref_len.max(1e-6);
    let reach = [lo, hi].map(|p| p.clamp(lo + 1.5 * d.dx, hi - 1.5 * d.dx));
    // Lines at odd multiples of half a mesh about `middle`: none of them runs into the nose.
    let lines = |axis: usize, middle: f32| {
        let k = |v: f32| (v - middle) / mesh - 0.5;
        let (first, last) = (k(reach[0][axis]).ceil(), k(reach[1][axis]).floor());
        ((last - first).max(0.0) as u32 + 1, middle + (first + 0.5) * mesh)
    };
    let (n_up, y0) = lines(1, a.y);
    let (n_level, z0) = lines(2, 0.5 * (lo.z + hi.z));
    let n_time = (d.n[0] as f32 * 1.3 * d.dx / mesh).ceil().max(2.0) as u32;
    let points = |sub: u32| {
        let rows = |n: u32, on: bool| if on { (n - 1) * sub + 1 } else { 0 };
        (n_time * sub, rows(n_up, a.sheets != Sheets::Level), rows(n_level, a.sheets != Sheets::Upright))
    };
    let mut sub = (mesh / (0.5 * d.dx)).round().clamp(4.0, 40.0) as u32;
    while sub > 1 && points(sub).0 * (points(sub).1 + points(sub).2) > AIR_POINTS {
        sub -= 1;
    }
    let (cols, upright, level) = points(sub);
    let inside = |v: f32, axis: usize| v.clamp(reach[0][axis], reach[1][axis]);
    AirPlan {
        cols,
        upright,
        level,
        sub,
        fine: mesh / sub as f32,
        life: n_time as f32 * mesh / d.dx,
        at: Vec4::new(y0, inside(a.z, 2), inside(a.y, 1), z0),
    }
}

impl AirPlan {
    fn rows(&self) -> u32 {
        self.upright + self.level
    }

    /// Links of the timelines and of the streak lines.
    fn links(&self) -> u32 {
        let streaks = self.upright.div_ceil(self.sub) + self.level.div_ceil(self.sub);
        self.cols / self.sub * (self.rows() - 1) + streaks * self.cols
    }
}

/// Vertices of meshes that `Renderer::set_prepared_parts` has not seen yet.
pub type Prepared = Vec<(Arc<TriMesh>, Vec<RenderVertex>)>;

pub struct Renderer {
    dev: Device,
    queue: Queue,
    /// Shared with twins.
    l: Arc<gpu::Layouts>,
    p: Arc<gpu::Pipes>,
    t: gpu::Targets,
    globals: Buffer,
    sampler: Sampler,
    group0: BindGroup,
    show: TextureView,
    show_group: BindGroup,
    peak: TextureView,
    peak_dims: [u32; 3],
    peak_group: BindGroup,
    volume_group: BindGroup,
    light: TextureView,
    light_group: BindGroup,
    /// Only while the smoke is shown.
    cloud: Option<Cloud>,
    /// For slow graphics cards: fewer grains of dye, and new light on the smoke only every few
    /// pictures while the flow runs, and longer strides through it.
    pub economy: bool,
    light_age: u32,
    /// Cells of flow since the cloud was last carried.
    cloud_lag: f32,
    /// What every rotor turned meanwhile.
    swept: [f32; MAX_SPINNERS],
    blank: TextureView,
    domain: Option<Domain>,
    parts: Vec<PartGpu>,
    part_buf: Buffer,
    part_group: BindGroup,
    nodes: Buffer,
    nodes_group: BindGroup,
    smoke_group: BindGroup,
    plan: Option<SmokePlan>,
    /// Fraction of a smoke life, 0..1. f64: it accumulates for hours.
    clock: f64,
    /// Distance the free stream has moved, in reference lengths.
    travelled: f64,
    air_points: Buffer,
    air_ro: BindGroup,
    /// `None` asks for a refill.
    air_plan: Option<AirPlan>,
    air_clock: f64,
    grains: Buffer,
    ports: Buffer,
    has_ports: bool,
    dye_rw: BindGroup,
    dye_ro: BindGroup,
    /// Grains and life the dye was filled in with; `None` asks for a refill.
    dye_plan: Option<(u32, f32)>,
    /// Lives gone by, whole and fraction.
    dye_clock: f64,
    line_points: Buffer,
    /// Particles with weight, only while they are shown.
    falling: Option<drops::Layer>,
    /// The surfaces read their catch from here when there is none.
    no_catch: Buffer,
    /// Whether the graphics memory holds the catch on the surfaces, 8 bytes per cell.
    pub allow_catch: bool,
    /// Friction lines: their points, made when first shown, and whether the solver gives any shear.
    oil: Option<(Buffer, BindGroup, BindGroup)>,
    has_shear: bool,
    /// Only while streamlines are shown.
    mean: Option<Mean>,
    stream_ro: BindGroup,
    lines: Dynamic,
    slices: Dynamic,
    arrows: Dynamic,
    sheet: (Dynamic, u32),
    ink: Dynamic,
    strokes: Dynamic,
    overlay: Option<Overlay>,
}

/// See `Renderer::economy`.
const ECONOMY_GRAINS: u32 = 150_000;
const ECONOMY_LIGHT: u32 = 4;
const ECONOMY_STRIDE: f32 = 1.75;

impl Renderer {
    /// Core WebGPU is enough.
    pub fn required_features(_adapter: &Adapter) -> Features {
        Features::empty()
    }

    /// WebGPU defaults, except that the cell buffer of large domains has to fit
    /// one binding.
    pub fn required_limits(adapter: &Adapter) -> Limits {
        let a = adapter.limits();
        let d = Limits::default();
        Limits {
            max_storage_buffer_binding_size: a.max_storage_buffer_binding_size.max(d.max_storage_buffer_binding_size),
            max_buffer_size: a.max_buffer_size.max(d.max_buffer_size),
            ..d
        }
    }

    pub fn new(dev: &Device, queue: &Queue) -> Renderer {
        let (l, p) = gpu::build(dev);
        Renderer::with(dev, queue, Arc::new(l), Arc::new(p))
    }

    /// Another renderer for a second flow beside this one. It shares the compiled shaders, which
    /// are most of the work of making one.
    pub fn twin(&self) -> Renderer {
        Renderer::with(&self.dev, &self.queue, self.l.clone(), self.p.clone())
    }

    fn with(dev: &Device, queue: &Queue, l: Arc<gpu::Layouts>, p: Arc<gpu::Pipes>) -> Renderer {
        let t = gpu::targets(dev, &l, 64, 64);
        let buffer = |label, size, usage| {
            dev.create_buffer(&BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false })
        };
        let globals = buffer("globals", size_of::<Globals>() as u64, BufferUsages::UNIFORM | BufferUsages::COPY_DST);
        let sampler = dev.create_sampler(&SamplerDescriptor {
            label: Some("linear clamp"),
            mag_filter: FilterMode::Linear,
            min_filter: FilterMode::Linear,
            ..Default::default()
        });
        // Stand-ins until the first `bind_fields`.
        let blank = volume_texture(dev, "blank", [1; 3], TextureUsages::TEXTURE_BINDING);
        let geo = buffer("blank geo", 16, BufferUsages::STORAGE);
        let group0 = group0(dev, &l, &globals, &sampler, &blank, &blank, &geo, &geo);
        let Volume { show, show_group, peak, peak_group, volume_group, light, light_group } = volume_fields(dev, &l, &t, [1; 3], false, &blank);
        let storage = BufferUsages::STORAGE | BufferUsages::COPY_DST;
        let part_buf = buffer("parts", (MAX_PARTS * size_of::<PartU>()) as u64, storage);
        let no_catch = buffer("no catch", 16, storage);
        let part_group = group(dev, &l.parts, &[(0, part_buf.as_entire_binding()), (1, no_catch.as_entire_binding())]);
        let nodes = buffer("smoke nodes", 64, storage);
        let (nodes_group, smoke_group) = smoke_groups(dev, &l, &t, &nodes);
        let air_points = buffer("air grid", 64, storage);
        let air_ro = smoke_groups(dev, &l, &t, &air_points).1;
        let grains = buffer("dye grains", 32, BufferUsages::STORAGE);
        let ports = buffer("dye ports", (DYE_PORTS * size_of::<Port>()) as u64, storage);
        let (dye_rw, dye_ro) = dye_groups(dev, &l, &t, &grains, &ports, &part_buf, &light);
        let lines_pts = buffer("streamline points", (MAX_FILAMENTS * STREAM_POINTS * 16) as u64, storage);
        Renderer {
            stream_ro: group(dev, &l.stream, &[(0, lines_pts.as_entire_binding())]),
            line_points: lines_pts,
            falling: None,
            no_catch,
            allow_catch: true,
            oil: None,
            has_shear: false,
            mean: None,
            lines: Dynamic::new(dev, "lines", 4096),
            slices: Dynamic::new(dev, "slices", 512),
            arrows: Dynamic::new(dev, "arrows", 65536),
            sheet: (Dynamic::new(dev, "analysis sheet", 256), 0),
            ink: Dynamic::new(dev, "analysis fill", 256),
            strokes: Dynamic::new(dev, "analysis lines", 256),
            overlay: None,
            dev: dev.clone(),
            queue: queue.clone(),
            l,
            p,
            t,
            globals,
            sampler,
            group0,
            show,
            show_group,
            peak,
            peak_dims: [1; 3],
            peak_group,
            volume_group,
            light,
            light_group,
            cloud: None,
            economy: false,
            light_age: 0,
            cloud_lag: 0.0,
            swept: [0.0; MAX_SPINNERS],
            blank,
            domain: None,
            parts: vec![],
            part_buf,
            part_group,
            nodes,
            nodes_group,
            smoke_group,
            plan: None,
            clock: 0.0,
            air_points,
            air_ro,
            air_plan: None,
            air_clock: 0.0,
            grains,
            ports,
            has_ports: false,
            dye_rw,
            dye_ro,
            dye_plan: None,
            dye_clock: 0.0,
            travelled: 0.0,
        }
    }

    /// Returns true if `output` is a new view. Zero sizes become one pixel.
    pub fn resize(&mut self, w: u32, h: u32) -> bool {
        let max = self.dev.limits().max_texture_dimension_2d;
        let (w, h) = (w.clamp(1, max), h.clamp(1, max));
        if (w, h) == (self.t.w, self.t.h) {
            return false;
        }
        self.t = gpu::targets(&self.dev, &self.l, w, h);
        self.volume_group = volume_group(&self.dev, &self.l, &self.t, &self.peak, &self.show, &self.light);
        self.rebind_particles();
        true
    }

    fn make_show_group(&self) -> BindGroup {
        show_group(&self.dev, &self.l, &self.show, self.cloud.as_ref().map_or(&self.blank, |c| &c.density[c.now]))
    }

    fn rebind_particles(&mut self) {
        (self.nodes_group, self.smoke_group) = smoke_groups(&self.dev, &self.l, &self.t, &self.nodes);
        self.air_ro = smoke_groups(&self.dev, &self.l, &self.t, &self.air_points).1;
        (self.dye_rw, self.dye_ro) = dye_groups(&self.dev, &self.l, &self.t, &self.grains, &self.ports, &self.part_buf, &self.light);
        if let Some(f) = &mut self.falling {
            f.rebind(&self.dev, &self.l, &self.t, &self.part_buf);
        }
    }

    fn rebind_catch(&mut self) {
        let caught = self.falling.as_ref().map_or(&self.no_catch, |f| &f.caught);
        self.part_group = group(&self.dev, &self.l.parts, &[(0, self.part_buf.as_entire_binding()), (1, caught.as_entire_binding())]);
    }

    /// What the bodies catch of the particles with weight, while these are shown.
    pub fn caught(&self) -> Option<Caught> {
        self.falling.as_ref().map(|f| f.result)
    }

    /// Count anew from the next picture on: the flow has changed.
    pub fn recount_catch(&mut self) {
        if let Some(f) = &mut self.falling {
            f.recount = true;
        }
    }

    /// Release one particle and one weightless grain of air at a point and draw their ways.
    pub fn follow(&mut self, from: Vec3) {
        if let Some(f) = &mut self.falling {
            f.follow(from);
        }
    }

    pub fn unfollow(&mut self) {
        if let Some(f) = &mut self.falling {
            f.unfollow();
        }
    }

    pub fn track(&self) -> Option<&Track> {
        self.falling.as_ref().map(|f| &f.path).filter(|p| !p.heavy.is_empty())
    }

    /// Graphics over the model until the next call. They are not tied to `ViewSettings`.
    pub fn set_overlay(&mut self, overlay: Option<Overlay>) {
        if let Some(o) = &overlay {
            self.sheet.1 = self.sheet.0.fill(&self.dev, &self.queue, &o.sheet);
        }
        self.overlay = overlay;
    }

    pub fn size(&self) -> (u32, u32) {
        (self.t.w, self.t.h)
    }

    pub fn output(&self) -> &TextureView {
        &self.t.out
    }

    /// Rgba8Unorm with COPY_SRC, for screenshots.
    pub fn output_texture(&self) -> &Texture {
        &self.t.out_tex
    }

    /// Upload the meshes. Parts that share an `Arc` with an earlier set keep
    /// their buffers. At most `MAX_PARTS` are used.
    pub fn set_parts(&mut self, parts: &[Part]) {
        self.set_prepared_parts(parts, vec![]);
    }

    /// The same with the vertices of new meshes worked out elsewhere: a large model takes half a second.
    pub fn set_prepared_parts(&mut self, parts: &[Part], mut ready: Prepared) {
        let mut old = std::mem::take(&mut self.parts);
        let before: Vec<Arc<TriMesh>> = old.iter().map(|o| o.mesh.clone()).collect();
        for p in parts.iter().take(MAX_PARTS) {
            let known = old
                .iter()
                .position(|o| Arc::ptr_eq(&o.mesh, &p.mesh))
                .map(|i| old.swap_remove(i));
            let mut g = known.unwrap_or_else(|| {
                let own = ready.iter().position(|r| Arc::ptr_eq(&r.0, &p.mesh)).map(|i| ready.swap_remove(i).1);
                let v = own.unwrap_or_else(|| p.mesh.render_vertices());
                let bytes: &[u8] = bytemuck::cast_slice(&v);
                let fits = !bytes.is_empty() && bytes.len() as u64 <= self.dev.limits().max_buffer_size;
                let buf = fits.then(|| {
                    let b = self.dev.create_buffer(&BufferDescriptor {
                        label: Some(&p.name),
                        size: bytes.len() as u64,
                        usage: BufferUsages::VERTEX | BufferUsages::COPY_DST,
                        mapped_at_creation: false,
                    });
                    self.queue.write_buffer(&b, 0, bytes);
                    b
                });
                let bounds = p.mesh.pos.iter().fold(None, |b: Option<[Vec3; 2]>, v| Some(b.map_or([*v; 2], |[lo, hi]| [lo.min(*v), hi.max(*v)])));
                PartGpu { mesh: p.mesh.clone(), buf, count: v.len() as u32, bounds, object: 0, color: [0.8; 3], own_colors: false }
            });
            g.object = p.object;
            g.color = p.color;
            g.own_colors = p.own_colors && p.mesh.materials.len() > 1;
            self.parts.push(g);
        }
        // A new colour moves no dye.
        if before.len() == self.parts.len() && before.iter().zip(&self.parts).all(|(a, b)| Arc::ptr_eq(a, &b.mesh)) {
            return;
        }
        let ports = dye_ports(&self.parts.iter().map(|p| &*p.mesh).collect::<Vec<_>>());
        self.has_ports = !ports.is_empty();
        self.queue.write_buffer(&self.ports, 0, bytemuck::cast_slice(&ports));
    }

    /// World bounds of the visible parts, for framing and `ViewSettings::fit`.
    pub fn bounds(&self, world: &[Mat4], visible: &[bool]) -> Option<(Vec3, Vec3)> {
        let mut b: Option<(Vec3, Vec3)> = None;
        for (i, p) in self.parts.iter().enumerate() {
            if !visible.get(i).copied().unwrap_or(true) || p.count == 0 {
                continue;
            }
            let m = world.get(i).copied().unwrap_or(Mat4::IDENTITY);
            for v in &p.mesh.pos {
                let q = m.transform_point3(*v);
                let (lo, hi) = b.get_or_insert((q, q));
                (*lo, *hi) = (lo.min(q), hi.max(q));
            }
        }
        b
    }

    /// Attach the solver's outputs; call again for a new solver or domain.
    pub fn bind_fields(&mut self, f: &Fields) {
        let shear = f.shear.filter(|b| b.size() == f.domain.cells() * 8);
        self.has_shear = shear.is_some();
        self.group0 = group0(&self.dev, &self.l, &self.globals, &self.sampler, f.macro_view, f.derived_view, f.geo, shear.unwrap_or(f.geo));
        let dims = f.domain.n.map(|n| n.div_ceil(8).max(1));
        if self.domain.map(|d| (d.n, d.symmetric)) != Some((f.domain.n, f.domain.symmetric)) {
            self.peak_dims = dims;
            let v = volume_fields(&self.dev, &self.l, &self.t, f.domain.n, f.domain.symmetric, &self.blank);
            (self.show, self.show_group) = (v.show, v.show_group);
            (self.peak, self.peak_group, self.volume_group) = (v.peak, v.peak_group, v.volume_group);
            (self.light, self.light_group) = (v.light, v.light_group);
            self.light_age = 0;
            self.rebind_particles();
        }
        if self.domain != Some(f.domain) {
            self.cloud = None;
            self.mean = None;
            self.show_group = self.make_show_group();
            self.plan = None;
            self.dye_plan = None;
            self.air_plan = None;
            self.falling.iter_mut().for_each(drops::Layer::forget);
        }
        self.domain = Some(f.domain);
    }

    /// Release the smoke, the dye and the grid of air anew, filled in along the current flow.
    pub fn reset_smoke(&mut self) {
        self.plan = None;
        self.dye_plan = None;
        self.air_plan = None;
        self.falling.iter_mut().for_each(drops::Layer::forget);
        self.mean = None;
        self.cloud = None;
        self.show_group = self.make_show_group();
    }

    pub fn render(&mut self, enc: &mut CommandEncoder, f: &Frame) {
        let v = f.view;
        let (w, h) = (self.t.w, self.t.h);
        let aspect = w as f32 / h as f32;
        let flow = self.domain.is_some();
        let d = self.domain.unwrap_or(Domain {
            n: [1; 3],
            dx: 1.0,
            origin: vec3(-1.0, -1.0, 0.0),
            symmetric: false,
            ground: false,
            ref_len: 1.0,
        });
        let (lo, hi) = world_box(&d);
        let l = d.ref_len.max(1e-6);
        let smoke_on = flow && v.smoke.on && v.smoke.strength > 0.0;
        let dye_on = flow && v.dye.on && v.dye.strength > 0.0 && self.has_ports;
        let stream_on = flow && v.streamlines.on;
        let air_on = flow && v.air_grid.on && v.air_grid.strength > 0.0;
        let oil_on = flow && self.has_shear && v.body.show && v.body.friction_lines && self.has_ports;
        let vort_on = flow && v.vortices.on && v.vortices.opacity > 0.0;
        let bloom_on = v.post.bloom > 0.0;
        // Turning blades disturb neither the averages of the flow nor what the walls catch.
        let is_blade = |i: usize| f.spinners.iter().any(|s| s.part == i);
        let still: Vec<Mat4> = f.world.iter().enumerate().map(|(i, m)| if is_blade(i) { Mat4::IDENTITY } else { *m }).collect();
        let walls: Vec<bool> = match f.spinners {
            [] => f.visible.to_vec(),
            _ => (0..self.parts.len()).map(|i| f.visible.get(i).copied().unwrap_or(true) && !is_blade(i)).collect(),
        };
        let outline = f.selected.is_some_and(|s| {
            self.parts.iter().enumerate().any(|(i, p)| p.object == s && f.visible.get(i).copied().unwrap_or(true))
        });

        let div = gpu::volume_div(w, h);
        if vort_on && self.t.set_volume_div(&self.dev, &self.l, div) {
            self.rebind_particles();
        }

        // Smoke bookkeeping: `advance` cells of flow, or a whole life at once
        // to fill the tunnel after a change of layout.
        let life = smoke_life(&d);
        let mut advance = if f.flow_cells.is_finite() { f.flow_cells.max(0.0) } else { 0.0 };
        self.travelled = (self.travelled + (advance * d.dx / l) as f64) % 9000.0;
        let plan = smoke_plan(&v.smoke, &v.rake, &d);
        if smoke_on {
            self.clock = (self.clock + (advance / life) as f64).fract();
            if self.plan != Some(plan) {
                self.plan = Some(plan);
                advance = life;
                let size = (plan.filaments * plan.strands * plan.nodes) as u64 * 16;
                if size > self.nodes.size() || size < self.nodes.size() / 4 {
                    self.nodes = self.dev.create_buffer(&BufferDescriptor {
                        label: Some("smoke nodes"),
                        size,
                        usage: BufferUsages::STORAGE,
                        mapped_at_creation: false,
                    });
                    (self.nodes_group, self.smoke_group) = smoke_groups(&self.dev, &self.l, &self.t, &self.nodes);
                }
            }
        } else {
            // Stale once the flow moves on without it.
            self.plan = None;
        }
        let air = air_plan(&v.air_grid, &d);
        let mut air_advance = if f.flow_cells.is_finite() { f.flow_cells.max(0.0) } else { 0.0 };
        if air_on {
            self.air_clock = (self.air_clock + (air_advance / air.life) as f64).fract();
            if self.air_plan != Some(air) {
                self.air_plan = Some(air);
                air_advance = air.life;
                let size = (air.cols * air.rows()) as u64 * 16;
                if size != self.air_points.size() {
                    self.air_points = self.dev.create_buffer(&BufferDescriptor {
                        label: Some("air grid"),
                        size,
                        usage: BufferUsages::STORAGE | BufferUsages::COPY_SRC,
                        mapped_at_creation: false,
                    });
                    self.rebind_particles();
                }
            }
        } else {
            self.air_plan = None;
        }
        let drops_on = flow && v.drops.on;
        let show_catch = drops_on && self.allow_catch && v.body.show && v.body.color == BodyColor::Catch;
        let drops_advance = if f.flow_cells.is_finite() { f.flow_cells.max(0.0) } else { 0.0 };
        let mut falling = None;
        if drops_on {
            let new = self.falling.is_none();
            let layer = self.falling.get_or_insert_with(|| drops::Layer::new(&self.dev, &self.l, &self.t, &self.part_buf));
            layer.poll();
            let (work, rebind) = layer.prepare(
                (&self.dev, &self.queue),
                &d,
                &self.parts,
                (&still, &walls),
                f.drops,
                drops_advance,
                self.economy,
                show_catch,
            );
            falling = Some(work);
            if new || rebind {
                layer.rebind(&self.dev, &self.l, &self.t, &self.part_buf);
                self.rebind_catch();
            }
        } else if self.falling.take().is_some() {
            self.rebind_catch();
        }
        let drops_u = falling.as_ref().map_or([Vec4::ZERO; 6], |w| {
            let mut u = w.uniforms;
            u[5].w = v.drops.kind as u32 as f32;
            u
        });
        // The cloud moves by whole cells: many tiny steps would blur it. What is left over is
        // made up for when it is shown.
        let cloud_on = vort_on && v.vortices.mode == VortexMode::Smoke;
        let mut carry = 0.0;
        let mut swept = [0.0; MAX_SPINNERS];
        if cloud_on {
            self.swept.iter_mut().zip(f.spinners).for_each(|(sum, s)| *sum += s.turned.abs());
            if self.cloud.is_none() {
                self.cloud = Some(Cloud::new(&self.dev, &self.l, d.n));
                self.cloud_lag = 0.0;
                self.show_group = self.make_show_group();
            }
            self.cloud_lag += if f.flow_cells.is_finite() { f.flow_cells.max(0.0) } else { 0.0 };
            if self.cloud_lag >= CLOUD_STEP {
                carry = self.cloud_lag.min(4.0);
                self.cloud_lag = 0.0;
                swept = std::mem::take(&mut self.swept);
            }
        } else if self.cloud.take().is_some() {
            // It would be stale when it is wanted again, and it is large.
            self.show_group = self.make_show_group();
        }
        // The mean flow, for the streamlines and the grid of air.
        let mut blend = 0.0;
        if stream_on || air_on {
            let steps = if f.flow_cells.is_finite() { f.flow_cells.max(0.0) } else { 0.0 };
            if let Some(m) = &mut self.mean {
                let way = |cells: f32| cells * d.dx / l;
                m.age += way(steps);
                m.owed += way(steps);
                m.still += way(steps);
                if steps > 0.0 && m.world != still {
                    m.world.clone_from(&still);
                    m.still = 0.0;
                }
                // Around a moving body an old average would show where it has been.
                let time = match air_on {
                    true if m.still < MEAN_TIME_MOVING => MEAN_TIME_MOVING,
                    true => MEAN_TIME_AIR,
                    false => MEAN_TIME,
                };
                // Not more often than the grid needs it: this pass goes over all cells.
                if m.owed > 0.0 && (!air_on || m.owed >= way(1.0)) {
                    // A young average weighs everything it has seen alike.
                    blend = (1.0 - (-m.owed / time).exp()).max(if air_on { m.owed / m.age } else { 0.0 });
                    m.owed = 0.0;
                }
            } else {
                self.mean = Some(Mean::new(&self.dev, &self.l, d.n, &self.line_points, &still));
                blend = 1.0;
            }
        } else {
            self.mean = None;
        }
        // The dye keeps the same books.
        let grains = v.dye.grains.clamp(50_000, if self.economy { ECONOMY_GRAINS } else { 3_000_000 });
        let dye_life = (d.n[0] as f32 * 1.2 * v.dye.length.clamp(0.1, 1.5)).max(8.0);
        let mut dye_advance = if f.flow_cells.is_finite() { f.flow_cells.max(0.0) } else { 0.0 };
        if dye_on {
            self.dye_clock = (self.dye_clock + (dye_advance / dye_life) as f64) % 1024.0;
            if self.dye_plan != Some((grains, dye_life)) {
                self.dye_plan = Some((grains, dye_life));
                dye_advance = dye_life;
                let size = grains as u64 * 32;
                if size != self.grains.size() {
                    self.grains = self.dev.create_buffer(&BufferDescriptor {
                        label: Some("dye grains"),
                        size,
                        usage: BufferUsages::STORAGE,
                        mapped_at_creation: false,
                    });
                    self.rebind_particles();
                }
            }
        } else {
            self.dye_plan = None;
        }
        let filaments = if smoke_on { plan.filaments } else { v.rake.count.clamp(1, MAX_FILAMENTS) };

        let c = &f.camera;
        let half = (c.fov_deg.clamp(5.0, 120.0).to_radians() * 0.5).tan();
        let s = [&v.slices.x, &v.slices.y, &v.slices.z];
        let on = |i: usize| flow && s[i].on && s[i].opacity > 0.0 && s[i].pos > lo[i] && s[i].pos < hi[i];
        let slice_op = Vec3::from_array([0, 1, 2].map(|i| if on(i) { s[i].opacity.clamp(0.0, 1.0) } else { 0.0 }));
        let rake_pos = v.rake.pos.clamp(lo + d.dx, hi - d.dx);
        let period = {
            // A round grid pitch that suits the size of the scene.
            let raw = if flow { (hi - lo).max_element() / 24.0 } else { 0.25 };
            let p = 10f32.powf(raw.log10().floor());
            p * [1.0, 2.5, 5.0, 10.0].into_iter().min_by(|a, b| (a - raw / p).abs().total_cmp(&(b - raw / p).abs())).unwrap()
        };
        let g = Globals {
            vp: c.view_proj(aspect),
            eye: c.eye().extend(2.0 * half / h as f32),
            right: c.right().extend(half * aspect),
            up: c.up().extend(half),
            fwd: c.forward().extend(c.near()),
            lo: lo.extend(d.dx),
            hi: hi.extend(flow as u32 as f32),
            origin: d.origin.extend(d.symmetric as u32 as f32),
            n: vec3(d.n[0] as f32, d.n[1] as f32, d.n[2] as f32).extend(l),
            res: Vec4::new(w as f32, h as f32, 1.0 / w as f32, 1.0 / h as f32),
            slice_pos: vec3(s[0].pos, s[1].pos, s[2].pos).extend(v.slices.contours.clamp(0.0, 1.0)),
            slice_op: slice_op.extend(v.slices.fade_neutral.clamp(0.0, 1.0)),
            slice_field: vec3(s[0].field as u32 as f32, s[1].field as u32 as f32, s[2].field as u32 as f32)
                .extend(v.slices.vorticity_range.max(1e-3)),
            rake: rake_pos.extend(v.rake.rows.clamp(1, 64).min(filaments) as f32),
            rake_size: Vec4::new(v.rake.height, v.rake.width, filaments as f32, plan.strands as f32),
            smoke: Vec4::new(plan.nodes as f32, life, self.clock as f32, advance),
            smoke2: Vec4::new(
                v.smoke.radius.clamp(1e-4, 1.0) * l,
                v.smoke.strength.clamp(0.0, 4.0),
                v.smoke.tint as u32 as f32,
                (smoke_on && v.smoke.inlet) as u32 as f32,
            ),
            stream: Vec4::new(
                STREAM_POINTS as f32,
                v.streamlines.radius.clamp(1e-4, 1.0) * l,
                v.streamlines.pulse.clamp(0.0, 1.0),
                self.travelled as f32,
            ),
            vort: Vec4::new(
                v.vortices.threshold.max(1e-3),
                v.vortices.opacity.clamp(0.0, 1.0),
                if cloud_on { 0.02 } else { v.vortices.fog_floor.max(0.0) },
                match v.vortices.mode {
                    _ if !vort_on => 0.0,
                    VortexMode::Surface => 1.0,
                    VortexMode::Vapour => 2.0,
                    VortexMode::Smoke => 3.0,
                },
            ),
            vort2: Vec4::new(v.vortices.weak.clamp(0.0, 1.0), v.vortices.tint.clamp(0.0, 1.0), if self.economy { ECONOMY_STRIDE } else { 1.0 }, 0.0),
            cloud: Vec4::new(carry, self.cloud_lag, (-carry / (3.0 * d.n[0] as f32)).exp(), blend),
            dye: Vec4::new(grains as f32, dye_life, self.dye_clock.fract() as f32, dye_advance),
            dye2: Vec4::new(
                v.dye.strength.clamp(0.0, 4.0) * DYE_DEPTH * 1e6 / grains as f32,
                DYE_SIZE * d.dx,
                v.dye.color as u32 as f32,
                self.dye_clock.floor() as f32,
            ),
            post: Vec4::new(v.post.exposure.max(0.0), v.post.bloom.max(0.0), v.post.vignette.clamp(0.0, 1.0), outline as u32 as f32),
            oil: Vec4::new(f.friction_range.max(1e-9), self.has_shear as u32 as f32, OIL_LINES as f32, OIL_POINTS as f32),
            misc: Vec4::new(match v.body.color {
                BodyColor::Friction if !self.has_shear => 0.0,
                BodyColor::Catch if !show_catch => 0.0,
                c => c as u32 as f32,
            }, lo.y, d.ground as u32 as f32, period),
            air: [
                Vec4::new(air.cols as f32, air.rows() as f32, self.air_clock as f32, air_advance),
                Vec4::new(air.fine, air.sub as f32, air.life, air.upright as f32),
                air.at,
                Vec4::new(v.air_grid.strength.clamp(0.0, 1.0), 0.16 * v.air_grid.strength.clamp(0.0, 1.0), 0.0, 0.0),
            ],
            drops: drops_u,
            colors: v.palette.uniforms(),
            wind: Vec4::new(f.wind, f.spinners.len().min(MAX_SPINNERS) as f32, 0.0, 0.0),
            spinners: {
                let mut out = [Vec4::ZERO; 3 * MAX_SPINNERS];
                for ((s, swept), out) in f.spinners.iter().zip(swept).zip(out.chunks_exact_mut(3)) {
                    let gap = std::f32::consts::TAU / s.blades.max(1) as f32;
                    out.copy_from_slice(&[s.centre.extend(s.radius), s.axis.extend(gap), s.blade.extend(swept)]);
                }
                out
            },
        };
        self.queue.write_buffer(&self.globals, 0, bytemuck::bytes_of(&g));

        let mut pu = [PartU::zeroed(); MAX_PARTS];
        let mut drawn: Vec<usize> = vec![];
        for (i, p) in self.parts.iter().enumerate() {
            let m = f.world.get(i).copied().unwrap_or(Mat4::IDENTITY);
            // Part colours are picked on screen, so they are sRGB.
            let color = Vec3::from(p.color.map(|c| c.clamp(0.0, 1.0).powf(2.2)));
            let visible = f.visible.get(i).copied().unwrap_or(true);
            let plain = Material::default();
            let look = Vec4::new(p.own_colors as u32 as f32, plain.rough, plain.metal, is_blade(i) as u32 as f32);
            pu[i] = PartU { m, color: color.extend(visible as u32 as f32), look };
            if v.body.show && p.buf.is_some() && visible {
                drawn.push(i);
            }
        }
        self.queue.write_buffer(&self.part_buf, 0, bytemuck::cast_slice(&pu));

        let mut lines: Vec<[Vec4; 3]> = vec![];
        if flow && v.studio.tunnel {
            box_lines(lo, hi, &mut lines);
        }
        for i in 0..3 {
            // A thin frame shows where a mostly transparent plane is.
            if slice_op[i] > 0.0 {
                let (mut a, mut b) = (lo, hi);
                (a[i], b[i]) = (s[i].pos, s[i].pos);
                box_lines(a, b, &mut lines);
            }
        }
        if v.studio.rake && ((smoke_on && !v.smoke.inlet) || stream_on) {
            let (r, n) = (&v.rake, g.rake.w as u32);
            for i in 0..n {
                let y = if n > 1 { r.height * (i as f32 / (n - 1) as f32 - 0.5) } else { 0.0 };
                let e = |z: f32| (rake_pos + vec3(0.0, y, z * (0.5 * r.width + 0.04 * l))).clamp(lo, hi);
                lines.push([e(-1.0).extend(1.0), e(1.0).extend(0.0), Vec4::new(0.45, 0.55, 0.66, 0.45)]);
            }
        }
        let lines = self.lines.fill(&self.dev, &self.queue, &lines);
        let mut quads = vec![];
        sort_slices(&s.map(|s| s.pos), &slice_op.to_array(), c.eye(), lo, hi, 0, &mut quads);
        let quads = self.slices.fill(&self.dev, &self.queue, &quads);
        let mut arrows = vec![];
        if v.arrows.show {
            for a in f.arrows {
                arrow_mesh(a, c, h as f32, v.arrows.size.clamp(0.1, 10.0), &mut arrows);
            }
        }
        let arrows = self.arrows.fill(&self.dev, &self.queue, &arrows);
        // Widths and heads depend on the camera, so these are laid out for every picture.
        let (mut ink, mut strokes) = (vec![], vec![]);
        if let Some(o) = &self.overlay {
            ink.extend_from_slice(&o.fill);
            stroke_mesh(&o.strokes, c, h as f32, &mut ink, &mut strokes);
        }
        if let Some(t) = self.track() {
            let ways = [(&t.air, TRACK_COLORS[1]), (&t.heavy, TRACK_COLORS[0])].map(|(way, color)| track_strokes(way, color));
            stroke_mesh(&ways.concat(), c, h as f32, &mut ink, &mut strokes);
        }
        let ink = self.ink.fill(&self.dev, &self.queue, &ink);
        let strokes = self.strokes.fill(&self.dev, &self.queue, &strokes);
        let sheet = if self.overlay.is_some() { self.sheet.1 } else { 0 };
        let is_glass = |i: usize| self.overlay.as_ref().is_some_and(|o| o.glass.get(i) == Some(&true));
        let draw_overlay = |p: &mut RenderPass| {
            for (count, buf, [seen, hidden], quad) in [
                (ink, &self.ink.buf, [&self.p.ink, &self.p.ink_hidden], false),
                (strokes, &self.strokes.buf, [&self.p.line, &self.p.line_hidden], true),
            ] {
                if count == 0 {
                    continue;
                }
                p.set_vertex_buffer(0, buf.slice(..));
                for pipe in [hidden, seen] {
                    p.set_pipeline(pipe);
                    if quad { p.draw(0..4, 0..count) } else { p.draw(0..count, 0..1) }
                }
            }
        };

        let draw_air = |p: &mut RenderPass| {
            if air_on {
                p.set_bind_group(1, &self.air_ro, &[]);
                p.set_pipeline(&self.p.air_fill);
                p.draw(0..4, 0..air.cols * (air.rows() - 1));
                for pipe in [&self.p.air_hidden, &self.p.air] {
                    p.set_pipeline(pipe);
                    p.draw(0..4, 0..air.links());
                }
            }
        };

        let air_moves = air_on && air_advance > 0.0;
        if oil_on && self.oil.is_none() {
            let size = (OIL_LINES * OIL_POINTS) as u64 * 16;
            let b = self.dev.create_buffer(&BufferDescriptor { label: Some("friction lines"), size, usage: BufferUsages::STORAGE | BufferUsages::COPY_SRC, mapped_at_creation: false });
            let trace = [(0, b.as_entire_binding()), (1, self.ports.as_entire_binding()), (2, self.part_buf.as_entire_binding())];
            let (trace, show) = (group(&self.dev, &self.l.dye_rw, &trace), group(&self.dev, &self.l.stream, &[(0, b.as_entire_binding())]));
            self.oil = Some((b, trace, show));
        }
        if (smoke_on && advance > 0.0) || oil_on || air_moves || dye_on || stream_on || vort_on {
            let mut p = enc.begin_compute_pass(&ComputePassDescriptor { label: Some("flow particles"), timestamp_writes: None });
            p.set_bind_group(0, &self.group0, &[]);
            if smoke_on && advance > 0.0 {
                p.set_pipeline(&self.p.cs_smoke);
                p.set_bind_group(1, &self.nodes_group, &[]);
                p.dispatch_workgroups((plan.filaments * plan.strands * plan.nodes).div_ceil(64), 1, 1);
            }
            if let Some((_, lines, _)) = self.oil.as_ref().filter(|_| oil_on) {
                p.set_pipeline(&self.p.cs_oil);
                p.set_bind_group(1, lines, &[]);
                p.dispatch_workgroups(OIL_LINES.div_ceil(64), 1, 1);
            }
            if dye_on {
                p.set_pipeline(&self.p.cs_dye);
                p.set_bind_group(1, &self.dye_rw, &[]);
                p.dispatch_workgroups(grains.div_ceil(64), 1, 1);
            }
            if let Some(m) = &mut self.mean {
                if blend > 0.0 {
                    p.set_pipeline(&self.p.cs_mean);
                    p.set_bind_group(1, &m.add[m.now], &[]);
                    p.dispatch_workgroups(d.n[0].div_ceil(8), d.n[1].div_ceil(8), d.n[2].div_ceil(4));
                    m.now ^= 1;
                }
                if stream_on {
                    p.set_pipeline(&self.p.cs_stream);
                    p.set_bind_group(1, &m.trace[m.now], &[]);
                    p.dispatch_workgroups(filaments.div_ceil(8), 1, 1);
                }
                if air_moves {
                    let mean = BindingResource::TextureView(&m.field[m.now]);
                    let bind = group(&self.dev, &self.l.lines_rw, &[(0, self.air_points.as_entire_binding()), (1, mean)]);
                    p.set_pipeline(&self.p.cs_air);
                    p.set_bind_group(1, &bind, &[]);
                    // Rows of 65536 points, because a dispatch is limited to 65535 groups.
                    let n = air.cols * air.rows();
                    p.dispatch_workgroups(n.min(65536).div_ceil(64), n.div_ceil(65536), 1);
                }
            }
            if carry > 0.0
                && let Some(c) = &mut self.cloud
            {
                p.set_pipeline(&self.p.cs_guess);
                p.set_bind_group(1, &c.guess[c.now], &[]);
                p.dispatch_workgroups(d.n[0].div_ceil(8), d.n[1].div_ceil(8), d.n[2].div_ceil(4));
                p.set_pipeline(&self.p.cs_carry);
                p.set_bind_group(1, &c.carry[c.now], &[]);
                p.dispatch_workgroups(d.n[0].div_ceil(8), d.n[1].div_ceil(8), d.n[2].div_ceil(4));
                c.now ^= 1;
                self.show_group = show_group(&self.dev, &self.l, &self.show, &c.density[c.now]);
            }
            // The dye is lit through the same clouds.
            if vort_on || dye_on {
                p.set_pipeline(&self.p.cs_show);
                p.set_bind_group(1, &self.show_group, &[]);
                p.dispatch_workgroups(d.n[0].div_ceil(8), d.n[1].div_ceil(8), d.n[2].div_ceil(4));
                p.set_pipeline(&self.p.cs_peak);
                p.set_bind_group(1, &self.peak_group, &[]);
                let [x, y, z] = self.peak_dims.map(|n| n.div_ceil(4));
                p.dispatch_workgroups(x, y, z);
                if !self.economy || self.light_age % ECONOMY_LIGHT == 0 || f.flow_cells == 0.0 {
                    p.set_pipeline(&self.p.cs_light);
                    p.set_bind_group(1, &self.light_group, &[]);
                    let [x, y, z] = light_dims(d.n, d.symmetric).map(|n| n.div_ceil(4));
                    p.dispatch_workgroups(x, y, z);
                }
                self.light_age = self.light_age.wrapping_add(1);
            }
        }

        if let (Some(w), Some(f)) = (&falling, &mut self.falling) {
            f.clear(enc, w);
            {
                let mut p = enc.begin_compute_pass(&ComputePassDescriptor { label: Some("drops"), timestamp_writes: None });
                p.set_bind_group(0, &self.group0, &[]);
                f.compute(&mut p, &self.p, w, drops_advance);
            }
            f.read(enc);
        }

        let draw_drops = |p: &mut RenderPass| {
            if let (Some(w), Some(f)) = (&falling, &self.falling) {
                p.set_pipeline(&self.p.drops);
                p.set_bind_group(1, &f.ro, &[]);
                p.draw(0..4, 0..w.shown);
            }
        };

        let t = &self.t;
        // A second pass is only needed for what samples the depth buffer.
        let second = vort_on || smoke_on || dye_on;
        {
            let mut p = enc.begin_render_pass(&RenderPassDescriptor {
                label: Some("solids"),
                color_attachments: &[Some(RenderPassColorAttachment {
                    view: &t.color_ms,
                    depth_slice: None,
                    resolve_target: (!second).then_some(&t.hdr),
                    ops: Operations {
                        load: LoadOp::Clear(Color::BLACK),
                        store: if second { StoreOp::Store } else { StoreOp::Discard },
                    },
                })],
                depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                    view: &t.depth,
                    depth_ops: Some(Operations { load: LoadOp::Clear(0.0), store: StoreOp::Store }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            p.set_bind_group(0, &self.group0, &[]);
            p.set_pipeline(&self.p.background);
            p.draw(0..3, 0..1);
            p.set_bind_group(1, &self.part_group, &[]);
            p.set_pipeline(&self.p.body);
            for &i in drawn.iter().filter(|i| !is_glass(**i)) {
                let g = &self.parts[i];
                p.set_vertex_buffer(0, g.buf.as_ref().unwrap().slice(..));
                p.draw(0..g.count, i as u32..i as u32 + 1);
            }
            if sheet > 0 {
                p.set_pipeline(&self.p.sheet);
                p.set_vertex_buffer(0, self.sheet.0.buf.slice(..));
                p.draw(0..sheet, 0..1);
            }
            if let Some((_, _, lines)) = self.oil.as_ref().filter(|_| oil_on) {
                p.set_pipeline(&self.p.oil);
                p.set_bind_group(1, lines, &[]);
                p.draw(0..4, 0..OIL_LINES * OIL_POINTS);
            }
            if arrows > 0 {
                p.set_pipeline(&self.p.arrow);
                p.set_vertex_buffer(0, self.arrows.buf.slice(..));
                p.draw(0..arrows, 0..1);
            }
            if v.studio.grid {
                p.set_pipeline(&self.p.floor);
                p.draw(0..4, 0..1);
            }
            if lines > 0 {
                p.set_pipeline(&self.p.line);
                p.set_vertex_buffer(0, self.lines.buf.slice(..));
                p.draw(0..4, 0..lines);
            }
            if stream_on {
                p.set_pipeline(&self.p.stream);
                p.set_bind_group(1, &self.stream_ro, &[]);
                p.draw(0..4, 0..filaments * STREAM_POINTS);
            }
            if quads > 0 {
                p.set_pipeline(&self.p.slice);
                p.set_vertex_buffer(0, self.slices.buf.slice(..));
                p.draw(0..4, 0..quads);
            }
            if arrows > 0 {
                p.set_pipeline(&self.p.arrow_ghost);
                p.set_vertex_buffer(0, self.arrows.buf.slice(..));
                p.draw(0..arrows, 0..1);
            }
            if drawn.iter().any(|i| is_glass(*i)) {
                p.set_bind_group(1, &self.part_group, &[]);
                p.set_pipeline(&self.p.glass);
                for &i in drawn.iter().filter(|i| is_glass(**i)) {
                    let g = &self.parts[i];
                    p.set_vertex_buffer(0, g.buf.as_ref().unwrap().slice(..));
                    p.draw(0..g.count, i as u32..i as u32 + 1);
                }
            }
            if !second {
                draw_drops(&mut p);
                draw_air(&mut p);
                draw_overlay(&mut p);
            }
        }
        if vort_on {
            let att = |view| {
                Some(RenderPassColorAttachment {
                    view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: Operations { load: LoadOp::Clear(Color::TRANSPARENT), store: StoreOp::Store },
                })
            };
            let mut p = enc.begin_render_pass(&RenderPassDescriptor {
                label: Some("vortices"),
                color_attachments: &[att(&t.vol), att(&t.hit)],
                ..Default::default()
            });
            p.set_bind_group(0, &self.group0, &[]);
            p.set_bind_group(1, &self.volume_group, &[]);
            p.set_pipeline(&self.p.volume);
            p.draw(0..3, 0..1);
        }
        if dye_on {
            let att = |view| {
                Some(RenderPassColorAttachment {
                    view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: Operations { load: LoadOp::Clear(Color::TRANSPARENT), store: StoreOp::Store },
                })
            };
            let mut p = enc.begin_render_pass(&RenderPassDescriptor {
                label: Some("dye"),
                color_attachments: &[att(&t.dye[0]), att(&t.dye[1])],
                ..Default::default()
            });
            p.set_bind_group(0, &self.group0, &[]);
            p.set_bind_group(1, &self.dye_ro, &[]);
            p.set_pipeline(&self.p.dye);
            p.draw(0..4, 0..grains);
        }
        if second {
            let mut p = enc.begin_render_pass(&RenderPassDescriptor {
                label: Some("translucent"),
                color_attachments: &[Some(RenderPassColorAttachment {
                    view: &t.color_ms,
                    depth_slice: None,
                    resolve_target: Some(&t.hdr),
                    ops: Operations { load: LoadOp::Load, store: StoreOp::Discard },
                })],
                // Read-only, so the composite can sample it at the same time.
                depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                    view: &t.depth,
                    depth_ops: None,
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            p.set_bind_group(0, &self.group0, &[]);
            if vort_on {
                p.set_pipeline(&self.p.composite);
                p.set_bind_group(1, &t.composite, &[]);
                p.draw(0..3, 0..1);
            }
            if dye_on {
                p.set_pipeline(&self.p.dye_over);
                p.set_bind_group(1, &t.dye_over, &[]);
                p.draw(0..3, 0..1);
            }
            if smoke_on {
                p.set_pipeline(&self.p.smoke);
                p.set_bind_group(1, &self.smoke_group, &[]);
                p.draw(0..4, 0..plan.filaments * plan.strands * plan.nodes);
            }
            draw_drops(&mut p);
            draw_air(&mut p);
            draw_overlay(&mut p);
        }
        if outline {
            let mut p = enc.begin_render_pass(&RenderPassDescriptor {
                label: Some("selection"),
                color_attachments: &[Some(RenderPassColorAttachment {
                    view: &t.mask_ms,
                    depth_slice: None,
                    resolve_target: Some(&t.mask),
                    ops: Operations { load: LoadOp::Clear(Color::BLACK), store: StoreOp::Discard },
                })],
                ..Default::default()
            });
            p.set_bind_group(0, &self.group0, &[]);
            p.set_bind_group(1, &self.part_group, &[]);
            p.set_pipeline(&self.p.mask);
            for &i in drawn.iter().filter(|i| Some(self.parts[**i].object) == f.selected) {
                let g = &self.parts[i];
                p.set_vertex_buffer(0, g.buf.as_ref().unwrap().slice(..));
                p.draw(0..g.count, i as u32..i as u32 + 1);
            }
        }
        let post = |enc: &mut CommandEncoder, label, pipe: &RenderPipeline, bind: &BindGroup, to: &TextureView, load| {
            let mut p = enc.begin_render_pass(&RenderPassDescriptor {
                label: Some(label),
                color_attachments: &[Some(RenderPassColorAttachment {
                    view: to,
                    depth_slice: None,
                    resolve_target: None,
                    ops: Operations { load, store: StoreOp::Store },
                })],
                ..Default::default()
            });
            p.set_bind_group(0, &self.group0, &[]);
            p.set_bind_group(1, bind, &[]);
            p.set_pipeline(pipe);
            p.draw(0..3, 0..1);
        };
        if bloom_on {
            let clear = LoadOp::Clear(Color::BLACK);
            post(enc, "bloom bright", &self.p.bright, &t.post[0], &t.bloom[0], clear);
            for i in 1..gpu::BLOOM_LEVELS {
                post(enc, "bloom down", &self.p.down, &t.post[i], &t.bloom[i], clear);
            }
            for i in (1..gpu::BLOOM_LEVELS).rev() {
                post(enc, "bloom up", &self.p.up, &t.post[i + 1], &t.bloom[i - 1], LoadOp::Load);
            }
        }
        post(enc, "final", &self.p.last, &t.last, &t.out, LoadOp::Clear(Color::BLACK));
    }
}

fn volume_texture(dev: &Device, label: &str, n: [u32; 3], usage: TextureUsages) -> TextureView {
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

fn group0(dev: &Device, l: &gpu::Layouts, globals: &Buffer, s: &Sampler, m: &TextureView, d: &TextureView, geo: &Buffer, shear: &Buffer) -> BindGroup {
    group(
        dev,
        &l.globals,
        &[
            (0, globals.as_entire_binding()),
            (1, BindingResource::Sampler(s)),
            (2, BindingResource::TextureView(m)),
            (3, BindingResource::TextureView(d)),
            (4, geo.as_entire_binding()),
            (5, shear.as_entire_binding()),
        ],
    )
}

fn volume_group(dev: &Device, l: &gpu::Layouts, t: &gpu::Targets, peak: &TextureView, show: &TextureView, light: &TextureView) -> BindGroup {
    let view = |v| BindingResource::TextureView(v);
    group(dev, &l.volume, &[(0, view(peak)), (1, view(&t.depth)), (4, view(show)), (5, view(light))])
}

struct Volume {
    show: TextureView,
    show_group: BindGroup,
    peak: TextureView,
    peak_group: BindGroup,
    volume_group: BindGroup,
    light: TextureView,
    light_group: BindGroup,
}

/// Size of the light volume: half the grid, over both mirror halves.
fn light_dims(n: [u32; 3], symmetric: bool) -> [u32; 3] {
    [n[0], n[1], if symmetric { 2 * n[2] } else { n[2] }].map(|n| n.div_ceil(2))
}

fn show_group(dev: &Device, l: &gpu::Layouts, show: &TextureView, cloud: &TextureView) -> BindGroup {
    group(dev, &l.show_w, &[(0, BindingResource::TextureView(show)), (1, BindingResource::TextureView(cloud))])
}

/// Time over which the streamlines average the flow, in reference lengths of wind.
const MEAN_TIME: f32 = 0.7;
/// The same while the grid of air is shown, whose lines remember every gust they passed through.
const MEAN_TIME_AIR: f32 = 1.5;
/// And while a body moves.
const MEAN_TIME_MOVING: f32 = 0.3;

/// Running average of the velocity, two generations.
struct Mean {
    now: usize,
    add: [BindGroup; 2],
    trace: [BindGroup; 2],
    field: [TextureView; 2],
    /// Wind since the start, since the last addition and since a body moved, in reference lengths.
    age: f32,
    owed: f32,
    still: f32,
    world: Vec<Mat4>,
}

impl Mean {
    fn new(dev: &Device, l: &gpu::Layouts, n: [u32; 3], points: &Buffer, world: &[Mat4]) -> Mean {
        let usage = TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING;
        let t = ["mean 0", "mean 1"].map(|label| volume_texture(dev, label, n, usage));
        let v = |i: usize| BindingResource::TextureView(&t[i]);
        Mean {
            now: 0,
            add: [0, 1].map(|i| group(dev, &l.mean_w, &[(0, v(i)), (1, v(1 - i))])),
            trace: [0, 1].map(|i| group(dev, &l.lines_rw, &[(0, points.as_entire_binding()), (1, v(i))])),
            age: 0.0,
            owed: 0.0,
            still: 0.0,
            world: world.to_vec(),
            field: t.clone(),
        }
    }
}

/// Friction lines on all bodies together, and points on each.
const OIL_LINES: u32 = 5000;
const OIL_POINTS: u32 = 12;

/// Cells of flow between two moves of the cloud.
const CLOUD_STEP: f32 = 1.2;

/// Smoke density on the grid of the flow, two generations and a scratch copy.
struct Cloud {
    density: [TextureView; 2],
    now: usize,
    guess: [BindGroup; 2],
    carry: [BindGroup; 2],
}

impl Cloud {
    fn new(dev: &Device, l: &gpu::Layouts, n: [u32; 3]) -> Cloud {
        // New textures are zero: clean air.
        let make = |label| volume_texture(dev, label, n, TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING);
        let (density, scratch) = ([make("cloud 0"), make("cloud 1")], make("cloud guess"));
        let bind = |old: &TextureView, guess: &TextureView, next: &TextureView| {
            let v = |v| BindingResource::TextureView(v);
            group(dev, &l.cloud_w, &[(0, v(old)), (1, v(guess)), (2, v(next))])
        };
        Cloud {
            guess: [0, 1].map(|i| bind(&density[i], &density[i], &scratch)),
            carry: [0, 1].map(|i| bind(&density[i], &scratch, &density[1 - i])),
            density,
            now: 0,
        }
    }
}

/// What the vortices are marched through, for a domain of `n` cells.
fn volume_fields(dev: &Device, l: &gpu::Layouts, t: &gpu::Targets, n: [u32; 3], symmetric: bool, blank: &TextureView) -> Volume {
    let usage = TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING;
    let show = volume_texture(dev, "show", n, usage);
    let peak = volume_texture(dev, "peak", n.map(|n| n.div_ceil(8).max(1)), usage);
    let light = volume_texture(dev, "light", light_dims(n, symmetric), usage);
    let view = |v| BindingResource::TextureView(v);
    Volume {
        light_group: group(dev, &l.light_w, &[(0, view(&light)), (1, view(&show))]),
        show_group: show_group(dev, l, &show, blank),
        peak_group: group(dev, &l.peak_w, &[(0, view(&peak)), (1, view(&show))]),
        volume_group: volume_group(dev, l, t, &peak, &show, &light),
        show,
        peak,
        light,
    }
}

fn dye_groups(dev: &Device, l: &gpu::Layouts, t: &gpu::Targets, grains: &Buffer, ports: &Buffer, parts: &Buffer, light: &TextureView) -> (BindGroup, BindGroup) {
    let view = |v| BindingResource::TextureView(v);
    (
        group(dev, &l.dye_rw, &[(0, grains.as_entire_binding()), (1, ports.as_entire_binding()), (2, parts.as_entire_binding())]),
        group(dev, &l.dye, &[(0, grains.as_entire_binding()), (1, view(&t.vol)), (2, view(&t.hit)), (3, view(&t.depth)), (4, view(light))]),
    )
}

fn smoke_groups(dev: &Device, l: &gpu::Layouts, t: &gpu::Targets, nodes: &Buffer) -> (BindGroup, BindGroup) {
    let view = |v| BindingResource::TextureView(v);
    (
        group(dev, &l.nodes_rw, &[(0, nodes.as_entire_binding())]),
        group(dev, &l.smoke, &[(0, nodes.as_entire_binding()), (1, view(&t.vol)), (2, view(&t.hit))]),
    )
}

fn box_lines(lo: Vec3, hi: Vec3, out: &mut Vec<[Vec4; 3]>) {
    let color = Vec4::new(0.30, 0.42, 0.56, 0.42);
    for axis in 0..3 {
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        for k in 0..4 {
            let mut a = lo;
            if k & 1 > 0 {
                a[u] = hi[u];
            }
            if k & 2 > 0 {
                a[v] = hi[v];
            }
            let mut b = a;
            b[axis] = hi[axis];
            // A flat box has every edge twice, or as a point.
            let twice = (k & 1 > 0 && lo[u] == hi[u]) || (k & 2 > 0 && lo[v] == hi[v]);
            if a == b || twice {
                continue;
            }
            out.push([a.extend(1.0), b.extend(1.0), color]);
        }
    }
}

/// Split the slice planes at each other and list the pieces back to front.
fn sort_slices(pos: &[f32; 3], op: &[f32; 3], eye: Vec3, lo: Vec3, hi: Vec3, axis: usize, out: &mut Vec<[Vec4; 2]>) {
    if axis == 3 {
        return;
    }
    let next = |lo, hi, out: &mut _| sort_slices(pos, op, eye, lo, hi, axis + 1, out);
    let x = pos[axis];
    if op[axis] <= 0.0 || x <= lo[axis] || x >= hi[axis] {
        return next(lo, hi, out);
    }
    let (mut below, mut above) = (hi, lo);
    below[axis] = x;
    above[axis] = x;
    let quad = [above.extend(axis as f32), below.extend(0.0)];
    if eye[axis] > x {
        next(lo, below, out);
        out.push(quad);
        next(above, hi, out);
    } else {
        next(above, hi, out);
        out.push(quad);
        next(lo, below, out);
    }
}

/// Lines for the line pipeline and flat arrow heads that face the camera.
fn stroke_mesh(strokes: &[Stroke], c: &Camera, height: f32, ink: &mut Vec<InkVertex>, lines: &mut Vec<[Vec4; 3]>) {
    let scale = height.max(300.0) / 900.0;
    let eye = c.eye();
    // The main lines get a dark edge first, without which they drown in bright smoke.
    let edges = strokes.iter().filter(|s| s.width >= 1.6).map(|s| {
        let grown = (s.to - s.from).normalize_or_zero() * if s.head { c.pixel_size(s.to, height.max(300.0)) * scale * 2.0 } else { 0.0 };
        Stroke { to: s.to + grown, color: [0.02, 0.03, 0.05, 0.5 * s.color[3]], width: s.width + 2.4, ..*s }
    });
    for s in edges.collect::<Vec<_>>().iter().chain(strokes) {
        let d = s.to - s.from;
        let len = d.length();
        if !len.is_finite() || len <= 0.0 {
            continue;
        }
        let mut end = s.to;
        if s.head {
            let px = c.pixel_size(s.to, height.max(300.0)) * scale;
            let side = d.cross(eye - s.to).normalize_or_zero();
            let head = (px * (7.0 + 2.2 * s.width)).min(0.6 * len);
            end = s.to - d * (head / len);
            let half = side * head * 0.32;
            ink.extend([s.to, end + half, end - half].map(|pos| InkVertex { pos, color: s.color }));
        }
        let [r, g, b, a] = s.color;
        let linear = |v: f32| if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) };
        lines.push([s.from.extend(s.width * scale), end.extend(0.0), Vec4::new(linear(r), linear(g), linear(b), a)]);
    }
}

/// Colours of the followed particle and of the air released with it, sRGB.
pub const TRACK_COLORS: [[f32; 3]; 2] = [[1.0, 0.76, 0.30], [0.42, 0.80, 1.0]];

/// A followed path as strokes of a length that shows no joints, with a head where it is now.
fn track_strokes(way: &[TrackPoint], [r, g, b]: [f32; 3]) -> Vec<Stroke> {
    let step = way.len().div_ceil(200).max(1);
    let mut points: Vec<Vec3> = way.iter().step_by(step).map(|p| p.pos).collect();
    points.extend(way.last().map(|p| p.pos));
    points.dedup();
    let n = points.len().saturating_sub(1);
    let line = |(i, w): (usize, &[Vec3])| Stroke { from: w[0], to: w[1], color: [r, g, b, 1.0], width: 2.0, head: i + 1 == n };
    points.windows(2).enumerate().map(line).collect()
}

/// Shaft and head as triangles (position, normal, colour), about as thick on
/// screen at any distance.
fn arrow_mesh(a: &Arrow, c: &Camera, height: f32, size: f32, out: &mut Vec<[f32; 9]>) {
    let d = a.to - a.from;
    let len = d.length();
    let px = c.pixel_size(a.from, height.max(300.0));
    if !len.is_finite() || len < px {
        return;
    }
    let x = d / len;
    let y = x.any_orthonormal_vector();
    let z = x.cross(y);
    let r = (px * 2.6 * height.max(300.0) / 900.0 * size).min(len * 0.12);
    let head = (r * 7.0).min(len * 0.5);
    // (distance along, radius, normal along, normal outward)
    let hn = vec3(2.6 * r, head, 0.0).normalize();
    let profile = [
        [(0.0, 0.0, -1.0, 0.0), (0.0, r, -1.0, 0.0)],
        [(0.0, r, 0.0, 1.0), (len - head, r, 0.0, 1.0)],
        [(len - head, r, -1.0, 0.0), (len - head, 2.6 * r, -1.0, 0.0)],
        [(len - head, 2.6 * r, hn.x, hn.y), (len, 0.0, hn.x, hn.y)],
    ];
    const N: usize = 20;
    for i in 0..N {
        let dir = [i, i + 1].map(|k| {
            let (s, c) = (std::f32::consts::TAU * k as f32 / N as f32).sin_cos();
            y * c + z * s
        });
        let vert = |p: (f32, f32, f32, f32), d: Vec3| {
            let (q, n) = (a.from + x * p.0 + d * p.1, x * p.2 + d * p.3);
            [q.x, q.y, q.z, n.x, n.y, n.z, a.color[0], a.color[1], a.color[2]]
        };
        for [p, q] in profile {
            let (v00, v01, v10, v11) = (vert(p, dir[0]), vert(p, dir[1]), vert(q, dir[0]), vert(q, dir[1]));
            out.extend([v00, v10, v11, v00, v11, v01]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn domain() -> Domain {
        Domain { n: [320, 120, 100], dx: 0.02, origin: vec3(-1.5, -1.2, 0.01), symmetric: true, ground: false, ref_len: 1.0 }
    }

    #[test]
    fn particle_budget_is_respected() {
        let d = domain();
        for particles in [10_000, 300_000, 1_000_000] {
            for count in [1, 7, 160, 2048] {
                for inlet in [false, true] {
                    let s = Smoke { particles, inlet, ..Default::default() };
                    let p = smoke_plan(&s, &Rake { count, ..Default::default() }, &d);
                    let n = p.filaments * p.strands * p.nodes;
                    assert!(n <= particles && p.nodes >= 4 && p.strands >= 1, "{p:?}");
                }
            }
        }
    }

    #[test]
    fn air_grid_is_square_and_within_bounds() {
        for symmetric in [false, true] {
            for (n, dx) in [([320, 120, 100], 0.02), ([720, 260, 200], 0.012), ([40, 20, 20], 0.2)] {
                let d = Domain { n, dx, origin: vec3(-1.5, -1.2, 0.5 * dx), symmetric, ..domain() };
                let (lo, hi) = world_box(&d);
                for sheets in [Sheets::Upright, Sheets::Level, Sheets::Both] {
                    for spacing in [0.08, 0.2, 0.6] {
                        let p = air_plan(&AirGrid { sheets, spacing, z: 99.0, y: 0.1, ..Default::default() }, &d);
                        let what = format!("{p:?} {n:?}");
                        assert!(p.cols * p.rows() <= AIR_POINTS && p.cols % p.sub == 0 && p.sub >= 1, "{what}");
                        // Two columns are as far apart in the wind as two rows are at the start.
                        assert!((p.life * dx / p.cols as f32 / p.fine - 1.0).abs() < 1e-4, "{what}");
                        assert!((p.fine * p.sub as f32 - spacing).abs() < 1e-5, "{what}");
                        assert!(p.at.x > lo.y && p.at.x + p.upright.saturating_sub(1) as f32 * p.fine < hi.y, "{what}");
                        assert!(p.at.w > lo.z && p.at.w + p.level.saturating_sub(1) as f32 * p.fine < hi.z, "{what}");
                        assert!(p.at.y < hi.z && p.at.z > lo.y, "{what}");
                    }
                }
            }
        }
    }

    pub(crate) struct Gpu {
        pub dev: Device,
        pub q: Queue,
    }

    pub(crate) fn gpu() -> Gpu {
        let inst = Instance::new(InstanceDescriptor::new_without_display_handle());
        let high = RequestAdapterOptions { power_preference: PowerPreference::HighPerformance, ..Default::default() };
        let ad = pollster::block_on(inst.request_adapter(&high)).expect("a graphics card");
        let limits = Renderer::required_limits(&ad).or_better_values_from(&k3d_sim::Solver::required_limits(&ad));
        let desc = DeviceDescriptor { required_limits: limits, ..Default::default() };
        let (dev, q) = pollster::block_on(ad.request_device(&desc)).unwrap();
        Gpu { dev, q }
    }

    impl Gpu {
        /// Bind a uniform wind without any body.
        pub fn blow(&self, r: &mut Renderer, d: Domain) {
            let size = Extent3d { width: d.n[0], height: d.n[1], depth_or_array_layers: d.n[2] };
            let usage = TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST;
            let wind = self.dev.create_texture(&TextureDescriptor {
                label: None,
                size,
                mip_level_count: 1,
                sample_count: 1,
                dimension: TextureDimension::D3,
                format: TextureFormat::Rgba16Float,
                usage,
                view_formats: &[],
            });
            let cells = (d.n[0] * d.n[1] * d.n[2]) as usize;
            // 1.0 as half floats: velocity (1, 0, 0), Cp 0.
            let texels = [0x3c00u16, 0, 0, 0].repeat(cells);
            let rows = TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(8 * d.n[0]), rows_per_image: Some(d.n[1]) };
            self.q.write_texture(wind.as_image_copy(), bytemuck::cast_slice(&texels), rows, size);
            let still = volume_texture(&self.dev, "still", d.n, usage);
            let usage = BufferUsages::STORAGE | BufferUsages::COPY_DST;
            let geo = self.dev.create_buffer(&BufferDescriptor { label: None, size: 4 * cells as u64, usage, mapped_at_creation: false });
            // 8.0 as a half float: far from any wall.
            self.q.write_buffer(&geo, 0, bytemuck::cast_slice(&vec![0x4800u32; cells]));
            r.bind_fields(&Fields { domain: d, macro_view: &wind.create_view(&Default::default()), derived_view: &still, geo: &geo, shear: None });

        }

        pub fn frame(&self, r: &mut Renderer, view: &ViewSettings, world: &[Mat4], cells: f32) {
            self.frame_with(r, view, world, cells, DropMotion::default());
        }

        pub fn frame_with(&self, r: &mut Renderer, view: &ViewSettings, world: &[Mat4], cells: f32, drops: DropMotion) {
            let camera = Camera::default();
            let f = Frame { camera, view, world, visible: &[], selected: None, flow_cells: cells, time: 0.0, arrows: &[], friction_range: 0.015, drops, wind: 1.0, spinners: &[] };
            let mut enc = self.dev.create_command_encoder(&Default::default());
            r.render(&mut enc, &f);
            self.q.submit([enc.finish()]);
            self.dev.poll(PollType::wait_indefinitely()).unwrap();
        }

        pub fn read<T: Pod>(&self, from: &Buffer) -> Vec<T> {
            let usage = BufferUsages::MAP_READ | BufferUsages::COPY_DST;
            let buf = self.dev.create_buffer(&BufferDescriptor { label: None, size: from.size(), usage, mapped_at_creation: false });
            let mut enc = self.dev.create_command_encoder(&Default::default());
            enc.copy_buffer_to_buffer(from, 0, &buf, 0, from.size());
            self.q.submit([enc.finish()]);
            buf.map_async(MapMode::Read, .., |r| r.unwrap());
            self.dev.poll(PollType::wait_indefinitely()).unwrap();
            bytemuck::pod_collect_to_vec(&buf.get_mapped_range(..).unwrap()[..])
        }
    }

    fn only_air(sheets: Sheets) -> ViewSettings {
        let mut v = ViewSettings::default();
        (v.dye.on, v.vortices.on, v.arrows.show) = (false, false, false);
        (v.air_grid.on, v.air_grid.sheets) = (true, sheets);
        v
    }

    /// Nothing but the wind: the mesh has to arrive downstream as it was released.
    #[test]
    #[ignore = "needs a graphics card"]
    fn air_grid_stays_square_in_a_uniform_stream() {
        let gpu = gpu();
        let d = Domain { n: [240, 80, 40], dx: 0.025, origin: vec3(-1.5, -1.0, 0.0125), symmetric: true, ground: false, ref_len: 1.0 };
        let mut r = Renderer::new(&gpu.dev, &gpu.q);
        gpu.blow(&mut r, d);
        let view = only_air(Sheets::Both);
        let plan = air_plan(&view.air_grid, &d);
        // The steps of a busy, uneven frame rate, for more than a life of the grid.
        let mut moved = 0.0;
        for k in 0.. {
            let cells = [0.4, 1.6, 0.0, 2.9, 0.72][k % 5];
            gpu.frame(&mut r, &view, &[], cells);
            moved += cells;
            if moved > 1.2 * plan.life {
                break;
            }
        }
        let nodes: Vec<[f32; 4]> = gpu.read(&r.air_points);
        let (lo, mesh) = (world_box(&d).0, view.air_grid.spacing);
        let (mut worst, mut alive) = (0f32, 0);
        for (i, n) in nodes.iter().enumerate().filter(|(_, n)| n[3] > 0.0) {
            let (row, col) = (i as u32 / plan.cols, i as u32 % plan.cols);
            let age = (col as f64 / plan.cols as f64 + r.air_clock).fract() as f32 * plan.life;
            let x = lo.x + (1.5 + age) * d.dx;
            let (y, z) = match row.checked_sub(plan.upright) {
                None => (plan.at.x + row as f32 * plan.fine, plan.at.y),
                Some(k) => (plan.at.z, plan.at.w + k as f32 * plan.fine),
            };
            worst = worst.max(Vec3::new(n[0], n[1], n[2]).distance(vec3(x, y, z)) / mesh);
            alive += 1;
        }
        println!("{alive} of {} points in the tunnel, worst error {:.4} % of the mesh", nodes.len(), 100.0 * worst);
        assert!(alive > nodes.len() * 6 / 10 && worst < 0.01, "{worst}");
    }

    #[test]
    fn friction_scale_is_round_and_fits_a_plate() {
        for (re, end) in [(1e5, 0.015), (1e6, 0.01), (1e7, 0.005), (100.0, 0.15)] {
            assert!((friction_range(re) / end - 1.0).abs() < 1e-3, "{re}: {}", friction_range(re));
        }
    }

    /// Friction lines lie on the body, start at the stagnation point and run with the wind.
    #[test]
    #[ignore = "needs a graphics card"]
    fn friction_lines_run_along_the_surface() {
        use k3d_geom::{presets, scene::{BakeCache, DomainParams}};
        let gpu = gpu();
        let scene = presets::get("sphere").unwrap();
        let domain = scene.auto_domain(&DomainParams {
            alpha: (0.0, 0.0), beta: 0.0, budget_cells: 1_000_000, margin: 1.0, symmetric: true, ground: false, clearance: None,
        });
        let parts = scene.build(domain.dx, &mut BakeCache::default());
        let world = scene.transforms(0.0, 0.0, 0.0, scene.pivot());
        // Turbulent walls: attached almost to the rear.
        let p = k3d_sim::SimParams { u: 0.08, re: 1e6, shear: true, ..Default::default() };
        let mut sim = k3d_sim::Solver::new(&gpu.dev, &gpu.q, domain, p);
        sim.set_parts(&parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
        sim.set_transforms(&world, &[true], true);
        for _ in 0..60 {
            sim.run(20);
        }
        let mut r = Renderer::new(&gpu.dev, &gpu.q);
        r.resize(320, 200);
        r.set_parts(&parts);
        let mut view = ViewSettings::default();
        (view.dye.on, view.vortices.on) = (false, false);
        view.body = Body { show: true, color: BodyColor::Friction, friction_lines: true };
        let bind = |r: &mut Renderer, sim: &k3d_sim::Solver| {
            r.bind_fields(&Fields { domain, macro_view: sim.macro_view(), derived_view: sim.derived_view(), geo: sim.geo_buffer(), shear: Some(sim.shear_buffer()) });
            gpu.frame(r, &view, &world, 1.0);
        };
        bind(&mut r, &sim);
        let points: Vec<Vec4> = gpu.read(&r.oil.as_ref().unwrap().0);
        let (lo, hi) = r.bounds(&world, &[true]).unwrap();
        let (centre, radius) = (0.5 * (lo + hi), 0.5 * (hi.x - lo.x));
        let (mut lines, mut worst, mut with_wind, mut behind) = (0, 0.0f32, 0, 0);
        for l in points.chunks(OIL_POINTS as usize).filter(|l| l.iter().all(|p| p.w > -2.0)) {
            lines += 1;
            worst = l.iter().map(|p| (p.truncate().distance(centre) - radius).abs()).fold(worst, f32::max);
            with_wind += usize::from(l[l.len() - 1].x > l[0].x);
            behind += usize::from(l[0].z < centre.z);
        }
        println!("{lines} whole lines, {:.2} cells off the sphere at most, {with_wind} along the wind, {behind} in the mirrored half", worst / domain.dx);
        assert!(lines > OIL_LINES as usize * 7 / 10 && worst < 0.5 * domain.dx, "{lines} {worst}");
        assert!(with_wind * 100 > lines * 90 && (behind * 2).abs_diff(lines) < lines / 10);
        // Without the field nothing is drawn, and nothing breaks.
        sim.set_params(k3d_sim::SimParams { shear: false, ..p });
        bind(&mut r, &sim);
        assert!(!r.has_shear);
    }

    /// Air that passes over a lifting wing arrives at the trailing edge before the air that was
    /// next to it and passes below. How much before follows from the circulation: about CL / 2
    /// chord passages at the surface.
    #[test]
    #[ignore = "needs a graphics card, 30 s"]
    fn upper_air_arrives_first() {
        use k3d_geom::{presets, scene::{BakeCache, DomainParams}};
        let gpu = gpu();
        let scene = presets::get("wing").unwrap();
        for alpha in [4.0, 8.0] {
            let domain = scene.auto_domain(&DomainParams {
                alpha: (alpha, alpha),
                beta: 0.0,
                budget_cells: 6_000_000,
                margin: 1.0,
                symmetric: true,
                ground: false,
                clearance: None,
            });
            let parts: Vec<Part> = scene.build(domain.dx, &mut BakeCache::default());
            let world = scene.transforms(0.0, alpha, 0.0, scene.pivot());
            let visible = vec![true; parts.len()];
            let p = k3d_sim::SimParams { u: 0.08, re: 1e5, ..Default::default() };
            let mut sim = k3d_sim::Solver::new(&gpu.dev, &gpu.q, domain, p);
            sim.set_parts(&parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
            sim.set_transforms(&world, &visible, true);
            sim.reset();
            let mut r = Renderer::new(&gpu.dev, &gpu.q);
            r.set_parts(&parts);
            r.bind_fields(&Fields { domain, macro_view: sim.macro_view(), derived_view: sim.derived_view(), geo: sim.geo_buffer(), shear: Some(sim.shear_buffer()) });
            let mut view = only_air(Sheets::Upright);
            let (lo, hi) = r.bounds(&world, &visible).unwrap();
            view.fit(&domain, lo, hi);
            for _ in 0..(12.0 * domain.ref_len / domain.dx / p.u / 40.0) as u32 {
                sim.run(40);
            }
            let mut force = Vec3::ZERO;
            let mut frames = 0.0;
            for _ in 0..(7.0 * domain.ref_len / domain.dx / p.u / 20.0) as u32 {
                force += sim.run(20).parts.iter().map(|p| p.force).sum::<Vec3>();
                frames += 1.0;
                gpu.frame(&mut r, &view, &world, 20.0 * p.u);
            }
            let cl = force.y / frames / scene.reference().area;

            // The section at the sheet, in the world.
            let z = view.air_grid.z;
            let near = |p: &Vec3| (p.z - z).abs() < 0.12 * domain.ref_len;
            let points: Vec<Vec3> = parts.iter().zip(&world).flat_map(|(p, m)| p.mesh.pos.iter().map(|v| m.transform_point3(*v))).filter(near).collect();
            let edge = *points.iter().max_by(|a, b| a.x.total_cmp(&b.x)).unwrap();
            let nose = points.iter().map(|p| p.x).fold(f32::MAX, f32::min);
            let chord = edge.x - nose;

            let plan = r.air_plan.unwrap();
            let nodes: Vec<Vec4> = gpu.read(&r.air_points);
            // Where every row crosses the plane of the trailing edge, and how old it is there.
            let mut crossings: Vec<(f32, f32)> = vec![];
            for row in nodes.chunks(plan.cols as usize) {
                for k in 0..row.len() {
                    let (a, b) = (row[k], row[(k + 1) % row.len()]);
                    if a.w > 0.0 && b.w > a.w && a.x <= edge.x && b.x > edge.x {
                        let s = (edge.x - a.x) / (b.x - a.x);
                        let passages = (a.w + s * (b.w - a.w) - 1.0) * domain.dx / chord;
                        crossings.push(((a.y + s * (b.y - a.y) - edge.y) / chord, passages));
                    }
                }
            }
            let at = |h: f32| crossings.iter().min_by(|a, b| (a.0 - h).abs().total_cmp(&(b.0 - h).abs())).unwrap().1;
            println!("{alpha} deg, CL {cl:.3}, local chord {chord:.2}, {:.0} cells per chord", chord / domain.dx);
            for h in [0.1, 0.15, 0.2, 0.3, 0.5] {
                println!("  {h:.2} c off the trailing edge: upper line {:.3} chord passages earlier", at(-h) - at(h));
            }
            let lead = at(-0.15) - at(0.15);
            assert!(lead > 0.2 * cl && lead < 1.2 * cl, "{lead} at CL {cl}");
        }
    }

    #[test]
    fn slices_are_sorted_back_to_front() {
        let (lo, hi) = (Vec3::splat(-1.0), Vec3::splat(1.0));
        for eye in [vec3(5.0, 4.0, 3.0), vec3(-5.0, 0.3, 3.0), vec3(0.2, -0.1, 0.4)] {
            let mut q = vec![];
            sort_slices(&[0.1, 0.0, -0.2], &[1.0; 3], eye, lo, hi, 0, &mut q);
            assert_eq!(q.len(), 7);
            // Some plane must have the later piece on the eye's side (or in
            // it) and the earlier one on the far side (or in it), not both in it.
            let pos = vec3(0.1, 0.0, -0.2);
            let side = |q: &[Vec4; 2], a: usize| {
                let d = ((q[0] + q[1])[a] * 0.5 - pos[a]) * (eye[a] - pos[a]).signum();
                if d.abs() < 1e-6 { 0.0 } else { d.signum() }
            };
            for i in 0..q.len() {
                for j in i + 1..q.len() {
                    let ok = (0..3).any(|a| {
                        let (far, near) = (side(&q[i], a), side(&q[j], a));
                        far <= 0.0 && near >= 0.0 && far != near
                    });
                    assert!(ok, "{i} {j} {eye}");
                }
            }
        }
    }
}
