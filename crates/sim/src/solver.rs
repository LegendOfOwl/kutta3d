//! GPU resources and the frame protocol of the solver.

use crate::codegen::{COMPACT_SCALE, Flags, step_shader};
use crate::disc::{self, Disc, DiscLoad, GpuDiscs, MAX_DISCS, RINGS, Reader, SECTORS, SUMS, WAKE_MAX};
use crate::lattice;
use glam::{DMat4, DVec3, Mat4, Vec3, Vec4};
use k3d_geom::types::{Domain, MAX_PARTS, Sdf};
use std::sync::atomic::{AtomicU8, Ordering::{Acquire, Release}};
use std::sync::{Arc, mpsc};

/// Relaxation-time floor (viscosity 1e-5). Cube, sphere and stalled wing ran 20000
/// steps on it without touching the limiters (`validate robust`); going lower
/// would only lose digits of tau in f32.
pub const TAU_MIN: f32 = 0.5 + 3.0 * 1e-5;

/// Share of the domain length taken by the outlet sponge.
const SPONGE: f32 = 0.08;
const FIX: f64 = 4194304.0; // as in step.wgsl
const STAGING: usize = 4;
/// Values per part and z cell in the load bins, as in step.wgsl.
const BIN: usize = 11;
/// Loads are the mean over this many last steps. Half-way walls at low viscosity
/// carry an oscillation of period two that a single step would alias into the
/// force (seen as zero drag on a box whose faces lie midway between cells).
const LOAD_STEPS: u32 = 2;
const PART_STRIDE: u64 = 256;
/// Fixed-point scale of the friction sums, as in friction.wgsl.
const RUB: f64 = 33554432.0;
/// Time over which the friction on the surface is averaged, in reference lengths of wind, and
/// the same while a body moves. In a young flow it is a quarter of the age, because the
/// impulsive start has a shear far above anything later.
const SHEAR_TIME: [f32; 2] = [1.5, 0.2];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimParams {
    /// Inlet speed in cells per step, 0.02..0.12.
    pub u: f32,
    /// Reynolds number on `Domain::ref_len`.
    pub re: f32,
    /// Smagorinsky constant; 0 turns the eddy viscosity off.
    pub cs: f32,
    /// Law-of-the-wall slip where the grid cannot resolve the boundary layer. It
    /// vanishes by itself in resolved flow; off means plain no-slip walls.
    pub wall_model: bool,
    /// Turbulence of the oncoming air: root mean square of each velocity component as a
    /// share of the inlet speed, 0..0.2. Perfectly smooth air lets a flow that is only
    /// just unstable settle into a steady state that nature never shows.
    pub turbulence: f32,
    /// Scale the eddy viscosity by how much the flow swirls (Kobayashi's coherent structure
    /// model) instead of taking `cs` everywhere, which also damps layers of plain shear and
    /// so keeps them from rolling up. Next to a body `cs` stays. `cs = 0` still turns it all off.
    pub coherent: bool,
    /// The boundary layer that the wall model assumes where the grid cannot resolve it:
    /// turbulent from the nose on (false; rough or tripped bodies, large Reynolds numbers),
    /// or laminar until it separates by Thwaites' criterion (true; smooth round bodies below
    /// their drag crisis, Re of about 3e5 for a sphere). A laminar layer that separates does
    /// not come back: there is no transition and no bubble, so leave wings turbulent.
    pub laminar: bool,
    /// Let all bodies wander within one cell, up and down once while the wind moves this many
    /// reference lengths; 0 keeps them still. How a thin nose happens to lie between the cells
    /// changes the drag of a wing by a factor of two or more. The mean of the loads over whole
    /// periods is free of that chance; at any one moment they swing. 8 is slow enough: the
    /// angle of attack changes by less than half a degree, to and fro.
    pub wander: f32,
    /// Also add up the friction that the wall law assumes, see `PartLoad::friction`. This only
    /// reads the flow.
    pub friction: bool,
    /// And keep it for every wall cell in `Solver::shear_buffer`, which takes
    /// `Solver::SHEAR_BYTES` per cell.
    pub shear: bool,
    /// Speed in which everything that comes out is measured, cells per step; 0: that of the wind.
    /// The two textures, the shear and `Loads` are then over this speed and its dynamic pressure. For
    /// rotors that blow far faster than the wind, as in hover. The loads of discs, `DiscLoad` and `re` stay with the wind.
    pub unit: f32,
}

impl SimParams {
    /// `unit`, or the speed of the wind.
    pub fn measure(&self) -> f32 {
        if self.unit > 0.0 { self.unit } else { self.u }
    }
}

impl Default for SimParams {
    fn default() -> Self {
        SimParams { u: 0.08, re: 20000.0, cs: 0.12, wall_model: true, turbulence: 0.0, coherent: true, laminar: false, wander: 0.0, friction: false, shear: false, unit: 0.0 }
    }
}

/// Loads at the end of a batch, divided by the dynamic pressure: forces are areas in
/// world units squared, moments volumes. They are the mean of the last two steps, also
/// when batches are one step long.
///
/// With a symmetric domain everything but `span` is that of a part *plus its mirror
/// image*. For parts that cross the middle and for the sum over all parts, that is the
/// full model. Of a left/right pair, the part at z > 0 reports the pair and its twin in
/// the unsimulated half reports zero; the solver does not know which parts are twins.
#[derive(Clone, Debug, Default)]
pub struct Loads {
    pub step: u64,
    pub parts: Vec<PartLoad>,
    /// Force per unit span at each simulated z cell (never doubled), all parts together.
    pub span: Vec<Vec3>,
    /// GPU time of the whole batch.
    pub gpu_ms: Option<f32>,
    /// The flow blew up (a non-finite cell was seen) and has been reset.
    pub unstable: bool,
    /// Cells at which the velocity or density limiter was active, per step (rounded up).
    pub limited: u32,
    /// What the discs put into the air, in the order of `Solver::set_discs`.
    pub discs: Vec<DiscLoad>,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PartLoad {
    pub force: Vec3,
    /// The part of `force` that the pressure makes. The rest is viscous: friction, and what
    /// the coarse grid adds to it, which on slender noses is more than the friction.
    pub pressure: Vec3,
    pub moment: Vec3,
    /// Friction by the wall law, see `SimParams::friction`; zero without it.
    pub friction: Vec3,
    /// Near-wall cells whose flow runs upstream relative to the wall.
    pub reversed: f32,
    /// Near-wall cells of this part. `reversed / wet` indicates separation.
    pub wet: f32,
}

impl Loads {
    /// Mean with the step before; counters keep the worse of the two.
    fn average(&mut self, before: &Loads) {
        for (a, b) in self.parts.iter_mut().zip(&before.parts) {
            a.force = 0.5 * (a.force + b.force);
            a.moment = 0.5 * (a.moment + b.moment);
            a.pressure = 0.5 * (a.pressure + b.pressure);
            a.friction = 0.5 * (a.friction + b.friction);
            a.reversed = 0.5 * (a.reversed + b.reversed);
            a.wet = 0.5 * (a.wet + b.wet);
        }
        self.span.iter_mut().zip(&before.span).for_each(|(a, b)| *a = 0.5 * (*a + *b));
        self.limited = self.limited.max(before.limited);
        self.discs.iter_mut().zip(&before.discs).for_each(|(a, b)| a.average(b));
    }
}

/// Knobs for tests and tuning; the defaults are what the tunnel uses.
#[derive(Clone, Copy, Debug)]
pub struct Options {
    /// Axes that wrap around instead of having inlet, outlet or far field.
    pub periodic: [bool; 3],
    /// Long in x, the direction in which the arrays are contiguous. 64x1x1 is 20 %
    /// faster than 8x8x4 on the RTX 4080; dropping bounds checks gained nothing.
    pub workgroup: [u32; 3],
    pub tau_min: f32,
    /// Store populations as 16-bit floats, if the device can: half the memory and more
    /// speed. The rounding error is far below that of the grid.
    pub compact: bool,
    /// Speed limit of the slipstream behind a disc, see `WAKE_MAX`.
    pub wake_max: f32,
    /// Take the preference for the axes of the grid out of the equilibrium, see `lattice::ghost`.
    /// Round slipstreams stay round. Off only to show what it does.
    pub isotropic: bool,
}

impl Default for Options {
    fn default() -> Self {
        Options { periodic: [false; 3], workgroup: [64, 1, 1], tau_min: TAU_MIN, compact: true, wake_max: WAKE_MAX, isotropic: true }
    }
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct StepParams {
    u: f32,
    tau: f32,
    smag: f32,
    sponge: f32,
    centre: Vec3,
    arm: f32,
    nu: f32,
    wall_model: f32,
    gusts: f32,
    coherent: f32,
    unit: f32,
    pad: [f32; 3],
    walls: [Vec4; 3 * MAX_PARTS],
    gust: [Gust; GUSTS],
}

/// One plane wave of the oncoming turbulence: wave vector per cell with the phase, and amplitude.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Gust {
    k: Vec4,
    a: Vec4,
}

/// Constant of the coherent structure model (Kobayashi 2005).
const COHERENT: f32 = 1.0 / 22.0;
/// Waves that make up the oncoming turbulence.
const GUSTS: usize = 32;
/// Longest and shortest wave in reference lengths; the shortest is also at least `GUST_CELLS`.
const GUST_WAVES: [f64; 2] = [1.2, 0.15];
const GUST_CELLS: f64 = 7.0;
/// Copies of the step counter within a batch; more steps than this share them.
const CLOCKS: u32 = 64;
const CLOCK_STRIDE: u64 = 256;

/// Isotropic, divergence-free turbulence frozen into the wind (Kraichnan's random waves).
/// Energy falls with the wave number as in the inertial range, k E(k) ~ k^(-2/3). The same
/// waves every time, so runs can be repeated. `drift` is how far the air has moved, in cells.
fn gusts(intensity: f32, u: f32, ref_cells: f64, drift: f64) -> [Gust; GUSTS] {
    let mut seed = 0x9e37_79b9_7f4a_7c15u64;
    let mut random = || {
        // xorshift64*
        seed ^= seed >> 12;
        seed ^= seed << 25;
        seed ^= seed >> 27;
        (seed.wrapping_mul(0x2545_f491_4f6c_dd1d) >> 11) as f64 / (1u64 << 53) as f64
    };
    let longest = GUST_WAVES[0] * ref_cells.max(2.0 * GUST_CELLS);
    let shortest = (GUST_WAVES[1] * ref_cells).max(GUST_CELLS);
    let mut waves = [(DVec3::ZERO, DVec3::ZERO, 0.0); GUSTS];
    let mut energy = 0.0;
    for (i, w) in waves.iter_mut().enumerate() {
        let length = longest * (shortest / longest).powf((i as f64 + random()) / GUSTS as f64);
        // Directions on a spiral over the sphere are spread more evenly than random ones.
        let x = 1.0 - (2.0 * ((i * 13 % GUSTS) as f64 + 0.5)) / GUSTS as f64;
        let turn = std::f64::consts::TAU * random();
        let e = DVec3::new(x, (1.0 - x * x).sqrt() * turn.cos(), (1.0 - x * x).sqrt() * turn.sin());
        let (a, b) = e.any_orthonormal_pair();
        let turn = std::f64::consts::TAU * random();
        let size = length.powf(1.0 / 3.0);
        energy += 0.5 * size * size;
        *w = (e * (std::f64::consts::TAU / length), (a * turn.cos() + b * turn.sin()) * size, random());
    }
    // `energy` is the mean square of the vector, three times that of a component.
    let scale = intensity as f64 * u as f64 * (3.0 / energy).sqrt();
    waves.map(|(k, a, phase)| {
        let turns = (phase - k.x * drift / std::f64::consts::TAU).rem_euclid(1.0);
        Gust { k: k.as_vec3().extend((turns * std::f64::consts::TAU) as f32), a: (a * scale).as_vec3().extend(0.0) }
    })
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct PartParams {
    rows: [Vec4; 3],
    dims: [u32; 3],
    offset: u32,
    lo: [u32; 3],
    id: u32,
    hi: [u32; 3],
    band: f32,
    n: [u32; 3],
    pad: u32,
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct DerivedParams {
    n: [u32; 3],
    scale: f32,
    symmetric: u32,
    pad: [u32; 3],
}

/// Uniform of layer.wgsl.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct LayerParams {
    n: [u32; 3],
    u: f32,
    unit: f32,
    pad: [f32; 3],
}

/// Uniform of friction.wgsl.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct FrictionParams {
    n: [u32; 3],
    blend: f32,
    flags: u32,
    pad: [u32; 3],
}

struct PartState {
    dims: [u32; 3],
    origin: Vec3,
    vox: f32,
    band: f32,
    /// First sample in the atlas.
    offset: u32,
    prev: Mat4,
    cur: Mat4,
    visible: bool,
    /// Has been simulated at `prev`, so that a new pose means motion.
    placed: bool,
}

impl PartState {
    /// Something to draw: the geometry pass interpolates between two samples per axis.
    fn solid(&self) -> bool {
        self.dims.iter().all(|n| *n >= 2) && self.vox > 0.0 && self.band > 0.0 && self.vox.is_finite() && self.band.is_finite()
    }
}

/// One entry of the readback ring.
struct Slot {
    buf: wgpu::Buffer,
    state: Arc<AtomicU8>,
    /// Order of encoding; `step` alone does not move while paused.
    serial: u64,
    step: u64,
    epoch: u64,
    /// Steps in the batch.
    steps: u32,
    u: f32,
    unit: f32,
    mref: Vec3,
    friction: bool,
    discs: Vec<Reader>,
}

const FREE: u8 = 0;
const BUSY: u8 = 1; // recorded or on its way
const READY: u8 = 2;

/// Travels with the map callback. wgpu drops the callback unheard when the encoder is
/// never submitted; the slot is then free again instead of lost.
struct Ticket(Arc<AtomicU8>);

impl Ticket {
    fn finish(self, ok: bool) {
        if ok {
            self.0.store(READY, Release);
        }
    }
}

impl Drop for Ticket {
    fn drop(&mut self) {
        let _ = self.0.compare_exchange(BUSY, FREE, Release, Acquire);
    }
}

/// What the discs need on the GPU, made when the first one comes.
struct DiscGpu {
    uniform: wgpu::Buffer,
    table: wgpu::Buffer,
    sums: wgpu::Buffer,
    layout: wgpu::BindGroupLayout,
    groups: [wgpu::BindGroup; 2],
    pipe_step: wgpu::ComputePipeline,
    pipe_last: wgpu::ComputePipeline,
    pipe_look: wgpu::ComputePipeline,
}

/// The GPU half of a wind tunnel. Dropping it destroys its buffers and textures at once,
/// even if somebody still holds the views: submit (or drop) encoders recorded with it
/// first, and rebind the views of its replacement before the next submit. To change the
/// domain without needing twice the memory, drop the old solver before making the new one.
pub struct Solver {
    dev: wgpu::Device,
    queue: wgpu::Queue,
    d: Domain,
    p: SimParams,
    opt: Options,
    parts: Vec<PartState>,
    /// Offset of all bodies at the last `encode` and at the next one, see `SimParams::wander`.
    shift: [DVec3; 2],
    mref: Vec3,

    f: [wgpu::Buffer; 2],
    geo: wgpu::Buffer,
    uniform: wgpu::Buffer,
    clock: wgpu::Buffer,
    part_uniform: wgpu::Buffer,
    bins: wgpu::Buffer,
    macro_tex: wgpu::Texture,
    macro_view: wgpu::TextureView,
    derived_tex: wgpu::Texture,
    derived_view: wgpu::TextureView,
    query: Option<(wgpu::QuerySet, wgpu::Buffer)>,

    /// Laminar boundary layer per cell, read by the steps, and its successor. One word each
    /// until somebody asks for it.
    layer: [wgpu::Buffer; 2],
    layer_uniform: wgpu::Buffer,
    layer_group: wgpu::BindGroup,
    layer_layout: wgpu::BindGroupLayout,
    pipe_layer: wgpu::ComputePipeline,

    /// Running mean of the wall shear per cell, two words each while asked for, and its sum
    /// over every part.
    shear: wgpu::Buffer,
    rub: wgpu::Buffer,
    shear_uniform: wgpu::Buffer,
    shear_group: wgpu::BindGroup,
    shear_layout: wgpu::BindGroupLayout,
    pipe_shear: wgpu::ComputePipeline,

    step_layout: wgpu::BindGroupLayout,
    geo_layout: wgpu::BindGroupLayout,
    step_groups: [wgpu::BindGroup; 2],
    geo_group: wgpu::BindGroup,
    derived_group: wgpu::BindGroup,
    pipe_init: wgpu::ComputePipeline,
    pipe_step: wgpu::ComputePipeline,
    pipe_last: wgpu::ComputePipeline,
    pipe_look: wgpu::ComputePipeline,
    pipe_clear: wgpu::ComputePipeline,
    pipe_part: wgpu::ComputePipeline,
    pipe_derived: wgpu::ComputePipeline,

    discs: Vec<Disc>,
    disc_gpu: Option<DiscGpu>,

    /// Index of the buffer that holds the current state.
    cur: usize,
    steps: u64,
    /// How far the oncoming air has moved, in cells.
    drift: f64,
    /// Bumped by every reset; older readbacks are dropped.
    epoch: u64,
    need_init: bool,
    geo_dirty: bool,
    slots: Vec<Slot>,
    serial: u64,
    /// Loads of the last single-step batch, to be averaged with the next one.
    single: Option<(Loads, Vec3)>,
}

impl Drop for Solver {
    fn drop(&mut self) {
        // The renderer's bind groups may outlive us and would keep gigabytes alive.
        self.f.iter().chain(&self.layer).chain([&self.geo, &self.bins, &self.shear]).for_each(|b| b.destroy());
        self.macro_tex.destroy();
        self.derived_tex.destroy();
    }
}

fn buffer(dev: &wgpu::Device, label: &str, size: u64, usage: wgpu::BufferUsages) -> wgpu::Buffer {
    dev.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false })
}

const UNIFORM: wgpu::BindingType = wgpu::BindingType::Buffer {
    ty: wgpu::BufferBindingType::Uniform,
    has_dynamic_offset: false,
    min_binding_size: None,
};
const UNIFORM_DYN: wgpu::BindingType = wgpu::BindingType::Buffer {
    ty: wgpu::BufferBindingType::Uniform,
    has_dynamic_offset: true,
    min_binding_size: wgpu::BufferSize::new(size_of::<PartParams>() as u64),
};
const CLOCK: wgpu::BindingType = wgpu::BindingType::Buffer {
    ty: wgpu::BufferBindingType::Uniform,
    has_dynamic_offset: true,
    min_binding_size: wgpu::BufferSize::new(16),
};
/// Bindings of the step shader; the last three only while there are discs.
const STEP_TYPES: [wgpu::BindingType; 12] =
    [UNIFORM, storage(true), storage(true), storage(false), storage(false), TEX_OUT, CLOCK, TEX_IN, storage(true), UNIFORM, storage(true), storage(false)];
const fn storage(read_only: bool) -> wgpu::BindingType {
    wgpu::BindingType::Buffer {
        ty: wgpu::BufferBindingType::Storage { read_only },
        has_dynamic_offset: false,
        min_binding_size: None,
    }
}
const TEX_IN: wgpu::BindingType = wgpu::BindingType::Texture {
    sample_type: wgpu::TextureSampleType::Float { filterable: false },
    view_dimension: wgpu::TextureViewDimension::D3,
    multisampled: false,
};
const TEX_OUT: wgpu::BindingType = wgpu::BindingType::StorageTexture {
    access: wgpu::StorageTextureAccess::WriteOnly,
    format: wgpu::TextureFormat::Rgba16Float,
    view_dimension: wgpu::TextureViewDimension::D3,
};

fn layout(dev: &wgpu::Device, label: &str, types: &[wgpu::BindingType]) -> wgpu::BindGroupLayout {
    let entries: Vec<_> = types
        .iter()
        .enumerate()
        .map(|(i, ty)| wgpu::BindGroupLayoutEntry {
            binding: i as u32,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: *ty,
            count: None,
        })
        .collect();
    dev.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some(label), entries: &entries })
}

fn group(dev: &wgpu::Device, l: &wgpu::BindGroupLayout, res: &[wgpu::BindingResource]) -> wgpu::BindGroup {
    let entries: Vec<_> =
        res.iter().enumerate().map(|(i, r)| wgpu::BindGroupEntry { binding: i as u32, resource: r.clone() }).collect();
    dev.create_bind_group(&wgpu::BindGroupDescriptor { label: None, layout: l, entries: &entries })
}

fn pipeline(dev: &wgpu::Device, l: &wgpu::BindGroupLayout, m: &wgpu::ShaderModule, entry: &str) -> wgpu::ComputePipeline {
    let pl = dev.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: None,
        bind_group_layouts: &[Some(l)],
        immediate_size: 0,
    });
    dev.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some(entry),
        layout: Some(&pl),
        module: m,
        entry_point: Some(entry),
        compilation_options: Default::default(),
        cache: None,
    })
}

/// Signed distances packed as pairs of snorm16 in units of the band.
#[allow(clippy::manual_clamp)] // clamp would keep NaN
fn pack_sdf(data: &[f32], band: f32) -> impl Iterator<Item = u32> + '_ {
    // This order of min and max turns NaN into "outside".
    let q = move |v: f32| ((v / band).min(1.0).max(-1.0) * 32767.0).round() as i16 as u16 as u32;
    data.chunks(2).map(move |c| q(c[0]) | q(*c.get(1).unwrap_or(&band)) << 16)
}

/// Keeps a division by zero or a NaN from a slider out of the shaders.
fn sane(p: SimParams) -> SimParams {
    let or = |v: f32, d: f32| if v.is_finite() { v } else { d };
    let d = SimParams::default();
    SimParams { u: or(p.u, d.u).clamp(1e-3, 0.2), re: or(p.re, d.re).max(1e-3), cs: or(p.cs, d.cs).clamp(0.0, 1.0), turbulence: or(p.turbulence, 0.0).clamp(0.0, 0.2), wander: or(p.wander, 0.0).max(0.0), unit: or(p.unit, 0.0).clamp(0.0, 0.35), ..p }
}

impl Solver {
    /// Panics with the message of [`Solver::check`]. Running out of GPU memory is a wgpu
    /// error like any other, for an error scope of the caller; see [`Solver::try_new`].
    pub fn new(dev: &wgpu::Device, q: &wgpu::Queue, d: Domain, p: SimParams) -> Solver {
        Self::with_options(dev, q, d, p, Options::default())
    }

    /// Like `new`, but reports a domain that the device cannot hold or has no memory for.
    pub fn try_new(dev: &wgpu::Device, q: &wgpu::Queue, d: Domain, p: SimParams) -> Result<Solver, String> {
        Self::check(&d, &dev.limits(), Self::compact(dev.features()))?;
        // Collect what a dropped predecessor has just given back.
        let _ = dev.poll(wgpu::PollType::Poll);
        // Whatever is built on a buffer that could not be had is a validation error.
        let follow_ups = dev.push_error_scope(wgpu::ErrorFilter::Validation);
        let scope = dev.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
        let s = Self::with_options(dev, q, d, p, Options::default());
        let full = pollster::block_on(scope.pop());
        let other = pollster::block_on(follow_ups.pop());
        match (full, other) {
            (None, None) => Ok(s),
            (None, Some(e)) => Err(e.to_string()),
            (Some(_), _) => {
                let (cells, bytes) = (d.cells() as f64 / 1e6, Self::memory_bytes(&d, Self::compact(dev.features())) as f64 / 1e9);
                Err(format!("not enough GPU memory for {cells:.1} M cells ({bytes:.1} GB)"))
            }
        }
    }

    /// Whether a device with these limits can run this domain. wgpu does not tell how much
    /// memory is free: compare `memory_bytes` with your budget, or see `try_new`.
    pub fn check(d: &Domain, l: &wgpu::Limits, compact: bool) -> Result<(), String> {
        let [nx, ny, nz] = d.n;
        if d.n.iter().any(|n| *n < 4) {
            return Err(format!("the domain is {nx} x {ny} x {nz} cells; each side needs at least 4"));
        }
        if !(d.dx > 0.0 && d.dx.is_finite() && d.ref_len > 0.0 && d.ref_len.is_finite() && d.origin.is_finite()) {
            return Err("cell size and reference length must be positive and finite".into());
        }
        let side = l.max_texture_dimension_3d;
        if d.n.iter().any(|n| *n > side) {
            return Err(format!("the domain is {nx} x {ny} x {nz} cells; this GPU allows {side} per side"));
        }
        // All populations of one time level sit in one binding, indexed with 32 bits.
        let most = Self::max_cells(l, compact);
        if d.cells() > most {
            return Err(format!("the domain has {:.1} M cells; this GPU allows {:.1} M in one buffer", d.cells() as f64 / 1e6, most as f64 / 1e6));
        }
        Ok(())
    }

    /// Whether a device with these features stores populations as 16-bit floats.
    pub fn compact(features: wgpu::Features) -> bool {
        features.contains(wgpu::Features::SHADER_F16)
    }

    /// Most cells that fit the buffer limits of a device.
    pub fn max_cells(l: &wgpu::Limits, compact: bool) -> u64 {
        let bytes = if compact { 2 } else { 4 };
        l.max_storage_buffer_binding_size.min(l.max_buffer_size).min(u32::MAX as u64 * bytes) / (19 * bytes)
    }

    /// The same for the bodies: their number and the size of the distance fields.
    pub fn check_parts(parts: &[Arc<Sdf>], l: &wgpu::Limits) -> Result<(), String> {
        if parts.len() > MAX_PARTS {
            return Err(format!("the scene has {} parts; at most {MAX_PARTS} are possible", parts.len()));
        }
        if parts.iter().any(|s| s.data.len() != s.dims.iter().map(|v| *v as usize).product::<usize>()) {
            return Err("a distance field does not have as many samples as its size says".into());
        }
        let bytes: u64 = parts.iter().map(|s| s.data.len().div_ceil(2) as u64 * 4).sum();
        let most = l.max_storage_buffer_binding_size.min(l.max_buffer_size);
        if bytes > most {
            return Err(format!("the distance fields take {} MB; this GPU allows {} MB", bytes >> 20, most >> 20));
        }
        Ok(())
    }

    #[doc(hidden)]
    pub fn with_options(dev: &wgpu::Device, q: &wgpu::Queue, d: Domain, p: SimParams, opt: Options) -> Solver {
        use wgpu::BufferUsages as B;
        Self::check(&d, &dev.limits(), Self::compact(dev.features())).unwrap_or_else(|e| panic!("{e}"));
        let opt = Options { compact: opt.compact && Self::compact(dev.features()), ..opt };
        let bytes = if opt.compact { 2 } else { 4 };
        let n = d.cells();
        let f = [0, 1].map(|i| buffer(dev, ["f0", "f1"][i], n * 19 * bytes, B::STORAGE | B::COPY_DST | B::COPY_SRC));
        let geo = buffer(dev, "geo", n * 4, B::STORAGE | B::COPY_SRC);
        let uniform = buffer(dev, "step params", size_of::<StepParams>() as u64, B::UNIFORM | B::COPY_DST);
        let clock = buffer(dev, "step clock", CLOCK_STRIDE * CLOCKS as u64, B::UNIFORM | B::COPY_DST);
        let part_uniform = buffer(dev, "part params", PART_STRIDE * MAX_PARTS as u64, B::UNIFORM | B::COPY_DST);
        let derived_uniform = buffer(dev, "derived params", size_of::<DerivedParams>() as u64, B::UNIFORM | B::COPY_DST);
        q.write_buffer(
            &derived_uniform,
            0,
            bytemuck::bytes_of(&DerivedParams { n: d.n, scale: d.ref_len / d.dx, symmetric: d.symmetric as u32, pad: [0; 3] }),
        );
        let tex = |label| {
            dev.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d { width: d.n[0], height: d.n[1], depth_or_array_layers: d.n[2] },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D3,
                format: wgpu::TextureFormat::Rgba16Float,
                usage: wgpu::TextureUsages::STORAGE_BINDING | wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
            })
        };
        let (macro_tex, derived_tex) = (tex("macro"), tex("derived"));
        let (macro_view, derived_view) = (macro_tex.create_view(&Default::default()), derived_tex.create_view(&Default::default()));
        let query = dev.features().contains(wgpu::Features::TIMESTAMP_QUERY).then(|| {
            let set = dev.create_query_set(&wgpu::QuerySetDescriptor { label: None, ty: wgpu::QueryType::Timestamp, count: 2 });
            (set, buffer(dev, "timestamps", 16, B::QUERY_RESOLVE | B::COPY_SRC))
        });

        let step_layout = layout(dev, "step", &STEP_TYPES[..9]);
        let geo_layout = layout(dev, "geo", &[UNIFORM_DYN, storage(false), storage(true)]);
        let layer_layout = layout(dev, "layer", &[UNIFORM, storage(true), TEX_IN, storage(true), storage(false)]);
        let shear_layout = layout(dev, "friction", &[UNIFORM, UNIFORM, storage(true), TEX_IN, storage(true), storage(false), storage(false)]);
        let derived_layout = layout(dev, "derived", &[UNIFORM, storage(true), TEX_IN, TEX_OUT]);

        let hot = |measure, write| Self::step_module(dev, &d, &opt, measure, write, false);
        let module = |label, src: &str| {
            dev.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some(label), source: wgpu::ShaderSource::Wgsl(src.into()) })
        };
        let (m_step, m_last, m_look) = (hot(false, true), hot(true, true), hot(true, false));
        let m_geo = module("geo", include_str!("geo.wgsl"));
        let m_layer = module("layer", include_str!("layer.wgsl"));
        let m_shear = module("friction", include_str!("friction.wgsl"));
        let m_derived = module("derived", include_str!("derived.wgsl"));

        let atlas = buffer(dev, "sdf atlas", 16, B::STORAGE);
        let geo_group =
            Self::make_geo_group(dev, &geo_layout, &part_uniform, &geo, &atlas);
        let bins = Self::make_bins(dev, &d, 0);
        let layer = Self::make_layer(dev, if p.laminar { n } else { 1 });
        let layer_uniform = buffer(dev, "layer params", size_of::<LayerParams>() as u64, B::UNIFORM | B::COPY_DST);
        let layer_group = Self::make_layer_group(dev, &layer_layout, &layer_uniform, &geo, &macro_view, &layer);
        let (shear, rub) = (Self::make_shear(dev, if p.shear { n } else { 1 }), Self::make_rub(dev, 0));
        let shear_uniform = buffer(dev, "friction params", size_of::<FrictionParams>() as u64, B::UNIFORM | B::COPY_DST);
        let shear_group = Self::make_shear_group(dev, &shear_layout, &shear_uniform, &uniform, &geo, &macro_view, &layer[0], &shear, &rub);
        let step_groups = Self::make_step_groups(dev, &step_layout, &uniform, &clock, &geo, &f, &bins, &macro_view, &derived_view, &layer[0], &[]);
        let derived_group = group(
            dev,
            &derived_layout,
            &[
                derived_uniform.as_entire_binding(),
                geo.as_entire_binding(),
                wgpu::BindingResource::TextureView(&macro_view),
                wgpu::BindingResource::TextureView(&derived_view),
            ],
        );
        // The driver compiles for up to five seconds per pipeline (DirectX), so all at once.
        let [pipe_init, pipe_step, pipe_last, pipe_look, pipe_clear, pipe_part, pipe_layer, pipe_shear, pipe_derived] = std::thread::scope(|scope| {
            [
                (&step_layout, &m_step, "init"),
                (&step_layout, &m_step, "step"),
                (&step_layout, &m_last, "step"),
                (&step_layout, &m_look, "step"),
                (&geo_layout, &m_geo, "clear"),
                (&geo_layout, &m_geo, "part"),
                (&layer_layout, &m_layer, "main"),
                (&shear_layout, &m_shear, "main"),
                (&derived_layout, &m_derived, "main"),
            ]
            .map(|(layout, module, entry)| scope.spawn(move || pipeline(dev, layout, module, entry)))
            .map(|thread| thread.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
        });
        Solver {
            pipe_init,
            pipe_step,
            pipe_last,
            pipe_look,
            pipe_clear,
            pipe_part,
            pipe_layer,
            pipe_shear,
            pipe_derived,
            shear,
            shear_uniform,
            shear_group,
            shear_layout,
            layer,
            layer_uniform,
            layer_group,
            layer_layout,
            dev: dev.clone(),
            queue: q.clone(),
            d,
            p: sane(p),
            opt,
            parts: vec![],
            shift: [DVec3::ZERO; 2],
            mref: Vec3::ZERO,
            f,
            geo,
            uniform,
            clock,
            part_uniform,
            slots: Self::make_slots(dev, bins.size(), rub.size()),
            bins,
            rub,
            macro_tex,
            macro_view,
            derived_tex,
            derived_view,
            query,
            step_layout,
            geo_layout,
            step_groups,
            geo_group,
            derived_group,
            discs: vec![],
            disc_gpu: None,
            cur: 0,
            steps: 0,
            drift: 0.0,
            epoch: 0,
            need_init: true,
            geo_dirty: true,
            serial: 0,
            single: None,
        }
    }

    fn step_module(dev: &wgpu::Device, d: &Domain, opt: &Options, measure: bool, write: bool, discs: bool) -> wgpu::ShaderModule {
        let flags = Flags { n: d.n, symmetric: d.symmetric, ground: d.ground, periodic: opt.periodic, workgroup: opt.workgroup, compact: opt.compact, isotropic: opt.isotropic };
        let source = wgpu::ShaderSource::Wgsl(step_shader(&flags, measure, write, discs).into());
        dev.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("step"), source })
    }

    fn make_layer(dev: &wgpu::Device, cells: u64) -> [wgpu::Buffer; 2] {
        use wgpu::BufferUsages as B;
        ["layer", "next layer"].map(|l| buffer(dev, l, cells * 4, B::STORAGE | B::COPY_SRC | B::COPY_DST))
    }

    fn make_layer_group(
        dev: &wgpu::Device,
        l: &wgpu::BindGroupLayout,
        uniform: &wgpu::Buffer,
        geo: &wgpu::Buffer,
        out: &wgpu::TextureView,
        layer: &[wgpu::Buffer; 2],
    ) -> wgpu::BindGroup {
        let entries = [
            uniform.as_entire_binding(),
            geo.as_entire_binding(),
            wgpu::BindingResource::TextureView(out),
            layer[0].as_entire_binding(),
            layer[1].as_entire_binding(),
        ];
        group(dev, l, &entries)
    }

    fn make_shear(dev: &wgpu::Device, cells: u64) -> wgpu::Buffer {
        use wgpu::BufferUsages as B;
        buffer(dev, "wall shear", cells * 8, B::STORAGE | B::COPY_SRC | B::COPY_DST)
    }

    fn make_rub(dev: &wgpu::Device, parts: usize) -> wgpu::Buffer {
        use wgpu::BufferUsages as B;
        buffer(dev, "friction sums", parts.max(1) as u64 * 12, B::STORAGE | B::COPY_SRC | B::COPY_DST)
    }

    #[allow(clippy::too_many_arguments)]
    fn make_shear_group(
        dev: &wgpu::Device,
        l: &wgpu::BindGroupLayout,
        uniform: &wgpu::Buffer,
        steps: &wgpu::Buffer,
        geo: &wgpu::Buffer,
        out: &wgpu::TextureView,
        layer: &wgpu::Buffer,
        shear: &wgpu::Buffer,
        rub: &wgpu::Buffer,
    ) -> wgpu::BindGroup {
        let entries = [
            uniform.as_entire_binding(),
            steps.as_entire_binding(),
            geo.as_entire_binding(),
            wgpu::BindingResource::TextureView(out),
            layer.as_entire_binding(),
            shear.as_entire_binding(),
            rub.as_entire_binding(),
        ];
        group(dev, l, &entries)
    }

    fn rebind_shear(&mut self) {
        self.shear_group = Self::make_shear_group(
            &self.dev, &self.shear_layout, &self.shear_uniform, &self.uniform, &self.geo, &self.macro_view, &self.layer[0], &self.shear, &self.rub,
        );
    }

    fn rebind_steps(&mut self) {
        self.step_groups = Self::make_step_groups(
            &self.dev, &self.step_layout, &self.uniform, &self.clock, &self.geo, &self.f, &self.bins, &self.macro_view, &self.derived_view, &self.layer[0], &[],
        );
        if let Some(mut g) = self.disc_gpu.take() {
            g.groups = self.disc_groups(&g.layout, [&g.uniform, &g.table, &g.sums]);
            self.disc_gpu = Some(g);
        }
    }

    fn disc_groups(&self, l: &wgpu::BindGroupLayout, more: [&wgpu::Buffer; 3]) -> [wgpu::BindGroup; 2] {
        Self::make_step_groups(&self.dev, l, &self.uniform, &self.clock, &self.geo, &self.f, &self.bins, &self.macro_view, &self.derived_view, &self.layer[0], &more)
    }

    fn make_disc_gpu(&self) -> DiscGpu {
        use wgpu::BufferUsages as B;
        let dev = &self.dev;
        let uniform = buffer(dev, "discs", size_of::<GpuDiscs>() as u64, B::UNIFORM | B::COPY_DST);
        let table = buffer(dev, "disc loads", (MAX_DISCS * RINGS * SECTORS * 8) as u64, B::STORAGE | B::COPY_DST);
        let sums = buffer(dev, "disc sums", (MAX_DISCS * SUMS * 4) as u64, B::STORAGE | B::COPY_SRC | B::COPY_DST);
        let layout = layout(dev, "step with discs", &STEP_TYPES);
        let [pipe_step, pipe_last, pipe_look] = std::thread::scope(|scope| {
            [(false, true), (true, true), (true, false)]
                .map(|(measure, write)| {
                    let layout = &layout;
                    scope.spawn(move || pipeline(dev, layout, &Self::step_module(dev, &self.d, &self.opt, measure, write, true), "step"))
                })
                .map(|thread| thread.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
        });
        let groups = self.disc_groups(&layout, [&uniform, &table, &sums]);
        DiscGpu { uniform, table, sums, layout, groups, pipe_step, pipe_last, pipe_look }
    }

    /// Replace the actuator discs, up to `MAX_DISCS`; the flow is kept. Call it as often as they
    /// move, tilt or change their load: each batch runs with the discs as they are at `encode`.
    /// `Disc::check` tells whether they can act as asked. The first disc compiles its shaders,
    /// which takes a moment (seconds with DirectX); without discs the steps are those of a tunnel
    /// that never had one.
    pub fn set_discs(&mut self, discs: &[Disc]) {
        assert!(discs.len() <= MAX_DISCS, "{} discs; at most {MAX_DISCS} are possible", discs.len());
        self.discs = discs.to_vec();
        if !discs.is_empty() {
            self.prepare_discs();
        }
    }

    /// Compile the shaders for discs now, where nobody waits for it, and not at the first `set_discs`.
    pub fn prepare_discs(&mut self) {
        if self.disc_gpu.is_none() {
            self.disc_gpu = Some(self.make_disc_gpu());
        }
    }

    /// Whether `set_discs` is quick.
    pub fn has_disc_shaders(&self) -> bool {
        self.disc_gpu.is_some()
    }

    pub fn discs(&self) -> &[Disc] {
        &self.discs
    }

    fn make_bins(dev: &wgpu::Device, d: &Domain, parts: usize) -> wgpu::Buffer {
        use wgpu::BufferUsages as B;
        // `BIN` values per part and z cell, then the limiter and the NaN counter.
        let size = (parts.max(1) as u64 * d.n[2] as u64 * BIN as u64 + 2) * 4;
        buffer(dev, "load bins", size, B::STORAGE | B::COPY_SRC | B::COPY_DST)
    }

    /// Every slot holds the bins, the two time stamps, the friction sums and those of the discs.
    fn make_slots(dev: &wgpu::Device, bins: u64, rub: u64) -> Vec<Slot> {
        use wgpu::BufferUsages as B;
        (0..STAGING)
            .map(|_| Slot {
                buf: buffer(dev, "load readback", bins.next_multiple_of(8) + 16 + rub + (MAX_DISCS * SUMS * 4) as u64, B::MAP_READ | B::COPY_DST),
                state: Default::default(),
                serial: 0,
                step: 0,
                epoch: 0,
                steps: 0,
                u: 0.0,
                unit: 0.08,
                mref: Vec3::ZERO,
                friction: false,
                discs: vec![],
            })
            .collect()
    }

    fn make_geo_group(
        dev: &wgpu::Device,
        l: &wgpu::BindGroupLayout,
        parts: &wgpu::Buffer,
        geo: &wgpu::Buffer,
        atlas: &wgpu::Buffer,
    ) -> wgpu::BindGroup {
        let one = wgpu::BufferBinding { buffer: parts, offset: 0, size: wgpu::BufferSize::new(size_of::<PartParams>() as u64) };
        group(dev, l, &[wgpu::BindingResource::Buffer(one), geo.as_entire_binding(), atlas.as_entire_binding()])
    }

    #[allow(clippy::too_many_arguments)]
    fn make_step_groups(
        dev: &wgpu::Device,
        l: &wgpu::BindGroupLayout,
        uniform: &wgpu::Buffer,
        clock: &wgpu::Buffer,
        geo: &wgpu::Buffer,
        f: &[wgpu::Buffer; 2],
        bins: &wgpu::Buffer,
        out: &wgpu::TextureView,
        derived: &wgpu::TextureView,
        layer: &wgpu::Buffer,
        discs: &[&wgpu::Buffer],
    ) -> [wgpu::BindGroup; 2] {
        [0, 1].map(|i| {
            let mut entries = vec![
                uniform.as_entire_binding(),
                geo.as_entire_binding(),
                f[i].as_entire_binding(),
                f[1 - i].as_entire_binding(),
                bins.as_entire_binding(),
                wgpu::BindingResource::TextureView(out),
                wgpu::BindingResource::Buffer(wgpu::BufferBinding { buffer: clock, offset: 0, size: wgpu::BufferSize::new(16) }),
                wgpu::BindingResource::TextureView(derived),
                layer.as_entire_binding(),
            ];
            entries.extend(discs.iter().map(|b| b.as_entire_binding()));
            group(dev, l, &entries)
        })
    }

    /// What `SimParams::laminar` takes on top of `memory_bytes`, per cell.
    pub const LAMINAR_BYTES: u64 = 8;

    /// The same for `SimParams::shear`.
    pub const SHEAR_BYTES: u64 = 8;

    /// GPU memory of a solver for this domain, without the SDF atlas and without
    /// `LAMINAR_BYTES`.
    pub fn memory_bytes(d: &Domain, compact: bool) -> u64 {
        d.cells() * Self::bytes_per_cell(compact)
    }

    pub fn bytes_per_cell(compact: bool) -> u64 {
        2 * 19 * if compact { 2 } else { 4 } + 4 + 2 * 8
    }

    /// Default limits with the buffer sizes raised to what the adapter offers.
    pub fn required_limits(adapter: &wgpu::Adapter) -> wgpu::Limits {
        let a = adapter.limits();
        wgpu::Limits {
            max_storage_buffer_binding_size: a.max_storage_buffer_binding_size,
            max_buffer_size: a.max_buffer_size,
            ..Default::default()
        }
    }

    /// Optional features that the solver uses when present.
    pub fn required_features(adapter: &wgpu::Adapter) -> wgpu::Features {
        adapter.features() & (wgpu::Features::TIMESTAMP_QUERY | wgpu::Features::SHADER_F16)
    }

    pub fn domain(&self) -> &Domain {
        &self.d
    }

    pub fn params(&self) -> SimParams {
        self.p
    }

    pub fn set_params(&mut self, p: SimParams) {
        self.p = sane(p);
        // The layer needs its memory only while it is asked for; a new one starts thin.
        let cells = if self.p.laminar { self.d.cells() } else { 1 };
        if self.layer[0].size() != cells * 4 {
            self.layer = Self::make_layer(&self.dev, cells);
            self.layer_group = Self::make_layer_group(&self.dev, &self.layer_layout, &self.layer_uniform, &self.geo, &self.macro_view, &self.layer);
            self.rebind_steps();
            self.rebind_shear();
        }
        let cells = if self.p.shear { self.d.cells() } else { 1 };
        if self.shear.size() != cells * 8 {
            self.shear = Self::make_shear(&self.dev, cells);
            self.rebind_shear();
        }
    }

    /// Replace the bodies; the flow is kept. All start at the identity transform, and the
    /// first `set_transforms` places them without motion. Panics with the message of
    /// `check_parts`.
    pub fn set_parts(&mut self, parts: &[Arc<Sdf>]) {
        use wgpu::BufferUsages as B;
        Self::check_parts(parts, &self.dev.limits()).unwrap_or_else(|e| panic!("{e}"));
        let mut words: Vec<u32> = Vec::with_capacity(parts.iter().map(|s| s.data.len() / 2 + 1).sum());
        self.parts.clear();
        for s in parts {
            self.parts.push(PartState {
                dims: s.dims,
                origin: s.origin,
                vox: s.vox,
                band: s.band,
                offset: 2 * words.len() as u32,
                prev: Mat4::IDENTITY,
                cur: Mat4::IDENTITY,
                visible: true,
                placed: false,
            });
            words.extend(pack_sdf(&s.data, s.band));
        }
        let atlas = buffer(&self.dev, "sdf atlas", (words.len() as u64 * 4).max(16), B::STORAGE | B::COPY_DST);
        self.queue.write_buffer(&atlas, 0, bytemuck::cast_slice(&words));
        self.geo_group = Self::make_geo_group(&self.dev, &self.geo_layout, &self.part_uniform, &self.geo, &atlas);
        self.bins = Self::make_bins(&self.dev, &self.d, parts.len());
        self.rub = Self::make_rub(&self.dev, parts.len());
        self.rebind_steps();
        self.rebind_shear();
        // Results in flight belong to the old part list. Nobody else holds these buffers, so
        // dropping the handles frees them as soon as the GPU is done.
        self.single = None;
        self.slots = Self::make_slots(&self.dev, self.bins.size(), self.rub.size());
        self.geo_dirty = true;
    }

    /// Place the parts. The walls move from the pose of the last `encode` to this
    /// one during the next batch, unless `teleport` says it is a jump. A part whose
    /// transform is singular or not finite is hidden until it gets a proper one.
    pub fn set_transforms(&mut self, world: &[Mat4], visible: &[bool], teleport: bool) {
        for (i, p) in self.parts.iter_mut().enumerate() {
            let m = world.get(i).copied().unwrap_or(p.cur);
            let ok = m.is_finite() && m.as_dmat4().inverse().is_finite() && m.determinant().abs() > 1e-18;
            let m = if ok { m } else { p.cur };
            let v = ok && visible.get(i).copied().unwrap_or(true);
            self.geo_dirty |= m != p.cur || v != p.visible;
            // A part that just appeared has no history either.
            if teleport || !p.placed || (v && !p.visible) {
                p.prev = m;
            }
            (p.cur, p.visible) = (m, v);
        }
    }

    pub fn set_moment_ref(&mut self, p: Vec3) {
        self.mref = p;
    }

    /// Restart from uniform flow at the next `encode`.
    pub fn reset(&mut self) {
        self.need_init = true;
        self.steps = 0;
        self.drift = 0.0;
        self.epoch += 1;
        self.single = None;
    }

    fn nominal_nu(&self) -> f32 {
        self.p.u * self.d.ref_len / self.d.dx / self.p.re.max(1e-3)
    }

    fn nu(&self) -> f32 {
        self.nominal_nu().clamp((self.opt.tau_min - 0.5) / 3.0, 0.5)
    }

    /// Reynolds number that is really simulated, after the viscosity limits.
    pub fn effective_re(&self) -> f32 {
        self.p.u * self.d.ref_len / self.d.dx / self.nu()
    }

    /// Where the shader takes moments: the middle of the box keeps the lever arms short,
    /// however far away the user's reference is. The mirror image is added on z = 0.
    fn centre(&self) -> Vec3 {
        let (lo, hi) = self.d.bounds();
        let c = 0.5 * (lo + hi);
        if self.d.symmetric { c.with_z(0.0) } else { c }
    }

    fn step_params(&self, steps: u32) -> StepParams {
        let mut walls = [Vec4::ZERO; 3 * MAX_PARTS];
        for (i, p) in self.parts.iter().enumerate() {
            if steps == 0 || (p.prev == p.cur && self.shift[0] == self.shift[1]) {
                continue;
            }
            // Double precision: this is a small difference of nearly equal maps.
            let back = DMat4::from_translation(self.shift[0]) * p.prev.as_dmat4() * p.cur.as_dmat4().inverse() * DMat4::from_translation(-self.shift[1]);
            let k = 1.0 / (self.d.dx as f64 * steps as f64);
            let v = |x: DVec3| (x - back.transform_point3(x)) * k;
            let o = self.d.origin.as_dvec3();
            let base = v(o);
            let col = [DVec3::X, DVec3::Y, DVec3::Z].map(|e| v(o + e * self.d.dx as f64) - base);
            for r in 0..3 {
                walls[3 * i + r] = Vec4::new(col[0][r] as f32, col[1][r] as f32, col[2][r] as f32, base[r] as f32);
            }
        }
        let nx = self.d.n[0] as f32;
        StepParams {
            u: self.p.u,
            tau: 0.5 + 3.0 * self.nu(),
            smag: 18.0 * 2f32.sqrt() * self.p.cs.powi(2),
            // Without an outlet there is nothing to absorb.
            sponge: if self.opt.periodic[0] { nx - 0.5 } else { nx * (1.0 - SPONGE) },
            centre: self.d.to_cell(self.centre()),
            arm: 1.0 / self.d.n.iter().copied().max().unwrap() as f32,
            nu: self.nominal_nu().min(0.5),
            wall_model: if !self.p.wall_model { 0.0 } else if self.p.laminar { 2.0 } else { 1.0 },
            gusts: if self.p.turbulence > 0.0 { GUSTS as f32 } else { 0.0 },
            coherent: if self.p.coherent && self.p.cs > 0.0 { 18.0 * 2f32.sqrt() * COHERENT } else { 0.0 },
            unit: self.p.measure(),
            pad: [0.0; 3],
            walls,
            gust: gusts(self.p.turbulence, self.p.u, (self.d.ref_len / self.d.dx) as f64, self.drift),
        }
    }

    /// Uniforms of the geometry pass and the workgroups each part needs.
    fn part_params(&self) -> (Vec<u8>, Vec<(u32, [u32; 3])>) {
        let mut bytes = vec![0u8; PART_STRIDE as usize * MAX_PARTS];
        let mut jobs = vec![];
        let world_from_cell = DMat4::from_translation(self.d.origin.as_dvec3()) * DMat4::from_scale(DVec3::splat(self.d.dx as f64));
        for (i, p) in self.parts.iter().enumerate() {
            let sample_from_part = DMat4::from_scale(DVec3::splat(1.0 / p.vox as f64)) * DMat4::from_translation(-p.origin.as_dvec3());
            let m = sample_from_part * p.cur.as_dmat4().inverse() * DMat4::from_translation(-self.shift[1]) * world_from_cell;
            let inv = m.inverse();
            let top = DVec3::new(p.dims[0] as f64 - 1.0, p.dims[1] as f64 - 1.0, p.dims[2] as f64 - 1.0);
            let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
            for c in 0..8 {
                let k = DVec3::new((c & 1) as f64, (c >> 1 & 1) as f64, (c >> 2) as f64);
                let q = inv.transform_point3(k * top);
                (lo, hi) = (lo.min(q), hi.max(q));
            }
            let n = DVec3::new(self.d.n[0] as f64, self.d.n[1] as f64, self.d.n[2] as f64);
            let (lo, hi) = (lo.floor().max(DVec3::ZERO), (hi.ceil() + 1.0).min(n));
            // Also drops degenerate (NaN) transforms.
            let hit = p.visible && p.solid() && m.is_finite() && lo.cmplt(hi).all();
            let r = m.transpose();
            let u = PartParams {
                rows: [r.x_axis.as_vec4(), r.y_axis.as_vec4(), r.z_axis.as_vec4()],
                dims: p.dims,
                offset: p.offset,
                lo: lo.as_uvec3().to_array(),
                id: i as u32,
                hi: hi.as_uvec3().to_array(),
                band: p.band * p.cur.x_axis.truncate().length() / self.d.dx,
                n: self.d.n,
                pad: 0,
            };
            let at = i * PART_STRIDE as usize;
            // The first entry also serves the clear pass, so write it regardless.
            bytes[at..at + size_of::<PartParams>()].copy_from_slice(bytemuck::bytes_of(&u));
            if hit {
                jobs.push((at as u32, std::array::from_fn(|a| (u.hi[a] - u.lo[a]).div_ceil(4))));
            }
        }
        if self.parts.is_empty() {
            let u = PartParams { n: self.d.n, ..bytemuck::Zeroable::zeroed() };
            bytes[..size_of::<PartParams>()].copy_from_slice(bytemuck::bytes_of(&u));
        }
        (bytes, jobs)
    }

    /// Where the bodies wander to while the air moves on to `drift` cells: a zigzag over one
    /// cell in each direction, at ratios that do not repeat.
    fn wander(&self, drift: f64) -> DVec3 {
        if self.p.wander == 0.0 {
            return DVec3::ZERO;
        }
        let turns = drift * self.d.dx as f64 / self.d.ref_len as f64 / self.p.wander as f64;
        // From 0 up to 1/2, down to -1/2 and back.
        let zigzag = |t: f64| 0.5 - 2.0 * ((t + 0.25).rem_euclid(1.0) - 0.5).abs();
        // The mirror plane does not move.
        let z = if self.d.symmetric { 0.0 } else { zigzag(turns * 0.382) };
        -DVec3::new(zigzag(turns * 0.618), zigzag(turns), z) * self.d.dx as f64
    }

    /// Copy through the encoder, not the queue: several batches may be recorded
    /// before one submit and each must see its own values.
    fn upload(&self, enc: &mut wgpu::CommandEncoder, dst: &wgpu::Buffer, data: &[u8]) {
        let b = self.dev.create_buffer(&wgpu::BufferDescriptor {
            label: Some("upload"),
            size: data.len() as u64,
            usage: wgpu::BufferUsages::COPY_SRC,
            mapped_at_creation: true,
        });
        b.slice(..).get_mapped_range_mut().expect("mapped at creation").copy_from_slice(data);
        b.unmap();
        enc.copy_buffer_to_buffer(&b, 0, dst, 0, data.len() as u64);
    }

    /// Record geometry, `steps` steps and the outputs. With `steps == 0` only the
    /// geometry and the outputs are refreshed.
    pub fn encode(&mut self, enc: &mut wgpu::CommandEncoder, steps: u32) {
        self.shift[1] = self.wander(self.drift + steps as f64 * self.p.u as f64);
        self.geo_dirty |= self.shift[0] != self.shift[1];
        if self.need_init {
            self.shift[0] = self.shift[1];
        }
        self.upload(enc, &self.uniform, bytemuck::bytes_of(&self.step_params(steps)));
        let clocks = steps.clamp(1, CLOCKS);
        let mut ticks = vec![0u8; CLOCK_STRIDE as usize * clocks as usize];
        for (k, t) in ticks.chunks_exact_mut(CLOCK_STRIDE as usize).enumerate() {
            let step = (k as u64 * steps as u64 / clocks as u64) as f32;
            t[..4].copy_from_slice(bytemuck::bytes_of(&(step * self.p.u)));
        }
        self.upload(enc, &self.clock, &ticks);
        let geometry = self.geo_dirty.then(|| self.part_params());
        if let Some((bytes, _)) = &geometry {
            self.upload(enc, &self.part_uniform, bytes);
        }
        enc.clear_buffer(&self.bins, 0, None);
        let laminar = self.p.laminar && self.p.wall_model;
        if laminar {
            self.upload(enc, &self.layer_uniform, bytemuck::bytes_of(&LayerParams { n: self.d.n, u: self.p.u, unit: self.p.measure(), pad: [0.0; 3] }));
            if self.need_init {
                enc.clear_buffer(&self.layer[0], 0, None);
            }
        }
        let friction = self.p.friction || self.p.shear;
        if friction {
            let ref_cells = self.d.ref_len / self.d.dx;
            // In lengths of the measuring speed.
            let pace = self.p.measure() / self.p.u;
            let age = (self.drift + steps as f64 * self.p.u as f64) as f32 * pace / ref_cells;
            let [longest, shortest] = SHEAR_TIME;
            let time = if self.geo_dirty { shortest } else { (0.25 * age).clamp(shortest, longest) };
            let blend = -(-(steps as f32 * self.p.u * pace) / (time * ref_cells)).exp_m1();
            let flags = self.d.symmetric as u32 | (self.d.ground as u32) << 1 | (self.geo_dirty as u32) << 2 | (self.p.shear as u32) << 3;
            self.upload(enc, &self.shear_uniform, bytemuck::bytes_of(&FrictionParams { n: self.d.n, blend, flags, pad: [0; 3] }));
            enc.clear_buffer(&self.rub, 0, None);
            if self.need_init {
                enc.clear_buffer(&self.shear, 0, None);
            }
        }
        let mut disc_readers = vec![];
        let mut blowing = false;
        if let (Some(g), false) = (&self.disc_gpu, self.discs.is_empty()) {
            let (uniform, table, readers) = disc::pack(&self.discs, &self.d, self.p.u, self.opt.wake_max, self.shift[1].as_vec3());
            self.upload(enc, &g.uniform, bytemuck::bytes_of(&uniform));
            self.upload(enc, &g.table, bytemuck::cast_slice(&table));
            enc.clear_buffer(&g.sums, 0, None);
            disc_readers = readers;
            blowing = uniform.count > 0;
        }
        {
            let timestamp_writes = self.query.as_ref().map(|(set, _)| wgpu::ComputePassTimestampWrites {
                query_set: set,
                beginning_of_pass_write_index: Some(0),
                end_of_pass_write_index: Some(1),
            });
            let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some("lbm"), timestamp_writes });
            let n = self.d.n;
            let groups = |w: [u32; 3]| -> [u32; 3] { std::array::from_fn(|a| n[a].div_ceil(w[a])) };
            let ([gx, gy, gz], [sx, sy, sz]) = (groups([8, 8, 4]), groups(self.opt.workgroup));
            if let Some((_, jobs)) = &geometry {
                pass.set_pipeline(&self.pipe_clear);
                pass.set_bind_group(0, &self.geo_group, &[0]);
                pass.dispatch_workgroups(gx, gy, gz);
                pass.set_pipeline(&self.pipe_part);
                for (offset, [x, y, z]) in jobs {
                    pass.set_bind_group(0, &self.geo_group, &[*offset]);
                    pass.dispatch_workgroups(*x, *y, *z);
                }
            }
            if self.need_init {
                pass.set_pipeline(&self.pipe_init);
                for g in &self.step_groups {
                    pass.set_bind_group(0, g, &[0]);
                    pass.dispatch_workgroups(sx, sy, sz);
                }
            }
            let (look, last, step, step_groups) = match &self.disc_gpu {
                Some(g) if blowing => (&g.pipe_look, &g.pipe_last, &g.pipe_step, &g.groups),
                _ => (&self.pipe_look, &self.pipe_last, &self.pipe_step, &self.step_groups),
            };
            for s in 0..steps.max(1) {
                pass.set_pipeline(match steps {
                    0 => look,
                    _ if s + LOAD_STEPS >= steps => last,
                    _ => step,
                });
                let tick = s as u64 * clocks as u64 / steps.max(1) as u64 * CLOCK_STRIDE;
                pass.set_bind_group(0, &step_groups[self.cur], &[tick as u32]);
                pass.dispatch_workgroups(sx, sy, sz);
                if steps > 0 {
                    self.cur ^= 1;
                }
            }
            pass.set_pipeline(&self.pipe_derived);
            pass.set_bind_group(0, &self.derived_group, &[]);
            pass.dispatch_workgroups(gx, gy, gz);
            if friction {
                pass.set_pipeline(&self.pipe_shear);
                pass.set_bind_group(0, &self.shear_group, &[]);
                pass.dispatch_workgroups(n[0].div_ceil(64), n[1], n[2]);
            }
            if laminar && steps > 0 {
                pass.set_pipeline(&self.pipe_layer);
                pass.set_bind_group(0, &self.layer_group, &[]);
                pass.dispatch_workgroups(gx, gy, gz);
            }
        }
        if laminar && steps > 0 {
            enc.copy_buffer_to_buffer(&self.layer[1], 0, &self.layer[0], 0, self.layer[0].size());
        }
        self.shift[0] = self.shift[1];
        self.need_init = false;
        self.geo_dirty = false;
        self.steps += steps as u64;
        self.drift += steps as f64 * self.p.u as f64;
        self.parts.iter_mut().for_each(|p| (p.prev, p.placed) = (p.cur, true));

        // If the reader lags behind, this batch simply goes unreported. A blow-up in it
        // still shows: NaN stays in the flow until the reset.
        self.serial += 1;
        let size = self.bins.size();
        if let Some(s) = self.slots.iter_mut().find(|s| s.state.load(Acquire) == FREE) {
            enc.copy_buffer_to_buffer(&self.bins, 0, &s.buf, 0, size);
            if let Some((set, resolved)) = &self.query {
                enc.resolve_query_set(set, 0..2, resolved, 0);
                enc.copy_buffer_to_buffer(resolved, 0, &s.buf, size.next_multiple_of(8), 16);
            }
            if friction {
                enc.copy_buffer_to_buffer(&self.rub, 0, &s.buf, size.next_multiple_of(8) + 16, self.rub.size());
            }
            if let (Some(g), false) = (&self.disc_gpu, disc_readers.is_empty()) {
                enc.copy_buffer_to_buffer(&g.sums, 0, &s.buf, size.next_multiple_of(8) + 16 + self.rub.size(), g.sums.size());
            }
            s.discs = disc_readers;
            s.friction = friction;
            (s.serial, s.step, s.epoch, s.steps) = (self.serial, self.steps, self.epoch, steps);
            (s.u, s.unit, s.mref) = (self.p.u, self.p.measure(), self.mref);
            s.state.store(BUSY, Release);
            let ticket = Ticket(s.state.clone());
            enc.map_buffer_on_submit(&s.buf, wgpu::MapMode::Read, .., move |r| ticket.finish(r.is_ok()));
        }
    }

    /// No longer needed: the encoder itself starts the readbacks when it is submitted.
    /// Kept so that existing callers compile; calling it never or twice is fine.
    pub fn after_submit(&mut self) {}

    /// Newest finished result, if any arrived since the last call. Never blocks.
    pub fn poll(&mut self) -> Option<Loads> {
        let _ = self.dev.poll(wgpu::PollType::Poll);
        let mut ready: Vec<usize> = (0..self.slots.len()).filter(|i| self.slots[*i].state.load(Acquire) == READY).collect();
        ready.sort_by_key(|i| self.slots[*i].serial);
        let mut newest: Option<Loads> = None;
        for i in ready {
            let s = &self.slots[i];
            if s.epoch == self.epoch {
                let mut l = self.read_slot(s);
                if s.steps == 1 {
                    let own = (l.clone(), s.mref);
                    if let Some((before, mref)) = &self.single
                        && before.step + 1 == l.step
                        && *mref == s.mref
                    {
                        l.average(before);
                    }
                    self.single = Some(own);
                }
                // Of several finished batches, a blow-up in any of them counts.
                l.unstable |= newest.is_some_and(|b| b.unstable);
                newest = Some(l);
            }
            self.slots[i].buf.unmap();
            self.slots[i].state.store(FREE, Release);
        }
        if newest.as_ref().is_some_and(|b| b.unstable) {
            self.reset();
        }
        newest
    }

    fn read_slot(&self, s: &Slot) -> Loads {
        let view = s.buf.slice(..).get_mapped_range().expect("slot is mapped");
        let bytes: &[u8] = &view;
        let size = self.bins.size() as usize;
        let v: &[i32] = bytemuck::cast_slice(&bytes[..size]);
        let (nz, dx) = (self.d.n[2] as usize, self.d.dx);
        let q = 0.5 * s.unit as f64 * s.unit as f64;
        let samples = s.steps.clamp(1, LOAD_STEPS);
        let k = samples as f64;
        let to_force = (dx * dx) as f64 / q / FIX / k;
        let arm = self.d.n.iter().copied().max().unwrap() as f64;
        let to_moment = to_force * arm * dx as f64;
        let mut out = Loads { step: s.step, span: vec![Vec3::ZERO; nz], ..Default::default() };
        let rub: &[i32] = bytemuck::cast_slice(&bytes[size.next_multiple_of(8) + 16..]);
        for (i, part) in v[..v.len() - 2].chunks_exact(BIN * nz).take(self.parts.len()).enumerate() {
            let mut sum = [0i64; BIN];
            for (z, b) in part.chunks_exact(BIN).enumerate() {
                (0..BIN).for_each(|k| sum[k] += b[k] as i64);
                out.span[z] += (DVec3::new(b[0] as f64, b[1] as f64, b[2] as f64) * to_force / dx as f64).as_vec3();
            }
            let f = DVec3::new(sum[0] as f64, sum[1] as f64, sum[2] as f64) * to_force;
            let m = DVec3::new(sum[3] as f64, sum[4] as f64, sum[5] as f64) * to_moment;
            let p = DVec3::new(sum[8] as f64, sum[9] as f64, sum[10] as f64) * to_force;
            // The mirror image doubles what is even in z and cancels the rest.
            let (f, p, m, twice) = match self.d.symmetric {
                true => (DVec3::new(2.0 * f.x, 2.0 * f.y, 0.0), DVec3::new(2.0 * p.x, 2.0 * p.y, 0.0), DVec3::new(0.0, 0.0, 2.0 * m.z), 2.0),
                false => (f, p, m, 1.0),
            };
            let m = m + (self.centre() - s.mref).as_dvec3().cross(f);
            let mut friction = DVec3::ZERO;
            if s.friction {
                friction = DVec3::from_array(std::array::from_fn(|a| rub[3 * i + a] as f64)) * (dx * dx) as f64 / q / RUB;
                if self.d.symmetric {
                    friction = DVec3::new(2.0 * friction.x, 2.0 * friction.y, 0.0);
                }
            }
            let count = |n: i64| (n as f64 * twice / k) as f32;
            out.parts.push(PartLoad { force: f.as_vec3(), pressure: p.as_vec3(), friction: friction.as_vec3(), moment: m.as_vec3(), reversed: count(sum[6]), wet: count(sum[7]) });
        }
        let sums = &rub[self.rub.size() as usize / 4..];
        out.discs = s.discs.iter().zip(sums.chunks_exact(SUMS)).map(|(r, v)| r.read(v, s.u, k, self.d.symmetric)).collect();
        out.limited = (v[v.len() - 2] as u32).div_ceil(samples);
        out.unstable = v[v.len() - 1] != 0;
        if self.query.is_some() {
            let at = size.next_multiple_of(8);
            let t = |k: usize| u64::from_le_bytes(bytes[at + 8 * k..at + 8 * k + 8].try_into().unwrap());
            out.gpu_ms = Some((t(1).saturating_sub(t(0)) as f64 * self.queue.get_timestamp_period() as f64 * 1e-6) as f32);
        }
        out
    }

    pub fn macro_view(&self) -> &wgpu::TextureView {
        &self.macro_view
    }

    pub fn derived_view(&self) -> &wgpu::TextureView {
        &self.derived_view
    }

    pub fn geo_buffer(&self) -> &wgpu::Buffer {
        &self.geo
    }

    /// Wall shear for display, see friction.wgsl: two words per cell while
    /// `SimParams::shear` is on, two in all otherwise. A new buffer whenever that changes.
    pub fn shear_buffer(&self) -> &wgpu::Buffer {
        &self.shear
    }

    /// Steps since the last reset.
    pub fn steps_done(&self) -> u64 {
        self.steps
    }

    /// Encode, submit and wait: the blocking path for tests and tools. The loads are empty
    /// if four earlier batches are still unread.
    pub fn run(&mut self, steps: u32) -> Loads {
        let mut enc = self.dev.create_command_encoder(&Default::default());
        self.encode(&mut enc, steps);
        self.queue.submit([enc.finish()]);
        let _ = self.dev.poll(wgpu::PollType::wait_indefinitely());
        self.poll().unwrap_or_default()
    }

    /// Overwrite the state with local equilibria; `f` maps a cell to (rho, u).
    #[doc(hidden)]
    pub fn write_state(&mut self, f: impl Fn([u32; 3]) -> (f64, [f64; 3])) {
        if self.need_init {
            self.run(0);
        }
        let [nx, ny, nz] = self.d.n;
        let n = self.d.cells() as usize;
        let mut data = vec![0f32; 19 * n];
        for c in 0..n {
            let k = c as u32;
            let (rho, u) = f([k % nx, k / nx % ny, k / (nx * ny) % nz]);
            for (i, v) in lattice::equilibrium(rho, u).into_iter().enumerate() {
                data[i * n + c] = v as f32;
            }
        }
        if self.opt.compact {
            let small: Vec<u16> = data.iter().map(|v| to_half(v * COMPACT_SCALE)).collect();
            self.queue.write_buffer(&self.f[self.cur], 0, bytemuck::cast_slice(&small));
        } else {
            self.queue.write_buffer(&self.f[self.cur], 0, bytemuck::cast_slice(&data));
        }
    }

    /// Blocking copy of the macroscopic texture: (u/U, Cp) per cell.
    #[doc(hidden)]
    pub fn read_macro(&self) -> Vec<[f32; 4]> {
        let [nx, ny, nz] = self.d.n;
        let row = (nx * 8).next_multiple_of(256);
        let size = row as u64 * ny as u64 * nz as u64;
        let b = buffer(&self.dev, "macro readback", size, wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST);
        let mut enc = self.dev.create_command_encoder(&Default::default());
        enc.copy_texture_to_buffer(
            self.macro_tex.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &b,
                layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(ny) },
            },
            wgpu::Extent3d { width: nx, height: ny, depth_or_array_layers: nz },
        );
        self.queue.submit([enc.finish()]);
        let (tx, rx) = mpsc::channel();
        b.slice(..).map_async(wgpu::MapMode::Read, move |r| drop(tx.send(r)));
        let _ = self.dev.poll(wgpu::PollType::wait_indefinitely());
        rx.recv().unwrap().unwrap();
        let view = b.slice(..).get_mapped_range().unwrap();
        let bytes: &[u8] = &view;
        let mut out = Vec::with_capacity(self.d.cells() as usize);
        for r in bytes.chunks_exact(row as usize) {
            out.extend(r[..nx as usize * 8].chunks_exact(8).map(|t| {
                std::array::from_fn::<f32, 4, _>(|k| half(u16::from_le_bytes([t[2 * k], t[2 * k + 1]])))
            }));
        }
        out
    }
}

/// Blocking copy of the geometry words: distance (f16), part id, edge flag.
#[doc(hidden)]
pub fn read_geo(s: &Solver) -> Vec<u32> {
    let b = buffer(&s.dev, "geo readback", s.geo.size(), wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST);
    let mut enc = s.dev.create_command_encoder(&Default::default());
    enc.copy_buffer_to_buffer(&s.geo, 0, &b, 0, b.size());
    s.queue.submit([enc.finish()]);
    b.slice(..).map_async(wgpu::MapMode::Read, |r| r.unwrap());
    let _ = s.dev.poll(wgpu::PollType::wait_indefinitely());
    let view = b.slice(..).get_mapped_range().unwrap();
    bytemuck::cast_slice(&view).to_vec()
}

/// Blocking copy of the wall shear over the dynamic pressure of the wind with its weight, see
/// friction.wgsl.
#[doc(hidden)]
pub fn read_shear(s: &Solver) -> Vec<[f32; 4]> {
    let b = buffer(&s.dev, "shear readback", s.shear.size(), wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST);
    let mut enc = s.dev.create_command_encoder(&Default::default());
    enc.copy_buffer_to_buffer(&s.shear, 0, &b, 0, b.size());
    s.queue.submit([enc.finish()]);
    b.slice(..).map_async(wgpu::MapMode::Read, |r| r.unwrap());
    let _ = s.dev.poll(wgpu::PollType::wait_indefinitely());
    let view = b.slice(..).get_mapped_range().unwrap();
    let words: &[[u16; 4]] = bytemuck::cast_slice(&view);
    words.iter().map(|w| w.map(half)).collect()
}

/// Blocking copy of the laminar boundary layer: theta^2 / nu in steps (-1 behind the
/// separation) and the speed at its edge.
#[doc(hidden)]
pub fn read_layer(s: &Solver) -> Vec<[f32; 2]> {
    let b = buffer(&s.dev, "layer readback", s.layer[0].size(), wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST);
    let mut enc = s.dev.create_command_encoder(&Default::default());
    enc.copy_buffer_to_buffer(&s.layer[0], 0, &b, 0, b.size());
    s.queue.submit([enc.finish()]);
    b.slice(..).map_async(wgpu::MapMode::Read, |r| r.unwrap());
    let _ = s.dev.poll(wgpu::PollType::wait_indefinitely());
    let view = b.slice(..).get_mapped_range().unwrap();
    bytemuck::cast_slice::<u8, u32>(&view).iter().map(|w| [half(*w as u16), half((*w >> 16) as u16)]).collect()
}

/// Blocking full-precision (rho - 1, u) per cell from the populations. Within a disc the speed
/// is half a step of its force ahead of that in the macroscopic texture.
#[doc(hidden)]
pub fn read_state(s: &Solver) -> Vec<[f32; 4]> {
    let n = s.d.cells() as usize;
    let b = buffer(&s.dev, "state readback", s.f[0].size(), wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST);
    let mut enc = s.dev.create_command_encoder(&Default::default());
    enc.copy_buffer_to_buffer(&s.f[s.cur], 0, &b, 0, b.size());
    s.queue.submit([enc.finish()]);
    b.slice(..).map_async(wgpu::MapMode::Read, |r| r.unwrap());
    let _ = s.dev.poll(wgpu::PollType::wait_indefinitely());
    let view = b.slice(..).get_mapped_range().unwrap();
    let bytes: &[u8] = &view;
    let f: Vec<f32> = if s.opt.compact {
        let table: Vec<f32> = (0..=u16::MAX).map(|h| half(h) / COMPACT_SCALE).collect();
        bytemuck::cast_slice::<u8, u16>(bytes).iter().map(|h| table[*h as usize]).collect()
    } else {
        bytemuck::cast_slice(bytes).to_vec()
    };
    let mut out = vec![[0f32; 4]; n];
    for (i, c) in lattice::C.iter().enumerate() {
        for (o, v) in out.iter_mut().zip(&f[i * n..]) {
            o[0] += v;
            (0..3).for_each(|a| o[a + 1] += v * c[a] as f32);
        }
    }
    out.iter_mut().for_each(|o| (1..4).for_each(|a| o[a] /= 1.0 + o[0]));
    out
}

#[doc(hidden)]
pub fn half(h: u16) -> f32 {
    let (s, e, m) = (if h >> 15 == 1 { -1.0 } else { 1.0 }, (h >> 10 & 31) as i32, (h & 1023) as f32);
    s * match e {
        0 => m * 2f32.powi(-24),
        31 => if m == 0.0 { f32::INFINITY } else { f32::NAN },
        _ => (1.0 + m / 1024.0) * 2f32.powi(e - 15),
    }
}

/// Nearest 16-bit float, ties to even.
fn to_half(v: f32) -> u16 {
    let sign = ((v.to_bits() >> 16) & 0x8000) as u16;
    let a = v.abs();
    if a.is_nan() { return 0x7e00; }
    if a >= 65520.0 { return sign | 0x7c00; }
    // The step between neighbours at this size; below 2^-14 it stays that of the denormals.
    let e = ((a.to_bits() >> 23) as i32 - 127).max(-14);
    let units = (a as f64 * 2f64.powi(10 - e)).round_ties_even() as u16;
    sign | (units + (((e + 14) as u16) << 10))
}
