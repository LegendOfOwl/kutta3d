//! Particles with weight: rain, cloud droplets, sand, snow. They feel the drag of the air and
//! gravity, but the air does not feel them. Those that meet a body end there, which gives the
//! catch efficiency. `drops.wgsl` moves them, `drops_draw.wgsl` draws them.

use crate::{
    Moment,
    bodies::PartGpu,
    gpu::{self, Card, Draw, Maker, group},
    world_box,
};
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3, Vec4, vec3};
use k3d_geom::{mesh::TriMesh, types::Domain};
use serde::{Deserialize, Serialize};
use std::sync::{
    Arc,
    atomic::{AtomicU8, Ordering::*},
};
use wgpu::*;

/// Air at sea level, as in the rest of the program: kg/m3 and m2/s.
const AIR_DENSITY: f32 = 1.225;
const AIR_VISCOSITY: f32 = 1.5e-5;
const GRAVITY: f32 = 9.81;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DropKind {
    Rain,
    /// Drizzle and cloud: the droplets that make ice on wings.
    Cloud,
    Sand,
    /// A flake counts as a light ball that falls as fast, about 1 m/s.
    Snow,
}

impl DropKind {
    pub const ALL: [DropKind; 4] = [DropKind::Rain, DropKind::Cloud, DropKind::Sand, DropKind::Snow];

    /// Typical diameter, metres.
    pub fn diameter(self) -> f32 {
        match self {
            DropKind::Rain => 1e-3,
            DropKind::Cloud => 20e-6,
            DropKind::Sand => 0.2e-3,
            DropKind::Snow => 3e-3,
        }
    }

    /// kg/m3.
    pub fn density(self) -> f32 {
        match self {
            DropKind::Rain | DropKind::Cloud => 1000.0,
            DropKind::Sand => 2650.0,
            DropKind::Snow => 25.0,
        }
    }
}

/// Drag of a ball over that of Stokes, after Schiller and Naumann (1933) up to a Reynolds number
/// of 1000, with the constant coefficient 0.44 above.
pub fn drag_factor(re: f32) -> f32 {
    if re < 1000.0 { 1.0 + 0.15 * re.max(0.0).powf(0.687) } else { 0.44 / 24.0 * re }
}

/// How a particle answers the air, with speeds over that of the wind and lengths in world units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DropMotion {
    /// Way in which it takes on the speed of the air by Stokes' drag. Over a length of the body
    /// this is the Stokes number.
    pub stop: f32,
    /// Its Reynolds number when it moves through the air at the speed of the wind.
    pub re: f32,
    /// Speed it gains by falling, per unit of way of the wind.
    pub gravity: f32,
    /// Speed at which it falls in still air.
    pub fall: f32,
}

impl Default for DropMotion {
    fn default() -> Self {
        DropMotion::of(DropKind::Rain, 1.0, 0.15, 10.0)
    }
}

impl DropMotion {
    /// `size` is a factor on the diameter; `metres` the real length of a world unit; `speed` the
    /// real one of the wind in m/s.
    pub fn of(kind: DropKind, size: f32, metres: f32, speed: f32) -> Self {
        let (d, metres, speed) = (kind.diameter() * size.clamp(0.01, 100.0), metres.max(1e-6), speed.max(1e-3));
        let time = kind.density() * d * d / (18.0 * AIR_DENSITY * AIR_VISCOSITY);
        let weight = GRAVITY * (1.0 - AIR_DENSITY / kind.density());
        Self::new(time * speed / metres, speed * d / AIR_VISCOSITY, weight * metres / (speed * speed))
    }

    pub fn new(stop: f32, re: f32, gravity: f32) -> Self {
        // The fall at which drag carries the weight; drag grows with speed, so halving finds it.
        let (mut low, mut high) = (0.0, stop * gravity);
        for _ in 0..50 {
            let v = 0.5 * (low + high);
            if v * drag_factor(re * v) < stop * gravity { low = v } else { high = v }
        }
        DropMotion { stop, re, gravity, fall: 0.5 * (low + high) }
    }
}

/// What the bodies have caught since the last change.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Caught {
    /// Particles that struck a body.
    pub hits: u32,
    /// Those that would have, had they flown straight on.
    pub straight: u32,
    /// Reference lengths of wind over which was counted.
    pub wind: f32,
}

impl Caught {
    /// Total catch efficiency: what arrives, over what flies towards the frontal area.
    pub fn efficiency(&self) -> Option<f32> {
        (self.straight >= 200).then(|| self.hits as f32 / self.straight as f32)
    }
}

/// One moment of the followed particle or of the air beside it.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Pod, Zeroable)]
pub struct TrackPoint {
    pub pos: Vec3,
    /// Cells of flow since the start.
    pub age: f32,
    /// Over that of the wind.
    pub speed: f32,
    pub cp: f32,
    /// 0 flying, 1 on a body, 2 out of the tunnel.
    pub end: f32,
    pub pad: f32,
}

/// Paths of a followed particle and of a weightless one released with it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Track {
    pub heavy: Vec<TrackPoint>,
    pub air: Vec<TrackPoint>,
}

impl Track {
    pub fn is_over(&self) -> bool {
        [&self.heavy, &self.air].iter().all(|t| t.last().is_some_and(|p| p.end > 0.0))
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Drop {
    pos: Vec3,
    age: f32,
    vel: Vec3,
    mark: f32,
}

/// A point of a surface with its share of the area, in the frame of its part.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Sample {
    pos: Vec3,
    /// Number of the part and the normal as snorm 8 bit each.
    part_n: u32,
}

/// Of these one in sixteen is drawn. The others fly unseen, closer around the body: they are for the
/// counts, which need many more than a calm picture. Both numbers are multiples of 16.
const DROPS: u32 = 480_000;
const DROPS_ECONOMY: u32 = 96_000;
const SHOWN: u32 = 16;
/// Margin around the body where particles are released, in reference lengths: of those that are
/// drawn and of those that are counted. The lift of a wing takes in what comes from a little below.
const MARGIN: f32 = 0.4;
const MARGIN_COUNTED: f32 = 0.15;
/// Wind after which old counts lose half their weight, reference lengths.
const MEMORY: f32 = 40.0;
/// Points of a followed path.
const TRACK_POINTS: u32 = 1024;
/// Counters, then two particles, before the points.
const TRACK_HEAD: u64 = 16 + 2 * 32;
const FREE: u8 = 0;
const BUSY: u8 = 1;
const READY: u8 = 2;

struct Slot {
    buf: Buffer,
    state: Arc<AtomicU8>,
    epoch: u32,
    wind: f32,
    points: u32,
}

#[derive(Clone, Copy, PartialEq, Debug)]
struct Plan {
    count: u32,
    /// Cells of flow.
    life: f32,
    motion: DropMotion,
}

/// Rectangle across the flight of undisturbed particles, from which they start.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub(crate) struct Window {
    middle: Vec3,
    half: [f32; 2],
}

pub(crate) struct Layer {
    drops: Buffer,
    /// Hits and area per cell, only while they are shown.
    pub caught: Buffer,
    samples: Buffer,
    sample_count: u32,
    sample_area: f32,
    /// The meshes that `samples` belong to.
    sampled: Vec<Arc<TriMesh>>,
    track: Buffer,
    rw: BindGroup,
    ro: BindGroup,
    plan: Option<Plan>,
    clock: f64,
    window: Window,
    placed: (Vec<Mat4>, Vec<bool>),
    /// A body moved and has not rested since.
    unsettled: bool,
    /// Counting starts anew with the next picture.
    pub recount: bool,
    /// Particles that arrive per cell area of the free stream, and the wind meanwhile.
    free: f64,
    wind: f32,
    slots: Vec<Slot>,
    epoch: u32,
    pub result: Caught,
    /// Where to release the followed particle, until that is done.
    wanted: Option<Vec3>,
    /// Points written, and the way since the last one.
    points: Option<(u32, f32)>,
    path: Track,
}

pub(crate) struct Pipes {
    advance: ComputePipeline,
    area: ComputePipeline,
    halve: ComputePipeline,
    track: ComputePipeline,
    draw: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        let compute = |entry| m.compute(entry, "drops", &m.l.drops_rw);
        Pipes {
            advance: compute("cs_drops"),
            area: compute("cs_area"),
            halve: compute("cs_halve"),
            track: compute("cs_track"),
            draw: m.draw(Draw {
                shader: "drops_draw",
                group: Some(&m.l.smoke),
                ..Draw::in_scene("drops", "vs_drops", "fs_drops", (CompareFunction::Greater, false))
            }),
        }
    }
}

/// What one picture has to do.
pub(crate) struct Work {
    count: u32,
    shown: u32,
    pub uniforms: [Vec4; 6],
    advance: bool,
    restart: bool,
    halve: bool,
    track: bool,
}

fn storage(dev: &Device, label: &str, size: u64) -> Buffer {
    let usage = BufferUsages::STORAGE | BufferUsages::COPY_DST | BufferUsages::COPY_SRC;
    dev.create_buffer(&BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false })
}

impl Layer {
    pub fn new(card: &Card, t: &gpu::Targets, parts: &Buffer) -> Layer {
        let dev = &card.dev;
        let drops = storage(dev, "drops", 32);
        let caught = storage(dev, "caught", 16);
        let samples = storage(dev, "surface samples", 16);
        let track = storage(dev, "followed path", TRACK_HEAD + 64 * u64::from(TRACK_POINTS));
        let (rw, ro) = groups(card, t, &drops, &track, &caught, &samples, parts);
        let slots = (0..3)
            .map(|_| Slot {
                buf: dev.create_buffer(&BufferDescriptor {
                    label: Some("drops readback"),
                    size: track.size(),
                    usage: BufferUsages::MAP_READ | BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                }),
                state: Arc::new(AtomicU8::new(FREE)),
                epoch: 0,
                wind: 0.0,
                points: 0,
            })
            .collect();
        Layer {
            drops,
            caught,
            samples,
            sample_count: 0,
            sample_area: 0.0,
            sampled: vec![],
            track,
            rw,
            ro,
            plan: None,
            clock: 0.0,
            window: Window::default(),
            placed: (vec![], vec![]),
            unsettled: true,
            recount: true,
            free: 0.0,
            wind: 0.0,
            slots,
            epoch: 0,
            result: Caught::default(),
            wanted: None,
            points: None,
            path: Track::default(),
        }
    }

    pub fn rebind(&mut self, card: &Card, t: &gpu::Targets, parts: &Buffer) {
        (self.rw, self.ro) = groups(card, t, &self.drops, &self.track, &self.caught, &self.samples, parts);
    }

    /// Start over with the next picture.
    pub fn forget(&mut self) {
        self.plan = None;
        self.result = Caught::default();
        self.wanted = None;
        self.points = None;
        self.path = Track::default();
    }

    pub fn follow(&mut self, from: Vec3) {
        self.wanted = Some(from);
        self.points = None;
        self.path = Track::default();
    }

    pub fn unfollow(&mut self) {
        self.wanted = None;
        self.points = None;
        self.path = Track::default();
    }

    /// The followed path, once there is one.
    pub fn track(&self) -> Option<&Track> {
        Some(&self.path).filter(|p| !p.heavy.is_empty())
    }

    /// Counts can be read while the layer runs and nothing moves.
    fn is_counting(&self) -> bool {
        !self.unsettled
    }

    /// The bookkeeping of one picture. Returns the work, and whether the bind groups changed.
    pub fn prepare(
        &mut self,
        Card { dev, queue: q, .. }: &Card,
        m: &Moment,
        parts: &[PartGpu],
        (world, visible): (&[Mat4], &[bool]),
        (motion, kind): (DropMotion, DropKind),
        show_catch: bool,
    ) -> (Work, bool) {
        let (d, advance) = (&m.d, m.advance);
        let mut rebind = false;
        let bounds = body_box(parts, world, visible);
        let (window, needed) = release_window(d, bounds, motion.fall);
        let quarter = 0.25 * d.n[0] as f32;
        let plan = Plan { count: if m.economy { DROPS_ECONOMY } else { DROPS }, life: (needed / quarter).ceil().max(5.0) * quarter, motion };
        self.window = window;

        let moved = self.placed.0 != world || self.placed.1 != visible;
        if moved {
            self.placed = (world.to_vec(), visible.to_vec());
            self.unsettled = true;
        }
        // Released again once the body rests: those on their way started in front of its old place.
        let fill = self.plan != Some(plan) || (self.unsettled && !moved);
        if self.unsettled && moved {
            self.recount = true;
        }
        if fill {
            self.plan = Some(plan);
            self.unsettled = moved;
            self.recount = true;
        }
        let size = u64::from(plan.count) * size_of::<Drop>() as u64;
        if self.drops.size() != size {
            self.drops = storage(dev, "drops", size);
            rebind = true;
        }
        let cells = if show_catch { d.cells() * 8 } else { 16 };
        if self.caught.size() != cells {
            self.caught = storage(dev, "caught", cells);
            (self.recount, rebind) = (true, true);
        }
        let same = self.sampled.len() == parts.len() && self.sampled.iter().zip(parts).all(|(a, b)| Arc::ptr_eq(a, &b.mesh));
        if show_catch && !same {
            self.sampled = parts.iter().map(|p| p.mesh.clone()).collect();
            let (samples, area) = surface_samples(&self.sampled, d.dx);
            (self.sample_count, self.sample_area) = (samples.len() as u32, area);
            self.samples = storage(dev, "surface samples", (samples.len().max(1) * size_of::<Sample>()) as u64);
            q.write_buffer(&self.samples, 0, bytemuck::cast_slice(&samples));
            (self.recount, rebind) = (true, true);
        }

        self.clock = (self.clock + f64::from(advance / plan.life)) % 65536.0;
        let restart = std::mem::take(&mut self.recount);
        if restart {
            (self.free, self.wind) = (0.0, 0.0);
            self.epoch = self.epoch.wrapping_add(1);
            self.result = Caught::default();
        }
        let less = (MARGIN - MARGIN_COUNTED) * d.ref_len;
        let counts = self.is_counting() && !fill;
        if counts {
            let [a, b] = window.half.map(|h| h - less);
            let area = 4.0 * f64::from(a * b) / f64::from(d.dx * d.dx);
            self.free += f64::from(advance) * f64::from(plan.count - plan.count / SHOWN) / f64::from(plan.life) / area;
            self.wind += advance * d.dx / d.ref_len;
        }
        let halve = self.wind > MEMORY;
        if halve {
            self.free *= 0.5;
            self.wind *= 0.5;
        }

        // The followed pair: a new point for every cell of flow, the last one moves on until then.
        if let Some(from) = self.wanted.take() {
            let start = Drop { pos: from, age: 1.0, vel: vec3(1.0, -motion.fall, 0.0), mark: 0.0 };
            q.write_buffer(&self.track, 16, bytemuck::cast_slice(&[start, Drop { vel: Vec3::X, ..start }]));
            self.points = Some((1, 0.0));
            self.epoch = self.epoch.wrapping_add(1);
        }
        let mut track = false;
        if let Some((n, way)) = self.points.filter(|_| !self.path.is_over()) {
            let way = way + advance;
            let next = if way >= 1.0 { (n + 1, 0.0) } else { (n, way) };
            track = next.0 <= TRACK_POINTS;
            if track {
                self.points = Some(next);
            }
        }

        let speed = (1.0 + motion.fall * motion.fall).sqrt();
        let scale = 4096.0 / 256.0 / self.free.max(1e-9);
        let uniforms = [
            Vec4::new(plan.count as f32, plan.life, self.clock.fract() as f32, if fill { plan.life } else { advance }),
            Vec4::new(self.clock.floor() as f32, motion.stop / d.dx, motion.re, motion.gravity * d.dx),
            window.middle.extend(motion.fall),
            Vec4::new(window.half[0], window.half[1], counts as u32 as f32, (counts && show_catch) as u32 as f32),
            // Dimmed until something has arrived.
            Vec4::new(scale as f32, (self.wind / 2.0).min(1.0), self.sample_area, speed),
            Vec4::new(self.points.map_or(0, |p| p.0 - 1) as f32, advance, less, kind as u32 as f32),
        ];
        (Work { count: plan.count, shown: plan.count / SHOWN, uniforms, advance: fill || advance > 0.0, restart, halve, track }, rebind)
    }

    pub fn encode(&mut self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, w: &Work) {
        if w.restart {
            enc.clear_buffer(&self.track, 0, Some(16));
            enc.clear_buffer(&self.caught, 0, None);
        }
        {
            let mut p = enc.begin_compute_pass(&ComputePassDescriptor { label: Some("drops"), timestamp_writes: None });
            p.set_bind_group(0, globals, &[]);
            self.compute(&mut p, &card.p.drops, w);
        }
        self.read(enc);
    }

    fn compute(&self, p: &mut ComputePass, pipes: &Pipes, w: &Work) {
        p.set_bind_group(1, &self.rw, &[]);
        if w.restart && self.caught.size() > 16 {
            p.set_pipeline(&pipes.area);
            p.dispatch_workgroups(self.sample_count.div_ceil(64).min(65535), 1, 1);
        }
        if w.advance {
            p.set_pipeline(&pipes.advance);
            p.dispatch_workgroups(w.count.div_ceil(64), 1, 1);
        }
        if w.track {
            p.set_pipeline(&pipes.track);
            p.dispatch_workgroups(1, 1, 1);
        }
        if w.halve {
            p.set_pipeline(&pipes.halve);
            let n = (self.caught.size() / 8) as u32;
            p.dispatch_workgroups(n.min(1 << 20).div_ceil(64), n.div_ceil(1 << 20), 1);
        }
    }

    pub fn draw(&self, p: &mut RenderPass, pipes: &Pipes, w: &Work) {
        p.set_pipeline(&pipes.draw);
        p.set_bind_group(1, &self.ro, &[]);
        p.draw(0..4, 0..w.shown);
    }

    /// Copy the counts and the path out. They arrive some pictures later, see `poll`.
    fn read(&mut self, enc: &mut CommandEncoder) {
        let points = self.points.map_or(0, |p| p.0);
        let Some(s) = self.slots.iter_mut().find(|s| s.state.load(Acquire) == FREE) else { return };
        enc.copy_buffer_to_buffer(&self.track, 0, &s.buf, 0, TRACK_HEAD + 64 * u64::from(points));
        (s.epoch, s.wind, s.points) = (self.epoch, self.wind, points);
        s.state.store(BUSY, Release);
        let state = s.state.clone();
        enc.map_buffer_on_submit(&s.buf, MapMode::Read, .., move |r| state.store(if r.is_ok() { READY } else { FREE }, Release));
    }

    /// Take over what has arrived. The device has to be polled by somebody.
    pub fn poll(&mut self) {
        for s in &mut self.slots {
            if s.state.load(Acquire) != READY {
                continue;
            }
            if s.epoch == self.epoch
                && let Ok(view) = s.buf.slice(..).get_mapped_range()
            {
                let bytes: &[u8] = &view;
                let head: [u32; 4] = bytemuck::pod_read_unaligned(&bytes[..16]);
                // Three copies are under way at most, and an older one must not win.
                if s.wind >= self.result.wind || s.wind < 0.6 * self.result.wind {
                    self.result = Caught { hits: head[0] / 16, straight: head[1] / 16, wind: s.wind };
                }
                if s.points as usize >= self.path.air.len() && s.points > 0 {
                    let from = TRACK_HEAD as usize;
                    let all: Vec<TrackPoint> = bytemuck::pod_collect_to_vec(&bytes[from..from + 64 * s.points as usize]);
                    self.path = Track { heavy: flight(all.iter().step_by(2)), air: flight(all.iter().skip(1).step_by(2)) };
                }
            }
            s.buf.unmap();
            s.state.store(FREE, Release);
        }
    }
}

/// The points up to the end of the flight.
fn flight<'a>(points: impl Iterator<Item = &'a TrackPoint>) -> Vec<TrackPoint> {
    let mut out: Vec<TrackPoint> = vec![];
    for p in points {
        if out.last().is_some_and(|l| l.end > 0.0) {
            break;
        }
        out.push(*p);
    }
    out
}

fn groups(card: &Card, t: &gpu::Targets, drops: &Buffer, track: &Buffer, caught: &Buffer, samples: &Buffer, parts: &Buffer) -> (BindGroup, BindGroup) {
    let view = |v| BindingResource::TextureView(v);
    let all = [drops, track, caught, samples, parts].map(|b| b.as_entire_binding());
    (
        group(&card.dev, &card.l.drops_rw, &(0..).zip(all).collect::<Vec<_>>()),
        group(&card.dev, &card.l.smoke, &[(0, drops.as_entire_binding()), (1, view(&t.vol)), (2, view(&t.hit))]),
    )
}

/// World bounds from the corners of the own boxes: rough for turned parts, but cheap for any mesh.
fn body_box(parts: &[PartGpu], world: &[Mat4], visible: &[bool]) -> Option<(Vec3, Vec3)> {
    let mut b: Option<(Vec3, Vec3)> = None;
    for (i, p) in parts.iter().enumerate() {
        let Some([lo, hi]) = p.bounds.filter(|_| visible.get(i).copied().unwrap_or(true)) else { continue };
        let m = world.get(i).copied().unwrap_or(Mat4::IDENTITY);
        for k in 0..8 {
            let corner = Vec3::select(glam::BVec3::new(k & 1 > 0, k & 2 > 0, k & 4 > 0), hi, lo);
            let c = m.transform_point3(corner);
            let (lo, hi) = b.get_or_insert((c, c));
            (*lo, *hi) = (lo.min(c), hi.max(c));
        }
    }
    b
}

/// Across the way of particles that fall while the wind carries them, far enough upstream and as
/// large as the body looks from there with a margin. Every point of it feeds the same area of the
/// oncoming stream, so the catch has no bias. Also how long the longest flight takes, in cells.
fn release_window(d: &Domain, body: Option<(Vec3, Vec3)>, fall: f32) -> (Window, f32) {
    let (lo, hi) = world_box(d);
    let (a, b) = body.unwrap_or((0.5 * (lo + hi) - 0.5 * d.ref_len, 0.5 * (lo + hi) + 0.5 * d.ref_len));
    let (c, h) = (0.5 * (a + b), 0.5 * (b - a));
    let speed = (1.0 + fall * fall).sqrt();
    let way = vec3(1.0, -fall, 0.0) / speed;
    let margin = MARGIN * d.ref_len;
    let half = [h.x * way.y.abs() + h.y * way.x + margin, h.z + margin];
    let before = h.x * way.x + h.y * way.y.abs() + (a.x - lo.x).max(d.ref_len);
    let middle = c - way * before;
    let first = middle.x - half[0] * way.y.abs();
    (Window { middle, half }, 1.1 * (hi.x - first) / d.dx)
}

/// Points spread evenly over the area of all surfaces, enough for some forty in every cell that
/// they cross, and the area that each stands for.
fn surface_samples(meshes: &[Arc<TriMesh>], dx: f32) -> (Vec<Sample>, f32) {
    let mut faces: Vec<(f64, usize, [Vec3; 3])> = vec![];
    let mut area = 0.0f64;
    for (i, m) in meshes.iter().enumerate() {
        for t in &m.tri {
            let c = m.corners(t);
            let a = 0.5 * f64::from((c[1] - c[0]).cross(c[2] - c[0]).length());
            if a > 0.0 && a.is_finite() {
                area += a;
                faces.push((area, i, c));
            }
        }
    }
    if faces.is_empty() {
        return (vec![], 0.0);
    }
    let n = (40.0 * area / f64::from(dx * dx)).clamp(131072.0, 1048576.0) as usize;
    let mut face = 0;
    let samples = (0..n)
        .map(|k| {
            let at = (k as f64 + 0.5) / n as f64 * area;
            while face + 1 < faces.len() && faces[face].0 < at {
                face += 1;
            }
            let (_, part, c) = faces[face];
            // A low-discrepancy point of the square, folded into the triangle.
            let [mut u, mut v] = [0.754_877_666_246_69, 0.569_840_290_998_05].map(|r: f64| ((k + 1) as f64 * r).fract() as f32);
            if u + v > 1.0 {
                (u, v) = (1.0 - u, 1.0 - v);
            }
            let (e, f) = (c[1] - c[0], c[2] - c[0]);
            let m = e.cross(f).normalize_or_zero().to_array().map(|x| (x * 127.0).round() as i8 as u8);
            Sample { pos: c[0] + e * u + f * v, part_n: u32::from_le_bytes([m[0], m[1], m[2], part as u8]) }
        })
        .collect();
    (samples, (area / n as f64) as f32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BodyColor, Fields, Renderer, ViewSettings, tests::gpu};
    use k3d_geom::{
        presets,
        scene::{BakeCache, DomainParams},
    };

    /// Water in still air: the measured 4.03 m/s of a drop of 1 mm (Gunn and Kinzer 1949), and
    /// Stokes' 1.2 cm/s of a cloud droplet.
    #[test]
    fn drops_fall_as_fast_as_they_should() {
        let fall = |kind, size| DropMotion::of(kind, size, 1.0, 10.0).fall * 10.0;
        println!("{} {} {} {}", fall(DropKind::Rain, 1.0), fall(DropKind::Cloud, 1.0), fall(DropKind::Sand, 1.0), fall(DropKind::Snow, 1.0));
        assert!((fall(DropKind::Rain, 1.0) - 4.03).abs() < 0.25);
        assert!((fall(DropKind::Cloud, 1.0) - 0.0119).abs() < 0.0003);
        assert!((0.7..1.3).contains(&fall(DropKind::Snow, 1.0)));
        // Drag is continuous where the law changes, and the weight balances it.
        assert!((drag_factor(1000.1) / drag_factor(999.9) - 1.0).abs() < 0.01);
        for kind in DropKind::ALL {
            let m = DropMotion::of(kind, 1.7, 3.0, 25.0);
            assert!((m.fall * drag_factor(m.re * m.fall) / (m.stop * m.gravity) - 1.0).abs() < 1e-3, "{kind:?}");
        }
        // The fall does not depend on the wind, the Stokes number grows with it.
        let (slow, fast) = (DropMotion::of(DropKind::Rain, 1.0, 1.0, 5.0), DropMotion::of(DropKind::Rain, 1.0, 1.0, 50.0));
        assert!((slow.fall * 5.0 / (fast.fall * 50.0) - 1.0).abs() < 1e-3 && (fast.stop / slow.stop - 10.0).abs() < 1e-3);
    }

    #[test]
    fn the_window_lies_upstream_and_covers_the_body() {
        let d = Domain { n: [200, 80, 60], dx: 0.03, origin: vec3(-1.5, -1.2, 0.015), symmetric: true, ground: false, ref_len: 1.0 };
        let (a, b) = (vec3(-0.3, -0.1, -1.2), vec3(0.8, 0.2, 1.2));
        for fall in [0.0, 0.4, 3.0] {
            let (w, way) = release_window(&d, Some((a, b)), fall);
            let along = vec3(1.0, -fall, 0.0).normalize();
            let up = vec3(-along.y, along.x, 0.0);
            for k in 0..8 {
                let c = vec3([a.x, b.x][k & 1], [a.y, b.y][k >> 1 & 1], [a.z, b.z][k >> 2]) - w.middle;
                assert!(c.dot(along) >= 0.99 && c.dot(up).abs() < w.half[0] - 0.39 && c.z.abs() < w.half[1] - 0.39, "{fall} {c}");
            }
            assert!(w.middle.x + way * d.dx > world_box(&d).1.x);
        }
    }

    #[test]
    fn samples_cover_the_area_of_a_sphere() {
        let parts = presets::get("sphere").unwrap().build(0.05, &mut BakeCache::default());
        let (samples, each) = surface_samples(&[parts[0].mesh.clone()], 0.05);
        let area = samples.len() as f32 * each;
        assert!((area / std::f32::consts::PI - 1.0).abs() < 0.02, "{area}");
        let above = samples.iter().filter(|s| s.pos.y > 0.0).count();
        assert!((above * 2).abs_diff(samples.len()) < samples.len() / 100);
        assert!(samples.iter().all(|s| (s.part_n as i8) as f32 * s.pos.x >= -1.0));
    }

    fn only_drops() -> ViewSettings {
        let mut v = ViewSettings::default();
        (v.dye.on, v.vortices.on, v.drops.on) = (false, false, true);
        v
    }

    /// Without a body they fly on a straight line at the speed of the wind, sinking as fast as the
    /// drag law says, however long their response is against the step.
    #[test]
    #[ignore = "needs a graphics card"]
    fn undisturbed_particles_fly_straight() {
        let gpu = gpu();
        let d = Domain { n: [240, 160, 40], dx: 0.025, origin: vec3(-1.5, -3.0, 0.0125), symmetric: true, ground: false, ref_len: 1.0 };
        for motion in [
            DropMotion::new(1e-5, 0.01, 0.0),
            DropMotion::of(DropKind::Cloud, 1.0, 0.15, 10.0),
            DropMotion::of(DropKind::Snow, 1.0, 0.5, 12.0),
            DropMotion::of(DropKind::Rain, 1.0, 0.15, 10.0),
        ] {
            let mut r = Renderer::new(&gpu.dev, &gpu.q);
            gpu.blow(&mut r, d);
            for k in 0..200 {
                gpu.frame_with(&mut r, &only_drops(), &[], [0.4, 1.6, 0.0, 2.9][k % 4], motion);
            }
            let layer = r.drops.as_ref().unwrap();
            let w = layer.window;
            let along = vec3(1.0, -motion.fall, 0.0);
            let up = vec3(motion.fall, 1.0, 0.0).normalize();
            let (mut worst, mut seen) = (0f32, 0);
            for a in gpu.read::<Drop>(&layer.drops).iter().filter(|a| a.age > 0.0) {
                // Back along its line: it has to come from the window.
                let from = a.pos - along * ((a.age - 1.0) * d.dx) - w.middle;
                worst = worst.max((a.vel - along).length()).max(from.dot(along.normalize()).abs() / d.dx * 0.1);
                assert!(from.dot(up).abs() < w.half[0] * 1.01 && from.z.abs() < w.half[1] * 1.01);
                seen += 1;
            }
            println!("{motion:?}: {seen} in flight, worst error {worst:.5}");
            assert!(seen > 100_000 && worst < 0.004, "{motion:?} {worst}");
        }
    }

    /// Particles too heavy for the air paint the cosine of the angle to the wind on a sphere, and
    /// strike it all. The followed one ends where it was aimed at.
    #[test]
    #[ignore = "needs a graphics card"]
    fn heavy_particles_paint_a_cosine() {
        let gpu = gpu();
        let scene = presets::get("sphere").unwrap();
        for million in [1.0, 4.0] {
            let domain = scene.auto_domain(&DomainParams {
                alpha: (0.0, 0.0), beta: 0.0, budget_cells: (million * 1e6) as u64, margin: 1.0, symmetric: true, ground: false, clearance: None,
            });
            let parts = scene.build(domain.dx, &mut BakeCache::default());
            let world = scene.transforms(0.0, 0.0, 0.0, scene.pivot());
            let mut sim = k3d_sim::Solver::new(&gpu.dev, &gpu.q, domain, k3d_sim::SimParams { u: 0.08, re: 1e5, ..Default::default() });
            sim.set_parts(&parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
            sim.set_transforms(&world, &[true], true);
            sim.run(20);
            let mut r = Renderer::new(&gpu.dev, &gpu.q);
            r.set_parts(&parts);
            r.bind_fields(&Fields { domain, macro_view: sim.macro_view(), derived_view: sim.derived_view(), geo: sim.geo_buffer(), shear: None });
            let mut view = only_drops();
            view.body.color = BodyColor::Catch;
            let motion = DropMotion::new(1e6, 0.0, 0.0);
            let (lo, hi) = r.bounds(&world, &[true]).unwrap();
            let (c, radius) = (0.5 * (lo + hi), 0.5 * (hi.x - lo.x));
            gpu.frame_with(&mut r, &view, &world, 1.0, motion);
            let aim = c + vec3(-0.8, 0.6, 0.0) * radius;
            r.follow(aim - Vec3::X);
            for _ in 0..(10.0 / domain.dx) as u32 {
                gpu.frame_with(&mut r, &view, &world, 1.0, motion);
            }
            let e = r.caught().unwrap().efficiency().unwrap();
            let end = *r.track().unwrap().heavy.last().unwrap();
            let layer = r.drops.as_ref().unwrap();
            let scale = 4096.0 / 256.0 / layer.free as f32;
            // By the cosine of the angle to the wind, in tenths.
            let mut bins = [[0f32; 2]; 10];
            for (i, h) in gpu.read::<[u32; 2]>(&layer.caught).iter().enumerate() {
                let [nx, ny] = [domain.n[0] as usize, domain.n[1] as usize];
                let p = domain.origin + domain.dx * vec3((i % nx) as f32, (i / nx % ny) as f32, (i / nx / ny) as f32) - c;
                let bin = (-p.x / p.length() * 10.0).floor();
                if (0.0..10.0).contains(&bin) {
                    bins[bin as usize][0] += h[0] as f32;
                    bins[bin as usize][1] += h[1] as f32;
                }
            }
            let beta = bins.map(|b| b[0] / b[1] * scale);
            println!("{:.0} cells across: total {e:.4}, by tenths of the cosine {beta:.3?}, followed one {:.2} cells off its aim", 1.0 / domain.dx, end.pos.distance(aim) / domain.dx);
            assert!((e - 1.0).abs() < 0.005, "{e}");
            for (k, b) in beta.iter().enumerate().skip(1) {
                assert!((b - (k as f32 + 0.5) / 10.0).abs() < 0.05, "{k}: {b}");
            }
            assert!(end.end == 1.0 && end.pos.distance(aim) < 0.6 * domain.dx);
        }
    }
}
