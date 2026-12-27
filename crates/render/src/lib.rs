//! Offscreen 3D renderer of the wind tunnel: studio, bodies, slice planes,
//! smoke, streamlines, vortices, arrows. It reads the solver's textures
//! through `Fields` and knows nothing else about it.
//!
//! `Renderer::output` holds gamma-encoded sRGB values in Rgba8Unorm, which is
//! what egui's `register_native_texture` expects.
//!
//! `render` uploads its uniforms through the queue, so encode at most one
//! frame per submission.

mod air;
mod bodies;
mod camera;
mod drops;
mod dye;
mod globals;
mod gpu;
mod mean;
mod oil;
mod overlay;
mod palette;
mod post;
mod shocks;
mod smoke;
mod studio;
mod tape;
mod tape_cloud;
#[cfg(test)]
mod tests;
mod view;
mod vortices;

pub use camera::{Camera, PITCH_LIMIT};
pub use drops::{Caught, DropKind, DropMotion, Track, TrackPoint, drag_factor};
pub use overlay::TRACK_COLORS;
pub use smoke::{life as smoke_life, particles as smoke_particles};
pub use tape::{Play, Shot, ShotError, shot_words};
pub use tape_cloud::{cloud_bytes, is_cloud};
pub use palette::{Palette, catch_color, field_color, field_range, friction_color};
pub use view::*;

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3, Vec4, vec3};
use globals::Globals;
use gpu::{Card, group, volume_texture};
use k3d_geom::mesh::{RenderVertex, TriMesh};
use k3d_geom::types::{Domain, Part};
use smoke::Seeds;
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

/// What every layer wants to know of the picture being made.
#[derive(Clone, Copy)]
struct Moment {
    /// Whether there is a flow; without one the domain is a stand-in.
    flow: bool,
    /// Whether the solver gives the wall shear.
    shear: bool,
    d: Domain,
    /// The visible box.
    lo: Vec3,
    hi: Vec3,
    /// Reference length, never zero.
    l: f32,
    /// Cells that the free stream moved since the last picture.
    advance: f32,
    paused: bool,
    economy: bool,
}

impl Frame<'_> {
    fn is_visible(&self, part: usize) -> bool {
        self.visible.get(part).copied().unwrap_or(true)
    }

    fn is_blade(&self, part: usize) -> bool {
        self.spinners.iter().any(|s| s.part == part)
    }

    /// Places of the parts and whether they are walls. Turning blades disturb neither the averages of the flow
    /// nor what the walls catch.
    fn walls(&self, parts: usize) -> (Vec<Mat4>, Vec<bool>) {
        let still = |(i, m): (usize, &Mat4)| if self.is_blade(i) { Mat4::IDENTITY } else { *m };
        let walls = match self.spinners {
            [] => self.visible.to_vec(),
            _ => (0..parts).map(|i| self.is_visible(i) && !self.is_blade(i)).collect(),
        };
        (self.world.iter().enumerate().map(still).collect(), walls)
    }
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

/// Vertices of meshes that `Renderer::set_prepared_parts` has not seen yet.
pub type Prepared = Vec<(Arc<TriMesh>, Vec<RenderVertex>)>;

pub struct Renderer {
    card: Card,
    t: gpu::Targets,
    globals: Buffer,
    sampler: Sampler,
    group0: BindGroup,
    vortices: vortices::Layer,
    /// For slow graphics cards: fewer grains of dye, and new light on the smoke only every few
    /// pictures while the flow runs, and longer strides through it.
    pub economy: bool,
    /// For so many pictures the volume smoke may be shown as it was. It is carried along all the same.
    pub smoke_rests: u32,
    domain: Option<Domain>,
    bodies: bodies::Layer,
    shocks: shocks::Layer,
    smoke: smoke::Layer,
    air: air::Layer,
    dye: dye::Layer,
    /// Particles with weight, only while they are shown.
    drops: Option<drops::Layer>,
    /// Whether the graphics memory holds the catch on the surfaces, 8 bytes per cell.
    pub allow_catch: bool,
    oil: oil::Layer,
    /// Whether the solver gives the wall shear.
    has_shear: bool,
    /// What the solver writes: velocity and pressure.
    field: Option<TextureView>,
    recorder: Option<tape::Recorder>,
    /// While it is under way.
    count: Option<tape_cloud::Counter>,
    /// While a recording is shown in place of the flow, and what its shaders see of the flow.
    player: Option<(tape::Player, BindGroup)>,
    mean: mean::Layer,
    studio: studio::Layer,
    overlay: overlay::Layer,
}

/// What one picture has to do.
struct Work {
    smoke: smoke::Work,
    air: air::Work,
    /// Whether the surfaces show what they catch of the drops.
    catch: bool,
    drops: Option<drops::Work>,
    vortices: vortices::Work,
    mean: mean::Work,
    dye: dye::Work,
    oil: bool,
    seeds: Seeds,
    drawn: Vec<usize>,
    outline: bool,
    studio: studio::Work,
    overlay: overlay::Work,
}

impl Work {
    fn reads_depth(&self) -> bool {
        self.vortices.on || self.smoke.on || self.dye.on
    }
}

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
        Renderer::with(Card::new(dev, queue))
    }

    /// Another renderer for a second flow beside this one. It shares the compiled shaders, which
    /// are most of the work of making one.
    pub fn twin(&self) -> Renderer {
        Renderer::with(self.card.clone())
    }

    fn with(card: Card) -> Renderer {
        let (dev, l) = (&card.dev, &*card.l);
        let t = gpu::targets(dev, l, 64, 64);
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
        let group0 = group0(dev, l, &globals, &sampler, &blank, &blank, &geo, &geo);
        let vortices = vortices::Layer::new(&card, &t, blank);
        let bodies = bodies::Layer::new(&card);
        let dye = dye::Layer::new(&card, dye::Around { t: &t, parts: &bodies.buf, light: vortices.light() });
        Renderer {
            drops: None,
            allow_catch: true,
            oil: oil::Layer::default(),
            has_shear: false,
            field: None,
            recorder: None,
            count: None,
            player: None,
            mean: mean::Layer::new(&card),
            studio: studio::Layer::new(dev),
            overlay: overlay::Layer::new(dev),
            shocks: shocks::Layer::new(&card),
            smoke: smoke::Layer::new(&card, &t),
            air: air::Layer::new(&card, &t),
            t,
            globals,
            sampler,
            group0,
            vortices,
            economy: false,
            smoke_rests: 0,
            domain: None,
            bodies,
            dye,
            card,
        }
    }

    /// Returns true if `output` is a new view. Zero sizes become one pixel.
    pub fn resize(&mut self, w: u32, h: u32) -> bool {
        let max = self.card.dev.limits().max_texture_dimension_2d;
        let (w, h) = (w.clamp(1, max), h.clamp(1, max));
        if (w, h) == (self.t.w, self.t.h) {
            return false;
        }
        self.t = gpu::targets(&self.card.dev, &self.card.l, w, h);
        self.vortices.rebind(&self.card, &self.t);
        self.rebind_particles();
        true
    }

    fn rebind_particles(&mut self) {
        self.smoke.rebind(&self.card, &self.t);
        self.air.rebind(&self.card, &self.t);
        self.dye.rebind(&self.card, dye::Around { t: &self.t, parts: &self.bodies.buf, light: self.vortices.light() });
        if let Some(f) = &mut self.drops {
            f.rebind(&self.card, &self.t, &self.bodies.buf);
        }
    }

    /// What the bodies catch of the particles with weight, while these are shown.
    pub fn caught(&self) -> Option<Caught> {
        self.drops.as_ref().map(|f| f.result)
    }

    /// Count anew from the next picture on: the flow has changed.
    pub fn recount_catch(&mut self) {
        if let Some(f) = &mut self.drops {
            f.recount = true;
        }
    }

    /// Release one particle and one weightless grain of air at a point and draw their ways.
    pub fn follow(&mut self, from: Vec3) {
        if let Some(f) = &mut self.drops {
            f.follow(from);
        }
    }

    pub fn unfollow(&mut self) {
        if let Some(f) = &mut self.drops {
            f.unfollow();
        }
    }

    pub fn track(&self) -> Option<&Track> {
        self.drops.as_ref().and_then(drops::Layer::track)
    }

    /// Graphics over the model until the next call. They are not tied to `ViewSettings`.
    pub fn set_overlay(&mut self, overlay: Option<Overlay>) {
        self.overlay.set(&self.card, overlay);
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
    pub fn set_prepared_parts(&mut self, parts: &[Part], ready: Prepared) {
        // A new colour moves no dye.
        if self.bodies.set(&self.card, parts, ready) {
            self.dye.set_bodies(&self.card.queue, &self.bodies.parts.iter().map(|p| &*p.mesh).collect::<Vec<_>>());
        }
    }

    /// World bounds of the visible parts, for framing and `ViewSettings::fit`.
    pub fn bounds(&self, world: &[Mat4], visible: &[bool]) -> Option<(Vec3, Vec3)> {
        self.bodies.bounds(world, visible)
    }

    /// Attach the solver's outputs; call again for a new solver or domain.
    pub fn bind_fields(&mut self, f: &Fields) {
        let shear = f.shear.filter(|b| b.size() == f.domain.cells() * 8);
        self.has_shear = shear.is_some();
        self.field = Some(f.macro_view.clone());
        self.group0 = group0(&self.card.dev, &self.card.l, &self.globals, &self.sampler, f.macro_view, f.derived_view, f.geo, shear.unwrap_or(f.geo));
        if self.domain.map(|d| (d.n, d.symmetric)) != Some((f.domain.n, f.domain.symmetric)) {
            self.vortices.resize_grid(&self.card, &self.t, f.domain.n, f.domain.symmetric);
            self.rebind_particles();
        }
        if self.domain != Some(f.domain) {
            self.count = None;
            self.vortices.forget(&self.card);
            self.mean.forget();
            self.smoke.forget();
            self.dye.forget();
            self.air.forget();
            self.drops.iter_mut().for_each(drops::Layer::forget);
        }
        self.domain = Some(f.domain);
    }

    /// The box in which shocks are told, which may be wider than that of the flow and has cells of its own, and how strong they are
    /// in each (first channel, 0..1). Without a view only recordings have them.
    pub fn bind_shocks(&mut self, d: Domain, strength: Option<&TextureView>) {
        self.shocks.bind(d, strength.cloned());
    }

    /// The fourth channel of `Fields::derived_view` is smoke, 0..1, instead of the one that seeps from the walls. A recording of it is shown the same way.
    pub fn take_smoke_of_flow(&mut self) {
        self.vortices.told = true;
    }

    /// Release the smoke, the dye and the grid of air anew, filled in along the current flow.
    pub fn reset_smoke(&mut self) {
        self.smoke.forget();
        self.dye.forget();
        self.air.forget();
        self.drops.iter_mut().for_each(drops::Layer::forget);
        self.mean.forget();
        self.vortices.forget(&self.card);
    }

    /// Get ready to take moments of the smoke lines and of the pressure on the walls. `room`: for so many cells at the walls.
    /// `clouds`: of the volume smoke and of the shocks too, which have to be shown then. Once one takes more than so many bytes in
    /// a moment, the next ones are taken at half resolution, which looks a little softer.
    pub fn start_tape(&mut self, smoke: &Smoke, rake: &Rake, room: u32, clouds: [Option<u64>; 2]) {
        self.recorder = self.domain.map(|d| {
            let boxes = [Some(d), self.shocks.domain()];
            let taker = |k: usize| clouds[k].zip(boxes[k]).map(|(most, d)| tape_cloud::Taker::new(&self.card, &d, most, k == 1));
            tape::Recorder::new(&self.card, smoke::particles(smoke, rake, &d), room, [taker(0), taker(1)])
        });
    }

    pub fn end_tape(&mut self) {
        self.recorder = None;
    }

    /// Count how much of the tunnel is full of the volume smoke of the last picture. Returns whether there is any to count.
    pub fn count_smoke(&mut self, enc: &mut CommandEncoder) -> bool {
        let Some(d) = self.domain.as_ref().filter(|_| self.vortices.has_smoke()) else { return false };
        self.count = Some(tape_cloud::Counter::new(enc, &self.card, &self.group0, d, self.vortices.show()));
        true
    }

    pub fn is_counting(&self) -> bool {
        self.count.is_some()
    }

    /// The share of the tunnel, once, when `count_smoke` has it. Nothing if it got lost: then `is_counting` ends without it.
    pub fn smoke_share(&mut self) -> Option<f32> {
        let blocks = self.count.as_ref()?.result()?;
        self.count = None;
        let blocks = blocks?;
        Some((64.0 * blocks as f32 / self.domain?.cells() as f32).min(1.0))
    }

    /// Whether another moment can be taken before the next ones have arrived.
    pub fn takes_shots(&self) -> bool {
        self.recorder.as_ref().is_some_and(tape::Recorder::is_ready)
    }

    /// Take the moment of the picture just encoded, with the smoke that `start_tape` was told of. `moved`: the walls stand
    /// elsewhere than at the last one.
    pub fn take_shot(&mut self, enc: &mut CommandEncoder, moved: bool) {
        if let (Some(recorder), Some(d)) = (&mut self.recorder, &self.domain) {
            let shown = [Some((self.vortices.show(), *d)), self.shocks.live()];
            recorder.take(enc, &self.card, &self.group0, d, (&self.smoke, shown), moved);
        }
    }

    /// The next moment that has arrived or failed, in the order in which they were taken.
    pub fn next_shot(&mut self) -> Option<Result<Shot, ShotError>> {
        self.recorder.as_mut()?.next()
    }

    /// Draw the smoke and the pressure from a recording until this is called with `None`. The solver writes them anew
    /// with its next steps.
    pub fn play(&mut self, play: Option<Play>) {
        match (&mut self.player, play) {
            (_, None) => self.player = None,
            (Some((player, _)), Some(play)) => player.set(play),
            (None, Some(play)) => {
                let player = tape::Player::new(&self.card, play);
                let around = group0(&self.card.dev, &self.card.l, &self.globals, &self.sampler, &player.blank, &player.blank, &player.no_geo, &player.no_geo);
                self.player = Some((player, around));
            }
        }
    }

    /// One picture of the flow as it is now.
    pub fn render(&mut self, enc: &mut CommandEncoder, f: &Frame) {
        let m = self.moment(f);
        let w = self.prepare(&m, f);
        self.card.queue.write_buffer(&self.globals, 0, bytemuck::bytes_of(&self.uniforms(&m, f, &w)));

        if let (Some((player, around)), Some(field)) = (&mut self.player, &self.field) {
            player.encode(enc, &self.card, around, &m, (&self.smoke, &w.smoke), field);
            if w.vortices.on {
                player.encode_cloud(enc, &self.card, &self.group0, &m, self.vortices.show());
            }
        }
        self.shocks.prepare(&m, &f.view.shocks);
        let boxed = self.shocks.domain().filter(|_| self.shocks.is_on());
        let recorded = self.player.as_mut().zip(boxed).and_then(|((player, _), d)| player.shocks(enc, &self.card, &self.group0, d.n));
        self.shocks.show(&self.card, recorded, &self.t, w.vortices.on);
        self.encode_flow(enc, &m, &w);
        if let (Some(layer), Some(work)) = (&mut self.drops, &w.drops) {
            layer.encode(enc, &self.card, &self.group0, work);
        }
        self.encode_solids(enc, &w);
        if w.vortices.on {
            self.vortices.march(enc, &self.card, &self.group0, &self.t);
        }
        if w.dye.on {
            self.dye.splat(enc, &self.card, &self.group0, &self.t, &w.dye);
        }
        if w.reads_depth() || self.shocks.is_on() {
            self.encode_translucent(enc, &w);
        }
        if w.outline {
            self.bodies.mask(enc, &self.card, &self.group0, &self.t, &w.drawn, f.selected);
        }
        post::encode(enc, &self.card, &self.group0, &self.t, f.view.post.bloom > 0.0);
    }

    fn moment(&self, f: &Frame) -> Moment {
        let nothing = Domain { n: [1; 3], dx: 1.0, origin: vec3(-1.0, -1.0, 0.0), symmetric: false, ground: false, ref_len: 1.0 };
        let d = self.domain.unwrap_or(nothing);
        let (lo, hi) = world_box(&d);
        Moment {
            flow: self.domain.is_some(),
            shear: self.has_shear,
            d,
            lo,
            hi,
            l: d.ref_len.max(1e-6),
            advance: if f.flow_cells.is_finite() { f.flow_cells.max(0.0) } else { 0.0 },
            paused: f.flow_cells == 0.0,
            economy: self.economy,
        }
    }

    /// Bring all layers to this picture: clocks, buffers, and what is to do. The order matters where a layer
    /// takes something from one before it.
    fn prepare(&mut self, m: &Moment, f: &Frame) -> Work {
        let v = f.view;
        let (still, walls) = f.walls(self.bodies.parts.len());
        let smoke = match &self.player {
            Some((player, _)) => self.smoke.prepare_tape(&self.card, &self.t, m, v, player),
            None => self.smoke.prepare(&self.card, &self.t, m, v),
        };
        let air = self.air.prepare(&self.card, &self.t, m, &v.air_grid);
        let catch = m.flow && v.drops.on && self.allow_catch && v.body.show && v.body.color == BodyColor::Catch;
        let drops = self.prepare_drops(m, f, (&still, &walls), catch);
        let recorded = self.player.as_ref().map(|(player, _)| player.has_cloud());
        let vortices = self.vortices.prepare(&self.card, m, f, recorded);
        let mean = self.mean.prepare(&self.card, m, &v.streamlines, air.on, &still);
        let dye = self.dye.prepare(&self.card, dye::Around { t: &self.t, parts: &self.bodies.buf, light: self.vortices.light() }, m, &v.dye);
        let oil = self.oil.prepare(&self.card, m, &v.body, &self.dye, &self.bodies.buf);
        let seeds = Seeds::new(m, &v.rake, &smoke);
        let rake = ((smoke.on && !v.smoke.inlet) || mean.on).then_some(&seeds);
        let track = self.drops.as_ref().and_then(drops::Layer::track);
        Work {
            drawn: self.bodies.place(&self.card.queue, f),
            outline: self.bodies.has_outline(f),
            studio: self.studio.prepare(&self.card, m, v, rake, f.camera.eye()),
            overlay: self.overlay.prepare(&self.card, f, self.t.h as f32, track),
            smoke,
            air,
            catch,
            drops,
            vortices,
            mean,
            dye,
            oil,
            seeds,
        }
    }

    fn prepare_drops(&mut self, m: &Moment, f: &Frame, walls: (&[Mat4], &[bool]), catch: bool) -> Option<drops::Work> {
        if !m.flow || !f.view.drops.on {
            if self.drops.take().is_some() {
                self.bodies.bind_catch(&self.card, None);
            }
            return None;
        }
        let new = self.drops.is_none();
        let layer = self.drops.get_or_insert_with(|| drops::Layer::new(&self.card, &self.t, &self.bodies.buf));
        layer.poll();
        let (work, rebind) = layer.prepare(&self.card, m, &self.bodies.parts, walls, (f.drops, f.view.drops.kind), catch);
        if new || rebind {
            layer.rebind(&self.card, &self.t, &self.bodies.buf);
            self.bodies.bind_catch(&self.card, Some(&layer.caught));
        }
        Some(work)
    }

    /// Once all clocks have been advanced.
    fn uniforms(&self, m: &Moment, f: &Frame, w: &Work) -> Globals {
        let v = f.view;
        let mut vortices = self.vortices.uniforms(&w.vortices, m, &v.vortices);
        vortices[2].w = w.mean.blend;
        Globals {
            slices: studio::slice_uniforms(m, v),
            rake: w.seeds.uniforms(&v.rake),
            smoke: self.smoke.uniforms(&w.smoke, &v.smoke, m.l),
            stream: self.mean.uniform(&v.streamlines, m.l),
            vortices,
            dye: self.dye.uniforms(&w.dye, &v.dye, m.d.dx),
            post: post::uniform(&v.post, w.outline),
            misc: Vec4::new(bodies::paint(m, &v.body, w.catch), m.lo.y, m.d.ground as u32 as f32, studio::floor_pitch(m)),
            oil: oil::uniform(m, f.friction_range),
            air: self.air.uniforms(&w.air, &v.air_grid),
            drops: w.drops.as_ref().map_or([Vec4::ZERO; 6], |w| w.uniforms),
            spinners: globals::spinners(f, w.vortices.swept),
            ..Globals::new(m, f, self.size())
        }
    }

    /// Everything that the flow carries, and what is gathered from it.
    fn encode_flow(&mut self, enc: &mut CommandEncoder, m: &Moment, w: &Work) {
        if !(w.dye.on || w.vortices.on) {
            self.vortices.drop_light();
        }
        if !(w.smoke.moves() || w.oil || w.air.moves() || w.dye.on || w.mean.on || w.vortices.on) {
            return;
        }
        let pipes = &*self.card.p;
        let mut p = enc.begin_compute_pass(&ComputePassDescriptor { label: Some("flow particles"), timestamp_writes: None });
        p.set_bind_group(0, &self.group0, &[]);
        self.smoke.compute(&mut p, &pipes.smoke, &w.smoke);
        self.oil.compute(&mut p, &pipes.oil, w.oil);
        self.dye.compute(&mut p, &pipes.dye, &w.dye);
        self.mean.compute(&mut p, &pipes.mean, m, &w.mean, &w.seeds);
        if let Some(average) = self.mean.field() {
            self.air.compute(&mut p, &self.card, &w.air, average);
        }
        // The dye is lit through the same clouds.
        self.vortices.compute(&mut p, &self.card, m, &w.vortices, w.dye.on, self.smoke_rests);
    }

    /// Everything that is hidden or not by the depth buffer alone.
    fn encode_solids(&self, enc: &mut CommandEncoder, w: &Work) {
        let (t, pipes) = (&self.t, &*self.card.p);
        let last = !w.reads_depth() && !self.shocks.is_on();
        let mut p = enc.begin_render_pass(&RenderPassDescriptor {
            label: Some("solids"),
            color_attachments: &[Some(RenderPassColorAttachment {
                view: &t.color_ms,
                depth_slice: None,
                resolve_target: last.then_some(&t.hdr),
                ops: Operations { load: LoadOp::Clear(Color::BLACK), store: if last { StoreOp::Discard } else { StoreOp::Store } },
            })],
            depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                view: &t.depth,
                depth_ops: Some(Operations { load: LoadOp::Clear(0.0), store: StoreOp::Store }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        let is_glass = |i: &usize| self.overlay.is_glass(*i);
        p.set_bind_group(0, &self.group0, &[]);
        self.studio.draw_background(&mut p, &pipes.studio);
        self.bodies.draw(&mut p, &pipes.bodies, w.drawn.iter().copied().filter(|i| !is_glass(i)));
        self.overlay.draw_sheet(&mut p, &pipes.overlay);
        self.oil.draw(&mut p, &pipes.oil, w.oil);
        self.overlay.draw_arrows(&mut p, &pipes.overlay, &w.overlay);
        self.studio.draw_floor_and_lines(&mut p, &self.card, &w.studio);
        self.mean.draw(&mut p, &pipes.mean, &w.mean, &w.seeds);
        self.studio.draw_slices(&mut p, &pipes.studio, &w.studio);
        self.overlay.draw_hidden_arrows(&mut p, &pipes.overlay, &w.overlay);
        self.bodies.draw_glass(&mut p, &pipes.bodies, w.drawn.iter().copied().filter(is_glass));
        if last {
            self.draw_on_top(&mut p, w);
        }
    }

    /// What samples the depth buffer needs a pass that does not write it.
    fn encode_translucent(&self, enc: &mut CommandEncoder, w: &Work) {
        let (t, pipes) = (&self.t, &*self.card.p);
        let mut p = enc.begin_render_pass(&RenderPassDescriptor {
            label: Some("translucent"),
            color_attachments: &[Some(RenderPassColorAttachment {
                view: &t.color_ms,
                depth_slice: None,
                resolve_target: Some(&t.hdr),
                ops: Operations { load: LoadOp::Load, store: StoreOp::Discard },
            })],
            // Read-only, so the composite can sample it at the same time.
            depth_stencil_attachment: Some(RenderPassDepthStencilAttachment { view: &t.depth, depth_ops: None, stencil_ops: None }),
            ..Default::default()
        });
        p.set_bind_group(0, &self.group0, &[]);
        self.vortices.composite(&mut p, &pipes.vortices, &w.vortices, t);
        self.shocks.draw(&mut p, &pipes.shocks);
        self.dye.lay_over(&mut p, &pipes.dye, &w.dye, t);
        self.smoke.draw(&mut p, &pipes.smoke, &w.smoke);
        self.draw_on_top(&mut p, w);
    }

    /// Last in whichever pass is the last.
    fn draw_on_top(&self, p: &mut RenderPass, w: &Work) {
        let pipes = &*self.card.p;
        if let (Some(layer), Some(work)) = (&self.drops, &w.drops) {
            layer.draw(p, &pipes.drops, work);
        }
        self.air.draw(p, &pipes.air, &w.air);
        self.overlay.draw_ink(p, &pipes.overlay, &w.overlay);
    }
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
