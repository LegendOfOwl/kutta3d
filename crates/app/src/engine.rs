//! Solver, renderer and scene in one place, without any user interface: the window and the
//! headless `--shot` both run on this.

use crate::{
    builder::{self, Builder, Built, Change, Failed, Request, Tunnel},
    i18n::{Lang, Message},
    metrics::{Metrics, StepController},
    overlay::{LatticeView, Seen},
    setup::Setup,
};
use glam::{Mat4, Vec3, Vec4};
use k3d_geom::{
    scene::{RefValues, Scene},
    types::{Domain, Part},
};
use k3d_render::{Arrow, BodyColor, Camera, Field, Fields, Frame, Prepared, Renderer, SmokeTint, ViewSettings, friction_range};
use k3d_sim::{Loads, SimParams, Solver};
use std::{
    collections::VecDeque,
    sync::{Arc, mpsc},
    time::{Duration, Instant},
};

/// Fastest wall the solver accepts, cells per step (it clamps beyond).
const MAX_WALL_SPEED: f32 = 0.12;
/// Per cent. Enough to keep wakes alive, too little to shake the loads of an attached wing.
pub const DEFAULT_TURBULENCE: f32 = 1.0;
/// Chord passages per second of animation.
const DEFAULT_ANIM_RATE: f32 = 1.5;
/// Reference lengths of wind in which the bodies wander to and fro during a sweep.
pub const SWEEP_WANDER: f32 = 8.0;
/// Below this many cells per chord even lift is only indicative (from the solver's validation).
const RELIABLE_CELLS_PER_CHORD: f32 = 32.0;
/// The same along other bodies: the sphere was checked with 24 and 32.
const RELIABLE_CELLS_PER_LENGTH: f32 = 24.0;
/// Beyond this angle a wing nears stall, which the solver shows only as a rough picture.
const ATTACHED_ALPHA: f32 = 10.0;
/// Wait after the last edit before choosing a new box, because that restarts the flow.
const NEW_BOX_DELAY: Duration = Duration::from_millis(250);
/// Arrow length in chords for a coefficient of 1. The same for lift and drag, so they compare.
const ARROW_SCALE: f32 = 2.2;
pub const LIFT_COLOR: [f32; 3] = [0.30, 0.78, 1.0];
pub const DRAG_COLOR: [f32; 3] = [0.86, 0.56, 0.24];

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum LiftTrust {
    /// Changes with angle are good, absolute values within about 10 %.
    Trend,
    /// Near stall, moving, or not a wing: never checked against known values.
    Qualitative,
    /// Too few cells per chord.
    Coarse,
}

/// Reported by wgpu, on whatever thread noticed it.
pub enum GpuEvent {
    Error(String),
    OutOfMemory,
    /// The driver was reset or updated, or the card was removed. Nothing works after that.
    Lost(String),
}

/// Everything the picture depends on while the flow stands still.
#[derive(PartialEq)]
struct Picture {
    camera: Camera,
    view: ViewSettings,
    world: Vec<Mat4>,
    visible: Vec<bool>,
    selected: Option<usize>,
    /// None while they are hidden: the averages behind them go on changing for a moment.
    arrows: Option<[Arrow; 2]>,
    lattice: u64,
    params: SimParams,
    size: (u32, u32),
}

/// A batch of steps on its way through the GPU.
struct Batch {
    last_step: u64,
    /// Flow time at its end, chord passages since the reset.
    time: f64,
    steps: u32,
}

pub struct Engine {
    pub dev: wgpu::Device,
    pub queue: wgpu::Queue,
    pub render: Renderer,
    pub sim: Option<Solver>,

    /// The scene on screen; may lag behind the edited one while the worker runs.
    pub scene: Arc<Scene>,
    pub parts: Vec<Part>,
    pub world: Vec<Mat4>,
    pub visible: Vec<bool>,
    pub pivot: Vec3,
    pub reference: Option<RefValues>,

    pub tunnel: Tunnel,
    pub camera: Camera,
    pub view: ViewSettings,
    pub alpha: f32,
    pub beta: f32,
    /// Inlet speed in cells per step.
    pub speed: f32,
    /// Turbulence of the oncoming air, per cent of the inlet speed.
    pub turbulence: f32,
    /// Requested Reynolds number on the mean chord.
    pub re: f32,
    /// The walls have a laminar boundary layer, as `Scene::surface` asks at this Reynolds number.
    pub laminar: bool,
    /// Let the bodies wander within one cell, see `SimParams::wander`. Loads are then averaged
    /// over whole periods. Only for a polar sweep: the cells that the walls uncover on their way
    /// make the pressure on the surface blotchy.
    pub wander: f32,
    /// Work out what part of the drag is friction.
    pub split_drag: bool,
    /// Drag coefficients of the pressure on the walls and of the friction by the wall law,
    /// averaged like the forces.
    pub drag_parts: Option<[f32; 2]>,
    pub playhead: f32,
    pub playing: bool,
    /// Chord passages per second of animation.
    pub anim_rate: f32,
    /// Part of a step by which the picture is ahead of the solver. Film mode sets it, so that
    /// what the flow carries moves evenly although the solver takes whole steps.
    pub lead: f32,
    /// The lead of the last picture.
    shown_lead: f32,
    /// Deflection in degrees that replaces the first control surface (demo mode, UDP).
    pub control_override: Option<f32>,
    /// Something outside the scene moves the model, so forces never settle (demo mode).
    pub driven: bool,

    /// The fast analysis drawn on the wing.
    pub lattice: LatticeView,
    pub metrics: Metrics,
    pub controller: StepController,
    /// (z, lift per unit span / dynamic pressure), averaged like the forces.
    pub span_load: Vec<[f32; 2]>,
    /// The animation asks for more wall speed than the solver allows.
    pub wall_limited: bool,
    pub error: Option<Message>,
    /// The user holds the mouse button: put off everything that would restart the flow.
    pub editing: bool,
    /// The GPU device is gone; only the scene can still be saved.
    pub lost: bool,
    /// Pictures drawn so far.
    pub draws: u64,

    builder: Builder,
    /// What the worker is busy with.
    in_flight: Option<Change>,
    /// Counts requests and edits.
    generation: u64,
    /// Age of `scene`. A result of the worker may be older than what was edited meanwhile.
    shown: u64,
    /// The last scene could not be built, so the next request still has to load it.
    scene_failed: bool,
    sent_at: Instant,
    /// Time from sending the last request to having it installed.
    pub build_ms: f32,
    waiting: Option<(Arc<Scene>, Change)>,
    new_box_at: Option<Instant>,
    check_box: bool,
    teleport: bool,
    last_world: Vec<Mat4>,
    outermost: Vec<Vec<Vec3>>,
    batches: VecDeque<Batch>,
    flow_time: f64,
    last_sample_time: f64,
    /// Results up to this step belong to the state before the last change.
    stale_until: u64,
    /// The previous frame advanced the flow, so its duration says something about the solver.
    ran_last_frame: bool,
    /// The last picture, to skip drawing the same one again.
    picture: Option<Picture>,
    /// Layers chosen for blunt bodies and for wings, each remembered while the other is shown.
    looks: [Option<ViewSettings>; 2],
    /// Which of them the current view is.
    look: Option<usize>,
    /// When the flow last advanced; its loads arrive a few frames later.
    flowed_at: Option<Instant>,
    gpu_events: mpsc::Receiver<GpuEvent>,
}

impl Engine {
    /// `setup` comes from the file of the scene. `million_cells` replaces the automatic resolution
    /// if the card can hold it.
    pub fn new(
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        adapter: &wgpu::Adapter,
        scene: Arc<Scene>,
        setup: Option<&Setup>,
        million_cells: Option<u32>,
    ) -> Self {
        let mut tunnel = Tunnel::for_card(adapter, dev);
        if let Some(chosen) = million_cells.filter(|n| builder::CELL_CHOICES.contains(n) && tunnel.affords(*n)) {
            tunnel.million_cells = chosen;
        }
        let (events, gpu_events) = mpsc::channel();
        let losses = events.clone();
        dev.set_device_lost_callback(move |_, reason| {
            let _ = losses.send(GpuEvent::Lost(reason));
        });
        dev.on_uncaptured_error(Arc::new(move |e| {
            let _ = events.send(match e {
                wgpu::Error::OutOfMemory { .. } => GpuEvent::OutOfMemory,
                other => GpuEvent::Error(other.to_string()),
            });
        }));
        let mut view = ViewSettings::default();
        view.arrows.show = false;
        view.studio.tunnel = false;
        let mut engine = Engine {
            dev: dev.clone(),
            queue: queue.clone(),
            render: Renderer::new(dev, queue),
            sim: None,
            scene: scene.clone(),
            parts: vec![],
            world: vec![],
            visible: vec![],
            pivot: Vec3::ZERO,
            reference: None,
            tunnel,
            camera: Camera { yaw: -0.7, pitch: 0.44, ..Default::default() },
            view,
            alpha: default_alpha(&scene),
            beta: 0.0,
            speed: 0.08,
            turbulence: DEFAULT_TURBULENCE,
            re: 1.0e5,
            laminar: false,
            wander: 0.0,
            split_drag: true,
            drag_parts: None,
            playhead: 0.0,
            playing: true,
            anim_rate: DEFAULT_ANIM_RATE,
            lead: 0.0,
            shown_lead: 0.0,
            control_override: None,
            driven: false,
            lattice: LatticeView::default(),
            metrics: Metrics::default(),
            controller: StepController::default(),
            span_load: vec![],
            wall_limited: false,
            error: None,
            editing: false,
            lost: false,
            draws: 0,
            builder: Builder::spawn(dev.clone(), queue.clone()),
            in_flight: None,
            generation: 0,
            shown: 0,
            scene_failed: false,
            sent_at: Instant::now(),
            build_ms: 0.0,
            waiting: None,
            new_box_at: None,
            check_box: false,
            teleport: true,
            last_world: vec![],
            outermost: vec![],
            batches: VecDeque::new(),
            flow_time: 0.0,
            last_sample_time: 0.0,
            stale_until: 0,
            ran_last_frame: false,
            picture: None,
            looks: [None, None],
            look: None,
            flowed_at: None,
            gpu_events,
        };
        if let Some(setup) = setup {
            setup.put_into(&mut engine);
        }
        engine.request(scene, Change::Scene);
        engine
    }

    // ---- building ----

    /// Ask the worker for new geometry. Only the newest request is kept.
    pub fn request(&mut self, scene: Arc<Scene>, change: Change) {
        if self.lost {
            return;
        }
        self.generation += 1;
        let change = if self.scene_failed { Change::Scene } else { change };
        let change = self.waiting.take().map_or(change, |(_, earlier)| earlier.max(change));
        self.waiting = Some((scene, change));
        self.invalidate();
        self.dispatch();
    }

    pub fn is_building(&self) -> bool {
        self.in_flight.is_some() || self.waiting.is_some()
    }

    /// Another scene is on its way. Its angle and time are set already, so the old model would jump.
    fn is_loading_scene(&self) -> bool {
        self.in_flight == Some(Change::Scene) || self.waiting.as_ref().is_some_and(|(_, c)| *c == Change::Scene)
    }

    /// Whether something is due without any input: a new box after an edit, or the last loads.
    pub fn has_plans(&self) -> bool {
        self.new_box_at.is_some() || self.flowed_at.is_some_and(|t| t.elapsed() < Duration::from_millis(500))
    }

    fn dispatch(&mut self) {
        if self.in_flight.is_some() {
            return;
        }
        if let Some((scene, change)) = self.waiting.take() {
            self.builder.send(Request {
                generation: self.generation,
                scene,
                change,
                current: self.sim.as_ref().map(|s| *s.domain()),
                tunnel: self.tunnel,
                alpha: self.alpha,
                beta: self.beta,
            });
            self.in_flight = Some(change);
            self.sent_at = Instant::now();
        }
    }

    /// Take over finished geometry. Returns true when another scene was loaded.
    pub fn update(&mut self) -> bool {
        self.take_gpu_events();
        let mut loaded = false;
        while let Some(result) = self.builder.try_recv() {
            self.in_flight = None;
            match result {
                Ok(built) if self.is_outdated(&built) => {
                    let scene = if self.shown > built.generation { self.scene.clone() } else { built.scene };
                    self.carry_over(scene, built.change);
                }
                Ok(built) => {
                    loaded |= built.change == Change::Scene;
                    self.install(built);
                    self.build_ms = self.sent_at.elapsed().as_secs_f32() * 1000.0;
                }
                // The scene that failed is not the current one any more; judge that one instead.
                Err(Failed { change, .. }) if self.waiting.is_some() => {
                    self.carry_over(self.scene.clone(), change);
                }
                Err(Failed { change, message }) => {
                    self.scene_failed |= change == Change::Scene;
                    self.error = Some(message);
                }
            }
            self.dispatch();
        }
        if self.scene_failed {
            // The box of the scene that is still on screen does not matter any more, and asking for
            // it would load that scene in place of the failed one.
            self.new_box_at = None;
        }
        if self.editing {
            self.new_box_at = self.new_box_at.map(|_| Instant::now() + NEW_BOX_DELAY);
        } else if self.new_box_at.is_some_and(|t| Instant::now() >= t) && !self.is_building() {
            self.new_box_at = None;
            self.request(self.scene.clone(), Change::Tunnel);
        }
        loaded
    }

    fn take_gpu_events(&mut self) {
        for event in self.gpu_events.try_iter().collect::<Vec<_>>() {
            self.handle_gpu_event(event);
        }
    }

    pub fn handle_gpu_event(&mut self, event: GpuEvent) {
        match event {
            GpuEvent::Lost(reason) => {
                eprintln!("GPU device lost: {reason}");
                self.lost = true;
                self.sim = None;
                self.waiting = None;
            }
            GpuEvent::OutOfMemory => {
                // Buffers are missing now, so the solver cannot go on. Fewer cells build a new one.
                self.sim = None;
                self.error = Some(Message::new(
                    "Ekran kartı belleği doldu ve akış durdu. Tünel sekmesinde daha küçük bir hücre sayısı seçin.",
                    "The graphics card ran out of memory and the flow stopped. Choose fewer cells in the Tunnel tab.",
                ));
            }
            GpuEvent::Error(text) => {
                eprintln!("{text}");
                let line = text.lines().find(|l| !l.trim().is_empty()).unwrap_or_default().trim().to_string();
                self.error = Some(Message::with_detail("Ekran kartı hatası", "Graphics error", line));
            }
        }
    }

    /// Whether a result no longer fits what happened since its request.
    fn is_outdated(&self, b: &Built) -> bool {
        let other_box_wanted = self.waiting.as_ref().is_some_and(|(_, change)| *change > Change::Geometry);
        // Poses and colours are shown at once, before the worker answers. A result from before such
        // an edit is still good for its geometry, unless the edited scene has other shapes.
        let same_shapes = || {
            let (old, new) = (&b.scene.objects, &self.scene.objects);
            old.len() == new.len() && old.iter().zip(new).all(|(a, b)| a.shape == b.shape)
        };
        let solver_gone = b.solver.is_none() && self.sim.is_none();
        self.lost || other_box_wanted || solver_gone || (self.shown > b.generation && !same_shapes())
    }

    /// A result was dropped: the next request has to do its work too.
    fn carry_over(&mut self, scene: Arc<Scene>, change: Change) {
        if self.lost {
            return;
        }
        let (scene, waiting) = self.waiting.take().unwrap_or((scene, change));
        self.waiting = Some((scene, waiting.max(change)));
    }

    fn install(&mut self, b: Built) {
        let new_solver = b.solver.is_some();
        if let Some(sim) = b.solver {
            self.render.bind_fields(&fields(&sim));
            self.sim = Some(sim);
        }
        if new_solver || b.change == Change::Scene {
            self.reset();
        }
        let same_parts = new_solver
            || self.parts.len() == b.parts.len()
                && self.parts.iter().zip(&b.parts).all(|(old, new)| Arc::ptr_eq(&old.sdf, &new.sdf));
        if let Some(sim) = &mut self.sim {
            if !same_parts {
                sim.set_parts(&b.parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
            }
            sim.set_moment_ref(b.pivot);
        }
        if self.shown <= b.generation {
            self.scene = b.scene;
            self.shown = b.generation;
        }
        self.parts = b.parts;
        self.color_parts(b.vertices);
        self.outermost = b.outermost;
        self.reference = Some(b.reference);
        self.pivot = b.pivot;
        self.new_box_at = b.needs_new_box.then(|| Instant::now() + NEW_BOX_DELAY);
        self.teleport = true;
        self.invalidate();
        self.place_model();
        if b.change == Change::Scene {
            self.scene_failed = false;
            self.anim_rate = DEFAULT_ANIM_RATE.max(self.slowest_spin_rate());
            self.fit_view(&b.domain);
        }
    }

    /// Show an edit of the current scene that leaves all shapes alone, before the worker answers.
    pub fn show_edited(&mut self, scene: Arc<Scene>) {
        self.generation += 1;
        self.shown = self.generation;
        if let Some((waiting, _)) = &mut self.waiting {
            *waiting = scene.clone();
        }
        self.scene = scene;
        self.color_parts(vec![]);
    }

    fn color_parts(&mut self, vertices: Prepared) {
        for part in &mut self.parts {
            if let Some(object) = self.scene.objects.get(part.object) {
                (part.color, part.own_colors) = (object.color, object.own_colors);
            }
        }
        self.render.set_prepared_parts(&self.parts, vertices);
        self.picture = None;
    }

    /// Animation pace at which the fastest spinning part stays within the solver's wall speed.
    fn slowest_spin_rate(&self) -> f32 {
        let turns_times_radius = |part: &Part| {
            let object = &self.scene.objects[part.object];
            let (lo, hi) = part.mesh.bounds();
            let far = lo.abs().max(hi.abs());
            object.spin.abs() * object.base.scale * far.y.max(far.z)
        };
        let fastest = self.parts.iter().map(turns_times_radius).fold(0.0, f32::max);
        // Wall speed / wind speed = 2 pi * turns * radius / (chord * rate). Keep 10 % in reserve.
        std::f32::consts::TAU * fastest * self.speed / (0.9 * MAX_WALL_SPEED * self.chord())
    }

    /// Rake, slices and layers that suit a newly loaded model, and the camera. The palette is one
    /// choice for all models.
    fn fit_view(&mut self, domain: &Domain) {
        if let Some((lo, hi)) = self.render.bounds(&self.world, &self.visible) {
            let wing = self.reference.filter(|r| r.is_wing);
            let look = usize::from(wing.is_some());
            if let Some(old) = self.look.replace(look) {
                self.looks[old] = Some(self.view.clone());
            }
            let chosen = self.looks[look].clone();
            let is_new = chosen.is_none();
            if let Some(chosen) = chosen {
                self.view = ViewSettings { palette: self.view.palette, ..chosen };
            }
            let rows = self.view.rake.rows;
            self.view.fit(domain, lo, hi);
            if wing.is_some() {
                self.view.rake.height *= 0.4;
            }
            if is_new {
                tune_layers(&mut self.view, wing.is_some());
            } else {
                self.view.rake.rows = rows;
            }
            if let Some(wing) = wing {
                self.view.vortices.threshold = tip_vortex_threshold(self.cells_per_chord(), wing.aspect);
            }
        }
        self.frame_model();
    }

    /// The layers in use and those remembered for the other kind of model, `[blunt body, wing]`.
    pub fn looks(&self) -> [Option<ViewSettings>; 2] {
        let mut looks = self.looks.clone();
        if let Some(look) = self.look {
            looks[look] = Some(self.view.clone());
        }
        looks.iter_mut().flatten().for_each(|v| v.palette = self.view.palette);
        looks
    }

    /// Use these layers when a model of their kind is loaded.
    pub fn set_looks(&mut self, looks: [Option<ViewSettings>; 2]) {
        if let Some(look) = looks.iter().flatten().next() {
            self.view.palette = look.palette;
        }
        self.looks = looks;
    }

    /// Point the camera at the model and the start of its wake.
    pub fn frame_model(&mut self) {
        if let Some((lo, hi)) = self.render.bounds(&self.world, &self.visible) {
            let chord = self.chord();
            let (w, h) = self.render.size();
            self.camera.frame(lo - Vec3::X * 0.3 * chord, hi + Vec3::X * 1.4 * chord, w as f32 / h as f32);
        }
    }

    // ---- state changes ----

    /// The flow is about to change: throw away the averages.
    pub fn invalidate(&mut self) {
        self.metrics.invalidate();
        self.stale_until = self.sim.as_ref().map_or(0, |s| s.steps_done());
        self.last_sample_time = self.flow_time;
    }

    /// Restart from uniform flow.
    pub fn reset(&mut self) {
        if let Some(sim) = &mut self.sim {
            sim.reset();
        }
        self.render.reset_smoke();
        self.metrics.restart();
        self.span_load.clear();
        self.batches.clear();
        self.flow_time = 0.0;
        self.last_sample_time = 0.0;
        self.stale_until = 0;
        self.teleport = true;
        self.picture = None;
    }

    /// The model turns from one frame to the next, and its walls push the air along. For slow,
    /// continuous changes; the averages keep running.
    pub fn turn_to(&mut self, alpha: f32) {
        self.alpha = alpha;
        self.check_box = true;
    }

    pub fn attitude_changed(&mut self) {
        self.teleport = true;
        self.check_box = true;
        self.invalidate();
    }

    /// The playhead jumped, or an edit moved a part: no wall speed from that.
    pub fn pose_jumped(&mut self) {
        self.teleport = true;
        self.invalidate();
    }

    pub fn chord(&self) -> f32 {
        self.reference.map_or(1.0, |r| r.chord).max(1e-5)
    }

    pub fn cells_per_chord(&self) -> f32 {
        self.sim.as_ref().map_or(0.0, |s| self.chord() / s.domain().dx)
    }

    /// What `cells_per_chord` counts along.
    pub fn cells_name(&self, l: Lang) -> &'static str {
        if self.reference.is_some_and(|r| r.is_wing) { l.t("hücre/veter", "cells/chord") } else { l.t("hücre/boy", "cells/length") }
    }

    /// Cells per chord or length from which the numbers mean something.
    pub fn cells_needed(&self) -> f32 {
        if self.reference.is_some_and(|r| r.is_wing) { RELIABLE_CELLS_PER_CHORD } else { RELIABLE_CELLS_PER_LENGTH }
    }

    /// How far the lift readout can be trusted, from the cases the solver was checked with:
    /// attached wings with enough cells per chord.
    pub fn lift_trust(&self) -> LiftTrust {
        if self.cells_per_chord() < self.cells_needed() {
            return LiftTrust::Coarse;
        }
        let is_wing = self.reference.is_some_and(|r| r.is_wing);
        if is_wing && self.alpha.abs() <= ATTACHED_ALPHA && !self.metrics.is_moving() {
            LiftTrust::Trend
        } else {
            LiftTrust::Qualitative
        }
    }

    /// Reynolds number of the flow in the tunnel, after the solver's viscosity limit: the one
    /// asked for, or the highest that the grid resolves.
    pub fn effective_re(&self) -> f32 {
        let solved = self.sim.as_ref().map_or(self.re, |s| s.effective_re() * self.chord() / s.domain().ref_len);
        if solved < self.re * 0.98 { solved } else { self.re }
    }

    /// The grid cannot resolve the Reynolds number asked for.
    pub fn re_limited(&self) -> bool {
        self.effective_re() < self.re
    }

    // ---- one frame ----

    /// Advance by `steps` and draw. Call once per frame; at most one submission. The picture stays
    /// as it is while another scene loads, and while nothing in it changes.
    pub fn tick(&mut self, steps: u32, frame_ms: f32, selected: Option<usize>) {
        if self.sim.is_none() || self.reference.is_none() || self.is_loading_scene() {
            self.ran_last_frame = false;
            return;
        }
        self.update_solver_params();
        self.read_loads(frame_ms);
        self.ran_last_frame = steps > 0;
        // Reading results is where a lost device shows first; encoding on it would panic.
        self.take_gpu_events();
        self.advance_animation(steps);
        self.place_model();
        self.place_lattice();
        self.check_box_after_turn();
        self.check_wall_speed(steps);
        let picture = self.describe_picture(selected);
        if steps > 0 || self.lead != self.shown_lead || self.picture != picture {
            self.picture = picture;
            self.submit(steps, selected);
        }
    }

    fn place_lattice(&mut self) {
        let chord = self.chord();
        let seen = Seen {
            scene: &self.scene,
            parts: &self.parts,
            world: &self.world,
            visible: &self.visible,
            layers: self.view.lattice,
            palette: self.view.palette,
            alpha: self.alpha,
            beta: self.beta,
            playhead: self.playhead,
            pivot: self.pivot,
            chord,
            overridden: self.control_override.is_some(),
        };
        if let Some(overlay) = self.lattice.follow(&seen) {
            self.render.set_overlay(overlay);
        }
    }

    fn describe_picture(&self, selected: Option<usize>) -> Option<Picture> {
        Some(Picture {
            camera: self.camera,
            view: self.view.clone(),
            world: self.world.clone(),
            visible: self.visible.clone(),
            selected,
            arrows: self.view.arrows.show.then(|| self.force_arrows()),
            lattice: self.lattice.version,
            params: self.sim.as_ref()?.params(),
            size: self.render.size(),
        })
    }

    /// Flow time of `steps`, in chord passages.
    fn passages(&self, steps: u32) -> f32 {
        steps as f32 * self.speed / self.cells_per_chord().max(1e-3)
    }

    /// Steps needed for a number of chord passages.
    pub fn steps_for(&self, passages: f32) -> u64 {
        (passages * self.cells_per_chord() / self.speed).round() as u64
    }

    fn update_solver_params(&mut self) {
        let chord = self.chord();
        let Some(sim) = self.sim.as_mut() else { return };
        // The box keeps its reference length while the chord is edited.
        let ref_len = sim.domain().ref_len;
        let re = self.re * ref_len / chord;
        let mut params =
            SimParams { u: self.speed, re, turbulence: 0.01 * self.turbulence, wander: self.wander, friction: self.split_drag, ..sim.params() };
        if sim.params() != params {
            sim.set_params(params);
        }
        // The grid may not reach the Reynolds number asked for; what counts is the one it has.
        params.laminar = self.scene.is_laminar(sim.effective_re() * chord / ref_len) && laminar_fits(sim, &self.tunnel);
        params.shear = self.view.body.needs_shear() && shear_fits(sim, &self.tunnel, params.laminar);
        let rebind = sim.params().shear != params.shear;
        if sim.params() != params {
            sim.set_params(params);
        }
        if rebind {
            self.render.bind_fields(&fields(sim));
        }
        let period = f64::from(self.wander * ref_len / chord);
        if self.metrics.period() != period {
            self.metrics.set_period(period);
            self.invalidate();
        }
        if self.laminar != params.laminar {
            self.laminar = params.laminar;
            self.metrics.polar.clear();
            self.invalidate();
        }
    }

    /// The scene asks for a laminar layer, but the graphics memory set aside does not hold it.
    pub fn laminar_too_large(&self) -> bool {
        self.sim.as_ref().is_some_and(|s| self.scene.is_laminar(self.effective_re()) && !laminar_fits(s, &self.tunnel))
    }

    /// The same for the friction on the surface.
    pub fn shear_too_large(&self) -> bool {
        self.view.body.needs_shear() && self.sim.as_ref().is_some_and(|s| !shear_fits(s, &self.tunnel, self.laminar))
    }

    fn read_loads(&mut self, frame_ms: f32) {
        let Some(loads) = self.sim.as_mut().and_then(|s| s.poll()) else { return };
        if loads.unstable {
            self.reset();
            self.error = Some(Message::new(
                "Akış kararsızlaştı ve yeniden başlatıldı. Giriş hızını düşürmeyi deneyin.",
                "The flow became unstable and was restarted. Try a lower inlet speed.",
            ));
            return;
        }
        while self.batches.front().is_some_and(|b| b.last_step < loads.step) {
            self.batches.pop_front();
        }
        // Taken out, because a paused solver keeps reporting the same step.
        let Some(batch) = self.batches.pop_front_if(|b| b.last_step == loads.step) else { return };
        if self.ran_last_frame {
            self.controller.observe(loads.gpu_ms, frame_ms, batch.steps);
        }
        if loads.step > self.stale_until {
            let dt = batch.time - self.last_sample_time;
            self.last_sample_time = batch.time;
            let weight = self.metrics.sample(self.coefficients(&loads), dt, self.alpha);
            self.average_span_load(&loads, weight);
            self.average_drag_parts(&loads, weight);
        }
    }

    fn coefficients(&self, loads: &Loads) -> Vec4 {
        let Some(r) = self.reference else { return Vec4::NAN };
        let force: Vec3 = loads.parts.iter().map(|p| p.force).sum();
        let moment_z: f32 = loads.parts.iter().map(|p| p.moment.z).sum();
        let wet: f32 = loads.parts.iter().map(|p| p.wet).sum();
        let reversed: f32 = loads.parts.iter().map(|p| p.reversed).sum();
        // Moments about +z are nose down.
        Vec4::new(force.y / r.area, force.x / r.area, -moment_z / (r.area * r.chord), reversed / wet.max(1.0))
    }

    fn average_drag_parts(&mut self, loads: &Loads, weight: f32) {
        let friction: f32 = loads.parts.iter().map(|p| p.friction.x).sum();
        let Some(r) = self.reference.filter(|_| self.split_drag && friction != 0.0) else {
            self.drag_parts = None;
            return;
        };
        let new = [loads.parts.iter().map(|p| p.pressure.x).sum::<f32>() / r.area, friction / r.area];
        let old = self.drag_parts.unwrap_or(new);
        self.drag_parts = Some([0, 1].map(|i| old[i] + weight * (new[i] - old[i])));
    }

    fn average_span_load(&mut self, loads: &Loads, weight: f32) {
        let Some(sim) = &self.sim else { return };
        let d = sim.domain();
        if self.span_load.len() != loads.span.len() {
            self.span_load = (0..loads.span.len()).map(|k| [d.origin.z + k as f32 * d.dx, loads.span[k].y]).collect();
        }
        for (average, force) in self.span_load.iter_mut().zip(&loads.span) {
            average[1] += weight * (force.y - average[1]);
        }
    }

    fn advance_animation(&mut self, steps: u32) {
        let plays = self.playing && self.scene.loop_len > 0.0 && steps > 0;
        if plays {
            let seconds = self.passages(steps) / self.anim_rate;
            self.playhead = (self.playhead + seconds).rem_euclid(self.scene.loop_len);
        }
        if steps > 0 {
            self.metrics.set_moving(plays && moves_by_itself(&self.scene) || self.driven);
        }
    }

    fn place_model(&mut self) {
        self.world = match self.control_override {
            Some(angle) => {
                with_first_control(&self.scene, angle).transforms(self.playhead, self.alpha, self.beta, self.pivot)
            }
            None => self.scene.transforms(self.playhead, self.alpha, self.beta, self.pivot),
        };
        self.visible = self.parts.iter().map(|p| self.scene.objects.get(p.object).is_some_and(|o| o.visible)).collect();
    }

    fn check_box_after_turn(&mut self) {
        if !std::mem::take(&mut self.check_box) {
            return;
        }
        let Some(sim) = &self.sim else { return };
        if builder::sticks_out(sim.domain(), &self.parts, &self.world, &self.visible) {
            self.new_box_at = Some(Instant::now() + NEW_BOX_DELAY);
        }
    }

    fn check_wall_speed(&mut self, steps: u32) {
        self.wall_limited = false;
        let Some(sim) = &self.sim else { return };
        if !self.teleport && steps > 0 && self.last_world.len() == self.world.len() {
            let limit = MAX_WALL_SPEED * sim.domain().dx * steps as f32;
            self.wall_limited = self.outermost.iter().enumerate().any(|(i, points)| {
                let (new, old) = (self.world[i], self.last_world[i]);
                let too_fast = |p: &Vec3| new.transform_point3(*p).distance(old.transform_point3(*p)) > limit;
                self.visible[i] && new != old && points.iter().any(too_fast)
            });
        }
        self.last_world.clone_from(&self.world);
    }

    fn submit(&mut self, steps: u32, selected: Option<usize>) {
        let arrows = self.force_arrows();
        let passages = self.passages(steps);
        let moved = (steps as f32 + self.lead - self.shown_lead).max(0.0);
        self.shown_lead = self.lead;
        let Some(sim) = self.sim.as_mut() else { return };
        sim.set_transforms(&self.world, &self.visible, self.teleport || steps == 0);
        self.teleport = false;
        let mut encoder = self.dev.create_command_encoder(&Default::default());
        sim.encode(&mut encoder, steps);
        self.render.render(
            &mut encoder,
            &Frame {
                camera: self.camera,
                view: &self.view,
                world: &self.world,
                visible: &self.visible,
                selected,
                flow_cells: moved * self.speed,
                time: self.playhead,
                arrows: &arrows,
                friction_range: friction_range(sim.effective_re()),
            },
        );
        self.queue.submit([encoder.finish()]);
        sim.after_submit();
        self.draws += 1;
        if steps > 0 {
            self.flowed_at = Some(Instant::now());
            self.flow_time += f64::from(passages);
            self.batches.push_back(Batch { last_step: sim.steps_done(), time: self.flow_time, steps });
            // Results can get lost when the reader falls behind.
            if self.batches.len() > 128 {
                self.batches.pop_front();
            }
        }
    }

    fn force_arrows(&self) -> [Arrow; 2] {
        let length = ARROW_SCALE * self.chord();
        let m = self.metrics.mean;
        [
            Arrow { from: self.pivot, to: self.pivot + Vec3::Y * m.x * length, color: LIFT_COLOR },
            Arrow { from: self.pivot, to: self.pivot + Vec3::X * m.y * length, color: DRAG_COLOR },
        ]
    }
}

fn fields(sim: &Solver) -> Fields<'_> {
    Fields {
        domain: *sim.domain(),
        macro_view: sim.macro_view(),
        derived_view: sim.derived_view(),
        geo: sim.geo_buffer(),
        shear: Some(sim.shear_buffer()),
    }
}

fn laminar_fits(sim: &Solver, tunnel: &Tunnel) -> bool {
    fits(sim, tunnel, Solver::LAMINAR_BYTES)
}

/// What is painted comes after what the flow needs.
fn shear_fits(sim: &Solver, tunnel: &Tunnel, laminar: bool) -> bool {
    fits(sim, tunnel, Solver::SHEAR_BYTES + if laminar { Solver::LAMINAR_BYTES } else { 0 })
}

fn fits(sim: &Solver, tunnel: &Tunnel, extra_per_cell: u64) -> bool {
    let d = sim.domain();
    Solver::memory_bytes(d, tunnel.compact) + d.cells() * extra_per_cell <= tunnel.memory_budget
}

pub fn default_alpha(scene: &Scene) -> f32 {
    if scene.has_wing() && !scene.ground { 6.0 } else { 0.0 }
}

/// Whether playing the animation moves anything. A loop with a single key is as good as at rest.
fn moves_by_itself(scene: &Scene) -> bool {
    scene.objects.iter().filter(|o| o.visible).any(|o| {
        let keys_differ = o.keys.windows(2).any(|k| k[0].pose != k[1].pose || k[0].ctl != k[1].ctl);
        o.spin != 0.0 || keys_differ
    })
}

/// Layers that read well for wings and for blunt bodies.
fn tune_layers(view: &mut ViewSettings, is_wing: bool) {
    view.smoke.tint = SmokeTint::Swirl;
    if is_wing {
        view.body.color = BodyColor::Cp;
        view.slices.z.on = false;
        (view.rake.rows, view.rake.count) = (2, 96);
        (view.smoke.strength, view.smoke.radius, view.smoke.particles) = (0.55, 0.0045, 250_000);
    } else {
        view.body.color = BodyColor::Neutral;
        (view.slices.z.on, view.slices.z.field, view.slices.z.opacity) = (false, Field::Speed, 0.75);
        (view.rake.rows, view.rake.count) = (7, 84);
        (view.smoke.strength, view.smoke.radius, view.smoke.particles) = (0.45, 0.004, 200_000);
    }
}

/// Q value that shows the tip vortices and little else. Coarse grids smear a vortex over their
/// cells, and slender wings shed weaker ones; the numbers were chosen by eye on the presets.
fn tip_vortex_threshold(cells_per_chord: f32, aspect: f32) -> f32 {
    (4.0 * (cells_per_chord / 35.0).powi(2) * (aspect / 5.0).min(1.0)).clamp(0.3, 6.0)
}

/// A copy of the scene with the first control surface at `angle`, at every key. Cheap enough for
/// every frame: imported meshes are shared, not copied.
fn with_first_control(scene: &Scene, angle: f32) -> Scene {
    let mut scene = scene.clone();
    if let Some(object) = scene.objects.iter_mut().find(|o| !o.control_names().is_empty()) {
        let deflect = |ctl: &mut Vec<f32>| match ctl.first_mut() {
            Some(first) => *first = angle,
            None => ctl.push(angle),
        };
        deflect(&mut object.ctl);
        object.keys.iter_mut().for_each(|k| deflect(&mut k.ctl));
    }
    scene
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::{
        presets,
        scene::{Key, Pose},
    };

    #[test]
    fn only_differing_keys_or_spin_count_as_motion() {
        assert!(moves_by_itself(&presets::get("flap_demo").unwrap()));
        assert!(moves_by_itself(&presets::get("propeller").unwrap()));
        let mut scene = presets::get("wing").unwrap();
        scene.loop_len = 4.0;
        assert!(!moves_by_itself(&scene));
        let object = &mut scene.objects[0];
        object.set_key(Key::default());
        assert!(!moves_by_itself(&Scene { objects: vec![object.clone()], ..Default::default() }));
        object.set_key(Key { t: 1.0, ..Default::default() });
        assert!(!moves_by_itself(&scene));
        let raised = Pose { pos: Vec3::Y, ..Default::default() };
        scene.objects[0].set_key(Key { t: 2.0, pose: raised, ..Default::default() });
        assert!(moves_by_itself(&scene));
        scene.objects[0].visible = false;
        assert!(!moves_by_itself(&scene));
    }
}
