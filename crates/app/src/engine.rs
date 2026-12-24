//! Solver, renderer and scene in one place, without any user interface: the window and the
//! headless `--shot` both run on this.

use crate::{
    builder::{self, Builder, Built, Change, Failed, Request, Tunnel},
    i18n::{Lang, Message},
    metrics::{Metrics, StepController},
    overlay::{LatticeView, Seen},
    rotor::{self, Job, Pace, RotorReport, Rotors},
    setup::Setup,
};
use glam::{Mat4, Vec3, Vec4};
use k3d_geom::{
    scene::{RefValues, Scene, Shape, attitude},
    types::{Domain, Part},
};
use k3d_render::{Arrow, BodyColor, Camera, DropMotion, Field, Fields, Frame, Overlay, Prepared, Renderer, SmokeTint, Spinner, ViewSettings, friction_range};
use k3d_sim::{Disc, Loads, SimParams, Solver};
use std::{
    collections::VecDeque,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc,
    },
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
pub const THRUST_COLOR: [f32; 3] = [0.52, 0.82, 0.52];
/// Most that a blade turns between two pictures, as a share of the way to the next blade: more, and it
/// would seem to stand or to run backwards.
const TURN_LIMIT: f32 = 0.11;
/// The flow starts anew when its speed changes by more than this factor.
const OTHER_PACE: f32 = 1.3;
/// Rain is only shown while the wind has this share of the measuring speed.
const RAIN_WIND: f32 = 0.6;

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
    arrows: Option<Vec<Arrow>>,
    lattice: u64,
    params: SimParams,
    drops: DropMotion,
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
    /// Mean chord in metres and speed in m/s of the real thing: they decide how rain and dust move.
    pub real: [f32; 2],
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
    /// Blade elements of the rotors in the scene.
    pub rotors: Rotors,
    /// Ncrit and trip of the fast analysis, which the blades share with the wings.
    pub surface: [f32; 2],
    /// Inlet speed and measuring speed with these rotors.
    pub pace: Pace,
    /// Wind in the tunnel of the real thing, m/s; in hover a light one that is not there in reality.
    pub wind: f32,
    /// Wind and fastest slipstream over it that suit both of two flows.
    pub shared_wind: Option<[f32; 2]>,
    /// How far the blades of every object are drawn turned, and by how much since the last picture.
    blade_turns: Vec<[f32; 2]>,
    /// Object of every rotor on screen with its matrix, without that turn.
    rotor_places: Vec<(usize, Mat4)>,
    /// Places and wind of the discs in the flow; None: there are new loads.
    discs_from: Option<(Vec<(usize, Mat4)>, f32)>,
    /// Fastest slipstream over the wind, for these reports in this wind.
    wake: (Vec<usize>, f32, f32),
    /// What keeps a rotor from acting on the air.
    pub rotor_problem: Option<Message>,
    /// What the discs did in the last batch, for checks.
    #[cfg(test)]
    pub last_discs: Vec<k3d_sim::DiscLoad>,
    /// The graphics on the wings alone, to which those of the blades are added.
    wing_overlay: Option<Overlay>,
    blades_drawn: bool,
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
    /// The graphics memory was full; the owner decides what to do about it.
    pub out_of_memory: bool,
    /// The last tunnel asked for could not be made.
    pub tunnel_refused: bool,

    /// The scene last asked for or shown, which may still be on its way.
    newest: Arc<Scene>,

    /// The design in the second flow, on the first of two that are compared.
    pub beside: Option<Arc<Scene>>,
    /// The box of the first flow, on the second one.
    pub follows: Option<Domain>,
    /// The second one asks the first for a box that suits both.
    pub wants_box: bool,
    /// Moves the model of the second flow by less than a cell, so that its nose lies between the
    /// cells as that of the first does, and puts it on the same ground.
    pub shift: Vec3,
    nose: Option<Vec3>,
    /// End of the colour scale of the friction, on the second flow that of the first.
    friction_end: Option<f32>,
    /// Playhead of the first flow after its last frame.
    seen_playhead: f32,
    /// Set by the device at once, for both flows.
    gone: Arc<AtomicBool>,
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
        let gone = Arc::new(AtomicBool::new(false));
        let noticed = gone.clone();
        dev.set_device_lost_callback(move |_, reason| {
            noticed.store(true, Ordering::Relaxed);
            let _ = losses.send(GpuEvent::Lost(reason));
        });
        dev.on_uncaptured_error(Arc::new(move |e| {
            let _ = events.send(match e {
                wgpu::Error::OutOfMemory { .. } => GpuEvent::OutOfMemory,
                other => GpuEvent::Error(other.to_string()),
            });
        }));
        let mut engine = Engine::assemble((dev, queue), Renderer::new(dev, queue), tunnel, scene.clone(), gpu_events, gone);
        if let Some(setup) = setup {
            setup.put_into(&mut engine);
        }
        engine.request(scene, Change::Scene);
        engine
    }

    /// A second flow on the same card, for another design. Errors of the card are reported by the
    /// first one. It starts when `follow_box` gives it a box.
    pub fn twin(&self, scene: Arc<Scene>) -> Self {
        let silent = mpsc::channel().1;
        Engine::assemble((&self.dev, &self.queue), self.render.twin(), self.tunnel, scene, silent, self.gone.clone())
    }

    fn assemble(
        (dev, queue): (&wgpu::Device, &wgpu::Queue),
        render: Renderer,
        tunnel: Tunnel,
        scene: Arc<Scene>,
        gpu_events: mpsc::Receiver<GpuEvent>,
        gone: Arc<AtomicBool>,
    ) -> Self {
        let mut view = ViewSettings::default();
        view.arrows.show = false;
        view.studio.tunnel = false;
        Engine {
            dev: dev.clone(),
            queue: queue.clone(),
            render,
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
            real: [0.15, 10.0],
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
            rotors: Rotors::default(),
            surface: [9.0, 1.0],
            pace: Pace::new(0.08, 1.0),
            wind: 10.0,
            shared_wind: None,
            blade_turns: vec![],
            rotor_places: vec![],
            wake: Default::default(),
            discs_from: None,
            rotor_problem: None,
            #[cfg(test)]
            last_discs: vec![],
            wing_overlay: None,
            blades_drawn: false,
            lattice: LatticeView::default(),
            metrics: Metrics::default(),
            controller: StepController::default(),
            span_load: vec![],
            wall_limited: false,
            error: None,
            editing: false,
            lost: false,
            out_of_memory: false,
            tunnel_refused: false,
            newest: scene.clone(),
            beside: None,
            follows: None,
            wants_box: false,
            shift: Vec3::ZERO,
            nose: None,
            friction_end: None,
            seen_playhead: 0.0,
            gone,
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
        }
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
        self.newest = scene.clone();
        self.waiting = Some((scene, change));
        self.invalidate();
        self.dispatch();
    }

    /// The same scene once more, for something else that has changed.
    pub fn request_again(&mut self, change: Change) {
        self.request(self.newest.clone(), change);
    }

    pub fn is_building(&self) -> bool {
        self.in_flight.is_some() || self.waiting.is_some()
    }

    /// Another scene is on its way. Its angle and time are set already, so the old model would jump.
    pub fn is_loading_scene(&self) -> bool {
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
                lacks_discs: self.sim.as_ref().is_some_and(|s| !s.has_disc_shaders()),
                tunnel: self.tunnel,
                alpha: self.alpha,
                beta: self.beta,
                beside: self.beside.clone(),
                follow: self.follows,
            });
            self.in_flight = Some(change);
            self.sent_at = Instant::now();
        }
    }

    /// Take over finished geometry. Returns true when another scene was loaded.
    pub fn update(&mut self) -> bool {
        self.take_gpu_events();
        let jobs = self.rotor_jobs();
        if let Some(others) = self.rotors.follow(jobs) {
            self.discs_from = None;
            // Whoever turned the model has said so already, and one that moves by itself never comes to rest.
            if others {
                self.invalidate();
            }
        }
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
                    self.tunnel_refused |= change > Change::Geometry;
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
            if self.follows.is_some() {
                self.wants_box = true;
            } else {
                self.request(self.scene.clone(), Change::Tunnel);
            }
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
                self.out_of_memory = true;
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
        if new_solver {
            self.discs_from = None;
        }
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
            sim.set_moment_ref(b.pivot + self.shift);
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
        self.nose = b.nose;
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
        self.newest = scene.clone();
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
            if !object.shape.is_solid() {
                return 0.0;
            }
            let (lo, hi) = part.mesh.bounds();
            let far = lo.abs().max(hi.abs());
            object.spin.abs() * object.base.scale * far.y.max(far.z)
        };
        let fastest = self.parts.iter().map(turns_times_radius).fold(0.0, f32::max);
        // Wall speed / wind speed = 2 pi * turns * radius / (chord * rate). Keep 10 % in reserve.
        std::f32::consts::TAU * fastest * self.pace.unit / (0.9 * MAX_WALL_SPEED * self.chord())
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
        self.frame_beside(None);
    }

    pub fn bounds(&self) -> Option<(Vec3, Vec3)> {
        self.render.bounds(&self.world, &self.visible)
    }

    /// The same, with room for a second model that is seen with the same camera.
    pub fn frame_beside(&mut self, other: Option<(Vec3, Vec3)>) {
        if let Some((lo, hi)) = self.bounds() {
            let (lo, hi) = other.map_or((lo, hi), |o| (lo.min(o.0), hi.max(o.1)));
            let chord = self.chord();
            let (w, h) = self.render.size();
            self.camera.frame(lo - Vec3::X * 0.3 * chord, hi + Vec3::X * 1.4 * chord, w as f32 / h as f32);
        }
    }

    // ---- state changes ----

    /// The flow is about to change: throw away the averages.
    pub fn invalidate(&mut self) {
        self.metrics.invalidate();
        self.render.recount_catch();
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
        self.blade_turns.clear();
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
        let solved = self.sim.as_ref().map_or(self.re, |s| solved_re(s) * self.chord() / s.domain().ref_len);
        if solved < self.re * 0.98 { solved } else { self.re }
    }

    /// The grid cannot resolve the Reynolds number asked for.
    pub fn re_limited(&self) -> bool {
        self.effective_re() < self.re
    }

    // ---- two flows ----

    /// One of two flows that are compared.
    pub fn is_paired(&self) -> bool {
        self.beside.is_some() || self.follows.is_some()
    }

    /// The first flow is about to get another box, or has none yet.
    pub fn is_box_due(&self) -> bool {
        let larger = |c: Change| c > Change::Geometry;
        self.sim.is_none() || self.in_flight.is_some_and(larger) || self.waiting.as_ref().is_some_and(|(_, c)| larger(*c))
    }

    /// Another design for the second flow. Before it has a box there is nothing to build yet.
    pub fn show_other(&mut self, scene: Arc<Scene>) {
        if self.follows.is_some() {
            self.request(scene, Change::Geometry);
        } else {
            (self.newest, self.scene) = (scene.clone(), scene);
        }
    }

    /// Build the tunnel of the second flow with the box of the first.
    pub fn follow_box(&mut self, box_: Domain) {
        self.follows = Some(box_);
        self.request_again(Change::Tunnel);
    }

    /// Take over camera, layers and the state of the air from the first flow, so that the two
    /// differ in the model alone. Call it before the frames of both.
    pub fn mirror(&mut self, first: &Engine) {
        self.camera = first.camera;
        if self.view != first.view {
            self.view = first.view.clone();
        }
        self.render.economy = first.render.economy;
        self.friction_end = first.sim.as_ref().map(|s| friction_range(solved_re(s)));
        (self.tunnel, self.lead, self.surface) = (first.tunnel, first.lead, first.surface);
        self.real = first.real;
        if self.chord() != first.chord() && self.scene.is_led_by_rotor() && first.scene.is_led_by_rotor() {
            // Rotors differ in size, and that is what one compares.
            self.real[0] = first.metres() * self.chord();
        }
        (self.wander, self.split_drag, self.playing) = (first.wander, first.split_drag, first.playing);
        // The same seconds of animation in the same wind.
        self.anim_rate = first.anim_rate * first.chord() / self.chord();

        let air = |e: &Engine| (e.re, e.speed, e.turbulence, e.control_override, e.driven, e.beta);
        if air(self) != air(first) {
            (self.re, self.speed, self.turbulence) = (first.re, first.speed, first.turbulence);
            (self.control_override, self.driven) = (first.control_override, first.driven);
            self.metrics.polar.clear();
            // The demo glides from the first frame on, without a jump and with running averages.
            if !first.driven {
                self.invalidate();
            }
            self.teleport |= first.teleport;
        }
        if (self.alpha, self.beta) != (first.alpha, first.beta) {
            (self.alpha, self.beta) = (first.alpha, first.beta);
            if first.teleport { self.attitude_changed() } else { self.check_box = true }
        }
        let jumped = first.playhead != self.seen_playhead;
        if jumped || first.scene.loop_len == self.scene.loop_len {
            self.playhead = first.playhead;
        }
        if jumped && moves_by_itself(&self.scene) {
            self.pose_jumped();
        }
        let shift = self.aligned_with(first);
        if shift.distance(self.shift) > 0.02 * first.sim.as_ref().map_or(0.0, |s| s.domain().dx) && !first.editing && !first.driven {
            self.shift = shift;
            self.attitude_changed();
        }
    }

    /// Call after the frame of the first flow.
    pub fn note_playhead(&mut self, first: &Engine) {
        self.seen_playhead = first.playhead;
    }

    /// The drag of thin noses depends on where they lie between the cells: see `shift`.
    fn aligned_with(&self, first: &Engine) -> Vec3 {
        let (Some(a), Some(b), Some(sim)) = (first.nose, self.nose, &first.sim) else { return self.shift };
        let place = |e: &Engine, p: Vec3| attitude(e.alpha, e.beta, e.pivot).transform_point3(p);
        let (d, dx) = (place(first, a) - place(self, b), sim.domain().dx);
        let part = d - (d / dx).round() * dx;
        let y = if sim.domain().ground { first.lowest() - self.lowest() } else { part.y };
        Vec3::new(part.x, y, 0.0)
    }

    /// Lowest point of the model at rest, without `shift`.
    fn lowest(&self) -> f32 {
        let world = self.scene.transforms(0.0, self.alpha, self.beta, self.pivot);
        self.render.bounds(&world, &self.visible).map_or(0.0, |b| b.0.y)
    }

    // ---- one frame ----

    /// Advance by `steps` and draw. Call once per frame; at most one submission. The picture stays
    /// as it is while another scene loads, and while nothing in it changes.
    pub fn tick(&mut self, steps: u32, frame_ms: f32, selected: Option<usize>) {
        if self.sim.is_none() || self.reference.is_none() || self.is_loading_scene() {
            self.ran_last_frame = false;
            return;
        }
        // Without its rotor the flow would begin as another one.
        let steps = if self.waits_for_rotors() { 0 } else { steps };
        self.set_pace();
        self.update_solver_params();
        self.read_loads(frame_ms);
        self.ran_last_frame = steps > 0;
        // Reading results is where a lost device shows first; encoding on it would panic.
        self.take_gpu_events();
        if self.gone.load(Ordering::Relaxed) {
            return;
        }
        self.advance_animation(steps);
        self.turn_blades(steps);
        self.place_model();
        self.place_discs();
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
        let news = self.lattice.follow(&seen);
        let blades = self.view.arrows.show && self.rotors.good().next().is_some();
        if let Some(overlay) = &news {
            self.wing_overlay.clone_from(overlay);
        }
        if blades {
            // The strips turn with the blades, so they are made for every picture.
            let mut all = self.wing_overlay.clone().unwrap_or_default();
            for (report, world, radius) in self.placed_rotors() {
                crate::overlay::blade_loads(report, world, radius, self.turn_of(report.job.object), &mut all);
            }
            self.render.set_overlay(Some(all));
        } else if news.is_some() || self.blades_drawn {
            self.render.set_overlay(self.wing_overlay.clone());
        }
        self.blades_drawn = blades;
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
            drops: self.drop_motion(),
            size: self.render.size(),
        })
    }

    /// How the particles of the layer "rain and dust" answer the air.
    pub fn drop_motion(&self) -> DropMotion {
        let d = &self.view.drops;
        DropMotion::of(d.kind, d.size, self.real[0] / self.chord(), self.unit_speed().max(0.1))
    }

    /// Stokes number on the mean chord.
    pub fn stokes_number(&self) -> f32 {
        self.drop_motion().stop / self.chord()
    }

    /// Follow a particle that would fly to `aim` if nothing disturbed it: released where it still
    /// flies like that, a chord before the model.
    /// Returns that point.
    pub fn follow_drop(&mut self, aim: Vec3) -> Option<Vec3> {
        let (low, _) = self.render.bounds(&self.world, &self.visible)?;
        let way = Vec3::new(1.0, -self.drop_motion().fall, 0.0);
        let from = aim - way * (aim.x - (low.x - self.chord())).max(0.0);
        self.render.follow(from);
        Some(from)
    }

    /// Flow time of `steps`, in chord passages.
    fn passages(&self, steps: u32) -> f32 {
        steps as f32 * self.pace.unit / self.cells_per_chord().max(1e-3)
    }

    /// Steps needed for a number of chord passages.
    pub fn steps_for(&self, passages: f32) -> u64 {
        (passages * self.cells_per_chord() / self.pace.unit).round() as u64
    }

    fn update_solver_params(&mut self) {
        let chord = self.chord();
        let Some(sim) = self.sim.as_mut() else { return };
        // The box keeps its reference length while the chord is edited.
        let ref_len = sim.domain().ref_len;
        // Counted with the measuring speed; the solver wants it for the wind.
        let re = self.re * ref_len / chord * self.pace.wind();
        let mut params =
            SimParams { u: self.pace.inlet, unit: self.pace.unit, re, turbulence: 0.01 * self.turbulence, wander: self.wander, friction: self.split_drag, ..sim.params() };
        if sim.params() != params {
            sim.set_params(params);
        }
        // The grid may not reach the Reynolds number asked for; what counts is the one it has.
        params.laminar = self.scene.is_laminar(solved_re(sim) * chord / ref_len) && laminar_fits(sim, &self.tunnel);
        params.shear = self.view.body.needs_shear() && shear_fits(sim, &self.tunnel, params.laminar);
        self.render.allow_catch = catch_fits(sim, &self.tunnel, params.laminar);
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

    /// And for what the surface catches.
    pub fn catch_too_large(&self) -> bool {
        self.view.drops.on && self.view.body.color == BodyColor::Catch && !self.render.allow_catch
    }

    fn read_loads(&mut self, frame_ms: f32) {
        let Some(loads) = self.sim.as_mut().and_then(|s| s.poll()) else { return };
        #[cfg(test)]
        self.last_discs.clone_from(&loads.discs);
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
            // The other flow takes as long, and both have to fit in the frame.
            let flows = if self.is_paired() { 2.0 } else { 1.0 };
            self.controller.observe(loads.gpu_ms.map(|ms| ms * flows), frame_ms, batch.steps);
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
        if self.shift != Vec3::ZERO {
            let shift = Mat4::from_translation(self.shift);
            self.world.iter_mut().for_each(|m| *m = shift * *m);
        }
        self.rotor_places.clear();
        for (part, m) in self.parts.iter().zip(&mut self.world) {
            if let Some(Shape::Rotor(p)) = self.scene.objects.get(part.object).map(|o| &o.shape) {
                self.rotor_places.push((part.object, *m));
                let turn = self.blade_turns.get(part.object).map_or(0.0, |t| t[0]);
                *m *= Mat4::from_axis_angle(p.axis(), turn);
            }
        }
        if let Some(sim) = &mut self.sim {
            sim.set_moment_ref(self.pivot + self.shift);
        }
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
                self.visible[i] && new != old && self.is_wall(i) && points.iter().any(too_fast)
            });
        }
        self.last_world.clone_from(&self.world);
    }

    fn submit(&mut self, steps: u32, selected: Option<usize>) {
        let arrows = self.force_arrows();
        let spinners = self.spinners();
        let drops = self.drop_motion();
        let friction_end = self.friction_end;
        // The solver does not see the blades.
        let walls: Vec<bool> = (0..self.parts.len()).map(|i| self.visible.get(i).copied().unwrap_or(false) && self.is_wall(i)).collect();
        let still: Vec<Mat4> = self.world.iter().enumerate().map(|(i, m)| if self.is_wall(i) { *m } else { Mat4::IDENTITY }).collect();
        let passages = self.passages(steps);
        let moved = (steps as f32 + self.lead - self.shown_lead).max(0.0);
        self.shown_lead = self.lead;
        // Two pictures of half the width: half of the points in each for the same density and cost.
        let mut thinned = None;
        if self.is_paired() {
            let view = thinned.insert(self.view.clone());
            view.dye.grains /= 2;
            view.smoke.particles /= 2;
        }
        if self.is_rain_off() {
            thinned.get_or_insert_with(|| self.view.clone()).drops.on = false;
        }
        let Some(sim) = self.sim.as_mut() else { return };
        sim.set_transforms(&still, &walls, self.teleport || steps == 0);
        self.teleport = false;
        let mut encoder = self.dev.create_command_encoder(&Default::default());
        sim.encode(&mut encoder, steps);
        self.render.render(
            &mut encoder,
            &Frame {
                camera: self.camera,
                view: thinned.as_ref().unwrap_or(&self.view),
                world: &self.world,
                visible: &self.visible,
                selected,
                flow_cells: moved * self.pace.unit,
                time: self.playhead,
                arrows: &arrows,
                friction_range: friction_end.unwrap_or_else(|| friction_range(solved_re(sim))),
                drops,
                wind: self.pace.wind(),
                spinners: &spinners,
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

    fn force_arrows(&self) -> Vec<Arrow> {
        // Beside a rotor all arrows have the scale of its thrust.
        let length = self.arrow_length() * self.coefficient_force();
        let (m, from) = (self.metrics.mean, self.pivot + self.shift);
        let mut arrows = vec![];
        if self.has_walls() {
            arrows.push(Arrow { from, to: from + Vec3::Y * m.x * length, color: LIFT_COLOR });
            arrows.push(Arrow { from, to: from + Vec3::X * m.y * length, color: DRAG_COLOR });
        }
        arrows.extend(self.thrust_arrows().map(|(from, to, _)| Arrow { from, to, color: THRUST_COLOR }));
        arrows
    }

    // ---- rotors ----

    /// Whether the flow sees this part.
    fn is_wall(&self, part: usize) -> bool {
        self.parts.get(part).and_then(|p| self.scene.objects.get(p.object)).is_some_and(|o| o.shape.is_solid())
    }

    /// A body whose forces the simulation measures.
    pub fn has_walls(&self) -> bool {
        self.scene.objects.iter().any(|o| o.visible && o.shape.is_solid())
    }

    /// Metres per scene unit.
    pub fn metres(&self) -> f32 {
        rotor::metres(self.real[0], self.chord())
    }

    /// The rotors of the scene as they stand in the wind now.
    pub fn rotor_jobs(&self) -> Vec<Job> {
        let objects = self.scene.objects.iter().enumerate().filter(|(_, o)| o.visible);
        let rotors = objects.filter_map(|(i, o)| if let Shape::Rotor(p) = &o.shape { Some((i, o, p)) } else { None });
        let mut rotors = rotors.take(rotor::MOST).peekable();
        if rotors.peek().is_none() || self.reference.is_none() {
            return vec![];
        }
        let (turn, metres) = (attitude(self.alpha, self.beta, self.pivot), f64::from(self.metres()));
        rotors
            .map(|(object, o, p)| {
                let pose = o.pose_at(self.playhead).0;
                let axis = (turn * pose.matrix()).transform_vector3(p.axis()).normalize_or_zero();
                Job {
                    object,
                    params: p.clone(),
                    metres: metres * f64::from(pose.scale.max(1e-3)),
                    speed: f64::from(self.real[1].max(0.0)),
                    // Turning about the wind changes nothing, and neither does the last digit.
                    lean: (f64::from(axis.x) * 1e4).round() * 1e-4,
                    ncrit: self.surface[0],
                    trip: self.surface[1],
                }
            })
            .collect()
    }

    /// The loads on screen are those of the scene as it is, and the flow can take them.
    pub fn rotors_ready(&self) -> bool {
        let jobs = self.rotor_jobs();
        jobs.is_empty() || self.rotors.is_current(&jobs) && self.sim.as_ref().is_none_or(Solver::has_disc_shaders)
    }

    /// There are loads of these very rotors, although perhaps of a moment ago, when they stood a little differently.
    pub fn rotors_known(&self) -> bool {
        let jobs = self.rotor_jobs();
        jobs.is_empty() || self.rotors.is_about(&jobs) && self.sim.as_ref().is_none_or(Solver::has_disc_shaders)
    }

    /// A flow does not begin before the first loads are there. Later ones come while it runs.
    fn waits_for_rotors(&self) -> bool {
        let first = self.rotors.reports.is_empty() || self.sim.as_ref().is_some_and(|s| s.steps_done() == 0);
        first && !self.rotors_known()
    }

    /// Wait for the loads, for pictures without a window.
    pub fn finish_rotors(&mut self) {
        let jobs = self.rotor_jobs();
        if !jobs.is_empty() && !self.rotors.is_current(&jobs) {
            self.rotors.finish(jobs);
            self.discs_from = None;
        }
    }

    /// Lightest wind that the rotors of this scene need, m/s.
    pub fn least_wind(&self) -> f32 {
        self.rotors.good().map(|r| r.least_wind()).fold(0.0, f64::max) as f32
    }

    /// Fastest slipstream in this wind (m/s), over the wind.
    pub fn wake_in(&mut self, wind: f32) -> f32 {
        let from: Vec<usize> = self.rotors.good().map(|r| Arc::as_ptr(r) as usize).collect();
        if (&self.wake.0, self.wake.1) != (&from, wind) {
            let wake = |r: &Arc<RotorReport>| {
                let lean = r.job.lean as f32;
                Disc { axis: Vec3::new(lean, (1.0 - lean * lean).max(0.0).sqrt(), 0.0), load: r.table(f64::from(wind)), ..Disc::uniform(Vec3::ZERO, 1.0, 0.0) }.wake_speed()
            };
            self.wake = (from, wind, self.rotors.good().map(wake).fold(1.0, f32::max));
        }
        self.wake.2
    }

    /// The real speed over which fields and coefficients are taken, m/s.
    pub fn unit_speed(&self) -> f32 {
        self.wind / self.pace.wind()
    }

    /// Nothing blows in reality; the tunnel keeps a breath of wind because the solver needs one.
    pub fn is_hovering(&self) -> bool {
        self.rotors.good().next().is_some() && self.wind > 1.001 * self.real[1]
    }

    /// Rain falls along the wind, and there is hardly any near hover.
    pub fn is_rain_off(&self) -> bool {
        self.view.drops.on && self.pace.wind() < RAIN_WIND
    }

    /// Choose the speeds of the tunnel for the rotors in it.
    fn set_pace(&mut self) {
        if self.rotors.reports.is_empty() && self.shared_wind.is_none() {
            (self.wind, self.rotor_problem) = (self.real[1], None);
            self.use_pace(Pace::new(self.speed, 1.0));
            return;
        }
        let [wind, wake] = self.shared_wind.unwrap_or_else(|| {
            let wind = self.real[1].max(self.least_wind()).max(0.01);
            [wind, self.wake_in(wind)]
        });
        self.wind = wind;
        self.use_pace(Pace::new(self.speed, wake));
    }

    fn use_pace(&mut self, new: Pace) {
        let old = std::mem::replace(&mut self.pace, new);
        if old == new {
            return;
        }
        let far = |a: f32, b: f32| !(b / OTHER_PACE..=b * OTHER_PACE).contains(&a);
        // A user who moves the slider of the inlet speed sees the flow follow; another rotor or hover is another flow.
        if far(old.wind(), new.wind()) { self.reset() } else { self.invalidate() }
    }

    /// The grid takes only a part of the load of the rotors.
    pub fn is_load_held_back(&self) -> bool {
        !self.wake.0.is_empty() && self.pace.is_short_of(self.wake.2)
    }

    /// Reports with the world matrices of their objects, without the turning of the blades, and radii in the world.
    fn placed_rotors(&self) -> impl Iterator<Item = (&Arc<RotorReport>, Mat4, f32)> {
        self.rotors.good().filter_map(|r| {
            let Shape::Rotor(p) = &self.scene.objects.get(r.job.object)?.shape else { return None };
            let world = self.rotor_places.iter().find(|w| w.0 == r.job.object)?.1;
            Some((r, world, p.radius() * world.x_axis.truncate().length()))
        })
    }

    /// What the rotors do to the air in a wind of the real thing.
    fn discs(&self, wind: f32) -> Vec<Disc> {
        self.placed_rotors()
            .map(|(r, world, radius)| Disc {
                centre: world.w_axis.truncate(),
                axis: world.transform_vector3(r.job.params.axis()).normalize_or_zero(),
                aft: Vec3::X,
                clockwise: false,
                radius,
                hub: r.rotor.root as f32 * radius,
                thickness: 3.0,
                load: r.table(f64::from(wind)),
            })
            .collect()
    }

    fn place_discs(&mut self) {
        let now = Some((self.rotor_places.clone(), self.wind));
        let Some(sim) = &self.sim else { return };
        if !sim.has_disc_shaders() || (sim.discs().is_empty() && self.rotors.reports.is_empty()) || self.discs_from == now {
            return;
        }
        let mut discs = self.discs(self.wind);
        let domain = *sim.domain();
        self.rotor_problem = discs.iter().find_map(|d| {
            let cells = d.radius / domain.dx;
            (cells < 6.0).then(|| {
                Message::new(
                    format!("Pervanenin yarıçapı bu ızgarada yalnız {cells:.0} hücre; akışa etki etmesi için en az 6 gerekir. Tünel sekmesinde daha çok hücre seçin."),
                    format!("The rotor has a radius of only {cells:.0} cells on this grid and needs 6 to act on the air. Choose more cells in the Tunnel tab."),
                )
            })
        });
        // The box of a scene that was symmetric until now is on its way out.
        discs.retain(|d| d.radius / domain.dx >= 6.0 && !(domain.symmetric && d.centre.z.abs() < d.radius));
        if let Some(sim) = &mut self.sim {
            sim.set_discs(&discs);
        }
        self.discs_from = now;
    }

    fn turn_of(&self, object: usize) -> f32 {
        self.blade_turns.get(object).map_or(0.0, |t| t[0])
    }

    /// The blades turn in the slow motion of the flow, so that they and the air keep their real proportion, but never
    /// so fast that the eye loses them.
    fn turn_blades(&mut self, steps: u32) {
        let Some(sim) = &self.sim else { return };
        // Metres that the air of the measuring speed moves in one step, over that speed.
        let seconds = steps as f32 * self.pace.inlet * sim.domain().dx * self.metres() / self.wind.max(1e-3);
        let turns: Vec<(usize, f32)> = self
            .rotors
            .good()
            .map(|r| {
                let real = std::f32::consts::TAU * r.job.params.rpm / 60.0 * seconds;
                (r.job.object, real.min(TURN_LIMIT * std::f32::consts::TAU / r.rotor.blades as f32))
            })
            .collect();
        if !turns.is_empty() {
            self.blade_turns.resize(self.scene.objects.len(), [0.0; 2]);
        }
        for (object, by) in turns {
            if let Some(t) = self.blade_turns.get_mut(object) {
                *t = [(t[0] + by).rem_euclid(std::f32::consts::TAU), by];
            }
        }
    }

    fn spinners(&self) -> Vec<Spinner> {
        let rotors = self.scene.objects.iter().enumerate().filter(|(_, o)| o.visible && !o.shape.is_solid());
        rotors
            .filter_map(|(object, o)| {
                let part = self.parts.iter().position(|p| p.object == object)?;
                let (Shape::Rotor(p), world) = (&o.shape, self.world.get(part)?) else { return None };
                Some(Spinner {
                    part,
                    centre: world.w_axis.truncate(),
                    axis: world.transform_vector3(p.axis()).normalize_or_zero(),
                    blade: world.transform_vector3(p.first_blade()).normalize_or_zero(),
                    radius: p.radius() * world.x_axis.truncate().length(),
                    blades: p.blades.clamp(1, 12),
                    turned: self.blade_turns.get(object).map_or(0.0, |t| t[1]),
                })
            })
            .take(k3d_render::MAX_SPINNERS)
            .collect()
    }

    /// Newtons of a force coefficient of 1.
    pub fn coefficient_force(&self) -> f32 {
        let area = self.reference.map_or(0.0, |r| r.area) * self.metres().powi(2);
        0.5 * 1.225 * self.unit_speed().powi(2) * area
    }

    /// Length of an arrow per newton. A wing keeps the usual scale of its coefficients; where a rotor leads, its thrust
    /// grows with the load of the disc but stays within its size.
    fn arrow_length(&self) -> f32 {
        let led = self.placed_rotors().max_by(|a, b| a.2.total_cmp(&b.2)).filter(|_| self.scene.is_led_by_rotor());
        let Some((r, _, radius)) = led else { return ARROW_SCALE * self.chord() / self.coefficient_force().max(1e-9) };
        let c = r.thrust().abs() / (0.5 * 1.225 * f64::from(self.unit_speed()).powi(2) * r.rotor.disc_area());
        1.8 * radius * (c / (1.0 + c) / r.thrust().abs().max(1e-9)) as f32
    }

    /// Thrust at every hub: from, to, newtons.
    pub fn thrust_arrows(&self) -> impl Iterator<Item = (Vec3, Vec3, f64)> {
        let length = self.arrow_length();
        self.placed_rotors().map(move |(r, world, _)| {
            let from = world.w_axis.truncate();
            (from, from + world.transform_vector3(r.job.params.axis()).normalize_or_zero() * (r.thrust() as f32 * length), r.thrust())
        })
    }
}

/// Reynolds number that is simulated, with the measuring speed.
fn solved_re(sim: &Solver) -> f32 {
    sim.effective_re() * sim.params().measure() / sim.params().u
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

/// Eight bytes per cell as well, beside the friction that the lines on the surface may ask for.
fn catch_fits(sim: &Solver, tunnel: &Tunnel, laminar: bool) -> bool {
    fits(sim, tunnel, 8 + if sim.params().shear { Solver::SHEAR_BYTES } else { 0 } + if laminar { Solver::LAMINAR_BYTES } else { 0 })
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
        // The blades of a rotor do not count: they are no walls.
        assert!(!moves_by_itself(&presets::get("propeller").unwrap()));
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
