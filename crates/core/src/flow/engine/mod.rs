//! Solver, renderer and scene in one place, without any user interface: the window and the
//! headless `--shot` both run on this.

mod build;
#[cfg(test)]
mod checks;
mod frame;
mod loads;
mod rotors;
mod second;
mod tape;
mod trust;

pub use tape::{Cost, Deck, Playing, Progress, Taking};
pub(crate) use tape::recorded_lines;
pub use trust::{LiftTrust, RELIABLE_CELLS_PER_DIAMETER};

use crate::{
    analysis::{
        lattice::LatticeView,
        origin::Origin,
        rotor::{self, Pace, RotorReport, Rotors},
    },
    flow::{
        builder::{self, Builder, Change, Tunnel},
        metrics::{Metrics, StepController},
    },
    text::Message,
};
use build::DEFAULT_ANIM_RATE;
use frame::Picture;
use glam::{Mat4, Vec3};
use k3d_geom::{
    scene::{RefValues, Scene},
    types::{Domain, Part},
};
use k3d_render::{Camera, Overlay, Renderer, ViewSettings};
use k3d_sim::Solver;
use loads::Batch;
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
/// Wait after the last edit before choosing a new box, because that restarts the flow.
const NEW_BOX_DELAY: Duration = Duration::from_millis(250);
/// Per cent. Enough to keep wakes alive, too little to shake the loads of an attached wing.
pub(crate) const DEFAULT_TURBULENCE: f32 = 1.0;
/// Reference lengths of wind in which the bodies wander to and fro during a sweep.
pub const SWEEP_WANDER: f32 = 8.0;
pub(crate) const LIFT_COLOR: [f32; 3] = [0.30, 0.78, 1.0];
pub(crate) const DRAG_COLOR: [f32; 3] = [0.86, 0.56, 0.24];
pub(crate) const THRUST_COLOR: [f32; 3] = [0.52, 0.82, 0.52];

/// The air of a scene and the size and speed of the real thing.
#[derive(PartialEq)]
pub struct Conditions {
    pub(crate) alpha: f32,
    pub(crate) beta: f32,
    pub(crate) re: f32,
    /// Inlet speed in cells per step.
    pub(crate) speed: f32,
    pub(crate) turbulence: f32,
    /// Of the tunnel, see `Tunnel`.
    pub(crate) margin: Option<f32>,
    pub(crate) clearance: f32,
    /// See the fields of `Engine`.
    pub(crate) real: [f32; 2],
    pub(crate) surface: [f32; 2],
}

/// Reported by wgpu, on whatever thread noticed it.
pub enum GpuEvent {
    Error(String),
    OutOfMemory,
    /// The driver was reset or updated, or the card was removed. Nothing works after that.
    Lost(String),
}

pub struct Engine {
    pub dev: wgpu::Device,
    pub(crate) queue: wgpu::Queue,
    pub render: Renderer,
    pub sim: Option<Solver>,

    /// The scene on screen; may lag behind the edited one while the worker runs.
    pub scene: Arc<Scene>,
    pub parts: Vec<Part>,
    pub world: Vec<Mat4>,
    pub(crate) visible: Vec<bool>,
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
    pub(crate) lead: f32,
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
    pub(crate) shared_wind: Option<[f32; 2]>,
    /// How far the blades of every object are drawn turned, and by how much since the last picture.
    blade_turns: Vec<[f32; 2]>,
    /// Object of every rotor on screen with its matrix, without that turn.
    rotor_places: Vec<(usize, Mat4)>,
    /// Places and wind of the discs in the flow; None: there are new loads.
    discs_from: Option<(Vec<(usize, Mat4)>, f32)>,
    /// Fastest slipstream over the wind, for these reports in this wind.
    wake: (Vec<Origin<RotorReport>>, f32, f32),
    /// What keeps a rotor from acting on the air.
    pub rotor_problem: Option<Message>,
    /// What the discs did in the last batch, for checks.
    #[cfg(test)]
    pub(crate) last_discs: Vec<k3d_sim::DiscLoad>,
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
    pub(crate) span_load: Vec<[f32; 2]>,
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
    pub(crate) beside: Option<Arc<Scene>>,
    /// The box of the first flow, on the second one.
    pub(crate) follows: Option<Domain>,
    /// The second one asks the first for a box that suits both.
    pub(crate) wants_box: bool,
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
    /// Whether the picture shows the flow, one being recorded or a recording.
    pub deck: Deck,
    /// A moment of the recording is to be taken with the next picture.
    shot_due: bool,
    /// While somebody thinks about a recording.
    watch: tape::Watch,
    /// The box for the next tunnel, that of a recording.
    given_box: Option<Domain>,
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
    /// `conditions` come from the file of the scene. `million_cells` replaces the automatic resolution
    /// if the card can hold it.
    pub fn new(
        dev: &wgpu::Device,
        queue: &wgpu::Queue,
        adapter: &wgpu::Adapter,
        scene: Arc<Scene>,
        conditions: Option<Conditions>,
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
        if let Some(conditions) = conditions {
            engine.set_conditions(&conditions);
        }
        engine.request(scene, Change::Scene);
        engine
    }

    /// A second flow on the same card, for another design. Errors of the card are reported by the
    /// first one. It starts when `follow_box` gives it a box.
    pub(crate) fn twin(&self, scene: Arc<Scene>) -> Self {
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
            deck: Deck::Live,
            shot_due: false,
            watch: Default::default(),
            given_box: None,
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
                self.drop_deck();
                // Buffers are missing now, so the solver cannot go on. Fewer cells build a new one.
                self.sim = None;
                self.out_of_memory = true;
                self.error = Some(Message::new(
                    "Ekran kartı belleği doldu ve akış durdu. Tünel başlığında daha küçük bir hücre sayısı seçin.",
                    "The graphics card ran out of memory and the flow stopped. Choose fewer cells under Tunnel.",
                ));
            }
            GpuEvent::Error(text) => {
                eprintln!("{text}");
                let line = text.lines().find(|l| !l.trim().is_empty()).unwrap_or_default().trim().to_string();
                self.error = Some(Message::with_detail("Ekran kartı hatası", "Graphics error", line));
            }
        }
    }

    /// The caller tells what changed with it: another angle, another tunnel.
    pub fn set_conditions(&mut self, c: &Conditions) {
        (self.alpha, self.beta) = (c.alpha, c.beta);
        (self.re, self.speed, self.turbulence) = (c.re, c.speed, c.turbulence);
        (self.tunnel.margin, self.tunnel.clearance) = (c.margin, c.clearance);
        (self.real, self.surface) = (c.real, c.surface);
    }

    /// The flow is about to change: throw away the averages.
    pub fn invalidate(&mut self) {
        self.metrics.invalidate();
        self.render.recount_catch();
        self.stale_until = self.sim.as_ref().map_or(0, |s| s.steps_done());
        self.last_sample_time = self.flow_time;
    }

    /// Restart from uniform flow.
    pub fn reset(&mut self) {
        self.restart_tape();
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
    pub(crate) fn turn_to(&mut self, alpha: f32) {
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

    /// Metres per scene unit.
    pub(crate) fn metres(&self) -> f32 {
        rotor::metres(self.real[0], self.chord())
    }

    /// The real speed over which fields and coefficients are taken, m/s.
    pub fn unit_speed(&self) -> f32 {
        self.wind / self.pace.wind()
    }

    /// Point the camera at the model and the start of its wake.
    pub(crate) fn frame_model(&mut self) {
        self.frame_beside(None);
    }

    pub fn bounds(&self) -> Option<(Vec3, Vec3)> {
        self.render.bounds(&self.world, &self.visible)
    }

    /// The same, with room for a second model that is seen with the same camera.
    pub fn frame_beside(&mut self, other: Option<(Vec3, Vec3)>) {
        if let Some((lo, hi)) = self.bounds() {
            let (lo, hi) = other.map_or((lo, hi), |o| (lo.min(o.0), hi.max(o.1)));
            // A rocket is long; a whole length of wake would make it small.
            let chord = self.chord() * if self.scene.is_led_by_rocket() { 0.35 } else { 1.0 };
            let (w, h) = self.render.size();
            self.camera.frame(lo - Vec3::X * 0.3 * chord, hi + Vec3::X * 1.4 * chord, w as f32 / h as f32);
        }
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
}

pub fn default_alpha(scene: &Scene) -> f32 {
    if scene.has_wing() && !scene.ground { 6.0 } else { 0.0 }
}
