//! The state of the window and what happens in one frame.

use crate::{
    areas::{self, StationDrag},
    cli::{DEFAULT_SIZE, Options},
    panels::{
        self,
        camera::CameraPath,
        section_editor::{self, SectionEditor},
    },
    shell::{
        compare::Comparison,
        gizmo::{GizmoDrag, Tool},
        import::Import,
        remote::{self, Remote},
        script::{self, Script},
        theme,
        timeline::{self, TimelineState},
        viewport,
    },
};
use k3d_core::{
    analysis::{readout::Readout, wing::Analysis},
    flow::{
        engine::{Deck, Engine, SWEEP_WANDER},
        metrics, pair,
        tuning::{Tuner, Verdict},
    },
    project::{
        camera_path::CameraKey,
        files,
        history::History,
        section::Section,
        settings::{Measured, Settings},
        setup::{self, Extras, Page, Setup},
    },
    text::{Lang, Message},
};
use eframe::{egui::*, egui_wgpu::RenderState};
use k3d_geom::scene::Scene;
use std::{
    collections::BTreeSet,
    path::PathBuf,
    sync::{Arc, mpsc},
    time::{Duration, Instant},
};

/// Something that replaces the scene and therefore may lose unsaved edits.
pub enum Replace {
    Preset(String),
    File(PathBuf),
    Quit,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Plot {
    History,
    Polar,
    DragPolar,
    Span,
    /// Of a rocket: drag over speed, margin over angle.
    DragOverSpeed,
    Margin,
    /// Along the way of a followed particle.
    Way,
}

/// Which parts of the interface are visible.
pub struct Panels {
    /// The screen on which one chooses what to look at, in place of everything else.
    pub start: bool,
    /// The page about shocks, in place of the tunnel.
    pub shock: bool,
    pub left: bool,
    pub right: bool,
    pub timeline: bool,
    pub hidden: bool,
    pub help: bool,
    pub analysis: bool,
    /// Legends and hints drawn over the picture.
    pub overlay: bool,
}

pub struct Playback {
    pub running: bool,
    pub auto_steps: bool,
    pub fixed_steps: u32,
    /// Advance once although paused.
    pub single_step: bool,
}

/// The automatic polar: angle by angle, waiting for the flow to settle.
pub struct Sweep {
    pub alphas: std::ops::RangeInclusive<i32>,
    pub step: i32,
    /// Restored at the end.
    pub previous_alpha: f32,
    pub was_playing: bool,
}

/// What the program starts with.
pub struct Opened {
    pub scene: Arc<Scene>,
    pub extras: Extras,
    pub error: Option<Message>,
}

pub struct Studio {
    pub engine: Engine,
    /// A second flow with the design `History::beside`.
    pub compare: Option<Comparison>,
    pub history: History,
    pub lang: Lang,
    pub selected: Option<usize>,
    pub tool: Tool,
    pub gizmo_drag: Option<GizmoDrag>,
    pub playback: Playback,
    pub panels: Panels,
    /// Headings in the side panels that are open.
    pub open: BTreeSet<String>,
    /// Files opened or saved last, the newest first.
    pub recent: Vec<PathBuf>,
    /// Pictures of the start screen, once it was shown.
    pub start_pictures: Vec<TextureHandle>,
    pub plot: Plot,
    /// The next click in the picture releases a particle to follow.
    pub aiming: bool,
    pub section_editor: Option<SectionEditor>,
    /// Chosen station of the selected wing, counted from the root. Only wings with breaks have a choice.
    pub station: Option<usize>,
    pub station_drag: Option<StationDrag>,
    pub timeline: TimelineState,
    pub naca_input: String,
    pub name_input: String,

    pub sweep: Option<Sweep>,
    pub remote: Remote,

    pub ctx: Context,
    pub file: Option<PathBuf>,
    pub toast: Option<(Message, Instant)>,
    /// Waits for the answer to "save changes?".
    pub guarded: Option<Replace>,
    pub quitting: bool,

    pub gpu_name: String,
    /// Its name with the backend, as in the settings.
    card: String,
    /// No graphics card: the processor imitates one.
    pub software: bool,
    /// Only on the first start with a graphics card, for a few seconds.
    tuner: Option<Tuner>,
    measured: Option<Measured>,
    /// The resolution that the user asked for, now or in an earlier run.
    pub chosen_cells: Option<u32>,
    /// `--gpu` and `--backend`, for the copy of the program that renders a video.
    pub gpu_choice: k3d_sim::gpu::Wanted,
    pub fps: f32,
    pub viewport_texture: TextureId,
    pub viewport_pixels: [u32; 2],
    pub analysis: Analysis,
    /// Source of the large drag number.
    pub readout: Readout,
    pub analysis_page: Page,
    pub sweep_page: areas::SweepPage,
    pub shock_page: areas::ShockPage,
    pub flight_page: areas::FlightPage,
    pub capture: Capture,
    pub camera_path: CameraPath,
    /// Files on their way in.
    pub imports: std::collections::VecDeque<Import>,
    /// Where to look from once the scene is there.
    look_from: Option<CameraKey>,
    /// The next change of angle or speed comes from outside, not from the user.
    pub driven_setup: bool,
    /// Three lines for somebody who sees the program for the first time.
    pub welcome: bool,
    /// A video being rendered by a second copy of the program.
    pub recording: Option<std::process::Child>,
    pub tape: panels::tape::TapePage,
    /// Keys pressed this frame that no text field wants.
    pub pressed_keys: Vec<(Key, Modifiers)>,
    script: Option<Script>,
    render_state: RenderState,
    last_frame: Instant,
    pub started: Instant,
    /// Seconds from program start to the first picture with flow.
    pub first_flow: Option<f32>,
    /// `--fullscreen`: asked for once the window exists. A window created full screen keeps the
    /// size it would have had otherwise.
    go_fullscreen: bool,
    /// Frame the model again once the viewport has its final size.
    frame_when_sized: bool,
    /// Window size to remember, in points; not that of a maximized window.
    window_size: Option<[f32; 2]>,
    maximized: bool,
}

impl Studio {
    pub fn new(
        cc: &eframe::CreationContext<'_>,
        options: Options,
        settings: Settings,
        opened: Opened,
        started: Instant,
    ) -> Result<Self, String> {
        let Opened { scene, extras, error: load_error } = opened;
        let render_state = cc.wgpu_render_state.clone().ok_or("wgpu is not available")?;
        theme::install(&cc.egui_ctx);
        if let Some(scale) = options.scale {
            cc.egui_ctx.set_zoom_factor(scale);
        }
        let RenderState { device, queue, adapter, .. } = &render_state;
        let info = adapter.get_info();
        let card = format!("{} ({})", info.name, info.backend);
        let measured = settings.measured.filter(|m| m.card == card && !options.first_start);
        let chosen = options.cells.or(settings.million_cells.filter(|_| !options.first_start));
        let cells = chosen.or(measured.as_ref().map(|m| m.million_cells));
        let mut engine = Engine::new(device, queue, adapter, scene.clone(), extras.setup.as_ref().map(Setup::conditions), cells);
        let is_a_test = options.script.is_some() || options.ui_shot.is_some();
        // Settings are written at the end of every run, always with the language.
        let welcome = options.first_start || (!is_a_test && settings.english.is_none());
        let mut analysis = Analysis::spawn();
        let mut camera_path = CameraPath::default();
        if let Some(setup) = &extras.setup {
            setup.put_into_analysis(&mut analysis.settings);
            camera_path.keys.clone_from(&setup.camera_path);
        }
        let setup = Setup::of(&engine, &analysis.settings, &camera_path.keys);
        let measure = chosen.is_none() && measured.is_none() && (!is_a_test || options.first_start);
        let tuner = measure.then(|| Tuner::new(engine.tunnel.million_cells));
        let software = info.device_type == wgpu::DeviceType::Cpu;
        engine.set_looks(settings.looks);
        let english = options.english.or(settings.english).unwrap_or_else(|| Lang::of_system() == Lang::English);
        let viewport_texture = render_state.renderer.write().register_native_texture(
            &render_state.device,
            engine.render.output(),
            wgpu::FilterMode::Linear,
        );
        let (socket, network_error) = match options.udp.as_deref().map(remote::listen).transpose() {
            Ok(socket) => (socket, None),
            Err(e) => (None, Some(Message::with_detail("UDP dinlenemiyor", "Cannot listen for UDP", e))),
        };
        let script = Script::from_options(&options)?;
        // Whoever asked for something does not want to be asked.
        let start = options.open == "start" || (!is_a_test && !options.hide_ui && options.open.is_empty() && options.scene.is_none() && !options.preset_chosen && options.udp.is_none() && options.demo == 0.0);
        let mut open: BTreeSet<String> = settings.open.into_iter().collect();
        open.extend(match options.open.as_str() {
            "layers" => Some("view".into()),
            "solver" => Some("tunnel".into()),
            _ => None,
        });
        let has_keys = scene.objects.iter().any(|o| !o.keys.is_empty());
        let file = options.scene.filter(|p| load_error.is_none() && files::extension(p) == files::OPEN_EXTENSIONS[0]);
        let mut studio = Studio {
            engine,
            compare: None,
            history: History::new(scene, setup),
            lang: if english { Lang::English } else { Lang::Turkish },
            selected: None,
            tool: Tool::Select,
            gizmo_drag: None,
            playback: Playback { running: true, auto_steps: true, fixed_steps: 6, single_step: false },
            panels: Panels {
                shock: options.open == "shock",
                start,
                left: true,
                right: true,
                timeline: options.open == "timeline" || has_keys,
                hidden: options.hide_ui,
                help: options.open == "help",
                analysis: options.open == "analysis" || extras.analysis.is_some(),
                overlay: true,
            },
            open,
            recent: settings.recent,
            start_pictures: vec![],
            plot: Plot::History,
            aiming: false,
            section_editor: None,
            station: None,
            station_drag: None,
            timeline: TimelineState::default(),
            naca_input: String::new(),
            name_input: String::new(),

            sweep: None,
            remote: Remote::new(socket, options.demo),
            ctx: cc.egui_ctx.clone(),
            file,
            toast: None,
            guarded: None,
            quitting: false,
            gpu_name: info.name,
            card,
            software,
            tuner,
            measured,
            chosen_cells: settings.million_cells.filter(|_| !options.first_start),
            gpu_choice: options.gpu,
            fps: 0.0,
            viewport_texture,
            viewport_pixels: options.size.unwrap_or(DEFAULT_SIZE),
            analysis,
            readout: Readout::default(),
            analysis_page: extras.analysis.unwrap_or_default(),
            sweep_page: Default::default(),
            shock_page: Default::default(),
            flight_page: Default::default(),
            capture: Capture::default(),
            camera_path,
            imports: Default::default(),
            look_from: extras.camera,
            driven_setup: false,
            welcome,
            recording: None,
            tape: Default::default(),
            pressed_keys: vec![],
            script,
            render_state,
            last_frame: Instant::now(),
            started,
            first_flow: None,
            go_fullscreen: options.fullscreen,
            frame_when_sized: true,
            window_size: settings.window,
            maximized: settings.maximized,
        };
        studio.select(areas::first_object(studio.scene()));
        if let Some(tape) = extras.tape {
            studio.take_tape(tape);
        }
        if options.open == "section" {
            studio.open_section_editor(Section::Root);
        }
        if let Some(error) = load_error.or(network_error) {
            studio.show_message(error);
        } else if software {
            studio.show_message(Message::new(
                "Bu bilgisayarda kullanılabilir bir ekran kartı bulunamadı. Hesabı işlemci yapacak ve program çok yavaş çalışacak. Ekran kartı sürücüsünü güncellemeyi deneyin.",
                "No usable graphics card was found in this computer. The processor does the work and the program will be very slow. Try updating the graphics driver.",
            ));
        }
        Ok(studio)
    }

    /// The scene being edited. The engine may still show the one before.
    pub fn scene(&self) -> &Scene {
        &self.history.scene
    }

    pub fn selected_object(&self) -> Option<&k3d_geom::scene::Object> {
        self.selected.and_then(|i| self.scene().objects.get(i))
    }

    pub fn render_state(&self) -> &RenderState {
        &self.render_state
    }

    pub fn set_language(&mut self, l: Lang) {
        self.lang = l;
        // The fields hold names in the language.
        self.select(self.selected);
    }

    /// Frame the model again when the picture has its new size.
    pub fn frame_soon(&mut self) {
        self.frame_when_sized = true;
    }

    pub fn show_message(&mut self, message: Message) {
        self.toast = Some((message, Instant::now()));
    }

    fn measure_frame_time(&mut self) -> f32 {
        let now = Instant::now();
        let seconds = (now - self.last_frame).as_secs_f32().max(1e-4);
        self.last_frame = now;
        // Longer than that, nothing had to be drawn.
        if seconds > 0.5 {
            return seconds;
        }
        self.fps = if self.fps == 0.0 { 1.0 / seconds } else { self.fps * 0.94 + 0.06 / seconds };
        seconds
    }

    /// Angle, tunnel, real aircraft and camera path as they are now. A sweep and a demo only
    /// borrow the angle.
    pub fn setup(&self) -> Setup {
        let mut now = Setup::of(&self.engine, &self.analysis.settings, &self.camera_path.keys);
        if let Some(sweep) = &self.sweep {
            now.alpha = sweep.previous_alpha;
        }
        now
    }

    /// Put what the controls changed since the last frame into the undo history.
    pub fn note_setup(&mut self) {
        if self.engine.driven {
            self.driven_setup = true;
            return;
        }
        let from_outside = std::mem::take(&mut self.driven_setup);
        let now = self.setup();
        if now == *self.history.setup {
            return;
        }
        if from_outside {
            self.history.adopt(now);
        } else {
            // Every key typed into a number field changes the value: one step for the number.
            let held = self.engine.editing || self.ctx.text_edit_focused();
            self.history.record(held, now);
        }
    }

    /// Bring everything in line with the setup of the history, after `old`.
    pub fn apply_setup(&mut self, old: &Setup) {
        let new = self.history.setup.clone();
        self.engine.set_conditions(&new.conditions());
        new.put_into_analysis(&mut self.analysis.settings);
        self.camera_path = CameraPath::new(new.camera_path.clone());
        if (new.alpha, new.beta) != (old.alpha, old.beta) {
            self.engine.attitude_changed();
        }
        if new.beta != old.beta {
            self.set_beta(new.beta);
        }
        if (new.re, new.inlet_speed, new.turbulence) != (old.re, old.inlet_speed, old.turbulence) {
            self.flow_conditions_changed();
        }
        if (new.margin, new.clearance) != (old.margin, old.clearance) {
            self.change_tunnel();
        }
    }

    /// Where to look from when the scene on its way is there; None frames the model.
    pub fn look_when_loaded(&mut self, from: Option<CameraKey>) {
        self.look_from = from;
    }

    /// Size and speed of the real thing and the surface of its sections, for what the flow needs of them.
    fn hand_over_real_size(&mut self) {
        let (scene, s) = (&self.history.scene, &mut self.analysis.settings);
        s.speed = s.speed.max(setup::least_speed(scene));
        self.engine.real = [setup::size_in_flow(s.chord_m, scene, &self.engine.scene), s.speed];
        self.engine.surface = [s.ncrit, s.trip];
    }

    fn track_input(&mut self, ctx: &Context) {
        let (pointer_down, touched) = ctx.input(|i| {
            let touched = i
                .events
                .iter()
                .any(|e| matches!(e, Event::Key { .. } | Event::PointerButton { .. } | Event::MouseWheel { .. }));
            (i.pointer.primary_down(), touched)
        });
        self.engine.editing = pointer_down;
        if !pointer_down && !ctx.text_edit_focused() {
            self.history.end_drag();
        }
        if touched {
            self.remote.note_input();
            self.welcome = false;
        }
    }

    fn accept_dropped_files(&mut self, ctx: &Context) {
        let dropped: Vec<PathBuf> = ctx.input(|i| i.raw.dropped_files.iter().map(|f| f.path().to_owned()).collect());
        for path in dropped {
            self.import(path);
        }
    }

    fn track_window(&mut self, ctx: &Context) {
        ctx.input(|i| {
            let window = i.viewport();
            let special = |state: Option<bool>| state.unwrap_or(false);
            if special(window.minimized) || special(window.fullscreen) {
                return;
            }
            self.maximized = special(window.maximized);
            if !self.maximized
                && let Some(rect) = window.inner_rect
            {
                self.window_size = Some([rect.width(), rect.height()]);
            }
        });
    }

    pub fn is_scripted(&self) -> bool {
        self.script.is_some()
    }

    /// Keep language, window, resolution and layers for the next run.
    pub fn remember(&self) {
        if self.is_scripted() {
            return;
        }
        let settings = Settings {
            english: Some(self.lang == Lang::English),
            million_cells: self.chosen_cells,
            measured: self.measured.clone(),
            window: self.window_size,
            maximized: self.maximized,
            looks: self.engine.looks(),
            recent: self.recent.clone(),
            open: self.open.iter().cloned().collect(),
        };
        settings.save();
    }

    fn guard_window_close(&mut self, ctx: &Context) {
        let close = ctx.input(|i| i.viewport().close_requested());
        if !close || self.quitting {
            return;
        }
        if self.has_work_to_lose() {
            ctx.send_viewport_cmd(ViewportCommand::CancelClose);
            self.guarded = Some(Replace::Quit);
        } else if self.keeps_window_open() {
            ctx.send_viewport_cmd(ViewportCommand::CancelClose);
        }
    }

    /// On the first start: find the resolution that suits the graphics card. Stops as soon as the
    /// user chooses one.
    fn tune(&mut self, ctx: &Context, frame_ms: f32, steps: u32) {
        if self.compare.is_some() {
            // Both flows have fewer cells for now.
            self.tuner = None;
        }
        if !self.engine.is_live() {
            // The grid of a recording says nothing about the live one.
            self.tuner = None;
        }
        let Some(tuner) = &mut self.tuner else { return };
        let engine = &mut self.engine;
        if self.chosen_cells.is_some() || engine.tunnel.million_cells != tuner.choice.million_cells {
            self.tuner = None;
            return;
        }
        let hidden = ctx.input(|i| i.viewport().minimized == Some(true) || i.viewport().occluded == Some(true));
        if steps == 0 || hidden || engine.sim.is_none() || engine.is_building() {
            return tuner.restart();
        }
        let (choice, done) = match tuner.observe(frame_ms, engine.controller.step_ms(), steps, &engine.tunnel) {
            Verdict::Measuring => return,
            Verdict::Change(choice) => (choice, false),
            Verdict::Done(choice) => (choice, true),
        };
        let other_cells = engine.tunnel.million_cells != choice.million_cells;
        engine.tunnel.million_cells = choice.million_cells;
        self.measured =
            Some(Measured { card: self.card.clone(), million_cells: choice.million_cells, sharpness: choice.sharpness });
        if other_cells {
            self.change_tunnel();
        }
        if done {
            self.tuner = None;
        } else {
            self.show_message(Message::new(
                "Çözünürlük ekran kartına göre seçildi. Tünel başlığından değiştirilebilir.",
                "The resolution was chosen to suit the graphics card. It can be changed under Tunnel.",
            ));
        }
    }

    /// Give the renderer the size the viewport had in the last frame.
    fn resize_viewport(&mut self) {
        let sharpness = self.measured.as_ref().map_or(1.0, |m| m.sharpness);
        self.engine.render.economy = sharpness < 1.0;
        let [w, h] = self.viewport_pixels.map(|n| (n as f32 * sharpness).round() as u32);
        if let Some(c) = &mut self.compare
            && c.pair.engine.render.resize(w, h)
        {
            self.render_state.renderer.write().update_egui_texture_from_wgpu_texture(
                &self.render_state.device,
                c.pair.engine.render.output(),
                wgpu::FilterMode::Linear,
                c.texture,
            );
        }
        if self.engine.render.resize(w, h) {
            self.render_state.renderer.write().update_egui_texture_from_wgpu_texture(
                &self.render_state.device,
                self.engine.render.output(),
                wgpu::FilterMode::Linear,
                self.viewport_texture,
            );
            if self.frame_when_sized && self.engine.sim.is_some() {
                self.frame_models();
                self.frame_when_sized = false;
            }
        }
    }

    fn steps_this_frame(&mut self) -> u32 {
        if self.panels.start || self.panels.shock {
            // Nobody sees it.
            0
        } else if std::mem::take(&mut self.playback.single_step) {
            metrics::MIN_STEPS
        } else if !self.playback.running {
            0
        } else if self.playback.auto_steps {
            self.engine.controller.steps
        } else {
            self.playback.fixed_steps
        }
    }

    /// Paused and untouched, the picture does not change: save power. Input wakes the window anyway.
    fn schedule_repaint(&self, ctx: &Context, steps: u32) {
        let sleep = self.script.as_ref().map(|s| s.sleep_time());
        let building = self.engine.is_building() || self.compare.as_ref().is_some_and(|c| !c.running);
        let taped = match &self.engine.deck {
            Deck::Live => false,
            Deck::Taking(_) => true,
            Deck::Playing(p) => p.running,
        };
        if steps > 0 && self.engine.is_live() || building || taped || sleep == Some(None) {
            ctx.request_repaint();
            return;
        }
        if let Some(Some(time)) = sleep {
            ctx.request_repaint_after(time);
        }
        if self.is_importing() || self.engine.has_plans() || self.capture.is_busy() || self.recording.is_some() || self.tape.is_busy() || self.analysis.is_busy() || self.sweep_page.is_busy() || self.flight_page.is_busy() || self.engine.rotors.is_busy() || self.compare.as_ref().is_some_and(|c| c.analysis.is_busy() || c.pair.engine.has_plans()) || self.readout.is_waiting() || self.remote.is_active() {
            ctx.request_repaint_after(Duration::from_millis(66));
        }
        if let Some((_, since)) = &self.toast {
            ctx.request_repaint_after(panels::dialogs::MESSAGE_TIME.saturating_sub(since.elapsed()));
        }
    }
}

impl eframe::App for Studio {
    fn raw_input_hook(&mut self, ctx: &Context, input: &mut RawInput) {
        if let Some(mut script) = self.script.take() {
            script::run_frame(&mut script, self, ctx, input);
            self.script = Some(script);
        }
        self.take_shortcut_keys(ctx, input);
    }

    fn logic(&mut self, ctx: &Context, _: &mut eframe::Frame) {
        let seconds = self.measure_frame_time();
        theme::set_language(ctx, self.lang);
        if self.first_flow.is_some() && std::mem::take(&mut self.go_fullscreen) {
            ctx.send_viewport_cmd(ViewportCommand::Fullscreen(true));
            self.frame_when_sized = true;
        }
        self.note_setup();
        self.track_input(ctx);
        self.track_window(ctx);
        self.guard_window_close(ctx);
        self.accept_dropped_files(ctx);
        self.finish_imports();
        self.handle_shortcuts();
        self.apply_remote(seconds);
        self.resize_viewport();
        if self.engine.update() {
            match self.look_from.take() {
                Some(key) => (self.engine.camera, self.frame_when_sized) = (key.camera(), false),
                None => self.frame_when_sized = true,
            }
        }
        if self.engine.lost {
            self.quit_after_device_loss();
        }
        areas::follow_fast_memory(self);
        self.follow_comparison();
        self.advance_sweep();
        self.engine.wander = if self.sweep.is_some() { SWEEP_WANDER } else { 0.0 };
        // Only what the measurement panel shows.
        self.engine.split_drag = !self.panels.hidden && self.panels.right && !self.readout.fast;
        self.analysis.settings.friction = self.engine.view.lattice.friction;
        self.hand_over_real_size();
        self.sweep_page.collect();
        self.flight_page.collect();
        self.aiming &= self.engine.view.drops.on;
        if !self.panels.hidden || self.engine.view.lattice.any() {
            pair::follow_analysis(&mut self.engine, &mut self.analysis, &mut self.readout);
            self.analyse_beside();
        }
        let filming = panels::camera::follow_path(self);
        self.check_recording();
        self.check_tape();
        // Until B is there for the first time A goes on; then both start anew together.
        let ready = self.compare.as_ref().is_none_or(|c| c.running || c.pair.engine.sim.is_none());
        let steps = if ready { self.steps_this_frame() } else { 0 };
        let outlined = if self.tool == Tool::Select { None } else { self.selected };
        self.engine.tick(steps, seconds * 1000.0, outlined);
        if let Some(c) = &mut self.compare {
            c.pair.tick(&self.engine, if c.running { steps } else { 0 }, seconds * 1000.0);
        }
        self.tune(ctx, seconds * 1000.0, steps);
        if self.first_flow.is_none() && self.engine.sim.as_ref().is_some_and(|s| s.steps_done() > 0) {
            self.first_flow = Some(self.started.elapsed().as_secs_f32());
        }
        if let Some(error) = self.engine.error.take() {
            self.show_message(error);
        }
        if let Some(Err(error)) = self.capture.update(ctx) {
            self.show_message(error);
        }
        self.schedule_repaint(ctx, steps);
        if filming {
            ctx.request_repaint();
        }
    }

    fn ui(&mut self, ui: &mut Ui, _: &mut eframe::Frame) {
        if self.panels.start {
            panels::start::show(self, ui);
            return panels::dialogs::show(self, ui.ctx());
        }
        if self.panels.shock {
            areas::show_shock(self, ui);
            return panels::dialogs::show(self, ui.ctx());
        }
        if !self.panels.hidden {
            self.show_panels(ui);
        }
        CentralPanel::default().frame(Frame::NONE).show(ui, |ui| viewport::show(self, ui));
        if !self.panels.hidden {
            panels::analysis::show(self, ui.ctx());
        }
        panels::dialogs::show(self, ui.ctx());
    }

    fn on_exit(&mut self) {
        self.remember();
    }
}

/// Sizes a panel may have: at least `least`, unless that is more than `most` in a tiny window.
fn panel_sizes(least: f32, most: f32) -> std::ops::RangeInclusive<f32> {
    let most = most.max(1.0);
    least.min(most)..=most
}

impl Studio {
    fn show_panels(&mut self, ui: &mut Ui) {
        Panel::top("menu").exact_size(46.0).frame(theme::frame()).show(ui, |ui| panels::bars::top(self, ui));
        if self.panels.left {
            side_panel(Panel::left("scene"), ui, |ui| panels::left(self, ui));
        }
        if self.panels.right {
            side_panel(Panel::right("measure"), ui, |ui| panels::measure::show(self, ui));
        }
        // Leave most of the height to the picture, also in a small window.
        let height = ui.ctx().content_rect().height();
        if self.section_editor.is_some() {
            Panel::bottom("section")
                .default_size((height * 0.36).min(320.0))
                .size_range(panel_sizes(180.0, height * 0.6))
                .resizable(true)
                .frame(theme::frame())
                .show(ui, |ui| section_editor::show(self, ui));
        } else if self.panels.timeline {
            Panel::bottom("timeline")
                .default_size(150.0)
                .size_range(panel_sizes(110.0, height * 0.5))
                .resizable(true)
                .frame(theme::frame())
                .show(ui, |ui| timeline::show(self, ui));
        }
    }
}

fn side_panel(panel: Panel, ui: &mut Ui, content: impl FnOnce(&mut Ui)) {
    panel.exact_size(theme::SIDE_PANEL_WIDTH).resizable(false).frame(theme::frame()).show(ui, content);
}

/// Saves the window as a PNG. The pixels arrive a frame or two after the request.
#[derive(Default)]
pub struct Capture {
    wanted: Option<PathBuf>,
    pending: Option<mpsc::Receiver<Result<(), Message>>>,
}

impl Capture {
    pub fn request(&mut self, path: PathBuf) {
        self.wanted = Some(path);
    }

    pub fn is_busy(&self) -> bool {
        self.wanted.is_some() || self.pending.is_some()
    }

    fn update(&mut self, ctx: &Context) -> Option<Result<(), Message>> {
        if self.pending.is_none()
            && let Some(path) = self.wanted.take()
        {
            let (sender, receiver) = mpsc::channel();
            self.pending = Some(receiver);
            ctx.request_screenshot(move |image| {
                let _ = sender.send(write_png(&path, &image));
            });
        }
        let result = self.pending.as_ref()?.try_recv().ok()?;
        self.pending = None;
        Some(result)
    }
}

fn write_png(path: &std::path::Path, image: &ColorImage) -> Result<(), Message> {
    let bytes: Vec<u8> = image.pixels().iter().flat_map(|p| p.to_array()).collect();
    let [w, h] = image.resolution();
    image::save_buffer(path, &bytes, w as u32, h as u32, image::ColorType::Rgba8)
        .map_err(|e| Message::with_detail("Görüntü kaydedilemedi", "Could not save the picture", e))
}

#[cfg(test)]
mod tests {
    use super::panel_sizes;

    #[test]
    fn panel_sizes_are_never_inverted() {
        assert_eq!(panel_sizes(180.0, 540.0), 180.0..=540.0);
        assert_eq!(panel_sizes(180.0, 163.0), 163.0..=163.0);
        assert_eq!(panel_sizes(180.0, 0.0), 1.0..=1.0);
    }
}
