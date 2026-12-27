//! Everything the panels, shortcuts and scripts can ask the application to do.

use crate::{
    areas,
    panels::section_editor::SectionEditor,
    shell::{
        app::{Plot, Replace, Studio, Sweep},
        import::How,
        remote::Command,
        timeline,
    },
};
use k3d_core::{
    flow::{
        builder::Change,
        engine::{self, Engine},
    },
    project::{
        camera_path::CameraKey,
        files, film,
        history::History,
        keys,
        section::{self, Section},
        settings,
        setup::{self, ALPHA_LIMIT, Extras, SPEED_RANGE},
    },
    text::Message,
};
use eframe::egui::ViewportCommand;
use k3d_geom::{
    presets,
    profile::{self, Profile},
    scene::{Object, Pose, Scene},
};
use std::{path::PathBuf, sync::Arc};

/// Bloom strength when the glow is switched on.
const GLOW: f32 = 0.3;
const NACA_CYCLE: [&str; 5] = ["2412", "4412", "0012", "0006", "23012"];

/// What an edit touches, which decides how much has to be redone.
#[derive(Clone, Copy, PartialEq)]
pub enum Edit {
    /// The worker has to mesh and bake again.
    Shape,
    /// Only transforms or visibility; shown at once.
    Pose,
    /// Names, colours and the kind of surface flow: no new geometry.
    Cosmetic,
}

impl Studio {
    // ---- editing ----

    /// The one way to change the scene; keeps undo, engine and polar in step.
    pub fn edit(&mut self, kind: Edit, change: impl FnOnce(&mut Scene)) {
        self.end_sweep();
        self.note_setup();
        let engine_is_current = Arc::ptr_eq(&self.engine.scene, &self.history.scene);
        self.history.edit(self.engine.editing, change);
        let scene = self.history.scene.clone();
        if kind != Edit::Shape && engine_is_current {
            self.engine.show_edited(scene.clone());
            if kind == Edit::Cosmetic {
                return;
            }
            self.engine.pose_jumped();
        }
        self.engine.request(scene, Change::Geometry);
        self.engine.metrics.polar.clear();
    }

    /// After a change of the rotor or rocket that is the measure of the scene, which had the length `before`: everything
    /// keeps its size in metres. Belongs to the same step of undo.
    pub fn keep_real_size(&mut self, before: Option<f32>) {
        if let (Some(before), Some(now)) = (before, self.scene().lead_length())
            && before != now
        {
            self.analysis.settings.chord_m *= now / before;
            self.join_setup();
        }
    }

    /// What changed in size and conditions since the last edit belongs to the same step of undo.
    pub fn join_setup(&mut self) {
        let setup = self.setup();
        self.history.adopt(setup);
    }

    pub fn undo(&mut self) {
        self.jump(History::undo);
    }

    pub fn redo(&mut self) {
        self.jump(History::redo);
    }

    fn jump(&mut self, step: fn(&mut History) -> bool) {
        self.end_sweep();
        self.note_setup();
        let (scene, setup) = (self.history.scene.clone(), self.history.setup.clone());
        if !step(&mut self.history) {
            return;
        }
        if self.history.setup != setup {
            self.apply_setup(&setup);
        }
        if !Arc::ptr_eq(&self.history.scene, &scene) {
            self.after_history_jump();
        }
    }

    /// Forget what the mouse is holding: the object, key or node may be another one now.
    fn cancel_drags(&mut self) {
        self.gizmo_drag = None;
        self.station_drag = None;
        self.timeline.cancel_drag();
    }

    pub fn after_history_jump(&mut self) {
        self.cancel_drags();
        self.engine.request(self.history.scene.clone(), Change::Geometry);
        self.engine.metrics.polar.clear();
        let selected = self.selected.filter(|i| *i < self.scene().objects.len());
        // The chosen station may be gone.
        let stations = self.selected_object().map_or(0, |o| section::stations(&o.shape));
        self.station = self.station.filter(|k| *k < stations);
        // Keep the section editor open, on the outline that is current now.
        let editor = self.section_editor.take();
        self.select(selected);
        if let Some(mut editor) = editor
            && let Some(object) = self.scene().objects.get(editor.object)
            && let Some(profile) = section::profile_of(&object.shape, editor.section)
        {
            editor.reload(&profile);
            self.section_editor = Some(editor);
        }
    }

    pub fn select(&mut self, index: Option<usize>) {
        let index = index.filter(|i| *i < self.scene().objects.len());
        if self.selected != index {
            self.section_editor = None;
            self.gizmo_drag = None;
            self.station = None;
        }
        self.selected = index;
        self.refresh_text_fields();
    }

    fn refresh_text_fields(&mut self) {
        let section = self.chosen_section().unwrap_or_default();
        let object = self.selected_object();
        let naca = match object.and_then(|o| section::profile_of(&o.shape, section)).as_deref() {
            Some(Profile::Naca(code)) => code.clone(),
            _ => String::new(),
        };
        let name = object.map(|o| self.lang.name(&o.name).to_string()).unwrap_or_default();
        self.naca_input = naca;
        self.name_input = name;
    }

    pub fn add_objects(&mut self, objects: Vec<Object>) {
        let first = self.scene().objects.len();
        self.edit(Edit::Shape, |s| {
            // Without a loop there is no time in which something could turn.
            if let (true, Some(o)) = (s.loop_len <= 0.0, objects.iter().find(|o| o.spin != 0.0)) {
                s.loop_len = 1.0 / o.spin.abs().max(0.05);
            }
            s.objects.extend(objects);
        });
        self.select(Some(first));
    }

    pub fn duplicate_object(&mut self, index: usize) {
        let Some(mut copy) = self.scene().objects.get(index).cloned() else { return };
        let offset = 0.5 * self.engine.chord();
        copy.name = format!("{} 2", self.lang.name(&copy.name));
        copy.base.pos.y += offset;
        copy.keys.iter_mut().for_each(|k| k.pose.pos.y += offset);
        self.add_objects(vec![copy]);
    }

    pub fn remove_object(&mut self, index: usize) {
        if index < self.scene().objects.len() {
            self.edit(Edit::Shape, |s| {
                s.objects.remove(index);
            });
            self.section_editor = None;
            self.cancel_drags();
            let last = self.scene().objects.len().checked_sub(1);
            self.select(last.map(|last| index.min(last)));
        }
    }

    /// Change the pose or deflections of the selected object at the playhead.
    pub fn set_pose(&mut self, pose: Pose, deflections: Vec<f32>) {
        let Some(object) = self.selected_object() else { return };
        let index = self.selected.unwrap_or_default();
        let (mut time, auto_key) = (self.engine.playhead, self.timeline.auto_key);
        if !keys::can_edit_pose(object, time, auto_key) {
            self.show_message(Message::new(
                "Bu nesne anahtarlı. Bir anahtarın üzerine gidin veya otomatik anahtarı açın.",
                "This object has keys. Move to a key or turn on auto-key.",
            ));
            return;
        }
        if auto_key && !keys::has_key(object, time) {
            // Playing on would leave a new key in every frame of a drag.
            time = timeline::stop_for_new_key(self);
        }
        self.engine.control_override = None;
        self.edit(Edit::Pose, |s| {
            if auto_key {
                keys::ensure_loop(s);
            }
            keys::edit_pose(&mut s.objects[index], time, auto_key, pose, deflections);
        });
    }

    pub fn open_section_editor(&mut self, section: Section) {
        if let Some(index) = self.selected
            && let Some(profile) = section::profile_of(&self.scene().objects[index].shape, section).map(|p| p.into_owned())
        {
            let mut editor = SectionEditor::new(index, section, &profile);
            if let Some(old) = &self.section_editor {
                editor.continue_from(old, &profile);
            }
            self.station = section::station_in(&self.scene().objects[index].shape, section);
            self.section_editor = Some(editor);
            self.refresh_text_fields();
        }
    }

    /// Use the code typed into the NACA field for the open or chosen section, else the root.
    pub fn apply_naca(&mut self) {
        let code = self.naca_input.trim().to_lowercase();
        if code == "neko" {
            self.replace_scene(Replace::Preset(code));
            return;
        }
        if let Some(problem) = profile::naca_problem(&code) {
            self.show_message(section::naca_message(&code, problem));
            return;
        }
        self.set_section(self.chosen_section().unwrap_or_default(), Profile::Naca(code));
    }

    /// The one that the NACA field stands for and a dropped `.dat` is meant for: that of the open editor, else of
    /// the chosen station.
    pub fn chosen_section(&self) -> Option<Section> {
        match &self.section_editor {
            Some(editor) => Some(editor.section),
            None => self.section_at(self.station),
        }
    }

    fn section_at(&self, station: Option<usize>) -> Option<Section> {
        section::section_at(&self.selected_object()?.shape, station?)
    }

    /// Mark a station of the selected wing. An open editor follows; `open` opens it.
    pub fn choose_station(&mut self, station: Option<usize>, open: bool) {
        self.station = station;
        match self.section_at(station) {
            Some(section) if open || self.section_editor.is_some() => self.open_section_editor(section),
            _ => self.refresh_text_fields(),
        }
    }

    /// Replace a section of the selected object and show it in the open editor.
    pub fn set_section(&mut self, section: Section, profile: Profile) {
        let Some(index) = self.selected else { return };
        if let Some(editor) = self.section_editor.as_mut().filter(|e| e.section == section) {
            editor.reload(&profile);
        }
        self.edit(Edit::Shape, |s| section::set_profile(&mut s.objects[index].shape, section, profile));
        self.refresh_text_fields();
    }

    pub fn next_naca(&mut self) {
        let has_section =
            self.selected_object().is_some_and(|o| section::profile_of(&o.shape, Section::Root).is_some());
        if has_section {
            let current = NACA_CYCLE.iter().position(|c| *c == self.naca_input);
            self.naca_input = NACA_CYCLE[current.map_or(0, |i| (i + 1) % NACA_CYCLE.len())].into();
            self.apply_naca();
        }
    }

    // ---- flow ----

    pub fn set_alpha(&mut self, alpha: f32) {
        let alpha = alpha.clamp(-ALPHA_LIMIT, ALPHA_LIMIT);
        if self.engine.alpha != alpha {
            self.engine.alpha = alpha;
            self.engine.attitude_changed();
        }
    }

    /// Alpha set by hand: ends a running sweep.
    pub fn choose_alpha(&mut self, alpha: f32) {
        self.end_sweep();
        self.set_alpha(alpha);
    }

    /// Back to where the sweep began.
    pub fn end_sweep(&mut self) {
        if let Some(sweep) = self.sweep.take() {
            self.engine.playing = sweep.was_playing;
            self.set_alpha(sweep.previous_alpha);
        }
    }

    pub fn set_beta(&mut self, beta: f32) {
        self.engine.beta = beta;
        self.engine.attitude_changed();
        self.engine.metrics.polar.clear();
        // Sideslip ends the mirror symmetry; the worker decides whether the box must change.
        self.engine.request(self.history.scene.clone(), Change::Geometry);
    }

    pub fn set_speed(&mut self, speed: f32) {
        self.engine.speed = speed.clamp(*SPEED_RANGE.start(), *SPEED_RANGE.end());
        self.flow_conditions_changed();
    }

    pub fn flow_conditions_changed(&mut self) {
        self.engine.invalidate();
        self.engine.metrics.polar.clear();
    }

    /// Deflection from outside, in place of the first control surface.
    fn override_control(&mut self, degrees: f32) {
        let degrees = Some(degrees.clamp(-45.0, 45.0));
        // Senders repeat the same value many times per second; that must not disturb the averages.
        if self.engine.control_override != degrees {
            self.engine.control_override = degrees;
            self.engine.pose_jumped();
            self.engine.metrics.polar.clear();
            self.sweep = None;
        }
    }

    pub fn change_tunnel(&mut self) {
        self.engine.request(self.history.scene.clone(), Change::Tunnel);
        self.engine.metrics.polar.clear();
    }

    pub fn set_glow(&mut self, on: bool) {
        self.engine.view.post.bloom = if on { GLOW } else { 0.0 };
    }

    pub fn toggle_sweep(&mut self) {
        if self.sweep.is_some() {
            return self.end_sweep();
        }
        let sweep =
            Sweep { alphas: -6..=18, step: 2, previous_alpha: self.engine.alpha, was_playing: self.engine.playing };
        self.engine.playing = false;
        self.playback.running = true;
        self.engine.metrics.polar.clear();
        if let Some(c) = &mut self.compare {
            c.pair.engine.metrics.polar.clear();
        }
        self.plot = Plot::Polar;
        self.set_alpha(*sweep.alphas.start() as f32);
        self.sweep = Some(sweep);
    }

    pub fn advance_sweep(&mut self) {
        let Some(sweep) = &self.sweep else { return };
        let alpha = self.engine.alpha.round() as i32;
        let done = |e: &Engine| e.metrics.settled() && e.metrics.polar.contains_key(&alpha);
        if !done(&self.engine) || self.compare.as_ref().is_some_and(|c| !done(&c.pair.engine)) {
            return;
        }
        if alpha + sweep.step <= *sweep.alphas.end() {
            self.set_alpha((alpha + sweep.step) as f32);
        } else {
            self.toggle_sweep();
        }
    }

    /// UDP commands and the demo motion.
    pub fn apply_remote(&mut self, frame_seconds: f32) {
        for command in self.remote.receive() {
            self.driven_setup = true;
            match command {
                Command::Alpha(v) => self.choose_alpha(v),
                Command::Speed(v) => self.set_speed(v),
                Command::Control(v) => self.override_control(v),
                Command::Glow(on) => self.set_glow(on),
                Command::Streamlines(on) => self.engine.view.streamlines.on = on,
                Command::Smoke(on) => self.engine.view.smoke.on = on,
                Command::Label(on) => self.panels.overlay = on,
                Command::Mode(field) => {
                    self.engine.view.slices.z.on = true;
                    self.engine.view.slices.z.field = field;
                }
                Command::Demo(seconds) => self.remote.demo_after = seconds,
            }
        }
        // Two flows wait for the loads of their rotors at every new angle; the demo waits with them.
        let waiting = self.engine.driven && !self.engine.rotors_ready() && self.compare.is_some();
        match self.remote.demo_pose().filter(|_| self.sweep.is_none() && self.engine.is_live()) {
            Some(_) if waiting => {}
            Some(goal) => {
                // Glide from wherever the user left the controls.
                let gain = 1.0 - (-frame_seconds.min(0.2) * 0.7).exp();
                let glide = |from: f32, to: f32| from + (to - from) * gain;
                self.engine.alpha = glide(self.engine.alpha, goal.alpha);
                self.engine.speed = glide(self.engine.speed, goal.speed);
                let deflection = self.engine.control_override.unwrap_or(0.0);
                self.engine.control_override = Some(glide(deflection, goal.deflection));
                if !self.engine.driven {
                    // Speed and deflection leave the state the polar was measured in.
                    self.engine.metrics.polar.clear();
                }
                self.engine.driven = true;
            }
            None if self.engine.driven => {
                self.engine.driven = false;
                self.engine.control_override = None;
                self.engine.attitude_changed();
            }
            None => {}
        }
    }

    // ---- files ----

    /// Unsaved changes worth a question. Turning a preset that was never saved is only looking.
    pub fn has_work_to_lose(&self) -> bool {
        self.history.is_dirty() && !(self.file.is_none() && self.history.only_turned())
    }

    /// From the start screen or the list of scenes. One that is there already and untouched is only shown.
    pub fn open_preset(&mut self, name: &str) {
        if (self.panels.start || self.panels.shock) && self.file.is_none() && !self.history.is_dirty() && self.scene().name == name {
            (self.panels.start, self.panels.shock) = (false, false);
        } else {
            self.replace_scene(Replace::Preset(name.into()));
        }
    }

    /// Load or quit, after asking about unsaved changes.
    pub fn replace_scene(&mut self, with: Replace) {
        if self.has_work_to_lose() {
            self.guarded = Some(with);
        } else {
            self.replace_scene_now(with);
        }
    }

    pub fn replace_scene_now(&mut self, with: Replace) {
        match with {
            Replace::Quit => {
                self.quit();
            }
            Replace::Preset(name) => {
                if let Some(scene) = presets::get(&name) {
                    self.load_scene(scene, None, &setup::of_preset(&name));
                }
            }
            Replace::File(path) => self.import_as(path, How::Replace),
        }
    }

    pub fn load_scene(&mut self, scene: Scene, file: Option<PathBuf>, extras: &Extras) {
        if extras.setup.is_none() {
            let left = setup::left_for(&scene, self.scene(), self.setup());
            self.engine.re = left.re;
            let s = &mut self.analysis.settings;
            (s.chord_m, s.speed, s.mass, s.power) = (left.real_chord, left.real_speed, left.mass, left.power);
        }
        let scene = extras.tape.as_ref().map_or_else(|| Arc::new(scene), |t| t.about.scene.clone());
        (self.panels.start, self.panels.shock) = (false, false);
        self.file = file;
        self.section_editor = None;
        self.station = None;
        self.cancel_drags();
        self.sweep = None;
        self.engine.playhead = 0.0;
        self.engine.control_override = None;
        self.engine.playing = true;
        self.engine.alpha = engine::default_alpha(&scene);
        self.engine.beta = 0.0;
        // A choice for another model; the size of the card stays.
        self.engine.tunnel.margin = None;
        self.camera_path = Default::default();
        if let Some(setup) = &extras.setup {
            self.engine.set_conditions(&setup.conditions());
            setup.put_into_analysis(&mut self.analysis.settings);
            self.camera_path.keys.clone_from(&setup.camera_path);
        }
        self.look_when_loaded(extras.camera);
        if let Some(page) = extras.analysis {
            (self.analysis_page, self.panels.analysis) = (page, true);
        }
        // The design that others are compared with stays when another one is loaded.
        let beside = self.history.beside.take();
        self.history = History::new(scene.clone(), self.setup());
        self.history.beside = beside;
        self.engine.metrics.polar.clear();
        self.engine.rotors.kept.retain(|_| scene.main_rotor().is_some());
        self.panels.timeline |= scene.objects.iter().any(|o| !o.keys.is_empty());
        self.select(areas::first_object(&scene));
        let of_tunnel = extras.tape.as_ref().is_some_and(|t| t.about.fast.is_none());
        if !of_tunnel {
            self.engine.request(scene, Change::Scene);
        }
        if let Some(tape) = &extras.tape {
            self.take_tape(tape.clone());
        }
    }

    pub fn open_dialog(&mut self, how: How) {
        let filter = self.lang.t("Sahneler ve modeller", "Scenes and models");
        if let Some(path) = rfd::FileDialog::new().add_filter(filter, &files::OPEN_EXTENSIONS).pick_file() {
            self.import_as(path, how);
        }
    }

    /// For the file of the scene.
    pub fn extras(&self) -> Extras {
        Extras {
            setup: Some(self.setup()),
            camera: Some(CameraKey::of(&self.engine.camera, 0.0)),
            analysis: self.panels.analysis.then_some(self.analysis_page),
            note: None,
            tape: None,
        }
    }

    /// Returns whether the scene is safely on disk.
    pub fn save(&mut self, ask_for_name: bool) -> bool {
        let known = self.file.clone().filter(|_| !ask_for_name);
        let path = known.or_else(|| {
            let name = self.lang.name(&self.scene().name);
            rfd::FileDialog::new()
                .add_filter("Kutta 3D", &files::OPEN_EXTENSIONS[..1])
                .set_file_name(format!("{name}.k3d"))
                .save_file()
        });
        let Some(path) = path else { return false };
        self.note_setup();
        match files::save(self.scene(), &self.extras(), &path) {
            Ok(()) => {
                settings::note_recent(&mut self.recent, &path);
                self.file = Some(path);
                self.history.mark_saved();
                true
            }
            Err(e) => {
                self.show_message(e);
                false
            }
        }
    }

    pub fn export_csv(&mut self, name: &str, content: String) {
        let dialog = rfd::FileDialog::new().add_filter("CSV", &["csv"]).set_file_name(name);
        if let Some(path) = dialog.save_file()
            && let Err(e) = files::write_atomically(&path, content.as_bytes())
        {
            self.show_message(files::cannot_save(e));
        }
    }

    pub fn screenshot_dialog(&mut self) {
        let dialog = rfd::FileDialog::new().add_filter("PNG", &["png"]).set_file_name("kutta3d.png");
        if let Some(path) = dialog.save_file() {
            self.capture.request(path);
        }
    }

    /// Render the camera path with the present scene and layers to a video. A second copy of the
    /// program does it, frame by frame, while this one stays usable.
    pub fn record_video(&mut self) {
        if !self.engine.is_live() {
            return self.video_of_tape();
        }
        self.start_video(|app, path| film::record(path, app.scene(), &app.extras(), app.compare.as_ref().map(|c| &**c.pair.design()), &app.engine, &app.gpu_choice, app.lang));
    }

    /// `start` a copy of the program that writes the video.
    pub fn start_video(&mut self, start: impl FnOnce(&Studio, &std::path::Path) -> Result<std::process::Child, String>) {
        if self.recording.is_some() {
            return self.show_message(Message::new("Bir video zaten hazırlanıyor.", "A video is already being made."));
        }
        let dialog = rfd::FileDialog::new().add_filter("MP4", &["mp4"]).set_file_name("kutta3d.mp4");
        let Some(path) = dialog.save_file() else { return };
        match start(self, &path) {
            Ok(child) => {
                self.recording = Some(child);
                self.show_message(Message::new("Video hazırlanıyor…", "Making the video…"));
            }
            Err(e) => self.show_message(Message::with_detail("Video başlatılamadı", "Could not start the video", e)),
        }
    }

    pub fn check_recording(&mut self) {
        let Some(child) = &mut self.recording else { return };
        let done = match child.try_wait() {
            Ok(None) => return,
            Ok(Some(status)) => status.success(),
            Err(_) => false,
        };
        self.recording = None;
        film::clean_up();
        self.show_message(if done {
            Message::new("Video hazır.", "The video is ready.")
        } else {
            Message::new("Video hazırlanamadı.", "The video could not be made.")
        });
    }

    /// The graphics driver gave up. Nothing can be drawn any more, not even a message in the window,
    /// so ask with a dialog of the system, save, and leave.
    pub fn quit_after_device_loss(&mut self) -> ! {
        if self.is_scripted() {
            std::process::exit(3);
        }
        let l = self.lang;
        let dirty = self.has_work_to_lose();
        let lost = l.t(
            "Ekran kartı sürücüsü yanıt vermiyor, program kapanacak.",
            "The graphics driver stopped responding; the program has to close.",
        );
        let question = l.t("Sahnedeki değişiklikler kaydedilsin mi?", "Save the changes to the scene?");
        let dialog = rfd::MessageDialog::new().set_level(rfd::MessageLevel::Error).set_title("Kutta 3D");
        if !dirty {
            dialog.set_description(lost).show();
        } else {
            let dialog = dialog.set_description(format!("{lost}\n\n{question}"));
            let answer = dialog.set_buttons(rfd::MessageButtons::YesNo).show();
            while answer == rfd::MessageDialogResult::Yes && !self.save(false) {
                // Cancelled, or the disk is full: offer another place until it works or they give up.
                let again = l.t("Kaydedilmedi. Yeniden denensin mi?", "Not saved. Try again?");
                let dialog = rfd::MessageDialog::new().set_title("Kutta 3D").set_description(again);
                if dialog.set_buttons(rfd::MessageButtons::YesNo).show() != rfd::MessageDialogResult::Yes {
                    break;
                }
                self.file = None;
            }
        }
        self.remember();
        std::process::exit(1)
    }

    pub fn toggle_fullscreen(&self) {
        let full = self.ctx.input(|i| i.viewport().fullscreen.unwrap_or(false));
        self.ctx.send_viewport_cmd(ViewportCommand::Fullscreen(!full));
    }
}
