//! Recording the flow and playing it: the question before it, the bar in place of that of the layers, and what the
//! panels show meanwhile.

use crate::{
    areas,
    panels::player::{self, GO, RED, about, box_frame, megabytes, time_left, timeline, track},
    shell::{
        app::{Plot, Studio},
        plots::{self, Chart, Series},
        theme::{self, Unit},
    },
};
use eframe::egui::*;
use k3d_core::{
    flow::{
        engine::{Deck, LiftTrust},
        tape::{EXTENSION, SECONDS, Tape},
    },
    project::film,
    text::{Lang, Message},
};
use k3d_render::BodyColor;
use std::sync::{Arc, Weak, mpsc};

/// Height that the bar takes with the gap below it.
pub const BAR: f32 = 104.0;

/// What goes on once the recording on screen is gone.
#[derive(Clone, Copy, PartialEq)]
pub enum Leave {
    /// The live flow of the tunnel.
    Live,
    /// Faster than sound: another recording is made, or nothing is shown.
    Again,
    Close,
    /// The window closes.
    Quit,
}

/// What the window remembers about recordings.
pub struct TapePage {
    /// The question what to record.
    pub asking: bool,
    seconds: f32,
    /// None: what suits the card.
    cells: Option<u32>,
    /// This one has a file. It must not stay in memory for that.
    saved: Weak<Tape>,
    /// Leave it without a file? And what comes then.
    leaving: Option<Leave>,
    /// What comes once the file is written: until then the recording stays, or it would be gone if that failed.
    afterwards: Option<Leave>,
    saving: Option<(Arc<Tape>, mpsc::Receiver<Result<(), Message>>)>,
}

impl Default for TapePage {
    fn default() -> Self {
        TapePage { asking: false, seconds: 10.0, cells: None, saved: Weak::new(), leaving: None, afterwards: None, saving: None }
    }
}

impl TapePage {
    pub fn is_busy(&self) -> bool {
        self.saving.is_some()
    }

    pub fn is_saved(&self, tape: &Arc<Tape>) -> bool {
        self.saved.upgrade().is_some_and(|s| Arc::ptr_eq(&s, tape))
    }
}

// ---- before ----

/// The button in the bar at the bottom.
pub fn button(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let text = l.t("Kaydet", "Record");
    // Room for the dot, which the font does not have.
    let response = ui.selectable_label(app.tape.asking, format!("     {text}")).on_hover_text(l.t("Akışı ince ağda hesaplar, sonra oynatır", "Works the flow out on a fine grid, then plays it"));
    ui.painter().circle_filled(pos2(response.rect.left() + 15.0, response.rect.center().y), 4.5, RED);
    theme::mark(ui, text, response.rect);
    if response.clicked() {
        app.tape.asking ^= true;
    }
}

/// Why the flow cannot be recorded now.
fn obstacle(app: &Studio) -> Option<Message> {
    let e = &app.engine;
    if app.software {
        Some(Message::new("Kayıt için bir ekran kartı gerekir.", "A recording needs a graphics card."))
    } else if app.compare.is_some() {
        Some(Message::new("İki tasarım karşılaştırılırken kayıt yapılamaz.", "Nothing can be recorded while two designs are compared."))
    } else if e.sim.is_none() || e.is_building() {
        Some(Message::new("Tünel hazırlanıyor.", "The tunnel is being prepared."))
    } else if e.driven {
        Some(Message::new("Model kendiliğinden hareket ediyor; önce durdurun.", "The model is moved from outside; stop that first."))
    } else {
        None
    }
}

/// The question over the picture.
pub fn ask(app: &mut Studio, ui: &Ui, rect: Rect) {
    if !app.tape.asking || !app.engine.is_live() {
        return app.engine.forget_smoke();
    }
    if app.engine.watch_smoke() {
        // A flow at rest asks for no pictures.
        ui.ctx().request_repaint();
    }
    let l = app.lang;
    let all = app.engine.tape_grids();
    let cells = app.tape.cells.filter(|c| all.contains(c)).unwrap_or_else(|| app.engine.suitable_tape_grid(app.tape.seconds));
    let cost = app.engine.tape_cost(app.tape.seconds, cells);
    let obstacle = obstacle(app);
    let place = rect.center_bottom() - vec2(0.0, 72.0);
    let area = Area::new(Id::unique("record")).pivot(Align2::CENTER_BOTTOM).fixed_pos(place).constrain(false);
    let mut start = false;
    area.show(ui.ctx(), |ui| {
        box_frame().inner_margin(Margin::symmetric(18, 16)).show(ui, |ui| {
            ui.set_width(390.0);
            theme::heading(ui, l.t("Akışı kaydet", "Record the flow"));
            theme::note(ui, l.t("Akış şimdiki ayarlarla ince ağda hesaplanır, sonra takılmadan oynar. Görüntü içindir: sürükleme sayısı bununla güvenilir olmaz.", "The flow is worked out on a fine grid as it is set up now, then plays without a hitch. It is for the picture: a drag does not become reliable by it."));
            ui.add_space(4.0);
            theme::slider(ui, l.t("Süre", "Length"), &mut app.tape.seconds, SECONDS, Unit { suffix: " s", decimals: 0, logarithmic: false });
            app.tape.seconds = app.tape.seconds.round();
            ui.horizontal(|ui| {
                ui.label(l.t("Ayrıntı", "Detail"));
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    for (i, c) in all.iter().enumerate().rev() {
                        let text = if i + 1 == all.len() { format!("{c} M {}", l.t("hücre", "cells")) } else { format!("{c} M") };
                        if theme::toggle(ui, *c == cells, &text).clicked() {
                            app.tape.cells = Some(*c);
                        }
                    }
                });
            });
            ui.separator();
            let wait = cost.seconds.map_or("–".into(), |s| about(l, s));
            theme::row(ui, l.t("Bekleme", "Wait"), wait);
            let cloud = app.engine.records_cloud();
            // How much air the volume smoke will fill is a guess.
            let size = megabytes(cost.bytes);
            theme::row(ui, l.t("Yer", "Size"), if cloud { format!("{} {size}", l.t("yaklaşık", "about")) } else { size });
            theme::note(ui, if cloud {
                l.t("Duman, duman çizgileri ve yüzey basıncı saklanır.", "Smoke, smoke lines and surface pressure are stored.")
            } else {
                l.t("Duman çizgileri ve yüzey basıncı saklanır. Duman da saklansın isterseniz önce onu açın.", "Smoke lines and surface pressure are stored. To store the smoke too, switch it on first.")
            });
            ui.add_space(6.0);
            let go = Button::new(RichText::new(l.t("Hesapla", "Compute")).color(theme::TEXT)).fill(GO);
            let go = ui.add_enabled_ui(obstacle.is_none(), |ui| ui.add_sized([ui.available_width(), 32.0], go)).inner;
            theme::mark(ui, "record now", go.rect);
            start = go.clicked();
            if let Some(why) = &obstacle {
                theme::note(ui, why.text(l));
            }
        });
    });
    if start {
        app.record_flow(app.tape.seconds, cells);
    }
    if ui.input(|i| i.key_pressed(Key::Escape)) {
        app.tape.asking = false;
    }
}

// ---- meanwhile and afterwards ----

/// In place of the bar with the layers.
pub fn bar(app: &mut Studio, ui: &mut Ui, rect: Rect) {
    player::bar(ui, rect, |ui| match &app.engine.deck {
        Deck::Taking(_) => taking(app, ui),
        Deck::Playing(_) => playing(app, ui),
        Deck::Live => {}
    });
}

fn taking(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let (Some(p), Deck::Taking(t)) = (app.engine.tape_progress(), &app.engine.deck) else { return };
    let total = t.seconds;
    let (mut finish, mut cancel) = (false, false);
    ui.horizontal(|ui| {
        let text = if p.warming { l.t("Akış oturuyor", "The flow is settling").into() } else { l.digits(format!("{}, {:.1} / {total:.0} s", l.t("Hesaplanıyor", "Computing"), p.done)) };
        ui.label(text);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            cancel = theme::button(ui, l.t("Vazgeç", "Cancel")).clicked();
            finish = theme::button_if(ui, !p.warming && p.done > 0.2, l.t("Burada bitir", "Finish here")).clicked();
            if let Some(left) = p.left {
                ui.add_space(6.0);
                ui.label(RichText::new(time_left(l, left)).color(theme::MUTED));
            }
        });
    });
    track(ui, p.share, if p.warming { theme::MUTED } else { GO }, false);
    if finish {
        app.engine.finish_tape();
    }
    if cancel {
        app.engine.go_live();
    }
}

fn playing(app: &mut Studio, ui: &mut Ui) {
    /// Narrower than this the layers get a row of their own.
    const ONE_ROW: f32 = 650.0;
    let l = app.lang;
    let mut leave = false;
    let one_row = ui.available_width() >= ONE_ROW;
    ui.horizontal(|ui| {
        let Deck::Playing(p) = &mut app.engine.deck else { return };
        player::pace(ui, l, &mut p.running, &mut p.speed);
        if one_row {
            ui.separator();
            layers(app, ui);
        }
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            leave = theme::button(ui, l.t("Canlıya dön", "Back to live")).clicked();
        });
    });
    if !one_row {
        ui.horizontal(|ui| layers(app, ui));
    }
    if let Deck::Playing(p) = &mut app.engine.deck {
        timeline(ui, l, p.tape.seconds(), &mut p.at, &mut p.running);
    }
    if leave {
        app.leave_tape();
    }
}

/// What of the recording is shown.
fn layers(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let has_cloud = app.engine.recorded_cloud();
    let view = &mut app.engine.view;
    if has_cloud && theme::toggle(ui, view.vortices.on, l.t("Duman", "Smoke")).on_hover_text("Q").clicked() {
        view.vortices.on ^= true;
    }
    if theme::toggle(ui, view.smoke.on, l.t("Duman çizgileri", "Smoke lines")).clicked() {
        view.smoke.on ^= true;
    }
    let painted = view.body.color != BodyColor::Neutral;
    if theme::toggle(ui, painted, l.t("Yüzey basıncı", "Surface pressure")).clicked() {
        view.body.color = if painted { BodyColor::Neutral } else { BodyColor::Cp };
    }
}

/// The line at the top of the picture. Returns whether it has been written.
pub fn state_line(app: &Studio, ui: &Ui, rect: Rect) -> bool {
    let l = app.lang;
    let (title, text) = match &app.engine.deck {
        Deck::Live => return false,
        Deck::Taking(_) => (l.t("Kayıt hesaplanıyor.", "Computing the recording."), l.t("Resim hesapla birlikte ilerler", "The picture moves on with it")),
        Deck::Playing(_) => (l.t("Kayıt oynuyor.", "Playing the recording."), l.t("Kamera serbest: sürükleyerek çevresinde dönün", "The camera is free: drag to look around")),
    };
    player::state_line(ui, rect, title, text);
    true
}

/// Over the settings, which belong to the recording now.
pub fn settings_note(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let text = match &app.engine.deck {
        Deck::Live => return,
        Deck::Taking(_) => l.t("Hesap bitene kadar ayarlar kilitli.", "The settings are locked until it is done."),
        Deck::Playing(_) => l.t("Kayıt bu ayarlarla yapıldı. Değiştirmek için canlı akışa dönün.", "The recording was made with these settings. Go back to live to change them."),
    };
    Frame::new().stroke(Stroke::new(1.0, theme::RULE)).corner_radius(6.0).inner_margin(Margin::symmetric(10, 8)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        theme::note(ui, text);
    });
    ui.add_space(6.0);
}

/// The panel on the right while a recording plays. Returns whether it does.
pub fn measurements(app: &mut Studio, ui: &mut Ui) -> bool {
    let Deck::Playing(p) = &app.engine.deck else { return false };
    let l = app.lang;
    let (tape, at) = (p.tape.clone(), p.at);
    if areas::has_forces(app) && areas::has_coefficients(app) && areas::leads_with_coefficients(app) && !tape.loads.is_empty() {
        forces(app, ui, &tape, at);
    }
    ui.add_space(8.0);
    theme::caption(ui, l.t("Kayıt", "Recording"));
    let pace = l.digits(format!("{:.1}", tape.passages_per_second()));
    theme::row(ui, l.t("Süre", "Length"), format!("{:.0} s", tape.seconds())).on_hover_text(if l == Lang::Turkish {
        format!("Yavaş çekim: hava bir saniyede {pace} veter ya da cisim boyu yol alır.")
    } else {
        format!("Slow motion: in one second the air moves by {pace} chords or lengths of the body.")
    });
    theme::row(ui, l.t("Hücre", "Cells"), format!("{} {}", tape.about.million_cells, l.t("milyon", "million")));
    let thousands = (tape.particles() as f32 / 1000.0).round();
    theme::row(ui, l.t("Parçacık", "Particles"), if l == Lang::Turkish { format!("{thousands} bin") } else { format!("{thousands} 000") });
    theme::row(ui, l.t("Dosya", "File"), megabytes(tape.size()));
    ui.add_space(8.0);
    keep_buttons(app, ui);
    true
}

/// Write the recording on screen to a file, or make a video of it.
pub fn keep_buttons(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(tape) = app.shown_tape() else { return };
    let (mut save, mut video) = (false, false);
    let saved = app.tape.is_saved(&tape);
    ui.horizontal(|ui| {
        save = theme::button_if(ui, !saved && !app.tape.is_busy(), if saved { l.t("Saklandı", "Kept") } else { l.t("Sakla", "Keep") }).clicked();
        video = theme::button_if(ui, film::has_ffmpeg() && app.recording.is_none(), l.t("Videoya çevir", "Make a video"))
            .on_hover_text(l.t("Şimdiki kameradan; iki kamera anahtarı varsa onların yolundan", "From the present camera, or along the camera path if it has two keys"))
            .on_disabled_hover_text(l.t("Bilgisayarda kurulu ffmpeg gerekir, aynı anda bir video hazırlanır.", "Needs ffmpeg on this computer; one video at a time."))
            .clicked();
    });
    if save {
        app.save_tape();
    }
    if video {
        app.video_of_tape();
    }
}

/// Lift for a wing, drag for anything else: at this moment, over all of it, and as a curve.
fn forces(app: &Studio, ui: &mut Ui, tape: &Tape, at: f32) {
    let l = app.lang;
    let which = usize::from(!tape.about.lift_leads);
    let (name, curve) = match which {
        0 => (l.t("Kaldırma, CL", "Lift, CL"), l.t("Kaldırma, zamana göre", "Lift over time")),
        _ => (l.t("Sürükleme, CD", "Drag, CD"), l.t("Sürükleme, zamana göre", "Drag over time")),
    };
    let rough = which == 1 || app.engine.lift_trust() != LiftTrust::Trend;
    let source = l.t("kayıtta bu an", "at this moment").to_string() + if rough { l.t(", nitel", ", qualitative") } else { "" };
    let now = tape.load_at(which, at).unwrap_or(f32::NAN);
    theme::main_number(ui, name, (format!("{now:.2}"), theme::TEXT), (source, if rough { theme::WARNING } else { theme::MUTED }), &[], "");
    ui.add_space(4.0);
    let [mean, spread] = tape.mean(which);
    theme::row(ui, l.t("Ortalama", "Mean"), format!("{mean:.2}"));
    theme::row(ui, l.t("Oynama", "Sway"), if spread < 0.01 { format!("±{spread:.3}") } else { format!("±{spread:.2}") }).on_hover_text(l.t("Standart sapma", "Standard deviation"));
    theme::caption(ui, curve);
    let points = tape.loads.iter().map(|v| [v[0], v[which + 1]]).collect();
    plots::show(ui, &Chart {
        x_label: "s",
        x_short: "t",
        series: vec![Series { name: if which == 0 { "CL" } else { "CD" }, points, color: theme::ACCENT, dots: false }],
        cursor: Some(at),
        clip_spikes: true,
        ..Default::default()
    });
}

/// Before a recording without a file goes.
pub fn dialog(app: &mut Studio, ctx: &Context) {
    let Some(then) = app.tape.leaving else { return };
    let l = app.lang;
    let (mut save, mut leave, mut stay) = (false, false, false);
    Modal::new(Id::unique("leave recording")).show(ctx, |ui| {
        ui.set_width(380.0);
        theme::heading(ui, l.t("Kayıt saklansın mı?", "Keep the recording?"));
        ui.add_space(4.0);
        ui.label(match then {
            Leave::Live => l.t("Canlı akışa dönünce kayıt silinir.", "It is gone once you go back to live."),
            Leave::Again => l.t("Yeni bir kayıt yapılınca bu kayıt silinir.", "It is gone once another one is made."),
            Leave::Close => l.t("Kapatınca kayıt silinir.", "It is gone once you close it."),
            Leave::Quit => l.t("Program kapanınca kayıt silinir.", "It is gone once the program closes."),
        });
        ui.add_space(8.0);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            save = theme::button(ui, if then == Leave::Live { l.t("Sakla ve dön", "Keep and go back") } else { l.t("Sakla ve sürdür", "Keep and go on") }).clicked();
            leave = theme::button(ui, if then == Leave::Live { l.t("Saklamadan dön", "Go back without") } else { l.t("Saklamadan sürdür", "Go on without") }).clicked();
            stay = theme::button(ui, l.t("Vazgeç", "Cancel")).clicked();
        });
    });
    if save || leave || stay {
        app.tape.leaving = None;
    }
    if leave {
        app.go_on(then);
    } else if save && (app.is_writing_shown_tape() || app.save_tape()) {
        app.tape.afterwards = Some(then);
    }
}

impl Studio {
    pub fn record_flow(&mut self, seconds: f32, cells: u32) {
        self.end_sweep();
        self.tape.asking = false;
        self.aiming = false;
        self.section_editor = None;
        self.plot = if self.plot == Plot::Way { Plot::History } else { self.plot };
        self.engine.record(seconds, cells);
    }

    /// Without the recording on screen.
    fn go_on(&mut self, then: Leave) {
        match then {
            Leave::Live => self.engine.go_live(),
            Leave::Quit => {
                if areas::plays_fast(self) { areas::leave_fast(self, Leave::Close) } else { self.engine.go_live() }
                self.quit();
            }
            _ => areas::leave_fast(self, then),
        }
    }

    /// Close the window, after asking about recordings without a file.
    pub fn quit(&mut self) {
        if self.keeps_window_open() {
            return;
        }
        self.quitting = true;
        self.ctx.send_viewport_cmd(ViewportCommand::Close);
    }

    /// Show a recording without a file, wherever there is one, and ask about it.
    pub fn keeps_window_open(&mut self) -> bool {
        let lost = |t: Option<Arc<Tape>>| t.is_some_and(|t| !self.tape.is_saved(&t));
        let fast = lost(areas::fast_tape(self));
        if !fast && !lost(if let Deck::Playing(p) = &self.engine.deck { Some(p.tape.clone()) } else { None }) {
            return false;
        }
        areas::show_recording(self, fast);
        self.asks_before_leaving(Leave::Quit)
    }

    fn is_writing_shown_tape(&self) -> bool {
        self.tape.saving.as_ref().zip(self.shown_tape()).is_some_and(|((tape, _), shown)| Arc::ptr_eq(tape, &shown))
    }

    pub fn leave_tape(&mut self) {
        if !self.asks_before_leaving(Leave::Live) {
            self.engine.go_live();
        }
    }

    /// The one that plays, in the tunnel or faster than sound.
    pub fn shown_tape(&self) -> Option<Arc<Tape>> {
        match &self.engine.deck {
            _ if areas::plays_fast(self) => areas::fast_recording(self),
            Deck::Playing(p) => Some(p.tape.clone()),
            _ => None,
        }
    }

    /// Whether the recording on screen has no file, so that somebody has to say what becomes of it.
    pub fn asks_before_leaving(&mut self, then: Leave) -> bool {
        let asks = self.shown_tape().is_some_and(|t| !self.tape.is_saved(&t));
        self.tape.leaving = asks.then_some(then);
        asks
    }

    /// A recording that came from a file has one.
    pub fn take_tape(&mut self, tape: Arc<Tape>) {
        self.tape.saved = Arc::downgrade(&tape);
        if tape.about.fast.is_some() {
            areas::open_fast(self, tape);
        } else {
            self.engine.load_tape(tape);
        }
    }

    /// Ask for a name and write the file on a thread. Returns whether there was a name.
    pub fn save_tape(&mut self) -> bool {
        let Some(tape) = self.shown_tape() else { return false };
        let name = self.lang.name(&tape.about.scene.name);
        let dialog = rfd::FileDialog::new().add_filter(self.lang.t("Kutta 3D kaydı", "Kutta 3D recording"), &[EXTENSION]).set_file_name(format!("{name}.{EXTENSION}"));
        let Some(path) = dialog.save_file() else { return false };
        self.write_tape(tape, path);
        true
    }

    /// The recording as it plays now, from the present camera or along the camera path.
    pub fn video_of_tape(&mut self) {
        if areas::plays_fast(self) {
            return areas::video_of_fast(self);
        }
        let Some(tape) = self.shown_tape() else { return };
        self.start_video(|app, path| film::play(path, &tape, &app.extras(), (&app.engine.view, &app.engine.camera), &app.gpu_choice, app.lang));
    }

    pub fn write_tape(&mut self, tape: Arc<Tape>, path: std::path::PathBuf) {
        let extras = if tape.about.fast.is_some() { areas::extras_of_fast(self, &tape) } else { self.extras() };
        let (sender, receiver) = mpsc::channel();
        let copy = tape.clone();
        std::thread::spawn(move || {
            let _ = sender.send(copy.save(&path, &extras));
        });
        self.tape.saving = Some((tape, receiver));
        self.show_message(Message::new("Kayıt yazılıyor…", "Writing the recording…"));
    }

    /// Whether the file is written by now.
    pub fn check_tape(&mut self) {
        let Some((tape, receiver)) = &self.tape.saving else { return };
        let result = match receiver.try_recv() {
            Err(mpsc::TryRecvError::Empty) => return,
            Err(mpsc::TryRecvError::Disconnected) => Err(Message::new("Kayıt yazılamadı.", "The recording could not be written.")),
            Ok(result) => result,
        };
        let tape = tape.clone();
        self.tape.saving = None;
        let then = self.tape.afterwards.take().filter(|_| self.shown_tape().is_some_and(|t| Arc::ptr_eq(&t, &tape)));
        match result {
            Ok(()) => {
                self.tape.saved = Arc::downgrade(&tape);
                self.show_message(Message::new("Kayıt saklandı. Dosyayı pencereye bırakınca yeniden oynar.", "The recording was kept. Drop the file on the window to play it again."));
                if let Some(then) = then {
                    self.go_on(then);
                }
            }
            Err(e) => self.show_message(e),
        }
    }
}
