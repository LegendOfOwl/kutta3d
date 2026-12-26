//! Recording the flow and playing it: the question before it, the bar in place of that of the layers, and what the
//! panels show meanwhile.

use crate::{
    areas,
    shell::{
        app::{Plot, Studio},
        plots::{self, Chart, Series},
        theme::{self, Unit},
        viewport::{OVERLAY_FILL, bar_area},
    },
};
use eframe::egui::*;
use k3d_core::{
    flow::{
        engine::{Deck, LiftTrust, Playing},
        tape::{EXTENSION, SECONDS, Tape},
    },
    project::film,
    text::{Lang, Message},
};
use k3d_render::BodyColor;
use std::sync::{Arc, mpsc};

/// Height that the bar takes with the gap below it.
pub const BAR: f32 = 104.0;

const RED: Color32 = Color32::from_rgb(240, 104, 106);
const GO: Color32 = Color32::from_rgb(31, 111, 143);
/// Offered for a recording, million cells.
const CELLS: [u32; 3] = [8, 20, 30];
/// Longer than this nobody waits without having chosen it.
const PATIENCE: f32 = 300.0;
const SPEEDS: [(&str, f32); 3] = [("¼", 0.25), ("½", 0.5), ("1", 1.0)];

/// What the window remembers about recordings.
pub struct TapePage {
    /// The question what to record.
    pub asking: bool,
    seconds: f32,
    /// None: what suits the card.
    cells: Option<u32>,
    /// The one on screen has a file.
    saved: Option<Arc<Tape>>,
    /// Leave it without a file?
    leaving: bool,
    saving: Option<(Arc<Tape>, mpsc::Receiver<Result<(), Message>>)>,
}

impl Default for TapePage {
    fn default() -> Self {
        TapePage { asking: false, seconds: 10.0, cells: None, saved: None, leaving: false, saving: None }
    }
}

impl TapePage {
    pub fn is_busy(&self) -> bool {
        self.saving.is_some()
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
        return;
    }
    let l = app.lang;
    let all: Vec<u32> = CELLS.into_iter().filter(|c| app.engine.tunnel.affords(*c)).collect();
    // A small card: the grid of the live flow.
    let all = if all.is_empty() { vec![app.engine.tunnel.million_cells] } else { all };
    let quick = |c: &&u32| app.engine.tape_cost(app.tape.seconds, **c).seconds.is_none_or(|s| s < PATIENCE);
    let cells = app.tape.cells.filter(|c| all.contains(c)).unwrap_or_else(|| *all.iter().rev().find(quick).unwrap_or(&all[0]));
    let cost = app.engine.tape_cost(app.tape.seconds, cells);
    let obstacle = obstacle(app);
    let place = rect.center_bottom() - vec2(0.0, 72.0);
    let area = Area::new(Id::unique("record")).pivot(Align2::CENTER_BOTTOM).fixed_pos(place).constrain(false);
    let mut start = false;
    area.show(ui.ctx(), |ui| {
        box_frame().inner_margin(Margin::symmetric(18, 16)).show(ui, |ui| {
            ui.set_width(390.0);
            theme::heading(ui, l.t("Akışı kaydet", "Record the flow"));
            theme::note(ui, l.t("Akış şimdiki ayarlarla ince ağda hesaplanır, sonra takılmadan oynar.", "The flow is worked out on a fine grid as it is set up now, then plays without a hitch."));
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
            theme::row(ui, l.t("Yer", "Size"), megabytes(cost.bytes));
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

fn box_frame() -> Frame {
    Frame::new().fill(OVERLAY_FILL.to_opaque()).stroke(Stroke::new(1.0, theme::RULE)).corner_radius(8.0)
}

/// A length of time that is only an estimate.
fn about(l: Lang, seconds: f32) -> String {
    if seconds < 90.0 {
        return format!("{} {:.0} {}", l.t("yaklaşık", "about"), (seconds / 5.0).ceil() * 5.0, l.t("saniye", "seconds"));
    }
    let halves = (seconds / 30.0).round();
    let minutes = if halves < 20.0 && halves % 2.0 != 0.0 { format!("{:.1}", halves * 0.5) } else { format!("{:.0}", (halves * 0.5).round()) };
    format!("{} {minutes} {}", l.t("yaklaşık", "about"), l.t("dakika", "minutes"))
}

fn time_left(l: Lang, seconds: f32) -> String {
    let s = (seconds / 5.0).ceil() as u32 * 5;
    match (s / 60, s % 60) {
        (0, s) if l == Lang::Turkish => format!("yaklaşık {s} saniye kaldı"),
        (m, 0) if l == Lang::Turkish => format!("yaklaşık {m} dakika kaldı"),
        (m, s) if l == Lang::Turkish => format!("yaklaşık {m} dakika {s} saniye kaldı"),
        (0, s) => format!("about {s} s left"),
        (m, s) => format!("about {m} min {s} s left"),
    }
}

fn megabytes(bytes: u64) -> String {
    let mb = bytes as f32 / 1e6;
    if mb >= 1000.0 { format!("{:.1} GB", mb / 1000.0) } else { format!("{:.0} MB", mb.max(1.0)) }
}

// ---- meanwhile and afterwards ----

/// In place of the bar with the layers.
pub fn bar(app: &mut Studio, ui: &mut Ui, rect: Rect) {
    let width = (rect.width() - 32.0).clamp(300.0, 1100.0);
    let area = bar_area(rect);
    area.show(ui.ctx(), |ui| {
        box_frame().fill(OVERLAY_FILL).inner_margin(Margin::symmetric(14, 10)).show(ui, |ui| {
            ui.style_mut().wrap_mode = Some(TextWrapMode::Extend);
            ui.set_width(width - 28.0);
            ui.spacing_mut().item_spacing.x = 5.0;
            ui.spacing_mut().button_padding = vec2(9.0, 4.0);
            match &app.engine.deck {
                Deck::Taking(_) => taking(app, ui),
                Deck::Playing(_) => playing(app, ui),
                Deck::Live => {}
            }
        });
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
    let l = app.lang;
    let mut leave = false;
    ui.horizontal(|ui| {
        let Deck::Playing(p) = &mut app.engine.deck else { return };
        let label = if p.running { l.t("Duraklat", "Pause") } else { l.t("Sürdür", "Resume") };
        if theme::button(ui, label).on_hover_text("Space").clicked() {
            p.running ^= true;
        }
        ui.separator();
        ui.label(RichText::new(l.t("Hız", "Speed")).color(theme::MUTED));
        for (name, speed) in SPEEDS {
            if theme::toggle(ui, p.speed == speed, name).clicked() {
                p.speed = speed;
            }
        }
        ui.separator();
        let view = &mut app.engine.view;
        if theme::toggle(ui, view.smoke.on, l.t("Duman çizgileri", "Smoke lines")).clicked() {
            view.smoke.on ^= true;
        }
        let painted = view.body.color != BodyColor::Neutral;
        if theme::toggle(ui, painted, l.t("Yüzey basıncı", "Surface pressure")).clicked() {
            view.body.color = if painted { BodyColor::Neutral } else { BodyColor::Cp };
        }
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            leave = theme::button(ui, l.t("Canlıya dön", "Back to live")).clicked();
        });
    });
    if let Deck::Playing(p) = &mut app.engine.deck {
        timeline(ui, l, p);
    }
    if leave {
        app.leave_tape();
    }
}

fn timeline(ui: &mut Ui, l: Lang, p: &mut Playing) {
    let length = p.tape.seconds().max(1e-3);
    let response = track(ui, p.at / length, GO, true);
    if let Some(at) = response.interact_pointer_pos() {
        p.at = remap_clamp(at.x, response.rect.x_range(), 0.0..=length);
        // It follows the pointer instead of the clock.
        p.running &= !response.dragged();
    }
    theme::mark(ui, "recording", response.rect);
    // Round seconds below it, some four to ten of them.
    let step = [0.5, 1.0, 2.0, 5.0].into_iter().find(|s| length / s <= 7.0).unwrap_or(5.0);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 13.0), Sense::hover());
    let count = (length / step + 0.05) as u32;
    for i in 0..=count {
        let t = i as f32 * step;
        let last = i == count;
        let text = l.digits(format!("{t}")) + if i == 0 || last { " s" } else { "" };
        let align = if i == 0 { Align2::LEFT_TOP } else if length - t < 0.02 * length { Align2::RIGHT_TOP } else { Align2::CENTER_TOP };
        ui.painter().text(pos2(remap_clamp(t, 0.0..=length, rect.x_range()), rect.top()), align, text, FontId::proportional(12.0), theme::MUTED);
    }
}

/// How far something is, with a handle where it can be moved.
fn track(ui: &mut Ui, share: f32, color: Color32, handle: bool) -> Response {
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 18.0), if handle { Sense::click_and_drag() } else { Sense::hover() });
    let line = Rect::from_center_size(rect.center(), vec2(rect.width(), 5.0));
    let x = rect.left() + rect.width() * share.clamp(0.0, 1.0);
    ui.painter().rect_filled(line, 2.5, Color32::from_rgb(47, 61, 73));
    ui.painter().rect_filled(line.with_max_x(x), 2.5, color);
    if handle {
        let knob = Rect::from_center_size(pos2(x, rect.center().y), vec2(10.0, 16.0));
        ui.painter().rect(knob, 5.0, Color32::from_rgb(47, 61, 73), Stroke::new(1.3, theme::TEXT), StrokeKind::Middle);
    }
    response
}

/// The line at the top of the picture. Returns whether it has been written.
pub fn state_line(app: &Studio, ui: &Ui, rect: Rect) -> bool {
    let l = app.lang;
    let (title, text) = match &app.engine.deck {
        Deck::Live => return false,
        Deck::Taking(_) => (l.t("Kayıt hesaplanıyor.", "Computing the recording."), l.t("Resim hesapla birlikte ilerler", "The picture moves on with it")),
        Deck::Playing(_) => (l.t("Kayıt oynuyor.", "Playing the recording."), l.t("Kamera serbest: sürükleyerek çevresinde dönün", "The camera is free: drag to look around")),
    };
    let at = rect.left_top() + vec2(14.0, 11.0);
    let font = FontId::proportional(12.0);
    ui.painter().circle_filled(at + vec2(5.0, 7.5), 4.5, RED);
    let title = ui.painter().text(at + vec2(17.0, 0.0), Align2::LEFT_TOP, title, font.clone(), theme::TEXT);
    ui.painter().text(title.right_top() + vec2(5.0, 0.0), Align2::LEFT_TOP, text, font, theme::MUTED);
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
    let (mut save, mut video) = (false, false);
    let saved = app.tape.saved.as_ref().is_some_and(|s| Arc::ptr_eq(s, &tape));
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
    true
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
    if !app.tape.leaving {
        return;
    }
    let l = app.lang;
    let (mut save, mut leave, mut stay) = (false, false, false);
    Modal::new(Id::unique("leave recording")).show(ctx, |ui| {
        ui.set_width(380.0);
        theme::heading(ui, l.t("Kayıt saklansın mı?", "Keep the recording?"));
        ui.add_space(4.0);
        ui.label(l.t("Canlı akışa dönünce kayıt silinir.", "It is gone once you go back to live."));
        ui.add_space(8.0);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            save = theme::button(ui, l.t("Sakla ve dön", "Keep and go back")).clicked();
            leave = theme::button(ui, l.t("Saklamadan dön", "Go back without")).clicked();
            stay = theme::button(ui, l.t("Vazgeç", "Cancel")).clicked();
        });
    });
    if save || leave || stay {
        app.tape.leaving = false;
    }
    if leave || save && app.save_tape() {
        app.engine.go_live();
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

    pub fn leave_tape(&mut self) {
        let Deck::Playing(p) = &self.engine.deck else { return self.engine.go_live() };
        if self.tape.saved.as_ref().is_some_and(|s| Arc::ptr_eq(s, &p.tape)) {
            self.engine.go_live();
        } else {
            self.tape.leaving = true;
        }
    }

    /// A recording that came from a file has one.
    pub fn take_tape(&mut self, tape: Arc<Tape>) {
        self.engine.load_tape(tape.clone());
        self.note_saved(tape);
    }

    fn note_saved(&mut self, tape: Arc<Tape>) {
        self.tape.saved = Some(tape);
    }

    /// Ask for a name and write the file on a thread. Returns whether there was a name.
    pub fn save_tape(&mut self) -> bool {
        let Deck::Playing(p) = &self.engine.deck else { return false };
        let tape = p.tape.clone();
        let name = self.lang.name(&self.scene().name);
        let dialog = rfd::FileDialog::new().add_filter(self.lang.t("Kutta 3D kaydı", "Kutta 3D recording"), &[EXTENSION]).set_file_name(format!("{name}.{EXTENSION}"));
        let Some(path) = dialog.save_file() else { return false };
        self.write_tape(tape, path);
        true
    }

    /// The recording as it plays now, from the present camera or along the camera path.
    pub fn video_of_tape(&mut self) {
        let Deck::Playing(p) = &self.engine.deck else { return };
        let tape = p.tape.clone();
        self.start_video(|app, path| film::play(path, &tape, &app.extras(), &app.engine, &app.gpu_choice, app.lang));
    }

    pub fn write_tape(&mut self, tape: Arc<Tape>, path: std::path::PathBuf) {
        let extras = self.extras();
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
        match result {
            Ok(()) => {
                self.note_saved(tape);
                self.show_message(Message::new("Kayıt saklandı. Dosyayı pencereye bırakınca yeniden oynar.", "The recording was kept. Drop the file on the window to play it again."));
            }
            Err(e) => self.show_message(e),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn times_and_sizes_read_well() {
        let l = Lang::Turkish;
        assert_eq!([12.0, 88.0, 100.0, 141.0, 178.0, 3000.0].map(|s| about(l, s)), ["yaklaşık 15 saniye", "yaklaşık 90 saniye", "yaklaşık 1.5 dakika", "yaklaşık 2.5 dakika", "yaklaşık 3 dakika", "yaklaşık 50 dakika"]);
        assert_eq!([3.0, 60.0, 79.0].map(|s| time_left(l, s)), ["yaklaşık 5 saniye kaldı", "yaklaşık 1 dakika kaldı", "yaklaşık 1 dakika 20 saniye kaldı"]);
        assert_eq!([540_000_000, 1_080_000_000, 5].map(megabytes), ["540 MB", "1.1 GB", "1 MB"]);
    }
}
