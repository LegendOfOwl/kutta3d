//! Turbulent flow faster than sound around the rocket: what to calculate on the left (`controls`), the recording in the middle (`player`),
//! its numbers on the right (`numbers`). What goes on is known by `fast::Desk` in core; here it is shown and told what the user wants.

mod controls;
mod numbers;
mod player;

use crate::{
    panels::tape::Leave,
    shell::{app::Studio, theme},
};
use eframe::{egui::*, wgpu};
use k3d_core::{
    flow::{
        fast::{Card, Case, Desk, Level, SECONDS, State},
        tape::Tape,
    },
    project::{
        film,
        setup::{self, Extras},
    },
    text::Message,
};
use k3d_geom::{presets, scene::Scene};
use serde_json::{Value, json};
use std::sync::Arc;

pub struct Page {
    desk: Desk,
    mach: f64,
    alpha: f32,
    level: Level,
    /// Stands in while the scene is no rocket.
    ready_made: Arc<Scene>,
    /// The picture of the desk in the window, and which stage it shows.
    texture: Option<TextureId>,
    seen: u32,
    pixels: [u32; 2],
    /// Of the real thing in the recording, metres.
    length: f32,
}

impl Default for Page {
    fn default() -> Self {
        let ready_made = Arc::new(presets::get("rocket").unwrap_or_default());
        Page { desk: Desk::default(), mach: 2.0, alpha: 0.0, level: Level::Normal, ready_made, texture: None, seen: 0, pixels: [16, 16], length: 1.0 }
    }
}

/// What the controls ask for, and the length of the real thing in metres.
fn wanted(app: &Studio) -> (Case, f32) {
    let page = &app.shock_page.turbulent;
    let (scene, length) = if app.scene().is_led_by_rocket() {
        (app.history.scene.clone(), app.analysis.settings.chord_m)
    } else {
        (page.ready_made.clone(), setup::of_preset("rocket").setup.map_or(1.0, |s| s.real_chord))
    };
    (Case { scene, mach: page.mach, alpha: page.alpha }, length)
}

/// The desk with what it needs of the rest of the program.
fn at_desk<T>(app: &mut Studio, act: impl FnOnce(&mut Desk, Card) -> T) -> T {
    let window = app.render_state().clone();
    let card = Card { device: &window.device, queue: &window.queue, render: &app.engine.render };
    act(&mut app.shock_page.turbulent.desk, card)
}

pub fn open(app: &mut Studio, tape: Arc<Tape>) {
    if let Some(fast) = tape.about.fast {
        let page = &mut app.shock_page.turbulent;
        (page.mach, page.alpha, page.level) = (fast.mach, fast.alpha, fast.level);
    }
    app.shock_page.turbulent.length = wanted(app).1;
    at_desk(app, |desk, card| desk.open(card, tape));
}

/// Make a recording, after asking about one that would be lost.
fn make(app: &mut Studio) {
    if app.asks_before_leaving(Leave::Again) {
        return;
    }
    make_now(app, SECONDS);
}

fn make_now(app: &mut Studio, seconds: f32) {
    let (case, length) = wanted(app);
    let page = &mut app.shock_page.turbulent;
    page.length = length;
    let level = page.level;
    at_desk(app, |desk, card| desk.make(card, case, level, seconds));
}

/// Whatever is being made; what was there comes back.
fn give_up(app: &mut Studio) {
    at_desk(app, |desk, card| desk.give_up(card));
}

fn close(app: &mut Studio) {
    if !app.asks_before_leaving(Leave::Close) {
        app.shock_page.turbulent.desk.close();
    }
}

/// The question about the recording on screen is answered.
pub fn confirmed(app: &mut Studio, leave: Leave) {
    match leave {
        Leave::Again => make_now(app, SECONDS),
        Leave::Close => app.shock_page.turbulent.desk.close(),
        Leave::Live | Leave::Quit => {}
    }
}

/// The one that plays, whether its page is shown or not.
pub fn tape(app: &Studio) -> Option<Arc<Tape>> {
    app.shock_page.turbulent.desk.tape().cloned()
}

/// The recording on screen.
pub fn current(app: &Studio) -> Option<Arc<Tape>> {
    tape(app).filter(|_| is_shown(app))
}

pub fn is_shown(app: &Studio) -> bool {
    app.panels.shock && app.shock_page.recorded
}

/// Buffers are missing now, whoever asked for them. Only a recording without a file stays, as nothing else has it.
pub fn follow_memory(app: &mut Studio) {
    let desk = &app.shock_page.turbulent.desk;
    if !app.engine.out_of_memory || desk.is_empty() || desk.tape().is_some_and(|t| !app.tape.is_saved(t)) {
        return;
    }
    app.shock_page.turbulent.desk.close();
    app.engine.error = Some(Message::new("Ekran kartı belleği doldu. Daha kaba bir düzey seçin.", "The graphics card ran out of memory. Choose a coarser level."));
}

/// Before the window is drawn. Returns whether another picture is wanted soon.
fn follow(app: &mut Studio, seconds: f32) -> bool {
    let again = at_desk(app, |desk, card| desk.tick(card, seconds));
    if let Some(e) = app.shock_page.turbulent.desk.error.take() {
        app.show_message(e);
    }
    let window = app.render_state().clone();
    let page = &mut app.shock_page.turbulent;
    let (stage, [w, h]) = (page.desk.stage, page.pixels);
    let mut fits = true;
    if let Some((render, ..)) = page.desk.picture() {
        let resized = render.resize(w, h);
        if resized || page.seen != stage {
            let mut painter = window.renderer.write();
            match page.texture {
                Some(t) => painter.update_egui_texture_from_wgpu_texture(&window.device, render.output(), wgpu::FilterMode::Linear, t),
                None => page.texture = Some(painter.register_native_texture(&window.device, render.output(), wgpu::FilterMode::Linear)),
            }
        }
        if page.seen != stage {
            page.seen = stage;
            fits = false;
        }
    }
    if !fits && let Some(whole) = page.desk.whole_view()
        && let Some((_, camera, _)) = page.desk.picture()
    {
        // It was chosen for another window.
        *camera = whole;
    }
    again || !fits
}

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let seconds = ui.input(|i| i.unstable_dt);
    let again = follow(app, seconds);
    let frame = theme::frame();
    Panel::left("fast left").exact_size(theme::SIDE_PANEL_WIDTH).resizable(false).frame(frame).show(ui, |ui| {
        ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| controls::show(app, ui));
    });
    Panel::right("fast right").exact_size(theme::SIDE_PANEL_WIDTH).resizable(false).frame(frame).show(ui, |ui| {
        ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| numbers::show(app, ui));
    });
    CentralPanel::default().frame(Frame::NONE).show(ui, |ui| player::show(app, ui));
    if again {
        ui.ctx().request_repaint();
    }
}

/// Returns whether the key was used.
pub fn shortcut(app: &mut Studio, key: Key) -> bool {
    let shown = is_shown(app);
    let State::Playing(p) = &mut app.shock_page.turbulent.desk.state else { return false };
    let to = |at: f32, by: f32| (at + by).clamp(0.0, p.show.tape.seconds());
    match key {
        _ if !shown => return false,
        Key::Space => p.running ^= true,
        Key::Period => p.at = 0.0,
        Key::ArrowLeft => p.at = to(p.at, -1.0),
        Key::ArrowRight => p.at = to(p.at, 1.0),
        _ => return false,
    }
    true
}

/// What its file holds besides the recording: the size of the real thing, and nothing of the tunnel.
pub fn extras(app: &Studio, tape: &Tape) -> Extras {
    let alpha = tape.about.fast.map_or(0.0, |f| f.alpha);
    let mut setup = setup::of_preset("rocket").setup.unwrap_or_default();
    (setup.real_chord, setup.alpha) = (app.shock_page.turbulent.length, alpha);
    Extras { setup: Some(setup), ..Default::default() }
}

/// Have the recording written as a video, as it is shown now.
pub fn video(app: &mut Studio) {
    let State::Playing(p) = &app.shock_page.turbulent.desk.state else { return };
    let (tape, view, camera) = (p.show.tape.clone(), p.show.view.clone(), p.show.camera);
    app.start_video(|app, path| film::play(path, &tape, &extras(app, &tape), (&view, &camera), &app.gpu_choice, app.lang));
}

/// `fast LEVEL SECONDS MACH ANGLE`.
pub fn start_scripted(app: &mut Studio, level: Level, seconds: f32, mach: f64, alpha: f32) {
    super::show_page(app, true);
    let page = &mut app.shock_page.turbulent;
    (page.level, page.mach, page.alpha) = (level, mach, alpha);
    if seconds > 0.0 {
        make_now(app, seconds);
    }
}

pub fn is_busy(app: &Studio) -> bool {
    app.shock_page.turbulent.desk.is_busy()
}

pub fn state(app: &Studio) -> Value {
    let page = &app.shock_page.turbulent;
    let what = match &page.desk.state {
        State::Empty => json!("empty"),
        State::Preparing(..) => json!("preparing"),
        State::Taking(run) => json!({ "taking": format!("{:?}", run.phase()), "left": run.left() }),
        State::Playing(p) => json!({ "playing": p.at, "running": p.running, "seconds": p.show.tape.seconds(), "bytes": p.show.tape.size(), "fast": p.show.tape.about.fast }),
    };
    json!({ "mach": page.mach, "alpha": page.alpha, "level": page.level, "desk": what })
}
