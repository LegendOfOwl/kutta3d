//! Exact camera placement, a path through saved positions, and videos along it.

use crate::shell::{
    app::Studio,
    theme::{self, DEGREES, LOG, PLAIN},
};
use k3d_core::project::{
    camera_path::{CameraKey, camera_at},
    film,
};
use eframe::egui::*;
use k3d_render::PITCH_LIMIT;
use std::time::Instant;

/// Seconds between a new key and the one before.
const KEY_SPACING: f32 = 3.0;

#[derive(Default)]
pub struct CameraPath {
    pub keys: Vec<CameraKey>,
    /// When playing began.
    playing: Option<Instant>,
}

impl CameraPath {
    pub fn new(keys: Vec<CameraKey>) -> Self {
        CameraPath { keys, playing: None }
    }
}

/// Moves the camera while the path plays. Returns whether it does.
pub fn follow_path(app: &mut Studio) -> bool {
    let Some(start) = app.camera_path.playing else { return false };
    let t = start.elapsed().as_secs_f32();
    let keys = &app.camera_path.keys;
    let (Some(camera), Some(last)) = (camera_at(keys, t, true), keys.last()) else {
        app.camera_path.playing = None;
        return false;
    };
    if t > last.t {
        app.camera_path.playing = None;
    }
    app.engine.camera = camera;
    true
}

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let id = ui.make_persistent_id("camera settings");
    collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, false)
        .show_header(ui, |ui| ui.label(l.t("Kamera", "Camera")))
        .body(|ui| {
            numbers(app, ui);
            path(app, ui);
        });
}

fn numbers(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let before = CameraKey::of(&app.engine.camera, 0.0);
    let mut k = before;
    let limit = PITCH_LIMIT.to_degrees();
    theme::slider(ui, l.t("Yön", "Heading"), &mut k.yaw, -180.0..=180.0, DEGREES);
    theme::slider(ui, l.t("Yükseliş", "Elevation"), &mut k.pitch, -limit..=limit, DEGREES);
    theme::slider(ui, l.t("Yatıklık", "Roll"), &mut k.roll, -45.0..=45.0, DEGREES);
    theme::slider(ui, l.t("Uzaklık", "Distance"), &mut k.dist, 0.1..=60.0, LOG);
    theme::slider(ui, l.t("Görüş açısı", "Field of view"), &mut k.fov, 8.0..=90.0, DEGREES);
    for (axis, name) in ["x", "y", "z"].into_iter().enumerate() {
        let label = format!("{} {name}", l.t("Hedef", "Target"));
        theme::slider(ui, &label, &mut k.target[axis], -10.0..=10.0, PLAIN);
    }
    if k != before {
        app.camera_path.playing = None;
        app.engine.camera = k.camera();
    }
}

fn path(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    theme::caption(ui, l.t("Kamera yolu", "Camera path"));
    let now = app.engine.camera;
    let p = &mut app.camera_path;
    let (mut remove, mut show) = (None, None);
    for (i, key) in p.keys.iter_mut().enumerate() {
        ui.push_id(i, |ui| {
            ui.horizontal(|ui| {
                ui.add(DragValue::new(&mut key.t).range(0.0..=600.0).speed(0.05).fixed_decimals(1).suffix(" s").custom_parser(theme::parse_number));
                if ui.button(l.t("Git", "Go")).clicked() {
                    show = Some(key.camera());
                }
                if ui.button(l.t("Güncelle", "Update")).clicked() {
                    *key = CameraKey::of(&now, key.t);
                }
                if ui.button("×").clicked() {
                    remove = Some(i);
                }
            });
        });
    }
    if let Some(i) = remove {
        p.keys.remove(i);
    }
    // Sorting under the pointer would swap the value being dragged.
    if !ui.input(|i| i.pointer.any_down()) {
        p.keys.sort_by(|a, b| a.t.total_cmp(&b.t));
    }
    let mut record = false;
    ui.horizontal_wrapped(|ui| {
        if theme::button(ui, l.t("Anahtar ekle", "Add key")).clicked() {
            let mut key = CameraKey::of(&now, p.keys.last().map_or(0.0, |k| k.t + KEY_SPACING));
            if let Some(last) = p.keys.last() {
                // Go on turning instead of spinning back the long way.
                key.yaw += ((last.yaw - key.yaw) / 360.0).round() * 360.0;
            }
            p.keys.push(key);
        }
        let ready = p.keys.len() > 1;
        let text = if p.playing.is_some() { l.t("Durdur", "Stop") } else { l.t("Oynat", "Play") };
        if theme::button_if(ui, ready, text).clicked() {
            p.playing = if p.playing.is_some() { None } else { Some(Instant::now()) };
        }
        record = theme::button_if(ui, ready && film::has_ffmpeg(), l.t("Video kaydet", "Save video"))
            .on_disabled_hover_text(l.t(
                "En az iki anahtar ve bilgisayarda kurulu ffmpeg gerekir.",
                "Needs at least two keys and ffmpeg on this computer.",
            ))
            .clicked();
    });
    if let Some(camera) = show {
        app.camera_path.playing = None;
        app.engine.camera = camera;
    }
    if record {
        app.record_video();
    }
}
