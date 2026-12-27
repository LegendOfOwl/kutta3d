//! The start screen, the panels around the picture and the windows over it, for any kind of model: the bar at the top,
//! flight and object on the left with scene, tunnel and layers below them, measurements on the right, the frame of the
//! analysis window, dialogs.
//!
//! What only a wing, a rotor or a rocket has stands in `areas`.

pub mod analysis;
pub mod bars;
pub mod camera;
pub mod dialogs;
pub mod inspector;
mod layers;
pub mod measure;
pub mod plot;
mod scene;
pub mod section_editor;
mod solver;
pub mod start;
pub mod player;
pub mod tape;

use crate::shell::{app::Studio, theme};
use eframe::egui::*;

/// The left panel: the few things one changes most, and headings for all others.
pub fn left(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ScrollArea::vertical().id_salt("left panel").auto_shrink([false, false]).show(ui, |ui| {
        tape::settings_note(app, ui);
        ui.add_enabled_ui(app.engine.is_live(), |ui| settings(app, ui));
        if theme::fold(ui, &mut app.open, "view", l.t("Görünüm", "View"), l.t("Katmanlar, renkler, kamera, video", "Layers, colours, camera, video")) {
            layers::show(app, ui);
        }
    });
}

/// What decides about the flow.
fn settings(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    scene::flight(app, ui);
    let index = app.selected;
    if app.scene().objects.len() > 1 {
        theme::caption(ui, l.t("Nesneler", "Objects"));
        scene::object_list(app, ui);
    }
    if let Some(index) = index {
        inspector::show(app, ui, index);
    }
    ui.add_space(12.0);
    if let Some(index) = app.selected {
        inspector::more(app, ui, index);
    }
    let many = l.t("Ekle, gizle, sil", "Add, hide, delete");
    if theme::fold(ui, &mut app.open, "objects", l.t("Sahne", "Scene"), many) {
        scene::objects(app, ui);
    }
    if theme::fold(ui, &mut app.open, "tunnel", l.t("Tünel", "Tunnel"), l.t("Hücre sayısı, türbülans, zemin", "Cells, turbulence, ground")) {
        solver::show(app, ui);
        ui.separator();
        bars::status(app, ui);
    }
}

fn collapse_button(ui: &mut Ui, arrow: &str, help: &str) -> bool {
    ui.with_layout(Layout::right_to_left(Align::Center), |ui| ui.small_button(arrow).on_hover_text(help).clicked())
        .inner
}
