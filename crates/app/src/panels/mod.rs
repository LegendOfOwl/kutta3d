//! The panels around the picture and the windows over it, for any kind of model: bars, scene and inspector on the
//! left with layers and tunnel, measurements on the right, the frame of the analysis window, dialogs.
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

use crate::shell::{
    app::{LeftTab, Studio},
    theme,
};
use eframe::egui::*;

/// The left panel with its three tabs.
pub fn left(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal(|ui| {
        for (tab, name) in [
            (LeftTab::Model, l.t("Model", "Model")),
            (LeftTab::Layers, l.t("Görünüm", "Layers")),
            (LeftTab::Solver, l.t("Tünel", "Tunnel")),
        ] {
            if theme::toggle(ui, app.left_tab == tab, name).clicked() {
                app.left_tab = tab;
            }
        }
        if collapse_button(ui, "‹", l.t("Paneli gizle", "Hide panel")) {
            app.panels.left = false;
        }
    });
    ui.separator();
    ScrollArea::vertical().id_salt("left panel").auto_shrink([false, false]).show(ui, |ui| match app.left_tab {
        LeftTab::Model => scene::show(app, ui),
        LeftTab::Layers => layers::show(app, ui),
        LeftTab::Solver => solver::show(app, ui),
    });
}

fn collapse_button(ui: &mut Ui, arrow: &str, help: &str) -> bool {
    ui.with_layout(Layout::right_to_left(Align::Center), |ui| ui.small_button(arrow).on_hover_text(help).clicked())
        .inner
}
