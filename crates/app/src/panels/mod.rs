//! The panels around the picture.

pub mod analysis;
pub mod bars;
pub mod camera;
pub mod dialogs;
mod inspector;
mod layers;
pub mod measure;
pub mod rotor;
mod scene;
mod solver;
pub mod stations;

use crate::{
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

/// Group digits so that large numbers can be read: 100 000.
pub fn grouped(value: f32) -> String {
    let digits = format!("{:.0}", value.abs());
    let mut out = String::new();
    for (i, digit) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i).is_multiple_of(3) {
            out.push('\u{2009}');
        }
        out.push(digit);
    }
    if value < 0.0 { format!("−{out}") } else { out }
}

#[cfg(test)]
mod tests {
    #[test]
    fn digits_in_threes() {
        let plain = |v| super::grouped(v).replace('\u{2009}', " ");
        assert_eq!(plain(100_000.0), "100 000");
        assert_eq!(plain(999.0), "999");
        assert_eq!(plain(1_234_567.0), "1 234 567");
    }
}
