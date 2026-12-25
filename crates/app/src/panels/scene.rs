//! The flight and the objects, in the left panel.

use super::measure;
use crate::shell::{
    actions::Edit,
    app::Studio,
    import::How,
    theme,
};
use k3d_core::{
    project::{objects, setup::ALPHA_LIMIT},
    text::Lang,
};
use eframe::egui::*;

/// Angle and speed.
pub fn flight(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal(|ui| {
        theme::caption(ui, l.t("Uçuş", "Flight"));
        if super::collapse_button(ui, "‹", l.t("Paneli gizle", "Hide panel")) {
            app.panels.left = false;
        }
    });
    let mut alpha = app.engine.alpha;
    let range = -ALPHA_LIMIT..=ALPHA_LIMIT;
    if theme::slider(ui, l.t("Hücum açısı", "Angle of attack"), &mut alpha, range, theme::DEGREES) {
        app.choose_alpha(alpha);
    }
    measure::real_speed(app, ui);
}

/// All objects, and what else belongs to the scene as a whole.
pub fn objects(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    if app.scene().objects.len() == 1 {
        object_list(app, ui);
    }
    add_menu(app, ui);
    let mut beta = app.engine.beta;
    if theme::slider(ui, l.t("Yan kayma", "Sideslip"), &mut beta, -20.0..=20.0, theme::DEGREES) {
        app.set_beta(beta);
    }
}

pub fn object_list(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let objects: Vec<(String, bool)> = app.scene().objects.iter().map(|o| (o.name.clone(), o.visible)).collect();
    for (i, (name, was_visible)) in objects.into_iter().enumerate() {
        ui.push_id(i, |ui| {
            ui.horizontal(|ui| {
                let mut visible = was_visible;
                let help = l.t("Akışta ve görüntüde", "In the flow and in the picture");
                if ui.checkbox(&mut visible, "").on_hover_text(help).changed() {
                    app.edit(Edit::Pose, |s| s.objects[i].visible = visible);
                }
                let selected = app.selected == Some(i);
                let width = ui.available_width() - if selected { 30.0 } else { 0.0 };
                let label = Button::selectable(selected, l.name(&name)).truncate();
                let layout = Layout::left_to_right(Align::Center);
                let row = ui.allocate_ui_with_layout(vec2(width, 23.0), layout, |ui| ui.add(label)).inner;
                if row.clicked() {
                    app.select(Some(i));
                }
                if selected {
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if ui.small_button("×").on_hover_text(l.t("Nesneyi sil", "Delete object")).clicked() {
                            app.remove_object(i);
                        }
                    });
                }
            });
        });
    }
}

fn add_menu(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.menu_button(l.t("Nesne ekle", "Add object"), |ui| {
        ui.set_min_width(180.0);
        for name in objects::NEW {
            if ui.button(l.name(name)).clicked() {
                app.add_objects(objects::new_objects(name, app.scene(), &app.analysis.settings));
            }
        }
        ui.separator();
        if ui.button(l.t("Model veya kesit dosyası…", "Model or outline file…")).clicked() {
            app.open_dialog(How::Add);
        }
        ui.label(RichText::new(drop_hint(l)).size(12.0).color(theme::MUTED));
    });
}

fn drop_hint(l: Lang) -> &'static str {
    l.t("Dosyaları pencereye de bırakabilirsiniz.", "You can also drop files on the window.")
}

