//! The model tab: preset, objects, flow angle, and the selected object.

use super::inspector;
use crate::{
    actions::{ALPHA_LIMIT, Edit},
    app::{Replace, Studio},
    i18n::Lang,
    theme,
};
use eframe::egui::*;
use glam::Vec3;
use k3d_geom::{
    presets,
    scene::{Object, Shape as Body},
};

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    preset_choice(app, ui);
    theme::caption(ui, l.t("Nesneler", "Objects"));
    object_list(app, ui);
    add_menu(app, ui);
    ui.separator();
    theme::caption(ui, l.t("Akış yönü", "Flow direction"));
    let mut alpha = app.engine.alpha;
    let range = -ALPHA_LIMIT..=ALPHA_LIMIT;
    if theme::slider(ui, l.t("Hücum açısı", "Angle of attack"), &mut alpha, range, theme::DEGREES) {
        app.choose_alpha(alpha);
    }
    let mut beta = app.engine.beta;
    if theme::slider(ui, l.t("Yan kayma", "Sideslip"), &mut beta, -20.0..=20.0, theme::DEGREES) {
        app.set_beta(beta);
    }
    if let Some(index) = app.selected {
        ui.separator();
        inspector::show(app, ui, index);
    }
}

fn preset_choice(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    theme::caption(ui, l.t("Hazır sahne", "Preset"));
    let current = app.scene().name.clone();
    let combo = ComboBox::from_id_salt("preset").width(ui.available_width()).height(320.0);
    let response = combo.selected_text(l.name(&current)).show_ui(ui, |ui| {
        for name in presets::NAMES {
            if theme::toggle(ui, name == current, l.name(name)).clicked() {
                app.replace_scene(Replace::Preset(name.into()));
            }
        }
    });
    theme::mark(ui, "preset", response.response.rect);
}

fn object_list(app: &mut Studio, ui: &mut Ui) {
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
        for name in ["wing", "sphere", "box", "cylinder", "fuselage", "propeller"] {
            if ui.button(l.name(name)).clicked() {
                let mut objects = new_objects(name);
                fit_rotor(app, &mut objects);
                app.add_objects(objects);
            }
        }
        ui.separator();
        if ui.button(l.t("Model veya kesit dosyası…", "Model or outline file…")).clicked() {
            app.open_dialog(crate::import::How::Add);
        }
        ui.label(RichText::new(drop_hint(l)).size(12.0).color(theme::MUTED));
    });
}

/// A propeller that comes into a scene gets a size and a rotation that suit it, and a place in front of the wing.
fn fit_rotor(app: &Studio, objects: &mut [Object]) {
    let scene = app.scene();
    let metres = crate::rotor::metres(app.analysis.settings.chord_m, scene.reference().chord);
    for o in objects {
        let Body::Rotor(p) = &mut o.shape else { continue };
        if scene.has_wing() {
            let k = 1.4 * scene.reference().chord / p.diameter;
            (p.diameter, p.chord, p.pitch) = (p.diameter * k, p.chord * k, p.pitch * k);
        }
        if let Some((lo, hi)) = scene.bounds() {
            o.base.pos = Vec3::new(lo.x - 0.25 * p.diameter, 0.5 * (lo.y + hi.y), 0.5 * (lo.z + hi.z));
        }
        p.rpm = crate::rotor::sensible_rpm(p, metres, app.analysis.settings.speed);
    }
}

fn drop_hint(l: Lang) -> &'static str {
    l.t("Dosyaları pencereye de bırakabilirsiniz.", "You can also drop files on the window.")
}

fn new_objects(name: &str) -> Vec<Object> {
    match name {
        "box" => vec![Object::new(name, Body::Box { size: Vec3::new(1.0, 0.4, 1.0) })],
        "fuselage" => {
            let shape = Body::Fuselage { length: 4.0, diameter: 0.5, nose: 0.25, tail: 0.35 };
            vec![Object::new(name, shape)]
        }
        _ => presets::get(name).map(|s| s.objects).unwrap_or_default(),
    }
}
