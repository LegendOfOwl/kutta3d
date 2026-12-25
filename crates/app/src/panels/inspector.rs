//! Parameters of the selected object.

use crate::{
    areas,
    shell::{
        actions::Edit,
        app::Studio,
        gizmo::Tool,
        theme::{self, DEGREES, PLAIN, Unit},
    },
};
use k3d_core::{
    project::section::{self, Section},
    text::Lang,
};
use eframe::egui::*;
use k3d_geom::scene::{Object, Shape as Body};

/// Limits for typed positions and angles. Without them 1e39 would become infinity.
const FARTHEST: f32 = 1000.0;
const MOST_DEGREES: f32 = 3600.0;

pub fn show(app: &mut Studio, ui: &mut Ui, index: usize) {
    // Keeps the object readable while `app` changes. Widgets change a copy of the values; differences
    // then go through the undo history.
    let scene = app.history.scene.clone();
    let object = &scene.objects[index];
    if !areas::fields(app, ui, index, object) {
        section_row(app, ui, object);
        let mut shape = object.shape.clone();
        if shape_fields(&mut shape, ui, app.lang) {
            app.edit(Edit::Shape, |s| s.objects[index].shape = shape);
        }
        if matches!(object.shape, Body::Windmill { .. }) {
            spin(app, ui, index, object.spin);
            theme::note(ui, app.lang.t(
                "Palları akışın içinde gerçekten döner: iz ve uç girdapları için. Çözücü yalnız yavaş dönüşe izin verir (uç hızı rüzgârın yaklaşık 1,35 katı), bu yüzden itki üretmez. İtki ve güç için Pervane'yi kullanın.",
                "Its blades really turn in the flow: for the wake and the tip vortices. The solver allows only a slow turn (tip speed about 1.35 times the wind), so it gives no thrust. For thrust and power use Propeller.",
            ));
        }
    }
}

/// Below headings: what the shape has besides, name and place.
pub fn more(app: &mut Studio, ui: &mut Ui, index: usize) {
    let l = app.lang;
    let scene = app.history.scene.clone();
    let object = &scene.objects[index];
    areas::more_fields(app, ui, index, object);
    // Another object may be chosen by now.
    let Some(object) = app.scene().objects.get(index).cloned() else { return };
    if theme::fold(ui, &mut app.open, "place", l.t("Konum ve yön", "Position and rotation"), l.t("Taşı, döndür, ad, renk", "Move, rotate, name, colour")) {
        identity(app, ui, index, &object);
        tools(app, ui);
        pose(app, ui, &object);
        if object.spin != 0.0 && areas::may_spin(&object.shape) && !matches!(object.shape, Body::Windmill { .. }) {
            spin(app, ui, index, object.spin);
        }
    }
}

/// What the mouse does with the object in the picture.
fn tools(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        for (tool, text, key) in [
            (Tool::Select, l.t("Seç", "Select"), "Esc"),
            (Tool::Move, l.t("Taşı", "Move"), "W"),
            (Tool::Rotate, l.t("Döndür", "Rotate"), "E"),
            (Tool::Scale, l.t("Ölçekle", "Scale"), "R"),
        ] {
            if theme::toggle(ui, app.tool == tool, text).on_hover_text(key).clicked() {
                app.tool = tool;
            }
        }
    });
}

fn identity(app: &mut Studio, ui: &mut Ui, index: usize, object: &Object) {
    let l = app.lang;
    ui.horizontal(|ui| {
        let width = ui.available_width() - 60.0;
        let field = ui.add(TextEdit::singleline(&mut app.name_input).id_salt("object name").desired_width(width));
        let typed = app.name_input.trim().to_string();
        if field.lost_focus() && !typed.is_empty() && typed != l.name(&object.name) {
            app.edit(Edit::Cosmetic, |s| s.objects[index].name = typed);
        }
        let mut color = object.color;
        let picker = ui.color_edit_button_rgb(&mut color).on_hover_text(l.t("Renk", "Colour"));
        if picker.changed() {
            app.edit(Edit::Cosmetic, |s| {
                s.objects[index].color = color;
                // Someone who picks a colour wants to see it.
                s.objects[index].own_colors = false;
            });
        }
    });
    if matches!(&object.shape, Body::Model { mesh, .. } if mesh.has_materials()) {
        let mut own = object.own_colors;
        let help = l.t("Dosyadaki malzeme renkleri. Kapalıyken model yukarıdaki tek renkte çizilir.", "The materials of the file. When off, the model is drawn in the one colour above.");
        if theme::checkbox(ui, &mut own, l.t("Kendi renkleri", "Its own colours")).on_hover_text(help).changed() {
            app.edit(Edit::Cosmetic, |s| s.objects[index].own_colors = own);
        }
    }
}

/// The section of a prism, which has one along its whole width.
fn section_row(app: &mut Studio, ui: &mut Ui, object: &Object) {
    let l = app.lang;
    if section::profile_of(&object.shape, Section::Root).is_none() {
        return;
    }
    theme::caption(ui, l.t("Kesit", "Section"));
    ui.horizontal(|ui| {
        naca_code(app, ui, "NACA", l.t("özel", "custom"));
        if theme::button(ui, l.t("Düzenle", "Edit")).clicked() {
            app.open_section_editor(Section::Root);
        }
    });
}

/// Name and field of the code of the chosen section. `hint` stands there while it has none.
pub fn naca_code(app: &mut Studio, ui: &mut Ui, name: &str, hint: &str) {
    ui.label(name);
    let help = app.lang.t("Dört veya beş rakam. Tab sıradaki kesite geçer.", "Four or five digits. Tab goes to the next one.");
    naca_field(app, ui, hint, 62.0).on_hover_text(help);
}

pub fn naca_field(app: &mut Studio, ui: &mut Ui, hint: &str, width: f32) -> Response {
    let edit = TextEdit::singleline(&mut app.naca_input).id_salt("naca").desired_width(width);
    let field = ui.add(edit.hint_text(hint));
    theme::mark(ui, "naca field", field.rect);
    if field.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter)) {
        app.apply_naca();
    }
    field
}

fn shape_fields(shape: &mut Body, ui: &mut Ui, l: Lang) -> bool {
    theme::caption(ui, l.t("Biçim", "Shape"));
    let length = l.t("Uzunluk", "Length");
    let diameter = l.t("Çap", "Diameter");
    match shape {
        Body::Prism { chord, width, round, .. } => theme::sliders(
            ui,
            vec![
                (l.t("Veter", "Chord"), chord, 0.1..=8.0, PLAIN),
                (l.t("Genişlik", "Width"), width, 0.05..=12.0, PLAIN),
                (l.t("Yuvarlatma", "Rounding"), round, 0.0..=1.0, PLAIN),
            ],
        ),
        Body::Ellipsoid { size } | Body::Box { size } => theme::sliders(
            ui,
            vec![
                (length, &mut size.x, 0.05..=12.0, PLAIN),
                (l.t("Yükseklik", "Height"), &mut size.y, 0.05..=6.0, PLAIN),
                (l.t("Genişlik", "Width"), &mut size.z, 0.05..=12.0, PLAIN),
            ],
        ),
        Body::Cylinder { d, len } => {
            theme::sliders(ui, vec![(diameter, d, 0.05..=6.0, PLAIN), (length, len, 0.1..=12.0, PLAIN)])
        }
        Body::Fuselage { length: len, diameter: d, nose, tail } => theme::sliders(
            ui,
            vec![
                (length, len, 0.3..=16.0, PLAIN),
                (diameter, d, 0.05..=4.0, PLAIN),
                (l.t("Burun payı", "Nose share"), nose, 0.05..=0.6, PLAIN),
                (l.t("Kuyruk payı", "Tail share"), tail, 0.05..=0.8, PLAIN),
            ],
        ),
        Body::Windmill { diameter: d, blades, chord, pitch_deg, hub } => {
            let mut count = *blades as f32;
            let whole = Unit { decimals: 0, ..PLAIN };
            let changed = theme::sliders(
                ui,
                vec![
                    (diameter, d, 0.2..=6.0, PLAIN),
                    (l.t("Pal sayısı", "Blades"), &mut count, 1.0..=8.0, whole),
                    (l.t("Pal veteri", "Blade chord"), chord, 0.05..=1.0, PLAIN),
                    (l.t("Hatve açısı", "Pitch angle"), pitch_deg, 0.0..=60.0, DEGREES),
                    (l.t("Göbek çapı", "Hub diameter"), hub, 0.05..=1.5, PLAIN),
                ],
            );
            *blades = count.round() as u32;
            changed
        }
        Body::Model { size, up_z, shell, .. } => {
            let mut changed = theme::sliders(ui, vec![(l.t("Boyut", "Size"), size, 0.1..=12.0, PLAIN)]);
            changed |= ui.checkbox(up_z, l.t("Dosyada z yukarı", "z is up in the file")).changed();
            changed |=
                ui.checkbox(shell, l.t("Açık yüzey, ince kabuk yap", "Open surface, treat as thin shell")).changed();
            changed
        }
        // The others have fields of their own, see `areas`.
        _ => false,
    }
}

fn pose(app: &mut Studio, ui: &mut Ui, object: &Object) {
    let l = app.lang;
    let (mut pose, angles) = object.pose_at(app.engine.playhead);
    let old = pose;
    vector_row(ui, l.t("Konum", "Position"), pose.pos.as_mut(), 0.01, FARTHEST, "");
    vector_row(ui, l.t("Dönme", "Rotation"), pose.rot.as_mut(), 0.5, MOST_DEGREES, "°");
    theme::slider(ui, l.t("Ölçek", "Scale"), &mut pose.scale, 0.1..=5.0, PLAIN);
    if pose != old {
        app.set_pose(pose, angles);
    }
}

/// Label and three number fields from `-limit` to `limit`.
fn vector_row(ui: &mut Ui, name: &str, values: &mut [f32; 3], speed: f64, limit: f32, suffix: &str) {
    ui.horizontal(|ui| {
        theme::label_cell(ui, name, 62.0);
        ui.spacing_mut().item_spacing.x = 4.0;
        let width = (ui.available_width() - 8.0) / 3.0;
        let height = ui.spacing().interact_size.y;
        for (axis, value) in ["x", "y", "z"].into_iter().zip(values) {
            let field = DragValue::new(value).speed(speed).max_decimals(2).suffix(suffix).update_while_editing(false).custom_parser(theme::parse_number);
            // An imported scene may be outside; leave it alone until someone edits the number.
            let field = field.range(-limit..=limit).clamp_existing_to_range(false);
            let place = ui.add_sized([width, height], field).on_hover_text(axis).rect;
            theme::mark(ui, &format!("{name} {axis}"), place);
        }
    });
}

fn spin(app: &mut Studio, ui: &mut Ui, index: usize, mut spin: f32) {
    let l = app.lang;
    theme::caption(ui, l.t("Dönüş", "Spin"));
    if theme::slider(ui, l.t("Devir/sn", "Turns/s"), &mut spin, -2.0..=2.0, PLAIN) {
        app.edit(Edit::Pose, |s| {
            s.objects[index].spin = spin;
            // Without a loop there is no animation time.
            if spin != 0.0 && s.loop_len <= 0.0 {
                s.loop_len = 1.0 / spin.abs().max(0.05);
            }
        });
    }
}
