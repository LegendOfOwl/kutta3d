//! Parameters of the selected object.

use crate::{
    actions::Edit,
    app::Studio,
    i18n::Lang,
    panels::stations::{self, Picked},
    section_editor::{self, Section},
    theme::{self, DEGREES, PLAIN, Unit},
};
use eframe::egui::*;
use k3d_geom::{
    scene::{Object, Shape as Body},
    wing::{Control, WingParams},
};
use std::ops::RangeInclusive;

const MAX_CONTROLS: usize = 6;
/// Limits for typed positions and angles. Without them 1e39 would become infinity.
const FARTHEST: f32 = 1000.0;
const MOST_DEGREES: f32 = 3600.0;

pub fn show(app: &mut Studio, ui: &mut Ui, index: usize) {
    // Keeps the object readable while `app` changes. Widgets change a copy of the values; differences
    // then go through the undo history.
    let scene = app.history.scene.clone();
    let object = &scene.objects[index];
    identity(app, ui, index, object);
    if matches!(object.shape, Body::Rotor(_)) {
        super::rotor::fields(app, ui, index);
        return pose(app, ui, object);
    }
    sections(app, ui, object);
    let mut shape = object.shape.clone();
    let mut picked = Picked { station: app.station, ..Default::default() };
    if shape_fields(&mut shape, ui, app.lang, &mut picked) {
        app.edit(Edit::Shape, |s| s.objects[index].shape = shape);
    }
    if picked.renumbered && picked.station.is_none() {
        // What the editor shows may be gone.
        app.section_editor = None;
    }
    if picked.open || picked.renumbered || picked.station != app.station {
        app.choose_station(picked.station, picked.open);
    }
    if let Body::Wing(wing) = &object.shape {
        deflections(app, ui, object, wing);
        control_layout(app, ui, index, wing);
    }
    pose(app, ui, object);
    if object.spin != 0.0 {
        spin(app, ui, index, object.spin);
    }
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

/// NACA code and the buttons that open the section editor.
fn sections(app: &mut Studio, ui: &mut Ui, object: &Object) {
    let l = app.lang;
    if section_editor::profile_of(&object.shape, Section::Root).is_none() {
        return;
    }
    theme::caption(ui, l.t("Kesit", "Section"));
    let is_wing = matches!(object.shape, Body::Wing(_));
    ui.horizontal(|ui| {
        let mut hint = l.t("özel", "custom");
        match (&object.shape, app.station) {
            (Body::Wing(wing), station) if !wing.breaks.is_empty() => {
                let shown = app.section_editor.as_ref().map_or(station.unwrap_or(0), |e| stations::station_of(wing, e.section));
                if shown.checked_sub(1).and_then(|i| wing.breaks.get(i)).is_some_and(|b| b.section.is_none()) {
                    hint = l.t("karma", "blend");
                }
                ui.label(format!("NACA, {}", stations::name(wing, shown, l)))
            }
            _ => ui.label("NACA"),
        };
        let help =
            l.t("Dört veya beş rakam. Tab sıradaki kesite geçer.", "Four or five digits. Tab goes to the next one.");
        let edit = TextEdit::singleline(&mut app.naca_input).id_salt("naca").desired_width(62.0);
        let field = ui.add(edit.hint_text(hint)).on_hover_text(help);
        theme::mark(ui, "naca field", field.rect);
        if field.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter)) {
            app.apply_naca();
        }
        if !is_wing && theme::button(ui, l.t("Düzenle", "Edit")).clicked() {
            app.open_section_editor(Section::Root);
        }
    });
    // With breaks the table has a button for every section.
    if matches!(&object.shape, Body::Wing(w) if w.breaks.is_empty()) {
        ui.horizontal(|ui| {
            for (section, name) in
                [(Section::Root, l.t("Kökü düzenle", "Edit root")), (Section::Tip, l.t("Ucu düzenle", "Edit tip"))]
            {
                if theme::button(ui, name).clicked() {
                    app.open_section_editor(section);
                }
            }
        });
    }
}

/// One slider of a parameter table: name, value, range, unit.
type Field<'a> = (&'a str, &'a mut f32, RangeInclusive<f32>, Unit);

fn sliders(ui: &mut Ui, fields: Vec<Field>) -> bool {
    let mut changed = false;
    for (name, value, range, unit) in fields {
        changed |= theme::slider(ui, name, value, range, unit);
    }
    changed
}

fn shape_fields(shape: &mut Body, ui: &mut Ui, l: Lang, picked: &mut Picked) -> bool {
    theme::caption(ui, l.t("Biçim", "Shape"));
    let length = l.t("Uzunluk", "Length");
    let diameter = l.t("Çap", "Diameter");
    match shape {
        Body::Wing(wing) => wing_fields(wing, ui, l, picked),
        Body::Prism { chord, width, round, .. } => sliders(
            ui,
            vec![
                (l.t("Veter", "Chord"), chord, 0.1..=8.0, PLAIN),
                (l.t("Genişlik", "Width"), width, 0.05..=12.0, PLAIN),
                (l.t("Yuvarlatma", "Rounding"), round, 0.0..=1.0, PLAIN),
            ],
        ),
        Body::Ellipsoid { size } | Body::Box { size } => sliders(
            ui,
            vec![
                (length, &mut size.x, 0.05..=12.0, PLAIN),
                (l.t("Yükseklik", "Height"), &mut size.y, 0.05..=6.0, PLAIN),
                (l.t("Genişlik", "Width"), &mut size.z, 0.05..=12.0, PLAIN),
            ],
        ),
        Body::Cylinder { d, len } => {
            sliders(ui, vec![(diameter, d, 0.05..=6.0, PLAIN), (length, len, 0.1..=12.0, PLAIN)])
        }
        Body::Fuselage { length: len, diameter: d, nose, tail } => sliders(
            ui,
            vec![
                (length, len, 0.3..=16.0, PLAIN),
                (diameter, d, 0.05..=4.0, PLAIN),
                (l.t("Burun payı", "Nose share"), nose, 0.05..=0.6, PLAIN),
                (l.t("Kuyruk payı", "Tail share"), tail, 0.05..=0.8, PLAIN),
            ],
        ),
        // Has fields of its own.
        Body::Rotor(_) => false,
        Body::Model { size, up_z, shell, .. } => {
            let mut changed = sliders(ui, vec![(l.t("Boyut", "Size"), size, 0.1..=12.0, PLAIN)]);
            changed |= ui.checkbox(up_z, l.t("Dosyada z yukarı", "z is up in the file")).changed();
            changed |=
                ui.checkbox(shell, l.t("Açık yüzey, ince kabuk yap", "Open surface, treat as thin shell")).changed();
            changed
        }
    }
}

fn wing_fields(wing: &mut WingParams, ui: &mut Ui, l: Lang, picked: &mut Picked) -> bool {
    let mut changed = false;
    let one_trapezoid = wing.breaks.is_empty();
    let help = l.t(
        "Bütün kanadı açıklık boyunca uzatır ya da kısaltır; ara kesitler aynı oranda kayar, açılar değişmez.",
        "Stretches the whole wing along the span; the breaks move in proportion, the angles stay.",
    );
    let span = ui.scope(|ui| theme::slider(ui, l.t("Açıklık", "Span"), &mut wing.span, 0.5..=16.0, PLAIN));
    changed |= span.inner;
    let help_chord = l.t("Bütün veterleri birlikte büyütür ya da küçültür.", "Scales all chords together.");
    let name = if one_trapezoid { l.t("Kök veteri", "Root chord") } else { l.t("Veter, tümü", "Chord, all") };
    let chord = ui.scope(|ui| theme::slider(ui, name, &mut wing.chord, 0.2..=4.0, PLAIN));
    changed |= chord.inner;
    if one_trapezoid {
        changed |= sliders(
            ui,
            vec![
                (l.t("Sivrilme", "Taper"), &mut wing.taper, 0.05..=1.5, PLAIN),
                (l.t("Ok açısı", "Sweep"), &mut wing.sweep_deg, -30.0..=65.0, DEGREES),
                (l.t("Burulma", "Twist"), &mut wing.twist_deg, -15.0..=15.0, DEGREES),
                (l.t("Dihedral", "Dihedral"), &mut wing.dihedral_deg, -20.0..=45.0, DEGREES),
            ],
        );
        changed |= stations::add_button(wing, ui, l, picked);
    } else {
        span.response.on_hover_text(help);
        chord.response.on_hover_text(help_chord);
        theme::caption(ui, l.t("Kesitler, kökten uca", "Stations, root to tip"));
        changed |= stations::table(wing, ui, l, picked);
        changed |= stations::buttons(wing, ui, l, picked);
    }
    stations::derived(wing, ui, l);
    changed |= theme::slider(ui, l.t("Uç kanatçığı", "Winglet"), &mut wing.winglet, 0.0..=1.5, PLAIN);
    if wing.winglet > 0.0 {
        let cant = l.t("Uç kanatçığı açısı", "Winglet angle");
        changed |= theme::slider(ui, cant, &mut wing.winglet_cant_deg, 20.0..=100.0, DEGREES);
    }
    changed |= ui.checkbox(&mut wing.both_sides, l.t("İki yarım kanat", "Both halves")).changed();
    if wing.tip.is_some() && ui.button(l.t("Uç kesitini kökle aynı yap", "Use the root section at the tip")).clicked()
    {
        wing.tip = None;
        changed = true;
    }
    changed
}

/// Live deflection of each control surface.
fn deflections(app: &mut Studio, ui: &mut Ui, object: &Object, wing: &WingParams) {
    if wing.controls.is_empty() {
        return;
    }
    let l = app.lang;
    theme::caption(ui, l.t("Kumanda yüzeyleri", "Control surfaces"));
    let (pose, mut angles) = object.pose_at(app.engine.playhead);
    angles.resize(wing.controls.len(), 0.0);
    let mut changed = false;
    for (i, (control, angle)) in wing.controls.iter().zip(&mut angles).enumerate() {
        // Two surfaces may have the same name.
        ui.push_id(i, |ui| changed |= theme::slider(ui, l.name(&control.name), angle, -40.0..=40.0, DEGREES));
    }
    if changed {
        app.set_pose(pose, angles);
    }
}

/// Where the control surfaces sit; adding and removing them.
fn control_layout(app: &mut Studio, ui: &mut Ui, index: usize, wing: &WingParams) {
    let l = app.lang;
    let title = l.t("Kumanda yüzeyi yerleşimi", "Control surface layout");
    theme::foldout(ui, title, |ui| {
        let mut controls = wing.controls.clone();
        let mut removed = None;
        let mut changed = false;
        for (i, control) in controls.iter_mut().enumerate() {
            ui.push_id(i, |ui| {
                ui.horizontal(|ui| {
                    ui.strong(l.name(&control.name));
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        if ui.small_button("×").on_hover_text(l.t("Sil", "Delete")).clicked() {
                            removed = Some(i);
                        }
                    });
                });
                changed |= control_fields(control, ui, l);
            });
        }
        let mut added = None;
        if controls.len() < MAX_CONTROLS {
            ui.horizontal(|ui| {
                if ui.button(l.t("Flap ekle", "Add flap")).clicked() {
                    added = Some(Control::new("flap", 0.75, 0.05, 0.5, false));
                }
                if ui.button(l.t("Kanatçık ekle", "Add aileron")).clicked() {
                    added = Some(Control::new("aileron", 0.75, 0.55, 0.95, true));
                }
            });
        }
        if let Some(i) = removed {
            controls.remove(i);
        }
        if changed || removed.is_some() || added.is_some() {
            controls.extend(added);
            app.edit(Edit::Shape, |s| set_controls(&mut s.objects[index], controls, removed));
        }
    });
}

fn control_fields(control: &mut Control, ui: &mut Ui, l: Lang) -> bool {
    let mut changed = sliders(
        ui,
        vec![
            (l.t("Menteşe x/c", "Hinge x/c"), &mut control.hinge, 0.4..=0.95, PLAIN),
            (l.t("İç uç", "Inner end"), &mut control.s0, 0.0..=0.95, PLAIN),
            (l.t("Dış uç", "Outer end"), &mut control.s1, 0.05..=1.0, PLAIN),
        ],
    );
    control.s1 = control.s1.max(control.s0 + 0.05).min(1.0);
    control.s0 = control.s0.min(control.s1 - 0.05);
    let text = l.t("Sağ ve sol ters yönde", "Left and right move in opposite directions");
    changed |= ui.checkbox(&mut control.anti, text).changed();
    changed
}

/// Replace the control list; deflections stay with their surface.
fn set_controls(object: &mut Object, controls: Vec<Control>, removed: Option<usize>) {
    let count = controls.len();
    let fix = |angles: &mut Vec<f32>| {
        if let Some(i) = removed.filter(|i| *i < angles.len()) {
            angles.remove(i);
        }
        angles.resize(count, 0.0);
    };
    fix(&mut object.ctl);
    object.keys.iter_mut().for_each(|k| fix(&mut k.ctl));
    if let Body::Wing(wing) = &mut object.shape {
        wing.controls = controls;
    }
}

fn pose(app: &mut Studio, ui: &mut Ui, object: &Object) {
    let l = app.lang;
    let title = l.t("Konum ve yön", "Position and rotation");
    theme::foldout(ui, title, |ui| {
        let (mut pose, angles) = object.pose_at(app.engine.playhead);
        let old = pose;
        vector_row(ui, l.t("Konum", "Position"), pose.pos.as_mut(), 0.01, FARTHEST, "");
        vector_row(ui, l.t("Dönme", "Rotation"), pose.rot.as_mut(), 0.5, MOST_DEGREES, "°");
        theme::slider(ui, l.t("Ölçek", "Scale"), &mut pose.scale, 0.1..=5.0, PLAIN);
        if pose != old {
            app.set_pose(pose, angles);
        }
    });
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

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::{presets, scene::Key};

    #[test]
    fn deflections_follow_their_control() {
        let mut o = presets::get("wing").unwrap().objects.remove(0);
        o.ctl = vec![10.0, 20.0];
        o.set_key(Key { ctl: vec![1.0, 2.0], ..Default::default() });
        let Body::Wing(wing) = &o.shape else { panic!() };
        let mut controls = wing.controls.clone();
        controls.remove(0);
        controls.push(Control::default());
        set_controls(&mut o, controls, Some(0));
        assert_eq!(o.ctl, [20.0, 0.0]);
        assert_eq!(o.keys[0].ctl, [2.0, 0.0]);
    }
}
