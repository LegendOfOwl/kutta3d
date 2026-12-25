//! The fields of a wing in the inspector: its sections, the shape seen from above, the control surfaces.

use super::stations::{self, Picked};
use crate::{
    panels::inspector::naca_code,
    shell::{
        actions::Edit,
        app::Studio,
        theme::{self, DEGREES, PLAIN},
    },
};
use k3d_core::{
    project::{
        import, objects,
        section::{self, Section},
    },
    text::{Lang, Message},
};
use eframe::egui::*;
use k3d_geom::{
    profile::Profile,
    scene::{Object, Shape as Body},
    wing::{Control, WingParams},
};
use serde_json::{Value, json};

const MAX_CONTROLS: usize = 6;

/// What one changes most.
pub fn show(app: &mut Studio, ui: &mut Ui, index: usize, object: &Object, wing: &WingParams) {
    let l = app.lang;
    theme::caption(ui, l.name(&object.name));
    section_row(app, ui, wing);
    change(app, ui, index, wing, plan);
}

/// Below headings.
pub fn more(app: &mut Studio, ui: &mut Ui, index: usize, object: &Object, wing: &WingParams) {
    let l = app.lang;
    if theme::fold(ui, &mut app.open, "shape", l.t("Daha çok biçim", "More shape"), l.t("Burulma, dihedral, uç kanatçığı", "Twist, dihedral, winglet")) {
        change(app, ui, index, wing, rest);
        tip_section(app, ui, wing);
    }
    if theme::fold(ui, &mut app.open, "controls", l.t("Kumandalar", "Controls"), l.t("Flap, kanatçık", "Flap, aileron")) {
        deflections(app, ui, object, wing);
        control_layout(app, ui, index, wing);
    }
}

/// Fields on a copy of the wing; a difference then goes through the undo history.
fn change(app: &mut Studio, ui: &mut Ui, index: usize, wing: &WingParams, fields: fn(&mut WingParams, &mut Ui, Lang, &mut Picked) -> bool) {
    let mut new = wing.clone();
    let mut picked = Picked { station: app.station, ..Default::default() };
    if fields(&mut new, ui, app.lang, &mut picked) {
        app.edit(Edit::Shape, |s| s.objects[index].shape = Body::Wing(new));
    }
    if picked.renumbered && picked.station.is_none() {
        // What the editor shows may be gone.
        app.section_editor = None;
    }
    if picked.open || picked.renumbered || picked.station != app.station {
        app.choose_station(picked.station, picked.open);
    }
}

/// NACA code and the button that opens the section editor.
fn section_row(app: &mut Studio, ui: &mut Ui, wing: &WingParams) {
    let l = app.lang;
    let mut name = l.t("Kesit, NACA", "Section, NACA").to_string();
    let mut hint = l.t("özel", "custom");
    if !wing.breaks.is_empty() {
        let shown = app.section_editor.as_ref().map_or(app.station.unwrap_or(0), |e| section::station_of(wing, e.section));
        if shown.checked_sub(1).and_then(|i| wing.breaks.get(i)).is_some_and(|b| b.section.is_none()) {
            hint = l.t("karma", "blend");
        }
        name = format!("NACA, {}", section::station_name(wing, shown, l));
    }
    ui.horizontal(|ui| {
        naca_code(app, ui, &name, hint);
        // With breaks the table has a button for every section.
        if wing.breaks.is_empty() && theme::button(ui, l.t("Düzenle", "Edit")).clicked() {
            app.open_section_editor(Section::Root);
        }
    });
}

fn tip_section(app: &mut Studio, ui: &mut Ui, wing: &WingParams) {
    if wing.breaks.is_empty() && theme::button(ui, app.lang.t("Uç kesitini düzenle", "Edit the section at the tip")).clicked() {
        app.open_section_editor(Section::Tip);
    }
}

/// The shape seen from above.
fn plan(wing: &mut WingParams, ui: &mut Ui, l: Lang, picked: &mut Picked) -> bool {
    let one_trapezoid = wing.breaks.is_empty();
    let help = l.t(
        "Bütün kanadı açıklık boyunca uzatır ya da kısaltır; ara kesitler aynı oranda kayar, açılar değişmez.",
        "Stretches the whole wing along the span; the breaks move in proportion, the angles stay.",
    );
    let span = ui.scope(|ui| theme::slider(ui, l.t("Açıklık", "Span"), &mut wing.span, 0.5..=16.0, PLAIN));
    let help_chord = l.t("Bütün veterleri birlikte büyütür ya da küçültür.", "Scales all chords together.");
    let name = if one_trapezoid { l.t("Kök veteri", "Root chord") } else { l.t("Veter, tümü", "Chord, all") };
    let chord = ui.scope(|ui| theme::slider(ui, name, &mut wing.chord, 0.2..=4.0, PLAIN));
    let mut changed = span.inner | chord.inner;
    if one_trapezoid {
        changed |= theme::sliders(
            ui,
            vec![
                (l.t("Sivrilme", "Taper"), &mut wing.taper, 0.05..=1.5, PLAIN),
                (l.t("Ok açısı", "Sweep"), &mut wing.sweep_deg, -30.0..=65.0, DEGREES),
            ],
        );
    } else {
        span.response.on_hover_text(help);
        chord.response.on_hover_text(help_chord);
        theme::caption(ui, l.t("Kesitler, kökten uca", "Stations, root to tip"));
        changed |= stations::table(wing, ui, l, picked);
        changed |= stations::buttons(wing, ui, l, picked);
    }
    changed
}

fn rest(wing: &mut WingParams, ui: &mut Ui, l: Lang, picked: &mut Picked) -> bool {
    let mut changed = false;
    if wing.breaks.is_empty() {
        changed |= theme::sliders(
            ui,
            vec![
                (l.t("Burulma", "Twist"), &mut wing.twist_deg, -15.0..=15.0, DEGREES),
                (l.t("Dihedral", "Dihedral"), &mut wing.dihedral_deg, -20.0..=45.0, DEGREES),
            ],
        );
    }
    changed |= theme::slider(ui, l.t("Uç kanatçığı", "Winglet"), &mut wing.winglet, 0.0..=1.5, PLAIN);
    if wing.winglet > 0.0 {
        let cant = l.t("Uç kanatçığı açısı", "Winglet angle");
        changed |= theme::slider(ui, cant, &mut wing.winglet_cant_deg, 20.0..=100.0, DEGREES);
    }
    changed |= ui.checkbox(&mut wing.both_sides, l.t("İki yarım kanat", "Both halves")).changed();
    if wing.breaks.is_empty() {
        changed |= stations::add_button(wing, ui, l, picked);
    }
    if wing.tip.is_some() && ui.button(l.t("Uç kesitini kökle aynı yap", "Use the root section at the tip")).clicked() {
        wing.tip = None;
        changed = true;
    }
    stations::derived(wing, ui, l);
    changed
}

/// Live deflection of each control surface.
fn deflections(app: &mut Studio, ui: &mut Ui, object: &Object, wing: &WingParams) {
    if wing.controls.is_empty() {
        return;
    }
    let l = app.lang;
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
            app.edit(Edit::Shape, |s| objects::set_controls(&mut s.objects[index], controls, removed));
        }
    });
}

fn control_fields(control: &mut Control, ui: &mut Ui, l: Lang) -> bool {
    let mut changed = theme::sliders(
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

/// An outline from a file becomes the open or chosen section. Returns what to tell the user.
pub fn take_outline(app: &mut Studio, index: usize, outline: Profile, name: &str) -> Message {
    let open = app.chosen_section();
    let mut both = false;
    app.edit(Edit::Shape, |s| {
        if let Body::Wing(wing) = &mut s.objects[index].shape {
            both = import::give_section(wing, open, outline.clone());
        }
    });
    if let Some(editor) = &mut app.section_editor {
        editor.reload(&outline);
    }
    app.select(Some(index));
    let (tr, en) = match open {
        _ if both => ("kanadın kök ve uç kesiti oldu", "is now the section of the wing at root and tip"),
        Some(Section::Tip) => ("kanadın uç kesiti oldu", "is now the section at the tip"),
        Some(Section::Break(_)) => ("seçili ara kesit oldu", "is now the section at the chosen break"),
        _ => ("kanadın kök kesiti oldu, uç değişmedi", "is now the section at the root, the tip is as before"),
    };
    Message::new(format!("{name} {tr}. Geri almak için Ctrl+Z."), format!("{name} {en}. Ctrl+Z takes it back."))
}

/// For test scripts: the sections and the shape of the selected wing.
pub fn state(app: &Studio) -> [Value; 2] {
    let Some(Body::Wing(w)) = app.selected_object().map(|o| &o.shape) else { return [Value::Null, Value::Null] };
    let breaks: Vec<_> = w.breaks.iter().map(|b| json!([b.at, b.chord, b.sweep_deg, b.dihedral_deg, b.twist_deg, b.section.as_ref().map(|s| s.label())])).collect();
    [
        json!(format!("{} | {:?}", w.root.label(), w.tip.as_ref().map(|t| t.label()))),
        json!({ "span": w.span, "chord": w.chord, "taper": w.taper, "sweep": w.sweep_deg, "dihedral": w.dihedral_deg, "twist": w.twist_deg, "breaks": breaks }),
    ]
}
