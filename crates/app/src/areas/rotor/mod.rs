//! Propellers and helicopter rotors: their fields in the inspector, their numbers in the measurement panel and in the
//! picture, and their page in the analysis window. All of it comes from the fast analysis.

pub mod page;

use crate::{
    panels::inspector::naca_field,
    shell::{
        actions::Edit,
        app::Studio,
        gizmo::Projection,
        theme::{self, DEGREES, KILOGRAMS, LOG, METRES_PER_SECOND, PLAIN, Unit},
        viewport::{OVERLAY_FILL, label},
    },
};
use k3d_core::{
    analysis::{
        compare::Compared,
        rotor::{self, Now, RotorReport},
    },
    project::section::Section,
    text::{self, Lang, Message},
};
use eframe::egui::*;
use k3d_geom::{
    profile::Profile,
    rotor::{RotorKind, RotorParams},
    scene::Shape as Body,
};
use serde_json::{Value, json};
use std::{ops::RangeInclusive, sync::Arc};

const METRES: Unit = Unit { suffix: " m", decimals: 3, logarithmic: true };
const PER_TURN: Unit = Unit { suffix: " m", decimals: 3, logarithmic: false };
const RPM_RANGE: RangeInclusive<f32> = 50.0..=30000.0;
const MASS_RANGE: RangeInclusive<f32> = 0.05..=50000.0;

fn params(app: &Studio, index: usize) -> Option<&RotorParams> {
    match &app.scene().objects.get(index)?.shape {
        Body::Rotor(p) => Some(p),
        _ => None,
    }
}

/// Metres per unit of this object.
fn metres(app: &Studio, index: usize) -> f32 {
    let length = app.scene().rotor_diameter().filter(|_| app.scene().is_led_by_rotor()).unwrap_or_else(|| app.engine.chord());
    rotor::metres(app.analysis.settings.chord_m, length) * app.scene().objects[index].base.scale.max(1e-3)
}

/// Put new values into the scene. The size of everything else in metres stays, also where the rotor is the
/// measure of the scene; that is one step of undo.
fn change(app: &mut Studio, index: usize, new: RotorParams) {
    let Some(old) = params(app, index).filter(|p| **p != new) else { return };
    let kind = if old.has_same_blades(&new) { Edit::Cosmetic } else { Edit::Shape };
    let before = app.scene().lead_length();
    // A name that nobody chose goes with the kind.
    let name = match (old.kind != new.kind, new.kind, app.scene().objects[index].name.as_str()) {
        (true, RotorKind::Helicopter, "propeller") => Some("rotor"),
        (true, RotorKind::Propeller, "rotor") => Some("propeller"),
        _ => None,
    };
    app.edit(kind, |s| {
        s.objects[index].shape = Body::Rotor(new);
        if let Some(name) = name {
            s.objects[index].name = name.into();
        }
    });
    // Lift curves of a wing behind it were measured with another slipstream.
    app.engine.metrics.polar.clear();
    if name.is_some() {
        app.select(None);
        app.select(Some(index));
    }
    app.keep_real_size(before);
}

/// The parameters of the selected rotor.
pub fn fields(app: &mut Studio, ui: &mut Ui, index: usize) {
    let l = app.lang;
    let Some(old) = params(app, index) else { return };
    let mut p = old.clone();
    let m = metres(app, index);
    theme::caption(ui, l.t("Tür", "Kind"));
    ui.horizontal(|ui| {
        for (kind, name) in [(RotorKind::Propeller, l.t("Pervane", "Propeller")), (RotorKind::Helicopter, l.t("Helikopter rotoru", "Helicopter rotor"))] {
            if theme::toggle(ui, p.kind == kind, name).clicked() && p.kind != kind {
                p = rotor::converted(&p, kind, m, app.analysis.settings.speed);
            }
        }
    });
    let length = |ui: &mut Ui, name: &str, value: &mut f32, range: RangeInclusive<f32>, unit: Unit| {
        let mut real = *value * m;
        if theme::slider(ui, name, &mut real, range, unit) {
            *value = real / m;
        }
    };
    length(ui, l.t("Çap", "Diameter"), &mut p.diameter, 0.05..=30.0, METRES);
    let mut blades = p.blades as f32;
    if theme::slider(ui, l.t("Pal sayısı", "Blades"), &mut blades, 1.0..=8.0, Unit { decimals: 0, ..PLAIN }) {
        p.blades = blades.round() as u32;
    }
    let radius = 0.5 * p.diameter * m;
    let help = l.t("Yarıçapın %75'inde", "At 75% of the radius");
    ui.scope(|ui| length(ui, l.t("Veter", "Chord"), &mut p.chord, 0.02 * radius..=0.6 * radius, METRES)).response.on_hover_text(help);
    match p.kind {
        RotorKind::Propeller => {
            let help = l.t("Kaymadan bir devirde alınan yol, metre. 10 × 6 inçlik pervanede 6 inç = 0,152 m.", "Way per turn without slip, metres. For a 10 by 6 inch propeller 6 inches = 0.152 m.");
            ui.scope(|ui| length(ui, l.t("Hatve", "Pitch"), &mut p.pitch, 0.0..=4.0 * radius, PER_TURN)).response.on_hover_text(help);
        }
        RotorKind::Helicopter => {
            let help = l.t("Eksenden uca; eksi: uç daha yatık. Kolektif ve siklik açıları program bulur.", "From the axis to the tip; negative: the tip is flatter. The program finds collective and cyclic.");
            ui.scope(|ui| theme::slider(ui, l.t("Burulma", "Twist"), &mut p.twist_deg, -20.0..=10.0, DEGREES)).response.on_hover_text(help);
        }
    }
    theme::slider(ui, l.t("Devir, dev/dk", "Rotation, rpm"), &mut p.rpm, RPM_RANGE, Unit { decimals: 0, ..LOG });
    if p.kind == RotorKind::Helicopter {
        let help = l.t("Bütün helikopterin. Rotor bu ağırlığı taşıyacak kadar itki verir.", "Of the whole helicopter. The rotor gives the thrust that carries it.");
        ui.scope(|ui| theme::slider(ui, l.t("Kütle", "Mass"), &mut p.mass, MASS_RANGE, KILOGRAMS)).response.on_hover_text(help);
    }
    let mut edit_section = false;
    theme::foldout(ui, l.t("Ayrıntı", "Details"), |ui| {
        let help = l.t("Uçtaki veter, içerideki veterin kaç katı", "Chord at the tip over the chord further in");
        ui.scope(|ui| theme::slider(ui, l.t("Sivrilme", "Taper"), &mut p.taper, 0.1..=1.5, PLAIN)).response.on_hover_text(help);
        let mut root = 100.0 * p.root;
        let help = l.t("Palın kaldırma üreten kısmı buradan başlar, yarıçapın yüzdesi", "Where the lifting part of the blade begins, per cent of the radius");
        if ui.scope(|ui| theme::slider(ui, l.t("Kök boşluğu", "Root cut-out"), &mut root, 5.0..=50.0, theme::PERCENT)).response.on_hover_text(help).changed() || root != 100.0 * p.root {
            p.root = 0.01 * root;
        }
        ui.horizontal(|ui| {
            ui.label(l.t("Kesit NACA", "Section NACA"));
            naca_field(app, ui, l.t("özel", "custom"), 56.0);
            edit_section = theme::button(ui, l.t("Düzenle", "Edit")).clicked();
        });
    });
    if edit_section {
        app.open_section_editor(Section::Root);
    }
    // The section may have been changed on the way by its own field.
    if let Some(now) = params(app, index).filter(|now| now.section != p.section && p.kind == now.kind) {
        p.section = now.section.clone();
    }
    change(app, index, p);
    theme::note(ui, l.t(
        "Pallar yalnız çizilir. Hesaplanan itki ve dönme havaya bir disk olarak verilir. Sayılar için A tuşu.",
        "The blades are only drawn. The calculated thrust and swirl act on the air as a disc. Press A for numbers.",
    ));
}

/// An outline from a file becomes the section of the blade. Returns what to tell the user.
pub fn take_outline(app: &mut Studio, outline: Profile, name: &str) -> Message {
    app.set_section(Section::Root, outline);
    Message::new(format!("{name} palın kesiti oldu. Geri almak için Ctrl+Z."), format!("{name} is now the section of the blade. Ctrl+Z takes it back."))
}

/// Object of the rotor that the page and the panel are about: the selected one, else the first.
fn shown(app: &Studio) -> Option<usize> {
    let rotors: Vec<usize> = app.scene().rotors().map(|r| r.0).collect();
    app.selected.filter(|i| rotors.contains(i)).or(rotors.first().copied())
}

/// Efficiency, or the figure of merit where the propeller stands: name, value, explanation.
fn quality(r: &RotorReport, l: Lang) -> (&'static str, String, &'static str) {
    let merit = l.t("İdeal güç / gerçek güç, dururken. Gerçek rotorlarda 0,6-0,8.", "Ideal over real power at rest. Real rotors reach 0.6 to 0.8.");
    match &r.now {
        Now::Axial(a) if a.figure_of_merit.is_some() => (l.t("Askı verimi FM", "Figure of merit"), format!("{:.2}", a.figure_of_merit.unwrap_or(0.0)), merit),
        Now::Axial(a) => (
            l.t("Verim", "Efficiency"),
            a.efficiency.map_or("–".into(), |e| l.percent(100.0 * e as f32, 0)),
            l.t("İtki × hız / mil gücü", "Thrust × speed / shaft power"),
        ),
        Now::Forward(f) => (l.t("Kolektif", "Collective"), format!("{:.1}°", f.controls.collective), l.t("Programın bulduğu pal açısı, yarıçapın %75'inde", "The blade angle that the program found, at 75% of the radius")),
    }
}

/// Below the coefficients of the bodies: near hover there is no wind to divide by.
pub fn unit_note(app: &Studio, ui: &mut Ui) {
    if app.engine.pace.wind() < 0.999 {
        let (l, v) = (app.lang, app.engine.unit_speed());
        theme::note(ui, &l.digits(match l {
            Lang::Turkish => format!("Rüzgâr çok hafif: katsayılar V₀ = {v:.1} m/s ile, yani rotorun ürettiği akımın hızıyla hesaplanır."),
            Lang::English => format!("There is hardly any wind: the coefficients are taken over V₀ = {v:.1} m/s, the speed of the air that the rotor moves."),
        }));
    }
    if app.scene().is_led_by_rotor() {
        let (l, e) = (app.lang, &app.engine);
        let help = l.t("Rotor dışındaki cisimlere etki eden kuvvet, simülasyondan: nitel.", "The force on the bodies other than the rotor, from the simulation: qualitative.");
        theme::row(ui, l.t("Gövdede dikey kuvvet", "Vertical force on the body"), text::newtons(e.metrics.mean.x * e.coefficient_force())).on_hover_text(help);
        theme::row(ui, l.t("Gövdede sürükleme", "Drag of the body"), text::newtons(e.metrics.mean.y * e.coefficient_force())).on_hover_text(help);
    }
}

/// The size is that of the rotor, which has fields of its own.
pub fn real_speed(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    theme::slider(ui, l.t("Uçuş hızı", "Flight speed"), &mut app.analysis.settings.speed, 0.0..=150.0, METRES_PER_SECOND);
    theme::note(ui, l.t("0: pervane yerinde duruyor, helikopter askıda.", "0: the propeller stands, the helicopter hovers."));
}

/// How a rotor acts on the flow, and its thrust at the arrow.
pub fn flow_notes(app: &Studio, ui: &Ui, rect: Rect, view: Projection) {
    let (e, l) = (&app.engine, app.lang);
    if e.rotors.good().next().is_none() {
        return;
    }
    let painter = ui.painter();
    let small = FontId::proportional(12.0);
    let lines = rotor::flow_notes(l, &e.pace, e.wind, e.is_hovering());
    let corner = rect.left_bottom() + vec2(92.0, -18.0);
    for (i, line) in lines.iter().rev().enumerate() {
        let galley = painter.layout_no_wrap(line.clone(), small.clone(), theme::MUTED);
        let place = Align2::LEFT_BOTTOM.anchor_size(corner - vec2(0.0, 18.0 * i as f32), galley.size());
        painter.rect_filled(place.expand2(vec2(5.0, 2.0)), 3.0, OVERLAY_FILL);
        painter.galley(place.min, galley, theme::MUTED);
    }
    if e.view.arrows.show {
        for (_, tip, thrust) in e.thrust_arrows() {
            if let Some(p) = view.to_screen(tip) {
                let text = l.digits(format!("{} {}", l.t("İtki", "Thrust"), text::newtons(thrust as f32)));
                label(painter, p + vec2(10.0, -10.0), Align2::LEFT_CENTER, text, theme::TEXT);
            }
        }
    }
}

/// In one line at the bottom of the picture.
pub fn hint(app: &Studio) -> Option<&str> {
    let (l, e) = (app.lang, &app.engine);
    let text = if !e.rotors_ready() && e.rotors.reports.is_empty() {
        l.t("Pervane hesaplanıyor…", "Calculating the propeller…")
    } else if let Some(problem) = &e.rotor_problem {
        problem.text(l)
    } else if e.is_rain_off() {
        l.t("Askıda yağmur gösterilmez: damlaları taşıyacak rüzgâr yok.", "Rain is not shown near hover: there is no wind to carry it.")
    } else {
        return None;
    };
    Some(text)
}

/// In the tunnel tab.
pub fn tunnel_note(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    if app.scene().main_rotor().is_some() {
        theme::note(ui, l.t("Pervanenin izi bir yana döner, yarısı ötekinin aynası değildir: tünelin tamamı hesaplanır.", "The slipstream turns one way, so one half does not mirror the other: the whole tunnel is simulated."));
    }
}

/// In the measurement panel.
pub fn summary(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(index) = shown(app) else { return };
    let name = l.name(&app.scene().objects[index].name).to_string();
    theme::caption(ui, &format!("{name}, {}", l.t("hızlı hesap", "fast analysis")));
    match app.engine.rotors.of(index) {
        None => drop(theme::note(ui, l.t("Hesaplanıyor…", "Calculating…"))),
        Some(Err(e)) => theme::warning(ui, &rotor::problem_text(e, l)),
        Some(Ok(r)) => {
            ui.columns(2, |c| {
                theme::number(&mut c[0], l.t("İtki", "Thrust"), text::newtons(r.thrust() as f32));
                theme::number(&mut c[1], l.t("Güç", "Power"), text::watts(r.power()));
            });
            let (name, value, help) = quality(r, l);
            theme::row(ui, name, value).on_hover_text(help);
            theme::row(ui, l.t("Uç hızı, Mach", "Tip speed, Mach"), format!("{:.2}", r.tip_mach()));
            rotor::warnings(r, l).iter().for_each(|w| theme::warning(ui, w));
            if app.engine.is_load_held_back() {
                theme::warning(ui, l.t("Pallar havayı itmekten çok karıştırıyor; ızgara bu yükün yalnız bir kısmını taşır.", "The blades stir the air more than they push it; the grid takes only a part of this load."));
            } else if r.is_brake_limited(f64::from(app.engine.wind)) {
                theme::warning(ui, l.t("Rotor havayı neredeyse durduruyor; akışa bu frenin yalnız bir kısmı verilir.", "The rotor nearly stops the air; only a part of this brake acts on the flow."));
            }
        }
    }
    if app.scene().ground {
        theme::note(ui, l.t("İtki ve güç zemin etkisi olmadan hesaplanır; akış zemini görür.", "Thrust and power are calculated without ground effect; the flow does see the ground."));
    }
    if let Some((a, b)) = app.engine.rotors.of(index).and_then(|r| r.as_ref().ok()).and_then(|a| Some((a.clone(), beside(app, a)?))) {
        let of = |f: &dyn Fn(&RotorReport) -> f64| {
            let [a, b] = [&a, &b].map(|r| f(r) as f32);
            Compared::new(a, b, 1e-3 * a.abs(), 0.0)
        };
        let quality = |r: &RotorReport| match &r.now {
            Now::Axial(a) => 100.0 * a.figure_of_merit.or(a.efficiency).unwrap_or(f64::NAN),
            Now::Forward(f) => f.controls.collective,
        };
        let last = if matches!(a.now, Now::Axial(_)) { l.t("Verim, %", "Efficiency, %") } else { l.t("Kolektif, °", "Collective, °") };
        ui.add_space(4.0);
        theme::compared_rows(ui, l, "Rotor", theme::ACCENT, &[
            (l.t("İtki, N", "Thrust, N"), of(&|r| r.thrust()), three_digits),
            (l.t("Güç, W", "Power, W"), of(&|r| r.power()), three_digits),
            (last, of(&quality), |v| format!("{v:.1}")),
        ]);
    }
    if let Some(problem) = &app.engine.rotor_problem {
        theme::warning(ui, problem.text(l));
    }
    if app.scene().rotors().count() > rotor::MOST {
        theme::warning(ui, &format!("{} {}.", l.t("Akışa etki eden rotor sayısı en çok", "Rotors that can act on the flow: at most"), rotor::MOST));
    }
    if app.engine.has_walls() {
        // The forces on the bodies follow.
        ui.separator();
    }
}

/// The rotor of the design B, of the same kind.
fn beside(app: &Studio, r: &RotorReport) -> Option<Arc<RotorReport>> {
    let b = app.engine_b()?.rotors.good().find(|b| b.job.params.kind == r.job.params.kind)?;
    Some(b.clone())
}

fn three_digits(v: f32) -> String {
    match v.abs() {
        a if a >= 100.0 => format!("{v:.0}"),
        a if a >= 10.0 => format!("{v:.1}"),
        _ => format!("{v:.2}"),
    }
}

/// For test scripts.
pub fn state(app: &Studio) -> Value {
    let e = &app.engine;
    let one = |r: &(usize, Result<Arc<RotorReport>, rotor::Problem>)| match &r.1 {
        Ok(r) => json!({
            "object": r.job.object, "thrust": r.thrust(), "power": r.power(), "induced_in_hover": r.hover_speed(), "j": r.advance_ratio(),
            "diameter_m": 2.0 * r.rotor.radius, "rpm": r.job.params.rpm, "lean": r.job.lean, "ms": r.milliseconds, "warnings": rotor::warnings(r, app.lang),
        }),
        Err(e) => json!(format!("{e:?}")),
    };
    json!({
        "reports": e.rotors.reports.iter().map(one).collect::<Vec<_>>(), "ready": e.rotors_ready(), "wind_m_s": e.wind, "unit_m_s": e.unit_speed(),
        "inlet": e.pace.inlet, "unit": e.pace.unit, "hovering": e.is_hovering(), "discs": e.sim.as_ref().map(|s| s.discs().len()),
        "problem": e.rotor_problem.as_ref().map(|m| m.text(app.lang)), "kept": e.rotors.kept.len(),
        "warnings_of_rain": e.is_rain_off(),
    })
}
