//! The rocket: its fields in the inspector, its numbers in the measurement panel and its plots. The numbers
//! come from the fast analysis unless they say otherwise.

pub mod flight;

use crate::{
    shell::{
        actions::Edit,
        app::{Plot, Studio},
        gizmo::Projection,
        plots::{Chart, Series},
        theme::{self, DEGREES, SERIES, Unit},
        viewport::{OVERLAY_FILL, gravity_symbol, pressure_symbol},
    },
};
use k3d_core::{
    analysis::{
        compare::Compared,
        rocket::{self, RocketReport},
        rotor,
    },
    flow::{
        engine::{Engine, RELIABLE_CELLS_PER_DIAMETER},
        rocket::{self as flow, Mark, report_of},
    },
    text::{self, Lang},
};
use eframe::egui::*;
use k3d_aero::rocket::{Edges, Nose, Verdict};
use k3d_geom::{rocket::RocketParams, scene::Shape as Body};
use serde_json::{Value, json};
use std::ops::RangeInclusive;

const CENTIMETRES: Unit = Unit { suffix: " cm", decimals: 1, logarithmic: false };
const LONG: Unit = Unit { logarithmic: true, ..CENTIMETRES };
const MILLIMETRES: Unit = Unit { suffix: " mm", decimals: 1, logarithmic: false };
const MASS: Unit = Unit { suffix: " kg", decimals: 3, logarithmic: true };

/// Put new values into the scene. A rocket that leads the scene keeps its size in metres when its length
/// changes; that is one step of undo.
fn change(app: &mut Studio, index: usize, old: &RocketParams, new: RocketParams) {
    if *old == new {
        return;
    }
    let kind = if old.has_same_shape(&new) { Edit::Cosmetic } else { Edit::Shape };
    let before = app.scene().lead_length();
    app.edit(kind, |s| s.objects[index].shape = Body::Rocket(new));
    app.keep_real_size(before);
}

/// The parameters of the selected rocket, in the size of the real one.
pub fn fields(app: &mut Studio, ui: &mut Ui, index: usize, old: &RocketParams) {
    let l = app.lang;
    let mut p = old.clone();
    // Centimetres per unit of the object.
    let length = app.scene().lead_length().unwrap_or_else(|| app.engine.chord());
    let cm = 100.0 * rotor::metres(app.analysis.settings.chord_m, length) * app.scene().objects[index].base.scale.max(1e-3);
    let size = |ui: &mut Ui, name: &str, value: &mut f32, range: RangeInclusive<f32>, unit: Unit| {
        let k = if unit.suffix == MILLIMETRES.suffix { 10.0 * cm } else { cm };
        let mut real = *value * k;
        // The ends of a range follow from other dimensions. What another change left outside is shown as it is,
        // or the field would not have the number that is calculated with.
        let (low, high) = (*range.start() * k, (*range.end() * k).max(*range.start() * k));
        let range = low.min(real)..=high.max(real);
        ui.scope(|ui| {
            if theme::slider(ui, name, &mut real, range, unit) {
                *value = real / k;
            }
        })
        .response
    };
    theme::caption(ui, l.t("Burun ve gövde", "Nose and body"));
    ui.horizontal(|ui| {
        for (nose, name) in [(Nose::Ogive, l.t("Ogiv", "Ogive")), (Nose::Cone, l.t("Koni", "Cone")), (Nose::Ellipse, l.t("Elips", "Ellipse"))] {
            if theme::toggle(ui, p.nose == nose, name).clicked() {
                p.nose = nose;
            }
        }
    });
    let least = p.nose_length + p.tail_length.max(p.root + p.gap);
    size(ui, l.t("Boy, tümü", "Length, all"), &mut p.length, least..=(10.0 * least).max(40.0 * p.diameter), LONG);
    let thinnest = if p.tail_length > 0.0 { p.tail_diameter } else { 0.01 * p.length };
    size(ui, l.t("Çap", "Diameter"), &mut p.diameter, thinnest..=0.25 * p.length, CENTIMETRES);
    let room = p.length - p.tail_length.max(p.root + p.gap);
    size(ui, l.t("Burun boyu", "Nose length"), &mut p.nose_length, p.diameter..=room.min(10.0 * p.diameter), CENTIMETRES);

    theme::caption(ui, l.t("Kanatçıklar", "Fins"));
    let mut count = p.fins as f32;
    let least = if p.fins == 0 { 0.0 } else { 3.0 };
    let help = l.t("Yöntem 3 ve 4 kanatçık için kurulmuştur; 5 ve 6 için kaba bir pay kullanılır.", "The method was made for 3 and 4 fins; for 5 and 6 it uses a rough factor.");
    ui.scope(|ui| {
        if theme::slider(ui, l.t("Sayı", "Number"), &mut count, least..=6.0, Unit { decimals: 0, ..theme::PLAIN }) {
            p.fins = match count.round() as u32 {
                0 => 0,
                n => n.max(3),
            };
        }
    })
    .response
    .on_hover_text(help);
    let straight = p.length - p.nose_length;
    size(ui, l.t("Kök veteri", "Root chord"), &mut p.root, 0.3 * p.diameter..=(straight - p.gap).min(5.0 * p.diameter), CENTIMETRES);
    size(ui, l.t("Uç veteri", "Tip chord"), &mut p.tip, 0.05 * p.root..=1.5 * p.root, CENTIMETRES);
    let help = l.t("Bir kanatçığın gövdeden ucuna", "Of one fin, from the body to its tip");
    size(ui, l.t("Açıklık", "Span"), &mut p.span, 0.2 * p.diameter..=4.0 * p.diameter, CENTIMETRES).on_hover_text(help);
    let help = l.t("Ön kenarın geriye eğimi", "How far the front edge leans back");
    ui.scope(|ui| theme::slider(ui, l.t("Ok açısı", "Sweep"), &mut p.sweep_deg, -10.0..=70.0, DEGREES)).response.on_hover_text(help);

    theme::caption(ui, l.t("Ağırlık (varsayım, kendinizinkini girin)", "Weight (assumed, enter your own)"));
    let help = l.t("Süzülürken, yani yanmış motorla. Marjı değiştirmez, çıkacağı yüksekliği değiştirir.", "While coasting, so with the burnt motor. It does not change the margin, but the height the rocket climbs to.");
    ui.scope(|ui| theme::slider(ui, l.t("Kütle", "Mass"), &mut p.mass, 0.01..=200.0, MASS)).response.on_hover_text(help);
    let help = l.t("Burnun ucundan ölçülür. Fırlatma için dolu motorla ölçün: merkez daha geride, marj daha küçüktür. Roketi parmağınızda dengeleyerek bulabilirsiniz.", "From the tip of the nose. For the launch measure it with the full motor: it lies further back and the margin is smaller. You find it by balancing the rocket on a finger.");
    size(ui, l.t("Ağırlık merkezi", "C. of gravity"), &mut p.cg, 0.05 * p.length..=p.length, CENTIMETRES).on_hover_text(help);

    theme::foldout(ui, l.t("Ayrıntı", "Details"), |ui| {
        let mut narrows = p.tail_length > 0.0;
        if theme::checkbox(ui, &mut narrows, l.t("Arkası daralsın (kuyruk konisi)", "Narrow the end (boat tail)")).changed() {
            p.tail_length = if narrows { (0.8 * p.diameter).min(0.9 * straight) } else { 0.0 };
            p.tail_diameter = 0.75 * p.diameter;
        }
        if narrows {
            size(ui, l.t("Koni boyu", "Cone length"), &mut p.tail_length, 0.1 * p.diameter..=straight.min(4.0 * p.diameter), CENTIMETRES);
            size(ui, l.t("Arka çap", "End diameter"), &mut p.tail_diameter, 0.3 * p.diameter..=p.diameter, CENTIMETRES);
        }
        size(ui, l.t("Kalınlık", "Thickness"), &mut p.thickness, 0.005 * p.diameter..=0.2 * p.diameter, MILLIMETRES).on_hover_text(l.t("Kanatçıkların", "Of the fins"));
        ui.horizontal(|ui| {
            let about = l.t("Lamadan kesilmiş: önü yuvarlak, arkası küt", "Cut from a sheet: round in front, square behind");
            let sharp = l.t("İki ucu sivri, ortası kalın. Ses hızının üstünde çok daha az sürükler.", "Sharp at both ends, thickest in the middle. Far less drag faster than sound.");
            for (edges, name, help) in [(Edges::Sheet, l.t("Düz levha", "Flat sheet"), about), (Edges::Sharp, l.t("Keskin kenar", "Sharp edges"), sharp)] {
                if theme::toggle(ui, p.edges == edges, name).on_hover_text(help).clicked() {
                    p.edges = edges;
                }
            }
        });
        let help = l.t("Kanatçığın arkasından gövdenin sonuna", "From the back of the fins to the end of the body");
        size(ui, l.t("Arkaya uzaklık", "To the rear end"), &mut p.gap, 0.0..=(straight - p.root).max(0.0), CENTIMETRES).on_hover_text(help);
        let help = l.t("Kanatçıkları gövde çevresinde çevirir; hızlı hesabı değiştirmez.", "Turns the fins about the body; the fast analysis does not depend on it.");
        ui.scope(|ui| theme::slider(ui, l.t("Dönme", "Roll"), &mut p.roll_deg, 0.0..=90.0, DEGREES)).response.on_hover_text(help);
    });
    change(app, index, old, p);
}

pub(super) fn report(app: &Studio) -> Option<RocketReport> {
    let s = &app.analysis.settings;
    RocketReport::of(app.scene(), s.chord_m, s.speed, app.engine.alpha, app.engine.beta)
}

/// The rocket of the kept design, in the same air.
pub(super) fn beside(app: &Studio) -> Option<RocketReport> {
    app.engine_b().and_then(report_of)
}

fn verdict_text(v: Verdict, l: Lang) -> (&'static str, &'static str, Color32) {
    match v {
        Verdict::Unstable => (
            l.t("KARARSIZ", "UNSTABLE"),
            l.t("Basınç merkezi ağırlık merkezinin önünde: roket takla atar. Kanatçıkları büyütün ya da burna ağırlık ekleyin.", "The centre of pressure lies ahead of the centre of gravity: the rocket tumbles. Enlarge the fins or add weight to the nose."),
            theme::STALLED,
        ),
        Verdict::Marginal => (
            l.t("SINIRDA", "MARGINAL"),
            l.t("Pay az: rüzgârda ya da küçük bir hatada kararsız olabilir.", "Little in reserve: wind or a small error can make it unstable."),
            theme::WARNING,
        ),
        Verdict::Stable => (l.t("KARARLI", "STABLE"), l.t("Rüzgârdan sapınca kendiliğinden düzelir.", "When something turns it, it straightens by itself."), theme::SERIES[2]),
        Verdict::Overstable => (
            l.t("AŞIRI KARARLI", "OVERSTABLE"),
            l.t("Uçar, ama yandan esen rüzgâra doğru belirgin biçimde döner.", "It flies, but turns noticeably into a wind from the side."),
            theme::WARNING,
        ),
    }
}

fn verdict_color(v: Verdict) -> Color32 {
    verdict_text(v, Lang::English).2
}

fn centimetres(metres: f64) -> String {
    format!("{:.1} cm", 100.0 * metres)
}

/// The numbers of the rocket, in place of the coefficients of other bodies.
pub fn summary(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(r) = report(app) else { return };
    let fast = l.t("hızlı hesap", "fast analysis");
    match &r.state {
        Err(p) => theme::warning(ui, &rocket::problem_text(*p, l)),
        Ok(s) => {
            let verdict = r.verdict().map(|v| (v, verdict_text(v, l)));
            let color = verdict.map_or(theme::MUTED, |v| v.1.2);
            let source = || (fast.to_string(), theme::ACCENT);
            ui.columns(2, |c| {
                let help = l.t(
                    "Ağırlık merkezinden basınç merkezine uzaklık, gövde çapı olarak (kalibre), 0° açıda. Bilinen kural: en az 1. İkiden çoğu rüzgâra döner. Barrowman yöntemi; NASA'nın Arcas roketi ölçümünde Mach 0,6'da 0,2 ile 0,4 kalibre, Mach 0,8'de 0,6 ile 1,2 kalibre fazla çıktı.",
                    "Distance from the centre of gravity back to the centre of pressure in body diameters (calibres), at 0°. The usual rule: at least 1. Above two it turns into the wind. Method of Barrowman; against the Arcas rocket measured by NASA it came out 0.2 to 0.4 calibres too large at Mach 0.6 and 0.6 to 1.2 at Mach 0.8.",
                );
                let margin = (r.margin().map_or("–".into(), |m| signed(m, 2)), color);
                theme::main_number(&mut c[0], l.t("Statik marj, kalibre", "Margin, calibres"), margin, source(), &[], help);
                let help = l.t(
                    "0° açıda, motor sönükken, gövdenin ön kesit alanıyla. Yüzey baştan sona türbülanslı ve boyalı sayılır.",
                    "At 0°, motor off, over the frontal area of the body. The surface counts as painted and turbulent all along. Against two measured rockets see the page Flight.",
                );
                theme::main_number(&mut c[1], l.t("Sürükleme, CD", "Drag, CD"), (format!("{:.2}", s.drag.total()), theme::TEXT), source(), &[], help);
            });
            if let Some((v, (word, meaning, _))) = verdict {
                ui.label(RichText::new(word).strong().color(color));
                theme::note(ui, meaning);
                if v != Verdict::Unstable {
                    theme::note(ui, l.t("Yanmış motorla. Fırlatmada marj daha küçüktür; bütün uçuş Analiz penceresinde.", "With the burnt motor. At launch the margin is smaller; the whole flight is under Analysis."));
                }
            }
        }
    }
    rocket::warnings(&r, app.scene(), l).iter().for_each(|w| theme::warning(ui, w));
    if let Ok(s) = &r.state {
        shares(ui, l, s.drag);
        let row = |ui: &mut Ui, name: &str, value: String, help: &str| drop(theme::row(ui, name, value).on_hover_text(help));
        theme::caption(ui, &format!("{}, {}", l.t("Roket", "Rocket"), fast));
        let from_nose = l.t("Burnun ucundan, şimdiki açıda", "From the tip of the nose, at the present angle");
        row(ui, l.t("Basınç merkezi", "Centre of pressure"), r.centre().map_or("–".into(), centimetres), from_nose);
        row(ui, l.t("Ağırlık merkezi, girilen", "C. of gravity, entered"), centimetres(r.gravity), l.t("Burnun ucundan. Soldan değiştirilir.", "From the tip of the nose. Change it on the left."));
        let parts: Vec<String> = s
            .lift
            .shares()
            .map(|p| {
                let name = match p.part {
                    k3d_aero::rocket::Part::Nose => l.t("Burun", "Nose"),
                    k3d_aero::rocket::Part::Tube => l.t("Gövde, ses hızının üstünde", "Body, faster than sound"),
                    k3d_aero::rocket::Part::Tail => l.t("Kuyruk konisi", "Boat tail"),
                    k3d_aero::rocket::Part::Fins => l.t("Kanatçıklar, gövde etkisiyle", "Fins, with the effect of the body"),
                };
                format!("{name}: {:.2}, {}", p.slope, centimetres(p.x))
            })
            .collect();
        let help = format!("{}\n{}", l.t("Normal kuvvet katsayısının açıyla artışı, 0° açıda. Parçaları ve etki yerleri:", "Growth of the normal force coefficient with the angle, at 0°. Its parts and where they act:"), parts.join("\n"));
        row(ui, l.t("CN eğimi, radyan başına", "Slope of CN, per radian"), format!("{:.1}", s.lift.slope), &l.digits(help));
        if let Some(n) = r.drag_newtons() {
            let weights = n / (9.81 * r.mass.max(1e-6));
            let help = l.digits(match l {
                Lang::Turkish => format!("Bu hızda, deniz seviyesinde. Roketin ağırlığının {weights:.1} katı: 1 iken hava onu yerçekimi kadar yavaşlatır."),
                Lang::English => format!("At this speed, at sea level. {weights:.1} times the weight of the rocket; at 1 the air slows it as much as gravity does."),
            });
            row(ui, l.t("Sürükleme kuvveti", "Drag force"), text::newtons(n as f32), &help);
        }
        if let Ok(f) = &*flight::flown(&r) {
            let help = l.t("Dikey fırlatmada, girilen motorla. Motor ve uçuşun ayrıntısı Analiz penceresinde.", "With the motor entered. The motor and the details of the flight are in the window Analysis.");
            row(ui, l.t("Çıkacağı yükseklik", "Climbs to"), flight::height(f.top.height, l), help);
        }
        row(ui, "Mach", format!("{:.2}", s.mach), l.t("0,8 ile 1,2 arasında sürükleme en belirsizdir", "Between 0.8 and 1.2 the drag is the least certain"));
    }
    simulated(app, ui, &r);
    differences(app, ui, &r);
}

fn signed(v: f64, decimals: usize) -> String {
    if v < 0.0 { format!("−{:.decimals$}", -v) } else { format!("{v:.decimals$}") }
}

/// The parts of the drag as a bar.
fn shares(ui: &mut Ui, l: Lang, d: k3d_aero::rocket::Drag) {
    let parts = [
        (l.t("Sürtünme", "Friction"), d.friction(), theme::LATTICE_PROFILE),
        (l.t("Burun", "Nose"), d.nose + d.tail, theme::LATTICE_LIFT),
        (l.t("Kanatçık", "Fins"), d.fins, theme::LATTICE_INDUCED),
        (l.t("Taban", "Base"), d.base, theme::MUTED),
    ];
    let whole = d.total().max(1e-9);
    let block = ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 3.0;
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 7.0;
            for (name, c, color) in &parts {
                ui.label(RichText::new(format!("{name} {}", l.percent((100.0 * c / whole) as f32, 0))).size(12.0).color(*color));
            }
        });
        theme::share_bar(ui, parts.iter().map(|(_, c, color)| ((c / whole) as f32, *color)));
    });
    let mut help = String::from(l.t("Hızlı hesabın sürüklemesinin payları, 0° açıda:", "Shares of the drag of the fast analysis, at 0°:"));
    for (name, c) in [
        (l.t("Gövde sürtünmesi", "Friction on the body"), d.body_friction),
        (l.t("Kanatçık sürtünmesi", "Friction on the fins"), d.fin_friction),
        (l.t("Burun basıncı", "Pressure on the nose"), d.nose),
        (l.t("Kuyruk konisi basıncı", "Pressure on the boat tail"), d.tail),
        (l.t("Kanatçık basıncı", "Pressure on the fins"), d.fins),
        (l.t("Taban emişi, motor sönük", "Suction at the base, motor off"), d.base),
    ] {
        help += &format!("\n{name}: {c:.3}");
    }
    block.response.on_hover_text(l.digits(help));
}

/// What the flow simulation says about the same force.
fn simulated(app: &Studio, ui: &mut Ui, r: &RocketReport) {
    let (l, e) = (app.lang, &app.engine);
    theme::caption(ui, l.t("Simülasyon (nitel)", "Simulation (qualitative)"));
    let across = e.cells_across();
    if across < RELIABLE_CELLS_PER_DIAMETER {
        let needed = RELIABLE_CELLS_PER_DIAMETER;
        let text = match l {
            Lang::Turkish => format!("Gövde çapında {across:.0} hücre var, en az {needed:.0} gerekir. Tünel başlığından daha çok hücre seçin."),
            Lang::English => format!("{across:.0} cells across the body, it takes at least {needed:.0}. Choose more cells under Tunnel."),
        };
        return theme::warning(ui, &text);
    }
    let straight = e.beta == 0.0;
    let (cn, centre) = rocket::flow_values(e.metrics.mean, e.alpha);
    let help = l.t(
        "Yalnız yunuslama düzleminde. CN hızlı hesaptan 4°'de dörtte bire kadar, 8°'de %11'e kadar büyük, basınç merkezi 0,2-0,7 kalibre daha önde çıktı (5 ve 8 milyon hücre). Gelen havanın türbülansı CN'yi ±0,2 oynatır. Kanatçıklar hücrelerden ince olduğu için akışta daha kalındır.",
        "In the plane of pitch only. CN came out larger than in the fast analysis, by up to a quarter at 4° and 11% at 8°, and the centre of pressure 0.2 to 0.7 calibres further forward (5 and 8 million cells). The turbulence of the air moves CN by up to 0.2. The fins are thinner than the cells, so they are thicker in the flow.",
    );
    let known = r.state.as_ref().ok().and_then(|s| s.lift.at(f64::from(e.alpha))).filter(|_| straight && RocketReport::is_alone(app.scene()));
    // Beside each other: the flow, and the fast analysis at the same angle.
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 56.0), Sense::hover());
    let painter = ui.painter();
    let small = FontId::proportional(12.0);
    let place = |row: usize, column: f32| pos2(rect.left() + rect.width() * column, rect.top() + 9.0 + 19.0 * row as f32);
    const COLUMNS: [f32; 2] = [0.72, 1.0];
    painter.text(place(0, COLUMNS[0]), Align2::RIGHT_CENTER, l.t("akış", "flow"), small.clone(), theme::WARNING);
    painter.text(place(0, COLUMNS[1]), Align2::RIGHT_CENTER, l.t("hızlı hesap", "fast analysis"), small, theme::ACCENT);
    let none = || "–".to_string();
    let rows = [
        (l.t("Normal kuvvet, CN", "Normal force, CN"), format!("{:.2}", (100.0 * cn).round() / 100.0 + 0.0), known.map_or_else(none, |k| format!("{:.2}", k.0))),
        (l.t("Basınç merkezi", "Centre of pressure"), centre.map_or_else(none, |x| centimetres(f64::from(x) * r.rocket.length)), known.map_or_else(none, |k| centimetres(k.1))),
    ];
    let shade = if e.metrics.settled() || e.metrics.is_moving() { theme::TEXT } else { theme::MUTED };
    for (i, (name, flow, fast)) in rows.into_iter().enumerate() {
        painter.text(place(i + 1, 0.0), Align2::LEFT_CENTER, name, FontId::proportional(14.0), theme::TEXT);
        painter.text(place(i + 1, COLUMNS[0]), Align2::RIGHT_CENTER, l.digits(flow), FontId::monospace(13.0), shade);
        painter.text(place(i + 1, COLUMNS[1]), Align2::RIGHT_CENTER, l.digits(fast), FontId::monospace(13.0), theme::TEXT);
    }
    response.on_hover_text(help);
    theme::note(ui, l.t(
        "Akışta kanatçıklar en az 1,5 hücre kalındır. Bu yüzden simülasyonun sürüklemesi 3-5 kat yüksek çıkar ve burada yazılmaz.",
        "In the flow the fins are at least 1.5 cells thick. The simulated drag is therefore 3 to 5 times too high, and is not written here.",
    ));
}

/// Both designs, from the fast analysis.
fn differences(app: &Studio, ui: &mut Ui, a: &RocketReport) {
    let Some(b) = beside(app) else { return };
    let l = app.lang;
    let of = |f: &dyn Fn(&RocketReport) -> Option<f64>, least: f32| {
        let [a, b] = [a, &b].map(|r| f(r).map_or(f32::NAN, |v| v as f32));
        Compared::new(a, b, least, 0.0)
    };
    ui.add_space(4.0);
    let title = l.t("Hızlı hesap", "Fast analysis");
    theme::compared_rows(ui, l, title, theme::ACCENT, &[
        (l.t("Marj", "Margin"), of(&|r| r.margin(), 5e-3), |v| format!("{v:.2}")),
        (l.t("Bas. m., cm", "CP, cm"), of(&|r| r.centre().map(|x| 100.0 * x), 0.05), |v| format!("{v:.1}")),
        ("CD", of(&|r| r.state.as_ref().ok().map(|s| s.drag.total()), 5e-4), |v| format!("{v:.3}")),
        (l.t("Sürükl., N", "Drag, N"), of(&|r| r.drag_newtons(), 5e-3), |v| format!("{v:.2}")),
        (l.t("Tepe, m", "Top, m"), of(&|r| flight::flown(r).as_ref().as_ref().ok().map(|f| f.top.height), 0.5), |v| format!("{v:.0}")),
    ]);
}

/// Centre of gravity and centre of pressure on the axis of the rocket, with the names above and below.
pub fn marks(engine: &Engine, l: Lang, ui: &Ui, view: Projection, labelled: bool) {
    let Some((marks, verdict)) = flow::marks(engine) else { return };
    let painter = ui.painter();
    let small = FontId::proportional(12.0);
    for (mark, place, metres) in marks {
        let Some(at) = view.to_screen(place) else { continue };
        let (name, side, color) = match mark {
            Mark::Gravity => (l.t("Ağırlık merkezi", "Centre of gravity"), 1.0, theme::TEXT),
            Mark::Pressure => (l.t("Basınç merkezi", "Centre of pressure"), -1.0, verdict.map_or(theme::TEXT, verdict_color)),
        };
        if labelled {
            let text = l.digits(format!("{name}, {:.1} cm", 100.0 * metres));
            let galley = painter.layout_no_wrap(text, small.clone(), color);
            // One above and one below, clear of the body and of each other.
            let place = Align2::CENTER_CENTER.anchor_size(at + vec2(0.0, 58.0 * side), galley.size());
            painter.line_segment([at, pos2(at.x, if side > 0.0 { place.top() } else { place.bottom() })], Stroke::new(1.0, color.gamma_multiply(0.6)));
            painter.rect_filled(place.expand2(vec2(5.0, 2.0)), 4.0, OVERLAY_FILL);
            painter.galley(place.min, galley, color);
        }
        match mark {
            Mark::Gravity => gravity_symbol(painter, at, color),
            Mark::Pressure => pressure_symbol(painter, at, color),
        }
    }
}

/// The size is that of the rocket, which has fields of its own.
pub fn real_speed(app: &mut Studio, ui: &mut Ui) {
    let name = app.lang.t("Hız", "Speed");
    theme::slider(ui, name, &mut app.analysis.settings.speed, 2.0..=300.0, Unit { suffix: " m/s", decimals: 0, logarithmic: true });
}

/// The plots that only a rocket has.
pub fn plots(l: Lang) -> [(Plot, &'static str); 2] {
    [(Plot::DragOverSpeed, "CD–V"), (Plot::Margin, l.t("Marj–α", "Margin–α"))]
}

/// The plots that all have, for a rocket: without the simulated drag, which is far too high, and with the lift of the
/// fast analysis.
pub fn adapt_chart<'a>(app: &'a Studio, chart: &mut Chart<'a>) {
    let l = app.lang;
    match app.plot {
        Plot::History => {
            chart.series.truncate(1);
            chart.x_label = l.t("CL, simülasyon; akış zamanı, roket boyu", "CL, simulation; flow time, lengths");
        }
        Plot::Polar => {
            chart.x_label = l.t("CL, hücum açısına göre (°)", "CL against angle of attack (°)");
            for s in &mut chart.series {
                (s.name, s.color) = (l.t("simülasyon", "simulation"), SERIES[1]);
            }
            chart.series.insert(0, Series { name: l.t("hızlı hesap", "fast analysis"), points: lift_curve(app), dots: false, color: theme::ACCENT });
        }
        _ => {}
    }
}

/// Drag over speed: friction, pressure and base over each other.
pub fn drag_chart(app: &Studio) -> Chart<'_> {
    let l = app.lang;
    let points = |r: &RocketReport, i: usize| r.drag_over_speed().iter().map(|p| [p[0] as f32, p[i] as f32]).collect::<Vec<_>>();
    let r = report(app);
    let line = |i: usize| r.as_ref().map(|r| points(r, i)).unwrap_or_default();
    let mut series = vec![
        Series { name: l.t("Sürtünme", "Friction"), points: line(1), dots: false, color: theme::LATTICE_PROFILE },
        Series { name: l.t("+ basınç", "+ pressure"), points: line(2), dots: false, color: theme::LATTICE_INDUCED },
        Series { name: l.t("+ taban", "+ base"), points: line(3), dots: false, color: theme::TEXT },
    ];
    if let Some(b) = beside(app) {
        series.push(Series { name: "B", points: points(&b, 3), dots: false, color: theme::DESIGN_B });
    }
    Chart {
        x_label: l.t("CD, hıza göre (m/s), hızlı hesap", "CD over speed (m/s), fast analysis"),
        x_short: "V",
        series,
        empty: l.t("Bu ölçülerle hesaplanamıyor", "Cannot be calculated with these dimensions"),
        from_zero: true,
        cursor: Some(app.analysis.settings.speed),
        stacked: 3,
        ..Default::default()
    }
}

pub fn margin_chart(app: &Studio) -> Chart<'_> {
    let l = app.lang;
    let points = |r: &RocketReport| r.margin_over_angle().iter().map(|p| [p[0] as f32, p[1] as f32]).collect::<Vec<_>>();
    let r = report(app);
    let mut series = vec![Series { name: l.t("Marj", "Margin"), points: r.as_ref().map(points).unwrap_or_default(), dots: false, color: SERIES[0] }];
    if let Some(b) = beside(app) {
        series.insert(0, Series { name: "B", points: points(&b), dots: false, color: theme::DESIGN_B });
    }
    Chart {
        x_label: l.t("Marj (kalibre), açıya göre (°), hızlı hesap", "Margin (calibres) over angle (°), fast analysis"),
        x_short: "α",
        series,
        empty: l.t("Bu hızda ya da ölçülerle hesaplanamıyor", "Cannot be calculated at this speed or with these dimensions"),
        from_zero: true,
        cursor: r.map(|r| r.angle as f32),
        ..Default::default()
    }
}

/// Lift of the fast analysis over the angles of the sweep, for the plot of the simulated one.
fn lift_curve(app: &Studio) -> Vec<[f32; 2]> {
    let Some(r) = report(app) else { return vec![] };
    (-6..=10).filter_map(|a| r.lift_at(f64::from(a)).map(|c| [a as f32, c as f32])).collect()
}

/// Under the plots, what limits them. A sweep of the angles would take a quarter of an hour: a rocket is many cells
/// long, and the fast curve is there already.
pub fn plot_note(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    match app.plot {
        Plot::Margin => theme::note(ui, l.t(
            "Eğik uçan gövde de taşır ve basınç merkezini öne çeker. Arcas ölçümünde merkez 8°'de hesaptan yaklaşık 1 kalibre ya da daha çok gerideydi (temkinli taraf). 2°'nin altında ve Mach 0,8'e yakın hesaplanan marj fazla büyüktür.",
            "The body carries lift too when it flies at an angle, which pulls the centre of pressure forward. In the Arcas test the centre lay about 1 calibre or more behind the calculated one at 8° (the careful side). Below 2° and near Mach 0.8 the calculated margin is too large.",
        )),
        Plot::DragOverSpeed => theme::note(ui, l.t("Ses hızının üstü ve ne kadar yükseldiği: Analiz penceresi.", "Faster than sound, and how high it goes: the window Analysis.")),
        _ => return,
    };
}

/// For test scripts.
pub fn state(app: &Studio) -> Value {
    report(app).map_or(Value::Null, |r| json!({
        "margin": r.margin(), "centre": r.centre(), "gravity": r.gravity, "length": r.rocket.length, "drag": r.drag_newtons(), "problem": r.state.as_ref().err().map(|p| format!("{p:?}")),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_verdict_has_words() {
        for l in [Lang::Turkish, Lang::English] {
            for v in [Verdict::Unstable, Verdict::Marginal, Verdict::Stable, Verdict::Overstable] {
                assert!(!verdict_text(v, l).0.is_empty() && verdict_text(v, l).1.len() > 20);
            }
        }
        assert_eq!((signed(-0.456, 2), signed(1.9, 2)), ("−0.46".to_string(), "1.90".to_string()));
    }
}
