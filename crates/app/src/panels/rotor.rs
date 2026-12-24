//! Propellers and helicopter rotors: their fields in the inspector, their page in the analysis window
//! and their numbers in the measurement panel. All of it comes from the fast analysis.

use super::analysis::{chart, series};
use crate::{
    actions::Edit,
    app::Studio,
    compare::Compared,
    i18n::Lang,
    plots::{self, Chart, Series},
    rotor::{self, Now, Problem, RotorReport, WIDE_BLADE},
    section_editor::Section,
    theme::{self, DEGREES, LOG, PLAIN, SERIES, Unit},
};
use eframe::egui::*;
use k3d_aero::rotor::State;
use k3d_geom::{
    rotor::{RotorKind, RotorParams},
    scene::Shape as Body,
};
use std::{ops::RangeInclusive, sync::Arc};

const METRES: Unit = Unit { suffix: " m", decimals: 3, logarithmic: true };
const PER_TURN: Unit = Unit { suffix: " m", decimals: 3, logarithmic: false };
const SPEED: Unit = Unit { suffix: " m/s", decimals: 1, logarithmic: false };
const MASS: Unit = Unit { suffix: " kg", ..LOG };
const RPM_RANGE: RangeInclusive<f32> = 50.0..=30000.0;
const MASS_RANGE: RangeInclusive<f32> = 0.05..=50000.0;

/// Below this the section solver is a guess.
const LOW_RE: f64 = 5e4;
/// Sine of the angle between the axis and the wind up to which a propeller is calculated as if it had none: 20 degrees.
const STRAIGHT: f64 = 0.94;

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
    let before = app.scene().rotor_diameter();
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
    if let (true, Some(before), Some(after)) = (app.scene().is_led_by_rotor(), before, app.scene().rotor_diameter())
        && before != after
    {
        app.analysis.settings.chord_m *= after / before;
        let setup = app.setup();
        app.history.adopt(setup);
    }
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
        ui.scope(|ui| theme::slider(ui, l.t("Kütle", "Mass"), &mut p.mass, MASS_RANGE, MASS)).response.on_hover_text(help);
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
            let edit = TextEdit::singleline(&mut app.naca_input).id_salt("naca").desired_width(56.0);
            let field = ui.add(edit.hint_text(l.t("özel", "custom")));
            theme::mark(ui, "naca field", field.rect);
            if field.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter)) {
                app.apply_naca();
            }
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

/// Object of the rotor that the page and the panel are about: the selected one, else the first.
fn shown(app: &Studio) -> Option<usize> {
    let rotors: Vec<usize> = app.scene().rotors().map(|r| r.0).collect();
    app.selected.filter(|i| rotors.contains(i)).or(rotors.first().copied())
}

fn problem_text(problem: &Problem, l: Lang) -> String {
    match problem {
        Problem::Section(name, re) => {
            let [a, b] = re.map(|r| l.short_re(r as f32));
            match l {
                Lang::Turkish => format!("{name} kesiti için Re {a} ile {b} arasında çözüm bulunamadı. Kesiti, veteri ya da devri değiştirin."),
                Lang::English => format!("No solution was found for the section {name} between Re {a} and {b}. Change the section, the chord or the rotation."),
            }
        }
        Problem::TooHeavy => l.t(
            "Rotor bu ağırlığı taşıyamıyor: pallar daha önce kopuyor. Devri, çapı ya da veteri artırın veya kütleyi azaltın.",
            "The rotor cannot carry this weight: the blades stall before. Raise rotation, diameter or chord, or reduce the mass.",
        ).into(),
        Problem::Other(_) => l.t("Bu rotor için çözüm bulunamadı. Ölçüleri olağandışı olabilir.", "No solution was found for this rotor. Its dimensions may be unusual.").into(),
    }
}

/// What the reader has to know before trusting the numbers.
pub fn warnings(r: &RotorReport, l: Lang) -> Vec<String> {
    let mut out = vec![];
    let mut say = |tr: String, en: String| out.push(l.digits(l.t(&tr, &en).to_string()));
    if r.is_compressed() {
        let m = r.tip_mach();
        say(format!("Uçta Mach {m:.2}: hava sıkışıyor, gerçek güç daha yüksek."), format!("Mach {m:.2} at the tip: the air compresses, the real power is higher."));
    }
    match &r.now {
        Now::Axial(a) => {
            if a.stalled_share() > 0.1 {
                let [tr, en] = [Lang::Turkish, Lang::English].map(|l| l.percent(100.0 * a.stalled_share() as f32, 0));
                say(format!("Palın {tr} kadarında akış kopmuş (grafikte kırmızı)."), format!("The flow has separated on {en} of the blade (red in the plot)."));
            }
            match a.state {
                State::VortexRing => say("Rotor kendi izinin içine iniyor (girdap halkası): sayılar yalnız fikir verir.".into(), "The rotor sinks into its own wake (vortex ring): the numbers are only a guide.".into()),
                State::Windmill => say("Rüzgâr pervaneyi döndürüyor: güç vermiyor, alıyor.".into(), "The wind drives the propeller: it takes power from the air.".into()),
                State::Brake => say("Bu devirde pervane çekmiyor, frenliyor. Devri artırın.".into(), "At this rotation the propeller brakes instead of pulling. Raise the rotation.".into()),
                State::Propeller => {}
            }
        }
        Now::Forward(f) => {
            if f.stall_warning() {
                say("Geri giden palda kopma: bu hız rotorun sınırına yakın.".into(), "Stall on the retreating blade: this speed is near the limit of the rotor.".into());
            }
        }
    }
    if r.is_propeller() && r.job.speed > 0.0 && r.job.lean.abs() < STRAIGHT {
        let angle = 90.0 - r.job.lean.abs().asin().to_degrees();
        say(format!("Pervane rüzgâra {angle:.0}° eğik: yandan gelen hava hesapta yok."), format!("The propeller stands {angle:.0}° to the wind: the air from the side is left out."));
    }
    let width = r.width();
    if width > WIDE_BLADE {
        say(
            format!("Pal kısa ve geniş (veter/yarıçap {width:.2}): itki %45'e kadar fazla çıkabilir."),
            format!("The blade is short and wide (chord over radius {width:.2}): the thrust can be up to 45% too high."),
        );
    }
    let re = f64::from(r.job.params.rpm) * std::f64::consts::PI / 30.0 * 0.75 * r.rotor.radius * r.rotor.at(0.75).0 / 1.46e-5;
    if re < LOW_RE {
        let k = re / 1e3;
        say(format!("Pal çok küçük ya da yavaş (Re {k:.0} bin): kesit hesabı burada güvenilmez."), format!("The blade is very small or slow (Re {k:.0}k): the section solver is unreliable here."));
    }
    out
}

pub fn warning(ui: &mut Ui, text: &str) {
    ui.label(RichText::new(text).size(12.0).color(theme::WARNING));
}

pub fn newtons(n: f64) -> String {
    super::measure::newtons_text(n as f32)
}

pub fn watts(p: f64) -> String {
    match p.abs() {
        a if a >= 1e5 => format!("{:.0} kW", p / 1e3),
        a if a >= 1e3 => format!("{:.1} kW", p / 1e3),
        a if a >= 10.0 => format!("{p:.0} W"),
        _ => format!("{p:.2} W"),
    }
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

/// In the measurement panel.
pub fn summary(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(index) = shown(app) else { return };
    let name = l.name(&app.scene().objects[index].name).to_string();
    theme::caption(ui, &format!("{name}, {}", l.t("hızlı hesap", "fast analysis")));
    match app.engine.rotors.of(index) {
        None => drop(theme::note(ui, l.t("Hesaplanıyor…", "Calculating…"))),
        Some(Err(e)) => warning(ui, &problem_text(e, l)),
        Some(Ok(r)) => {
            ui.columns(2, |c| {
                big(&mut c[0], l.t("İtki", "Thrust"), newtons(r.thrust()));
                big(&mut c[1], l.t("Güç", "Power"), watts(r.power()));
            });
            let (name, value, help) = quality(r, l);
            theme::row(ui, name, value).on_hover_text(help);
            theme::row(ui, l.t("Uç hızı, Mach", "Tip speed, Mach"), format!("{:.2}", r.tip_mach()));
            warnings(r, l).iter().for_each(|w| warning(ui, w));
            if app.engine.is_load_held_back() {
                warning(ui, l.t("Pallar havayı itmekten çok karıştırıyor; ızgara bu yükün yalnız bir kısmını taşır.", "The blades stir the air more than they push it; the grid takes only a part of this load."));
            } else if r.is_brake_limited(f64::from(app.engine.wind)) {
                warning(ui, l.t("Rotor havayı neredeyse durduruyor; akışa bu frenin yalnız bir kısmı verilir.", "The rotor nearly stops the air; only a part of this brake acts on the flow."));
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
        super::measure::compared_rows(ui, l, "Rotor", theme::ACCENT, &[
            (l.t("İtki, N", "Thrust, N"), of(&|r| r.thrust()), three_digits),
            (l.t("Güç, W", "Power, W"), of(&|r| r.power()), three_digits),
            (last, of(&quality), |v| format!("{v:.1}")),
        ]);
    }
    if let Some(problem) = &app.engine.rotor_problem {
        warning(ui, problem.text(l));
    }
    if app.scene().rotors().count() > rotor::MOST {
        warning(ui, &format!("{} {}.", l.t("Akışa etki eden rotor sayısı en çok", "Rotors that can act on the flow: at most"), rotor::MOST));
    }
}

fn three_digits(v: f32) -> String {
    match v.abs() {
        a if a >= 100.0 => format!("{v:.0}"),
        a if a >= 10.0 => format!("{v:.1}"),
        _ => format!("{v:.2}"),
    }
}

fn big(ui: &mut Ui, title: &str, value: String) {
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        ui.label(RichText::new(title).size(13.0).color(theme::MUTED));
        ui.label(RichText::new(theme::digits(ui.ctx(), value)).size(26.0).color(theme::TEXT));
    });
}

// ---- the page of the analysis window ----

/// The left side of the window while the page is open.
pub fn settings(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.spacing_mut().item_spacing.y = 4.0;
    let rotors: Vec<(usize, String)> = app.scene().rotors().map(|r| (r.0, l.name(&app.scene().objects[r.0].name).to_string())).collect();
    let Some(index) = shown(app) else { return };
    if rotors.len() > 1 {
        ui.horizontal_wrapped(|ui| {
            for (i, name) in &rotors {
                if theme::toggle(ui, *i == index, name).clicked() {
                    app.select(Some(*i));
                }
            }
        });
    }
    let Some(old) = params(app, index) else { return };
    let mut p = old.clone();
    let flight = p.kind == RotorKind::Helicopter;
    theme::caption(ui, l.t("Uçuş", "Flight"));
    let least = if app.scene().is_led_by_rotor() { 0.0 } else { 2.0 };
    theme::slider(ui, l.t("Hız", "Speed"), &mut app.analysis.settings.speed, least..=150.0, SPEED);
    theme::slider(ui, l.t("Devir, dev/dk", "Rotation, rpm"), &mut p.rpm, RPM_RANGE, Unit { decimals: 0, ..LOG });
    if flight {
        theme::slider(ui, l.t("Kütle", "Mass"), &mut p.mass, MASS_RANGE, MASS);
    }
    let report = app.engine.rotors.of(index).and_then(|r| r.as_ref().ok()).cloned();
    theme::foldout(ui, l.t("Varsayımlar", "Assumptions"), |ui| {
        if flight {
            let mut area = p.drag_area.unwrap_or_else(|| rotor::usual_drag_area(f64::from(p.mass)) as f32);
            let help = l.t("Gövdenin sürükleme alanı f = D/q. Dokunmazsanız kütleden tahmin edilir.", "Drag area of the fuselage, f = D/q. Guessed from the mass unless you change it.");
            if ui.scope(|ui| theme::slider(ui, l.t("Sürükleme alanı", "Drag area"), &mut area, 0.001..=10.0, Unit { suffix: " m²", decimals: 3, logarithmic: true })).inner {
                p.drag_area = Some(area);
            }
            theme::note(ui, help);
            let mut share = 100.0 * p.extra;
            if theme::slider(ui, l.t("Kuyruk rotoru", "Tail rotor"), &mut share, 0.0..=30.0, theme::PERCENT) {
                p.extra = 0.01 * share;
            }
            theme::note(ui, l.t("Ana rotor gücünün payı, dişli kaybıyla", "Share of the power of the main rotor, with the gears"));
            let mut engine = p.power.unwrap_or(0.0);
            if theme::slider(ui, l.t("Motor gücü", "Engine"), &mut engine, 0.0..=5000.0, Unit { suffix: " kW", decimals: 1, logarithmic: true }) {
                p.power = (engine > 0.0).then_some(engine);
            }
            theme::note(ui, l.t("0: bilinmiyor. Girilince en yüksek hız ve askı tavanı da çıkar.", "0: unknown. With it come top speed and hover ceiling."));
        }
        let s = &mut app.analysis.settings;
        theme::slider(ui, "Ncrit", &mut s.ncrit, 1.0..=14.0, PLAIN);
        theme::slider(ui, l.t("Geçiş, x/c", "Trip, x/c"), &mut s.trip, 0.02..=1.0, PLAIN);
        theme::note(ui, l.t("Pürüzlü pal için geçişi 0,05 yapın.", "For rough blades set the trip to 0.05."));
    });
    change(app, index, p);
    ui.separator();
    if let Some(r) = report {
        numbers(app, &r, ui);
    }
    if app.engine.rotors.is_busy() {
        theme::note(ui, l.t("Yeniden hesaplanıyor…", "Calculating again…"));
    }
}

fn numbers(app: &Studio, r: &RotorReport, ui: &mut Ui) {
    let l = app.lang;
    ui.spacing_mut().item_spacing.y = 1.0;
    let row = |ui: &mut Ui, name: &str, text: String| drop(theme::row(ui, name, text));
    let geometry = |ui: &mut Ui| {
        row(ui, l.t("Doluluk", "Solidity"), format!("{:.3}", r.rotor.solidity()));
        row(ui, l.t("Uç hızı, Mach", "Tip speed, Mach"), format!("{:.2}", r.tip_mach()));
    };
    match (&r.now, &r.flight) {
        (Now::Axial(a), None) => {
            row(ui, "J", format!("{:.3}", a.j));
            row(ui, "CT", format!("{:.4}", a.ct));
            row(ui, "CP", format!("{:.4}", a.cp));
            row(ui, l.t("Tork", "Torque"), format!("{:.3} N·m", a.torque));
            row(ui, l.t("İndüklenen hız", "Induced speed"), format!("{:.1} m/s", a.induced));
            geometry(ui);
        }
        (now, Some(f)) => {
            theme::caption(ui, &l.digits(format!("V = {:.1} m/s", r.job.speed)));
            row(ui, l.t("Güç, toplam", "Power, total"), watts(match (now, &f.level) {
                // The same number as the large one above the plot.
                (Now::Forward(_), Some(c)) => c.power,
                _ => r.power() * (1.0 + f64::from(r.job.params.extra)),
            }));
            row(ui, l.t("Kolektif", "Collective"), format!("{:.1}°", r.collective()));
            if let Now::Forward(x) = now {
                row(ui, l.t("Siklik, ileri", "Cyclic, forward"), format!("{:.1}°", x.controls.longitudinal));
                row(ui, l.t("Siklik, yana", "Cyclic, sideways"), format!("{:.1}°", x.controls.lateral));
                row(ui, l.t("Konikleşme", "Coning"), format!("{:.1}°", x.flapping.coning));
            }
            if let Some(h) = &f.performance.hover {
                row(ui, l.t("Askı verimi FM", "Figure of merit"), format!("{:.2}", h.figure_of_merit));
                row(ui, l.t("Askıda iniş akımı", "Downwash in hover"), format!("{:.1} m/s", h.downwash));
            }
            if let Some(v) = f.performance.fastest {
                row(ui, l.t("En yüksek hız", "Top speed"), format!("{v:.0} m/s"));
            }
            if let Some(h) = f.ceiling {
                row(ui, l.t("Askı tavanı", "Hover ceiling"), if h >= 9000.0 { "> 9000 m".into() } else { format!("{h:.0} m") });
            }
            geometry(ui);
        }
        _ => {}
    }
    ui.separator();
    theme::note(ui, l.t(
        "Pal elemanı ve momentum kuramı, deniz seviyesinde. İleri uçuşta itki yaklaşık %10 doğru. Dururken aynı pal açısında %15-25, kısa ve geniş palda daha da fazla çıkar.",
        "Blade elements with momentum theory, at sea level. In forward flight thrust is good to about 10%. Standing still it comes out 15 to 25% too high for the same blade angle, and more for short wide blades.",
    ));
}

/// Keep the present curve, and the key of those kept.
fn keep_bar(app: &mut Studio, r: &Arc<RotorReport>, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal_wrapped(|ui| {
        if let Some(b) = beside(app, r) {
            ui.label(RichText::new(format!("• B: {}", b.title(l))).size(12.0).color(theme::DESIGN_B));
        }
        let help = l.t(
            "Eğriler soluk çizgi olarak kalır; pervaneyi değiştirip karşılaştırın. En çok dört eğri. CSV'ye de yazılır.",
            "The curves stay as pale lines; change the rotor and compare. Up to four. They are in the CSV as well.",
        );
        if theme::button(ui, l.t("Bu eğriyi sakla", "Keep this curve")).on_hover_text(help).clicked() {
            app.engine.rotors.keep(r);
        }
        if app.engine.rotors.kept.is_empty() {
            return;
        }
        if theme::button(ui, l.t("Saklananları sil", "Clear kept")).clicked() {
            app.engine.rotors.kept.clear();
        }
        for (k, color) in app.engine.rotors.kept.iter().zip(theme::KEPT) {
            ui.label(RichText::new(format!("• {}", k.title(l))).size(12.0).color(color));
        }
    });
}

/// The rotor of the design B, of the same kind.
fn beside(app: &Studio, r: &RotorReport) -> Option<Arc<RotorReport>> {
    let b = app.compare.as_ref()?.pair.engine.rotors.good().find(|b| b.job.params.kind == r.job.params.kind)?;
    Some(b.clone())
}

/// Kept curves of the same kind, and that of B.
pub fn others(app: &Studio, r: &RotorReport) -> Vec<(Arc<RotorReport>, Color32)> {
    let kept = app.engine.rotors.kept.iter().cloned().zip(theme::KEPT).filter(|(k, _)| k.job.params.kind == r.job.params.kind);
    kept.chain(beside(app, r).map(|b| (b, theme::DESIGN_B))).collect()
}

/// The report that the page shows.
pub fn report(app: &Studio) -> Option<Arc<RotorReport>> {
    app.engine.rotors.of(shown(app)?)?.as_ref().ok().cloned()
}

pub fn page(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(index) = shown(app) else { return };
    let r = match app.engine.rotors.of(index) {
        None => return drop(theme::note(ui, l.t("Hesaplanıyor…", "Calculating…"))),
        Some(Err(e)) => return warning(ui, &problem_text(e, l)),
        Some(Ok(r)) => r.clone(),
    };
    match &r.flight {
        None => propeller(app, &r, ui),
        Some(_) => helicopter(app, &r, ui),
    }
}

fn propeller(app: &mut Studio, r: &Arc<RotorReport>, ui: &mut Ui) {
    let l = app.lang;
    ui.columns(3, |c| {
        big(&mut c[0], l.t("İtki", "Thrust"), newtons(r.thrust()));
        big(&mut c[1], l.t("Mil gücü", "Shaft power"), watts(r.power()));
        let (name, value, help) = quality(r, l);
        c[2].scope(|ui| big(ui, name, value)).response.on_hover_text(help);
    });
    warnings(r, l).iter().for_each(|w| warning(ui, w));
    keep_bar(app, r, ui);
    let mut lines: Vec<Series> = vec![];
    let values: [(&str, fn(&k3d_aero::rotor::AxialResult) -> f64); 3] =
        [(l.t("verim", "efficiency"), |p| p.efficiency.unwrap_or(f64::NAN)), ("10 CT", |p| 10.0 * p.ct), ("10 CP", |p| 10.0 * p.cp)];
    for (k, color) in others(app, r) {
        lines.extend(values.map(|(_, f)| series("", color, k.curve.iter().map(|p| (p.j, f(p))).filter(|p| p.1.is_finite()))));
    }
    lines.extend(values.iter().zip(SERIES).map(|((name, f), color)| series(name, color, r.curve.iter().map(|p| (p.j, f(p))).filter(|p| p.1.is_finite()))));
    ui.label(RichText::new(l.t("İlerleme oranına göre (çizgi: şimdiki hız)", "Over the advance ratio (line: present speed)")).size(13.0).strong());
    plots::show(ui, &Chart {
        x_label: l.t("J = hız / (devir × çap)", "J = speed / (rotation × diameter)"),
        x_short: "J",
        series: lines,
        from_zero: true,
        cursor: Some(r.advance_ratio() as f32),
        height: 230.0,
        empty: "–",
        ..Default::default()
    });
    blade_chart(r, ui, l);
}

/// Load along a blade; what is stalled in red.
fn blade_chart(r: &RotorReport, ui: &mut Ui, l: Lang) {
    let points = r.along_blade(0.0);
    let mut lines = vec![series(l.t("itki, N/m", "thrust, N/m"), theme::LATTICE_LIFT, points.iter().map(|p| (p.r, p.thrust)))];
    let mut named = false;
    for run in points.chunk_by(|a, b| a.stalled == b.stalled).filter(|run| run[0].stalled) {
        let name = if std::mem::replace(&mut named, true) { "" } else { l.t("kopmuş", "stalled") };
        lines.push(series(name, theme::STALLED, run.iter().map(|p| (p.r, p.thrust))));
    }
    chart(ui, l.t("Pal boyunca yük, tek pal", "Load along one blade"), (l.t("Yarıçap payı r/R", "Share of the radius r/R"), "r/R"), lines, true);
}

fn helicopter(app: &mut Studio, r: &Arc<RotorReport>, ui: &mut Ui) {
    let l = app.lang;
    let Some(f) = &r.flight else { return };
    let speed = |v: Option<(f64, f64)>| v.map_or("–".into(), |(v, _)| format!("{v:.0} m/s"));
    ui.columns(4, |c| {
        let hover = f.performance.hover.as_ref();
        big(&mut c[0], l.t("Askı gücü", "Hover power"), hover.map_or("–".into(), |h| watts(h.power)));
        big(&mut c[1], l.t("Disk yükü", "Disc loading"), hover.map_or("–".into(), |h| format!("{:.0} N/m²", h.disc_loading)));
        let help = l.t("En az güç isteyen hız: en uzun süre havada kalınır.", "The speed that needs least power: longest in the air.");
        c[2].scope(|ui| big(ui, l.t("En uzun süre", "Longest endurance"), speed(f.performance.endurance))).response.on_hover_text(help);
        let help = l.t("Yol başına en az enerji isteyen hız: en uzağa gidilir.", "The speed that needs least energy per way: farthest.");
        c[3].scope(|ui| big(ui, l.t("En uzun menzil", "Longest range"), speed(f.performance.range))).response.on_hover_text(help);
    });
    warnings(r, l).iter().for_each(|w| warning(ui, w));
    level_flight(app, r, ui);
    keep_bar(app, r, ui);
    ui.columns(2, |c| {
        power_chart(app, r, &mut c[0]);
        disc_map(r, &mut c[1], l);
    });
}

/// The disc has to lean forward for level flight. The model does not do so by itself, because its attitude is the user's.
fn level_flight(app: &mut Studio, r: &RotorReport, ui: &mut Ui) {
    let l = app.lang;
    let Some(level) = r.flight.as_ref().and_then(|f| f.level.as_ref()).filter(|_| matches!(r.now, Now::Forward(_))) else { return };
    let now = r.job.lean.clamp(-1.0, 1.0).asin().to_degrees();
    if (level.alpha - now).abs() < 0.3 {
        return;
    }
    let [wanted, now_text] = [level.alpha, now].map(|a| l.digits(format!("{a:.1}°")).replace('-', "−"));
    ui.horizontal_wrapped(|ui| {
        theme::note(ui, &match l {
            Lang::Turkish => format!("Düz uçuşta disk {wanted} durur; sahnede {now_text}."),
            Lang::English => format!("In level flight the disc stands at {wanted}; in the scene at {now_text}."),
        });
        if theme::button(ui, l.t("Modeli bu açıya getir", "Turn the model to it")).clicked() {
            let alpha = app.engine.alpha + (level.alpha - now) as f32;
            app.choose_alpha((alpha * 10.0).round() / 10.0);
        }
    });
}

/// Power over speed, its parts on top of each other.
fn power_chart(app: &Studio, r: &RotorReport, ui: &mut Ui) {
    let l = app.lang;
    let Some(f) = &r.flight else { return };
    let most = f.performance.curve.iter().map(|c| c.power).fold(0.0, f64::max);
    let (unit, name) = if most >= 2e3 { (1e3, "kW") } else { (1.0, "W") };
    let sum = |c: &k3d_aero::rotor::Cruise, n: usize| [c.induced, c.profile, c.parasite, c.extra][..=n].iter().sum::<f64>() / unit;
    let parts = [
        (l.t("indüklenen", "induced"), theme::LATTICE_INDUCED),
        (l.t("profil", "profile"), theme::LATTICE_PROFILE),
        (l.t("parazit", "parasite"), theme::LATTICE_LIFT),
        (l.t("kuyruk", "tail"), theme::MUTED),
    ];
    let mut lines: Vec<Series> = parts.iter().enumerate().map(|(n, (name, color))| series(name, *color, f.performance.curve.iter().map(|c| (c.speed, sum(c, n))))).collect();
    let stacked = lines.len();
    for (k, color) in others(app, r) {
        if let Some(f) = &k.flight {
            lines.push(series("", color, f.performance.curve.iter().map(|c| (c.speed, c.power / unit))));
        }
    }
    ui.label(RichText::new(format!("{}, {name}", l.t("Hıza göre güç", "Power over speed"))).size(13.0).strong());
    plots::show(ui, &Chart {
        x_label: l.t("Hız, m/s (çizgi: şimdiki)", "Speed, m/s (line: present)"),
        x_short: "V",
        series: lines,
        from_zero: true,
        cursor: Some(r.job.speed as f32),
        stacked,
        height: 300.0,
        empty: "–",
        ..Default::default()
    });
}

/// The load over the disc from above, nose up, with stalled and reversed regions.
fn disc_map(r: &RotorReport, ui: &mut Ui, l: Lang) {
    ui.label(RichText::new(l.t("Diskteki yük, üstten", "Load on the disc, from above")).size(13.0).strong());
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 300.0), Sense::hover());
    theme::mark(ui, "disc map", rect);
    let painter = ui.painter_at(rect);
    let radius = (0.5 * rect.height() - 34.0).min(0.5 * rect.width() - 62.0).max(20.0);
    let centre = pos2(rect.center().x, rect.center().y - 4.0);
    const TURNS: usize = 72;
    let place = |share: f64, azimuth: f64| {
        let (s, c) = azimuth.to_radians().sin_cos();
        centre + vec2(s as f32, c as f32) * (share as f32 * radius)
    };
    let step = 360.0 / TURNS as f64;
    let slices: Vec<Vec<rotor::BladePoint>> = (0..TURNS).map(|k| r.along_blade((k as f64 + 0.5) * step)).collect();
    let most = slices.iter().flatten().map(|p| p.thrust).fold(1e-9, f64::max);
    let mut mesh = Mesh::default();
    let mut stalled = false;
    for (k, points) in slices.iter().enumerate() {
        for (i, p) in points.iter().enumerate() {
            let inner = if i == 0 { r.rotor.root } else { 0.5 * (points[i - 1].r + p.r) };
            let outer = points.get(i + 1).map_or(1.0, |q| 0.5 * (p.r + q.r));
            stalled |= p.stalled;
            let color = match p.thrust {
                _ if p.stalled => theme::STALLED,
                t if t >= 0.0 => theme::CANVAS.lerp_to_gamma(theme::LATTICE_LIFT, (t / most) as f32),
                t => theme::CANVAS.lerp_to_gamma(theme::LATTICE_INDUCED, (-t / most).min(1.0) as f32),
            };
            let (a, b) = (k as f64 * step, (k + 1) as f64 * step);
            let first = mesh.vertices.len() as u32;
            for at in [place(inner, a), place(outer, a), place(outer, b), place(inner, b)] {
                mesh.colored_vertex(at, color);
            }
            mesh.add_triangle(first, first + 1, first + 2);
            mesh.add_triangle(first, first + 2, first + 3);
        }
    }
    painter.add(Shape::mesh(mesh));
    painter.circle_stroke(centre, radius, Stroke::new(1.0, theme::RULE));
    let small = FontId::proportional(12.0);
    let name = painter.text(centre - vec2(0.0, radius + 5.0), Align2::CENTER_BOTTOM, l.t("uçuş yönü", "flight"), small.clone(), theme::MUTED);
    let tip = pos2(name.right() + 10.0, name.top() + 3.0);
    painter.arrow(tip + vec2(0.0, name.height() - 6.0), vec2(0.0, 6.0 - name.height()), Stroke::new(1.5, theme::MUTED));
    // Where the names of the two sides do not fit beside the disc they are left out rather than cut.
    if 0.5 * rect.width() - radius > 58.0 {
        for (side, align, name) in [(1.0, Align2::LEFT_CENTER, l.t("ilerleyen\npal", "advancing\nblade")), (-1.0, Align2::RIGHT_CENTER, l.t("geri giden\npal", "retreating\nblade"))] {
            painter.text(centre + vec2(side * (radius + 6.0), 0.0), align, name, small.clone(), theme::MUTED);
        }
    }
    let unit = l.t("N/m, tek pal", "N/m, one blade");
    let mut text = format!("{}: {most:.0} {unit}", l.t("en açık mavi", "palest blue"));
    if stalled {
        text += l.t("   kırmızı: kopmuş", "   red: stalled");
    }
    painter.text(pos2(centre.x, rect.bottom() - 2.0), Align2::CENTER_BOTTOM, theme::digits(ui.ctx(), text), small, theme::MUTED);
}
