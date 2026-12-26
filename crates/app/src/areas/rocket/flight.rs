//! The page about flying: motor and rail on the left, and how high, how fast and how steadily the rocket goes with them.

use super::{beside, change, report, verdict_text};
use crate::shell::{
    app::Studio,
    plots::{self, Chart, Mark, Series},
    theme::{self, DEGREES, SERIES, Unit},
};
use k3d_aero::rocket::{Flight, Grounded, Launch, Moment, Motor, Rocket};
use k3d_core::{
    analysis::rocket::{RocketReport, flight_notes, grounded_text, steadiness},
    project::{
        export::{self, Table},
        setup::Page,
    },
    text::{Lang, Message},
};
use eframe::egui::*;
use k3d_geom::rocket::{LaunchParams, RocketParams};
use serde_json::{Value, json};
use std::{cell::RefCell, collections::VecDeque, path::Path, rc::Rc};

const IMPULSE: Unit = Unit { suffix: " Ns", decimals: 1, logarithmic: true };
const NEWTONS: Unit = Unit { suffix: " N", decimals: 1, logarithmic: true };
const GRAMS: Unit = Unit { suffix: " g", decimals: 1, logarithmic: true };
const MILLIMETRES: Unit = Unit { suffix: " mm", decimals: 0, logarithmic: false };
const METRES: Unit = Unit { suffix: " m", decimals: 1, logarithmic: false };
const HEIGHT: Unit = Unit { suffix: " m", decimals: 0, logarithmic: false };
const G: f64 = 9.80665;

pub fn page(l: Lang) -> (Page, &'static str) {
    (Page::Flight, l.t("Uçuş", "Flight"))
}

/// Usual sizes, no product of anybody: newton seconds, newtons, kilograms of propellant, length and diameter in metres.
const EXAMPLES: [(&str, [f32; 5]); 8] = [
    ("C", [9.0, 6.0, 0.011, 0.070, 0.018]),
    ("E", [32.0, 16.0, 0.022, 0.095, 0.024]),
    ("G", [120.0, 80.0, 0.062, 0.125, 0.029]),
    ("H", [230.0, 160.0, 0.120, 0.190, 0.038]),
    ("I", [480.0, 280.0, 0.250, 0.330, 0.038]),
    ("J", [1000.0, 450.0, 0.520, 0.330, 0.054]),
    ("K", [2000.0, 800.0, 1.030, 0.580, 0.054]),
    ("M", [6000.0, 1800.0, 3.000, 0.580, 0.098]),
];

fn example(old: &LaunchParams, [impulse, thrust, propellant, motor_length, motor_diameter]: [f32; 5]) -> LaunchParams {
    LaunchParams { motor: String::new(), curve: vec![], impulse, thrust, propellant, motor_length, motor_diameter, ..old.clone() }
}

/// The rocket that leads the scene, as it can be edited.
fn leading(app: &Studio) -> Option<(usize, RocketParams)> {
    app.scene().main_rocket().map(|(i, p, _)| (i, p.clone()))
}

/// Put the motor of a file into the rocket.
pub fn take_motor(app: &mut Studio, path: &Path) {
    let Some((index, old)) = leading(app) else { return };
    let read = std::fs::read(path).ok().and_then(|bytes| Motor::read(&String::from_utf8_lossy(&bytes)));
    let Some((name, motor)) = read else {
        return app.show_message(Message::new(
            "Dosyada motor bulunamadı. RASP biçiminde (.eng) bir dosya gerekir; thrustcurve.org verir.",
            "No motor was found in the file. It takes one in the RASP format (.eng), as thrustcurve.org has them.",
        ));
    };
    let new = RocketParams { launch: old.launch.with(name, &motor), ..old.clone() };
    change(app, index, &old, new);
}

/// Left of the charts.
pub fn settings(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some((index, old)) = leading(app) else { return };
    let mut p = old.clone();
    ui.spacing_mut().item_spacing.y = 4.0;
    let field = |ui: &mut Ui, name: &str, value: &mut f32, range: std::ops::RangeInclusive<f32>, unit: Unit, help: &str| {
        // A value from a file may lie outside; it is shown as it is.
        let range = range.start().min(*value)..=range.end().max(*value);
        let r = ui.scope(|ui| theme::slider(ui, name, value, range, unit));
        if !help.is_empty() {
            r.response.on_hover_text(help);
        }
        r.inner
    };
    theme::caption(ui, l.t("Motor", "Motor"));
    let from_file = !p.launch.curve.is_empty();
    let body = report(app).map_or(1.0, |r| r.rocket.diameter) as f32;
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        for (class, values) in EXAMPLES.into_iter().filter(|(_, v)| v[4] <= body) {
            let chosen = example(&p.launch, values);
            let help = l.t("Bu sınıftan alışılmış bir motor. Gerçek motorun değerlerini aşağıya yazın.", "A usual motor of this class. Enter the values of the real one below.");
            if theme::toggle(ui, p.launch == chosen, class).on_hover_text(help).clicked() {
                p.launch = chosen;
            }
        }
    });
    let mut path = None;
    let help = l.t("RASP biçiminde itki eğrisi (.eng). thrustcurve.org her motor için verir.", "A thrust curve in the RASP format (.eng). thrustcurve.org has one for every motor.");
    if theme::button(ui, l.t("Dosyadan, .eng…", "From a file, .eng…")).on_hover_text(help).clicked() {
        path = rfd::FileDialog::new().add_filter("RASP", &["eng"]).pick_file();
    }
    let m = &mut p.launch;
    if from_file {
        ui.label(RichText::new(&m.motor).strong());
    } else {
        let before = m.impulse;
        if field(ui, l.t("Toplam itki", "Impulse"), &mut m.impulse, 0.5..=40000.0, IMPULSE, l.t("Motorun verdiği itkinin zamanla çarpımı.", "Thrust times the time it lasts.")) {
            // The same kind of propellant, more of it.
            m.propellant *= m.impulse / before.max(1e-6);
        }
        field(ui, l.t("Ortalama itki", "Mean thrust"), &mut m.thrust, 0.5..=10000.0, NEWTONS, l.t("Motorun adındaki sayı: G80 ortalama 80 N verir.", "The number in its name: a G80 gives 80 N on the average."));
        let mut grams = 1000.0 * m.propellant;
        if field(ui, l.t("Yakıt", "Propellant"), &mut grams, 0.5..=20000.0, GRAMS, l.t("Yalnız yanan kısım. Boş kovan roketin kütlesinde sayılır.", "Only what burns. The empty case counts with the rocket.")) {
            m.propellant = grams / 1000.0;
        }
        theme::foldout(ui, l.t("Motorun boyutu", "Size of the motor"), |ui| {
            for (name, value, most) in [(l.t("Boy", "Length"), &mut m.motor_length, 1500.0), (l.t("Çap", "Diameter"), &mut m.motor_diameter, 160.0)] {
                let mut mm = 1000.0 * *value;
                if field(ui, name, &mut mm, 5.0..=most, MILLIMETRES, l.t("Yakıtın ağırlık merkezi motorun ortasında sayılır; motor roketin sonundadır.", "The propellant counts as lying around the middle of the motor, which sits at the end of the rocket.")) {
                    *value = mm / 1000.0;
                }
            }
        });
    }
    let motor = m.motor();
    if motor.is_sound() {
        let text = format!("{} {} · {:.2} {} · {:.0} m/s", l.t("sınıf", "class"), motor.class(), motor.burn(), l.t("sn yanar", "s burn"), motor.impulse() / motor.propellant.max(1e-9));
        theme::note(ui, &l.digits(text)).on_hover_text(l.t("Son sayı egzoz hızıdır: yakıtın her kilosunun verdiği itki.", "The last number is the speed of the exhaust: what every kilogram of propellant gives."));
    }
    theme::caption(ui, l.t("Fırlatma", "Launch"));
    let help = l.t("Yanmış motorla, yakıtsız.", "With the burnt motor, without propellant.");
    field(ui, l.t("Kütle", "Mass"), &mut p.mass, 0.01..=200.0, super::MASS, help);
    let m = &mut p.launch;
    field(ui, l.t("Rampa", "Rail"), &mut m.rail, 0.3..=12.0, METRES, l.t("Roketi tutan çubuğun ya da rayın boyu.", "Length of the rod or rail that guides the rocket."));
    field(ui, l.t("Eğim", "Tilt"), &mut m.tilt, 0.0..=20.0, DEGREES, l.t("Rampanın düşeyden açısı.", "Of the rail from the vertical."));
    field(ui, l.t("Rakım", "Altitude"), &mut m.site, 0.0..=3000.0, HEIGHT, l.t("Fırlatma yerinin denizden yüksekliği. Yukarıda hava seyrektir, roket daha çok yükselir.", "Of the launch site over the sea. The air is thinner up there and the rocket climbs further."));
    change(app, index, &old, p);
    if let Some(path) = path {
        take_motor(app, &path);
    }
    ui.separator();
    theme::note(ui, l.t(
        "Durgun hava, roket burnunun gösterdiği yöne uçar. Rüzgâr, dönme ve paraşüt sayılmaz; gerçek uçuş genellikle biraz daha alçak olur.",
        "Still air; the rocket flies where its nose points. Wind, wobble and parachute are not counted; a real flight usually stays a little lower.",
    ));
    let help = l.t(
        "NASA'nın Super Loki roketinde, raporun sürükleme değerleriyle: 113,6 km; radarın da doğruladığı hesap 113,4 km. Sürükleme ölçülmüş iki roketle sınandı, bkz. DESIGN.md.",
        "Of NASA's Super Loki, with the drag given in its report: 113.6 km; the calculation that radar confirmed says 113.4 km. The drag was checked with two measured rockets, see DESIGN.md.",
    );
    theme::note(ui, l.t("Neyle sınandı?", "What was it checked with?")).on_hover_text(help);
}

/// The flights that were asked for last, of both designs. Panel and page want them in every frame.
pub(super) fn flown(r: &RocketReport) -> Rc<Result<Flight, Grounded>> {
    type Kept = VecDeque<(Rocket, Launch, Motor, Rc<Result<Flight, Grounded>>)>;
    thread_local!(static KEPT: RefCell<Kept> = const { RefCell::new(VecDeque::new()) });
    KEPT.with_borrow_mut(|kept| {
        if let Some(known) = kept.iter().find(|k| k.0 == r.rocket && k.1 == r.start && k.2 == r.motor) {
            return known.3.clone();
        }
        let new = Rc::new(r.launch());
        kept.push_front((r.rocket, r.start, r.motor.clone(), new.clone()));
        kept.truncate(2);
        new
    })
}

pub(super) fn height(metres: f64, l: Lang) -> String {
    l.digits(if metres < 10_000.0 { format!("{metres:.0} m") } else { format!("{:.1} km", 1e-3 * metres) })
}

fn cards(ui: &mut Ui, cards: [(&str, String, String, &str); 4]) {
    ui.columns(4, |c| {
        for (ui, (name, value, below, help)) in c.iter_mut().zip(cards) {
            let block = ui.scope(|ui| {
                ui.spacing_mut().item_spacing.y = 1.0;
                theme::number(ui, name, value);
                theme::note(ui, &below);
            });
            if !help.is_empty() {
                block.response.on_hover_text(help);
            }
        }
    });
}

fn line<'a>(f: &Flight, name: &'a str, color: Color32, of: impl Fn(&Moment) -> f64) -> Series<'a> {
    plots::series(name, color, f.path.iter().map(|m| (m.time, of(m))))
}

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(r) = report(app) else { return };
    let answer = flown(&r);
    let f = match &*answer {
        Ok(f) => f,
        Err(g) => return theme::warning(ui, &grounded_text(*g, &r, l)),
    };
    let beside = beside(app).map(|b| (flown(&b), b));
    let other = beside.as_ref().and_then(|(f, b)| Some((b, f.as_ref().as_ref().ok()?)));
    numbers(ui, l, &r, f, other.map(|o| o.1));
    let mut wants_shocks = false;
    let supersonic = f.fastest.mach >= 1.2;
    if supersonic {
        let help = l.t("Bu roketin en yüksek hızındaki şok dalgaları, canlı.", "The shock waves of this rocket at its top speed, live.");
        wants_shocks = theme::button(ui, l.t("Şok dalgalarını göster", "Show its shock waves")).on_hover_text(help).clicked();
    }
    ui.add_space(4.0);
    charts(ui, l, &r, f, other);
    if wants_shocks {
        crate::areas::shock::open_rocket(app, f.fastest.mach as f32);
    }
}

fn numbers(ui: &mut Ui, l: Lang, r: &RocketReport, f: &Flight, other: Option<&Flight>) {
    let with = |text: String, other: Option<String>| other.map_or(text.clone(), |b| format!("{text}  ·  B {b}"));
    let seconds = |t: f64| l.digits(format!("{t:.1} {}", l.t("sn", "s")));
    let fast = |m: &Moment| format!("{:.0} m/s", m.speed);
    cards(ui, [
        (
            l.t("Tepe", "Top"),
            height(f.top.height, l),
            with(match l {
                Lang::Turkish => format!("{} sonra", seconds(f.top.time)),
                Lang::English => format!("after {}", seconds(f.top.time)),
            }, other.map(|o| height(o.top.height, l))),
            l.t("Fırlatma yerinden yukarıya.", "Above the launch site."),
        ),
        (
            l.t("En yüksek hız", "Top speed"),
            fast(&f.fastest),
            with(l.digits(format!("Mach {:.2}", f.fastest.mach)), other.map(|o| fast(&o.fastest))),
            "",
        ),
        (
            l.t("En yüksek ivme", "Hardest push"),
            l.digits(format!("{:.1} g", f.hardest / G)),
            l.digits(format!("{} {:.1}", l.t("itki / ağırlık", "thrust / weight"), r.motor.mean_thrust() / (G * (r.start.mass + r.motor.propellant)))),
            l.t("İtki / ağırlık kalkışta en az 5 olmalı.", "Thrust over weight should be at least 5 at the start."),
        ),
        (
            l.t("Rampadan çıkış", "Off the rail"),
            fast(&f.departure),
            l.digits(format!("{} {:.1} {}", l.t("marj", "margin"), f.departure.margin, l.t("kalibre", "calibres"))),
            l.t("Motor hâlâ doluyken; ağırlık merkezi geride, marj en azındadır.", "With the motor still full: the centre of gravity lies back and the margin is small."),
        ),
    ]);
    ui.add_space(3.0);
    if r.margin().is_some() {
        let (word, _, color) = verdict_text(steadiness(f), l);
        ui.horizontal(|ui| {
            ui.label(RichText::new(word).strong().color(color));
            theme::note(ui, &l.digits(match l {
                Lang::Turkish => format!("uçuş boyunca en küçük marj {:.1} kalibre, Mach {:.2} hızda", f.least_margin.margin, f.least_margin.mach),
                Lang::English => format!("least margin of the flight {:.1} calibres, at Mach {:.2}", f.least_margin.margin, f.least_margin.mach),
            }));
        });
    }
    for (danger, text) in flight_notes(r, f, l) {
        if danger { theme::warning(ui, &text) } else { drop(theme::note(ui, &text)) }
    }
}

fn charts(ui: &mut Ui, l: Lang, r: &RocketReport, f: &Flight, other: Option<(&RocketReport, &Flight)>) {
    let burnout = || vec![Mark { x: f.burnout.time as f32, color: theme::CHOSEN, name: l.t("motor söner", "burnout"), dashed: true }];
    let draw = |ui: &mut Ui, title: &str, chart: Chart| {
        ui.label(RichText::new(title).size(13.0).strong());
        plots::show(ui, &chart);
    };
    let time = (l.t("Zaman, sn", "Time, s"), "t");
    let high = f.top.height >= 10_000.0;
    let scale = if high { 1e-3 } else { 1.0 };
    let over_time = |series: Vec<Series<'static>>, from_zero: bool| Chart { x_label: time.0, x_short: time.1, series, empty: "–", from_zero, marks: burnout(), ..Default::default() };
    let b = |of: fn(&Moment) -> f64, k: f64| other.map(|(_, f)| line(f, "B", theme::DESIGN_B, move |m| k * of(m)));
    // Wide enough to see where the drag goes after the speed of sound, if it is near.
    let end = (1.1 * f.fastest.mach).clamp(0.5, k3d_aero::rocket::MAX_MACH);
    ui.columns(2, |c| {
        let title = if high { l.t("Yükseklik, km", "Height, km") } else { l.t("Yükseklik, m", "Height, m") };
        let all = b(|m| m.height, scale).into_iter().chain([line(f, l.t("yükseklik", "height"), SERIES[0], |m| scale * m.height)]).collect();
        draw(&mut c[0], title, over_time(all, true));
        let all = b(|m| m.speed, 1.0).into_iter().chain([line(f, l.t("hız", "speed"), SERIES[1], |m| m.speed)]).collect();
        draw(&mut c[1], l.t("Hız, m/s", "Speed, m/s"), over_time(all, true));
        let drag = r.drag_over_mach(end);
        let sum = |i: usize, name, color| plots::series(name, color, drag.iter().map(move |p| (p[0], p[i])));
        let mut series = vec![
            sum(1, l.t("Sürtünme", "Friction"), theme::LATTICE_PROFILE),
            sum(2, l.t("+ burun", "+ nose"), theme::LATTICE_LIFT),
            sum(3, l.t("+ kanat", "+ fins"), theme::LATTICE_INDUCED),
            sum(4, l.t("+ taban", "+ base"), theme::TEXT),
        ];
        if let Some((b, _)) = other {
            series.push(plots::series("B", theme::DESIGN_B, b.drag_over_mach(end).into_iter().map(|p| (p[0], p[4]))));
        }
        draw(&mut c[0], l.t("Sürükleme katsayısı, Mach'a göre", "Drag coefficient over Mach"), Chart {
            x_label: "Mach",
            x_short: "Mach",
            series,
            empty: "–",
            from_zero: true,
            stacked: 4,
            cursor: Some(f.fastest.mach as f32),
            ..Default::default()
        });
        // The first moments, almost without speed, and the last ones, when it tips over, mean nothing.
        let flying = |f: &Flight| f.path.iter().filter(|m| m.time >= f.departure.time && m.mach > 0.1).map(|m| (m.time, m.margin)).collect::<Vec<_>>();
        let mut series = vec![plots::series(l.t("marj", "margin"), SERIES[2], flying(f).into_iter())];
        if let Some((_, f)) = other {
            series.insert(0, plots::series("B", theme::DESIGN_B, flying(f).into_iter()));
        }
        draw(&mut c[1], l.t("Statik marj, kalibre", "Static margin, calibres"), over_time(series, true));
    });
    theme::note(ui, l.t(
        "Motor yandıkça ağırlık merkezi öne gelir, marj büyür. Ses hızının üstünde kanatçıklar daha az taşır, marj yeniden küçülür.",
        "As the motor burns the centre of gravity moves forward and the margin grows. Faster than sound the fins carry less and it shrinks again.",
    ));
}

pub fn tables(l: Lang) -> [(Table, &'static str, &'static str); 1] {
    [(Table::Launch, l.t("Uçuş, CSV…", "Flight, CSV…"), l.t("Her an için yükseklik, hız, itki, sürükleme ve marj", "Height, speed, thrust, drag and margin at every moment"))]
}

pub fn has_tables(app: &Studio) -> bool {
    report(app).is_some_and(|r| flown(&r).is_ok())
}

pub fn export(app: &mut Studio) {
    let Some(r) = report(app) else { return };
    let answer = flown(&r);
    let Ok(f) = &*answer else { return };
    let csv = export::launch(&app.history.scene.name, &r, f);
    app.export_csv(Table::Launch.file_name(), csv);
}

/// For test scripts.
pub fn state(app: &Studio) -> Value {
    match report(app).map(|r| flown(&r)).as_deref() {
        None => Value::Null,
        Some(Err(g)) => json!({ "grounded": format!("{g:?}") }),
        Some(Ok(f)) => json!({
            "top": f.top.height, "time": f.top.time, "speed": f.fastest.speed, "mach": f.fastest.mach, "rail": f.departure.speed,
            "burnout": [f.burnout.time, f.burnout.height], "margin": f.least_margin.margin, "steady": format!("{:?}", steadiness(f)),
        }),
    }
}
