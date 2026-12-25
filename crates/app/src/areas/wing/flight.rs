//! The page about flying: glide, and with a motor and a battery climb, endurance and range.

use crate::shell::{
    app::Studio,
    plots::{self, Chart, Mark, Series},
    theme::{self, LOG, PERCENT, SERIES, Unit},
};
use k3d_aero::performance::{Best, Drive, Level, Powered, STEEPEST};
use k3d_core::{
    analysis::wing::{
        Problem, Settings, drag_caveat,
        flight::{Flyer, Outcome, Power, Request},
    },
    project::{
        export::{self, Table},
        setup::Page,
    },
    text::Lang,
};
use eframe::egui::*;
use serde_json::{Value, json};

const WATT_HOURS: Unit = Unit { suffix: " Wh", ..LOG };
const WATTS: Unit = Unit { suffix: " W", ..LOG };
const METRES: Unit = Unit { suffix: " m", ..LOG };
/// Points of a curve.
const POINTS: usize = 70;

pub fn page(l: Lang) -> (Page, &'static str) {
    (Page::Flight, l.t("Uçuş", "Flight"))
}

/// Everything on the page, for one airplane and one drive.
struct Shown {
    level: Level,
    power: Power,
    glide: Best,
    sink: Best,
    powered: Option<Powered>,
    drive: Drive,
    /// Up to where the curves go.
    speeds: Vec<f64>,
}

impl Shown {
    fn new(level: &Level, power: Power) -> Self {
        let (glide, drive) = (level.glide(), power.drive());
        let powered = power.on.then(|| level.powered(&drive));
        let [slow, fast] = level.speeds();
        let wanted = powered.and_then(|p| p.fastest).map_or(0.0, |v| 1.15 * v).max(2.3 * glide.speed);
        let end = wanted.min(fast);
        let speeds = (0..=POINTS).map(|i| slow + (end - slow) * i as f64 / POINTS as f64).collect();
        Shown { level: level.clone(), power, glide, sink: level.least_sink(), powered, drive, speeds }
    }
}

/// The thread starts with the first question.
#[derive(Default)]
pub struct FlightPage {
    flyer: Option<Flyer>,
    shown: Option<Shown>,
}

impl FlightPage {
    pub fn is_busy(&self) -> bool {
        self.flyer.as_ref().is_some_and(Flyer::is_busy)
    }

    pub fn collect(&mut self) {
        self.flyer.iter_mut().for_each(Flyer::collect);
    }

    fn outcome(&self) -> Option<&Result<Outcome, Problem>> {
        self.flyer.as_ref()?.outcome.as_ref()
    }
}

/// Ask for the airplane as it is, and prepare what is shown when an answer or the drive is new.
fn follow(app: &mut Studio) {
    let e = &app.engine;
    let playhead = if e.playing { 0.0 } else { e.playhead };
    let s = app.analysis.settings;
    // Only what these results depend on: the speed is not one of them.
    let settings = Settings { ncrit: s.ncrit, trip: s.trip, chord_m: s.chord_m, mass: s.mass, ..Default::default() };
    let request = Request { scene: app.history.scene.clone(), playhead, settings };
    let page = &mut app.flight_page;
    page.flyer.get_or_insert_with(Flyer::spawn).follow(request);
    let level = page.flyer.as_ref().and_then(|f| f.outcome.as_ref()?.as_ref().ok()).map(|o| &o.level);
    let fresh = match (level, &page.shown) {
        (Some(level), Some(shown)) if shown.power == s.power && shown.level == *level => return,
        (level, _) => level.map(|level| Shown::new(level, s.power)),
    };
    page.shown = fresh;
}

/// Left of the charts.
pub fn settings(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let s = &mut app.analysis.settings;
    ui.spacing_mut().item_spacing.y = 4.0;
    theme::caption(ui, l.t("Uçak", "Aircraft"));
    let help = l.t("Pili ve her şeyiyle uçuşa hazır ağırlığı.", "Ready to fly, with its battery and everything.");
    ui.scope(|ui| theme::slider(ui, l.t("Kütle", "Mass"), &mut s.mass, 0.05..=50000.0, theme::KILOGRAMS)).response.on_hover_text(help);
    ui.add_space(4.0);
    theme::checkbox(ui, &mut s.power.on, l.t("Elektrik motoru var", "Has an electric motor"));
    if s.power.on {
        let p = &mut s.power;
        let help = l.t("Pilin üstünde yazan enerji. mAh ise: mAh × volt / 1000.", "The energy written on the battery. From mAh: mAh × volts / 1000.");
        ui.scope(|ui| theme::slider(ui, l.t("Pil", "Battery"), &mut p.battery_wh, 0.5..=200000.0, WATT_HOURS)).response.on_hover_text(help);
        let help = l.t("Tam gazda pilden çekilen güç: volt × amper.", "Taken from the battery at full throttle: volts × amperes.");
        ui.scope(|ui| theme::slider(ui, l.t("Motor gücü", "Motor power"), &mut p.watts, 1.0..=1.0e6, WATTS)).response.on_hover_text(help);
        let help = l.t("Büyük pervane aynı itkiyi daha az güçle verir. 1 inç = 0,0254 m.", "A large propeller gives the same thrust with less power. 1 inch = 0.0254 m.");
        ui.scope(|ui| theme::slider(ui, l.t("Pervane çapı", "Propeller"), &mut p.propeller, 0.05..=5.0, METRES)).response.on_hover_text(help);
        theme::foldout(ui, l.t("Kayıplar", "Losses"), |ui| {
            let help = l.t("Pilin uçuşta kullanılan kısmı; sonuna kadar boşaltmak ona zarar verir.", "The part of the battery that is flown; emptying it harms it.");
            ui.scope(|ui| theme::slider(ui, l.t("Kullanılan pil", "Battery used"), &mut p.usable, 5.0..=100.0, PERCENT)).response.on_hover_text(help);
            let help = l.t(
                "Motorun, sürücünün ve pal sürtünmesinin bıraktığı pay; küçük modellerde %45-65. Pervanenin havayı geriye itme kaybı ayrıca hesaplanır.",
                "What motor, controller and the friction of the blades leave; 45-65% on small models. What the propeller loses by pushing the air back is calculated.",
            );
            ui.scope(|ui| theme::slider(ui, l.t("Verim", "Efficiency"), &mut p.efficiency, 5.0..=95.0, PERCENT)).response.on_hover_text(help);
            let help = l.t("Alıcı, servolar, kamera: uçuş boyunca çekilen güç.", "Receiver, servos, camera: drawn all the time.");
            ui.scope(|ui| theme::slider(ui, l.t("Elektronik", "Electronics"), &mut p.electronics, 0.0..=2000.0, WATTS)).response.on_hover_text(help);
        });
    }
    ui.separator();
    notes(app, ui);
}

fn notes(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(shown) = &app.flight_page.shown else { return };
    // The mass that goes with a size grows with its cube: about 2 to 20 kg for models and gliders, 60 for an airliner.
    let loading = shown.level.weight / 9.81 / shown.level.area.powf(1.5);
    if !(1.0..=120.0).contains(&loading) {
        let area = l.digits(format!("{:.2} m²", shown.level.area));
        theme::warning(ui, &match (l, loading < 1.0) {
            (Lang::Turkish, true) => format!("{area} kanat için kütle çok küçük görünüyor. Kütleyi ya da Kanat sayfasındaki gerçek boyutu denetleyin."),
            (Lang::Turkish, false) => format!("{area} kanat için kütle çok büyük görünüyor. Kütleyi ya da Kanat sayfasındaki gerçek boyutu denetleyin."),
            (Lang::English, true) => format!("The mass looks very small for a wing of {area}. Check it, or the real size on the Wing page."),
            (Lang::English, false) => format!("The mass looks very large for a wing of {area}. Check it, or the real size on the Wing page."),
        });
    }
    if app.analysis.report.as_ref().is_some_and(|r| r.ignores_bodies) {
        theme::warning(ui, l.t("Bu sahnede sayılmayan bir cisim var: gerçek uçak daha kısa uçar.", "Something in this scene is not counted: the real aircraft flies less far."));
    }
    if let Some(Ok(o)) = app.flight_page.outcome()
        && !o.stalled
    {
        theme::note(ui, l.t("Hesaplanan açılarda kopma görülmedi; en düşük hız daha da küçük olabilir.", "Nothing stalled up to the largest angle; the slowest speed may be lower still."));
    }
    theme::note(ui, l.t(
        "Üst sınır say: durgun hava, deniz seviyesi, düz uçuş. Kumandayla dengeleme, iniş takımı ve kalkış sayılmaz.",
        "Take it as the upper limit: still air, sea level, straight flight. Trimming, landing gear and take-off are not counted.",
    ));
    let re = shown.level.area.sqrt().min(f64::from(app.analysis.settings.chord_m)) * shown.glide.speed / 1.5e-5;
    if let Some((text, why)) = drag_caveat(re as f32, l) {
        theme::note(ui, text).on_hover_text(why);
    }
}

/// Seconds as people say them.
fn time(seconds: f64, l: Lang) -> String {
    let minutes = seconds / 60.0;
    match minutes {
        m if !m.is_finite() => "–".into(),
        m if m < 1.0 => format!("{seconds:.0} {}", l.t("sn", "s")),
        m if m < 10.0 => l.digits(format!("{m:.1} {}", l.t("dk", "min"))),
        m if m < 100.0 => format!("{m:.0} {}", l.t("dk", "min")),
        m => {
            let whole = m.round() as i64;
            format!("{} {} {} {}", whole / 60, l.t("sa", "h"), whole % 60, l.t("dk", "min"))
        }
    }
}

fn distance(metres: f64, l: Lang) -> String {
    l.digits(match metres {
        m if m < 1000.0 => format!("{m:.0} m"),
        m if m < 20_000.0 => format!("{:.1} km", m * 1e-3),
        m => format!("{:.0} km", m * 1e-3),
    })
}

fn speed(v: f64, l: Lang) -> String {
    l.digits(format!("{v:.1} m/s"))
}

/// Four numbers side by side, each with a line on where it is reached.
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

fn draw(ui: &mut Ui, l: Lang, title: &str, series: Vec<Series>, mark: Option<Best>, from_zero: bool) {
    ui.label(RichText::new(title).size(13.0).strong());
    let marks = mark.filter(|b| b.value.is_finite()).map(|b| Mark { x: b.speed as f32, color: theme::CHOSEN, name: "", dashed: false });
    plots::show(ui, &Chart {
        x_label: l.t("Hız, m/s", "Speed, m/s"),
        x_short: l.t("hız", "speed"),
        series,
        empty: "–",
        from_zero,
        marks: marks.into_iter().collect(),
        ..Default::default()
    });
}

pub fn show(app: &mut Studio, ui: &mut Ui) {
    follow(app);
    let l = app.lang;
    let Some(shown) = &app.flight_page.shown else {
        let text = match app.flight_page.outcome() {
            Some(Err(_)) if !app.flight_page.is_busy() => l.t("Bu kanat ve kütle için düz uçuş bulunamadı.", "No level flight was found for this wing and mass."),
            _ => l.t("Hesaplanıyor…", "Calculating…"),
        };
        return drop(theme::note(ui, text));
    };
    let at = |v: f64| match l {
        Lang::Turkish => format!("{} hızda", speed(v, l)),
        Lang::English => format!("at {}", speed(v, l)),
    };
    let level = &shown.level;
    let line = |name, color, f: &dyn Fn(f64) -> Option<f64>| Series {
        name,
        points: shown.speeds.iter().map(|v| [*v as f32, f(*v).map_or(f32::NAN, |y| y as f32)]).collect(),
        dots: false,
        color,
    };
    if let Some(p) = &shown.powered {
        theme::caption(ui, l.t("Motorla", "With the motor"));
        let flies = p.climb.value > 0.0;
        let or = |text: String| if flies { text } else { "–".into() };
        let below = |v: f64| if flies { at(v) } else { l.t("güç yetmiyor", "not enough power").into() };
        let climb_help = l.t(
            "Tam gazda, 30 dereceye kadar olan eğimlerde. Daha dik tırmanışta uçağı kanat değil pervane taşır.",
            "At full throttle, on slopes up to 30 degrees. On steeper ones the propeller carries the aircraft, not the wing.",
        );
        let fast_help = l.t("Pervanenin hatvesi bu hıza yetiyorsa.", "If the pitch of the propeller is enough for it.");
        let (fastest, fast_note) = match p.fastest {
            None => (format!("> {}", speed(level.speeds()[1], l)), l.t("tam gazda", "at full throttle").to_string()),
            Some(v) => (or(speed(v, l)), if flies { l.t("tam gazda", "at full throttle").into() } else { l.t("güç yetmiyor", "not enough power").into() }),
        };
        cards(ui, [
            (l.t("Havada kalma", "Endurance"), or(time(p.endurance.value, l)), below(p.endurance.speed), ""),
            (l.t("Menzil", "Range"), or(distance(p.range.value, l)), below(p.range.speed), ""),
            (l.t("Tırmanış", "Climb"), or(speed(p.climb.value, l)), below(p.climb.speed), climb_help),
            (l.t("En yüksek hız", "Top speed"), fastest, fast_note, fast_help),
        ]);
        ui.add_space(4.0);
        let d = &shown.drive;
        let time_at = |v: f64| level.needs(v, d).filter(|w| *w <= d.power).map(|w| d.energy / (w + d.always));
        ui.columns(2, |c| {
            let full = line(l.t("tam gaz", "full throttle"), SERIES[1], &|_| Some(d.power));
            let need = line(l.t("düz uçuş", "level flight"), SERIES[0], &|v| level.needs(v, d));
            draw(&mut c[0], l, l.t("Pilden çekilen güç, W", "Power from the battery, W"), vec![need, full], None, true);
            draw(&mut c[1], l, l.t("Tırmanış, m/s", "Climb, m/s"), vec![line("", SERIES[2], &|v| level.climb(v, d).filter(|c| *c >= 0.0))], flies.then_some(p.climb), true);
            let hours = p.endurance.value > 6000.0;
            let (unit, title) = if hours { (3600.0, l.t("Havada kalma, saat", "Endurance, hours")) } else { (60.0, l.t("Havada kalma, dakika", "Endurance, minutes")) };
            draw(&mut c[0], l, title, vec![line("", SERIES[0], &|v| time_at(v).map(|t| t / unit))], flies.then_some(p.endurance), true);
            draw(&mut c[1], l, l.t("Menzil, km", "Range, km"), vec![line("", SERIES[0], &|v| time_at(v).map(|t| t * v * 1e-3))], flies.then_some(p.range), true);
        });
        ui.separator();
    }
    theme::caption(ui, l.t("Süzülme, motor kapalı", "Gliding, motor off"));
    const HEIGHT: f64 = 100.0;
    let far = l.t("Durgun havada, her hızın en iyisiyle.", "In still air, at the best speed.");
    cards(ui, [
        (l.t("Süzülme oranı", "Glide ratio"), format!("{:.1}", shown.glide.value), at(shown.glide.speed), l.t("Bir metre alçalırken kaç metre gider.", "Metres forward for one metre of height.")),
        (l.t("En az çökme", "Least sink"), l.digits(format!("{:.2} m/s", shown.sink.value)), at(shown.sink.speed), l.t("Yükselen havada bu hızda dönülür.", "The speed for circling in rising air.")),
        (l.t("100 m'den", "From 100 m"), distance(HEIGHT * shown.glide.value, l), format!("{} {}", l.t("en çok", "at most"), time(HEIGHT / shown.sink.value, l)), far),
        (l.t("En düşük hız", "Slowest speed"), speed(level.speeds()[0], l), l.t("altında kanat kopar", "below it the wing stalls").into(), ""),
    ]);
    ui.add_space(4.0);
    ui.columns(2, |c| {
        draw(&mut c[0], l, l.t("Çökme hızı, m/s", "Sink rate, m/s"), vec![line("", SERIES[0], &|v| level.sink(v))], Some(shown.sink), true);
        draw(&mut c[1], l, l.t("Süzülme oranı, L/D", "Glide ratio, L/D"), vec![line("", SERIES[0], &|v| level.drag(v).map(|d| level.weight / d))], Some(shown.glide), true);
    });
}

pub fn tables(l: Lang) -> [(Table, &'static str, &'static str); 1] {
    [(Table::Flight, l.t("Uçuş, CSV…", "Flight, CSV…"), l.t("Her hız için sürükleme, çökme, güç, süre ve menzil", "Drag, sink, power, endurance and range at every speed"))]
}

pub fn has_tables(app: &Studio) -> bool {
    app.flight_page.shown.is_some() && !app.flight_page.is_busy()
}

pub fn export(app: &mut Studio) {
    let Some(shown) = &app.flight_page.shown else { return };
    let csv = export::flight(&app.history.scene.name, &shown.level, shown.power.on.then_some(&shown.power), &shown.speeds);
    app.export_csv(Table::Flight.file_name(), csv);
}

/// For test scripts.
pub fn state(app: &Studio) -> Value {
    let Some(s) = &app.flight_page.shown else { return Value::Null };
    let b = |b: Best| json!([b.speed, b.value]);
    json!({
        "speeds": s.level.speeds(), "glide": b(s.glide), "sink": b(s.sink), "steepest": STEEPEST,
        "powered": s.powered.map(|p| json!({ "endurance": b(p.endurance), "range": b(p.range), "climb": b(p.climb), "fastest": p.fastest })),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn times_and_distances_as_people_say_them() {
        let (t, e) = (Lang::Turkish, Lang::English);
        assert_eq!(time(42.0, t), "42 sn");
        assert_eq!(time(200.0, t), "3,3 dk");
        assert_eq!(time(2400.0, e), "40 min");
        assert_eq!(time(12_240.0, t), "3 sa 24 dk");
        assert_eq!(time(f64::NAN, e), "–");
        assert_eq!(distance(730.0, t), "730 m");
        assert_eq!(distance(1560.0, t), "1,6 km");
        assert_eq!(distance(98_300.0, e), "98 km");
    }
}
