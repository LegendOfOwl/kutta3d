//! The page that changes one measure of the wing over a range: what it does to the glide, what it costs, and the
//! button that takes a design over.

use crate::{
    panels::measure::linked,
    shell::{
        actions::Edit,
        app::Studio,
        plots::{self, Chart, Mark, Series},
        theme::{self, SERIES},
    },
};
use k3d_core::{
    analysis::wing::{
        Settings, drag_caveat,
        sweep::{Measure, Outcome, Point, Request, Sweeper},
    },
    project::{
        export::{self, Table},
        setup::Page,
    },
    text::Lang,
};
use eframe::egui::*;
use k3d_geom::{
    scene::{Scene, Shape as Body},
    wing::{WingParams, stations},
};
use serde_json::{Value, json};
use std::sync::Arc;

pub fn page(l: Lang) -> (Page, &'static str) {
    (Page::Measures, l.t("Ölçü taraması", "Change a measure"))
}

/// What is asked for and what was picked. The thread starts with the first question.
pub struct SweepPage {
    sweeper: Option<Sweeper>,
    measure: Measure,
    same_area: bool,
    picked: Option<f32>,
    /// After a design was taken: the scene that came of it, and the load that the first one carried.
    taken: Option<(Arc<Scene>, f32)>,
}

impl Default for SweepPage {
    fn default() -> Self {
        SweepPage { sweeper: None, measure: Measure::Span, same_area: true, picked: None, taken: None }
    }
}

impl SweepPage {
    pub fn is_busy(&self) -> bool {
        self.sweeper.as_ref().is_some_and(Sweeper::is_busy)
    }

    pub fn collect(&mut self) {
        if let Some(s) = &mut self.sweeper {
            s.collect();
        }
    }

    fn outcome(&self) -> Option<&Outcome> {
        self.sweeper.as_ref()?.outcome.as_ref()?.as_ref().ok()
    }

    /// What was clicked; before that the best glide with the load, once all are known.
    fn chosen(&self) -> Option<Point> {
        let o = self.outcome()?;
        if let Some(v) = self.picked {
            return o.points.iter().find(|p| p.value == v).copied();
        }
        let ratio = |p: &Point| p.loaded.map_or(0.0, |l| l.lift_to_drag);
        o.points.iter().filter(|_| o.done).max_by(|a, b| ratio(a).total_cmp(&ratio(b))).copied()
    }
}

/// Ask for what the page shows now.
fn follow(app: &mut Studio) {
    let e = &app.engine;
    let playhead = if e.playing { 0.0 } else { e.playhead };
    let scene = app.history.scene.clone();
    let page = &mut app.sweep_page;
    if page.taken.as_ref().is_some_and(|(of, _)| !Arc::ptr_eq(of, &scene) && *of != scene) {
        page.taken = None;
    }
    // Only what these results depend on, so that nothing else starts them anew.
    let s = &app.analysis.settings;
    let settings = Settings { ncrit: s.ncrit, trip: s.trip, chord_m: s.chord_m, speed: s.speed, ..Default::default() };
    let load = page.taken.as_ref().map(|t| t.1);
    let mut q = Request { scene, playhead, settings, measure: page.measure, same_area: page.same_area || !page.measure.changes_area(), load };
    if q.wing().is_some_and(|(_, w)| !q.measure.suits(w)) {
        (page.measure, q.measure) = (Measure::Span, Measure::Span);
        q.same_area = page.same_area;
    }
    let sweeper = page.sweeper.get_or_insert_with(Sweeper::spawn);
    if sweeper.question() != Some(&q) {
        page.picked = None;
    }
    sweeper.follow(q);
}

fn name(m: Measure, l: Lang) -> &'static str {
    match m {
        Measure::Span => l.t("Açıklık", "Span"),
        Measure::Taper => l.t("Sivrilme", "Taper"),
        Measure::Twist => l.t("Burulma", "Twist"),
        Measure::Sweep => l.t("Ok açısı", "Sweep"),
    }
}

fn value(m: Measure, v: f32, l: Lang) -> String {
    match m {
        Measure::Span | Measure::Taper => l.digits(format!("{v:.2}")),
        Measure::Twist | Measure::Sweep => l.digits(format!("{v:.1}°").replace('-', "−")),
    }
}

/// The wing that is changed. A scene may have none.
fn wing_of(app: &Studio) -> Option<(usize, WingParams)> {
    let (i, w) = app.sweep_page.sweeper.as_ref()?.question()?.wing()?;
    Some((i, w.clone()))
}

/// The charts.
pub fn show(app: &mut Studio, ui: &mut Ui) {
    follow(app);
    let l = app.lang;
    choices(app, ui);
    let page = &app.sweep_page;
    if let Some(Err(_)) = page.sweeper.as_ref().and_then(|s| s.outcome.as_ref()) {
        return drop(theme::note(ui, l.t("Bu kanat için çözüm bulunamadı.", "No solution was found for this wing.")));
    }
    let empty = vec![];
    let points = page.outcome().map_or(&empty, |o| &o.points);
    let now = page.outcome().map(|o| o.now.value);
    let chosen = page.chosen().map(|p| p.value);
    let speed = l.digits(format!("{:.4}", app.analysis.settings.speed).trim_end_matches('0').trim_end_matches('.'));
    let carried = format!("{}, {speed} m/s", l.t("aynı yük", "same load"));
    let labels = [l.t("şimdi", "now").to_string(), chosen.map_or(String::new(), |v| format!("{} {}", l.t("seçili", "chosen"), value(page.measure, v, l)))];
    let draw = |ui: &mut Ui, title: &str, height: f32, series: Vec<Series>, small: bool| {
        ui.label(RichText::new(title).size(13.0).strong());
        let mut marks: Vec<Mark> = now.iter().map(|x| Mark { x: *x, color: theme::TEXT, name: if small { "" } else { &labels[0] }, dashed: true }).collect();
        marks.extend(chosen.filter(|c| Some(*c) != now).map(|x| Mark { x, color: theme::CHOSEN, name: if small { "" } else { &labels[1] }, dashed: false }));
        plots::show(ui, &Chart {
            x_label: name(page.measure, l),
            x_short: name(page.measure, l),
            series,
            empty: l.t("Hesaplanıyor…", "Calculating…"),
            from_zero: small,
            // What hardly matters should not look steep.
            least: 0.3,
            marks,
            pick: true,
            height,
            ..Default::default()
        })
    };
    let line = |name, color, f: &dyn Fn(&Point) -> Option<f32>| Series {
        name,
        points: points.iter().map(|p| [p.value, f(p).unwrap_or(f32::NAN)]).collect(),
        dots: false,
        color,
    };
    let mut clicked = draw(ui, l.t("Süzülme oranı, L/D", "Glide ratio, L/D"), 248.0, vec![
        line(l.t("en iyi süzülüşte", "at its best glide"), SERIES[0], &|p| Some(p.best)),
        line(&carried, SERIES[2], &|p| p.loaded.map(|l| l.lift_to_drag)),
    ], false);
    ui.columns(2, |c| {
        let bending = line("", SERIES[2], &|p| p.loaded.map(|l| l.bending));
        clicked = clicked.or(draw(&mut c[0], l.t("Kökte eğilme momenti, N·m, aynı yük", "Bending at the root, N·m, same load"), 158.0, vec![bending], true));
        let slowest = line("", SERIES[2], &|p| p.slowest);
        clicked = clicked.or(draw(&mut c[1], l.t("En düşük hız, m/s, aynı yük", "Slowest speed, m/s, same load"), 158.0, vec![slowest], true));
    });
    if let Some(x) = clicked {
        let near = points.iter().min_by(|a, b| (a.value - x).abs().total_cmp(&(b.value - x).abs())).map(|p| p.value);
        app.sweep_page.picked = near;
    }
}

fn choices(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let wing = wing_of(app);
    let page = &mut app.sweep_page;
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(l.t("Ne değişsin?", "What changes?")).color(theme::MUTED));
        for m in Measure::ALL.into_iter().filter(|m| wing.as_ref().is_none_or(|w| m.suits(&w.1))) {
            // A name of its own for scripts: the fields of the wing are called the same.
            let button = ui.selectable_label(page.measure == m, name(m, l));
            theme::mark(ui, &format!("{:?}", m), button.rect);
            if button.clicked() {
                (page.measure, page.picked) = (m, None);
            }
        }
        if page.measure.changes_area() {
            theme::gap(ui);
            let help = l.t("Kanat uzayınca veter kısalır, kısalınca büyür. Kapalıyken kök veteri aynı kalır, alan değişir.", "The chord gets shorter as the wing gets longer. Without this the root chord stays and the area changes.");
            theme::checkbox(ui, &mut page.same_area, l.t("Kanat alanı aynı kalsın", "Keep the wing area")).on_hover_text(help);
        }
        if page.is_busy() {
            ui.label(RichText::new(l.t("Hesaplanıyor…", "Calculating…")).size(12.0).color(theme::MUTED));
        }
    });
    ui.add_space(4.0);
}

/// Left of the charts: the present design against the chosen one.
pub fn compare(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some((index, wing)) = wing_of(app) else { return };
    let page = &app.sweep_page;
    let (measure, same_area) = (page.measure, page.same_area);
    let now = page.outcome().map(|o| o.now);
    let chosen = page.chosen();
    let new = chosen.map(|p| measure.put(&wing, p.value, same_area));
    if measure != Measure::Twist {
        plan(ui, &wing, new.as_ref());
    }
    let r = app.scene().reference();
    let metres = app.analysis.settings.chord_m / r.chord.max(1e-6);
    let real = r.span / wing.span.max(1e-6) * metres;
    let of = |f: &dyn Fn(&Point) -> Option<f32>| [now, chosen].map(|p| p.as_ref().and_then(f));
    let both = |f: &dyn Fn(&WingParams) -> f32| [Some(f(&wing)), new.as_ref().map(f)];
    let plain = |d: usize| move |v: f32| l.digits(format!("{v:.d$}"));
    let mut rows = vec![Row { name: name(measure, l), values: both(&|w| measure.of(w)), write: Box::new(move |v| value(measure, v, l)), good: None }];
    if measure == Measure::Span {
        rows.push(Row { name: l.t("  gerçek, m", "  real, m"), values: both(&|w| w.span * real), write: Box::new(plain(2)), good: Some(0.0) });
    }
    if measure.changes_area() && same_area {
        rows.push(Row { name: l.t("Kök veteri", "Root chord"), values: both(&|w| w.chord), write: Box::new(plain(2)), good: Some(0.0) });
    }
    rows.push(Row { name: l.t("L/D, en iyi", "L/D, best"), values: of(&|p| Some(p.best)), write: Box::new(plain(1)), good: Some(1.0) });
    rows.push(Row { name: l.t("L/D, aynı yük", "L/D, same load"), values: of(&|p| p.loaded.map(|l| l.lift_to_drag)), write: Box::new(plain(1)), good: Some(1.0) });
    let bending = of(&|p| p.loaded.map(|l| l.bending));
    let digits = if bending[0].is_some_and(|b| b >= 100.0) { 0 } else { 2 };
    rows.push(Row { name: l.t("Kök momenti", "Root bending"), values: bending, write: Box::new(plain(digits)), good: Some(-1.0) });
    rows.push(Row { name: l.t("En düşük hız", "Slowest speed"), values: of(&|p| p.slowest), write: Box::new(plain(1)), good: Some(-1.0) });
    table(ui, &rows, l);
    ui.add_space(8.0);
    let differs = chosen.zip(now).is_some_and(|(a, b)| a.value != b.value);
    let text = l.t("Bu ölçüyü kullan", "Use this measure");
    let button = ui.add_enabled_ui(differs, |ui| ui.add_sized([ui.available_width(), 30.0], Button::new(text))).inner;
    theme::mark(ui, text, button.rect);
    if button.on_hover_text(l.t("Kanadı değiştirir. Geri almak için Ctrl+Z.", "Changes the wing. Ctrl+Z takes it back.")).clicked()
        && let Some(new) = new
    {
        take(app, index, new);
    }
    ui.add_space(4.0);
    notes(app, ui);
}

/// The chosen design becomes the wing. Everything keeps its size in metres, and the load stays for the next question.
fn take(app: &mut Studio, index: usize, new: WingParams) {
    let load = app.sweep_page.outcome().map(|o| o.load);
    linked(app, |app| {
        let before = app.scene().reference().chord;
        app.edit(Edit::Shape, |s| s.objects[index].shape = Body::Wing(new));
        app.analysis.settings.chord_m *= app.scene().reference().chord / before.max(1e-6);
    });
    app.join_setup();
    app.sweep_page.taken = load.map(|load| (app.history.scene.clone(), load));
    app.sweep_page.picked = None;
}

fn notes(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    theme::note(ui, l.t("Eğriye tıklayarak başka bir değer seç.", "Click a curve to choose another value."));
    if let Some(o) = app.sweep_page.outcome() {
        let load = l.digits(if o.load < 100.0 { format!("{:.1}", o.load) } else { format!("{:.0}", o.load) });
        let first = app.sweep_page.taken.is_some();
        theme::note(ui, &match (l, first) {
            (Lang::Turkish, false) => format!("Aynı yük: bugünkü kanadın en iyi süzülüşte taşıdığı {load} N. Büyüyen kanadın kendi ağırlığı eklenmez."),
            (Lang::Turkish, true) => format!("Aynı yük: ilk kanadın en iyi süzülüşte taşıdığı {load} N. Büyüyen kanadın kendi ağırlığı eklenmez."),
            (Lang::English, false) => format!("Same load: the {load} N that the present wing carries at its best glide. The weight of a larger wing is not added."),
            (Lang::English, true) => format!("Same load: the {load} N that the first wing carried at its best glide. The weight of a larger wing is not added."),
        });
    }
    if app.sweep_page.measure == Measure::Sweep {
        theme::note(ui, l.t("Ok açısının asıl yararı ses hızına yakındır; bu hesap onu göstermez.", "Sweep pays off near the speed of sound, which this analysis does not show."));
    }
    if app.analysis.report.as_ref().is_some_and(|r| r.ignores_bodies) {
        theme::warning(ui, l.t("Bu sahnede sayılmayan bir cisim var: gerçek L/D daha düşüktür.", "Something in this scene is not counted: the real L/D is lower."));
    }
    if let Some((text, why)) = drag_caveat(app.analysis.settings.re(), l) {
        theme::note(ui, text).on_hover_text(why);
    }
}

/// Both wings from above, on one scale and with the quarter points of their roots on one another.
fn plan(ui: &mut Ui, now: &WingParams, new: Option<&WingParams>) {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 84.0), Sense::hover());
    let outline = |w: &WingParams| -> Vec<Vec2> {
        let list = stations(w).list;
        let edge = |share: f32| list.iter().map(move |s| vec2(s.quarter.z, s.quarter.x + share * s.chord)).collect::<Vec<_>>();
        let (front, back) = (edge(-0.25), edge(0.75));
        let mirrored = |v: &Vec2| vec2(-v.x, v.y);
        let half = front.iter().copied().chain(back.iter().rev().copied());
        if !w.both_sides {
            return half.chain([front[0]]).collect();
        }
        let left = back.iter().map(mirrored).chain(front.iter().rev().map(mirrored));
        half.chain(left).chain([front[0]]).collect()
    };
    let shapes: Vec<(Vec<Vec2>, Color32)> = [(Some(now), theme::MUTED), (new, theme::CHOSEN)].into_iter().filter_map(|(w, c)| Some((outline(w?), c))).collect();
    let all = || shapes.iter().flat_map(|s| s.0.iter());
    let (low, high) = all().fold((Vec2::INFINITY, -Vec2::INFINITY), |(a, b), p| (a.min(*p), b.max(*p)));
    let scale = ((rect.width() - 8.0) / (high.x - low.x)).min((rect.height() - 12.0) / (high.y - low.y));
    if !scale.is_finite() {
        return;
    }
    let middle = (low + high) * 0.5;
    for (shape, color) in &shapes {
        let line = shape.iter().map(|p| rect.center() + (*p - middle) * scale).collect();
        ui.painter().add(Shape::line(line, Stroke::new(1.5, *color)));
    }
}

struct Row<'a> {
    name: &'a str,
    /// Of the present and of the chosen design.
    values: [Option<f32>; 2],
    write: Box<dyn Fn(f32) -> String + 'a>,
    /// Whether more is better (1), worse (-1) or neither (0). None: a change in per cent says nothing.
    good: Option<f32>,
}

/// In per cent, and whether it is for the better (1), the worse (-1) or neither.
fn change([a, b]: [Option<f32>; 2], good: f32) -> Option<(i32, f32)> {
    let share = (b? / a? - 1.0) * 100.0;
    let percent = share.round() as i32;
    share.is_finite().then(|| (percent, if percent == 0 { 0.0 } else { good * share.signum() }))
}

fn table(ui: &mut Ui, rows: &[Row], l: Lang) {
    const ROW: f32 = 21.0;
    const COLUMNS: [f32; 3] = [0.58, 0.79, 1.0];
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), ROW * (rows.len() + 1) as f32), Sense::hover());
    let painter = ui.painter();
    let small = FontId::proportional(12.0);
    let place = |i: usize, column: f32| pos2(rect.left() + rect.width() * column, rect.top() + ROW * (i as f32 + 0.5));
    painter.text(place(0, COLUMNS[0]), Align2::RIGHT_CENTER, l.t("şimdi", "now"), small.clone(), theme::MUTED);
    painter.text(place(0, COLUMNS[1]), Align2::RIGHT_CENTER, l.t("seçili", "chosen"), small.clone(), theme::CHOSEN);
    for (i, row) in rows.iter().enumerate() {
        let i = i + 1;
        painter.hline(rect.x_range(), rect.top() + ROW * i as f32, Stroke::new(1.0, theme::RULE.gamma_multiply(0.7)));
        painter.text(place(i, 0.0), Align2::LEFT_CENTER, row.name, small.clone(), theme::TEXT);
        for (v, (column, color)) in row.values.iter().zip([(COLUMNS[0], theme::MUTED), (COLUMNS[1], theme::TEXT)]) {
            painter.text(place(i, column), Align2::RIGHT_CENTER, v.map_or("–".into(), |v| (row.write)(v)), small.clone(), color);
        }
        let Some((percent, better)) = row.good.and_then(|g| change(row.values, g)) else { continue };
        let text = match percent {
            0 => l.t("aynı", "same").to_string(),
            p => format!("{}{}", if p > 0 { "+" } else { "" }, l.percent(p as f32, 0)),
        };
        let color = if better > 0.0 { SERIES[2] } else if better < 0.0 { theme::WARNING } else { theme::MUTED };
        painter.text(place(i, COLUMNS[2]), Align2::RIGHT_CENTER, text, small.clone(), color);
    }
}

pub fn tables(l: Lang) -> [(Table, &'static str, &'static str); 1] {
    [(Table::Measures, l.t("Ölçü taraması, CSV…", "Change of a measure, CSV…"), l.t("Her değer için L/D, kök momenti ve en düşük hız", "L/D, root bending and slowest speed for every value"))]
}

pub fn has_tables(app: &Studio) -> bool {
    app.sweep_page.outcome().is_some_and(|o| o.done)
}

pub fn export(app: &mut Studio) {
    let page = &app.sweep_page;
    if let Some((q, o)) = page.sweeper.as_ref().and_then(Sweeper::question).zip(page.outcome()) {
        let csv = export::measures(q, o);
        app.export_csv(Table::Measures.file_name(), csv);
    }
}

/// For test scripts.
pub fn state(app: &Studio) -> Value {
    let page = &app.sweep_page;
    let Some(o) = page.outcome() else { return Value::Null };
    let row = |p: Point| json!([p.value, p.best, p.loaded.map(|l| [l.lift_to_drag, l.bending]), p.slowest]);
    json!({ "measure": format!("{:?}", page.measure), "done": o.done, "points": o.points.len(), "load": o.load, "now": row(o.now), "chosen": page.chosen().map(row) })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_change_is_for_the_better_or_the_worse() {
        assert_eq!(change([Some(16.0), Some(18.0)], 1.0), Some((13, 1.0)));
        assert_eq!(change([Some(0.4), Some(0.5)], -1.0), Some((25, -1.0)));
        assert_eq!(change([Some(0.5), Some(0.4)], -1.0), Some((-20, 1.0)));
        // Less than what one would write is no change.
        assert_eq!(change([Some(100.0), Some(100.4)], 1.0), Some((0, 0.0)));
        assert_eq!(change([Some(1.0), None], 1.0), None);
        assert_eq!(change([Some(0.0), Some(1.0)], 1.0), None);
    }
}
