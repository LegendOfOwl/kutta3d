//! Small line charts: thin marks, round ticks, direct labels, a crosshair on hover.

use crate::shell::theme;
use eframe::egui::*;

const HEIGHT: f32 = 158.0;
const LEFT: f32 = 40.0;
const RIGHT: f32 = 14.0;
const TOP: f32 = 22.0;
const BOTTOM: f32 = 34.0;

#[derive(Default)]
pub struct Series<'a> {
    /// Empty: only a line for comparison, without a place in the key and the readout.
    pub name: &'a str,
    pub points: Vec<[f32; 2]>,
    /// Mark every point; for sparse data such as a polar.
    pub dots: bool,
    pub color: Color32,
}

/// A line at one x with a dot on every curve.
pub struct Mark<'a> {
    pub x: f32,
    pub color: Color32,
    /// Beside the line; may be empty.
    pub name: &'a str,
    pub dashed: bool,
}

#[derive(Default)]
pub struct Chart<'a> {
    pub x_label: &'a str,
    /// Name of x in the hover readout.
    pub x_short: &'a str,
    pub series: Vec<Series<'a>>,
    /// Shown while there is nothing to plot.
    pub empty: &'a str,
    /// Always include zero on the y axis.
    pub from_zero: bool,
    /// Let rare spikes run out of the plot instead of flattening everything else.
    pub clip_spikes: bool,
    /// A line at this x, for the present state.
    pub cursor: Option<f32>,
    /// The first series are sums that grow from one to the next: colour what lies between them.
    pub stacked: usize,
    /// In points; 0: the usual one.
    pub height: f32,
    /// Least range of y as a share of the largest value; 0: the usual one.
    pub least: f32,
    pub marks: Vec<Mark<'a>>,
    /// A click or a drag chooses an x.
    pub pick: bool,
}

/// A curve that varies less than this share of its values is not drawn steeper.
const LEAST: f32 = 0.05;

/// A value range with round tick marks.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Scale {
    low: f32,
    high: f32,
    step: f32,
}

impl Scale {
    fn fit(values: impl Iterator<Item = f32>, include_zero: bool, ticks: f32, least: f32) -> Self {
        let start = if include_zero { (0.0, 0.0) } else { (f32::MAX, f32::MIN) };
        let (mut low, mut high) = values.fold(start, |(a, b), v| (a.min(v), b.max(v)));
        if low > high {
            (low, high) = (0.0, 1.0);
        }
        let least = (low.abs().max(high.abs()) * least).max(0.02);
        if high - low < least {
            let middle = (low + high) * 0.5;
            (low, high) = (middle - least * 0.5, middle + least * 0.5);
        }
        let step = round_step((high - low) / ticks);
        // A hair over a mark is no reason for another one.
        Scale { low: (low / step + 0.02).floor() * step, high: (high / step - 0.02).ceil() * step, step }
    }

    fn ticks(self) -> impl Iterator<Item = f32> {
        let count = ((self.high - self.low) / self.step).round() as usize;
        (0..=count).map(move |i| self.low + self.step * i as f32)
    }

    fn label(self, value: f32) -> String {
        let decimals = (-self.step.log10().floor()).clamp(0.0, 3.0) as usize;
        // Avoid "-0.0".
        let value = if value.abs() < self.step * 0.01 { 0.0 } else { value };
        format!("{value:.decimals$}")
    }
}

/// Remove values far outside the middle 80 %.
fn drop_spikes(values: &mut Vec<f32>) {
    let mut sorted = values.clone();
    sorted.sort_by(f32::total_cmp);
    let at = |share: f32| sorted[((sorted.len() - 1) as f32 * share) as usize];
    let (low, high) = (at(0.1), at(0.9));
    let slack = (high - low).max(0.05);
    values.retain(|v| (low - slack..=high + slack).contains(v));
}

/// The next step of 1, 2 or 5 times a power of ten.
fn round_step(raw: f32) -> f32 {
    let decade = 10f32.powf(raw.log10().floor());
    [1.0, 2.0, 5.0, 10.0].into_iter().map(|m| m * decade).find(|s| *s >= raw * 0.999).unwrap_or(raw)
}

/// Returns the x that was clicked, where the chart has `pick`.
pub fn show(ui: &mut Ui, chart: &Chart) -> Option<f32> {
    let height = if chart.height > 0.0 { chart.height } else { HEIGHT };
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), height), if chart.pick { Sense::click_and_drag() } else { Sense::hover() });
    theme::mark(ui, "plot", rect);
    let plot = Rect::from_min_max(rect.min + vec2(LEFT, TOP), rect.max - vec2(RIGHT, BOTTOM));
    let points = || {
        let all = chart.series.iter().flat_map(|s| &s.points);
        all.filter(|p| p[0].is_finite() && p[1].is_finite())
    };
    if points().next().is_none() {
        let font = FontId::proportional(13.0);
        ui.painter().text(rect.center(), Align2::CENTER_CENTER, chart.empty, font, theme::MUTED);
        return None;
    }
    let x = Scale::fit(chart.series.iter().flat_map(|s| &s.points).map(|p| p[0]).filter(|x| x.is_finite()), false, 4.0, LEAST);
    let mut values: Vec<f32> = points().map(|p| p[1]).collect();
    if chart.clip_spikes {
        drop_spikes(&mut values);
    }
    let y = Scale::fit(values.into_iter(), chart.from_zero, 4.0, if chart.least > 0.0 { chart.least } else { LEAST });
    let write = |text: String| theme::digits(ui.ctx(), text);
    let place = |p: [f32; 2]| {
        pos2(remap(p[0], x.low..=x.high, plot.x_range()), remap(p[1], y.low..=y.high, plot.bottom()..=plot.top()))
    };
    draw_axes(ui, rect, plot, x, y, chart.x_label, &write);
    let inside = ui.painter().with_clip_rect(plot.expand(4.0).intersect(ui.clip_rect()));
    fill_between(&inside, &chart.series[..chart.stacked.min(chart.series.len())], &place);
    if let Some(at) = chart.cursor.filter(|v| (x.low..=x.high).contains(v)) {
        inside.vline(place([at, y.low]).x, plot.y_range(), Stroke::new(1.5, theme::ACCENT.gamma_multiply(0.8)));
    }
    for series in &chart.series {
        draw_series(&inside, series, &place);
    }
    for (i, mark) in chart.marks.iter().enumerate() {
        let other = chart.marks.iter().enumerate().find(|(k, _)| *k != i).map(|(_, m)| m.x);
        draw_mark(&inside, plot, mark, other, &chart.series, &place);
    }
    legend(ui, plot, &chart.series);
    if let Some(pointer) = response.hover_pos() {
        crosshair(ui, plot, chart, pointer, &place, &write);
    }
    let held = response.clicked() || response.dragged();
    response.interact_pointer_pos().filter(|_| chart.pick && held).map(|p| remap_clamp(p.x, plot.x_range(), x.low..=x.high))
}

/// `other` is the x of another mark, over which the name should not run.
fn draw_mark(painter: &Painter, plot: Rect, mark: &Mark, other: Option<f32>, series: &[Series], place: &impl Fn([f32; 2]) -> Pos2) {
    let x = place([mark.x, 0.0]).x;
    let ends = [pos2(x, plot.top()), pos2(x, plot.bottom())];
    if mark.dashed {
        painter.extend(Shape::dashed_line(&ends, Stroke::new(1.0, mark.color.gamma_multiply(0.6)), 3.0, 4.0));
    } else {
        painter.line_segment(ends, Stroke::new(1.5, mark.color));
    }
    for s in series {
        if let Some(p) = s.points.iter().find(|p| p[0] == mark.x && p[1].is_finite()) {
            painter.circle(place(*p), 4.0, if mark.dashed { theme::PANEL } else { mark.color }, Stroke::new(1.5, mark.color));
        }
    }
    // The present state above, what was chosen at the bottom.
    let left = name_goes_left(x, other.map(|o| place([o, 0.0]).x), plot.x_range());
    let (dx, h) = if left { (-7.0, Align::Max) } else { (7.0, Align::Min) };
    let (y, v) = if mark.dashed { (plot.top() + 2.0, Align::Min) } else { (plot.bottom() - 4.0, Align::Max) };
    painter.text(pos2(x + dx, y), Align2([h, v]), mark.name, FontId::proportional(12.0), mark.color);
}

/// A chart with its title above.
pub fn chart(ui: &mut Ui, title: &str, x: (&str, &str), series: Vec<Series>, from_zero: bool) {
    ui.label(RichText::new(title).size(13.0).strong());
    // The friction at the nose would flatten everything behind it.
    let clip_spikes = title.contains("Cf");
    show(ui, &Chart { x_label: x.0, x_short: x.1, series, empty: "–", from_zero, clip_spikes, ..Default::default() });
}

pub fn series<'a>(name: &'a str, color: Color32, points: impl Iterator<Item = (f64, f64)>) -> Series<'a> {
    Series { name, points: points.map(|(x, y)| [x as f32, y as f32]).collect(), dots: false, color }
}

fn draw_axes(ui: &Ui, rect: Rect, plot: Rect, x: Scale, y: Scale, x_label: &str, write: &dyn Fn(String) -> String) {
    let painter = ui.painter();
    let font = FontId::monospace(11.0);
    let grid = Stroke::new(1.0, theme::RULE.gamma_multiply(0.7));
    for value in y.ticks() {
        let at = remap(value, y.low..=y.high, plot.bottom()..=plot.top());
        painter.hline(plot.x_range(), at, grid);
        let place = pos2(plot.left() - 6.0, at);
        painter.text(place, Align2::RIGHT_CENTER, write(y.label(value)), font.clone(), theme::MUTED);
    }
    for value in x.ticks() {
        let at = remap(value, x.low..=x.high, plot.x_range());
        painter.vline(at, plot.bottom()..=plot.bottom() + 3.0, grid);
        painter.text(pos2(at, plot.bottom() + 5.0), Align2::CENTER_TOP, write(x.label(value)), font.clone(), theme::MUTED);
    }
    let place = pos2(plot.center().x, rect.bottom());
    painter.text(place, Align2::CENTER_BOTTOM, x_label, FontId::proportional(12.0), theme::MUTED);
}

/// The parts of a sum over each other, from zero up. All have the same places on x.
fn fill_between(painter: &Painter, sums: &[Series], place: &impl Fn([f32; 2]) -> Pos2) {
    for (i, upper) in sums.iter().enumerate() {
        let mut mesh = Mesh::default();
        let color = upper.color.gamma_multiply(0.42);
        for (k, p) in upper.points.iter().enumerate() {
            let below = i.checked_sub(1).and_then(|i| sums[i].points.get(k)).map_or(0.0, |p| p[1]);
            mesh.colored_vertex(place([p[0], below]), color);
            mesh.colored_vertex(place(*p), color);
            if k > 0 {
                let n = 2 * k as u32;
                mesh.add_triangle(n - 2, n - 1, n);
                mesh.add_triangle(n - 1, n, n + 1);
            }
        }
        painter.add(Shape::mesh(mesh));
    }
}

fn draw_series(painter: &Painter, series: &Series, place: &impl Fn([f32; 2]) -> Pos2) {
    let path: Vec<Pos2> =
        series.points.iter().filter(|p| p[0].is_finite() && p[1].is_finite()).map(|p| place(*p)).collect();
    if series.dots || path.len() == 1 {
        for p in &path {
            painter.circle(*p, 3.5, series.color, Stroke::new(1.5, theme::PANEL));
        }
    }
    painter.add(Shape::line(path, Stroke::new(1.6, series.color)));
}

/// Names above the plot, each beside a piece of its line. A single series needs none. What does
/// not fit beside the others is left out; the readout under the pointer names it.
fn legend(ui: &Ui, plot: Rect, series: &[Series]) {
    if series.len() < 2 {
        return;
    }
    let mut x = plot.left();
    let y = plot.top() - 12.0;
    for s in series.iter().filter(|s| !s.name.is_empty()) {
        let galley = ui.painter().layout_no_wrap(s.name.into(), FontId::proportional(12.0), theme::TEXT);
        if x + 17.0 + galley.size().x > plot.right() + RIGHT {
            break;
        }
        ui.painter().hline(x..=x + 12.0, y, Stroke::new(2.0, s.color));
        let width = galley.size().x;
        ui.painter().galley(pos2(x + 17.0, y - 0.5 * galley.size().y), galley, theme::TEXT);
        x += 17.0 + width + 14.0;
    }
}

/// Snap to the nearest x and read all series there.
fn crosshair(ui: &Ui, plot: Rect, chart: &Chart, pointer: Pos2, place: &impl Fn([f32; 2]) -> Pos2, write: &dyn Fn(String) -> String) {
    let nearest = |s: &Series| {
        s.points
            .iter()
            .copied()
            .filter(|p| p[1].is_finite())
            .min_by(|a, b| (place(*a).x - pointer.x).abs().total_cmp(&(place(*b).x - pointer.x).abs()))
    };
    let Some(first) = chart.series.iter().find_map(nearest) else { return };
    let painter = ui.painter();
    let x = place(first).x;
    painter.vline(x, plot.y_range(), Stroke::new(1.0, theme::MUTED));
    let mut text = format!("{} {:.2}", chart.x_short, first[0]);
    for series in chart.series.iter().filter(|s| !s.name.is_empty()) {
        if let Some(p) = nearest(series) {
            painter.with_clip_rect(plot.expand(5.0)).circle(
                place(p),
                4.0,
                series.color,
                Stroke::new(2.0, theme::PANEL),
            );
            text.push_str(&format!("   {} {:.3}", series.name, p[1]));
        }
    }
    let least = plot.left() - LEFT + 6.0;
    let most = plot.right() + 6.0;
    // Long values wrap instead of leaving the panel.
    let galley = painter.layout(write(text), FontId::proportional(12.0), theme::TEXT, most - least);
    let left = place_centered(x, galley.size().x, least, most);
    let place = Rect::from_min_size(pos2(left, plot.top() - 20.0), galley.size());
    painter.rect_filled(place.expand2(vec2(5.0, 2.0)), 3.0, Color32::from_rgb(38, 47, 56));
    painter.galley(place.min, galley, theme::TEXT);
}

/// Left edge of something `width` wide, centered on `x` as far as it stays between the limits. What
/// does not fit at all starts at `least`.
fn place_centered(x: f32, width: f32, least: f32, most: f32) -> f32 {
    (x - width * 0.5).min(most - width).max(least)
}

/// Away from the other mark if there is room, else to the wider side.
fn name_goes_left(x: f32, other: Option<f32>, plot: Rangef) -> bool {
    const ROOM: f32 = 90.0;
    let wider = x > plot.center();
    other.filter(|o| *o != x).map(|o| o > x).filter(|left| if *left { x - plot.min > ROOM } else { plot.max - x > ROOM }).unwrap_or(wider)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_keep_clear_of_the_other_mark() {
        let plot = Rangef::new(0.0, 600.0);
        assert!(!name_goes_left(450.0, Some(420.0), plot) && name_goes_left(420.0, Some(450.0), plot));
        // No room at the edge, and nothing else in the way.
        assert!(name_goes_left(590.0, Some(420.0), plot));
        assert!(name_goes_left(400.0, None, plot) && !name_goes_left(100.0, None, plot));
    }

    #[test]
    fn readout_stays_in_the_panel() {
        assert_eq!(place_centered(50.0, 20.0, 0.0, 100.0), 40.0);
        assert_eq!(place_centered(1.0, 20.0, 0.0, 100.0), 0.0);
        assert_eq!(place_centered(99.0, 20.0, 0.0, 100.0), 80.0);
        assert_eq!(place_centered(50.0, 130.0, 0.0, 100.0), 0.0);
    }

    #[test]
    fn scales_are_round() {
        let s = Scale::fit([-0.31, 0.87].into_iter(), false, 4.0, LEAST);
        assert!((s.low + 0.5).abs() < 1e-5 && (s.high - 1.0).abs() < 1e-5, "{s:?}");
        assert_eq!(s.label(-1e-9), "0.0");
        let flat = Scale::fit([0.4, 0.4].into_iter(), false, 4.0, LEAST);
        assert!(flat.low < 0.4 && flat.high > 0.4 && flat.ticks().count() < 9, "{flat:?}");
        let mut spiky = vec![0.5; 50];
        spiky.extend([0.1, 14.0, -3.0]);
        spiky.extend([0.55; 20]);
        drop_spikes(&mut spiky);
        assert!(spiky.len() == 70, "{}", spiky.len());
        assert!(Scale::fit([2.0, 3.0].into_iter(), true, 4.0, LEAST).low == 0.0);
    }
}
