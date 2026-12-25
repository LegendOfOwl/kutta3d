//! Colours, text sizes and the few widgets that every panel uses.

use k3d_core::{
    analysis::compare::{Compared, Difference},
    colours::{self, Rgb},
    text::{self, Lang},
};
use eframe::egui::{style::NumberFormatter, *};
use std::collections::BTreeSet;

const fn of([r, g, b]: Rgb) -> Color32 {
    Color32::from_rgb(r, g, b)
}

pub const ACCENT: Color32 = Color32::from_rgb(76, 198, 255);
pub const TEXT: Color32 = Color32::from_rgb(224, 232, 240);
pub const MUTED: Color32 = Color32::from_rgb(155, 170, 185);
pub const WARNING: Color32 = Color32::from_rgb(232, 178, 92);
pub const PANEL: Color32 = Color32::from_rgb(24, 30, 37);
pub const CANVAS: Color32 = Color32::from_rgb(17, 23, 30);
pub const RULE: Color32 = of(colours::RULE);
/// Plot lines. Checked for contrast and colour-blind separation on `PANEL`.
pub const SERIES: [Color32; 3] =
    [Color32::from_rgb(58, 159, 212), Color32::from_rgb(208, 138, 60), Color32::from_rgb(120, 190, 120)];
/// Curves kept for comparison: pale, so that the present ones stand out.
pub const KEPT: [Color32; 4] = [
    Color32::from_rgb(150, 160, 172),
    Color32::from_rgb(178, 142, 178),
    Color32::from_rgb(172, 164, 118),
    Color32::from_rgb(120, 164, 160),
];
/// The design B of a comparison: its name, its numbers and its lines.
pub const DESIGN_B: Color32 = Color32::from_rgb(214, 178, 138);
/// What was picked in a chart.
pub const CHOSEN: Color32 = Color32::from_rgb(255, 180, 84);
/// The fast analysis on the wing; the first three as in its plots.
pub const LATTICE_LIFT: Color32 = of(colours::LATTICE_LIFT);
pub const LATTICE_INDUCED: Color32 = of(colours::LATTICE_INDUCED);
pub const LATTICE_PROFILE: Color32 = of(colours::LATTICE_PROFILE);
pub const LATTICE_DOWNWASH: Color32 = of(colours::LATTICE_DOWNWASH);
pub const LATTICE_TRANSITION: Color32 = of(colours::LATTICE_TRANSITION);
/// Drag of fuselages in the shares and the build-up.
pub const BODY: Color32 = Color32::from_rgb(198, 156, 240);
/// Blade sections beyond their stall.
pub const STALLED: Color32 = of(colours::STALLED);
/// x, y, z.
pub const AXES: [Color32; 3] =
    [Color32::from_rgb(240, 104, 101), Color32::from_rgb(102, 206, 135), Color32::from_rgb(103, 156, 250)];

pub const SIDE_PANEL_WIDTH: f32 = 288.0;
const VALUE_WIDTH: f32 = 66.0;
const LABEL_SHARE: f32 = 0.40;

pub fn install(ctx: &Context) {
    ctx.set_theme(Theme::Dark);
    ctx.global_style_mut(|style| {
        style.text_styles.insert(TextStyle::Body, FontId::proportional(14.0));
        style.text_styles.insert(TextStyle::Button, FontId::proportional(14.0));
        style.text_styles.insert(TextStyle::Small, FontId::proportional(12.0));
        style.text_styles.insert(TextStyle::Monospace, FontId::monospace(13.0));
        style.spacing.item_spacing = vec2(8.0, 6.0);
        style.spacing.interact_size.y = 23.0;
        style.spacing.button_padding = vec2(7.0, 3.0);
        style.spacing.window_margin = Margin::same(14);
        style.spacing.menu_margin = Margin::same(8);
        // Room for the scroll bar, which would otherwise cover the last digit of the values.
        style.spacing.scroll.floating_allocated_width = 9.0;
        let v = &mut style.visuals;
        v.panel_fill = PANEL;
        v.window_fill = PANEL;
        v.window_stroke = Stroke::new(1.0, RULE);
        v.extreme_bg_color = Color32::from_rgb(14, 20, 26);
        v.faint_bg_color = Color32::from_rgb(29, 37, 45);
        v.selection.bg_fill = Color32::from_rgb(28, 69, 88);
        v.selection.stroke = Stroke::new(1.0, ACCENT);
        v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, RULE);
        v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, TEXT);
        v.widgets.inactive.fg_stroke = Stroke::new(1.0, TEXT);
        v.widgets.inactive.weak_bg_fill = Color32::from_rgb(38, 47, 56);
        v.widgets.inactive.bg_fill = Color32::from_rgb(47, 61, 73);
        v.widgets.hovered.weak_bg_fill = Color32::from_rgb(46, 64, 76);
        v.hyperlink_color = ACCENT;
    });
}

/// Numbers in fields, plots and rows follow the language from here on.
pub fn set_language(ctx: &Context, l: Lang) {
    if language(ctx) == Some(l) {
        return;
    }
    ctx.data_mut(|d| d.insert_temp(Id::unique("language"), l));
    let format = move |value: f64, decimals: std::ops::RangeInclusive<usize>| match value.round() {
        // Large whole numbers in groups of three, as in the rows.
        whole if value.abs() >= 1e4 && (*decimals.start() == 0 || whole == value) => text::grouped(whole as f32),
        _ => l.digits(emath::format_with_decimals_in_range(value, decimals)),
    };
    ctx.global_style_mut(|style| style.number_formatter = NumberFormatter::new(format));
}

fn language(ctx: &Context) -> Option<Lang> {
    ctx.data(|d| d.get_temp(Id::unique("language")))
}

/// Numbers in a text the way the language of the window writes them.
pub fn digits(ctx: &Context, text: impl Into<String>) -> String {
    language(ctx).unwrap_or_default().digits(text)
}

/// What somebody typed into a number field: with a point or a comma, whatever the language.
pub fn parse_number(text: &str) -> Option<f64> {
    let plain = |c: char| match c {
        '−' => '-',
        ',' => '.',
        c => c,
    };
    text.chars().filter(|c| !c.is_whitespace() && *c != '%').map(plain).collect::<String>().parse().ok()
}

pub fn frame() -> Frame {
    Frame::new().fill(PANEL).inner_margin(Margin::symmetric(14, 10))
}

pub fn heading(ui: &mut Ui, title: &str) {
    ui.label(RichText::new(title).size(18.0).strong());
}

/// Title of a group of controls.
pub fn caption(ui: &mut Ui, title: &str) {
    if !ui.layout().is_horizontal() {
        ui.add_space(6.0);
    }
    ui.label(RichText::new(title).size(13.0).color(MUTED).strong());
}

pub fn note(ui: &mut Ui, text: &str) -> Response {
    ui.label(RichText::new(text).size(12.0).color(MUTED))
}

/// Something to know before trusting a number.
pub fn warning(ui: &mut Ui, text: &str) {
    ui.label(RichText::new(text).size(12.0).color(WARNING));
}

/// Space between groups in a wrapping toolbar, where a separator would grow to full height.
pub fn gap(ui: &mut Ui) {
    ui.add_space(12.0);
}

/// A block that starts closed.
pub fn foldout(ui: &mut Ui, title: &str, content: impl FnOnce(&mut Ui)) {
    let shown = CollapsingHeader::new(title).show(ui, content);
    mark(ui, title, shown.header_response.rect);
}

/// A heading with a line on what stands below it, which is what one needs less often. Returns whether that is to be shown;
/// `open` remembers it.
pub fn fold(ui: &mut Ui, open: &mut BTreeSet<String>, key: &str, title: &str, about: &str) -> bool {
    ui.add_space(3.0);
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 45.0), Sense::click());
    mark(ui, title, rect);
    if response.clicked() && !open.remove(key) {
        open.insert(key.into());
    }
    let is_open = open.contains(key);
    let painter = ui.painter();
    painter.hline(rect.x_range(), rect.top(), Stroke::new(1.0, RULE));
    let color = if response.hovered() { ACCENT } else { TEXT };
    painter.text(rect.left_top() + vec2(0.0, 15.0), Align2::LEFT_CENTER, title, FontId::proportional(14.0), color);
    painter.text(rect.left_top() + vec2(0.0, 32.0), Align2::LEFT_CENTER, about, FontId::proportional(12.0), MUTED);
    let c = pos2(rect.right() - 7.0, rect.center().y);
    let arrow = if is_open { [vec2(-4.0, -2.0), vec2(0.0, 2.5), vec2(4.0, -2.0)] } else { [vec2(-2.0, -4.0), vec2(2.5, 0.0), vec2(-2.0, 4.0)] };
    painter.add(Shape::line(arrow.map(|v| c + v).to_vec(), Stroke::new(1.5, MUTED)));
    is_open
}

/// A button that opens a menu, with the arrow that says so.
pub fn menu(ui: &mut Ui, title: &str, name: &str, content: impl FnOnce(&mut Ui)) {
    // The font has no such arrow; it gets the room of a few spaces.
    let button = ui.menu_button(format!("{title}     "), content).response;
    let c = pos2(button.rect.right() - ui.spacing().button_padding.x - 6.0, button.rect.center().y + 0.5);
    let arrow = [vec2(-3.5, -1.8), vec2(0.0, 1.8), vec2(3.5, -1.8)].map(|v| c + v);
    ui.painter().add(Shape::line(arrow.to_vec(), Stroke::new(1.4, MUTED)));
    mark(ui, name, button.rect);
}

/// Name on the left, value on the right.
pub fn row(ui: &mut Ui, name: &str, value: impl Into<String>) -> Response {
    let value = digits(ui.ctx(), value);
    ui.horizontal(|ui| {
        ui.label(name);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| ui.monospace(value));
    })
    .response
}

/// A number that stands out, below its title.
pub fn number(ui: &mut Ui, title: &str, value: impl Into<String>) {
    ui.scope(|ui| titled(ui, title, (value.into(), TEXT), 26.0));
}

/// One of the main numbers of the measurement panel. `source` says where it comes from; the lines of `small` stand
/// below it.
pub fn main_number(ui: &mut Ui, title: &str, number: (String, Color32), source: (String, Color32), small: &[String], help: &str) {
    let block = ui.scope(|ui| {
        titled(ui, title, number, 30.0);
        ui.label(RichText::new(source.0).size(12.0).color(source.1));
        for line in small {
            ui.label(RichText::new(digits(ui.ctx(), line)).size(12.0).color(MUTED));
        }
    });
    block.response.on_hover_text(help);
}

fn titled(ui: &mut Ui, title: &str, (number, color): (String, Color32), size: f32) {
    ui.spacing_mut().item_spacing.y = 2.0;
    ui.label(RichText::new(title).size(13.0).color(MUTED));
    ui.label(RichText::new(digits(ui.ctx(), number)).size(size).color(color));
}

/// A thin bar parted by shares of one whole.
pub fn share_bar(ui: &mut Ui, shares: impl IntoIterator<Item = (f32, Color32)>) {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 5.0), Sense::hover());
    let mut x = rect.left();
    for (share, color) in shares {
        let width = rect.width() * share.clamp(0.0, 1.0);
        ui.painter().rect_filled(Rect::from_min_size(pos2(x, rect.top()), vec2((width - 1.0).max(0.0), rect.height())), 1.5, color);
        x += width;
    }
}

/// A, B and the difference; the source is the title.
pub fn compared_rows(ui: &mut Ui, l: Lang, title: &str, color: Color32, rows: &[(&str, Compared, fn(f32) -> String)]) -> Response {
    // Left edges are for the name, right edges for the numbers.
    const COLUMNS: [f32; 3] = [0.40, 0.64, 1.0];
    const ROW: f32 = 17.0;
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), ROW * (rows.len() + 1) as f32 + 2.0), Sense::hover());
    let painter = ui.painter();
    let small = FontId::proportional(12.0);
    let place = |i: usize, column: f32| pos2(rect.left() + rect.width() * column, rect.top() + ROW * (i as f32 + 0.5));
    // The heads of the columns stand over the numbers of the first table only where there is room.
    let used = painter.text(place(0, 0.0), Align2::LEFT_CENTER, title, small.clone(), color).right();
    for (column, (head, color)) in COLUMNS.into_iter().zip([("A", TEXT), ("B", DESIGN_B), ("A − B", MUTED)]) {
        let at = place(0, column);
        if at.x - 34.0 > used || column < 1.0 && at.x - 10.0 > used {
            painter.text(at, Align2::RIGHT_CENTER, head, small.clone(), color);
        }
    }
    let number = FontId::monospace(12.0);
    for (i, (name, c, write)) in rows.iter().enumerate() {
        let write = |v: f32| match write(v) {
            _ if !v.is_finite() => "–".to_string(),
            // No "-0.00".
            text if text.trim_start_matches(['-', '0', '.']).is_empty() => l.digits(text.trim_start_matches('-')),
            text => l.digits(text).replace('-', "−"),
        };
        painter.text(place(i + 1, 0.0), Align2::LEFT_CENTER, *name, small.clone(), MUTED);
        painter.text(place(i + 1, COLUMNS[0]), Align2::RIGHT_CENTER, write(c.a), number.clone(), TEXT);
        painter.text(place(i + 1, COLUMNS[1]), Align2::RIGHT_CENTER, write(c.b), number.clone(), DESIGN_B);
        let (text, font, color) = match c.difference {
            Difference::Of(d) => (format!("{}{}", if d > 0.0 { "+" } else { "" }, write(d)), number.clone(), TEXT),
            Difference::None => (l.t("aynı", "same").into(), small.clone(), MUTED),
            Difference::Unclear => (l.t("fark belirsiz", "unclear").into(), small.clone(), MUTED),
        };
        painter.text(place(i + 1, COLUMNS[2]), Align2::RIGHT_CENTER, text, font, color);
    }
    response
}

/// Remember where a control is, so that a test script can click it by name.
pub fn mark(ui: &Ui, name: &str, rect: Rect) {
    ui.ctx().data_mut(|d| d.insert_temp(Id::unique(("script target", name)), rect));
}

pub fn marked(ctx: &Context, name: &str) -> Option<Rect> {
    ctx.data(|d| d.get_temp(Id::unique(("script target", name))))
}

/// Number format of a slider row.
#[derive(Clone, Copy)]
pub struct Unit {
    /// "%" goes to the side of the number where the language puts it.
    pub suffix: &'static str,
    pub decimals: usize,
    pub logarithmic: bool,
}

pub const PLAIN: Unit = Unit { suffix: "", decimals: 2, logarithmic: false };
pub const PERCENT: Unit = Unit { suffix: "%", decimals: 1, logarithmic: false };
pub const DEGREES: Unit = Unit { suffix: "°", decimals: 1, logarithmic: false };
pub const LOG: Unit = Unit { suffix: "", decimals: 2, logarithmic: true };
pub const KILOGRAMS: Unit = Unit { suffix: " kg", ..LOG };
pub const METRES_PER_SECOND: Unit = Unit { suffix: " m/s", decimals: 1, logarithmic: false };

/// Label, slider, value in fixed columns. Returns whether the value changed.
pub fn slider(ui: &mut Ui, name: &str, value: &mut f32, range: std::ops::RangeInclusive<f32>, unit: Unit) -> bool {
    ui.push_id(name, |ui| {
        ui.horizontal(|ui| {
            let width = ui.available_width();
            let gap = ui.spacing().item_spacing.x;
            let height = ui.spacing().interact_size.y;
            label_cell(ui, name, width * LABEL_SHARE);
            ui.spacing_mut().slider_width = (width * (1.0 - LABEL_SHARE) - VALUE_WIDTH - 2.0 * gap).max(40.0);
            let mut slider = Slider::new(value, range.clone()).show_value(false).trailing_fill(true);
            if unit.logarithmic {
                slider = slider.logarithmic(true);
            }
            let bar = ui.add(slider);
            mark(ui, name, bar.rect);
            let speed = if unit.logarithmic {
                f64::from(value.abs().max(1e-3)) * 0.01
            } else {
                f64::from(range.end() - range.start()) / 400.0
            };
            let mut number = DragValue::new(value).range(range).speed(speed).custom_parser(parse_number);
            number = match (unit.suffix, language(ui.ctx())) {
                ("%", Some(Lang::Turkish)) => number.prefix("%"),
                (suffix, _) => number.suffix(suffix),
            };
            if unit.logarithmic {
                number = number.max_decimals(unit.decimals);
            } else {
                number = number.fixed_decimals(unit.decimals);
            }
            let field = ui.add_sized([VALUE_WIDTH, height], number);
            mark(ui, &format!("{name}#"), field.rect);
            bar.changed() || field.changed()
        })
        .inner
    })
    .inner
}

/// One slider of a parameter table: name, value, range, unit.
type Field<'a> = (&'a str, &'a mut f32, std::ops::RangeInclusive<f32>, Unit);

/// Returns whether one of the values changed.
pub fn sliders(ui: &mut Ui, fields: Vec<Field>) -> bool {
    let mut changed = false;
    for (name, value, range, unit) in fields {
        changed |= slider(ui, name, value, range, unit);
    }
    changed
}

/// A left-aligned label of fixed width; the full text shows on hover when cut.
pub fn label_cell(ui: &mut Ui, name: &str, width: f32) {
    let size = vec2(width, ui.spacing().interact_size.y);
    let layout = Layout::left_to_right(Align::Center);
    ui.allocate_ui_with_layout(size, layout, |ui| {
        ui.set_min_width(width);
        ui.add(Label::new(name).truncate());
    });
}

/// A button that remembers its place for test scripts.
pub fn button(ui: &mut Ui, text: &str) -> Response {
    button_if(ui, true, text)
}

/// Greyed out unless `enabled`. Unlike `add_enabled_ui` this also works in wrapping toolbars.
pub fn button_if(ui: &mut Ui, enabled: bool, text: &str) -> Response {
    let response = ui.add_enabled(enabled, Button::new(text));
    mark(ui, text, response.rect);
    response
}

/// A text toggle that remembers its place for test scripts.
pub fn toggle(ui: &mut Ui, on: bool, text: &str) -> Response {
    let response = ui.selectable_label(on, text);
    mark(ui, text, response.rect);
    response
}

pub fn checkbox(ui: &mut Ui, on: &mut bool, text: &str) -> Response {
    let response = ui.checkbox(on, text);
    mark(ui, text, response.rect);
    response
}
