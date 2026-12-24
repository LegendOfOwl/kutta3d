//! The stations of a wing with breaks: a table with a row for each, root to tip, and the same stations in the
//! picture, where they can be moved along the span.

use crate::{
    app::Studio,
    actions::Edit,
    gizmo::{Projection, closest_on_axis},
    i18n::Lang,
    section_editor::Section,
    theme,
};
use eframe::egui::*;
use glam::{Mat4, Vec3};
use k3d_geom::{
    profile::Profile,
    scene::Shape as Body,
    wing::{self, MAX_BREAKS, MIN_PANEL, WingParams},
};

const LABEL_WIDTH: f32 = 30.0;
const SECTION_WIDTH: f32 = 42.0;
const GAP: f32 = 2.0;
const PICK_RADIUS: f32 = 9.0;

/// What the user chose in the table. Stations count from the root, 0, to the tip.
#[derive(Default)]
pub struct Picked {
    pub station: Option<usize>,
    /// Open the section of the station in the editor.
    pub open: bool,
    /// Breaks came or went, so an open editor may show another one now.
    pub renumbered: bool,
}

pub fn section_of(wing: &WingParams, station: usize) -> Section {
    match station {
        0 => Section::Root,
        k if k <= wing.breaks.len() => Section::Break(k - 1),
        _ => Section::Tip,
    }
}

pub fn station_of(wing: &WingParams, section: Section) -> usize {
    match section {
        Section::Root => 0,
        Section::Break(i) => i + 1,
        Section::Tip => wing.breaks.len() + 1,
    }
}

pub fn name(wing: &WingParams, station: usize, l: Lang) -> String {
    match section_of(wing, station) {
        Section::Root => l.t("Kök", "Root").into(),
        Section::Break(i) => (i + 1).to_string(),
        Section::Tip => l.t("Uç", "Tip").into(),
    }
}

/// Greyed out with the reason when there is no room. Returns whether a break was added.
pub fn add_button(wing: &mut WingParams, ui: &mut Ui, l: Lang, picked: &mut Picked) -> bool {
    let text = l.t("Ara kesit ekle", "Add break");
    let help = l.t(
        "En uzun bölümün ortasına bir kesit koyar. Biçim değişmez; sonra o kesitin yerini, veterini ve açılarını değiştirirsiniz.",
        "Puts a station in the middle of the longest panel. The shape stays as it is; then you change its place, chord and angles.",
    );
    let full = l.digits(l.t("Bir kanatta en çok 6 ara kesit olabilir.", "A wing takes at most 6 breaks."));
    let button = theme::button_if(ui, wing.breaks.len() < MAX_BREAKS, text).on_hover_text(help).on_disabled_hover_text(full);
    let new = if button.clicked() { wing.add_break() } else { None };
    if let Some(i) = new {
        (picked.station, picked.renumbered) = (Some(i + 1), true);
    }
    new.is_some()
}

/// Area, aspect ratio, mean chord and sweep of the whole wing in one line.
pub fn derived(wing: &WingParams, ui: &mut Ui, l: Lang) {
    let p = wing::planform(wing);
    let names = [l.t("Alan", "Area"), "AR", l.t("ort. veter", "MAC"), l.t("ok", "sweep")];
    let text = format!("{} {:.2} · {} {:.1} · {} {:.2} · {} {:.1}°", names[0], p.area, names[1], p.span * p.span / p.area, names[2], p.mac, names[3], p.sweep_deg);
    let help = l.t(
        "Yere izdüşen alan, açıklık oranı, ortalama aerodinamik veter, kökten uca ortalama ok açısı (çeyrek veter çizgisi). Uç kanatçığı sayılmaz.",
        "Projected area, aspect ratio, mean aerodynamic chord, mean sweep from root to tip (quarter-chord line). Winglets are not counted.",
    );
    theme::note(ui, &l.digits(text)).on_hover_text(help);
}

/// One number of the table. Returns whether it changed; touching it selects the row.
fn cell(ui: &mut Ui, mark: String, width: f32, value: &mut f32, range: std::ops::RangeInclusive<f32>, decimals: usize, touched: &mut bool) -> bool {
    let speed = if decimals == 2 { 0.01 } else { 0.1 };
    let field = DragValue::new(value).range(range).speed(speed).fixed_decimals(decimals).custom_parser(theme::parse_number);
    let field = ui.add_sized([width, 21.0], field);
    theme::mark(ui, &mark, field.rect);
    *touched |= field.changed() || field.clicked() || field.drag_started() || field.gained_focus();
    field.changed()
}

fn empty_cell(ui: &mut Ui, width: f32, text: &str) {
    let label = Label::new(RichText::new(text).size(12.0).color(theme::MUTED));
    ui.add_sized([width, 21.0], label);
}

/// Every number belongs to its own station: the others stay where they are, except that all that lies further
/// out moves along when the angle of a panel changes.
pub fn table(wing: &mut WingParams, ui: &mut Ui, l: Lang, picked: &mut Picked) -> bool {
    let mut changed = false;
    let last = wing.breaks.len() + 1;
    let semi = if wing.both_sides { 0.5 * wing.span } else { wing.span };
    let width = ((ui.available_width() - LABEL_WIDTH - SECTION_WIDTH - 6.0 * GAP) / 5.0).floor().max(24.0);
    let heads = [
        ("", LABEL_WIDTH, ""),
        (l.t("Konum", "Place"), width, l.t("Kökten uzaklık, açıklık boyunca", "Distance from the root along the span")),
        (l.t("Veter", "Chord"), width, l.t("Bu kesitin veteri", "Chord of this station")),
        (l.t("Ok", "Sweep"), width, l.t("Bu satırdan sonraki bölümün ok açısı, derece (çeyrek veter çizgisi)", "Sweep of the panel from this row outward, degrees (quarter-chord line)")),
        (l.t("Dihed.", "Dihed."), width, l.t("Bu satırdan sonraki bölümün dihedrali, derece", "Dihedral of the panel from this row outward, degrees")),
        (l.t("Burul.", "Twist"), width, l.t("Köke göre burulma, derece; eksi burun aşağı", "Twist relative to the root, degrees; negative is nose down")),
        (l.t("Kesit", "Section"), SECTION_WIDTH, l.t("Tıklayınca kesit düzenleyicide açılır", "Click to open it in the section editor")),
    ];
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing = vec2(GAP, GAP);
        ui.spacing_mut().button_padding = vec2(1.0, 1.0);
        ui.spacing_mut().interact_size.x = 10.0;
        for style in [TextStyle::Button, TextStyle::Body, TextStyle::Monospace] {
            ui.style_mut().text_styles.insert(style, FontId::proportional(12.0));
        }
        ui.horizontal(|ui| {
            for (text, width, help) in heads {
                let label = ui.add_sized([width, 16.0], Label::new(RichText::new(text).size(11.0).color(theme::MUTED)));
                if !help.is_empty() {
                    label.on_hover_text(help);
                }
            }
        });
        for k in 0..=last {
            ui.push_id(k, |ui| {
                ui.horizontal(|ui| {
                    let mut touched = false;
                    changed |= row(wing, ui, l, (k, last), semi, width, picked, &mut touched);
                    if touched {
                        picked.station = Some(k);
                    }
                });
            });
        }
    });
    changed
}

#[allow(clippy::too_many_arguments)]
fn row(wing: &mut WingParams, ui: &mut Ui, l: Lang, (k, last): (usize, usize), semi: f32, width: f32, picked: &mut Picked, touched: &mut bool) -> bool {
    let mut changed = false;
    let named = |column: &str| format!("station {k} {column}");
    let label = ui.add_sized([LABEL_WIDTH, 21.0], Button::selectable(picked.station == Some(k), name(wing, k, l)));
    theme::mark(ui, &named("row"), label.rect);
    if label.clicked() {
        (picked.station, picked.open) = (Some(k), true);
    }
    // Place.
    if k == 0 {
        empty_cell(ui, width, "0");
    } else if k == last {
        let mut tip = semi;
        let inner = wing.breaks[last - 2].at * semi;
        if cell(ui, named("place"), width, &mut tip, inner / (1.0 - MIN_PANEL)..=semi.max(20.0), 2, touched) {
            // The breaks stay where they are; only the last panel changes.
            wing.breaks.iter_mut().for_each(|b| b.at *= semi / tip);
            wing.span *= tip / semi;
            changed = true;
        }
    } else {
        let room = wing.room(k - 1);
        let mut at = wing.breaks[k - 1].at * semi;
        if cell(ui, named("place"), width, &mut at, room.start() * semi..=room.end() * semi, 2, touched) {
            wing.breaks[k - 1].at = (at / semi).clamp(*room.start(), *room.end());
            changed = true;
        }
    }
    // Chord. The others are shares of that of the root.
    let root = wing.chord;
    let share = if k == 0 { None } else if k == last { Some(&mut wing.taper) } else { Some(&mut wing.breaks[k - 1].chord) };
    let mut chord = share.as_ref().map_or(root, |s| **s * root);
    let limits = if k == 0 { 0.1..=8.0 } else { 0.03 * root..=3.0 * root };
    if cell(ui, named("chord"), width, &mut chord, limits, 2, touched) {
        match share {
            Some(share) => *share = chord / root,
            None => {
                wing.chord = chord;
                wing.taper *= root / chord;
                wing.breaks.iter_mut().for_each(|b| b.chord *= root / chord);
            }
        }
        changed = true;
    }
    if k == last {
        empty_cell(ui, width, "");
        empty_cell(ui, width, "");
    } else {
        let [sweep, dihedral] = wing.angles_mut(k);
        changed |= cell(ui, named("sweep"), width, sweep, -60.0..=70.0, 1, touched);
        changed |= cell(ui, named("dihedral"), width, dihedral, -45.0..=45.0, 1, touched);
    }
    if k == 0 {
        empty_cell(ui, width, "0");
    } else {
        let twist = if k == last { &mut wing.twist_deg } else { &mut wing.breaks[k - 1].twist_deg };
        changed |= cell(ui, named("twist"), width, twist, -15.0..=15.0, 1, touched);
    }
    let (text, help) = section_text(wing, k, last, l);
    let button = ui.add_sized([SECTION_WIDTH, 21.0], Button::new(text)).on_hover_text(help);
    theme::mark(ui, &named("section"), button.rect);
    if button.clicked() {
        (picked.station, picked.open) = (Some(k), true);
    }
    changed
}

fn section_text(wing: &WingParams, k: usize, last: usize, l: Lang) -> (RichText, String) {
    let own = match k {
        0 => Some(&wing.root),
        k if k == last => Some(wing.tip.as_ref().unwrap_or(&wing.root)),
        k => wing.breaks[k - 1].section.as_ref(),
    };
    match own {
        Some(Profile::Naca(code)) => (RichText::new(code), format!("NACA {code}")),
        Some(Profile::Custom(_)) => (RichText::new(l.t("özel", "own")), l.t("Çizilmiş ya da dosyadan alınmış kesit", "A section that was drawn or read from a file").into()),
        None => {
            let help = l.t(
                "İki yanındaki kesitlerin karışımı. Açıp değiştirince kendi kesiti olur.",
                "A blend of the sections on both sides. Open and change it to give it a section of its own.",
            );
            (RichText::new(l.t("karma", "blend")).color(theme::MUTED), help.into())
        }
    }
}

/// What can be done with the chosen station.
pub fn buttons(wing: &mut WingParams, ui: &mut Ui, l: Lang, picked: &mut Picked) -> bool {
    let mut changed = false;
    ui.horizontal_wrapped(|ui| {
        changed |= add_button(wing, ui, l, picked);
        let Some(i) = picked.station.and_then(|k| k.checked_sub(1)).filter(|i| *i < wing.breaks.len()) else { return };
        let help = l.t("İki yanındaki bölümler birleşir, öteki kesitler yerinde kalır.", "Joins the panels on both sides; the other stations stay where they are.");
        if theme::button(ui, l.t("Seçileni sil", "Remove selected")).on_hover_text(help).clicked() {
            wing.remove_break(i);
            (picked.station, picked.renumbered, changed) = (None, true, true);
            return;
        }
        if wing.breaks[i].section.is_some() {
            let help = l.t("Kendi kesiti yerine iki yanındakilerin karışımı", "The blend of its neighbours in place of its own section");
            if theme::button(ui, l.t("Karma kesit", "Blend section")).on_hover_text(help).clicked() {
                wing.breaks[i].section = None;
                (picked.renumbered, changed) = (true, true);
            }
        }
    });
    changed
}

// ---- in the picture ----

/// A break being moved along the span. Measured from the start, where the matrix is kept too: the wing turns
/// about its mean chord, which moves with the break.
pub struct StationDrag {
    index: usize,
    world: Mat4,
    /// Leading edge at the start and its share of the semi-span.
    origin: Vec3,
    at: f32,
    grabbed: f32,
}

impl StationDrag {
    fn measure(&self, view: Projection, at: Pos2) -> Option<f32> {
        let axis = self.world.transform_vector3(Vec3::Z);
        Some(closest_on_axis(view.ray(at), self.world.transform_point3(self.origin), axis.normalize_or_zero())? / axis.length().max(1e-6))
    }
}

/// Outline of the chosen station and a handle at the leading edge of every break. Returns whether it owns the pointer.
pub fn mark(app: &mut Studio, ui: &Ui, response: &Response, view: Projection) -> bool {
    let held = ui.input(|i| i.pointer.primary_down());
    app.station_drag = app.station_drag.take().filter(|_| held);
    let scene = app.history.scene.clone();
    let Some((object, Body::Wing(wing))) = app.selected.and_then(|i| Some((i, &scene.objects.get(i)?.shape))) else { return false };
    if wing.breaks.is_empty() || app.panels.hidden || app.tool != crate::gizmo::Tool::Select {
        return false;
    }
    let part = app.engine.parts.iter().position(|p| p.object == object);
    let Some(world) = part.and_then(|k| app.engine.world.get(k)).copied() else { return false };
    let painter = ui.painter();
    let share = |k: usize| if k == 0 { 0.0 } else { wing.breaks.get(k - 1).map_or(1.0, |b| b.at) };
    let shares: Vec<f32> = wing.breaks.iter().map(|b| b.at).chain(app.station.map(share)).collect();
    let lines = wing::outlines_at(wing, &shares);
    if let Some(k) = app.station {
        let line = &lines[wing.breaks.len()];
        let sides: &[f32] = if wing.both_sides && k > 0 { &[1.0, -1.0] } else { &[1.0] };
        for side in sides {
            let path: Vec<Pos2> = line.iter().filter_map(|p| view.to_screen(world.transform_point3(Vec3::new(p.x, p.y, side * p.z)))).collect();
            painter.add(Shape::closed_line(path, Stroke::new(2.0, theme::ACCENT)));
        }
    }
    // The nose is the middle of the section line, which starts and ends at the trailing edge.
    let noses: Vec<Vec3> = lines[..wing.breaks.len()].iter().map(|line| line[line.len() / 2]).collect();
    let on_screen: Vec<Option<Pos2>> = noses.iter().map(|p| view.to_screen(world.transform_point3(*p))).collect();
    let under = |p: Pos2| {
        let near = on_screen.iter().enumerate().filter_map(|(i, q)| Some((i, (*q)?.distance(p)))).min_by(|a, b| a.1.total_cmp(&b.1))?;
        (near.1 < PICK_RADIUS).then_some(near.0)
    };
    let hovered = response.hover_pos().and_then(under);
    if response.drag_started_by(PointerButton::Primary)
        && let Some(at) = ui.input(|i| i.pointer.press_origin())
        && let Some(index) = under(at)
    {
        let mut drag = StationDrag { index, world, origin: noses[index], at: wing.breaks[index].at, grabbed: 0.0 };
        // Seen along the span nothing can be moved; the mouse then turns the picture.
        if let Some(grabbed) = drag.measure(view, at) {
            drag.grabbed = grabbed;
            app.choose_station(Some(index + 1), false);
            app.station_drag = Some(drag);
        }
    }
    let active = app.station_drag.as_ref().map(|d| d.index);
    for (i, p) in on_screen.iter().enumerate() {
        let Some(p) = *p else { continue };
        let on = active.or(hovered) == Some(i) || app.station == Some(i + 1);
        painter.circle(p, if on { 5.5 } else { 4.5 }, if on { theme::ACCENT } else { theme::CANVAS }, Stroke::new(1.5, theme::ACCENT));
        theme::mark(ui, &format!("break {}", i + 1), Rect::from_center_size(p, Vec2::ZERO));
    }
    let semi = if wing.both_sides { 0.5 * wing.span } else { wing.span };
    if let Some(drag) = &app.station_drag {
        let (index, start, grabbed) = (drag.index, drag.at, drag.grabbed);
        let now = response.interact_pointer_pos().filter(|_| response.dragged_by(PointerButton::Primary)).and_then(|at| Some((at, drag.measure(view, at)?)));
        if let Some((at, now)) = now.filter(|_| index < wing.breaks.len()) {
            let room = wing.room(index);
            let new = (start + (now - grabbed) / semi).clamp(*room.start(), *room.end());
            if new != wing.breaks[index].at {
                app.edit(Edit::Shape, |s| {
                    if let Body::Wing(w) = &mut s.objects[object].shape {
                        w.breaks[index].at = new;
                    }
                });
            }
            let text = app.lang.digits(format!("{:.2}", new * semi));
            let galley = painter.layout_no_wrap(text, FontId::monospace(13.0), theme::TEXT);
            let place = Rect::from_min_size(at + vec2(16.0, 14.0), galley.size()).expand2(vec2(6.0, 3.0));
            painter.rect_filled(place, 3.0, theme::PANEL);
            painter.galley(place.min + vec2(6.0, 3.0), galley, theme::TEXT);
        }
        return true;
    }
    if response.clicked()
        && let Some(i) = hovered
    {
        app.choose_station(Some(i + 1), false);
    }
    if hovered.is_some() {
        ui.ctx().set_cursor_icon(CursorIcon::Grab);
    }
    hovered.is_some()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stations_and_sections_match() {
        let mut wing = WingParams::default();
        wing.add_break();
        wing.add_break();
        for k in 0..4 {
            assert_eq!(station_of(&wing, section_of(&wing, k)), k);
        }
        assert_eq!([0, 1, 2, 3].map(|k| section_of(&wing, k)), [Section::Root, Section::Break(0), Section::Break(1), Section::Tip]);
        let names: Vec<String> = (0..4).map(|k| name(&wing, k, Lang::Turkish)).collect();
        assert_eq!(names, ["Kök", "1", "2", "Uç"]);
    }
}
