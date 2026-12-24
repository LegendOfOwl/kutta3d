//! The picture: camera control, picking, and what is drawn over it.

use crate::{
    app::Studio,
    compare,
    engine::Engine,
    gizmo::{self, Projection, Tool},
    i18n::{Lang, Message},
    overlay::{DRAG_STRETCH, Notes, Point as Balance, Trust},
    theme,
};
use eframe::egui::*;
use glam::{Vec2 as Point, Vec3};
use k3d_render::{BodyColor, Field, catch_color, field_color, field_range, friction_color, friction_range};

const ORBIT_SPEED: f32 = 0.008;
const ZOOM_SPEED: f32 = 0.002;
const OVERLAY_FILL: Color32 = Color32::from_rgba_premultiplied(18, 23, 29, 214);

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let (rect, response) = ui.allocate_exact_size(ui.available_size().max(Vec2::splat(1.0)), Sense::click_and_drag());
    let scale = ui.ctx().pixels_per_point();
    let compared = app.compare.is_some();
    // A on the left, B on the right, with one camera.
    let [left, right] = if compared { halves(rect) } else { [rect; 2] };
    app.viewport_pixels = [left.width(), left.height()].map(|n| (n * scale).round().max(1.0) as u32);
    let whole = Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0));
    if app.engine.sim.is_none() && app.engine.is_building() {
        // Nothing was drawn yet, and slow cards take their time.
        ui.painter_at(rect).rect_filled(rect, 0.0, theme::CANVAS);
    } else {
        ui.painter_at(rect).image(app.viewport_texture, left, whole, Color32::WHITE);
    }
    let view = Projection { camera: app.engine.camera, rect: left };
    let labelled = app.panels.overlay && !app.panels.hidden;
    if let Some(c) = &app.compare {
        ui.painter_at(rect).rect_filled(rect.with_min_x(left.right()), 0.0, theme::RULE);
        if c.pair.engine.draws == 0 {
            ui.painter_at(rect).rect_filled(right, 0.0, theme::CANVAS);
        } else {
            ui.painter_at(rect).image(c.texture, right, whole, Color32::WHITE);
        }
        ui.set_clip_rect(right);
        lattice_notes(&c.pair.engine, app.lang, ui, Projection { rect: right, ..view }, labelled);
    }
    ui.set_clip_rect(left);
    mark_model(app, ui, view);
    lattice_notes(&app.engine, app.lang, ui, view, labelled);
    let gizmo_has_pointer = gizmo::show(app, ui, &response, view) || crate::panels::stations::mark(app, ui, &response, view);
    ui.set_clip_rect(rect);
    move_camera(app, ui, &response, rect);
    if response.clicked()
        && !gizmo_has_pointer
        && let Some(at) = response.interact_pointer_pos()
    {
        let other = app.compare.as_ref().filter(|_| at.x > left.right());
        let (eye, dir) = if other.is_some() { Projection { rect: right, ..view }.ray(at) } else { view.ray(at) };
        let hit = nearest_hit(other.map_or(&app.engine, |c| &c.pair.engine), (eye, dir));
        let in_b = other.is_some();
        if std::mem::take(&mut app.aiming) {
            let aim = hit.map_or_else(|| point_in_the_air(app, eye, dir), |(t, _)| eye + dir * t);
            app.follow_drop(aim);
            app.plot = crate::app::Plot::Way;
        } else if in_b {
            if hit.is_some() {
                app.show_message(Message::new(
                    "B saklanan tasarımdır, düzenlenmez. Düzenlemek için Yer değiştir'e basın.",
                    "B is the kept design and cannot be edited. Press Swap to edit it.",
                ));
            }
        } else {
            app.select(hit.map(|(_, object)| object));
        }
    }
    if !app.panels.hidden {
        tool_bar(app, ui, rect);
        layer_bar(app, ui, rect);
    }
    if compared {
        name_designs(app, ui, [left, right]);
    }
    if app.panels.overlay && !app.panels.hidden {
        axis_triad(app, ui, rect);
        rotor_notes(app, ui, rect, view);
        legends(app, ui, rect, left);
        hint(app, ui, rect);
    }
    if app.welcome && !app.panels.hidden {
        welcome(app.lang, ui, rect);
    }
}

/// Two pictures with a thin line between them.
fn halves(rect: Rect) -> [Rect; 2] {
    const LINE: f32 = 2.0;
    let width = ((rect.width() - LINE) * 0.5).floor().max(1.0);
    let size = vec2(width, rect.height());
    [Rect::from_min_size(rect.min, size), Rect::from_min_size(pos2(rect.right() - width, rect.top()), size)]
}

/// Which side is which, and what one can do with the two.
fn name_designs(app: &mut Studio, ui: &mut Ui, sides: [Rect; 2]) {
    let Some(c) = &app.compare else { return };
    let l = app.lang;
    let texts = compare::descriptions(app.scene(), c.pair.design(), l);
    let names = [l.t("A, düzenlenen", "A, edited"), l.t("B, saklanan", "B, kept")];
    let waiting = !c.running;
    // Below the bars at the top, which reach over both pictures.
    let top = if app.panels.hidden { 12.0 } else { 58.0 };
    for (i, side) in sides.into_iter().enumerate() {
        let place = Rect::from_min_size(side.min + vec2(12.0, top), vec2(side.width() - 24.0, 60.0));
        ui.scope_builder(UiBuilder::new().id_salt(("design", i)).max_rect(place), |ui| {
            Frame::new().fill(OVERLAY_FILL).corner_radius(5.0).inner_margin(Margin::symmetric(8, 4)).show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 3.0;
                ui.horizontal(|ui| {
                    ui.label(RichText::new(names[i]).size(13.0).strong().color([theme::ACCENT, theme::DESIGN_B][i]));
                    ui.add(Label::new(RichText::new(&texts[i]).size(12.0).color(theme::MUTED)).truncate());
                });
                if i == 1 && !app.panels.hidden {
                    ui.horizontal(|ui| design_buttons(app, ui));
                }
            });
        });
    }
    if waiting {
        let text = l.t("B hazırlanıyor…", "Preparing B…");
        ui.painter().text(sides[1].center_bottom() - vec2(0.0, 40.0), Align2::CENTER_CENTER, text, FontId::proportional(14.0), theme::TEXT);
    }
}

fn design_buttons(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.spacing_mut().item_spacing.x = 4.0;
    let swap = l.t("A ile B yer değiştirir: şimdiki B düzenlenir, A saklanır.", "A and B change places: B can then be edited, and A is kept.");
    if theme::button(ui, l.t("Yer değiştir", "Swap")).on_hover_text(swap).clicked() {
        app.swap_designs();
    }
    let update = l.t("A'nın şimdiki hâli B olarak saklanır, önceki B gider.", "Keeps A as it is now as B, in place of the old one.");
    if theme::button(ui, l.t("B'yi güncelle", "Update B")).on_hover_text(update).clicked() {
        app.update_beside();
    }
    let end = l.t("A kalır, B gider. Ctrl+Z geri getirir. B dosyaya kaydedilmez.", "A stays, B goes. Ctrl+Z brings it back. B is not saved to the file.");
    if theme::button(ui, l.t("Bitir", "End")).on_hover_text(end).clicked() {
        app.compare_with(None);
    }
}

/// On the very first start, until the first click or key.
fn welcome(l: Lang, ui: &Ui, rect: Rect) {
    let lines = [
        l.t("Sürükleyerek çevresinde dönün, tekerlekle yaklaşın.", "Drag to look around, scroll to come closer."),
        l.t("Yukarı ve aşağı ok hücum açısını değiştirir.", "The up and down arrows change the angle of attack."),
        l.t("Kendi modelinizi pencereye bırakın; sayılar için A tuşu.", "Drop your own model on the window; press A for numbers."),
    ];
    let painter = ui.painter();
    let font = FontId::proportional(16.0);
    let lines = lines.map(|t| painter.layout_no_wrap(t.into(), font.clone(), theme::TEXT));
    let width = lines.iter().map(|g| g.size().x).fold(0.0, f32::max);
    const STEP: f32 = 28.0;
    let back = Align2::CENTER_BOTTOM.anchor_size(rect.center_bottom() - vec2(0.0, 84.0), vec2(width, 3.0 * STEP));
    painter.rect_filled(back.expand2(vec2(22.0, 12.0)), 6.0, OVERLAY_FILL);
    for (i, galley) in lines.into_iter().enumerate() {
        let at = pos2(back.center().x - 0.5 * galley.size().x, back.top() + STEP * i as f32 + 4.0);
        painter.galley(at, galley, theme::TEXT);
    }
}

fn mark_model(app: &Studio, ui: &Ui, view: Projection) {
    if let Some(p) = view.to_screen(app.engine.pivot) {
        theme::mark(ui, "model", Rect::from_center_size(p, Vec2::ZERO));
    }
}

fn move_camera(app: &mut Studio, ui: &Ui, response: &Response, rect: Rect) {
    let camera = &mut app.engine.camera;
    let delta = response.drag_delta();
    if response.dragged_by(PointerButton::Primary) && app.gizmo_drag.is_none() && app.station_drag.is_none() {
        camera.orbit(-delta.x * ORBIT_SPEED, delta.y * ORBIT_SPEED);
    }
    if response.dragged_by(PointerButton::Secondary) || response.dragged_by(PointerButton::Middle) {
        camera.pan(Point::new(delta.x, delta.y), rect.height());
    }
    if response.hovered() {
        let scroll = ui.input(|i| i.smooth_scroll_delta().y);
        camera.dist = (camera.dist * (-scroll * ZOOM_SPEED).exp()).clamp(0.05, 500.0);
    }
}

// ---- picking ----

/// Where a ray crosses the plane through the middle of the model that it meets most squarely.
fn point_in_the_air(app: &Studio, eye: Vec3, dir: Vec3) -> Vec3 {
    let to = app.engine.pivot - eye;
    let axis = dir.abs().max_position();
    eye + dir * (to[axis] / dir[axis]).max(0.0)
}

/// Nearest visible object hit by a ray, and how far along the ray.
fn nearest_hit(engine: &Engine, (eye, dir): (Vec3, Vec3)) -> Option<(f32, usize)> {
    let mut nearest: Option<(f32, usize)> = None;
    for ((part, world), visible) in engine.parts.iter().zip(&engine.world).zip(&engine.visible) {
        if !visible {
            continue;
        }
        // The ray parameter is the same in the part's frame, so hits of different parts compare.
        let to_part = world.inverse();
        let (o, d) = (to_part.transform_point3(eye), to_part.transform_vector3(dir));
        for triangle in &part.mesh.tri {
            if let Some(t) = ray_triangle(o, d, part.mesh.corners(triangle))
                && nearest.is_none_or(|(best, _)| t < best)
            {
                nearest = Some((t, part.object));
            }
        }
    }
    nearest
}

/// Moeller-Trumbore, both sides.
fn ray_triangle(origin: Vec3, dir: Vec3, [a, b, c]: [Vec3; 3]) -> Option<f32> {
    let (e1, e2) = (b - a, c - a);
    let p = dir.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-12 {
        return None;
    }
    let s = origin - a;
    let u = s.dot(p) / det;
    let q = s.cross(e1);
    let v = dir.dot(q) / det;
    let t = e2.dot(q) / det;
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0 && t > 0.0).then_some(t)
}

// ---- controls over the picture ----

fn floating_bar(ui: &mut Ui, name: &str, anchor: Align2, rect: Rect, content: impl FnOnce(&mut Ui)) {
    let inner = rect.shrink(12.0);
    let layout =
        if anchor.x() == Align::RIGHT { Layout::right_to_left(Align::Min) } else { Layout::left_to_right(Align::Min) };
    let bar = Rect::from_min_size(inner.min, vec2(inner.width(), 32.0));
    ui.scope_builder(UiBuilder::new().id_salt(name).max_rect(bar).layout(layout), |ui| {
        Frame::new().fill(OVERLAY_FILL).corner_radius(5.0).inner_margin(Margin::same(3)).show(ui, |ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            ui.horizontal(content);
        });
    });
}

fn tool_bar(app: &mut Studio, ui: &mut Ui, rect: Rect) {
    let l = app.lang;
    floating_bar(ui, "tools", Align2::LEFT_TOP, rect, |ui| {
        for (tool, text, key) in [
            (Tool::Select, l.t("Seç", "Select"), "Esc"),
            (Tool::Move, l.t("Taşı", "Move"), "W"),
            (Tool::Rotate, l.t("Döndür", "Rotate"), "E"),
            (Tool::Scale, l.t("Ölçekle", "Scale"), "R"),
        ] {
            if theme::toggle(ui, app.tool == tool, text).on_hover_text(key).clicked() {
                app.tool = tool;
            }
        }
    });
}

fn layer_bar(app: &mut Studio, ui: &mut Ui, rect: Rect) {
    let l = app.lang;
    let view = &mut app.engine.view;
    let mut hidden: &[&str] = &[];
    let mut layers = [
        (&mut view.dye.on, l.t("Boya", "Dye"), "D"),
        (&mut view.smoke.on, l.t("Duman çizgileri", "Smoke lines"), "B"),
        (&mut view.streamlines.on, l.t("Akım çizgileri", "Streamlines"), "S"),
        (&mut view.air_grid.on, l.t("Hava ızgarası", "Air grid"), "H"),
        (&mut view.drops.on, l.t("Yağmur", "Rain"), "P"),
        (&mut view.vortices.on, l.t("Duman", "Smoke"), "Q"),
        (&mut view.slices.z.on, l.t("Kesit", "Slice"), "V"),
    ];
    // In a small window the less common ones stay in the Layers tab, so that this bar does not
    // cover the tools on the left.
    let font = TextStyle::Button.resolve(ui.style());
    let width = |text: &str| ui.painter().layout_no_wrap(text.into(), font.clone(), Color32::WHITE).size().x + 20.0;
    let room = rect.width() - TOOLS_WIDTH;
    for n in 0..=LESS_COMMON.len() {
        hidden = &LESS_COMMON[..n];
        if layers.iter().filter(|(_, _, key)| !hidden.contains(key)).map(|(_, text, _)| width(text)).sum::<f32>() <= room {
            break;
        }
    }
    floating_bar(ui, "layers", Align2::RIGHT_TOP, rect, |ui| {
        for (on, text, key) in layers.iter_mut().filter(|(_, _, key)| !hidden.contains(key)) {
            if theme::toggle(ui, **on, text).on_hover_text(*key).clicked() {
                **on ^= true;
            }
        }
    });
}

/// Keys of the layers that leave the bar first when it gets narrow.
const LESS_COMMON: [&str; 5] = ["B", "S", "D", "P", "H"];
/// The bar with select, move, rotate and scale, and the gaps around both bars.
const TOOLS_WIDTH: f32 = 262.0;

/// How a rotor acts on the flow, and its thrust at the arrow.
fn rotor_notes(app: &Studio, ui: &Ui, rect: Rect, view: Projection) {
    let (e, l) = (&app.engine, app.lang);
    if e.rotors.good().next().is_none() {
        return;
    }
    let painter = ui.painter();
    let small = FontId::proportional(12.0);
    let lines = crate::rotor::flow_notes(l, &e.pace, e.wind, e.is_hovering());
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
                let text = l.digits(format!("{} {}", l.t("İtki", "Thrust"), crate::panels::rotor::newtons(thrust)));
                let galley = painter.layout_no_wrap(text, small.clone(), theme::TEXT);
                let place = Align2::LEFT_CENTER.anchor_size(p + vec2(10.0, -10.0), galley.size());
                painter.rect_filled(place.expand2(vec2(5.0, 2.0)), 4.0, OVERLAY_FILL);
                painter.galley(place.min, galley, theme::TEXT);
            }
        }
    }
}

fn axis_triad(app: &Studio, ui: &Ui, rect: Rect) {
    let camera = app.engine.camera;
    let center = rect.left_bottom() + vec2(42.0, -42.0);
    for (i, axis) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
        let direction = vec2(camera.right().dot(axis), -camera.up().dot(axis));
        let color = theme::AXES[i].gamma_multiply(0.85);
        ui.painter().line_segment([center, center + direction * 22.0], Stroke::new(1.5, color));
        let font = FontId::monospace(11.0);
        ui.painter().text(center + direction * 31.0, Align2::CENTER_CENTER, ["x", "y", "z"][i], font, color);
    }
}

/// The name of a field over the measuring speed, which is not that of the wind near hover.
fn legend_name(app: &Studio, field: Field) -> String {
    let name = field_name(app.lang, field);
    if app.engine.pace.wind() < 0.999 { name.replace("/ U", "/ V₀").replace("/U", "/V₀") } else { name.into() }
}

pub fn field_name(l: Lang, field: Field) -> &'static str {
    match field {
        Field::Speed => l.t("Hız / U", "Speed / U"),
        Field::Cp => l.t("Basınç katsayısı, Cp", "Pressure coefficient, Cp"),
        Field::Vorticity => l.t("Girdaplılık, |ω| c/U", "Vorticity, |ω| c/U"),
        Field::StreamVorticity => l.t("Akış yönünde girdaplılık", "Streamwise vorticity"),
        Field::SpanVorticity => l.t("Açıklık yönünde girdaplılık", "Spanwise vorticity"),
        Field::Helicity => l.t("Helisellik (−1..1)", "Helicity (−1..1)"),
        Field::Q => l.t("Q ölçütü, Q (c/U)²", "Q-criterion, Q (c/U)²"),
    }
}

/// What the less common quantities mean.
pub fn field_help(l: Lang, field: Field) -> Option<&'static str> {
    match field {
        Field::Helicity => Some(l.t(
            "Hava ilerlerken kendi yolu çevresinde ne kadar dönüyor: 1 sağ vida, −1 sol vida, 0 vida gibi dönmüyor. Hız ile girdaplılık arasındaki açının kosinüsüdür. Hız tünele göre alınır; model havada uçuyor gibi, havaya göre alınsaydı değer başka çıkardı. Girdaplılığın 1 U/c'den az olduğu yerde yön rastgeledir, orada gösterilmez.",
            "How much the air turns about its own way as it moves on: 1 a right-handed screw, −1 a left-handed one, 0 no screw. It is the cosine between velocity and vorticity. The velocity is that in the tunnel; taken relative to the undisturbed air, as around a model in flight, it would be different. Where the vorticity is below 1 U/c its direction is random, and nothing is shown.",
        )),
        Field::Q => Some(l.t(
            "Artı (kırmızı): dönme baskın, girdap çekirdeği. Eksi (mavi): hava dönmeden eziliyor veya kayıyor. Düz kayma tabakasında sıfıra yakındır; girdaplılık ise orada da büyüktür. Renk sınırı Girdap sınırı ile değişir.",
            "Above zero (red): rotation wins, the core of a vortex. Below zero (blue): the air is strained without turning. Near zero in a plain shear layer, where the vorticity is large all the same. The range follows Vorticity range.",
        )),
        _ => None,
    }
}

/// One colour scale for every quantity that is painted somewhere.
fn legends(app: &Studio, ui: &Ui, rect: Rect, left: Rect) {
    let (view, l) = (&app.engine.view, app.lang);
    let mut fields: Vec<Field> = vec![];
    let slices = [view.slices.x, view.slices.y, view.slices.z];
    let body = match view.body.color {
        _ if app.engine.lattice.notes.all_glass => None,
        BodyColor::Neutral | BodyColor::Friction | BodyColor::Catch => None,
        BodyColor::Cp => Some(Field::Cp),
        BodyColor::Speed => Some(Field::Speed),
    };
    for field in slices.iter().filter(|s| s.on).map(|s| s.field).chain(body) {
        if !fields.contains(&field) {
            fields.push(field);
        }
    }
    let mut corner = rect.right_bottom() - vec2(16.0, 14.0);
    for field in fields {
        let vorticity = view.slices.vorticity_range;
        let color = |v| field_color(view.palette, field, v, vorticity);
        color_scale(ui, corner, &legend_name(app, field), field_range(field, vorticity), color);
        corner.y -= 54.0;
    }
    let notes = &app.engine.lattice.notes;
    if let Some(end) = notes.load_range {
        let color = |v: f32| field_color(view.palette, Field::Cp, v * 1.5 / end, 1.0);
        color_scale(ui, corner, l.t("Yük: üst − alt yüzey Cp", "Load: upper − lower Cp"), [-end, end], color);
        corner.y -= 54.0;
    }
    if view.body.color == BodyColor::Catch && view.drops.on && app.engine.render.allow_catch && !notes.all_glass {
        color_scale(ui, corner, l.t("Birikme, β", "Catch, β"), [0.0, 1.0], |v| catch_color(view.palette, v));
        corner.y -= 54.0;
    }
    // The colours below zero mark friction against the wind.
    let shear = app.engine.sim.as_ref().filter(|s| s.params().shear && view.body.color == BodyColor::Friction && !notes.all_glass);
    let simulated = shear.map(|s| (l.t("Sürtünme Cf, simülasyon", "Friction Cf, simulation"), friction_range(s.effective_re())));
    let analysed = notes.friction_range.map(|end| (l.t("Sürtünme Cf, hızlı hesap", "Friction Cf, fast analysis"), end));
    for (name, end) in simulated.into_iter().chain(analysed) {
        let color = |v: f32| friction_color(view.palette, v, end);
        color_scale(ui, corner, name, [-end, end], color);
        corner.y -= 54.0;
    }
    // The scales are the same for two designs, the largest values are not.
    match &app.compare {
        Some(c) => {
            lattice_key(notes, l, ui, pos2(left.right() - 16.0, corner.y));
            lattice_key(&c.pair.engine.lattice.notes, l, ui, corner);
        }
        None => lattice_key(notes, l, ui, corner),
    }
}

/// Names and largest values of the curves on the wing, and whether they can be believed.
fn lattice_key(notes: &Notes, l: Lang, ui: &Ui, bottom_right: Pos2) {
    let mut rows: Vec<(Option<Color32>, String, String)> = vec![];
    let mut line = |color, name: &str, value: String| rows.push((Some(color), name.into(), l.digits(value)));
    if let Some([lift, induced, profile]) = notes.span_peaks {
        line(theme::LATTICE_LIFT, l.t("Kaldırma, cl·c / ort. veter", "Lift, cl·c / mean chord"), format!("{lift:.2}"));
        line(theme::LATTICE_INDUCED, l.t("İndüklenen sürükleme", "Induced drag"), format!("{induced:.4}"));
        line(theme::LATTICE_PROFILE, l.t("Profil sürüklemesi", "Profile drag"), format!("{profile:.4}"));
    }
    if let Some(angle) = notes.downwash {
        line(theme::LATTICE_DOWNWASH, l.t("Aşağı akım açısı", "Downwash angle"), format!("{angle:.1}°"));
    }
    if notes.transition {
        line(theme::LATTICE_TRANSITION, l.t("Geçiş: üst düz, alt kesik", "Transition: full above"), String::new());
    }
    let shown = !rows.is_empty() || notes.load_range.is_some() || notes.forces.is_some() || !notes.points.is_empty();
    if !shown {
        return;
    }
    let peaks = notes.span_peaks.is_some() || notes.downwash.is_some();
    let warning = match notes.trust {
        Trust::Good if notes.tilted => l.t("Eğik veya kaymış kanat: yaklaşık", "Tilted or shifted wing: approximate"),
        Trust::Good => "",
        Trust::Late => l.t("Yeniden hesaplanıyor…", "Calculating again…"),
        Trust::Moving => l.t("Hareketli model: duran hâlin değerleri", "Moving model: values at rest"),
        Trust::Stalled => l.t("Kopma açısının üstünde: geçerli değil", "Beyond stall: not valid"),
    };
    const WIDTH: f32 = 230.0;
    const ROW: f32 = 18.0;
    let title = 20.0;
    let height = title + rows.len() as f32 * ROW + if warning.is_empty() { 0.0 } else { ROW };
    let back = Rect::from_min_max(bottom_right - vec2(WIDTH, height), bottom_right).expand2(vec2(10.0, 6.0));
    let painter = ui.painter();
    painter.rect_filled(back, 5.0, OVERLAY_FILL);
    let (left, right) = (back.left() + 10.0, back.right() - 10.0);
    let mut y = back.top() + 6.0 + ROW * 0.5;
    let small = FontId::proportional(12.0);
    painter.text(pos2(left, y), Align2::LEFT_CENTER, format!("{}, Re {}", l.t("Hızlı hesap", "Fast analysis"), l.short_re(notes.re)), small.clone(), theme::TEXT);
    if peaks {
        painter.text(pos2(right, y), Align2::RIGHT_CENTER, l.t("en çok", "largest"), small.clone(), theme::MUTED);
    }
    y += title;
    for (color, name, value) in rows {
        if let Some(color) = color {
            painter.line_segment([pos2(left, y), pos2(left + 14.0, y)], Stroke::new(2.0, color));
        }
        painter.text(pos2(left + 22.0, y), Align2::LEFT_CENTER, name, small.clone(), theme::MUTED);
        painter.text(pos2(right, y), Align2::RIGHT_CENTER, value, FontId::monospace(11.0), theme::TEXT);
        y += ROW;
    }
    if !warning.is_empty() {
        painter.text(pos2(left, y), Align2::LEFT_CENTER, warning, small, theme::WARNING);
    }
}

/// Coefficients at the tips of the force arrows, and the balance points of the airplane.
fn lattice_notes(engine: &Engine, l: Lang, ui: &Ui, view: Projection, labelled: bool) {
    let notes = &engine.lattice.notes;
    let painter = ui.painter();
    let small = FontId::proportional(12.0);
    let write = |at: Pos2, align: Align2, text: String, color: Color32| {
        let galley = painter.layout_no_wrap(l.digits(text), small.clone(), color);
        let place = align.anchor_size(at, galley.size());
        painter.rect_filled(place.expand2(vec2(5.0, 2.0)), 4.0, OVERLAY_FILL);
        painter.galley(place.min, galley, color);
    };
    let strength = if notes.trust == Trust::Good { 1.0 } else { 0.6 };
    if let Some([lift, drag]) = notes.forces.filter(|_| labelled) {
        if let Some(p) = view.to_screen(lift.0) {
            let color = theme::LATTICE_LIFT.gamma_multiply(strength);
            write(p + vec2(10.0, 0.0), Align2::LEFT_CENTER, format!("CL {:.3}", lift.1), color);
        }
        if let Some(p) = view.to_screen(drag.0) {
            let color = theme::LATTICE_INDUCED.gamma_multiply(strength);
            let note = l.t("ok", "arrow");
            write(p + vec2(10.0, 0.0), Align2::LEFT_CENTER, format!("CD {:.4}  ({note} ×{DRAG_STRETCH})", drag.1), color);
        }
    }
    let mut points: Vec<(Balance, Pos2)> =
        notes.points.iter().filter_map(|(kind, at)| Some((*kind, view.to_screen(*at)?))).collect();
    points.sort_by(|a, b| a.1.x.total_cmp(&b.1.x));
    let lowest = points.iter().map(|p| p.1.y).fold(0.0, f32::max);
    for (i, (kind, at)) in points.iter().enumerate() {
        let color = theme::TEXT.gamma_multiply(strength);
        let line = Stroke::new(1.5, color);
        let dark = Color32::from_rgb(12, 16, 21);
        if labelled {
            // The points lie close together: their names hang below each other on thin lines.
            let name = match kind {
                Balance::Pressure => l.t("Basınç merkezi", "Centre of pressure"),
                Balance::Neutral => l.t("Nötr nokta", "Neutral point"),
                Balance::Gravity => l.t("Ağırlık merkezi", "Centre of gravity"),
            };
            let text = pos2(points[points.len() - 1].1.x + 34.0, lowest + 40.0 + 21.0 * (points.len() - i) as f32);
            let knee = pos2(at.x, text.y);
            painter.add(Shape::line(vec![*at, knee, text - vec2(6.0, 0.0)], Stroke::new(1.0, color.gamma_multiply(0.45))));
            write(text, Align2::LEFT_CENTER, name.into(), color);
        }
        match kind {
            Balance::Pressure => {
                painter.circle(*at, 5.0, dark, line);
                painter.circle_filled(*at, 1.8, color);
            }
            Balance::Neutral => {
                let corners = [vec2(0.0, -6.5), vec2(6.5, 0.0), vec2(0.0, 6.5), vec2(-6.5, 0.0)].map(|d| *at + d);
                painter.add(Shape::convex_polygon(corners.to_vec(), dark, line));
            }
            Balance::Gravity => {
                painter.circle_filled(*at, 6.5, dark);
                for start in [0.0f32, 180.0] {
                    let mut wedge = vec![*at];
                    wedge.extend((0..=8).map(|k| *at + Vec2::angled((start + k as f32 * 11.25).to_radians()) * 6.0));
                    painter.add(Shape::convex_polygon(wedge, color, Stroke::NONE));
                }
                painter.circle_stroke(*at, 6.5, line);
            }
        }
    }
}

fn color_scale(ui: &Ui, bottom_right: Pos2, name: &str, [low, high]: [f32; 2], color: impl Fn(f32) -> [u8; 3]) {
    const SIZE: Vec2 = vec2(190.0, 7.0);
    const SAMPLES: usize = 48;
    let painter = ui.painter();
    let bar = Rect::from_min_size(bottom_right - vec2(SIZE.x, 22.0), SIZE);
    let back = Rect::from_min_max(bar.min - vec2(10.0, 24.0), bottom_right + vec2(10.0, 6.0));
    painter.rect_filled(back, 5.0, OVERLAY_FILL);
    for i in 0..SAMPLES {
        let t = (i as f32 + 0.5) / SAMPLES as f32;
        let [r, g, b] = color(low + (high - low) * t);
        let left = bar.left() + SIZE.x * i as f32 / SAMPLES as f32;
        let cell = Rect::from_min_size(pos2(left, bar.top()), vec2(SIZE.x / SAMPLES as f32 + 0.5, SIZE.y));
        painter.rect_filled(cell, 0.0, Color32::from_rgb(r, g, b));
    }
    let small = FontId::proportional(12.0);
    painter.text(bar.left_top() - vec2(0.0, 5.0), Align2::LEFT_BOTTOM, name, small, theme::TEXT);
    for (x, align, value) in [
        (bar.left(), Align2::LEFT_TOP, low),
        (bar.center().x, Align2::CENTER_TOP, (low + high) * 0.5),
        (bar.right(), Align2::RIGHT_TOP, high),
    ] {
        let place = pos2(x, bar.bottom() + 3.0);
        painter.text(place, align, theme::digits(ui.ctx(), format!("{value}")), FontId::monospace(11.0), theme::MUTED);
    }
}

/// One line at the bottom when something needs explaining.
fn hint(app: &Studio, ui: &Ui, rect: Rect) {
    let l = app.lang;
    let text = if app.engine.sim.is_none() && app.engine.is_building() {
        l.t("Tünel hazırlanıyor…", "Preparing the tunnel…")
    } else if app.engine.sim.is_none() {
        l.t("Tünel yok. Tünel sekmesinden hücre sayısı seçin.", "No tunnel. Choose the cells in the Tunnel tab.")
    } else if app.aiming {
        l.t(
            "Modelin bir yerine veya havaya tıklayın: parçacık rüzgârla oraya doğru bırakılır.",
            "Click on the model or in the air: the particle is released upwind and flies towards that point.",
        )
    } else if !app.engine.rotors_ready() && app.engine.rotors.reports.is_empty() {
        l.t("Pervane hesaplanıyor…", "Calculating the propeller…")
    } else if let Some(problem) = &app.engine.rotor_problem {
        problem.text(l)
    } else if app.engine.is_rain_off() {
        l.t("Askıda yağmur gösterilmez: damlaları taşıyacak rüzgâr yok.", "Rain is not shown near hover: there is no wind to carry it.")
    } else if app.engine.wall_limited {
        l.t(
            "Hareket çözücünün izin verdiğinden hızlı, duvar hızı sınırlandı. Canlandırmayı yavaşlatın.",
            "The motion is faster than the solver allows, so the wall speed is limited. Slow the animation down.",
        )
    } else {
        return;
    };
    let painter = ui.painter();
    let galley = painter.layout_no_wrap(text.into(), FontId::proportional(13.0), theme::WARNING);
    let place = Align2::CENTER_BOTTOM.anchor_size(rect.center_bottom() - vec2(0.0, 18.0), galley.size());
    painter.rect_filled(place.expand2(vec2(10.0, 5.0)), 5.0, OVERLAY_FILL);
    painter.galley(place.min, galley, theme::WARNING);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn picking_works_in_scaled_frames_and_from_both_sides() {
        let triangle = [Vec3::ZERO, Vec3::X, Vec3::Y];
        let above = Vec3::new(0.2, 0.2, 2.0);
        assert_eq!(ray_triangle(above, -Vec3::Z * 0.5, triangle), Some(4.0));
        assert_eq!(ray_triangle(-above, Vec3::Z, triangle), None);
        assert!(ray_triangle(Vec3::new(0.2, 0.2, -1.0), Vec3::Z, triangle).is_some());
        assert!(ray_triangle(above, Vec3::Z, triangle).is_none());
    }
}
