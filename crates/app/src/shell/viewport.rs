//! The picture: camera control, picking, and what is drawn over it.

use crate::{
    areas, panels,
    shell::{
        app::{Plot, Studio},
        gizmo::{self, Projection},
        theme,
    },
};
use k3d_core::{
    analysis::compare,
    flow::picking,
    text::{Lang, Message},
};
use eframe::egui::*;
use glam::{Vec2 as Point, Vec3};
use k3d_render::{BodyColor, Field, catch_color, field_color, field_range, friction_color, friction_range};

const ORBIT_SPEED: f32 = 0.008;
const ZOOM_SPEED: f32 = 0.002;
/// Behind words on the picture.
pub const OVERLAY_FILL: Color32 = Color32::from_rgba_premultiplied(18, 23, 29, 214);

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
        areas::marks(&c.pair.engine, app.lang, ui, Projection { rect: right, ..view }, labelled);
    }
    ui.set_clip_rect(left);
    mark_model(app, ui, view);
    areas::marks(&app.engine, app.lang, ui, view, labelled);
    let gizmo_has_pointer = app.engine.is_live() && (gizmo::show(app, ui, &response, view) || areas::handles(app, ui, &response, view));
    ui.set_clip_rect(rect);
    move_camera(app, ui, &response, rect);
    if response.clicked()
        && !gizmo_has_pointer
        && let Some(at) = response.interact_pointer_pos()
    {
        let other = app.compare.as_ref().filter(|_| at.x > left.right());
        let (eye, dir) = if other.is_some() { Projection { rect: right, ..view }.ray(at) } else { view.ray(at) };
        let hit = picking::nearest_hit(other.map_or(&app.engine, |c| &c.pair.engine), (eye, dir));
        let in_b = other.is_some();
        if std::mem::take(&mut app.aiming) {
            let aim = hit.map_or_else(|| picking::point_in_the_air(&app.engine, eye, dir), |(t, _)| eye + dir * t);
            app.follow_drop(aim);
            app.plot = Plot::Way;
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
        if !panels::tape::state_line(app, ui, rect) {
            state_line(app, ui, rect);
        }
        if app.engine.is_live() {
            bar(app, ui, rect);
            panels::tape::ask(app, ui, rect);
        } else {
            panels::tape::bar(app, ui, rect);
        }
    }
    if compared {
        name_designs(app, ui, [left, right]);
    }
    if app.panels.overlay && !app.panels.hidden {
        if app.engine.is_live() {
            // The bar of a recording reaches that far.
            axis_triad(app, ui, rect);
        }
        areas::flow_notes(app, ui, rect.with_max_y(rect.bottom() - if app.engine.is_live() { BAR } else { panels::tape::BAR }), view);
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
    // Below the line on the state of the flow.
    let top = if app.panels.hidden { 12.0 } else { 34.0 };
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
    let back = Align2::CENTER_BOTTOM.anchor_size(rect.center_bottom() - vec2(0.0, 110.0), vec2(width, 3.0 * STEP));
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
    let turns = app.gizmo_drag.is_none() && app.station_drag.is_none();
    steer(&mut app.engine.camera, ui, response, rect, turns);
}

/// The mouse moves a camera. `turns`: also with the first button.
pub fn steer(camera: &mut k3d_render::Camera, ui: &Ui, response: &Response, rect: Rect, turns: bool) {
    let delta = response.drag_delta();
    if response.dragged_by(PointerButton::Primary) && turns {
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

// ---- controls over the picture ----

/// Height that the bar at the bottom takes with the gap below it.
const BAR: f32 = 58.0;

/// Where it stands.
pub fn bar_area(rect: Rect) -> Area {
    let place = rect.center_bottom() - vec2(0.0, 14.0);
    Area::new(Id::unique("bar")).order(Order::Background).pivot(Align2::CENTER_BOTTOM).fixed_pos(place).constrain(false)
}

/// Pause and the common layers, with all others in a menu.
fn bar(app: &mut Studio, ui: &mut Ui, rect: Rect) {
    let l = app.lang;
    let frame = Frame::new().fill(OVERLAY_FILL).stroke(Stroke::new(1.0, theme::RULE)).corner_radius(8.0).inner_margin(Margin::same(6));
    bar_area(rect).show(ui.ctx(), |ui| {
        frame.show(ui, |ui| {
            ui.style_mut().wrap_mode = Some(TextWrapMode::Extend);
            ui.spacing_mut().item_spacing.x = 4.0;
            ui.spacing_mut().button_padding = vec2(9.0, 4.0);
            ui.horizontal(|ui| {
                let running = app.playback.running;
                let label = if running { l.t("Duraklat", "Pause") } else { l.t("Sürdür", "Resume") };
                if theme::toggle(ui, !running, label).on_hover_text(l.t("Akışı durdurur ya da sürdürür (Space)", "Stops the flow or lets it go on (Space)")).clicked() {
                    app.playback.running ^= true;
                }
                if theme::toggle(ui, false, l.t("Baştan", "Restart")).on_hover_text(l.t("Akışı baştan başlatır (.)", "Begins the flow anew (.)")).clicked() {
                    app.engine.reset();
                }
                panels::tape::button(app, ui);
                ui.separator();
                let view = &mut app.engine.view;
                let all = [
                    (&mut view.vortices.on, l.t("Duman", "Smoke"), "Q"),
                    (&mut view.streamlines.on, l.t("Akım çizgileri", "Streamlines"), "S"),
                    (&mut view.slices.z.on, l.t("Kesit", "Slice"), "V"),
                    (&mut view.drops.on, l.t("Yağmur", "Rain"), "P"),
                    (&mut view.air_grid.on, l.t("Hava ızgarası", "Air grid"), "H"),
                    (&mut view.smoke.on, l.t("Duman çizgileri", "Smoke lines"), "B"),
                    (&mut view.dye.on, l.t("Yüzey boyası", "Surface dye"), "D"),
                ];
                let mut others = vec![];
                for (i, (on, text, key)) in all.into_iter().enumerate() {
                    // One that is switched on in the menu stays at hand until it is off; the dye is on from the beginning.
                    if (i < COMMON || *on && key != "D") && theme::toggle(ui, *on, text).on_hover_text(key).clicked() {
                        *on ^= true;
                    }
                    if i >= COMMON {
                        others.push((on, text, key));
                    }
                }
                theme::menu(ui, l.t("Hepsi", "All"), "layers menu", |ui| {
                    ui.set_min_width(170.0);
                    for (on, text, key) in others {
                        ui.horizontal(|ui| {
                            theme::checkbox(ui, on, text);
                            ui.with_layout(Layout::right_to_left(Align::Center), |ui| ui.label(RichText::new(key).color(theme::MUTED)));
                        });
                    }
                    theme::note(ui, l.t("Ayarları solda, Görünüm altında", "Settings on the left, under View"));
                });
            });
        });
    });
}

/// So many layers have a place of their own in the bar.
const COMMON: usize = 3;

/// What the flow is doing, where that is not plain, and what the numbers are worth.
fn state_line(app: &Studio, ui: &Ui, rect: Rect) {
    let l = app.lang;
    let (text, color) = if app.software {
        (l.t("Ekran kartı yok, işlemciyle çok yavaş", "No graphics card, very slow"), theme::WARNING)
    } else if app.is_importing() {
        (l.t("Dosya okunuyor…", "Reading the file…"), theme::ACCENT)
    } else if app.engine.is_building() {
        (l.t("Geometri hazırlanıyor…", "Building geometry…"), theme::ACCENT)
    } else {
        (l.t("Sonuçlar nitel, doğrulanmış CFD değildir", "Results are qualitative, not validated CFD"), theme::MUTED)
    };
    ui.painter().text(rect.left_top() + vec2(14.0, 11.0), Align2::LEFT_TOP, text, FontId::proportional(12.0), color);
}

fn axis_triad(app: &Studio, ui: &Ui, rect: Rect) {
    let camera = app.engine.camera;
    // Above the bar where that reaches so far to the left.
    let center = rect.left_bottom() + vec2(42.0, if rect.width() < 760.0 { -42.0 - BAR } else { -42.0 });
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
    // The lower right corner of the first, below which the others follow.
    // With two designs below the name of B and its buttons.
    let mut corner = rect.right_top() + vec2(-22.0, if app.compare.is_some() { 154.0 } else { 58.0 });
    for field in fields {
        let vorticity = view.slices.vorticity_range;
        let color = |v| field_color(view.palette, field, v, vorticity);
        color_scale(ui, corner, &legend_name(app, field), field_range(field, vorticity), color);
        corner.y += 58.0;
    }
    let notes = &app.engine.lattice.notes;
    if let Some(end) = notes.load_range {
        let color = |v: f32| field_color(view.palette, Field::Cp, v * 1.5 / end, 1.0);
        color_scale(ui, corner, l.t("Yük: üst − alt yüzey Cp", "Load: upper − lower Cp"), [-end, end], color);
        corner.y += 58.0;
    }
    if view.body.color == BodyColor::Catch && view.drops.on && app.engine.render.allow_catch && !notes.all_glass {
        color_scale(ui, corner, l.t("Birikme, β", "Catch, β"), [0.0, 1.0], |v| catch_color(view.palette, v));
        corner.y += 58.0;
    }
    // The colours below zero mark friction against the wind.
    let shear = app.engine.sim.as_ref().filter(|s| s.params().shear && view.body.color == BodyColor::Friction && !notes.all_glass);
    let simulated = shear.map(|s| (l.t("Sürtünme Cf, simülasyon", "Friction Cf, simulation"), friction_range(s.effective_re())));
    let analysed = notes.friction_range.map(|end| (l.t("Sürtünme Cf, hızlı hesap", "Friction Cf, fast analysis"), end));
    for (name, end) in simulated.into_iter().chain(analysed) {
        let color = |v: f32| friction_color(view.palette, v, end);
        color_scale(ui, corner, name, [-end, end], color);
        corner.y += 58.0;
    }
    corner.y -= 48.0;
    // The scales are the same for two designs, the largest values are not.
    match &app.compare {
        Some(c) => {
            areas::legend(&app.engine, l, ui, pos2(left.right() - 22.0, corner.y));
            areas::legend(&c.pair.engine, l, ui, corner);
        }
        None => areas::legend(&app.engine, l, ui, corner),
    }
}

pub const SYMBOL_BACK: Color32 = Color32::from_rgb(12, 16, 21);

/// Where the air acts on the model.
pub fn pressure_symbol(painter: &Painter, at: Pos2, color: Color32) {
    painter.circle(at, 5.0, SYMBOL_BACK, Stroke::new(1.5, color));
    painter.circle_filled(at, 1.8, color);
}

/// Its centre of gravity.
pub fn gravity_symbol(painter: &Painter, at: Pos2, color: Color32) {
    painter.circle_filled(at, 6.5, SYMBOL_BACK);
    for start in [0.0f32, 180.0] {
        let mut wedge = vec![at];
        wedge.extend((0..=8).map(|k| at + Vec2::angled((start + k as f32 * 11.25).to_radians()) * 6.0));
        painter.add(Shape::convex_polygon(wedge, color, Stroke::NONE));
    }
    painter.circle_stroke(at, 6.5, Stroke::new(1.5, color));
}

/// Words on the picture that stay readable on any ground.
pub fn label(painter: &Painter, at: Pos2, align: Align2, text: String, color: Color32) {
    let galley = painter.layout_no_wrap(text, FontId::proportional(12.0), color);
    let place = align.anchor_size(at, galley.size());
    painter.rect_filled(place.expand2(vec2(5.0, 2.0)), 4.0, OVERLAY_FILL);
    painter.galley(place.min, galley, color);
}

pub fn color_scale(ui: &Ui, bottom_right: Pos2, name: &str, [low, high]: [f32; 2], color: impl Fn(f32) -> [u8; 3]) {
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

/// One line above the bar when something needs explaining.
fn hint(app: &Studio, ui: &Ui, rect: Rect) {
    let l = app.lang;
    let text = if app.engine.sim.is_none() && app.engine.is_building() {
        l.t("Tünel hazırlanıyor…", "Preparing the tunnel…")
    } else if app.engine.sim.is_none() {
        l.t("Tünel yok. Tünel başlığından hücre sayısı seçin.", "No tunnel. Choose the cells under Tunnel.")
    } else if app.aiming {
        l.t(
            "Modelin bir yerine veya havaya tıklayın: parçacık rüzgârla oraya doğru bırakılır.",
            "Click on the model or in the air: the particle is released upwind and flies towards that point.",
        )
    } else if let Some(text) = areas::hint(app) {
        text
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
    let place = Align2::CENTER_BOTTOM.anchor_size(rect.center_bottom() - vec2(0.0, BAR + 12.0), galley.size());
    painter.rect_filled(place.expand2(vec2(10.0, 5.0)), 5.0, OVERLAY_FILL);
    painter.galley(place.min, galley, theme::WARNING);
}
