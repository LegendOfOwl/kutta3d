//! What to draw: smoke, streamlines, vortices, slices, surface colours.

use crate::{
    areas,
    shell::{
        app::{Plot, Studio},
        theme::{self, LOG, PLAIN},
        viewport::{field_help, field_name},
    },
};
use k3d_core::text::Lang;
use eframe::egui::*;
use k3d_render::{BodyColor, DropKind, DyeColor, Field, Palette, Sheets, Slice, SmokeTint, ViewSettings, VortexMode};

const FIELDS: [Field; 7] =
    [Field::Speed, Field::Cp, Field::Vorticity, Field::StreamVorticity, Field::SpanVorticity, Field::Helicity, Field::Q];

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let live = app.engine.is_live();
    let has_cloud = app.engine.recorded_cloud();
    if !live {
        theme::note(ui, if has_cloud {
            l.t("Kayıtta duman, duman çizgileri ve yüzey basıncı vardır; öteki katmanlar canlı akışta görünür.", "A recording holds smoke, smoke lines and surface pressure; the other layers show in the live flow.")
        } else {
            l.t("Bu kayıtta duman çizgileri ve yüzey basıncı vardır; öteki katmanlar canlı akışta görünür.", "This recording holds smoke lines and surface pressure; the other layers show in the live flow.")
        });
    }
    let tunnel = app.engine.sim.as_ref().map(|s| k3d_render::world_box(s.domain()));
    let view = &mut app.engine.view;
    palette(view, ui, l);
    ui.separator();
    ui.add_enabled_ui(live || has_cloud, |ui| vortices(view, ui, l, live));
    dye(view, ui, l);
    smoke(view, ui, l);
    streamlines(view, ui, l);
    air_grid(view, ui, l, tunnel);
    drops(app, ui);
    let view = &mut app.engine.view;
    rake(view, ui, l, tunnel);
    ui.separator();
    slices(view, ui, l, tunnel);
    ui.separator();
    surface(view, ui, l);
    if app.engine.shear_too_large() {
        theme::note(ui, l.t("Yüzey sürtünmesi için ekran kartı belleği yetmiyor. Daha az hücre seçin.", "Not enough graphics memory for the skin friction. Choose fewer cells."));
    }
    if app.engine.catch_too_large() {
        theme::note(ui, l.t("Birikme için ekran kartı belleği yetmiyor. Daha az hücre seçin.", "Not enough graphics memory for the catch. Choose fewer cells."));
    }
    let view = &mut app.engine.view;
    ui.separator();
    areas::layer_switches(&mut view.lattice, ui, l);
    ui.separator();
    surroundings(view, ui, l);
    ui.separator();
    super::camera::show(app, ui);
}

/// One choice for everything that is painted.
fn palette(view: &mut ViewSettings, ui: &mut Ui, l: Lang) {
    theme::caption(ui, l.t("Renkler", "Colours"));
    let options = [
        (Palette::Classic, l.t("Standart", "Standard")),
        (Palette::RedBlue, l.t("Kırmızı-mavi", "Red-blue")),
        (Palette::Uniform, l.t("Eşit adımlı", "Even steps")),
    ];
    let help = l.t(
        "Yüzey, kesit düzlemi, akım çizgisi, duman, boya ve panel yüklerinin renkleri. Eşit adımlı palet göze düzgün artar ve renk körlüğünde de ayırt edilir.",
        "Colours of the surface, slice planes, streamlines, smoke, dye and panel loads. The one with even steps rises evenly for the eye and also works for colour-blind people.",
    );
    ui.scope(|ui| choices(ui, &mut view.palette, &options)).response.on_hover_text(help);
}

/// A layer switch with its settings folded below.
fn layer(ui: &mut Ui, id: &str, name: &str, on: &mut bool, settings: impl FnOnce(&mut Ui)) {
    // The smoke is what one adjusts most.
    let open = id == "vortices";
    // The kind of rain or dust is the first thing one wants to choose, however it was switched on.
    let opens = id == "drops";
    let id = ui.make_persistent_id(id);
    let mut state = collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, open);
    let was_on = ui.data_mut(|d| std::mem::replace(d.get_temp_mut_or(id.with("on"), false), *on));
    if opens && *on && !was_on {
        state.set_open(true);
    }
    state.show_header(ui, |ui| theme::checkbox(ui, on, name)).body(|ui| settings(ui));
}

fn dye(view: &mut ViewSettings, ui: &mut Ui, l: Lang) {
    let d = &mut view.dye;
    layer(ui, "dye", l.t("Yüzey boyası", "Surface dye"), &mut d.on, |ui| {
        theme::slider(ui, l.t("Yoğunluk", "Density"), &mut d.strength, 0.0..=2.0, PLAIN);
        let mut thousands = d.grains as f32 / 1000.0;
        let unit = theme::Unit { suffix: " k", decimals: 0, logarithmic: true };
        if theme::slider(ui, l.t("Tanecik", "Grains"), &mut thousands, 50.0..=3000.0, unit) {
            d.grains = (thousands * 1000.0) as u32;
        }
        theme::slider(ui, l.t("İz uzunluğu", "Trail length"), &mut d.length, 0.1..=1.5, PLAIN);
        choices(
            ui,
            &mut d.color,
            &[
                (DyeColor::Swirl, l.t("Dönme", "Swirl")),
                (DyeColor::Speed, l.t("Hız", "Speed")),
                (DyeColor::Side, l.t("Alt/üst", "Side")),
            ],
        );
        theme::note(
            ui,
            l.t(
                "Modelin yüzeyinden sızan ve akışla taşınan ince boya.",
                "Fine dye that seeps from the model's surface and is carried by the flow.",
            ),
        );
    });
}

fn smoke(view: &mut ViewSettings, ui: &mut Ui, l: Lang) {
    let s = &mut view.smoke;
    layer(ui, "smoke", l.t("Duman çizgileri", "Smoke lines"), &mut s.on, |ui| {
        theme::slider(ui, l.t("Yoğunluk", "Density"), &mut s.strength, 0.0..=2.0, PLAIN);
        let mut thousands = s.particles as f32 / 1000.0;
        let unit = theme::Unit { suffix: " k", decimals: 0, logarithmic: true };
        if theme::slider(ui, l.t("Parçacık", "Particles"), &mut thousands, 10.0..=1000.0, unit) {
            s.particles = (thousands * 1000.0) as u32;
        }
        choices(
            ui,
            &mut s.tint,
            &[
                (SmokeTint::White, l.t("Beyaz", "White")),
                (SmokeTint::Speed, l.t("Hız", "Speed")),
                (SmokeTint::Swirl, l.t("Dönme", "Swirl")),
            ],
        );
        ui.checkbox(&mut s.inlet, l.t("Tüm girişten üfle", "Fill the whole inlet"));
    });
}

fn streamlines(view: &mut ViewSettings, ui: &mut Ui, l: Lang) {
    let s = &mut view.streamlines;
    layer(ui, "streamlines", l.t("Akım çizgileri", "Streamlines"), &mut s.on, |ui| {
        let fine = theme::Unit { suffix: "", decimals: 3, logarithmic: true };
        theme::slider(ui, l.t("Kalınlık", "Thickness"), &mut s.radius, 0.001..=0.05, fine);
        theme::slider(ui, l.t("Hareket izi", "Pulse"), &mut s.pulse, 0.0..=1.0, PLAIN);
    });
}

fn air_grid(view: &mut ViewSettings, ui: &mut Ui, l: Lang, tunnel: Option<(glam::Vec3, glam::Vec3)>) {
    let (lo, hi) = tunnel.unwrap_or((glam::Vec3::splat(-1.0), glam::Vec3::ONE));
    let a = &mut view.air_grid;
    let help = l.t(
        "Havaya çizilmiş kare ızgara. Çizgileri simülasyonun hızı taşır, görüntü için eğilmez. Rüzgârın küçük dalgalanmaları ızgarayı buruşturmasın diye kısa süreli ortalama hız kullanılır. Dikey çizgiler aynı anda bırakılan havadır: kanadın üstünden geçen parça arka kenara daha erken varır.",
        "A square grid drawn in the air. Its lines are carried by the velocity of the simulation, nothing is bent for show. A short running average of it is used, so that small gusts do not crumple the grid. Each upright line is air released at the same moment: the part that passes over the wing reaches the trailing edge earlier.",
    );
    let switch = |ui: &mut Ui| {
        layer(ui, "air grid", l.t("Hava ızgarası", "Air grid"), &mut a.on, |ui| {
            choices(
                ui,
                &mut a.sheets,
                &[
                    (Sheets::Upright, l.t("Dikey", "Upright")),
                    (Sheets::Level, l.t("Yatay", "Level")),
                    (Sheets::Both, l.t("İkisi", "Both")),
                ],
            );
            theme::slider(ui, l.t("Aralık", "Spacing"), &mut a.spacing, 0.08..=0.6, PLAIN);
            if a.sheets != Sheets::Level {
                theme::slider(ui, l.t("Açıklıkta yeri", "Span position"), &mut a.z, lo.z..=hi.z, PLAIN);
            }
            if a.sheets != Sheets::Upright {
                theme::slider(ui, l.t("Yükseklik", "Height"), &mut a.y, lo.y..=hi.y, PLAIN);
            }
        });
    };
    ui.scope(switch).response.on_hover_text(help);
}

/// Particles with weight. How they move follows from the real size and speed in the measurement panel.
fn drops(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let mut d = app.engine.view.drops.clone();
    let help = l.t(
        "Havaya tam uymayan parçacıklar. Hava onları sürükler, yerçekimi aşağı çeker; onlar havayı etkilemez. Modele çarpan orada kalır ve sayılır. Gerçek boyut ve hız, Ölçümler panelindeki değerlerdir.",
        "Particles that do not follow the air exactly. The air drags them and gravity pulls them down; they do not act on the air. What strikes the model ends there and is counted. The real size and speed are those of the measurement panel.",
    );
    let (stokes, motion) = (app.engine.stokes_number(), app.engine.drop_motion());
    let following = app.engine.render.track().is_some();
    let mut follow = false;
    let shown = d.on;
    let switch = |ui: &mut Ui| {
        layer(ui, "drops", l.t("Yağmur ve toz", "Rain and dust"), &mut d.on, |ui| {
            let before = d.kind;
            choices(
                ui,
                &mut d.kind,
                &[
                    (DropKind::Rain, l.t("Yağmur", "Rain")),
                    (DropKind::Cloud, l.t("Bulut", "Cloud")),
                    (DropKind::Sand, l.t("Kum", "Sand")),
                    (DropKind::Snow, l.t("Kar", "Snow")),
                ],
            );
            if d.kind != before {
                d.size = 1.0;
            }
            let (unit, scale) = if d.kind == DropKind::Cloud { (" µm", 1e6) } else { (" mm", 1e3) };
            let typical = d.kind.diameter() * scale;
            let mut size = d.size * typical;
            let units = theme::Unit { suffix: unit, decimals: if typical < 10.0 { 2 } else { 0 }, logarithmic: true };
            if theme::slider(ui, l.t("Çap", "Diameter"), &mut size, 0.25 * typical..=4.0 * typical, units) {
                d.size = size / typical;
            }
            let digits = if stokes < 0.095 { 3 } else if stokes < 9.5 { 2 } else { 0 };
            let meaning = match stokes {
                s if s < 0.02 => l.t("Küçük: hava ile birlikte döner, modele pek değmez.", "Small: it turns with the air and hardly touches the model."),
                s if s < 2.0 => l.t("Orta: keskin dönüşlerde havadan kopar, öne bakan kenarlara çarpar.", "Medium: it leaves the air in sharp turns and strikes the edges that face the wind."),
                _ => l.t("Büyük: havaya uymaz, neredeyse düz uçar.", "Large: it ignores the air and flies almost straight."),
            };
            let text = format!("{} {}. {meaning}", l.t("Stokes sayısı", "Stokes number"), l.digits(format!("{stokes:.digits$}")));
            let detail = format!(
                "{}\n{} {:.0}\n{} {:.2} m/s",
                l.t(
                    "Parçacığın havanın hızını alması için gereken yolun modelin veterine (boyuna) oranı. Gerçek boyut ve hızdan hesaplanır.",
                    "The way a particle needs to take on the speed of the air, over the chord (length) of the model. From the real size and speed.",
                ),
                l.t("Parçacığın Reynolds sayısı:", "Reynolds number of the particle:"),
                motion.re,
                l.t("Durgun havada düşüş hızı:", "Falls in still air at"),
                motion.fall * app.engine.real[1],
            );
            theme::note(ui, &text).on_hover_text(l.digits(detail));
            let name = if app.aiming { l.t("Vazgeç", "Cancel") } else { l.t("Bir parçacığı izle", "Follow a particle") };
            ui.horizontal(|ui| {
                follow = shown && theme::button(ui, name).on_hover_text(l.t(
                    "Sonra resimde bir yere tıklayın. Parçacığın ve onunla bırakılan ağırlıksız havanın yolu çizilir, hız ve basınç grafiği Ölçümler panelinde çıkar.",
                    "Then click somewhere in the picture. The way of the particle and that of weightless air released with it are drawn; speed and pressure along the way appear in the measurement panel.",
                )).clicked();
                if following && !app.aiming && theme::button(ui, l.t("Yolu sil", "Clear path")).clicked() {
                    app.unfollow_drop();
                    if app.plot == Plot::Way {
                        app.plot = Plot::History;
                    }
                }
            });
        });
    };
    ui.scope(switch).response.on_hover_text(help);
    app.engine.view.drops = d;
    app.aiming ^= follow;
}

/// `live`: a recording holds the smoke alone, not what the other two kinds are made from.
fn vortices(view: &mut ViewSettings, ui: &mut Ui, l: Lang, live: bool) {
    let v = &mut view.vortices;
    layer(ui, "vortices", l.t("Duman ve girdaplar", "Smoke and vortices"), &mut v.on, |ui| {
        if live {
            choices(
                ui,
                &mut v.mode,
                &[
                    (VortexMode::Smoke, l.t("Duman", "Smoke")),
                    (VortexMode::Vapour, l.t("Girdap buharı", "Vapour")),
                    (VortexMode::Surface, l.t("Yüzey", "Surface")),
                ],
            );
        }
        theme::slider(ui, l.t("Opaklık", "Opacity"), &mut v.opacity, 0.0..=1.0, PLAIN);
        if v.mode != VortexMode::Surface {
            theme::slider(ui, l.t("Renk", "Colour"), &mut v.tint, 0.0..=1.0, PLAIN);
        }
        if v.mode == VortexMode::Vapour {
            theme::slider(ui, l.t("Alt sınır", "Floor"), &mut v.fog_floor, 0.0..=20.0, PLAIN);
        }
        if v.mode == VortexMode::Surface {
            theme::slider(ui, l.t("Q eşiği", "Q threshold"), &mut v.threshold, 0.1..=200.0, LOG);
            theme::slider(ui, l.t("Zayıf girdaplar", "Weak eddies"), &mut v.weak, 0.0..=1.0, PLAIN);
        }
        theme::note(
            ui,
            l.t("Renk, akış yönündeki dönmenin işaretidir.", "The colour is the sense of rotation about the wind."),
        );
    });
}

/// Start of smoke and streamlines.
fn rake(view: &mut ViewSettings, ui: &mut Ui, l: Lang, tunnel: Option<(glam::Vec3, glam::Vec3)>) {
    let (lo, hi) = tunnel.unwrap_or((glam::Vec3::splat(-1.0), glam::Vec3::ONE));
    let r = &mut view.rake;
    layer(ui, "rake", l.t("Duman tarağı", "Smoke rake"), &mut view.studio.rake, |ui| {
        theme::slider(ui, l.t("Konum x", "Position x"), &mut r.pos.x, lo.x..=hi.x, PLAIN);
        theme::slider(ui, l.t("Konum y", "Position y"), &mut r.pos.y, lo.y..=hi.y, PLAIN);
        theme::slider(ui, l.t("Yükseklik", "Height"), &mut r.height, 0.02..=hi.y - lo.y, PLAIN);
        theme::slider(ui, l.t("Genişlik", "Width"), &mut r.width, 0.02..=hi.z - lo.z, PLAIN);
        let whole = theme::Unit { suffix: "", decimals: 0, logarithmic: false };
        let mut rows = r.rows as f32;
        if theme::slider(ui, l.t("Sıra", "Rows"), &mut rows, 1.0..=24.0, whole) {
            r.rows = rows.round() as u32;
        }
        let mut count = r.count as f32;
        if theme::slider(ui, l.t("Çizgi sayısı", "Filaments"), &mut count, 1.0..=400.0, whole) {
            r.count = count.round() as u32;
        }
    });
}

fn slices(view: &mut ViewSettings, ui: &mut Ui, l: Lang, tunnel: Option<(glam::Vec3, glam::Vec3)>) {
    theme::caption(ui, l.t("Kesit düzlemleri", "Slice planes"));
    let (lo, hi) = tunnel.unwrap_or_default();
    let s = &mut view.slices;
    for (axis, name, slice) in [
        (2, l.t("Yandan (z)", "Side (z)"), &mut s.z),
        (0, l.t("Karşıdan (x)", "Front (x)"), &mut s.x),
        (1, l.t("Üstten (y)", "Top (y)"), &mut s.y),
    ] {
        ui.push_id(axis, |ui| slice_controls(slice, ui, l, name, lo[axis]..=hi[axis]));
    }
    if s.x.on || s.y.on || s.z.on {
        theme::slider(ui, l.t("Eş değer çizgisi", "Contour lines"), &mut s.contours, 0.0..=1.0, PLAIN);
        theme::slider(ui, l.t("Girdap sınırı", "Vorticity range"), &mut s.vorticity_range, 1.0..=50.0, PLAIN);
    }
}

fn slice_controls(slice: &mut Slice, ui: &mut Ui, l: Lang, name: &str, range: std::ops::RangeInclusive<f32>) {
    ui.checkbox(&mut slice.on, name);
    if !slice.on {
        return;
    }
    ui.indent("slice", |ui| {
        let combo = ComboBox::from_id_salt("field").width(ui.available_width());
        let combo = combo.selected_text(field_name(l, slice.field)).show_ui(ui, |ui| {
            for field in FIELDS {
                let item = ui.selectable_value(&mut slice.field, field, field_name(l, field));
                if let Some(help) = field_help(l, field) {
                    item.on_hover_text(help);
                }
            }
        });
        let combo = combo.response;
        if let Some(help) = field_help(l, slice.field) {
            combo.on_hover_text(help);
        }
        theme::slider(ui, l.t("Konum", "Position"), &mut slice.pos, range, PLAIN);
        theme::slider(ui, l.t("Opaklık", "Opacity"), &mut slice.opacity, 0.0..=1.0, PLAIN);
    });
}

fn surface(view: &mut ViewSettings, ui: &mut Ui, l: Lang) {
    theme::caption(ui, l.t("Model yüzeyi", "Model surface"));
    let before = view.body.color;
    choices(
        ui,
        &mut view.body.color,
        &[
            (BodyColor::Neutral, l.t("Kendi rengi", "Own colour")),
            (BodyColor::Cp, l.t("Basınç", "Pressure")),
            (BodyColor::Speed, l.t("Hız", "Speed")),
            (BodyColor::Friction, l.t("Sürtünme", "Friction")),
            (BodyColor::Catch, l.t("Birikme", "Catch")),
        ],
    );
    if view.body.color == BodyColor::Catch {
        // It is the picture of that layer.
        view.drops.on |= before != BodyColor::Catch;
        theme::note(ui, if view.drops.on {
            l.t("Yüzeyin tuttuğu yağmur ve toz: 1, önü boş bir levhaya gelen kadar. Model dururken sayılır.", "Rain and dust that the surface catches: 1 is as much as meets an open plate. Counted while the model rests.")
        } else {
            l.t("Birikme için Yağmur ve toz katmanını açın.", "Switch on Rain and dust to see the catch.")
        });
    }
    ui.checkbox(&mut view.body.friction_lines, l.t("Sürtünme çizgileri", "Friction lines")).on_hover_text(l.t(
        "Yüzeydeki sürtünmenin yönü, tünelde yağ boyasının gösterdiği gibi. Çizgiler ince uçtan kalın uca doğru gider, akışın ayrıldığı yerde toplanır. Mavi: rüzgâra ters akış.",
        "Direction of the friction on the surface, as oil shows it in a tunnel. The lines run from the thin to the thick end and gather where the flow leaves. Blue: flow against the wind.",
    ));
    ui.checkbox(&mut view.arrows.show, l.t("Kuvvet okları", "Force arrows")).on_hover_text(l.t(
        "Cisimlerde simülasyonun kaldırma ve sürüklemesi. Rotorda hızlı hesabın itkisi ve pal boyunca yük; kırmızı yerde akış kopmuştur.",
        "Lift and drag of the bodies from the simulation. For a rotor the thrust and the load along the blades from the fast analysis; red where the flow has separated.",
    ));
}

fn surroundings(view: &mut ViewSettings, ui: &mut Ui, l: Lang) {
    theme::caption(ui, l.t("Ortam", "Surroundings"));
    ui.horizontal(|ui| {
        ui.checkbox(&mut view.studio.grid, l.t("Izgara", "Grid"));
        ui.checkbox(&mut view.studio.tunnel, l.t("Tünel sınırları", "Tunnel outline"));
    });
    theme::slider(ui, l.t("Pozlama", "Exposure"), &mut view.post.exposure, 0.3..=3.0, PLAIN);
    theme::slider(ui, l.t("Parlama", "Glow"), &mut view.post.bloom, 0.0..=1.0, PLAIN);
}

/// A row of exclusive choices.
fn choices<T: PartialEq + Copy>(ui: &mut Ui, value: &mut T, options: &[(T, &str)]) {
    ui.horizontal_wrapped(|ui| {
        for (option, name) in options {
            if theme::toggle(ui, *value == *option, name).clicked() {
                *value = *option;
            }
        }
    });
}
