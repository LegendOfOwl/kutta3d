//! What to draw: smoke, streamlines, vortices, slices, surface colours.

use crate::{
    app::Studio,
    i18n::Lang,
    theme::{self, LOG, PLAIN},
    viewport::field_name,
};
use eframe::egui::*;
use k3d_render::{BodyColor, DyeColor, Field, Palette, Sheets, Slice, SmokeTint, ViewSettings, VortexMode};

const FIELDS: [Field; 5] = [Field::Speed, Field::Cp, Field::Vorticity, Field::StreamVorticity, Field::SpanVorticity];

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let tunnel = app.engine.sim.as_ref().map(|s| k3d_render::world_box(s.domain()));
    let view = &mut app.engine.view;
    palette(view, ui, l);
    ui.separator();
    vortices(view, ui, l);
    dye(view, ui, l);
    smoke(view, ui, l);
    streamlines(view, ui, l);
    air_grid(view, ui, l, tunnel);
    rake(view, ui, l, tunnel);
    ui.separator();
    slices(view, ui, l, tunnel);
    ui.separator();
    surface(view, ui, l);
    if app.engine.shear_too_large() {
        theme::note(ui, l.t("Yüzey sürtünmesi için ekran kartı belleği yetmiyor. Daha az hücre seçin.", "Not enough graphics memory for the skin friction. Choose fewer cells."));
    }
    let view = &mut app.engine.view;
    ui.separator();
    super::analysis::lattice_switches(&mut view.lattice, ui, l);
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
    let id = ui.make_persistent_id(id);
    collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, open)
        .show_header(ui, |ui| ui.checkbox(on, name))
        .body(|ui| settings(ui));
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

fn vortices(view: &mut ViewSettings, ui: &mut Ui, l: Lang) {
    let v = &mut view.vortices;
    layer(ui, "vortices", l.t("Duman ve girdaplar", "Smoke and vortices"), &mut v.on, |ui| {
        choices(
            ui,
            &mut v.mode,
            &[
                (VortexMode::Smoke, l.t("Duman", "Smoke")),
                (VortexMode::Vapour, l.t("Girdap buharı", "Vapour")),
                (VortexMode::Surface, l.t("Yüzey", "Surface")),
            ],
        );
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
        combo.selected_text(field_name(l, slice.field)).show_ui(ui, |ui| {
            for field in FIELDS {
                ui.selectable_value(&mut slice.field, field, field_name(l, field));
            }
        });
        theme::slider(ui, l.t("Konum", "Position"), &mut slice.pos, range, PLAIN);
        theme::slider(ui, l.t("Opaklık", "Opacity"), &mut slice.opacity, 0.0..=1.0, PLAIN);
    });
}

fn surface(view: &mut ViewSettings, ui: &mut Ui, l: Lang) {
    theme::caption(ui, l.t("Model yüzeyi", "Model surface"));
    choices(
        ui,
        &mut view.body.color,
        &[
            (BodyColor::Neutral, l.t("Kendi rengi", "Own colour")),
            (BodyColor::Cp, l.t("Basınç", "Pressure")),
            (BodyColor::Speed, l.t("Hız", "Speed")),
            (BodyColor::Friction, l.t("Sürtünme", "Friction")),
        ],
    );
    ui.checkbox(&mut view.body.friction_lines, l.t("Sürtünme çizgileri", "Friction lines")).on_hover_text(l.t(
        "Yüzeydeki sürtünmenin yönü, tünelde yağ boyasının gösterdiği gibi. Çizgiler ince uçtan kalın uca doğru gider, akışın ayrıldığı yerde toplanır. Mavi: rüzgâra ters akış.",
        "Direction of the friction on the surface, as oil shows it in a tunnel. The lines run from the thin to the thick end and gather where the flow leaves. Blue: flow against the wind.",
    ));
    ui.checkbox(&mut view.arrows.show, l.t("Kaldırma ve sürükleme okları", "Lift and drag arrows"));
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
