//! Flow conditions, grid resolution and speed.

use super::grouped;
use crate::{
    actions::{Edit, SPEED_RANGE},
    app::Studio,
    builder::CELL_CHOICES,
    i18n::Lang,
    metrics::{MAX_STEPS, MIN_STEPS},
    theme::{self, PLAIN, Unit},
};
use eframe::egui::*;
use k3d_geom::scene::{DRAG_CRISIS, SurfaceFlow};
use k3d_sim::Solver;

pub fn show(app: &mut Studio, ui: &mut Ui) {
    flow_conditions(app, ui);
    ui.separator();
    let before = app.engine.tunnel;
    let refit = grid(app, ui);
    ui.separator();
    ground(app, ui);
    if refit || released_after_change(app, ui, app.engine.tunnel != before) {
        app.change_tunnel();
    }
    ui.separator();
    pace(app, ui);
}

/// True once after a change, when the mouse button is up: a slider would otherwise restart the
/// flow at every step of a drag.
fn released_after_change(app: &Studio, ui: &Ui, changed: bool) -> bool {
    let id = Id::unique("tunnel settings changed");
    let waiting = changed || ui.data(|d| d.get_temp(id).unwrap_or(false));
    let released = waiting && !app.engine.editing;
    ui.data_mut(|d| d.insert_temp(id, waiting && !released));
    released
}

fn flow_conditions(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    theme::caption(ui, l.t("Akış koşulları", "Flow conditions"));
    let unit = Unit { suffix: "", decimals: 0, logarithmic: true };
    let help = l.t(
        "Yalnız akış simülasyonunun Reynolds sayısı. Hızlı hesap gerçek uçağın veter ve hızından kendi sayısını bulur (Ölçümler, Gerçek boyut ve hız).",
        "Reynolds number of the flow simulation only. The fast analysis gets its own from the chord and speed of the real aircraft (Measurements, Real size and speed).",
    );
    let row = ui.scope(|ui| theme::slider(ui, "Reynolds", &mut app.engine.re, 50.0..=1.0e7, unit));
    row.response.on_hover_text(help);
    let mut changed = row.inner;
    let speed_name = l.t("Giriş hızı", "Inlet speed");
    let speed_unit = Unit { suffix: "", decimals: 3, logarithmic: false };
    changed |= theme::slider(ui, speed_name, &mut app.engine.speed, SPEED_RANGE, speed_unit);
    let turbulence = l.t("Türbülans", "Turbulence");
    let help = l.t(
        "Gelen havanın hız dalgalanması. Sakin bir rüzgâr tünelinde %0,1-1, açık havada %5 ve üstüdür. 0 seçilirse akış düşük açılarda tamamen durulabilir.",
        "Velocity fluctuation of the oncoming air. A quiet wind tunnel has 0.1-1%, open air 5% and more. At 0 the flow can become completely steady at low angles.",
    );
    let response = ui.scope(|ui| theme::slider(ui, turbulence, &mut app.engine.turbulence, 0.0..=10.0, theme::PERCENT));
    changed |= response.inner;
    response.response.on_hover_text(help);
    if changed {
        app.flow_conditions_changed();
    }
    theme::note(
        ui,
        l.t(
            "Giriş hızı adım başına hücre cinsindendir. Yüksek değer akışı hızlandırır, doğruluğu azaltır.",
            "The inlet speed is in cells per step. A high value makes the flow faster and less accurate.",
        ),
    );
    if app.engine.pace.inlet < 0.999 * app.engine.speed {
        theme::note(ui, &l.digits(match l {
            Lang::Turkish => format!("Pervanenin izi rüzgârdan çok hızlı: ızgara taşısın diye giriş hızı {:.3} oldu.", app.engine.pace.inlet),
            Lang::English => format!("The slipstream is much faster than the wind: the inlet speed is {:.3}, so that the grid can carry it.", app.engine.pace.inlet),
        }));
    }
    if app.engine.re_limited() {
        let text = format!(
            "{} {}",
            l.t("Izgaranın desteklediği en yüksek Re:", "Highest Re this grid supports:"),
            grouped(app.engine.effective_re())
        );
        ui.label(RichText::new(text).size(12.0).color(theme::WARNING));
    }
    surface_flow(app, ui);
}

/// The boundary layer on the model. Saved with the scene, because it goes with the shape.
fn surface_flow(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let help = l.t(
        "Yüzeye yapışık ince hava tabakasının türü. Türbülanslı tabaka yüzeyi geç bırakır; kanat, otomobil ve pürüzlü cisimler için uygundur. Laminer tabaka erken kopar ve geniş bir iz bırakır; pürüzsüz küre ve silindir için uygundur, kanatta kullanmayın.",
        "The kind of thin air layer on the surface. A turbulent one stays attached longer: right for wings, cars and rough bodies. A laminar one leaves early and makes a wide wake: right for smooth spheres and cylinders, not for wings.",
    );
    let chosen = app.scene().surface;
    let row = ui.scope(|ui| {
        theme::caption(ui, l.t("Yüzey akışı", "Surface flow"));
        ui.horizontal(|ui| {
            for (option, name) in [
                (SurfaceFlow::Auto, l.t("Otomatik", "Automatic")),
                (SurfaceFlow::Turbulent, l.t("Türbülanslı", "Turbulent")),
                (SurfaceFlow::Laminar, l.t("Laminer", "Laminar")),
            ] {
                if theme::toggle(ui, chosen == option, name).clicked() && chosen != option {
                    app.edit(Edit::Cosmetic, |s| s.surface = option);
                }
            }
        });
    });
    row.response.on_hover_text(help);
    if app.engine.laminar_too_large() {
        let text = l.t(
            "Laminer tabaka için ekran kartı belleği yetmiyor, türbülanslı hesaplanıyor. Daha az hücre seçin.",
            "Not enough GPU memory for a laminar layer, so it is turbulent. Choose fewer cells.",
        );
        ui.label(RichText::new(text).size(12.0).color(theme::WARNING));
    } else if chosen == SurfaceFlow::Auto {
        let limit = grouped(DRAG_CRISIS);
        let text = if app.engine.laminar {
            format!("{} {limit}{}", l.t("Seçilen: laminer. Pürüzsüz yuvarlak cisim, Re <", "Chosen: laminar. Smooth round body, Re <"), ".")
        } else {
            l.t("Seçilen: türbülanslı.", "Chosen: turbulent.").to_string()
        };
        theme::note(ui, &text);
    }
}

/// Returns whether the user asked to fit the tunnel again.
fn grid(app: &mut Studio, ui: &mut Ui) -> bool {
    let l = app.lang;
    theme::caption(ui, l.t("Çözünürlük, milyon hücre", "Resolution, million cells"));
    ui.horizontal(|ui| {
        for million in CELL_CHOICES {
            ui.add_enabled_ui(app.engine.tunnel.affords(million), |ui| {
                let on = app.engine.tunnel.million_cells == million;
                if theme::toggle(ui, on, &million.to_string()).clicked() {
                    app.engine.tunnel.million_cells = million;
                    // The size for two flows is no choice for one.
                    if app.compare.is_none() {
                        app.chosen_cells = Some(million);
                    }
                }
            });
        }
    });
    theme::note(
        ui,
        l.t(
            "Havanın ızgarasını inceltir: daha küçük girdaplar hesaplanır, akış da modelin şeklini daha iyi görür. Çizilen model değişmez.",
            "Refines the grid of the air: smaller eddies are computed and the flow sees the shape of the model better. The drawn model stays the same.",
        ),
    );
    if app.compare.is_some() {
        theme::note(
            ui,
            l.t(
                "Karşılaştırmada iki akış da bu kadar hücre alır. Bitince eski çözünürlük geri gelir.",
                "While comparing, each of the two flows has this many cells. The old resolution returns afterwards.",
            ),
        );
    } else if app.chosen_cells.is_none() {
        theme::note(ui, l.t("Çözünürlük ekran kartına göre seçildi.", "The resolution was chosen to suit the graphics card."));
    }
    if let Some(sim) = &app.engine.sim {
        let [x, y, z] = sim.domain().n;
        theme::row(ui, l.t("Izgara", "Grid"), format!("{x} × {y} × {z}"));
        let name = if app.engine.reference.is_some_and(|r| r.is_wing) { l.t("Hücre/veter", "Cells/chord") } else { l.t("Hücre/boy", "Cells/length") };
        theme::row(ui, name, format!("{:.0}", app.engine.cells_per_chord()));
        let layer = if app.engine.laminar { sim.domain().cells() * Solver::LAMINAR_BYTES } else { 0 };
        let megabytes = (Solver::memory_bytes(sim.domain(), app.engine.tunnel.compact) + layer) / 1_000_000;
        theme::row(ui, l.t("Ekran kartı belleği", "GPU memory"), format!("{megabytes} MB"));
    }
    let margin = l.t("Çevre payı", "Free space");
    let help = l.t(
        "Büyük pay duvar etkisini azaltır, çözünürlüğü düşürür. Seçmezseniz kanatlı sahnede 1, yalnız rotor olanda 1,3, ötekilerde 2 olur.",
        "More space means less wall effect and coarser cells. Unless you choose, it is 1 for scenes with a wing, 1.3 for a rotor and 2 for all others.",
    );
    let mut chosen = app.engine.tunnel.margin_for(app.scene());
    let row = ui.scope(|ui| theme::slider(ui, margin, &mut chosen, 0.6..=2.5, PLAIN));
    if row.inner {
        app.engine.tunnel.margin = Some(chosen);
    }
    row.response.on_hover_text(help);
    ui.checkbox(&mut app.engine.tunnel.symmetry, l.t("Simetrikse yarısını hesapla", "Simulate half when symmetric"));
    if app.scene().main_rotor().is_some() {
        theme::note(ui, l.t("Pervanenin izi bir yana döner, yarısı ötekinin aynası değildir: tünelin tamamı hesaplanır.", "The slipstream turns one way, so one half does not mirror the other: the whole tunnel is simulated."));
    }
    theme::button(ui, l.t("Tüneli modele sığdır", "Fit the tunnel to the model")).clicked()
}

fn ground(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    theme::caption(ui, l.t("Zemin", "Ground"));
    let mut on = app.scene().ground;
    if theme::checkbox(ui, &mut on, l.t("Hareketli zemin", "Moving belt")).changed() {
        app.edit(Edit::Pose, |s| s.ground = on);
    }
    if on {
        let name = l.t("Yerden yükseklik", "Ground clearance");
        theme::slider(ui, name, &mut app.engine.tunnel.clearance, 0.0..=3.0, PLAIN);
    }
}

fn pace(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    theme::caption(ui, l.t("Hesap hızı", "Pace"));
    ui.checkbox(&mut app.playback.auto_steps, l.t("Adım sayısını otomatik seç", "Choose the steps automatically"));
    if app.playback.auto_steps {
        theme::row(ui, l.t("Kare başına adım", "Steps per frame"), app.engine.controller.steps.to_string());
    } else {
        let mut steps = app.playback.fixed_steps as f32;
        let range = MIN_STEPS as f32..=MAX_STEPS as f32;
        let unit = Unit { decimals: 0, ..PLAIN };
        if theme::slider(ui, l.t("Kare başına adım", "Steps per frame"), &mut steps, range, unit) {
            app.playback.fixed_steps = steps.round() as u32;
        }
    }
    let step_time = app.engine.controller.step_ms().map_or("–".into(), |ms| format!("{ms:.2} ms"));
    theme::row(ui, l.t("Çözücü adımı", "Solver step"), step_time);
    let name = l.t("Canlandırma", "Animation");
    let help = l.t(
        "Bir canlandırma saniyesinde akışın kaç veter ilerlediği. Büyük değer hareketi akışa göre yavaşlatır.",
        "How many chords the flow travels in one second of animation. A larger value slows the motion down relative to the flow.",
    );
    ui.scope(|ui| theme::slider(ui, name, &mut app.engine.anim_rate, 0.3..=10.0, PLAIN)).response.on_hover_text(help);
}
