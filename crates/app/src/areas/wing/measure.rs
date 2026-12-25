//! What only wings have in the measurement panel: the words on their drag, the shares of the drag of the fast
//! analysis, centre of pressure, flow state, and the load along the span.

use crate::{
    panels::{measure::Shares, plot},
    shell::{
        app::{Plot, Studio},
        plots::{Chart, Series},
        theme::{self, SERIES},
    },
};
use k3d_core::{
    analysis::readout::Standing,
    flow::{engine::Engine, metrics::FlowState, pair, span},
    text::Lang,
};
use eframe::egui::*;
use k3d_aero::wing::Coefficients;

/// Both directions were measured against known cases; see the README.
pub fn drag_help(app: &Studio) -> &'static str {
    let l = app.lang;
    if app.readout.fast {
        l.t(
            "Hızlı hesap: panel yöntemi, sınır tabaka ve girdap ağı. Tutunmuş akışta kanat sürüklemesi için güvenilirdir. Simülasyonun sürüklemesi kanatlarda yaklaşık 2-3 kat yüksek çıkar (indüklenen kısım dışında), değer olarak kullanmayın. Ayrıntılar: Analiz (A).",
            "Fast analysis: panel method, boundary layers and vortex lattice. Reliable for the drag of wings in attached flow. The simulated drag of wings comes out about 2-3 times too high (not counting induced drag), do not use it as a value. Details: Analysis (A).",
        )
    } else {
        l.t(
            "Bu çözünürlükte kanat sürüklemesi gerçeğinden yüksek çıkar (indüklenen sürükleme dışındaki kısım yaklaşık 2-3 kat) ve açıdan açıya sıçrayabilir. Değer olarak kullanmayın; açılar arasında karşılaştırmak için Polar tara daha düzgün sonuç verir.",
            "At this resolution wing drag comes out too high (about 2-3 times, not counting induced drag) and can jump from one angle to the next. Do not use it as a value; to compare angles, Sweep polar gives a smoother result.",
        )
    }
}

/// What the fast analysis leaves out, where that keeps it from being the large number.
pub fn standing_note(app: &Studio) -> Option<&'static str> {
    let l = app.lang;
    Some(match app.readout.standing {
        Standing::Bodies => l.t("Hızlı hesap kanatları ve düzgün gövdeleri sayar; bu sahnede saymadığı bir cisim var.", "The fast analysis counts wings and streamlined bodies; something in this scene is left out."),
        Standing::Stalled => l.t("Kopma açısının üstünde: hızlı hesap geçerli değil.", "Beyond stall: the fast analysis is not valid."),
        Standing::Tilted => l.t("Eğik veya kaymış kanat: hızlı hesap yaklaşık.", "Tilted or shifted wing: the fast analysis is approximate."),
        Standing::Ground => l.t("Hızlı hesap zemin etkisini saymaz.", "The fast analysis leaves out the ground."),
        Standing::Washed => l.t("Hızlı hesap pervanenin izini saymaz: kanadın izdeki kısmı için simülasyona bakın.", "The fast analysis of the wing leaves out the slipstream: for the part in it look at the simulation."),
        Standing::Absent | Standing::Moving | Standing::Good => return None,
    })
}

/// Of the drag of the fast analysis, where that is the large number.
pub fn drag_shares(app: &Studio) -> Option<Shares> {
    let report = app.analysis.report.as_ref().filter(|_| app.readout.fast)?;
    Some(shares_of(&report.now.as_ref()?.coef, app.lang))
}

fn shares_of(c: &Coefficients, l: Lang) -> Shares {
    let mut shares = vec![
        (l.t("Sürtünme", "Friction"), (c.cdv - c.cdp) as f32, theme::LATTICE_PROFILE),
        (l.t("Biçim", "Form"), c.cdp as f32, theme::MUTED),
        (l.t("İndüklenen", "Induced"), c.cdi as f32, theme::LATTICE_INDUCED),
    ];
    if c.cdb > 0.0 {
        shares.push((l.t("Gövde", "Bodies"), c.cdb as f32, theme::BODY));
    }
    shares
}

/// Rows below the moment.
pub fn rows(app: &Studio, ui: &mut Ui) {
    let (l, m) = (app.lang, app.engine.metrics.mean);
    let Some(r) = app.engine.reference else { return };
    theme::row(ui, l.t("Basınç merkezi", "Centre of pressure"), pressure_center(m.x, m.z, l))
        .on_hover_text(l.t("Ortalama veterin hücum kenarından", "From the leading edge of the mean chord"));
    theme::row(ui, l.t("Açıklık oranı", "Aspect ratio"), format!("{:.1}", r.aspect));
}

pub fn flow_state(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let (state, color) = match app.engine.metrics.flow {
        FlowState::Stalled => (l.t("Perdövites", "Stalled"), theme::WARNING),
        FlowState::Separating => (l.t("Kopma başlıyor", "Separating"), theme::TEXT),
        FlowState::Attached => (l.t("Tutunmuş", "Attached"), theme::TEXT),
    };
    let row = ui.horizontal(|ui| {
        ui.label(l.t("Akış durumu", "Flow state"));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| ui.label(RichText::new(state).color(color)));
    });
    row.response.on_hover_text(l.t("Nitel gösterge", "A qualitative indication"));
}

/// Position from the leading edge in percent of the mean chord. With little lift the quotient is
/// only noise, and far outside the chord it means nothing.
fn pressure_center(cl: f32, cm: f32, l: Lang) -> String {
    let percent = (0.25 - cm / cl) * 100.0;
    if cl.abs() < 0.05 || !(-50.0..=150.0).contains(&percent) {
        return "–".into();
    }
    // Adding zero turns -0 into 0.
    l.percent(percent.round() + 0.0, 0)
}

/// The plots that only wings have. The first is of the simulation and stands for any body that has no plots of its own.
pub fn plots(l: Lang) -> [(Plot, &'static str); 2] {
    [(Plot::DragPolar, "CL–CD"), (Plot::Span, l.t("Dağılım", "Span load"))]
}

/// Lift over the angle from the fast analysis, and where the simulation is now.
pub fn lift_chart(app: &Studio) -> Option<(&'static str, Chart<'static>)> {
    let l = app.lang;
    let report = app.analysis.report.as_ref()?;
    let points: Vec<[f32; 2]> = report.attached().map(|p| [p.flight.alpha as f32, p.coef.cl as f32]).collect();
    if points.len() < 2 {
        return None;
    }
    let mut series = vec![Series { name: l.t("hızlı hesap", "fast analysis"), points, dots: false, color: SERIES[0] }];
    let m = &app.engine.metrics;
    let mut simulated: Vec<[f32; 2]> = m.polar.iter().map(|(a, p)| [*a as f32, p.cl]).collect();
    if m.settled() {
        simulated.push([app.engine.alpha, m.mean.x]);
    }
    if !simulated.is_empty() {
        series.push(Series { name: l.t("simülasyon", "simulation"), points: simulated, dots: true, color: SERIES[2] });
    }
    let chart = Chart { x_label: l.t("Hücum açısı, °", "Angle of attack, °"), x_short: "α", series, ..Default::default() };
    Some((l.t("Kaldırma, açıya göre", "Lift over angle"), chart))
}

/// Lift along the span next to an ellipse with the same total.
fn span_series(engine: &Engine, l: Lang) -> Vec<Series<'static>> {
    let (points, ellipse) = span::curves(engine);
    let mut series = vec![];
    if let Some(ellipse) = ellipse {
        series.push(Series { name: l.t("Elips", "Ellipse"), points: ellipse, dots: false, color: theme::MUTED });
    }
    series.insert(0, Series { name: l.t("Kaldırma", "Lift"), points, dots: false, color: SERIES[0] });
    series
}

pub fn span_chart(app: &Studio) -> Chart<'_> {
    let l = app.lang;
    let mut series = span_series(&app.engine, l);
    if let Some(b) = app.engine_b().filter(|b| pair::same_reference(&app.engine, b)) {
        series.insert(0, plot::pale("B", span_series(b, l).swap_remove(0).points, false, theme::DESIGN_B));
    }
    Chart {
        x_label: l.t("Birim açıklıkta kaldırma, z boyunca, simülasyon", "Lift per unit span along z, simulation"),
        x_short: "z",
        series,
        empty: l.t("Ölçüm bekleniyor", "Waiting for data"),
        from_zero: true,
        clip_spikes: false,
        ..Default::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn center_of_pressure_only_where_it_means_something() {
        assert_eq!(pressure_center(0.5, -0.03, Lang::Turkish), "%31");
        assert_eq!(pressure_center(0.5, -0.03, Lang::English), "31%");
        assert_eq!(pressure_center(0.5, 0.15, Lang::Turkish), "−%5");
        assert_eq!(pressure_center(0.5, 0.1255, Lang::Turkish), "%0");
        for (cl, cm) in [(0.0, 0.0), (0.04, -0.01), (-0.04, 0.0), (0.1, -0.2), (0.1, 0.2), (f32::NAN, 0.0)] {
            assert_eq!(pressure_center(cl, cm, Lang::Turkish), "–", "{cl} {cm}");
        }
    }

    #[test]
    fn the_shares_add_up_to_the_drag() {
        let s = shares_of(&Coefficients { cdi: 0.010, cdv: 0.008, cdp: 0.002, cd: 0.018, ..Default::default() }, Lang::English);
        assert_eq!(s.iter().map(|s| s.0).collect::<Vec<_>>(), ["Friction", "Form", "Induced"]);
        assert!((s.iter().map(|s| s.1).sum::<f32>() - 0.018).abs() < 1e-6 && (s[0].1 - 0.006).abs() < 1e-6);
        let s = shares_of(&Coefficients { cdi: 0.010, cdv: 0.008, cdp: 0.002, cdb: 0.006, cd: 0.024, ..Default::default() }, Lang::English);
        assert!(s.len() == 4 && (s.iter().map(|s| s.1).sum::<f32>() - 0.024).abs() < 1e-6);
    }
}
