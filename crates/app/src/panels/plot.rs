//! The plot below the measurements: the history, the polars of the simulation and the way of a followed particle. Two
//! more belong to the area of the subject.

use crate::{
    areas,
    shell::{
        app::{Plot, Studio},
        plots::{self, Chart, Series},
        theme::{self, SERIES},
    },
};
use k3d_core::flow::{engine::Engine, metrics::PolarPoint, pair};
use eframe::egui::*;
use k3d_render::TrackPoint;

pub fn show(app: &mut Studio, ui: &mut Ui) {
    choice(app, ui);
    let l = app.lang;
    let waiting = l.t("Akışın dengelenmesi bekleniyor", "Waiting for the flow to settle");
    let points = |e: &Engine, f: fn((&i32, &PolarPoint)) -> [f32; 2]| e.metrics.polar.iter().map(f).collect::<Vec<_>>();
    let mut chart = match app.plot {
        Plot::History => {
            let line = |i: usize| app.engine.metrics.history.iter().map(|p| [p[0], p[i]]).collect();
            Chart {
                x_label: l.t("Akış zamanı, veter geçişi", "Flow time, chord passages"),
                x_short: "t",
                series: vec![
                    Series { name: l.t("CL, simülasyon", "CL, simulation"), points: line(1), dots: false, color: SERIES[0] },
                    Series { name: l.t("CD, simülasyon", "CD, simulation"), points: line(2), dots: false, color: SERIES[1] },
                ],
                empty: waiting,
                from_zero: true,
                clip_spikes: true,
                ..Default::default()
            }
        }
        Plot::Polar => Chart {
            x_label: l.t("CL, hücum açısına göre (°), simülasyon", "CL against angle of attack (°), simulation"),
            x_short: "α",
            series: vec![Series { name: "CL", points: points(&app.engine, |(a, p)| [*a as f32, p.cl]), dots: true, color: SERIES[0] }],
            empty: waiting,
            from_zero: true,
            ..Default::default()
        },
        Plot::DragPolar => Chart {
            x_label: l.t("CL, CD'ye göre, simülasyon (nitel)", "CL against CD, simulation (qualitative)"),
            x_short: "CD",
            series: vec![Series { name: "CL", points: points(&app.engine, |(_, p)| [p.cd, p.cl]), dots: true, color: SERIES[0] }],
            empty: waiting,
            from_zero: true,
            ..Default::default()
        },
        Plot::Way => way_chart(app),
        Plot::Span | Plot::DragOverSpeed | Plot::Margin => areas::own_chart(app),
    };
    areas::adapt_chart(app, &mut chart);
    if let Some(b) = app.engine_b().filter(|b| app.plot == Plot::Way || pair::same_reference(&app.engine, b)) {
        let of_b = match app.plot {
            // Time in passages of the chord of A, so that both curves run in the same wind.
            Plot::History => {
                let stretch = b.chord() / app.engine.chord();
                let line = |i: usize| b.metrics.history.iter().map(|p| [p[0] * stretch, p[i]]).collect::<Vec<_>>();
                if chart.series.len() == 1 {
                    vec![pale("B", line(1), false, theme::DESIGN_B)]
                } else {
                    vec![pale("B", line(1), false, SERIES[0]), pale("", line(2), false, SERIES[1])]
                }
            }
            Plot::Polar => vec![pale("B", points(b, |(a, p)| [*a as f32, p.cl]), true, theme::DESIGN_B)],
            Plot::DragPolar => vec![pale("B", points(b, |(_, p)| [p.cd, p.cl]), true, theme::DESIGN_B)],
            Plot::Way => b.render.track().map(|t| pale("B", way(&t.heavy, nose(b), app.engine.chord(), |p| p.speed), false, way_color(0))).into_iter().collect(),
            // Have both designs already.
            Plot::Span | Plot::DragOverSpeed | Plot::Margin => vec![],
        };
        // Drawn first, named last.
        chart.series.splice(0..0, of_b);
    }
    plots::show(ui, &chart);
    if !areas::plot_note(app, ui) {
        sweep_button(app, ui);
    }
}

fn choice(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let own = areas::own_plots(app);
    let followed = app.engine.render.track().is_some() || app.plot == Plot::Way;
    ui.horizontal_wrapped(|ui| {
        // Four names have to fit beside the scroll bar.
        ui.spacing_mut().item_spacing.x = 4.0;
        for (plot, name) in [(Plot::History, l.t("Geçmiş", "History")), (Plot::Polar, "CL–α"), own[0], own[1]] {
            if theme::toggle(ui, app.plot == plot, name).clicked() {
                app.plot = plot;
            }
        }
        if followed && theme::toggle(ui, app.plot == Plot::Way, l.t("İzlenen parçacık", "Followed particle")).clicked() {
            app.plot = Plot::Way;
        }
    });
}

/// A curve of the design B: below those of A, and pale.
pub fn pale(name: &str, points: Vec<[f32; 2]>, dots: bool, color: Color32) -> Series<'_> {
    let strength = if color == theme::DESIGN_B { 0.75 } else { 0.5 };
    Series { name, points, dots, color: color.gamma_multiply(strength) }
}

/// Foremost x of the model.
fn nose(e: &Engine) -> f32 {
    e.bounds().map_or(0.0, |b| b.0.x)
}

/// A value along the way of a particle. The last point of one that struck is at rest.
fn way(points: &[TrackPoint], nose: f32, chord: f32, value: fn(&TrackPoint) -> f32) -> Vec<[f32; 2]> {
    points.iter().filter(|p| p.end == 0.0).map(|p| [(p.pos.x - nose) / chord, value(p)]).collect()
}

fn way_color(i: usize) -> Color32 {
    let [r, g, b] = k3d_render::TRACK_COLORS[i].map(|c| (c * 255.0) as u8);
    Color32::from_rgb(r, g, b)
}

/// Speed of the followed particle and of the air that started with it, and the pressure that it met.
fn way_chart(app: &Studio) -> Chart<'_> {
    let l = app.lang;
    let chord = app.engine.chord();
    let nose = nose(&app.engine);
    let none = k3d_render::Track::default();
    let track = app.engine.render.track().unwrap_or(&none);
    let line = |points: &[TrackPoint], value| way(points, nose, chord, value);
    let color = way_color;
    Chart {
        x_label: l.t("Ön uçtan uzaklık, veter (boy)", "Distance from the nose, chords (lengths)"),
        x_short: "x",
        series: vec![
            Series { name: l.t("Hız/U", "Speed/U"), points: line(&track.heavy, |p| p.speed), dots: false, color: color(0) },
            Series { name: l.t("Hava", "Air"), points: line(&track.air, |p| p.speed), dots: false, color: color(1) },
            Series { name: "Cp", points: line(&track.heavy, |p| p.cp), dots: false, color: theme::MUTED },
        ],
        empty: l.t("Yağmur ve toz katmanından bir parçacık izleyin", "Follow a particle from the layer Rain and dust"),
        from_zero: true,
        clip_spikes: false,
        ..Default::default()
    }
}

fn sweep_button(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(sweep) = &app.sweep else {
        let help = l.t(
            "Hücum açısını −6° ile 18° arasında adım adım değiştirir. Her açıda model bir hücre içinde yavaşça gezdirilir ve ortalama alınır; böylece sonuç, burnun hücrelerin neresine denk geldiğine bağlı kalmaz. Bu sırada yüzey renkleri beneklenebilir. Yaklaşık üç dakika sürer.",
            "Steps the angle from −6° to 18°. At each one the model wanders slowly within one cell while the loads are averaged, so that the result does not depend on where the nose lies between the cells. The colours on the surface can turn blotchy meanwhile. Takes about three minutes.",
        );
        if theme::button(ui, l.t("Polar tara", "Sweep polar")).on_hover_text(help).clicked() {
            app.toggle_sweep();
        }
        return;
    };
    let total = (sweep.alphas.end() - sweep.alphas.start()) / sweep.step + 1;
    let done = (app.engine.alpha.round() as i32 - sweep.alphas.start()) / sweep.step;
    ui.horizontal(|ui| {
        if theme::button(ui, l.t("Taramayı durdur", "Stop sweep")).clicked() {
            app.toggle_sweep();
        }
        ui.label(format!("{}/{total}   α = {:.0}°", done + 1, app.engine.alpha));
    });
}
