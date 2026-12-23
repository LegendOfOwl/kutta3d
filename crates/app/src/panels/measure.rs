//! Coefficients, plots and the conversion to a real size.

use super::{collapse_button, grouped};
use crate::{
    app::{Plot, Studio},
    engine::{LiftTrust, RELIABLE_CELLS_PER_CHORD},
    i18n::Lang,
    plots::{self, Chart, Series},
    readout::Standing,
    theme::{self, LOG, PLAIN, SERIES, Unit},
};
use eframe::egui::*;
use std::f32::consts::PI;

/// Share of near-wall cells with reversed flow, from the 2D original.
const SEPARATING: f32 = 0.08;
const STALLED: f32 = 0.28;
const AIR_DENSITY: f32 = 1.225;
const AIR_VISCOSITY: f32 = 1.5e-5;

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal(|ui| {
        theme::heading(ui, l.t("Ölçümler", "Measurements"));
        if collapse_button(ui, "›", l.t("Paneli gizle", "Hide panel")) {
            app.panels.right = false;
        }
    });
    ui.separator();
    ScrollArea::vertical().id_salt("right panel").auto_shrink([false, false]).show(ui, |ui| {
        coefficients(app, ui);
        settling(app, ui);
        ui.separator();
        details(app, ui);
        ui.separator();
        plot(app, ui);
        ui.separator();
        reynolds(app, ui);
    });
}

/// The two large numbers, each with its source. Lift is that of the simulation. Drag is that of
/// the fast analysis where it holds (see `readout`), because the simulated drag of a wing is far
/// too high. The other source stands small below.
fn coefficients(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let engine = &app.engine;
    let (mean, spread) = (engine.metrics.mean, engine.metrics.fluctuation());
    let cells = engine.cells_per_chord();
    let (trust, trust_color) = match engine.lift_trust() {
        LiftTrust::Trend => (l.t("yaklaşık", "approx."), theme::MUTED),
        LiftTrust::Qualitative => (l.t("nitel", "qualitative"), theme::WARNING),
        LiftTrust::Coarse => (l.t("kaba", "rough"), theme::WARNING),
    };
    let lift_help = format!(
        "{} {:.0}. {} {RELIABLE_CELLS_PER_CHORD:.0} {}",
        l.t("Veter başına hücre:", "Cells per chord:"),
        cells,
        l.t("Kaldırma yaklaşık", "Lift is a fair estimate from about"),
        l.t(
            "hücreden sonra kullanılabilir bir tahmindir: açıyla artışı yaklaşık %10 düşük kalır, tek bir açıdaki değer ±0,06 oynayabilir. Perdövites ve kanat dışındaki cisimler yalnızca niteldir.",
            "cells on: its slope with angle is about 10 % low and a single angle can be off by 0.06. Stall and bodies other than wings are qualitative only.",
        ),
    );
    // Both directions were measured against known cases; see the README.
    let drag_help = if app.readout.fast {
        l.t(
            "Hızlı hesap: panel yöntemi, sınır tabaka ve girdap ağı. Tutunmuş akışta kanat sürüklemesi için güvenilirdir. Simülasyonun sürüklemesi kanatlarda yaklaşık 2-3 kat yüksek çıkar (indüklenen kısım dışında), değer olarak kullanmayın. Ayrıntılar: Analiz (A).",
            "Fast analysis: panel method, boundary layers and vortex lattice. Reliable for the drag of wings in attached flow. The simulated drag of wings comes out about 2-3 times too high (not counting induced drag), do not use it as a value. Details: Analysis (A).",
        )
    } else if engine.reference.is_some_and(|r| r.is_wing) {
        l.t(
            "Bu çözünürlükte kanat sürüklemesi gerçeğinden yüksek çıkar (indüklenen sürükleme dışındaki kısım yaklaşık 2-3 kat) ve açıdan açıya sıçrayabilir. Değer olarak kullanmayın; açılar arasında karşılaştırmak için Polar tara daha düzgün sonuç verir.",
            "At this resolution wing drag comes out too high (about 2-3 times, not counting induced drag) and can jump from one angle to the next. Do not use it as a value; to compare angles, Sweep polar gives a smoother result.",
        )
    } else if engine.laminar {
        l.t(
            "Laminer yüzey akışıyla kürede Re 100 000'de varsayılan tünelde yaklaşık 0,7 okunur (deney 0,47): tünel dar kaldığı için değer büyür. Çevre payı 2 yapılırsa 0,53-0,59'a iner. Fikir verir, değer olarak kullanmayın.",
            "With a laminar surface flow a sphere at Re 100,000 reads about 0.7 in the default tunnel (experiment 0.47), because the tunnel is narrow. With Free space at 2 it falls to 0.53-0.59. An indication, not a value.",
        )
    } else {
        l.t(
            "Türbülanslı yüzey akışıyla kürenin sürüklemesi yaklaşık üçte bir ile yarı arası, köşeli cisimlerinki yaklaşık %15 düşük çıkar. Değer olarak kullanmayın.",
            "With a turbulent surface flow the drag of a sphere comes out a third to a half too low, that of bodies with edges about 15 % low. Do not use it as a value.",
        )
    };
    let simulation = l.t("simülasyon", "simulation");
    let qualitative = format!("{simulation}, {}", l.t("nitel", "qualitative"));
    let analysis = l.t("hızlı hesap", "fast analysis");
    // Dimmed until the number can be trusted.
    let shade = |ready: bool| if ready { theme::TEXT } else { theme::MUTED };
    let measured = shade(engine.metrics.settled() || engine.metrics.is_moving());
    let fast = fast_values(app);
    ui.columns(2, |columns| {
        let mut small = vec![format!("± {:.3}", spread.x)];
        small.extend(fast.map(|(cl, _)| format!("{analysis}: {cl:.2}")));
        let source = (format!("{simulation}, {trust}"), trust_color);
        let title = l.t("Kaldırma, CL", "Lift, CL");
        big_number(&mut columns[0], title, (format!("{:.2}", mean.x), measured), source, &small, &lift_help);

        let title = l.t("Sürükleme, CD", "Drag, CD");
        let (number, source, small) = match fast {
            Some((_, cd)) if app.readout.fast => (
                (format!("{cd:.4}"), shade(!app.readout.late)),
                (analysis.to_string(), theme::ACCENT),
                vec![format!("{qualitative}:"), format!("{:.3} ± {:.3}", mean.y, spread.y)],
            ),
            _ => {
                let mut small = vec![format!("± {:.3}", spread.y)];
                small.extend(fast.filter(|_| !can_replace(app)).map(|(_, cd)| format!("{analysis}: {cd:.4}")));
                ((format!("{:.2}", mean.y), measured), (qualitative, theme::WARNING), small)
            }
        };
        big_number(&mut columns[1], title, number, source, &small, drag_help);
    });
    let why = match app.readout.standing {
        Standing::Bodies => l.t("Hızlı hesap yalnız kanatlarındır, gövde sayılmaz.", "The fast analysis is of the wings only, the body is not counted."),
        Standing::Stalled => l.t("Kopma açısının üstünde: hızlı hesap geçerli değil.", "Beyond stall: the fast analysis is not valid."),
        Standing::Tilted => l.t("Eğik veya kaymış kanat: hızlı hesap yaklaşık.", "Tilted or shifted wing: the fast analysis is approximate."),
        Standing::Ground => l.t("Hızlı hesap zemin etkisini saymaz.", "The fast analysis leaves out the ground."),
        Standing::Absent | Standing::Moving | Standing::Good => return,
    };
    theme::note(ui, why);
}

/// The analysis is about to take over the large number.
fn can_replace(app: &Studio) -> bool {
    app.readout.standing == Standing::Good
}

/// CL and CD of the fast analysis, where they mean something for the model on screen.
fn fast_values(app: &Studio) -> Option<(f64, f64)> {
    let says = matches!(app.readout.standing, Standing::Good | Standing::Bodies);
    let c = app.analysis.report.as_ref().filter(|_| says)?.now.as_ref()?.coef;
    Some((c.cl, c.cd))
}

/// `source` says where the number comes from; the lines of `small` stand below it.
fn big_number(ui: &mut Ui, title: &str, number: (String, Color32), source: (String, Color32), small: &[String], help: &str) {
    let block = ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        ui.label(RichText::new(title).size(13.0).color(theme::MUTED));
        ui.label(RichText::new(number.0).size(30.0).color(number.1));
        ui.label(RichText::new(source.0).size(12.0).color(source.1));
        for line in small {
            ui.label(RichText::new(line).size(12.0).color(theme::MUTED));
        }
    });
    block.response.on_hover_text(help);
}

/// A thin bar until the averages can be trusted.
fn settling(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let m = &app.engine.metrics;
    let text = if m.is_moving() {
        l.t("Model hareketli, değerler anlık ortalama", "The model is moving, values follow it")
    } else if m.settled() {
        l.t("Ölçüm dengede", "Measurement settled")
    } else {
        l.t("Akış dengeleniyor…", "Flow is settling…")
    };
    theme::note(ui, text);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 3.0), Sense::hover());
    if !m.is_moving() && !m.settled() {
        ui.painter().rect_filled(rect, 1.5, theme::RULE);
        let done = Rect::from_min_size(rect.min, vec2(rect.width() * m.settling_progress(), rect.height()));
        ui.painter().rect_filled(done, 1.5, theme::ACCENT);
    }
}

fn details(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let m = app.engine.metrics.mean;
    let is_wing = app.engine.reference.is_some_and(|r| r.is_wing);
    let quotient = |cl: f32, cd: f32| if cd.abs() > 1e-4 { format!("{:.1}", cl / cd) } else { "–".into() };
    if let (true, Some((cl, cd))) = (app.readout.fast, fast_values(app)) {
        theme::row(ui, l.t("L/D, hızlı hesap", "L/D, fast analysis"), quotient(cl as f32, cd as f32)).on_hover_text(l.t(
            "Kaldırma da sürükleme de hızlı hesaptan; yukarıdaki iki büyük sayının oranı değildir.",
            "Both lift and drag are those of the fast analysis; this is not the ratio of the two large numbers above.",
        ));
    } else {
        theme::row(ui, l.t("L/D, simülasyon (nitel)", "L/D, simulation (qualitative)"), quotient(m.x, m.y)).on_hover_text(l.t(
            "Simülasyonda sürükleme doğru çıkmadığı için bu değer yalnızca niteldir.",
            "The simulated drag is not accurate, so this is qualitative only.",
        ));
    }
    theme::row(ui, l.t("Yunuslama momenti, Cm", "Pitching moment, Cm"), format!("{:+.3}", m.z)).on_hover_text(l.t(
        "Simülasyondan. Ortalama veterin çeyrek noktasına göre, burun yukarı pozitif.",
        "From the simulation. About the quarter point of the mean chord, nose up is positive.",
    ));
    if is_wing {
        theme::row(ui, l.t("Basınç merkezi", "Centre of pressure"), pressure_center(m.x, m.z, l))
            .on_hover_text(l.t("Ortalama veterin hücum kenarından", "From the leading edge of the mean chord"));
    }
    if let Some(r) = app.engine.reference {
        if r.is_wing {
            theme::row(ui, l.t("Açıklık oranı", "Aspect ratio"), format!("{:.1}", r.aspect));
        } else {
            theme::row(ui, l.t("Ön kesit alanı", "Frontal area"), format!("{:.3}", r.area));
        }
    }
    if is_wing {
        flow_state(ui, m.w, l);
    }
}

/// From the share of near-wall cells with reversed flow. The limits come from the 2D original and
/// mean something for wings only: a blunt body always has a dead zone behind it.
fn flow_state(ui: &mut Ui, reversed: f32, l: Lang) {
    let (state, color) = if reversed >= STALLED {
        (l.t("Perdövites", "Stalled"), theme::WARNING)
    } else if reversed >= SEPARATING {
        (l.t("Kopma başlıyor", "Separating"), theme::TEXT)
    } else {
        (l.t("Tutunmuş", "Attached"), theme::TEXT)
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

fn plot(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal(|ui| {
        // Four names have to fit beside the scroll bar.
        ui.spacing_mut().item_spacing.x = 4.0;
        for (plot, name) in [
            (Plot::History, l.t("Geçmiş", "History")),
            (Plot::Polar, "CL–α"),
            (Plot::DragPolar, "CL–CD"),
            (Plot::Span, l.t("Dağılım", "Span load")),
        ] {
            if theme::toggle(ui, app.plot == plot, name).clicked() {
                app.plot = plot;
            }
        }
    });
    let waiting = l.t("Akışın dengelenmesi bekleniyor", "Waiting for the flow to settle");
    let polar = &app.engine.metrics.polar;
    let chart = match app.plot {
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
            }
        }
        Plot::Polar => {
            let points = polar.iter().map(|(alpha, p)| [*alpha as f32, p.cl]).collect();
            Chart {
                x_label: l.t("CL, hücum açısına göre (°), simülasyon", "CL against angle of attack (°), simulation"),
                x_short: "α",
                series: vec![Series { name: "CL", points, dots: true, color: SERIES[0] }],
                empty: waiting,
                from_zero: true,
                clip_spikes: false,
            }
        }
        Plot::DragPolar => {
            let points = polar.values().map(|p| [p.cd, p.cl]).collect();
            Chart {
                x_label: l.t("CL, CD'ye göre, simülasyon (nitel)", "CL against CD, simulation (qualitative)"),
                x_short: "CD",
                series: vec![Series { name: "CL", points, dots: true, color: SERIES[0] }],
                empty: waiting,
                from_zero: true,
                clip_spikes: false,
            }
        }
        Plot::Span => span_chart(app),
    };
    plots::show(ui, &chart);
    sweep_button(app, ui);
}

/// Lift along the span next to an ellipse with the same total.
fn span_chart(app: &Studio) -> Chart<'_> {
    let l = app.lang;
    let engine = &app.engine;
    let chord = engine.chord();
    let mut points: Vec<[f32; 2]> = engine.span_load.iter().map(|[z, lift]| [*z, lift / chord]).collect();
    let domain = engine.sim.as_ref().map(|s| *s.domain());
    if domain.is_some_and(|d| d.symmetric) {
        let mirrored: Vec<_> = points.iter().rev().map(|[z, lift]| [-z, *lift]).collect();
        points.splice(0..0, mirrored);
    }
    let mut series = vec![];
    if let (Some(r), Some(d)) = (engine.reference.filter(|r| r.is_wing), domain) {
        let ellipse = keep_wing_part(&mut points, r.z, d.dx);
        series.push(Series { name: l.t("Elips", "Ellipse"), points: ellipse, dots: false, color: theme::MUTED });
    }
    series.insert(0, Series { name: l.t("Kaldırma", "Lift"), points, dots: false, color: SERIES[0] });
    Chart {
        x_label: l.t("Birim açıklıkta kaldırma, z boyunca, simülasyon", "Lift per unit span along z, simulation"),
        x_short: "z",
        series,
        empty: l.t("Ölçüm bekleniyor", "Waiting for data"),
        from_zero: true,
        clip_spikes: false,
    }
}

/// Cut the curve to the wing, which reaches from `z.0` to `z.1`, with a small margin. Returns the
/// half ellipse over the wing that carries the same lift.
fn keep_wing_part(points: &mut Vec<[f32; 2]>, z: (f32, f32), dz: f32) -> Vec<[f32; 2]> {
    let (middle, half) = ((z.0 + z.1) * 0.5, ((z.1 - z.0) * 0.5).max(1e-3));
    points.retain(|p| (p[0] - middle).abs() <= half * 1.1);
    let total: f32 = points.iter().map(|p| p[1]).sum::<f32>() * dz;
    let peak = total * 2.0 / (PI * half);
    let point = |s: f32| [middle + s * half, peak * (1.0 - s * s).max(0.0).sqrt()];
    (0..=64).map(|i| point(i as f32 / 32.0 - 1.0)).collect()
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

fn reynolds(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let simulated = app.engine.effective_re();
    theme::row(ui, l.t("Etkin Re", "Effective Re"), grouped(simulated));
    if simulated < app.engine.re * 0.98 {
        theme::row(ui, l.t("İstenen Re", "Requested Re"), grouped(app.engine.re));
    }
    let title = l.t("Gerçek ölçek", "Real scale");
    theme::foldout(ui, title, |ui| {
        let metres = Unit { suffix: " m", ..LOG };
        theme::slider(ui, l.t("Ortalama veter", "Mean chord"), &mut app.real_scale.chord_m, 0.01..=10.0, metres);
        let speed = Unit { suffix: " m/s", decimals: 1, ..PLAIN };
        theme::slider(ui, l.t("Rüzgâr", "Wind"), &mut app.real_scale.wind_m_s, 0.5..=100.0, speed);
        let (chord, wind) = (app.real_scale.chord_m, app.real_scale.wind_m_s);
        let real_re = wind * chord / AIR_VISCOSITY;
        theme::row(ui, l.t("Gerçek Re", "Real Re"), grouped(real_re));
        if let Some(r) = app.engine.reference {
            let area = r.area * (chord / r.chord).powi(2);
            let newtons = 0.5 * AIR_DENSITY * wind * wind * area * app.engine.metrics.mean.x;
            theme::row(ui, l.t("Kaldırma, aynı CL ile", "Lift at the same CL"), newtons_text(newtons))
                .on_hover_text(l.t("Simülasyonun CL değeriyle", "With the CL of the simulation"));
        }
        if theme::button(ui, l.t("Bu Re ile hesapla", "Simulate this Re")).clicked() {
            app.engine.re = real_re.clamp(50.0, 1.0e7);
            app.flow_conditions_changed();
        }
        theme::note(ui, l.t("Deniz seviyesi, 15 °C hava", "Air at sea level, 15 °C"));
    });
}

fn newtons_text(newtons: f32) -> String {
    match newtons.abs() {
        n if n >= 1e4 => format!("{:.1} kN", newtons / 1000.0),
        n if n >= 10.0 => format!("{newtons:.0} N"),
        _ => format!("{newtons:.2} N"),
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
    fn ellipse_covers_a_shifted_one_sided_wing() {
        // An elliptic load from z = 1 to z = 4, and something else that lifts far away.
        let load = |z: f32| (1.0 - ((z - 2.5) / 1.5).powi(2)).max(0.0).sqrt() + if z < -3.0 { 5.0 } else { 0.0 };
        let mut points: Vec<[f32; 2]> = (0..1000).map(|i| i as f32 * 0.01 - 5.0).map(|z| [z, load(z)]).collect();
        let ellipse = keep_wing_part(&mut points, (1.0, 4.0), 0.01);
        assert!(points[0][0] < 1.0 && points[0][0] > 0.8 && points[points.len() - 1][0] > 4.0);
        assert!((ellipse[0][0] - 1.0).abs() < 1e-5 && (ellipse[64][0] - 4.0).abs() < 1e-5);
        assert!((ellipse[32][1] - 1.0).abs() < 0.01, "{:?}", ellipse[32]);
    }
}
