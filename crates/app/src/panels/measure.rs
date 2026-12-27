//! The measurement panel: the frame, the coefficients of any body and the conversion to a real size. What only one
//! subject has comes from its area.

use super::{collapse_button, plot, tape};
use crate::{
    areas,
    shell::{
        app::Studio,
        compare, plots,
        theme::{self, LOG, Unit},
    },
};
use k3d_core::{
    analysis::{
        compare::Compared,
        readout::Standing,
        wing::{AIR_DENSITY, drag_caveat, same_re},
    },
    flow::{
        engine::LiftTrust,
        metrics::Steadiness,
        pair,
    },
    text::{self, Lang},
};
use eframe::egui::*;

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ScrollArea::vertical().id_salt("right panel").auto_shrink([false, false]).show(ui, |ui| {
        ui.horizontal(|ui| {
            theme::caption(ui, l.t("Ölçümler", "Measurements"));
            if collapse_button(ui, "›", l.t("Paneli gizle", "Hide panel")) {
                app.panels.right = false;
            }
        });
        if tape::measurements(app, ui) {
            return;
        }
        areas::summary(app, ui);
        let coefficients = areas::has_forces(app) && areas::has_coefficients(app);
        let leads = coefficients && areas::leads_with_coefficients(app);
        if leads {
            large_numbers(app, ui);
            if app.engine.recording_would_resolve() {
                theme::note(ui, l.t("Kaldırma için hücreler iri. Kayıt daha ince bir ağda hesaplanır.", "The cells are large for the lift. A recording is worked out on a finer grid."));
                let button = ui.button(l.t("Kaydet", "Record"));
                theme::mark(ui, "record finer", button.rect);
                app.tape.asking |= button.clicked();
            }
            areas::coefficients_note(app, ui);
            ui.add_space(4.0);
            ratio(app, ui);
            areas::flow_row(app, ui);
        }
        if coefficients {
            differences(app, ui);
        }
        if areas::has_forces(app) {
            settling(app, ui);
        }
        if let Some((name, chart)) = areas::main_chart(app) {
            theme::caption(ui, name);
            plots::show(ui, &chart);
        }
        ui.add_space(8.0);
        if theme::fold(ui, &mut app.open, "details", l.t("Ayrıntılar", "Details"), l.t("Moment, geçmiş, polar, Re", "Moment, history, polar, Re")) {
            if coefficients {
                if !leads {
                    areas::coefficients_note(app, ui);
                }
                sources(app, ui);
                breakdown(app, ui);
                details(app, ui);
                ui.separator();
            }
            if areas::has_forces(app) {
                plot::show(app, ui);
                ui.separator();
            }
            reynolds(app, ui);
        }
    });
}

/// The two large numbers, each with its source. Lift is that of the simulation. Drag is that of
/// the fast analysis where it holds (see `readout`), because the simulated drag of a wing is far
/// too high. The other source stands in the details. The simulation is at the Reynolds number of the
/// tunnel, the fast analysis at that of the real airplane: where they differ, both are written.
fn large_numbers(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let engine = &app.engine;
    let mean = engine.metrics.mean;
    let cells = engine.cells_per_chord();
    let coarse = engine.lift_trust() == LiftTrust::Coarse;
    let (trust, trust_color) = match engine.lift_trust() {
        LiftTrust::Trend => (l.t("yaklaşık", "approx."), theme::MUTED),
        LiftTrust::Qualitative => (l.t("nitel", "qualitative"), theme::WARNING),
        LiftTrust::Coarse => (l.t("kaba", "rough"), theme::WARNING),
    };
    let lift_help = format!(
        "{}: {:.0}. {} {:.0} {}",
        engine.cells_name(l),
        cells,
        l.t("Kaldırma yaklaşık", "Lift is a fair estimate from about"),
        engine.cells_needed(),
        l.t(
            "hücreden sonra kullanılabilir bir tahmindir: açıyla artışı yaklaşık %10 düşük kalır, tek bir açıdaki değer ±0,06 oynayabilir. Perdövites ve kanat dışındaki cisimler yalnızca niteldir.",
            "cells on: its slope with angle is about 10% low and a single angle can be off by 0.06. Stall and bodies other than wings are qualitative only.",
        ),
    );
    // Both directions were measured against known cases; see the README.
    let drag_help = if let Some(help) = areas::drag_help(app) {
        help
    } else if engine.laminar {
        l.t(
            "Laminer yüzey akışıyla kürede Re 100 000'de yaklaşık 0,63 okunur (deney 0,47): tünelin duvarları değeri büyütür. Çevre payı 1 yapılırsa 0,74'e çıkar. Fikir verir, değer olarak kullanmayın.",
            "With a laminar surface flow a sphere at Re 100 000 reads about 0.63 (experiment 0.47): the walls of the tunnel raise it. With Free space at 1 it rises to 0.74. An indication, not a value.",
        )
    } else {
        l.t(
            "Türbülanslı yüzey akışıyla kürenin sürüklemesi yaklaşık üçte bir ile yarı arası, köşeli cisimlerinki yaklaşık %15 düşük çıkar. Değer olarak kullanmayın.",
            "With a turbulent surface flow the drag of a sphere comes out a third to a half too low, that of bodies with edges about 15% low. Do not use it as a value.",
        )
    };
    let simulation = l.t("simülasyon", "simulation");
    let qualitative = format!("{simulation}, {}", l.t("nitel", "qualitative"));
    let analysis = l.t("hızlı hesap", "fast analysis");
    let (tunnel_re, real_re) = (engine.effective_re(), app.analysis.settings.re());
    let differ = !same_re(tunnel_re, real_re);
    // Behind the name of a source, only where the two are not at the same number.
    let at = |re: f32| if differ { format!(", Re {}", l.short_re(re)) } else { String::new() };
    // Dimmed until the number can be trusted.
    let shade = |ready: bool| if ready { theme::TEXT } else { theme::MUTED };
    let measured = shade(engine.metrics.settled() || engine.metrics.is_moving());
    let fast = fast_values(app);
    let source = (format!("{simulation}, {trust}{}", at(tunnel_re)), trust_color);
    theme::main_number(ui, l.t("Kaldırma, CL", "Lift, CL"), (format!("{:.2}", (mean.x * 100.0).round() / 100.0 + 0.0), measured), source, &[], &lift_help);
    ui.add_space(8.0);
    let (number, source, small) = match fast {
        Some((_, cd)) if app.readout.fast => ((format!("{cd:.4}"), shade(!app.readout.late)), (format!("{analysis}{}", at(real_re)), theme::ACCENT), vec![]),
        // Too few cells: the number would only mislead.
        _ if coarse => (
            ("–".into(), theme::MUTED),
            (l.t("ızgara çok kaba", "grid too coarse").into(), theme::WARNING),
            vec![format!("{cells:.0} {}, {} {:.0}", engine.cells_name(l), l.t("en az", "needs"), engine.cells_needed())],
        ),
        _ => {
            let pushes = mean.y < -0.02 && (engine.metrics.settled() || engine.metrics.is_moving());
            let small = if pushes { vec![l.t("eksi: itki", "negative: thrust").into()] } else { vec![] };
            ((format!("{:.2}", mean.y), measured), (qualitative, theme::WARNING), small)
        }
    };
    theme::main_number(ui, l.t("Sürükleme, CD", "Drag, CD"), number, source, &small, drag_help);
    if coarse && !app.readout.fast {
        let mut text = l.t(
            "Sürükleme için hücreler çok iri: Tünel başlığından daha çok hücre seçin.",
            "The cells are too large for a drag: choose more of them under Tunnel.",
        )
        .to_string();
        if let Some((_, cd)) = fast {
            let name = l.t("Kanatların ve düzgün gövdelerin sürüklemesi, hızlı hesap", "Drag of wings and streamlined bodies, fast analysis");
            text += &format!("\n{name}{}: {}", at(real_re), l.digits(format!("{cd:.4}")));
        }
        theme::note(ui, &text);
    }
    if (app.readout.fast || coarse && fast.is_some())
        && let Some((text, why)) = drag_caveat(real_re, l)
    {
        theme::note(ui, text).on_hover_text(why);
    }
    if let Some(why) = areas::analysis_note(app) {
        theme::note(ui, why);
    }
    // Wings have the fast analysis, and words of their own where it does not hold.
    if !coarse && !app.readout.fast && areas::drag_help(app).is_none() {
        theme::note(ui, l.t("Bu cisim için güvenilir bir sürükleme sayısı yok; daha çok hücre ya da kayıt da düzeltmez.", "There is no reliable drag for this body; more cells or a recording do not mend it."))
            .on_hover_text(l.t(
                "8, 20 ve 30 milyon hücreyle ölçüldü: küre 0,61 / 0,65 / 0,69 (deney 0,47), küp 1,02 / 0,94 / 0,98 (deney 1,05). Daha ince ağ görüntüyü düzeltir, bu sayıyı değil.",
                "Measured with 8, 20 and 30 million cells: sphere 0.61 / 0.65 / 0.69 (experiment 0.47), cube 1.02 / 0.94 / 0.98 (experiment 1.05). A finer grid mends the picture, not this number.",
            ));
    }
}

/// Both designs, each source in a table of its own: values of different sources say nothing about
/// each other.
fn differences(app: &Studio, ui: &mut Ui) {
    let Some(c) = &app.compare else { return };
    let l = app.lang;
    ui.add_space(4.0);
    let (fast, simulated) = compare::tables(app);
    type Row<'a> = (&'a str, Compared, fn(f32) -> String);
    let coefficient: fn(f32) -> String = |v| format!("{v:.2}");
    if let Some(t) = &fast {
        let mut rows: Vec<Row> = vec![("CL", t.cl, |v| format!("{v:.3}"))];
        rows.extend(t.cd.map(|c| ("CD", c, (|v| format!("{v:.4}")) as fn(f32) -> String)));
        rows.extend(t.ratio.map(|c| ("L/D", c, (|v| format!("{v:.1}")) as fn(f32) -> String)));
        rows.push(("Cm", t.cm, |v| format!("{v:.3}")));
        let incomplete = [&app.readout, &c.readout].iter().any(|r| r.standing == Standing::Bodies);
        let title = if incomplete { l.t("Hızlı hesap, eksik cisim var", "Fast analysis, a body left out") } else { l.t("Hızlı hesap", "Fast analysis") };
        theme::compared_rows(ui, l, title, theme::ACCENT, &rows).on_hover_text(l.t(
            "İkisi de aynı Reynolds sayısında, her birinin kendi ortalama veteriyle. Kanatların sürükleme farkı için buna bakın.",
            "Both at the same Reynolds number, each on its own mean chord. For the drag difference of wings look here.",
        ));
    }
    if let Some(t) = &simulated {
        let mut rows: Vec<Row> = vec![("CL", t.cl, coefficient)];
        rows.extend(t.cd.map(|c| ("CD", c, coefficient)));
        rows.push(("Cm", t.cm, |v| format!("{v:.3}")));
        let title = l.t("Simülasyon", "Simulation");
        theme::compared_rows(ui, l, title, theme::WARNING, &rows).on_hover_text(l.t(
            "İki akışın ortalamaları. Fark, iki değerin dalgalanmasından küçükse belirsizdir. Kanatların simülasyon sürüklemesi burada yoktur: kanattan çok, burnun hücrelerin neresine geldiğine bağlıdır.",
            "Averages of both flows. A difference smaller than the fluctuation of the two is unclear. The simulated drag of wings is left out: it depends more on where the nose lies between the cells than on the wing.",
        ));
        if t.cd.is_none() && fast.is_none() && pair::same_reference(&app.engine, &c.pair.engine) {
            theme::note(ui, l.t("Sürükleme farkı bu ikisi için güvenilir değil.", "The drag difference is not reliable for these two."));
        }
    }
    if let Some(text) = pair::caveat(&app.engine, &c.pair.engine, l) {
        theme::note(ui, text);
    }
}

/// Parts of the drag that stands large above: (name, coefficient, colour).
pub type Shares = Vec<(&'static str, f32, Color32)>;

/// Of the simulated drag: friction is that of the wall law, and all the rest counts as pressure.
fn simulated_shares(drag: f32, friction: f32, l: Lang) -> Shares {
    vec![(l.t("Sürtünme", "Friction"), friction, theme::LATTICE_PROFILE), (l.t("Basınç", "Pressure"), drag - friction, theme::MUTED)]
}

/// Each of them is a share of a drag.
fn add_up(shares: &Shares) -> bool {
    let whole: f32 = shares.iter().map(|s| s.1).sum();
    whole > 1e-5 && shares.iter().all(|s| s.1 >= -1e-3 * whole)
}

/// One bar under the coefficients.
fn breakdown(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let e = &app.engine;
    let fast = areas::drag_shares(app);
    let is_fast = fast.is_some();
    if !is_fast && e.lift_trust() == LiftTrust::Coarse {
        return;
    }
    let shares = fast.or_else(|| e.drag_parts.map(|[_, friction]| simulated_shares(e.metrics.mean.y, friction, l)));
    let Some(shares) = shares.filter(add_up) else { return };
    let whole: f32 = shares.iter().map(|s| s.1).sum();
    let block = ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 3.0;
        let name = |ui: &mut Ui, (name, cd, color): &(&str, f32, Color32)| {
            let text = format!("{name} {}", l.percent(100.0 * cd / whole, 0));
            ui.label(RichText::new(text).size(12.0).color(*color));
        };
        if shares.len() > 3 {
            // More do not fit beside one another, and would push the panel out of the window.
            for pair in shares.chunks(2) {
                ui.columns(2, |c| pair.iter().zip(c).for_each(|(s, ui)| name(ui, s)));
            }
        } else {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 10.0;
                shares.iter().for_each(|s| name(ui, s));
            });
        }
        theme::share_bar(ui, shares.iter().map(|(_, cd, color)| (cd / whole, *color)));
    });
    let mut help = String::from(match is_fast {
        true => l.t("Hızlı hesabın sürüklemesinin payları.", "Shares of the drag of the fast analysis."),
        false => l.t(
            "Simülasyon sürüklemesinin payları. Sürtünme duvar yasasından toplanır; geri kalanın hepsi basınca yazılır, kaba ızgaranın eklediği yapay direnç de bunun içindedir.",
            "Shares of the simulated drag. Friction is summed from the wall law; all the rest counts as pressure, with the artificial drag that the coarse grid adds.",
        ),
    });
    for (name, cd, _) in &shares {
        help += &format!("\n{name}: {cd:.4}");
    }
    if let (false, Some([pressure, _])) = (is_fast, e.drag_parts) {
        help += &format!("\n{}: {pressure:.4}", l.t("Yalnız yüzey basıncından", "From the pressure on the walls alone"));
    }
    block.response.on_hover_text(l.digits(help));
}

/// CL and CD of the fast analysis, where they mean something for the model on screen.
fn fast_values(app: &Studio) -> Option<(f64, f64)> {
    let says = matches!(app.readout.standing, Standing::Good | Standing::Bodies);
    let c = app.analysis.report.as_ref().filter(|_| says)?.now.as_ref()?.coef;
    Some((c.cl, c.cd))
}

/// A thin bar until the averages can be trusted.
fn settling(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let m = &app.engine.metrics;
    let text = if m.is_moving() {
        l.t("Model hareketli, değerler anlık ortalama", "The model is moving, values follow it").to_string()
    } else {
        match m.steadiness() {
            Steadiness::Steady => l.t("Ölçüm dengede", "Measurement settled").into(),
            Steadiness::Fluctuating => {
                let (mean, spread) = (m.mean, m.fluctuation());
                let name = l.t("Akış dalgalanıyor. Ortalama:", "The flow keeps fluctuating. Average:");
                l.digits(format!("{name} CL {:.2} ± {:.2}", mean.x, spread.x))
            }
            Steadiness::Settling => l.t("Akış dengeleniyor…", "Flow is settling…").into(),
        }
    };
    theme::note(ui, &text);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 3.0), Sense::hover());
    if !m.is_moving() && !m.settled() {
        ui.painter().rect_filled(rect, 1.5, theme::RULE);
        let done = Rect::from_min_size(rect.min, vec2(rect.width() * m.settling_progress(), rect.height()));
        ui.painter().rect_filled(done, 1.5, theme::ACCENT);
    }
}

/// Lift and drag of both sources with how much they sway.
fn sources(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let (mean, spread) = (app.engine.metrics.mean, app.engine.metrics.fluctuation());
    theme::row(ui, l.t("CL, simülasyon", "CL, simulation"), format!("{:.3} ± {:.3}", mean.x, spread.x));
    if app.engine.lift_trust() != LiftTrust::Coarse {
        theme::row(ui, l.t("CD, simülasyon (nitel)", "CD, simulation (rough)"), format!("{:.3} ± {:.3}", mean.y, spread.y));
    }
    if let Some((cl, cd)) = fast_values(app) {
        theme::row(ui, l.t("CL, hızlı hesap", "CL, fast analysis"), format!("{cl:.3}"));
        theme::row(ui, l.t("CD, hızlı hesap", "CD, fast analysis"), format!("{cd:.4}"));
    }
}

fn ratio(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let m = app.engine.metrics.mean;
    // Adding zero turns -0 into 0.
    let quotient = |cl: f32, cd: f32| if cd.abs() > 1e-4 { format!("{:.1}", (cl / cd * 10.0).round() / 10.0 + 0.0) } else { "–".into() };
    if let (true, Some((cl, cd))) = (app.readout.fast, fast_values(app)) {
        theme::row(ui, l.t("L/D, hızlı hesap", "L/D, fast analysis"), quotient(cl as f32, cd as f32)).on_hover_text(l.t(
            "Kaldırma da sürükleme de hızlı hesaptan; yukarıdaki iki büyük sayının oranı değildir.",
            "Both lift and drag are those of the fast analysis; this is not the ratio of the two large numbers above.",
        ));
    } else if app.engine.lift_trust() == LiftTrust::Coarse {
        theme::row(ui, "L/D", "–").on_hover_text(l.t("Bu ızgarada sürükleme gösterilecek kadar bilinmiyor.", "On this grid the drag is not known well enough to be shown."));
    } else {
        theme::row(ui, l.t("L/D, simülasyon (nitel)", "L/D, simulation (qualitative)"), quotient(m.x, m.y)).on_hover_text(l.t(
            "Simülasyonda sürükleme doğru çıkmadığı için bu değer yalnızca niteldir.",
            "The simulated drag is not accurate, so this is qualitative only.",
        ));
    }
}

fn details(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let m = app.engine.metrics.mean;
    let about = if areas::measures_wing(app) {
        l.t(
            "Simülasyondan. Ortalama veterin çeyrek noktasına göre, burun yukarı pozitif.",
            "From the simulation. About the quarter point of the mean chord, nose up is positive.",
        )
    } else {
        l.t(
            "Simülasyondan. Modelin ortasına göre, dönen cisimde dönme ekseninin üstünde; burun yukarı pozitif.",
            "From the simulation. About the middle of the model, for a spinning body on its axis; nose up is positive.",
        )
    };
    theme::row(ui, l.t("Yunuslama momenti, Cm", "Pitching moment, Cm"), format!("{:+.3}", (m.z * 1000.0).round() / 1000.0 + 0.0)).on_hover_text(about);
    if !areas::reference_rows(app, ui)
        && let Some(r) = app.engine.reference
    {
        theme::row(ui, l.t("Ön kesit alanı", "Frontal area"), format!("{:.3}", r.area));
    }
    if let Some(caught) = app.engine.render.caught() {
        let value = caught.efficiency().map_or("–".into(), |e| l.percent(100.0 * e, 0));
        theme::row(ui, l.t("Toplama verimi", "Catch efficiency"), value).on_hover_text(l.t(
            "Modele doğru gelen yağmur ve tozun yüzeye çarpan payı. Yüzde 100: hiç sapmadan uçsalardı çarpacak olanların hepsi. Model hareket ederken sayılmaz.",
            "Share of the rain and dust flying towards the model that strikes it. 100 per cent: all that would, if nothing turned them aside. Not counted while the model moves.",
        ));
    }
}

/// The Reynolds number of the tunnel and that of the real thing, and one button to bring the
/// tunnel to it.
fn reynolds(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let (tunnel, real) = (app.engine.effective_re(), app.analysis.settings.re());
    theme::row(ui, l.t("Tünelin Re sayısı", "Re of the tunnel"), text::grouped(tunnel)).on_hover_text(l.t(
        "Akış simülasyonunun Reynolds sayısı. Simülasyondan gelen her değer bu sayıdadır.",
        "Reynolds number of the flow simulation. Every value of the simulation is at this number.",
    ));
    if !areas::has_real_re(app) {
        return real_size(app, ui);
    }
    let name = if areas::measures_wing(app) { l.t("Gerçek uçağın Re sayısı", "Re of the real aircraft") } else { l.t("Gerçek boyutta Re", "Re at full size") };
    theme::row(ui, name, text::grouped(real)).on_hover_text(l.t(
        "Gerçek veter ve hızdan. Hızlı hesabın her değeri bu sayıdadır.",
        "From the real chord and speed. Every value of the fast analysis is at this number.",
    ));
    if app.engine.re_limited() {
        let text = l.t("Izgara en çok bu Re'yi çözebiliyor; istenen", "The grid resolves no more than this Re; asked for");
        theme::note(ui, &format!("{text} {}.", l.short_re(app.engine.re)));
    }
    let wanted = real.clamp(50.0, 1.0e7);
    if !same_re(app.engine.re, wanted) && theme::button(ui, l.t("Tüneli gerçek Re'ye getir", "Bring the tunnel to the real Re")).clicked() {
        app.engine.re = wanted;
        app.flow_conditions_changed();
    }
    if areas::has_size_fields(app) {
        return;
    }
    let title = l.t("Gerçek boyut ve hız", "Real size and speed");
    theme::foldout(ui, title, |ui| {
        real_size(app, ui);
        let s = app.analysis.settings;
        if let Some(r) = app.engine.reference {
            let area = r.area * (s.chord_m / r.chord).powi(2);
            let newtons = 0.5 * AIR_DENSITY * s.speed.powi(2) * area * app.engine.metrics.mean.x;
            theme::row(ui, l.t("Kaldırma, simülasyon", "Lift, simulation"), text::newtons(newtons))
                .on_hover_text(l.t("Simülasyonun CL değeriyle", "With the CL of the simulation"));
        }
        theme::note(ui, l.t("Deniz seviyesinde hava", "Air at sea level"));
    });
}

/// The speed of the real thing. A tunnel that was at its Reynolds number stays there.
pub fn real_speed(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    linked(app, |app| {
        if !areas::real_speed(app, ui) {
            theme::slider(ui, l.t("Hız", "Speed"), &mut app.analysis.settings.speed, 2.0..=150.0, Unit { suffix: " m/s", decimals: 1, logarithmic: true });
        }
    });
}

/// A change of the real size or speed. A tunnel that had the Reynolds number of the real thing follows.
pub fn linked(app: &mut Studio, change: impl FnOnce(&mut Studio)) {
    let wanted = |app: &Studio| app.analysis.settings.re().clamp(50.0, 1.0e7);
    let before = wanted(app);
    change(app);
    let now = wanted(app);
    if now != before && areas::has_real_re(app) && same_re(app.engine.re, before) {
        app.engine.re = now;
        app.flow_conditions_changed();
    }
}

/// Chord and speed of the real aircraft, the only place where they are kept, and the span that
/// follows. Also in the analysis window.
pub fn real_size(app: &mut Studio, ui: &mut Ui) {
    linked(app, |app| size_fields(app, ui));
}

fn size_fields(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    if areas::real_speed(app, ui) {
        return;
    }
    let wing = areas::measures_wing(app);
    let s = &mut app.analysis.settings;
    let name = if wing { l.t("Ort. veter", "Mean chord") } else { l.t("Uzunluk", "Length") };
    theme::slider(ui, name, &mut s.chord_m, 0.05..=10.0, Unit { suffix: " m", ..LOG });
    theme::slider(ui, l.t("Hız", "Speed"), &mut s.speed, 2.0..=150.0, Unit { suffix: " m/s", decimals: 1, logarithmic: true });
    if let (true, Some(r)) = (wing, app.engine.reference) {
        let metres = s.chord_m / r.chord;
        theme::row(ui, l.t("Açıklık", "Span"), format!("{:.2} m", r.span * metres));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_shares_add_up_to_the_drag() {
        let shares = |drag, friction| Some(simulated_shares(drag, friction, Lang::English)).filter(add_up);
        // A car: what is not friction is pressure.
        let s = shares(0.4, 0.04).unwrap();
        assert!(s.len() == 2 && (s[0].1 - 0.04).abs() < 1e-6 && (s[1].1 - 0.36).abs() < 1e-6);
        // Nothing to divide: a drag below the friction, thrust, a broken flow.
        for drag in [0.03, -0.1, f32::NAN] {
            assert!(shares(drag, 0.04).is_none(), "{drag}");
        }
    }
}
