//! Coefficients, plots and the conversion to a real size.

use super::{collapse_button, grouped};
use crate::{
    analysis::{AIR_DENSITY, same_re},
    app::{Plot, Studio},
    compare::{self, Compared, Difference},
    engine::LiftTrust,
    i18n::Lang,
    metrics::{FlowState, Steadiness},
    plots::{self, Chart, Series},
    readout::Standing,
    theme::{self, LOG, SERIES, Unit},
};
use eframe::egui::*;
use k3d_render::TrackPoint;
use std::f32::consts::PI;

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
        super::rotor::summary(app, ui);
        // The simulation measures forces on walls only, and a rotor is none.
        if app.engine.has_walls() || app.scene().main_rotor().is_none() {
            if app.scene().main_rotor().is_some() {
                ui.separator();
            }
            coefficients(app, ui);
            unit_note(app, ui);
            differences(app, ui);
            breakdown(app, ui);
            settling(app, ui);
            ui.separator();
            details(app, ui);
            ui.separator();
            plot(app, ui);
        }
        ui.separator();
        reynolds(app, ui);
    });
}

/// The two large numbers, each with its source. Lift is that of the simulation. Drag is that of
/// the fast analysis where it holds (see `readout`), because the simulated drag of a wing is far
/// too high. The other source stands small below. The simulation is at the Reynolds number of the
/// tunnel, the fast analysis at that of the real airplane: where they differ, both are written.
fn coefficients(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let engine = &app.engine;
    let (mean, spread) = (engine.metrics.mean, engine.metrics.fluctuation());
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
    ui.columns(2, |columns| {
        let mut small = vec![];
        if differ && fast.is_some() {
            small.push(format!("Re {}", l.short_re(tunnel_re)));
        }
        small.push(format!("± {:.3}", spread.x));
        small.extend(fast.map(|(cl, _)| format!("{analysis}: {cl:.2}")));
        let source = (format!("{simulation}, {trust}"), trust_color);
        let title = l.t("Kaldırma, CL", "Lift, CL");
        big_number(&mut columns[0], title, (format!("{:.2}", mean.x), measured), source, &small, &lift_help);

        let title = l.t("Sürükleme, CD", "Drag, CD");
        let (number, source, small) = match fast {
            Some((_, cd)) if app.readout.fast => (
                (format!("{cd:.4}"), shade(!app.readout.late)),
                (format!("{analysis}{}", at(real_re)), theme::ACCENT),
                vec![format!("{qualitative}:"), format!("{:.3} ± {:.3}", mean.y, spread.y)],
            ),
            // Too few cells: the number would only mislead.
            _ if coarse => (
                ("–".into(), theme::MUTED),
                (l.t("ızgara çok kaba", "grid too coarse").into(), theme::WARNING),
                vec![
                    format!("{cells:.0} {},", engine.cells_name(l)),
                    format!("{} {:.0}", l.t("en az", "needs"), engine.cells_needed()),
                ],
            ),
            _ => {
                let mut small = vec![format!("± {:.3}", spread.y)];
                if mean.y < -0.02 && (engine.metrics.settled() || engine.metrics.is_moving()) {
                    small.push(l.t("eksi: itki", "negative: thrust").into());
                }
                small.extend(fast.filter(|_| !can_replace(app)).map(|(_, cd)| format!("{analysis}: {cd:.4}")));
                ((format!("{:.2}", mean.y), measured), (qualitative, theme::WARNING), small)
            }
        };
        big_number(&mut columns[1], title, number, source, &small, drag_help);
    });
    if coarse && !app.readout.fast {
        let mut text = l.t(
            "Sürükleme için hücreler çok iri: Tünel sekmesinden daha çok hücre seçin.",
            "The cells are too large for a drag: choose more of them in the Tunnel tab.",
        )
        .to_string();
        if let Some((_, cd)) = fast {
            let name = l.t("Yalnız kanatların sürüklemesi, hızlı hesap", "Drag of the wings alone, fast analysis");
            text += &format!("\n{name}{}: {}", at(real_re), l.digits(format!("{cd:.4}")));
            return drop(theme::note(ui, &text));
        }
        theme::note(ui, &text);
    }
    let why = match app.readout.standing {
        Standing::Bodies => l.t("Hızlı hesap yalnız kanatlarındır, gövde sayılmaz.", "The fast analysis is of the wings only, the body is not counted."),
        Standing::Stalled => l.t("Kopma açısının üstünde: hızlı hesap geçerli değil.", "Beyond stall: the fast analysis is not valid."),
        Standing::Tilted => l.t("Eğik veya kaymış kanat: hızlı hesap yaklaşık.", "Tilted or shifted wing: the fast analysis is approximate."),
        Standing::Ground => l.t("Hızlı hesap zemin etkisini saymaz.", "The fast analysis leaves out the ground."),
        Standing::Washed => l.t("Hızlı hesap pervanenin izini saymaz: kanadın izdeki kısmı için simülasyona bakın.", "The fast analysis of the wing leaves out the slipstream: for the part in it look at the simulation."),
        Standing::Absent | Standing::Moving | Standing::Good => return,
    };
    theme::note(ui, why);
}

/// Near hover there is no wind to divide by.
fn unit_note(app: &Studio, ui: &mut Ui) {
    if app.engine.pace.wind() < 0.999 {
        let (l, v) = (app.lang, app.engine.unit_speed());
        theme::note(ui, &l.digits(match l {
            Lang::Turkish => format!("Rüzgâr çok hafif: katsayılar V₀ = {v:.1} m/s ile, yani rotorun ürettiği akımın hızıyla hesaplanır."),
            Lang::English => format!("There is hardly any wind: the coefficients are taken over V₀ = {v:.1} m/s, the speed of the air that the rotor moves."),
        }));
    }
    if app.scene().is_led_by_rotor() {
        let (l, e) = (app.lang, &app.engine);
        let help = l.t("Rotor dışındaki cisimlere etki eden kuvvet, simülasyondan: nitel.", "The force on the bodies other than the rotor, from the simulation: qualitative.");
        theme::row(ui, l.t("Gövdede dikey kuvvet", "Vertical force on the body"), newtons_text(e.metrics.mean.x * e.coefficient_force())).on_hover_text(help);
        theme::row(ui, l.t("Gövdede sürükleme", "Drag of the body"), newtons_text(e.metrics.mean.y * e.coefficient_force())).on_hover_text(help);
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
        let wings_only = [&app.readout, &c.readout].iter().any(|r| r.standing == Standing::Bodies);
        let title = if wings_only { l.t("Hızlı hesap, yalnız kanatlar", "Fast analysis, wings only") } else { l.t("Hızlı hesap", "Fast analysis") };
        compared_rows(ui, l, title, theme::ACCENT, &rows).on_hover_text(l.t(
            "İkisi de aynı Reynolds sayısında, her birinin kendi ortalama veteriyle. Kanatların sürükleme farkı için buna bakın.",
            "Both at the same Reynolds number, each on its own mean chord. For the drag difference of wings look here.",
        ));
    }
    if let Some(t) = &simulated {
        let mut rows: Vec<Row> = vec![("CL", t.cl, coefficient)];
        rows.extend(t.cd.map(|c| ("CD", c, coefficient)));
        rows.push(("Cm", t.cm, |v| format!("{v:.3}")));
        let title = l.t("Simülasyon", "Simulation");
        compared_rows(ui, l, title, theme::WARNING, &rows).on_hover_text(l.t(
            "İki akışın ortalamaları. Fark, iki değerin dalgalanmasından küçükse belirsizdir. Kanatların simülasyon sürüklemesi burada yoktur: kanattan çok, burnun hücrelerin neresine geldiğine bağlıdır.",
            "Averages of both flows. A difference smaller than the fluctuation of the two is unclear. The simulated drag of wings is left out: it depends more on where the nose lies between the cells than on the wing.",
        ));
        if t.cd.is_none() && fast.is_none() && compare::same_reference(&app.engine, &c.pair.engine) {
            theme::note(ui, l.t("Sürükleme farkı bu ikisi için güvenilir değil.", "The drag difference is not reliable for these two."));
        }
    }
    if let Some(text) = compare::caveat(app) {
        theme::note(ui, text);
    }
}

/// A, B and the difference; the source is the title.
pub fn compared_rows(ui: &mut Ui, l: Lang, title: &str, color: Color32, rows: &[(&str, Compared, fn(f32) -> String)]) -> Response {
    // Left edges are for the name, right edges for the numbers.
    const COLUMNS: [f32; 3] = [0.40, 0.64, 1.0];
    const ROW: f32 = 17.0;
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), ROW * (rows.len() + 1) as f32 + 2.0), Sense::hover());
    let painter = ui.painter();
    let small = FontId::proportional(12.0);
    let place = |i: usize, column: f32| pos2(rect.left() + rect.width() * column, rect.top() + ROW * (i as f32 + 0.5));
    // The heads of the columns stand over the numbers of the first table only where there is room.
    let used = painter.text(place(0, 0.0), Align2::LEFT_CENTER, title, small.clone(), color).right();
    for (column, (head, color)) in COLUMNS.into_iter().zip([("A", theme::TEXT), ("B", theme::DESIGN_B), ("A − B", theme::MUTED)]) {
        let at = place(0, column);
        if at.x - 34.0 > used || column < 1.0 && at.x - 10.0 > used {
            painter.text(at, Align2::RIGHT_CENTER, head, small.clone(), color);
        }
    }
    let number = FontId::monospace(12.0);
    for (i, (name, c, write)) in rows.iter().enumerate() {
        let write = |v: f32| match write(v) {
            _ if !v.is_finite() => "–".to_string(),
            // No "-0.00".
            text if text.trim_start_matches(['-', '0', '.']).is_empty() => l.digits(text.trim_start_matches('-')),
            text => l.digits(text).replace('-', "−"),
        };
        painter.text(place(i + 1, 0.0), Align2::LEFT_CENTER, *name, small.clone(), theme::MUTED);
        painter.text(place(i + 1, COLUMNS[0]), Align2::RIGHT_CENTER, write(c.a), number.clone(), theme::TEXT);
        painter.text(place(i + 1, COLUMNS[1]), Align2::RIGHT_CENTER, write(c.b), number.clone(), theme::DESIGN_B);
        let (text, font, color) = match c.difference {
            Difference::Of(d) => (format!("{}{}", if d > 0.0 { "+" } else { "" }, write(d)), number.clone(), theme::TEXT),
            Difference::None => (l.t("aynı", "same").into(), small.clone(), theme::MUTED),
            Difference::Unclear => (l.t("fark belirsiz", "unclear").into(), small.clone(), theme::MUTED),
        };
        painter.text(place(i + 1, COLUMNS[2]), Align2::RIGHT_CENTER, text, font, color);
    }
    response
}

/// Shares of the drag that stands large above: (name, coefficient, colour).
type Shares = Vec<(&'static str, f32, Color32)>;

/// What the drag is made of. For the simulation friction is that of the wall law, and all the rest
/// counts as pressure; None while either is not a share of a drag.
fn drag_shares(fast: Option<&k3d_aero::wing::Coefficients>, simulated: (f32, Option<[f32; 2]>), l: Lang) -> Option<Shares> {
    let friction = (l.t("Sürtünme", "Friction"), theme::LATTICE_PROFILE);
    let shares: Shares = match (fast, simulated) {
        (Some(c), _) => vec![
            (friction.0, (c.cdv - c.cdp) as f32, friction.1),
            (l.t("Biçim", "Form"), c.cdp as f32, theme::MUTED),
            (l.t("İndüklenen", "Induced"), c.cdi as f32, theme::LATTICE_INDUCED),
        ],
        (None, (cd, Some([_, rub]))) => vec![(friction.0, rub, friction.1), (l.t("Basınç", "Pressure"), cd - rub, theme::MUTED)],
        _ => return None,
    };
    let whole: f32 = shares.iter().map(|s| s.1).sum();
    (whole > 1e-5 && shares.iter().all(|s| s.1 >= -1e-3 * whole)).then_some(shares)
}

/// One bar under the coefficients.
fn breakdown(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let e = &app.engine;
    let report = app.analysis.report.as_ref().filter(|_| app.readout.fast);
    let fast = report.and_then(|r| r.now.as_ref()).map(|n| &n.coef);
    if fast.is_none() && e.lift_trust() == LiftTrust::Coarse {
        return;
    }
    let Some(shares) = drag_shares(fast, (e.metrics.mean.y, e.drag_parts), l) else { return };
    let whole: f32 = shares.iter().map(|s| s.1).sum();
    let block = ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = 3.0;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 10.0;
            for (name, cd, color) in &shares {
                let text = format!("{name} {}", l.percent(100.0 * cd / whole, 0));
                ui.label(RichText::new(text).size(12.0).color(*color));
            }
        });
        let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 5.0), Sense::hover());
        let mut x = rect.left();
        for (_, cd, color) in &shares {
            let width = rect.width() * (cd / whole).clamp(0.0, 1.0);
            ui.painter().rect_filled(Rect::from_min_size(pos2(x, rect.top()), vec2((width - 1.0).max(0.0), rect.height())), 1.5, *color);
            x += width;
        }
    });
    let mut help = String::from(match fast {
        Some(_) => l.t("Hızlı hesabın sürüklemesinin payları.", "Shares of the drag of the fast analysis."),
        None => l.t(
            "Simülasyon sürüklemesinin payları. Sürtünme duvar yasasından toplanır; geri kalanın hepsi basınca yazılır, kaba ızgaranın eklediği yapay direnç de bunun içindedir.",
            "Shares of the simulated drag. Friction is summed from the wall law; all the rest counts as pressure, with the artificial drag that the coarse grid adds.",
        ),
    });
    for (name, cd, _) in &shares {
        help += &format!("\n{name}: {cd:.4}");
    }
    if let (None, Some([pressure, _])) = (fast, e.drag_parts) {
        help += &format!("\n{}: {pressure:.4}", l.t("Yalnız yüzey basıncından", "From the pressure on the walls alone"));
    }
    block.response.on_hover_text(l.digits(help));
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
        ui.label(RichText::new(theme::digits(ui.ctx(), number.0)).size(30.0).color(number.1));
        ui.label(RichText::new(source.0).size(12.0).color(source.1));
        for line in small {
            ui.label(RichText::new(theme::digits(ui.ctx(), line)).size(12.0).color(theme::MUTED));
        }
    });
    block.response.on_hover_text(help);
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

fn details(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let m = app.engine.metrics.mean;
    let is_wing = app.engine.reference.is_some_and(|r| r.is_wing);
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
    let about = if is_wing {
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
    if let Some(caught) = app.engine.render.caught() {
        let value = caught.efficiency().map_or("–".into(), |e| l.percent(100.0 * e, 0));
        theme::row(ui, l.t("Toplama verimi", "Catch efficiency"), value).on_hover_text(l.t(
            "Modele doğru gelen yağmur ve tozun yüzeye çarpan payı. Yüzde 100: hiç sapmadan uçsalardı çarpacak olanların hepsi. Model hareket ederken sayılmaz.",
            "Share of the rain and dust flying towards the model that strikes it. 100 per cent: all that would, if nothing turned them aside. Not counted while the model moves.",
        ));
    }
    if is_wing {
        flow_state(ui, app.engine.metrics.flow, l);
    }
}

/// Means something for wings only: a blunt body always has a dead zone behind it.
fn flow_state(ui: &mut Ui, state: FlowState, l: Lang) {
    let (state, color) = match state {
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

fn plot(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let followed = app.engine.render.track().is_some() || app.plot == Plot::Way;
    ui.horizontal_wrapped(|ui| {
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
        if followed && theme::toggle(ui, app.plot == Plot::Way, l.t("İzlenen parçacık", "Followed particle")).clicked() {
            app.plot = Plot::Way;
        }
    });
    let waiting = l.t("Akışın dengelenmesi bekleniyor", "Waiting for the flow to settle");
    let polar = &app.engine.metrics.polar;
    let beside = app.compare.as_ref().map(|c| &c.pair.engine);
    let points = |e: &crate::engine::Engine, f: fn((&i32, &crate::metrics::PolarPoint)) -> [f32; 2]| e.metrics.polar.iter().map(f).collect::<Vec<_>>();
    // Below the curves of A, and pale.
    let pale = |name, points, dots, color: Color32| {
        let strength = if color == theme::DESIGN_B { 0.75 } else { 0.5 };
        Series { name, points, dots, color: color.gamma_multiply(strength) }
    };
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
        Plot::Polar => {
            let points = polar.iter().map(|(alpha, p)| [*alpha as f32, p.cl]).collect();
            Chart {
                x_label: l.t("CL, hücum açısına göre (°), simülasyon", "CL against angle of attack (°), simulation"),
                x_short: "α",
                series: vec![Series { name: "CL", points, dots: true, color: SERIES[0] }],
                empty: waiting,
                from_zero: true,
                clip_spikes: false,
                ..Default::default()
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
                ..Default::default()
            }
        }
        Plot::Span => span_chart(app),
        Plot::Way => way_chart(app),
    };
    let shared = |b: &crate::engine::Engine| app.plot == Plot::Way || compare::same_reference(&app.engine, b);
    if let Some(b) = beside.filter(|b| shared(b)) {
        let own = match app.plot {
            // Time in passages of the chord of A, so that both curves run in the same wind.
            Plot::History => {
                let stretch = b.chord() / app.engine.chord();
                let line = |i: usize| b.metrics.history.iter().map(|p| [p[0] * stretch, p[i]]).collect::<Vec<_>>();
                vec![pale("B", line(1), false, SERIES[0]), pale("", line(2), false, SERIES[1])]
            }
            Plot::Polar => vec![pale("B", points(b, |(a, p)| [*a as f32, p.cl]), true, theme::DESIGN_B)],
            Plot::DragPolar => vec![pale("B", points(b, |(_, p)| [p.cd, p.cl]), true, theme::DESIGN_B)],
            Plot::Span => {
                let mut s = span_series(b, l);
                s.truncate(1);
                s.into_iter().map(|s| pale("B", s.points, false, theme::DESIGN_B)).collect()
            }
            Plot::Way => b.render.track().map(|t| pale("B", way(&t.heavy, nose(b), app.engine.chord(), |p| p.speed), false, way_color(0))).into_iter().collect(),
        };
        let first = chart.series.len();
        chart.series.extend(own);
        // Drawn first, named last.
        chart.series.rotate_left(first);
    }
    plots::show(ui, &chart);
    sweep_button(app, ui);
}

/// Foremost x of the model.
fn nose(e: &crate::engine::Engine) -> f32 {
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

/// Lift along the span next to an ellipse with the same total.
fn span_series(engine: &crate::engine::Engine, l: Lang) -> Vec<Series<'static>> {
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
    series
}

fn span_chart(app: &Studio) -> Chart<'_> {
    let l = app.lang;
    Chart {
        x_label: l.t("Birim açıklıkta kaldırma, z boyunca, simülasyon", "Lift per unit span along z, simulation"),
        x_short: "z",
        series: span_series(&app.engine, l),
        empty: l.t("Ölçüm bekleniyor", "Waiting for data"),
        from_zero: true,
        clip_spikes: false,
        ..Default::default()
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

/// The Reynolds number of the tunnel and that of the real thing, and one button to bring the
/// tunnel to it.
fn reynolds(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let (tunnel, real) = (app.engine.effective_re(), app.analysis.settings.re());
    theme::row(ui, l.t("Tünelin Re sayısı", "Re of the tunnel"), grouped(tunnel)).on_hover_text(l.t(
        "Akış simülasyonunun Reynolds sayısı. Simülasyondan gelen her değer bu sayıdadır.",
        "Reynolds number of the flow simulation. Every value of the simulation is at this number.",
    ));
    let led = app.scene().is_led_by_rotor();
    if led {
        // The blades have their own numbers in the analysis, and in hover there is no other.
        return real_size(app, ui);
    }
    let name = if is_wing(app) { l.t("Gerçek uçağın Re sayısı", "Re of the real aircraft") } else { l.t("Gerçek boyutta Re", "Re at full size") };
    theme::row(ui, name, grouped(real)).on_hover_text(l.t(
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
    let title = l.t("Gerçek boyut ve hız", "Real size and speed");
    theme::foldout(ui, title, |ui| {
        real_size(app, ui);
        let s = app.analysis.settings;
        if let Some(r) = app.engine.reference {
            let area = r.area * (s.chord_m / r.chord).powi(2);
            let newtons = 0.5 * AIR_DENSITY * s.speed.powi(2) * area * app.engine.metrics.mean.x;
            theme::row(ui, l.t("Kaldırma, simülasyon", "Lift, simulation"), newtons_text(newtons))
                .on_hover_text(l.t("Simülasyonun CL değeriyle", "With the CL of the simulation"));
        }
        theme::note(ui, l.t("Deniz seviyesinde hava", "Air at sea level"));
    });
}

fn is_wing(app: &Studio) -> bool {
    app.engine.reference.is_some_and(|r| r.is_wing)
}

/// Chord and speed of the real aircraft, the only place where they are kept, and the span that
/// follows. Also in the analysis window.
pub fn real_size(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let wing = is_wing(app);
    let led = app.scene().is_led_by_rotor();
    let s = &mut app.analysis.settings;
    if led {
        // The size is that of the rotor, which has fields of its own.
        theme::slider(ui, l.t("Uçuş hızı", "Flight speed"), &mut s.speed, 0.0..=150.0, Unit { suffix: " m/s", decimals: 1, logarithmic: false });
        return drop(theme::note(ui, l.t("0: pervane yerinde duruyor, helikopter askıda.", "0: the propeller stands, the helicopter hovers.")));
    }
    let name = if wing { l.t("Ort. veter", "Mean chord") } else { l.t("Uzunluk", "Length") };
    theme::slider(ui, name, &mut s.chord_m, 0.05..=10.0, Unit { suffix: " m", ..LOG });
    theme::slider(ui, l.t("Hız", "Speed"), &mut s.speed, 2.0..=150.0, Unit { suffix: " m/s", decimals: 1, logarithmic: true });
    if let Some(r) = app.engine.reference.filter(|r| r.is_wing) {
        let metres = s.chord_m / r.chord;
        theme::row(ui, l.t("Açıklık", "Span"), format!("{:.2} m", r.span * metres));
    }
}

pub fn newtons_text(newtons: f32) -> String {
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
    fn the_shares_add_up_to_the_drag() {
        let shares = |fast, simulated| drag_shares(fast, simulated, Lang::English);
        let wing = k3d_aero::wing::Coefficients { cdi: 0.010, cdv: 0.008, cdp: 0.002, cd: 0.018, ..Default::default() };
        let s = shares(Some(&wing), (0.05, Some([0.02, 0.01]))).unwrap();
        assert_eq!(s.iter().map(|s| s.0).collect::<Vec<_>>(), ["Friction", "Form", "Induced"]);
        assert!((s.iter().map(|s| s.1).sum::<f32>() - 0.018).abs() < 1e-6 && (s[0].1 - 0.006).abs() < 1e-6);
        // A car: what is not friction is pressure, whatever the integral over the walls says.
        let s = shares(None, (0.4, Some([0.27, 0.04]))).unwrap();
        assert!(s.len() == 2 && (s[0].1 - 0.04).abs() < 1e-6 && (s[1].1 - 0.36).abs() < 1e-6);
        // Nothing to divide: no friction yet, a drag below it, thrust, a broken flow.
        for simulated in [(0.4, None), (0.03, Some([0.0, 0.04])), (-0.1, Some([0.0, 0.04])), (f32::NAN, Some([0.0, 0.04]))] {
            assert!(shares(None, simulated).is_none(), "{simulated:?}");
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
