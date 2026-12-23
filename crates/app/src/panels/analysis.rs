//! The analysis window: sections, wing, span loads and stability, next to what the flow
//! simulation measures.

use crate::{
    analysis::{Report, SectionReport},
    app::Studio,
    export::Table,
    i18n::Lang,
    plots::{self, Chart, Series},
    theme::{self, LOG, PLAIN, SERIES, Unit},
};
use eframe::egui::*;
use k3d_aero::{foil::Solution, wing::Kind};

#[derive(Clone, Copy, PartialEq, Default)]
pub enum Page {
    #[default]
    Wing,
    Section,
    Span,
    Stability,
}

const SIDE: f32 = 236.0;

pub fn show(app: &mut Studio, ctx: &Context) {
    if !app.panels.analysis {
        return;
    }
    let l = app.lang;
    let mut open = true;
    Window::new(l.t("Analiz", "Analysis"))
        .id(Id::unique("analysis"))
        .open(&mut open)
        .default_pos([310.0, 100.0])
        .default_size([980.0, 640.0])
        .min_size([720.0, 420.0])
        .collapsible(true)
        .show(ctx, |ui| {
            Panel::left("analysis settings").exact_size(SIDE).resizable(false).show(ui, |ui| {
                ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| settings(app, ui));
            });
            CentralPanel::default().show(ui, |ui| {
                ui.horizontal(|ui| {
                    for (page, name) in [
                        (Page::Wing, l.t("Kanat", "Wing")),
                        (Page::Section, l.t("Kesit", "Section")),
                        (Page::Span, l.t("Açıklık dağılımı", "Span loads")),
                        (Page::Stability, l.t("Stabilite", "Stability")),
                    ] {
                        if theme::toggle(ui, app.analysis_page == page, name).clicked() {
                            app.analysis_page = page;
                        }
                    }
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| export_menu(app, ui));
                });
                ui.separator();
                ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    let Some(report) = &app.analysis.report else {
                        theme::note(ui, waiting(app, l));
                        return;
                    };
                    match app.analysis_page {
                        Page::Wing => wing(app, report, ui),
                        Page::Section => section(report, ui, l),
                        Page::Span => span(app, report, ui),
                        Page::Stability => stability(report, ui, l),
                    }
                });
            });
        });
    app.panels.analysis = open;
}

fn export_menu(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let ready = app.analysis.report.is_some();
    let name = l.t("Dışa aktar", "Export");
    let menu = ui.add_enabled_ui(ready, |ui| {
        ui.menu_button(name, |ui| {
            ui.set_min_width(230.0);
            for table in Table::ALL {
                let (name, help) = match table {
                    Table::WingPolar => (l.t("Kanat poları, CSV…", "Wing polar, CSV…"), l.t("α, CL, CD, CDi, CDv, Cm, L/D", "α, CL, CD, CDi, CDv, Cm, L/D")),
                    Table::Span => (l.t("Açıklık dağılımı, CSV…", "Span loads, CSV…"), l.t("Şu anki hücum açısında", "At the present angle of attack")),
                    Table::SectionPolars => (l.t("Kesit polarları, CSV…", "Section polars, CSV…"), l.t("Tüm Reynolds sayıları tek dosyada", "All Reynolds numbers in one file")),
                    Table::SectionTexts => (
                        l.t("Kesit polarları, XFOIL/XFLR5…", "Section polars, XFOIL/XFLR5…"),
                        l.t("Seçilen klasöre her Reynolds sayısı için bir metin dosyası", "One text file per Reynolds number, in a folder of your choice"),
                    ),
                };
                if theme::button(ui, name).on_hover_text(help).clicked() {
                    ui.close();
                    app.export_analysis(table);
                }
            }
        })
    });
    theme::mark(ui, name, menu.response.rect);
}

fn waiting(app: &Studio, l: Lang) -> &'static str {
    match &app.analysis.error {
        Some(e) if e == "no wing" => l.t("Bu sahnede kanat yok; analiz yalnız kanatlar içindir.", "There is no wing in this scene; the analysis is for wings only."),
        Some(_) => l.t("Bu kesit veya kanat için çözüm bulunamadı.", "No solution was found for this section or wing."),
        None => l.t("Hesaplanıyor…", "Calculating…"),
    }
}

fn settings(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.spacing_mut().item_spacing.y = 5.0;
    theme::caption(ui, l.t("Koşullar", "Conditions"));
    let unit = Unit { suffix: "", decimals: 0, logarithmic: true };
    if theme::slider(ui, "Reynolds", &mut app.engine.re, 2.0e4..=1.0e7, unit) {
        app.flow_conditions_changed();
    }
    let s = &mut app.analysis.settings;
    let help = l.t(
        "Laminer akışın türbülansa dönmesi için gereken büyüme. 9 sakin tünel, 11-13 planör, 4-5 türbülanslı hava.",
        "Growth of disturbances until transition. 9 is a quiet tunnel, 11-13 a sailplane, 4-5 turbulent air.",
    );
    ui.scope(|ui| theme::slider(ui, "Ncrit", &mut s.ncrit, 1.0..=14.0, PLAIN)).response.on_hover_text(help);
    let help = l.t("Bu noktada akış türbülansa zorlanır; 1 = serbest geçiş.", "The flow is tripped here; 1 = free transition.");
    ui.scope(|ui| theme::slider(ui, l.t("Geçiş, x/c", "Trip, x/c"), &mut s.trip, 0.02..=1.0, PLAIN)).response.on_hover_text(help);
    theme::caption(ui, l.t("Gerçek uçak", "Real airplane"));
    theme::slider(ui, l.t("Veter, m", "Chord, m"), &mut s.chord_m, 0.05..=10.0, LOG);
    theme::slider(ui, l.t("Hız, m/s", "Speed, m/s"), &mut s.speed, 2.0..=150.0, LOG);
    theme::checkbox(ui, &mut s.stability, l.t("Denge ve stabilite", "Trim and stability"));
    if s.stability {
        theme::slider(ui, l.t("Kütle, kg", "Mass, kg"), &mut s.mass, 0.05..=50000.0, LOG);
        theme::slider(ui, l.t("Ağırlık m., %", "C. of g., %"), &mut s.cg, -20.0..=120.0, PLAIN);
    }
    lattice_switches(&mut app.engine.view.lattice, ui, l);
    ui.separator();
    let Some(r) = &app.analysis.report else { return };
    if let Some(now) = &r.now {
        theme::caption(ui, &format!("α = {:.1}°", r.request.alpha));
        let (c, d) = (now.coef, now.derived(&r.plane));
        let row = |ui: &mut Ui, name: &str, text: String| {
            theme::row(ui, name, text);
        };
        row(ui, "CL", format!("{:.3}", c.cl));
        row(ui, l.t("CD, toplam", "CD, total"), format!("{:.4}", c.cd));
        row(ui, l.t("  indüklenen", "  induced"), format!("{:.4}", c.cdi));
        row(ui, l.t("  profil", "  profile"), format!("{:.4}", c.cdv));
        row(ui, "L/D", format!("{:.1}", d.lift_to_drag));
        row(ui, "Cm", format!("{:+.3}", c.cm));
        row(ui, l.t("Açıklık verimi e", "Span efficiency e"), format!("{:.2}", d.efficiency));
        row(ui, l.t("Kök momenti", "Root bending"), format!("{:.1} N·m", now.root_bending));
        row(ui, l.t("Kaldırma", "Lift"), format!("{:.1} N", 0.5 * now.flight.rho * now.flight.speed.powi(2) * r.plane.reference.area * c.cl));
    }
    if let Some((np, margin)) = r.neutral {
        theme::row(ui, l.t("Nötr nokta", "Neutral point"), format!("{np:.0} %"));
        theme::row(ui, l.t("Statik marj", "Static margin"), format!("{margin:+.0} %"));
    }
    if let Some(a) = r.first_stall {
        theme::row(ui, l.t("İlk kopma", "First stall"), format!("α ≈ {a:.0}°"));
    }
    ui.separator();
    if r.ignores_bodies {
        ui.label(RichText::new(l.t("Gövde ve diğer cisimler hesaba katılmaz.", "Bodies other than wings are left out.")).size(12.0).color(theme::WARNING));
    }
    theme::note(ui, l.t(
        "Panel yöntemi, sınır tabaka ve girdap ağı. Tutunmuş akışta güvenilirdir; perdövites sonrası yaklaşıktır.",
        "Panel method, boundary layers and vortex lattice. Reliable in attached flow, approximate beyond stall.",
    ));
    theme::note(ui, &format!("{:.0} ms{}", r.milliseconds, if app.analysis.is_busy() { " …" } else { "" }));
}

/// What of the results is drawn on the wing itself. Also in the layers tab.
pub fn lattice_switches(on: &mut k3d_render::Lattice, ui: &mut Ui, l: Lang) {
    theme::caption(ui, l.t("Hızlı hesap, kanat üzerinde", "Fast analysis on the wing"));
    for (on, name, help) in [
        (
            &mut on.loads,
            l.t("Panel yükleri", "Panel loads"),
            l.t(
                "Üst ve alt yüzey arasındaki basınç farkı, ortalama yüzeyde. Kanat saydamlaşır.",
                "Pressure difference between upper and lower side, on the mean surface. The wing turns to glass.",
            ),
        ),
        (
            &mut on.forces,
            l.t("Toplam kuvvetler", "Total forces"),
            l.t("Basınç merkezinde kaldırma ve sürükleme okları.", "Arrows of lift and drag at the centre of pressure."),
        ),
        (
            &mut on.span,
            l.t("Açıklık dağılımları", "Span distributions"),
            l.t(
                "Kanadın üstünde kaldırma, arkasında indüklenen sürükleme ve onun üstüne eklenmiş profil sürüklemesi.",
                "Lift above the wing; induced drag behind it, with profile drag added to it.",
            ),
        ),
        (
            &mut on.downwash,
            l.t("Aşağı akım", "Downwash"),
            l.t("Kanadın, arkasındaki havayı ittiği yön ve miktar.", "How far and which way the wing pushes the air behind it."),
        ),
        (
            &mut on.transition,
            l.t("Türbülansa geçiş", "Transition"),
            l.t("Üst yüzeyde düz, alt yüzeyde kesik çizgi.", "A full line on the upper surface, a broken one on the lower."),
        ),
        (
            &mut on.points,
            l.t("Denge noktaları", "Balance points"),
            l.t(
                "Basınç merkezi ve nötr nokta; denge ve stabilite açıksa ağırlık merkezi.",
                "Centre of pressure and neutral point; with trim and stability on also the centre of gravity.",
            ),
        ),
    ] {
        theme::checkbox(ui, on, name).on_hover_text(help);
    }
}

fn chart(ui: &mut Ui, title: &str, x: (&str, &str), series: Vec<Series>, from_zero: bool) {
    ui.label(RichText::new(title).size(13.0).strong());
    // The friction at the nose would flatten everything behind it.
    let clip_spikes = title.contains("Cf");
    plots::show(ui, &Chart { x_label: x.0, x_short: x.1, series, empty: "–", from_zero, clip_spikes });
}

fn series<'a>(name: &'a str, color: Color32, points: impl Iterator<Item = (f64, f64)>) -> Series<'a> {
    Series { name, points: points.map(|(x, y)| [x as f32, y as f32]).collect(), dots: false, color }
}

fn wing(app: &Studio, r: &Report, ui: &mut Ui) {
    let l = app.lang;
    let alpha = (l.t("Hücum açısı, °", "Angle of attack, °"), "α");
    let (all, alone) = (l.t("girdap ağı", "vortex lattice"), l.t("kaldırma çizgisi", "lifting line"));
    let attached = || r.attached();
    let line = || r.line.iter().filter(|p| p.converged);
    let measured = &app.engine.metrics.polar;
    let simulated = |f: &dyn Fn(&crate::metrics::PolarPoint) -> f32| Series {
        name: l.t("simülasyon", "simulation"),
        points: measured.iter().map(|(a, p)| [*a as f32, f(p)]).collect(),
        dots: true,
        color: SERIES[2],
    };
    ui.columns(2, |c| {
        let mut s = vec![series(all, SERIES[0], attached().map(|p| (p.flight.alpha, p.coef.cl)))];
        s.push(series(alone, SERIES[1], line().map(|p| (p.flight.alpha, p.cl))));
        s.push(simulated(&|p| p.cl));
        chart(&mut c[0], "CL – α", alpha, s, false);
        let s = vec![
            series(all, SERIES[0], attached().map(|p| (p.coef.cd, p.coef.cl))),
            series(alone, SERIES[1], line().map(|p| (p.cd, p.cl))),
        ];
        chart(&mut c[1], "CL – CD", ("CD", "CD"), s, false);
        let s = vec![
            series(all, SERIES[0], attached().map(|p| (p.flight.alpha, p.coef.cl / p.coef.cd))),
            series(alone, SERIES[1], line().map(|p| (p.flight.alpha, p.cl / p.cd))),
        ];
        chart(&mut c[0], "L/D – α", alpha, s, false);
        let mut s = vec![series(all, SERIES[0], attached().map(|p| (p.flight.alpha, p.coef.cm)))];
        s.push(simulated(&|p| p.cm));
        chart(&mut c[1], "Cm – α", alpha, s, false);
        let s = vec![
            series(l.t("toplam", "total"), SERIES[0], attached().map(|p| (p.coef.cl, p.coef.cd))),
            series(l.t("indüklenen", "induced"), SERIES[1], attached().map(|p| (p.coef.cl, p.coef.cdi))),
            series(l.t("profil", "profile"), SERIES[2], attached().map(|p| (p.coef.cl, p.coef.cdv))),
        ];
        chart(&mut c[0], l.t("Sürükleme dökümü", "Drag build-up"), ("CL", "CL"), s, true);
        let s = vec![series(all, SERIES[0], attached().filter(|p| p.coef.cl > 0.0).map(|p| (p.flight.alpha, p.coef.cl.powf(1.5) / p.coef.cd)))];
        chart(&mut c[1], l.t("CL^1,5/CD (en az çökme)", "CL^1.5/CD (minimum sink)"), alpha, s, true);
    });
}

fn section(r: &Report, ui: &mut Ui, l: Lang) {
    let alpha = (l.t("Hücum açısı, °", "Angle of attack, °"), "α");
    let Some(root) = r.sections.first() else { return };
    if let Some(d) = &r.detail {
        pressure(ui, root, d, l);
        ui.columns(2, |c| {
            let side = |k: usize, f: &dyn Fn(usize) -> f64| {
                let s = &d.sides[k];
                (0..s.x.len()).map(|i| (s.x[i], f(i))).collect::<Vec<_>>().into_iter()
            };
            let names = [l.t("üst", "upper"), l.t("alt", "lower")];
            let s = (0..2).map(|k| series(names[k], SERIES[k], side(k, &|i| d.sides[k].cf[i] * 1000.0))).collect();
            chart(&mut c[0], l.t("Yüzey sürtünmesi, 1000 Cf", "Skin friction, 1000 Cf"), ("x/c", "x"), s, true);
            let s = (0..2).map(|k| series(names[k], SERIES[k], side(k, &|i| d.sides[k].h[i]))).collect();
            chart(&mut c[1], l.t("Biçim parametresi H", "Shape parameter H"), ("x/c", "x"), s, true);
        });
    }
    for s in &r.sections {
        let f = s.foil.facts();
        ui.separator();
        ui.label(RichText::new(format!(
            "{}   {} {:.1} % @ {:.0} %   {} {:.1} % @ {:.0} %",
            s.name,
            l.t("kalınlık", "thickness"), f.thickness * 100.0, f.thickness_x * 100.0,
            l.t("kamburluk", "camber"), f.camber * 100.0, f.camber_x * 100.0,
        )).strong());
        let names: Vec<String> = s.polars.iter().map(|p| format!("Re {}", short(p.conditions.re))).collect();
        let lines = |f: &dyn Fn(&k3d_aero::foil::Point) -> (f64, f64)| -> Vec<Series> {
            s.polars.iter().zip(&names).enumerate().map(|(i, (p, n))| series(n, shade(i, s.polars.len()), p.points.iter().map(f))).collect()
        };
        ui.columns(2, |c| {
            chart(&mut c[0], "cl – α", alpha, lines(&|p| (p.alpha, p.cl)), false);
            chart(&mut c[1], "cl – cd", ("cd", "cd"), lines(&|p| (p.cd, p.cl)), false);
            chart(&mut c[0], "cm – α", alpha, lines(&|p| (p.alpha, p.cm)), false);
            chart(&mut c[1], l.t("Üst yüzeyde geçiş, x/c", "Upper transition, x/c"), alpha, lines(&|p| (p.alpha, p.xtr[0])), true);
        });
    }
}

/// From blue at the lowest to orange at the highest Reynolds number.
fn shade(i: usize, n: usize) -> Color32 {
    SERIES[0].lerp_to_gamma(SERIES[1], i as f32 / (n.max(2) - 1) as f32)
}

fn short(re: f64) -> String {
    if re >= 9.95e5 { format!("{:.1}M", re / 1e6) } else { format!("{:.0}k", re / 1e3) }
}

/// Pressure along the chord, suction upwards, over the section with its displacement thickness.
fn pressure(ui: &mut Ui, root: &SectionReport, d: &Solution, l: Lang) {
    let p = &d.point;
    ui.label(RichText::new(format!(
        "{}   α {:.1}°   cl {:.3}   cd {:.5}   cm {:+.3}   {} {:.0} % / {:.0} %",
        root.name, p.alpha, p.cl, p.cd, p.cm, l.t("geçiş", "transition"), p.xtr[0] * 100.0, p.xtr[1] * 100.0,
    )).strong());
    let xy = |cp: &[f64]| d.x.iter().zip(cp).map(|(x, c)| (*x, -*c)).collect::<Vec<_>>().into_iter();
    let s = vec![
        series(l.t("sürtünmesiz", "inviscid"), theme::MUTED, xy(&d.cp_inviscid)),
        series(l.t("sınır tabakayla", "viscous"), SERIES[0], xy(&d.cp)),
    ];
    chart(ui, "−Cp", ("x/c", "x"), s, false);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 150.0), Sense::hover());
    // Lined up with the chart above, turned to the wind.
    let scale = (rect.width() - 54.0).min(460.0);
    let (sin, cos) = (-p.alpha.to_radians() as f32).sin_cos();
    let place = |x: f64, y: f64| {
        let (x, y) = (x as f32 - 0.5, y as f32);
        pos2(rect.center().x + (x * cos - y * sin) * scale, rect.center().y - (x * sin + y * cos) * scale)
    };
    let painter = ui.painter_at(rect);
    let outline: Vec<Pos2> = d.x.iter().zip(&d.y).map(|(x, y)| place(*x, *y)).collect();
    painter.add(Shape::closed_line(outline, Stroke::new(1.6, theme::TEXT)));
    for (k, side) in d.sides.iter().enumerate() {
        let n = side.x.len();
        let edge: Vec<(Pos2, bool)> = (0..n)
            .map(|i| {
                let (a, b) = (i.saturating_sub(1), (i + 1).min(n - 1));
                let (tx, ty) = (side.x[b] - side.x[a], side.y[b] - side.y[a]);
                let length = tx.hypot(ty).max(1e-9);
                // Outwards: to the left of the path on the upper side, to the right below.
                let out = if k == 0 { 1.0 } else { -1.0 } * side.delta_star[i] / length;
                (place(side.x[i] - ty * out, side.y[i] + tx * out), side.x[i] > side.xtr)
            })
            .collect();
        for w in edge.windows(2) {
            painter.line_segment([w[0].0, w[1].0], Stroke::new(1.4, if w[1].1 { SERIES[1] } else { SERIES[0] }));
        }
    }
    theme::note(ui, l.t("Çizgi: sınır tabakanın yer değiştirme kalınlığı; mavi laminer, turuncu türbülanslı.", "Line: displacement thickness of the boundary layer; blue laminar, orange turbulent."));
}

fn span(app: &Studio, r: &Report, ui: &mut Ui) {
    let l = app.lang;
    let Some(now) = &r.now else { return };
    let z = (l.t("Açıklık boyunca, m", "Along the span, m"), "z");
    let names: Vec<&str> = r.plane.surfaces.iter().map(|s| l.name(&s.name)).collect();
    // Strips come surface by surface; a mirrored one continues on the other side.
    let lines = |f: &dyn Fn(&k3d_aero::wing::Strip) -> f64| -> Vec<Series> {
        let flat = r.plane.surfaces.iter().enumerate().filter(|(_, s)| s.kind != Kind::Fin);
        flat.map(|(i, _)| {
            let mut points: Vec<(f64, f64)> = now.strips.iter().filter(|s| s.surface == i).map(|s| (s.at[2], f(s))).collect();
            points.sort_by(|a, b| a.0.total_cmp(&b.0));
            series(names[i], SERIES[i % SERIES.len()], points.into_iter())
        })
        .collect()
    };
    ui.columns(2, |c| {
        chart(&mut c[0], l.t("Yerel cl", "Local cl"), z, lines(&|s| s.cl), true);
        chart(&mut c[1], l.t("Yük, cl · c / c̄", "Load, cl · c / c̄"), z, lines(&|s| s.cl * s.chord / r.plane.reference.chord), true);
        chart(&mut c[0], l.t("İndüklenen açı, °", "Induced angle, °"), z, lines(&|s| s.alpha_i), true);
        chart(&mut c[1], l.t("Eğilme momenti, N·m", "Bending moment, N·m"), z, lines(&|s| s.bending), true);
        chart(&mut c[0], l.t("Profil sürüklemesi cd", "Profile drag cd"), z, lines(&|s| s.cd), true);
        chart(&mut c[1], l.t("Üst yüzeyde geçiş, x/c", "Upper transition, x/c"), z, lines(&|s| s.xtr[0]), true);
    });
    let stalled = now.strips.iter().filter(|s| s.beyond_clmax).count();
    if stalled > 0 {
        let text = format!(
            "{} {:.0} %",
            l.t("Kesitinin taşıyabileceğinden fazla kaldırma istenen şerit:", "Strips asked for more lift than their section can give:"),
            100.0 * stalled as f32 / now.strips.len() as f32
        );
        ui.label(RichText::new(text).color(theme::WARNING));
    }
}

fn stability(r: &Report, ui: &mut Ui, l: Lang) {
    let (trim, s) = match &r.stability {
        None => {
            theme::note(ui, l.t(
                "Solda \"Denge ve stabilite\"yi açın, kütleyi ve ağırlık merkezini girin.",
                "Turn on \"Trim and stability\" on the left and enter mass and centre of gravity.",
            ));
            return;
        }
        Some(Err(_)) => {
            theme::note(ui, l.t(
                "Bu kütle ve ağırlık merkeziyle dengeli düz uçuş bulunamadı. Kuyruksuz bir kanatta ağırlık merkezi nötr noktanın önünde olmalı ve kesit burun yukarı moment vermelidir.",
                "No balanced level flight was found for this mass and centre of gravity. A wing without a tail needs its centre of gravity ahead of the neutral point and a section with a nose-up moment.",
            ));
            return;
        }
        Some(Ok(v)) => v,
    };
    theme::caption(ui, l.t("Düz uçuşta denge", "Balanced level flight"));
    let deflection = trim.deflection.map_or(String::new(), |d| format!("   {} {d:+.1}°", l.t("irtifa dümeni", "elevator")));
    ui.label(format!("α {:.2}°   {:.1} m/s   CL {:.3}{deflection}", trim.flight.alpha, trim.flight.speed, trim.result.coef.cl));
    theme::caption(ui, l.t("Uçuş modları", "Flight modes"));
    Grid::new("modes").num_columns(6).spacing([22.0, 6.0]).striped(true).show(ui, |ui| {
        for h in [
            l.t("Mod", "Mode"),
            l.t("Kök, 1/s", "Root, 1/s"),
            l.t("Frekans, Hz", "Frequency, Hz"),
            l.t("Sönüm", "Damping"),
            l.t("Yarıya inme / ikiye katlanma", "Time to half / double"),
            "",
        ] {
            ui.label(RichText::new(h).size(12.0).color(theme::MUTED));
        }
        ui.end_row();
        for m in &s.modes {
            ui.label(mode_name(&m.name, l));
            let im = if m.root.im.abs() > 1e-9 { format!(" ± {:.2}i", m.root.im.abs()) } else { String::new() };
            ui.monospace(format!("{:+.3}{im}", m.root.re));
            ui.monospace(if m.frequency > 0.0 { format!("{:.2}", m.frequency) } else { "–".into() });
            ui.monospace(if m.frequency > 0.0 { format!("{:.2}", m.damping) } else { "–".into() });
            let stable = m.root.re <= 0.0;
            let time = if stable { m.time_to_half } else { m.time_to_double };
            ui.monospace(time.map_or("–".into(), |t| format!("{t:.2} s")));
            let (text, color) = if stable { (l.t("kararlı", "stable"), theme::TEXT) } else { (l.t("kararsız", "unstable"), theme::WARNING) };
            ui.label(RichText::new(text).color(color));
            ui.end_row();
        }
    });
    let d = &s.derivatives;
    theme::caption(ui, l.t("Türevler, 1/rad", "Derivatives, 1/rad"));
    Grid::new("derivatives").num_columns(6).spacing([22.0, 5.0]).show(ui, |ui| {
        for row in [
            [("CLα", d.cl_alpha), ("Cmα", d.cm_alpha), ("CDα", d.cd_alpha)],
            [("CLq", d.cl_q), ("Cmq", d.cm_q), ("CYβ", d.cy_beta)],
            [("Clβ", d.croll_beta), ("Cnβ", d.cn_beta), ("Clp", d.croll_p)],
            [("Cnp", d.cn_p), ("Clr", d.croll_r), ("Cnr", d.cn_r)],
        ] {
            for (name, value) in row {
                ui.label(name);
                ui.monospace(format!("{value:+.3}"));
            }
            ui.end_row();
        }
    });
    responses(s, ui, l);
    theme::note(ui, l.t(
        "Eylemsizlikler benzer uçakların ortalama oranlarından tahmin edilir; gövde ve motor yoktur. Modlar bu yüzden yaklaşıktır.",
        "Inertias are guessed from the usual proportions of similar airplanes, without fuselage or engine, so the modes are approximate.",
    ));
}

fn mode_name(name: &str, l: Lang) -> &str {
    match name {
        "phugoid" => l.t("Fugoid", "Phugoid"),
        "short period" => l.t("Kısa periyot", "Short period"),
        "dutch roll" => "Dutch roll",
        "roll" => l.t("Yatış", "Roll"),
        "spiral" => l.t("Spiral", "Spiral"),
        other => other,
    }
}

/// What the airplane does after a small push.
fn responses(s: &k3d_aero::wing::Stability, ui: &mut Ui, l: Lang) {
    let time = (l.t("Zaman, s", "Time, s"), "t");
    let push = 1f64.to_radians();
    ui.add_space(6.0);
    ui.columns(2, |c| {
        // Longitudinal state: u, w, q, theta; lateral: v, p, r, phi.
        let v = s.flight.speed;
        let run = s.longitudinal.response([0.0, push * v, 0.0, 0.0], None, 0.02, 12.0);
        let lines = vec![
            series("α", SERIES[0], run.iter().map(|(t, x)| (*t, (x[1] / v).to_degrees()))),
            series("θ", SERIES[1], run.iter().map(|(t, x)| (*t, x[3].to_degrees()))),
        ];
        chart(&mut c[0], l.t("1° burun yukarı itişten sonra, °", "After a 1° nose-up push, °"), time, lines, true);
        let run = s.lateral.response([push * v, 0.0, 0.0, 0.0], None, 0.02, 12.0);
        let lines = vec![
            series("β", SERIES[0], run.iter().map(|(t, x)| (*t, (x[0] / v).to_degrees()))),
            series("φ", SERIES[1], run.iter().map(|(t, x)| (*t, x[3].to_degrees()))),
        ];
        chart(&mut c[1], l.t("1° yan kaymadan sonra, °", "After 1° of sideslip, °"), time, lines, true);
    });
}
