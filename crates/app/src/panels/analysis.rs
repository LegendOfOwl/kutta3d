//! The analysis window: sections, wing, span loads and stability, next to what the flow
//! simulation measures.

use super::{grouped, measure};
use crate::{
    analysis::{MOST_KEPT, Problem, Report, SectionReport, TrimProblem, same_re},
    app::Studio,
    export::Table,
    i18n::Lang,
    plots::{self, Chart, Series},
    theme::{self, LOG, PLAIN, SERIES},
};
use eframe::egui::*;
use k3d_aero::{
    foil::Solution,
    wing::{Kind, VlmResult},
};

#[derive(Clone, Copy, PartialEq, Default, Debug, serde::Serialize, serde::Deserialize)]
pub enum Page {
    #[default]
    Wing,
    Section,
    Span,
    Stability,
    /// Propeller or helicopter, where the scene has one.
    Rotor,
}

const SIDE: f32 = 250.0;
const PLACE: Pos2 = pos2(300.0, 84.0);

pub fn show(app: &mut Studio, ctx: &Context) {
    if !app.panels.analysis {
        return;
    }
    let l = app.lang;
    // Without a wing the other pages have nothing to say.
    let (rotor, has_wing) = (app.scene().main_rotor().is_some(), !app.scene().is_led_by_rotor());
    if rotor != (app.analysis_page == Page::Rotor) && (!rotor || !has_wing) {
        app.analysis_page = if rotor { Page::Rotor } else { Page::Wing };
    }
    let mut open = true;
    // Inside the picture also in a small window; the title bar and the margins need the rest.
    let room = ctx.content_rect().size() - PLACE.to_vec2() - vec2(44.0, 92.0);
    Window::new(l.t("Analiz", "Analysis"))
        .id(Id::unique("analysis"))
        .open(&mut open)
        .default_pos(PLACE)
        .default_size(vec2(980.0, 640.0).min(room))
        .min_size([720.0, 420.0])
        .max_size((ctx.content_rect().size() - vec2(44.0, 120.0)).max(vec2(720.0, 420.0)))
        .collapsible(true)
        .show(ctx, |ui| {
            Panel::left("analysis settings").exact_size(SIDE).resizable(false).show(ui, |ui| {
                ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| match app.analysis_page {
                    Page::Rotor => super::rotor::settings(app, ui),
                    _ => settings(app, ui),
                });
            });
            CentralPanel::default().show(ui, |ui| {
                ui.horizontal(|ui| {
                    for (page, name) in [
                        (Page::Wing, l.t("Kanat", "Wing")),
                        (Page::Section, l.t("Kesit", "Section")),
                        (Page::Span, l.t("Açıklık dağılımı", "Span loads")),
                        (Page::Stability, l.t("Stabilite", "Stability")),
                        (Page::Rotor, "Rotor"),
                    ] {
                        if (page == Page::Rotor && !rotor) || (page != Page::Rotor && rotor && !has_wing) {
                            continue;
                        }
                        if theme::toggle(ui, app.analysis_page == page, name).clicked() {
                            app.analysis_page = page;
                        }
                    }
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| export_menu(app, ui));
                });
                ui.separator();
                ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    if app.analysis_page == Page::Rotor {
                        return super::rotor::page(app, ui);
                    }
                    let Some(report) = &app.analysis.report.clone() else {
                        theme::note(ui, &waiting(app, l));
                        return;
                    };
                    match app.analysis_page {
                        Page::Wing => {
                            keep_bar(app, ui);
                            wing(app, report, ui)
                        }
                        Page::Section => section(report, ui, l),
                        Page::Span => span(app, report, ui),
                        Page::Stability => stability(report, ui, l),
                        Page::Rotor => {}
                    }
                });
            });
        });
    app.panels.analysis = open;
}

fn export_menu(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let on_rotor = app.analysis_page == Page::Rotor;
    let ready = if on_rotor { super::rotor::report(app).is_some() } else { app.analysis.report.is_some() };
    let name = l.t("Dışa aktar", "Export");
    let menu = ui.add_enabled_ui(ready, |ui| {
        ui.menu_button(name, |ui| {
            ui.set_min_width(230.0);
            for table in if on_rotor { &Table::ROTOR[..] } else { &Table::ALL[..] }.iter().copied() {
                let (name, help) = match table {
                    Table::WingPolar => (l.t("Kanat poları, CSV…", "Wing polar, CSV…"), l.t("α, CL, CD, CDi, CDv, Cm, L/D", "α, CL, CD, CDi, CDv, Cm, L/D")),
                    Table::Span => (l.t("Açıklık dağılımı, CSV…", "Span loads, CSV…"), l.t("Şu anki hücum açısında", "At the present angle of attack")),
                    Table::SectionPolars => (l.t("Kesit polarları, CSV…", "Section polars, CSV…"), l.t("Tüm Reynolds sayıları tek dosyada", "All Reynolds numbers in one file")),
                    Table::RotorCurve => (l.t("Rotor eğrisi, CSV…", "Rotor curve, CSV…"), l.t("Pervanede J, CT, CP, verim; helikopterde hıza göre güç", "J, CT, CP, efficiency of a propeller; power over speed of a helicopter")),
                    Table::BladeLoads => (l.t("Pal boyunca yük, CSV…", "Load along the blade, CSV…"), l.t("Şu anki hızda", "At the present speed")),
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

/// Keep the present curves to compare the next ones with, and the key of those kept.
fn keep_bar(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal_wrapped(|ui| {
        if let Some(b) = &app.analysis.beside {
            ui.label(RichText::new(format!("• B: {}", b.title(l))).size(12.0).color(theme::DESIGN_B));
        }
        let help = l.t(
            "Eğriler soluk çizgi olarak kalır; kanadı değiştirip karşılaştırın. En çok dört eğri, sonra en eskisi gider. CSV'ye de yazılır.",
            "The curves stay as pale lines; change the wing and compare. Up to four, then the oldest goes. They are in the CSV as well.",
        );
        if theme::button(ui, l.t("Bu eğriyi sakla", "Keep this curve")).on_hover_text(help).clicked() {
            app.analysis.keep();
        }
        if app.analysis.kept.is_empty() {
            return;
        }
        if theme::button(ui, l.t("Saklananları sil", "Clear kept")).clicked() {
            app.analysis.kept.clear();
        }
        for (name, color) in kept_names(app, l).iter().zip(theme::KEPT) {
            ui.label(RichText::new(format!("• {name}")).size(12.0).color(color));
        }
    });
}

/// Section, span and Reynolds number of every kept curve; equal ones get a number.
fn kept_names(app: &Studio, l: Lang) -> Vec<String> {
    let mut names: Vec<String> = vec![];
    for report in app.analysis.kept.iter().take(MOST_KEPT) {
        let name = report.title(l);
        let same = names.iter().filter(|n| n.starts_with(&name)).count();
        names.push(if same > 0 { format!("{name} ({})", same + 1) } else { name });
    }
    names
}

fn waiting(app: &Studio, l: Lang) -> String {
    match &app.analysis.error {
        Some(Problem::NoWing) => l.t("Bu sahnede kanat yok; analiz yalnız kanatlar içindir.", "There is no wing in this scene; the analysis is for wings only.").into(),
        Some(Problem::Section(name, re)) => {
            let [a, b] = re.map(|r| l.short_re(r as f32));
            match l {
                Lang::Turkish => format!("{name} kesiti için Re {a} ile {b} arasında çözüm bulunamadı. Kesiti ya da gerçek boyut ve hızı değiştirin."),
                Lang::English => format!("No solution was found for the section {name} between Re {a} and {b}. Change the section, or the real size and speed."),
            }
        }
        Some(Problem::Other(_)) => l.t("Bu kanat için çözüm bulunamadı. Biçimi olağandışı olabilir: açıklığı, sivrilmeyi ve ok açısını denetleyin.", "No solution was found for this wing. Its shape may be unusual: check span, taper and sweep.").into(),
        None => l.t("Hesaplanıyor…", "Calculating…").into(),
    }
}

fn settings(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.spacing_mut().item_spacing.y = 4.0;
    theme::caption(ui, l.t("Gerçek boyut ve hız", "Real size and speed"));
    measure::real_size(app, ui);
    let (real, tunnel) = (app.analysis.settings.re(), app.engine.effective_re());
    let help = l.t(
        "Gerçek veter ve hızdan, deniz seviyesindeki havayla. Bu penceredeki her değer bu sayıdadır; yeşil simülasyon noktaları tünelin sayısındadır.",
        "From the real chord and speed in air at sea level. Every value in this window is at this number; the green dots of the simulation are at that of the tunnel.",
    );
    theme::row(ui, "Re", grouped(real)).on_hover_text(help);
    if !same_re(real, tunnel) {
        theme::note(ui, &format!("{} {}.", l.t("Tünelin Re sayısı", "Re of the tunnel"), grouped(tunnel)));
    }
    let s = &mut app.analysis.settings;
    let help = l.t(
        "Laminer akışın türbülansa dönmesi için gereken büyüme. 9 sakin tünel, 11-13 planör, 4-5 türbülanslı hava.",
        "Growth of disturbances until transition. 9 is a quiet tunnel, 11-13 a sailplane, 4-5 turbulent air.",
    );
    ui.scope(|ui| theme::slider(ui, "Ncrit", &mut s.ncrit, 1.0..=14.0, PLAIN)).response.on_hover_text(help);
    let help = l.t("Bu noktada akış türbülansa zorlanır; 1 = serbest geçiş.", "The flow is tripped here; 1 = free transition.");
    ui.scope(|ui| theme::slider(ui, l.t("Geçiş, x/c", "Trip, x/c"), &mut s.trip, 0.02..=1.0, PLAIN)).response.on_hover_text(help);
    theme::checkbox(ui, &mut s.stability, l.t("Denge ve stabilite", "Trim and stability"));
    if s.stability {
        theme::slider(ui, l.t("Kütle", "Mass"), &mut s.mass, 0.05..=50000.0, theme::Unit { suffix: " kg", ..LOG });
        let help = l.t("Ortalama veterin hücum kenarından, veterin yüzdesi", "From the leading edge of the mean chord, per cent of it");
        ui.scope(|ui| theme::slider(ui, l.t("Ağırlık merk.", "C. of gravity"), &mut s.cg, -20.0..=120.0, theme::PERCENT)).response.on_hover_text(help);
    }
    lattice_switches(&mut app.engine.view.lattice, ui, l);
    ui.separator();
    results(app, ui);
}

fn results(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(r) = &app.analysis.report else { return };
    ui.spacing_mut().item_spacing.y = 1.0;
    if let Some(now) = &r.now {
        theme::caption(ui, &l.digits(format!("α = {:.1}°, Re {}", r.request.alpha, l.short_re(r.request.settings.re()))));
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
        theme::row(ui, l.t("Nötr nokta", "Neutral point"), l.percent(np, 0));
        let sign = if margin >= 0.0 { "+" } else { "" };
        theme::row(ui, l.t("Statik marj", "Static margin"), format!("{sign}{}", l.percent(margin, 0)));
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
    if app.analysis.is_busy() {
        theme::note(ui, l.t("Yeniden hesaplanıyor…", "Calculating again…"));
    }
}

/// What of the results is drawn on the wing itself. Also in the layers tab.
pub fn lattice_switches(on: &mut k3d_render::Lattice, ui: &mut Ui, l: Lang) {
    let title = l.t("Kanat üzerinde göster", "Show on the wing");
    theme::foldout(ui, title, |ui| switches(on, ui, l));
}

fn switches(on: &mut k3d_render::Lattice, ui: &mut Ui, l: Lang) {
    let before = *on;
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
            &mut on.friction,
            l.t("Yüzey sürtünmesi", "Skin friction"),
            l.t(
                "Kesit hesabından, üst ve alt yüzeyde Cf ve türbülansa geçiş çizgisi. Kanatlarda simülasyonunkinden güvenilirdir.",
                "Cf on both sides from the section solution, with the transition line. On wings more reliable than that of the simulation.",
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
    // Both paint the wing.
    if on.friction && !before.friction {
        on.loads = false;
    } else if on.loads && !before.loads {
        on.friction = false;
    }
}

pub fn chart(ui: &mut Ui, title: &str, x: (&str, &str), series: Vec<Series>, from_zero: bool) {
    ui.label(RichText::new(title).size(13.0).strong());
    // The friction at the nose would flatten everything behind it.
    let clip_spikes = title.contains("Cf");
    plots::show(ui, &Chart { x_label: x.0, x_short: x.1, series, empty: "–", from_zero, clip_spikes, ..Default::default() });
}

pub fn series<'a>(name: &'a str, color: Color32, points: impl Iterator<Item = (f64, f64)>) -> Series<'a> {
    Series { name, points: points.map(|(x, y)| [x as f32, y as f32]).collect(), dots: false, color }
}

fn wing(app: &Studio, r: &Report, ui: &mut Ui) {
    let l = app.lang;
    let alpha = (l.t("Hücum açısı, °", "Angle of attack, °"), "α");
    let (all, alone) = (l.t("girdap ağı", "vortex lattice"), l.t("kaldırma çizgisi", "lifting line"));
    let attached = || r.attached();
    let line = || r.line.iter().filter(|p| p.converged);
    let measured = &app.engine.metrics.polar;
    let tunnel = app.engine.effective_re();
    let dots = if same_re(tunnel, r.request.settings.re()) {
        l.t("simülasyon", "simulation").to_string()
    } else {
        format!("{}, Re {}", l.t("simülasyon", "simulation"), l.short_re(tunnel))
    };
    // Below the new ones, without a name in the plot: that stands above.
    let kept = |f: &dyn Fn(&VlmResult) -> (f64, f64)| -> Vec<Series> {
        let kept = app.analysis.kept.iter().zip(theme::KEPT).chain(app.analysis.beside.iter().map(|b| (b, theme::DESIGN_B)));
        kept.map(|(k, color)| series("", color, k.attached().map(f))).collect()
    };
    let simulated = |f: &dyn Fn(&crate::metrics::PolarPoint) -> f32| Series {
        name: &dots,
        points: measured.iter().map(|(a, p)| [*a as f32, f(p)]).collect(),
        dots: true,
        color: SERIES[2],
    };
    ui.columns(2, |c| {
        let mut s = kept(&|p| (p.flight.alpha, p.coef.cl));
        s.push(series(all, SERIES[0], attached().map(|p| (p.flight.alpha, p.coef.cl))));
        s.push(series(alone, SERIES[1], line().map(|p| (p.flight.alpha, p.cl))));
        s.push(simulated(&|p| p.cl));
        chart(&mut c[0], "CL – α", alpha, s, false);
        let mut s = kept(&|p| (p.coef.cd, p.coef.cl));
        s.push(series(all, SERIES[0], attached().map(|p| (p.coef.cd, p.coef.cl))));
        s.push(series(alone, SERIES[1], line().map(|p| (p.cd, p.cl))));
        chart(&mut c[1], "CL – CD", ("CD", "CD"), s, false);
        let mut s = kept(&|p| (p.flight.alpha, p.coef.cl / p.coef.cd));
        s.push(series(all, SERIES[0], attached().map(|p| (p.flight.alpha, p.coef.cl / p.coef.cd))));
        s.push(series(alone, SERIES[1], line().map(|p| (p.flight.alpha, p.cl / p.cd))));
        chart(&mut c[0], "L/D – α", alpha, s, false);
        let mut s = kept(&|p| (p.flight.alpha, p.coef.cm));
        s.push(series(all, SERIES[0], attached().map(|p| (p.flight.alpha, p.coef.cm))));
        s.push(simulated(&|p| p.cm));
        chart(&mut c[1], "Cm – α", alpha, s, false);
        let s = vec![
            series(l.t("toplam", "total"), SERIES[0], attached().map(|p| (p.coef.cl, p.coef.cd))),
            series(l.t("indüklenen", "induced"), SERIES[1], attached().map(|p| (p.coef.cl, p.coef.cdi))),
            series(l.t("profil", "profile"), SERIES[2], attached().map(|p| (p.coef.cl, p.coef.cdv))),
        ];
        chart(&mut c[0], l.t("Sürükleme dökümü", "Drag build-up"), ("CL", "CL"), s, true);
        let sink = |p: &VlmResult| (p.flight.alpha, p.coef.cl.max(0.0).powf(1.5) / p.coef.cd);
        let mut s = kept(&sink);
        s.push(series(all, SERIES[0], attached().filter(|p| p.coef.cl > 0.0).map(sink)));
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
        let percent = |v: f64, decimals: usize| l.percent(v as f32 * 100.0, decimals);
        ui.label(RichText::new(format!(
            "{}   {} {} (x = {})   {} {} (x = {})",
            s.name,
            l.t("kalınlık", "thickness"), percent(f.thickness, 1), percent(f.thickness_x, 0),
            l.t("kamburluk", "camber"), percent(f.camber, 1), percent(f.camber_x, 0),
        )).strong());
        let names: Vec<String> = s.polars.iter().map(|p| format!("Re {}", l.short_re(p.conditions.re as f32))).collect();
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

/// Pressure along the chord, suction upwards, over the section with its displacement thickness.
fn pressure(ui: &mut Ui, root: &SectionReport, d: &Solution, l: Lang) {
    let p = &d.point;
    let [top, bottom] = p.xtr.map(|x| l.percent(x as f32 * 100.0, 0));
    ui.label(RichText::new(l.digits(format!(
        "{}   α {:.1}°   cl {:.3}   cd {:.5}   cm {:+.3}   {} {top} / {bottom}",
        root.name, p.alpha, p.cl, p.cd, p.cm, l.t("geçiş", "transition"),
    ))).strong());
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
            "{} {}",
            l.t("Kesitinin taşıyabileceğinden fazla kaldırma istenen şerit:", "Strips asked for more lift than their section can give:"),
            l.percent(100.0 * stalled as f32 / now.strips.len() as f32, 0)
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
        Some(Err(why)) => {
            let title = l.t("Denge bulunamadı", "No balance found");
            ui.label(RichText::new(title).color(theme::WARNING));
            if let TrimProblem::Stalled { alpha, cl, elevator } = why {
                let stall = r.first_stall.map_or("–".into(), |a| format!("{a:.0}°"));
                theme::note(ui, &l.digits(match l {
                    Lang::Turkish => format!("Denge için α {alpha:.0}° ve CL {cl:.2} gerekiyor; kanat {stall} dolayında kopmaya başlar. Kopmanın ötesinde bu yöntem geçerli değildir, bu yüzden sayı verilmez."),
                    Lang::English => format!("Balance needs α {alpha:.0}° and CL {cl:.2}, but the wing begins to stall at about {stall}. The method is not valid beyond that, so no numbers are given."),
                }));
                if *elevator {
                    theme::note(ui, l.t("Kütleyi azaltın ya da hızı artırın.", "Reduce the mass or fly faster."));
                    return;
                }
            }
            theme::note(ui, l.t(
                "Kuyruksuz bir kanatta ağırlık merkezi nötr noktanın önünde olmalı ve kesit burun yukarı moment vermelidir.",
                "A wing without a tail needs its centre of gravity ahead of the neutral point and a section with a nose-up moment.",
            ));
            return;
        }
        Some(Ok(v)) => v,
    };
    theme::caption(ui, l.t("Düz uçuşta denge", "Balanced level flight"));
    let deflection = trim.deflection.map_or(String::new(), |d| format!("   {} {d:+.1}°", l.t("irtifa dümeni", "elevator")));
    ui.label(l.digits(format!("α {:.2}°   {:.1} m/s   CL {:.3}{deflection}", trim.flight.alpha, trim.flight.speed, trim.result.coef.cl)));
    theme::caption(ui, l.t("Uçuş modları", "Flight modes"));
    let split = s.modes.iter().filter(|m| m.name == "short period").count() > 1;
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
        let mut part = 0;
        for m in &s.modes {
            if split && m.name == "short period" {
                part += 1;
                ui.label(format!("{} {part}/2", mode_name(&m.name, l)));
            } else {
                ui.label(mode_name(&m.name, l));
            }
            let im = if m.root.im.abs() > 1e-9 { format!(" ± {:.2}i", m.root.im.abs()) } else { String::new() };
            ui.monospace(l.digits(format!("{:+.3}{im}", m.root.re)));
            ui.monospace(if m.frequency > 0.0 { l.digits(format!("{:.2}", m.frequency)) } else { "–".into() });
            ui.monospace(if m.frequency > 0.0 { l.digits(format!("{:.2}", m.damping)) } else { "–".into() });
            let stable = m.root.re <= 0.0;
            let time = if stable { m.time_to_half } else { m.time_to_double };
            ui.monospace(time.map_or("–".into(), |t| l.digits(format!("{t:.2} s"))));
            let (text, color) = if stable { (l.t("kararlı", "stable"), theme::TEXT) } else { (l.t("kararsız", "unstable"), theme::WARNING) };
            ui.label(RichText::new(text).color(color));
            ui.end_row();
        }
    });
    if split {
        theme::note(ui, l.t(
            "Kısa periyot burada tek bir salınım değildir: iki ayrı harekete bölündüğü için iki satırdır.",
            "The short period is not one oscillation here: it has split into two separate motions, hence two rows.",
        ));
    }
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
                ui.monospace(l.digits(format!("{value:+.3}")));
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
