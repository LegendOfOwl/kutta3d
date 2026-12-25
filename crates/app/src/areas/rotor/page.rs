//! The page of the analysis window about a propeller or a helicopter, and its tables.

use super::{MASS_RANGE, RPM_RANGE, beside, change, params, quality, shown};
use crate::shell::{
    app::Studio,
    plots::{self, Chart, Series, chart, series},
    theme::{self, KILOGRAMS, LOG, METRES_PER_SECOND, PLAIN, SERIES, Unit},
};
use k3d_core::{
    analysis::rotor::{self, Now, RotorReport},
    project::{
        export::{self, Table},
        setup::{self, Page},
    },
    text::{self, Lang},
};
use eframe::egui::*;
use k3d_geom::rotor::RotorKind;
use std::sync::Arc;

pub const PAGE: (Page, &str) = (Page::Rotor, "Rotor");

/// The left side of the window while the page is open.
pub fn settings(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.spacing_mut().item_spacing.y = 4.0;
    let rotors: Vec<(usize, String)> = app.scene().rotors().map(|r| (r.0, l.name(&app.scene().objects[r.0].name).to_string())).collect();
    let Some(index) = shown(app) else { return };
    if rotors.len() > 1 {
        ui.horizontal_wrapped(|ui| {
            for (i, name) in &rotors {
                if theme::toggle(ui, *i == index, name).clicked() {
                    app.select(Some(*i));
                }
            }
        });
    }
    let Some(old) = params(app, index) else { return };
    let mut p = old.clone();
    let flight = p.kind == RotorKind::Helicopter;
    theme::caption(ui, l.t("Uçuş", "Flight"));
    let least = setup::least_speed(app.scene());
    theme::slider(ui, l.t("Hız", "Speed"), &mut app.analysis.settings.speed, least..=150.0, METRES_PER_SECOND);
    theme::slider(ui, l.t("Devir, dev/dk", "Rotation, rpm"), &mut p.rpm, RPM_RANGE, Unit { decimals: 0, ..LOG });
    if flight {
        theme::slider(ui, l.t("Kütle", "Mass"), &mut p.mass, MASS_RANGE, KILOGRAMS);
    }
    let report = app.engine.rotors.of(index).and_then(|r| r.as_ref().ok()).cloned();
    theme::foldout(ui, l.t("Varsayımlar", "Assumptions"), |ui| {
        if flight {
            let mut area = p.drag_area.unwrap_or_else(|| rotor::usual_drag_area(f64::from(p.mass)) as f32);
            let help = l.t("Gövdenin sürükleme alanı f = D/q. Dokunmazsanız kütleden tahmin edilir.", "Drag area of the fuselage, f = D/q. Guessed from the mass unless you change it.");
            if ui.scope(|ui| theme::slider(ui, l.t("Sürükleme alanı", "Drag area"), &mut area, 0.001..=10.0, Unit { suffix: " m²", decimals: 3, logarithmic: true })).inner {
                p.drag_area = Some(area);
            }
            theme::note(ui, help);
            let mut share = 100.0 * p.extra;
            if theme::slider(ui, l.t("Kuyruk rotoru", "Tail rotor"), &mut share, 0.0..=30.0, theme::PERCENT) {
                p.extra = 0.01 * share;
            }
            theme::note(ui, l.t("Ana rotor gücünün payı, dişli kaybıyla", "Share of the power of the main rotor, with the gears"));
            let mut engine = p.power.unwrap_or(0.0);
            if theme::slider(ui, l.t("Motor gücü", "Engine"), &mut engine, 0.0..=5000.0, Unit { suffix: " kW", decimals: 1, logarithmic: true }) {
                p.power = (engine > 0.0).then_some(engine);
            }
            theme::note(ui, l.t("0: bilinmiyor. Girilince en yüksek hız ve askı tavanı da çıkar.", "0: unknown. With it come top speed and hover ceiling."));
        }
        let s = &mut app.analysis.settings;
        theme::slider(ui, "Ncrit", &mut s.ncrit, 1.0..=14.0, PLAIN);
        theme::slider(ui, l.t("Geçiş, x/c", "Trip, x/c"), &mut s.trip, 0.02..=1.0, PLAIN);
        theme::note(ui, l.t("Pürüzlü pal için geçişi 0,05 yapın.", "For rough blades set the trip to 0.05."));
    });
    change(app, index, p);
    ui.separator();
    if let Some(r) = report {
        numbers(app, &r, ui);
    }
    if app.engine.rotors.is_busy() {
        theme::note(ui, l.t("Yeniden hesaplanıyor…", "Calculating again…"));
    }
}

fn numbers(app: &Studio, r: &RotorReport, ui: &mut Ui) {
    let l = app.lang;
    ui.spacing_mut().item_spacing.y = 1.0;
    let row = |ui: &mut Ui, name: &str, text: String| drop(theme::row(ui, name, text));
    let geometry = |ui: &mut Ui| {
        row(ui, l.t("Doluluk", "Solidity"), format!("{:.3}", r.rotor.solidity()));
        row(ui, l.t("Uç hızı, Mach", "Tip speed, Mach"), format!("{:.2}", r.tip_mach()));
    };
    match (&r.now, &r.flight) {
        (Now::Axial(a), None) => {
            row(ui, "J", format!("{:.3}", a.j));
            row(ui, "CT", format!("{:.4}", a.ct));
            row(ui, "CP", format!("{:.4}", a.cp));
            row(ui, l.t("Tork", "Torque"), format!("{:.3} N·m", a.torque));
            row(ui, l.t("İndüklenen hız", "Induced speed"), format!("{:.1} m/s", a.induced));
            geometry(ui);
        }
        (now, Some(f)) => {
            theme::caption(ui, &l.digits(format!("V = {:.1} m/s", r.job.speed)));
            row(ui, l.t("Güç, toplam", "Power, total"), text::watts(match (now, &f.level) {
                // The same number as the large one above the plot.
                (Now::Forward(_), Some(c)) => c.power,
                _ => r.power() * (1.0 + f64::from(r.job.params.extra)),
            }));
            row(ui, l.t("Kolektif", "Collective"), format!("{:.1}°", r.collective()));
            if let Now::Forward(x) = now {
                row(ui, l.t("Siklik, ileri", "Cyclic, forward"), format!("{:.1}°", x.controls.longitudinal));
                row(ui, l.t("Siklik, yana", "Cyclic, sideways"), format!("{:.1}°", x.controls.lateral));
                row(ui, l.t("Konikleşme", "Coning"), format!("{:.1}°", x.flapping.coning));
            }
            if let Some(h) = &f.performance.hover {
                row(ui, l.t("Askı verimi FM", "Figure of merit"), format!("{:.2}", h.figure_of_merit));
                row(ui, l.t("Askıda iniş akımı", "Downwash in hover"), format!("{:.1} m/s", h.downwash));
            }
            if let Some(v) = f.performance.fastest {
                row(ui, l.t("En yüksek hız", "Top speed"), format!("{v:.0} m/s"));
            }
            if let Some(h) = f.ceiling {
                row(ui, l.t("Askı tavanı", "Hover ceiling"), if h >= 9000.0 { "> 9000 m".into() } else { format!("{h:.0} m") });
            }
            geometry(ui);
        }
        _ => {}
    }
    ui.separator();
    theme::note(ui, l.t(
        "Pal elemanı ve momentum kuramı, deniz seviyesinde. İleri uçuşta itki yaklaşık %10 doğru. Dururken aynı pal açısında %15-25, kısa ve geniş palda daha da fazla çıkar.",
        "Blade elements with momentum theory, at sea level. In forward flight thrust is good to about 10%. Standing still it comes out 15 to 25% too high for the same blade angle, and more for short wide blades.",
    ));
}

/// Keep the present curve, and the key of those kept.
fn keep_bar(app: &mut Studio, r: &Arc<RotorReport>, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal_wrapped(|ui| {
        if let Some(b) = beside(app, r) {
            ui.label(RichText::new(format!("• B: {}", b.title(l))).size(12.0).color(theme::DESIGN_B));
        }
        let help = l.t(
            "Eğriler soluk çizgi olarak kalır; pervaneyi değiştirip karşılaştırın. En çok dört eğri. CSV'ye de yazılır.",
            "The curves stay as pale lines; change the rotor and compare. Up to four. They are in the CSV as well.",
        );
        if theme::button(ui, l.t("Bu eğriyi sakla", "Keep this curve")).on_hover_text(help).clicked() {
            app.engine.rotors.keep(r);
        }
        if app.engine.rotors.kept.is_empty() {
            return;
        }
        if theme::button(ui, l.t("Saklananları sil", "Clear kept")).clicked() {
            app.engine.rotors.kept.clear();
        }
        for (k, color) in app.engine.rotors.kept.iter().zip(theme::KEPT) {
            ui.label(RichText::new(format!("• {}", k.title(l))).size(12.0).color(color));
        }
    });
}

/// Right of them.
pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let Some(index) = shown(app) else { return };
    let r = match app.engine.rotors.of(index) {
        None => return drop(theme::note(ui, l.t("Hesaplanıyor…", "Calculating…"))),
        Some(Err(e)) => return theme::warning(ui, &rotor::problem_text(e, l)),
        Some(Ok(r)) => r.clone(),
    };
    match &r.flight {
        None => propeller(app, &r, ui),
        Some(_) => helicopter(app, &r, ui),
    }
}

fn propeller(app: &mut Studio, r: &Arc<RotorReport>, ui: &mut Ui) {
    let l = app.lang;
    ui.columns(3, |c| {
        theme::number(&mut c[0], l.t("İtki", "Thrust"), text::newtons(r.thrust() as f32));
        theme::number(&mut c[1], l.t("Mil gücü", "Shaft power"), text::watts(r.power()));
        let (name, value, help) = quality(r, l);
        c[2].scope(|ui| theme::number(ui, name, value)).response.on_hover_text(help);
    });
    rotor::warnings(r, l).iter().for_each(|w| theme::warning(ui, w));
    keep_bar(app, r, ui);
    let mut lines: Vec<Series> = vec![];
    let values: [(&str, fn(&k3d_aero::rotor::AxialResult) -> f64); 3] =
        [(l.t("verim", "efficiency"), |p| p.efficiency.unwrap_or(f64::NAN)), ("10 CT", |p| 10.0 * p.ct), ("10 CP", |p| 10.0 * p.cp)];
    for (k, color) in others(app, r) {
        lines.extend(values.map(|(_, f)| series("", color, k.curve.iter().map(|p| (p.j, f(p))).filter(|p| p.1.is_finite()))));
    }
    lines.extend(values.iter().zip(SERIES).map(|((name, f), color)| series(name, color, r.curve.iter().map(|p| (p.j, f(p))).filter(|p| p.1.is_finite()))));
    ui.label(RichText::new(l.t("İlerleme oranına göre (çizgi: şimdiki hız)", "Over the advance ratio (line: present speed)")).size(13.0).strong());
    plots::show(ui, &Chart {
        x_label: l.t("J = hız / (devir × çap)", "J = speed / (rotation × diameter)"),
        x_short: "J",
        series: lines,
        from_zero: true,
        cursor: Some(r.advance_ratio() as f32),
        height: 230.0,
        empty: "–",
        ..Default::default()
    });
    blade_chart(r, ui, l);
}

/// Load along a blade; what is stalled in red.
fn blade_chart(r: &RotorReport, ui: &mut Ui, l: Lang) {
    let points = r.along_blade(0.0);
    let mut lines = vec![series(l.t("itki, N/m", "thrust, N/m"), theme::LATTICE_LIFT, points.iter().map(|p| (p.r, p.thrust)))];
    let mut named = false;
    for run in points.chunk_by(|a, b| a.stalled == b.stalled).filter(|run| run[0].stalled) {
        let name = if std::mem::replace(&mut named, true) { "" } else { l.t("kopmuş", "stalled") };
        lines.push(series(name, theme::STALLED, run.iter().map(|p| (p.r, p.thrust))));
    }
    chart(ui, l.t("Pal boyunca yük, tek pal", "Load along one blade"), (l.t("Yarıçap payı r/R", "Share of the radius r/R"), "r/R"), lines, true);
}

fn helicopter(app: &mut Studio, r: &Arc<RotorReport>, ui: &mut Ui) {
    let l = app.lang;
    let Some(f) = &r.flight else { return };
    let speed = |v: Option<(f64, f64)>| v.map_or("–".into(), |(v, _)| format!("{v:.0} m/s"));
    ui.columns(4, |c| {
        let hover = f.performance.hover.as_ref();
        theme::number(&mut c[0], l.t("Askı gücü", "Hover power"), hover.map_or("–".into(), |h| text::watts(h.power)));
        theme::number(&mut c[1], l.t("Disk yükü", "Disc loading"), hover.map_or("–".into(), |h| format!("{:.0} N/m²", h.disc_loading)));
        let help = l.t("En az güç isteyen hız: en uzun süre havada kalınır.", "The speed that needs least power: longest in the air.");
        c[2].scope(|ui| theme::number(ui, l.t("En uzun süre", "Longest endurance"), speed(f.performance.endurance))).response.on_hover_text(help);
        let help = l.t("Yol başına en az enerji isteyen hız: en uzağa gidilir.", "The speed that needs least energy per way: farthest.");
        c[3].scope(|ui| theme::number(ui, l.t("En uzun menzil", "Longest range"), speed(f.performance.range))).response.on_hover_text(help);
    });
    rotor::warnings(r, l).iter().for_each(|w| theme::warning(ui, w));
    level_flight(app, r, ui);
    keep_bar(app, r, ui);
    ui.columns(2, |c| {
        power_chart(app, r, &mut c[0]);
        disc_map(r, &mut c[1], l);
    });
}

/// The disc has to lean forward for level flight. The model does not do so by itself, because its attitude is the user's.
fn level_flight(app: &mut Studio, r: &RotorReport, ui: &mut Ui) {
    let l = app.lang;
    let Some(level) = r.flight.as_ref().and_then(|f| f.level.as_ref()).filter(|_| matches!(r.now, Now::Forward(_))) else { return };
    let now = r.job.lean.clamp(-1.0, 1.0).asin().to_degrees();
    if (level.alpha - now).abs() < 0.3 {
        return;
    }
    let [wanted, now_text] = [level.alpha, now].map(|a| l.digits(format!("{a:.1}°")).replace('-', "−"));
    ui.horizontal_wrapped(|ui| {
        theme::note(ui, &match l {
            Lang::Turkish => format!("Düz uçuşta disk {wanted} durur; sahnede {now_text}."),
            Lang::English => format!("In level flight the disc stands at {wanted}; in the scene at {now_text}."),
        });
        if theme::button(ui, l.t("Modeli bu açıya getir", "Turn the model to it")).clicked() {
            let alpha = app.engine.alpha + (level.alpha - now) as f32;
            app.choose_alpha((alpha * 10.0).round() / 10.0);
        }
    });
}

/// Power over speed, its parts on top of each other.
fn power_chart(app: &Studio, r: &RotorReport, ui: &mut Ui) {
    let l = app.lang;
    let Some(f) = &r.flight else { return };
    let most = f.performance.curve.iter().map(|c| c.power).fold(0.0, f64::max);
    let (unit, name) = if most >= 2e3 { (1e3, "kW") } else { (1.0, "W") };
    let sum = |c: &k3d_aero::rotor::Cruise, n: usize| [c.induced, c.profile, c.parasite, c.extra][..=n].iter().sum::<f64>() / unit;
    let parts = [
        (l.t("indüklenen", "induced"), theme::LATTICE_INDUCED),
        (l.t("profil", "profile"), theme::LATTICE_PROFILE),
        (l.t("parazit", "parasite"), theme::LATTICE_LIFT),
        (l.t("kuyruk", "tail"), theme::MUTED),
    ];
    let mut lines: Vec<Series> = parts.iter().enumerate().map(|(n, (name, color))| series(name, *color, f.performance.curve.iter().map(|c| (c.speed, sum(c, n))))).collect();
    let stacked = lines.len();
    for (k, color) in others(app, r) {
        if let Some(f) = &k.flight {
            lines.push(series("", color, f.performance.curve.iter().map(|c| (c.speed, c.power / unit))));
        }
    }
    ui.label(RichText::new(format!("{}, {name}", l.t("Hıza göre güç", "Power over speed"))).size(13.0).strong());
    plots::show(ui, &Chart {
        x_label: l.t("Hız, m/s (çizgi: şimdiki)", "Speed, m/s (line: present)"),
        x_short: "V",
        series: lines,
        from_zero: true,
        cursor: Some(r.job.speed as f32),
        stacked,
        height: 300.0,
        empty: "–",
        ..Default::default()
    });
}

/// The load over the disc from above, nose up, with stalled and reversed regions.
fn disc_map(r: &RotorReport, ui: &mut Ui, l: Lang) {
    ui.label(RichText::new(l.t("Diskteki yük, üstten", "Load on the disc, from above")).size(13.0).strong());
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 300.0), Sense::hover());
    theme::mark(ui, "disc map", rect);
    let painter = ui.painter_at(rect);
    let radius = (0.5 * rect.height() - 34.0).min(0.5 * rect.width() - 62.0).max(20.0);
    let centre = pos2(rect.center().x, rect.center().y - 4.0);
    const TURNS: usize = 72;
    let place = |share: f64, azimuth: f64| {
        let (s, c) = azimuth.to_radians().sin_cos();
        centre + vec2(s as f32, c as f32) * (share as f32 * radius)
    };
    let step = 360.0 / TURNS as f64;
    let slices: Vec<Vec<rotor::BladePoint>> = (0..TURNS).map(|k| r.along_blade((k as f64 + 0.5) * step)).collect();
    let most = slices.iter().flatten().map(|p| p.thrust).fold(1e-9, f64::max);
    let mut mesh = Mesh::default();
    let mut stalled = false;
    for (k, points) in slices.iter().enumerate() {
        for (i, p) in points.iter().enumerate() {
            let inner = if i == 0 { r.rotor.root } else { 0.5 * (points[i - 1].r + p.r) };
            let outer = points.get(i + 1).map_or(1.0, |q| 0.5 * (p.r + q.r));
            stalled |= p.stalled;
            let color = match p.thrust {
                _ if p.stalled => theme::STALLED,
                t if t >= 0.0 => theme::CANVAS.lerp_to_gamma(theme::LATTICE_LIFT, (t / most) as f32),
                t => theme::CANVAS.lerp_to_gamma(theme::LATTICE_INDUCED, (-t / most).min(1.0) as f32),
            };
            let (a, b) = (k as f64 * step, (k + 1) as f64 * step);
            let first = mesh.vertices.len() as u32;
            for at in [place(inner, a), place(outer, a), place(outer, b), place(inner, b)] {
                mesh.colored_vertex(at, color);
            }
            mesh.add_triangle(first, first + 1, first + 2);
            mesh.add_triangle(first, first + 2, first + 3);
        }
    }
    painter.add(Shape::mesh(mesh));
    painter.circle_stroke(centre, radius, Stroke::new(1.0, theme::RULE));
    let small = FontId::proportional(12.0);
    let name = painter.text(centre - vec2(0.0, radius + 5.0), Align2::CENTER_BOTTOM, l.t("uçuş yönü", "flight"), small.clone(), theme::MUTED);
    let tip = pos2(name.right() + 10.0, name.top() + 3.0);
    painter.arrow(tip + vec2(0.0, name.height() - 6.0), vec2(0.0, 6.0 - name.height()), Stroke::new(1.5, theme::MUTED));
    // Where the names of the two sides do not fit beside the disc they are left out rather than cut.
    if 0.5 * rect.width() - radius > 58.0 {
        for (side, align, name) in [(1.0, Align2::LEFT_CENTER, l.t("ilerleyen\npal", "advancing\nblade")), (-1.0, Align2::RIGHT_CENTER, l.t("geri giden\npal", "retreating\nblade"))] {
            painter.text(centre + vec2(side * (radius + 6.0), 0.0), align, name, small.clone(), theme::MUTED);
        }
    }
    let unit = l.t("N/m, tek pal", "N/m, one blade");
    let mut text = format!("{}: {most:.0} {unit}", l.t("en açık mavi", "palest blue"));
    if stalled {
        text += l.t("   kırmızı: kopmuş", "   red: stalled");
    }
    painter.text(pos2(centre.x, rect.bottom() - 2.0), Align2::CENTER_BOTTOM, theme::digits(ui.ctx(), text), small, theme::MUTED);
}

// ---- its tables ----

/// The kinds of table with their names and what is in them.
pub fn tables(l: Lang) -> [(Table, &'static str, &'static str); 2] {
    [
        (Table::RotorCurve, l.t("Rotor eğrisi, CSV…", "Rotor curve, CSV…"), l.t("Pervanede J, CT, CP, verim; helikopterde hıza göre güç", "J, CT, CP, efficiency of a propeller; power over speed of a helicopter")),
        (Table::BladeLoads, l.t("Pal boyunca yük, CSV…", "Load along the blade, CSV…"), l.t("Şu anki hızda", "At the present speed")),
    ]
}

pub fn has_tables(app: &Studio) -> bool {
    report(app).is_some()
}

pub fn export(app: &mut Studio, table: Table) {
    let Some(r) = report(app) else { return };
    let kept: Vec<_> = others(app, &r).into_iter().map(|k| k.0).collect();
    app.export_csv(table.file_name(), if table == Table::RotorCurve { export::rotor::curve(&r, &kept) } else { export::rotor::blade_loads(&r) });
}

/// Kept curves of the same kind, and that of B.
fn others(app: &Studio, r: &RotorReport) -> Vec<(Arc<RotorReport>, Color32)> {
    let kept = app.engine.rotors.kept.iter().cloned().zip(theme::KEPT).filter(|(k, _)| k.job.params.kind == r.job.params.kind);
    kept.chain(beside(app, r).map(|b| (b, theme::DESIGN_B))).collect()
}

/// The report that the page shows.
fn report(app: &Studio) -> Option<Arc<RotorReport>> {
    app.engine.rotors.of(shown(app)?)?.as_ref().ok().cloned()
}
