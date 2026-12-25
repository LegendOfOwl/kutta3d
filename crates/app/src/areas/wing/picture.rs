//! The fast analysis of the wing in the picture: words at its arrows and points, and the key of its curves. The renderer
//! draws the arrows and curves themselves.

use crate::shell::{
    gizmo::Projection,
    theme,
    viewport::{OVERLAY_FILL, SYMBOL_BACK, gravity_symbol, label, pressure_symbol},
};
use k3d_core::{
    analysis::lattice::{DRAG_STRETCH, Point as Balance, Trust},
    flow::engine::Engine,
    text::Lang,
};
use eframe::egui::*;

/// Coefficients at the tips of the force arrows, and the balance points of the airplane.
pub fn marks(engine: &Engine, l: Lang, ui: &Ui, view: Projection, labelled: bool) {
    let notes = &engine.lattice.notes;
    let painter = ui.painter();
    let write = |at, align, text: String, color| label(painter, at, align, l.digits(text), color);
    let strength = if notes.trust == Trust::Good { 1.0 } else { 0.6 };
    if let Some([lift, drag]) = notes.forces.filter(|_| labelled) {
        if let Some(p) = view.to_screen(lift.0) {
            let color = theme::LATTICE_LIFT.gamma_multiply(strength);
            write(p + vec2(10.0, 0.0), Align2::LEFT_CENTER, format!("CL {:.3}", lift.1), color);
        }
        if let Some(p) = view.to_screen(drag.0) {
            let color = theme::LATTICE_INDUCED.gamma_multiply(strength);
            let note = l.t("ok", "arrow");
            write(p + vec2(10.0, 0.0), Align2::LEFT_CENTER, format!("CD {:.4}  ({note} ×{DRAG_STRETCH})", drag.1), color);
        }
    }
    let mut points: Vec<(Balance, Pos2)> =
        notes.points.iter().filter_map(|(kind, at)| Some((*kind, view.to_screen(*at)?))).collect();
    points.sort_by(|a, b| a.1.x.total_cmp(&b.1.x));
    let lowest = points.iter().map(|p| p.1.y).fold(0.0, f32::max);
    for (i, (kind, at)) in points.iter().enumerate() {
        let color = theme::TEXT.gamma_multiply(strength);
        let line = Stroke::new(1.5, color);
        if labelled {
            // The points lie close together: their names hang below each other on thin lines.
            let name = match kind {
                Balance::Pressure => l.t("Basınç merkezi", "Centre of pressure"),
                Balance::Neutral => l.t("Nötr nokta", "Neutral point"),
                Balance::Gravity => l.t("Ağırlık merkezi", "Centre of gravity"),
            };
            let text = pos2(points[points.len() - 1].1.x + 34.0, lowest + 40.0 + 21.0 * (points.len() - i) as f32);
            let knee = pos2(at.x, text.y);
            painter.add(Shape::line(vec![*at, knee, text - vec2(6.0, 0.0)], Stroke::new(1.0, color.gamma_multiply(0.45))));
            write(text, Align2::LEFT_CENTER, name.into(), color);
        }
        match kind {
            Balance::Pressure => pressure_symbol(painter, *at, color),
            Balance::Neutral => {
                let corners = [vec2(0.0, -6.5), vec2(6.5, 0.0), vec2(0.0, 6.5), vec2(-6.5, 0.0)].map(|d| *at + d);
                painter.add(Shape::convex_polygon(corners.to_vec(), SYMBOL_BACK, line));
            }
            Balance::Gravity => gravity_symbol(painter, *at, color),
        }
    }
}

/// Names and largest values of the curves on the wing, and whether they can be believed.
pub fn legend(engine: &Engine, l: Lang, ui: &Ui, top_right: Pos2) {
    let notes = &engine.lattice.notes;
    let mut rows: Vec<(Option<Color32>, String, String)> = vec![];
    let mut line = |color, name: &str, value: String| rows.push((Some(color), name.into(), l.digits(value)));
    if let Some([lift, induced, profile]) = notes.span_peaks {
        line(theme::LATTICE_LIFT, l.t("Kaldırma, cl·c / ort. veter", "Lift, cl·c / mean chord"), format!("{lift:.2}"));
        line(theme::LATTICE_INDUCED, l.t("İndüklenen sürükleme", "Induced drag"), format!("{induced:.4}"));
        line(theme::LATTICE_PROFILE, l.t("Profil sürüklemesi", "Profile drag"), format!("{profile:.4}"));
    }
    if let Some(angle) = notes.downwash {
        line(theme::LATTICE_DOWNWASH, l.t("Aşağı akım açısı", "Downwash angle"), format!("{angle:.1}°"));
    }
    if notes.transition {
        line(theme::LATTICE_TRANSITION, l.t("Geçiş: üst düz, alt kesik", "Transition: full above"), String::new());
    }
    let shown = !rows.is_empty() || notes.load_range.is_some() || notes.forces.is_some() || !notes.points.is_empty();
    if !shown {
        return;
    }
    let peaks = notes.span_peaks.is_some() || notes.downwash.is_some();
    let warning = match notes.trust {
        Trust::Good if notes.tilted => l.t("Eğik veya kaymış kanat: yaklaşık", "Tilted or shifted wing: approximate"),
        Trust::Good => "",
        Trust::Late => l.t("Yeniden hesaplanıyor…", "Calculating again…"),
        Trust::Moving => l.t("Hareketli model: duran hâlin değerleri", "Moving model: values at rest"),
        Trust::Stalled => l.t("Kopma açısının üstünde: geçerli değil", "Beyond stall: not valid"),
    };
    const WIDTH: f32 = 230.0;
    const ROW: f32 = 18.0;
    let title = 20.0;
    let height = title + rows.len() as f32 * ROW + if warning.is_empty() { 0.0 } else { ROW };
    let back = Rect::from_min_max(top_right - vec2(WIDTH, 0.0), top_right + vec2(0.0, height)).expand2(vec2(10.0, 6.0));
    let painter = ui.painter();
    painter.rect_filled(back, 5.0, OVERLAY_FILL);
    let (left, right) = (back.left() + 10.0, back.right() - 10.0);
    let mut y = back.top() + 6.0 + ROW * 0.5;
    let small = FontId::proportional(12.0);
    painter.text(pos2(left, y), Align2::LEFT_CENTER, format!("{}, Re {}", l.t("Hızlı hesap", "Fast analysis"), l.short_re(notes.re)), small.clone(), theme::TEXT);
    if peaks {
        painter.text(pos2(right, y), Align2::RIGHT_CENTER, l.t("en çok", "largest"), small.clone(), theme::MUTED);
    }
    y += title;
    for (color, name, value) in rows {
        if let Some(color) = color {
            painter.line_segment([pos2(left, y), pos2(left + 14.0, y)], Stroke::new(2.0, color));
        }
        painter.text(pos2(left + 22.0, y), Align2::LEFT_CENTER, name, small.clone(), theme::MUTED);
        painter.text(pos2(right, y), Align2::RIGHT_CENTER, value, FontId::monospace(11.0), theme::TEXT);
        y += ROW;
    }
    if !warning.is_empty() {
        painter.text(pos2(left, y), Align2::LEFT_CENTER, warning, small, theme::WARNING);
    }
}
