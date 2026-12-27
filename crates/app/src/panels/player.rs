//! What the bars of recordings have in common, in the tunnel and faster than sound: pause and pace, the line of time, how far something
//! is, and times and sizes in words.

use crate::shell::{
    theme,
    viewport::{OVERLAY_FILL, bar_area},
};
use eframe::egui::*;
use k3d_core::text::Lang;

pub const RED: Color32 = Color32::from_rgb(240, 104, 106);
pub const GO: Color32 = Color32::from_rgb(31, 111, 143);
const SPEEDS: [(&str, f32); 3] = [("¼", 0.25), ("½", 0.5), ("1", 1.0)];

pub fn box_frame() -> Frame {
    Frame::new().fill(OVERLAY_FILL.to_opaque()).stroke(Stroke::new(1.0, theme::RULE)).corner_radius(8.0)
}

/// Pause and pace of a recording, at the left end of its bar.
pub fn pace(ui: &mut Ui, l: Lang, running: &mut bool, speed: &mut f32) {
    let label = if *running { l.t("Duraklat", "Pause") } else { l.t("Sürdür", "Resume") };
    if theme::button(ui, label).on_hover_text("Space").clicked() {
        *running ^= true;
    }
    ui.separator();
    ui.label(RichText::new(l.t("Hız", "Speed")).color(theme::MUTED));
    for (name, value) in SPEEDS {
        if theme::toggle(ui, *speed == value, name).clicked() {
            *speed = value;
        }
    }
}

/// Over the picture at its bottom, for one recording or the work on it.
pub fn bar(ui: &Ui, rect: Rect, content: impl FnOnce(&mut Ui)) {
    let width = (rect.width() - 32.0).clamp(300.0, 1100.0);
    bar_area(rect).show(ui.ctx(), |ui| {
        box_frame().fill(OVERLAY_FILL).inner_margin(Margin::symmetric(14, 10)).show(ui, |ui| {
            ui.style_mut().wrap_mode = Some(TextWrapMode::Extend);
            ui.set_width(width - 28.0);
            ui.spacing_mut().item_spacing.x = 5.0;
            ui.spacing_mut().button_padding = vec2(9.0, 4.0);
            content(ui);
        });
    });
}

/// Where a recording is, second `at` of `length`. Whoever moves the handle stops the clock.
pub fn timeline(ui: &mut Ui, l: Lang, length: f32, at: &mut f32, running: &mut bool) {
    let length = length.max(1e-3);
    let response = track(ui, *at / length, GO, true);
    if let Some(pointer) = response.interact_pointer_pos() {
        *at = remap_clamp(pointer.x, response.rect.x_range(), 0.0..=length);
        // It follows the pointer instead of the clock.
        *running &= !response.dragged();
    }
    theme::mark(ui, "recording", response.rect);
    // Round seconds below it, some four to ten of them.
    let step = [0.5, 1.0, 2.0, 5.0].into_iter().find(|s| length / s <= 7.0).unwrap_or(5.0);
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 13.0), Sense::hover());
    let count = (length / step + 0.05) as u32;
    for i in 0..=count {
        let t = i as f32 * step;
        let last = i == count;
        let text = l.digits(format!("{t}")) + if i == 0 || last { " s" } else { "" };
        let align = if i == 0 { Align2::LEFT_TOP } else if length - t < 0.02 * length { Align2::RIGHT_TOP } else { Align2::CENTER_TOP };
        ui.painter().text(pos2(remap_clamp(t, 0.0..=length, rect.x_range()), rect.top()), align, text, FontId::proportional(12.0), theme::MUTED);
    }
}

/// Over the picture at its top: what one sees and what to do with it.
pub fn state_line(ui: &Ui, rect: Rect, title: &str, text: &str) {
    let at = rect.left_top() + vec2(14.0, 11.0);
    let font = FontId::proportional(12.0);
    ui.painter().circle_filled(at + vec2(5.0, 7.5), 4.5, RED);
    let title = ui.painter().text(at + vec2(17.0, 0.0), Align2::LEFT_TOP, title, font.clone(), theme::TEXT);
    ui.painter().text(title.right_top() + vec2(5.0, 0.0), Align2::LEFT_TOP, text, font, theme::MUTED);
}

/// How far something is, with a handle where it can be moved.
pub fn track(ui: &mut Ui, share: f32, color: Color32, handle: bool) -> Response {
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 18.0), if handle { Sense::click_and_drag() } else { Sense::hover() });
    let line = Rect::from_center_size(rect.center(), vec2(rect.width(), 5.0));
    let x = rect.left() + rect.width() * share.clamp(0.0, 1.0);
    ui.painter().rect_filled(line, 2.5, Color32::from_rgb(47, 61, 73));
    ui.painter().rect_filled(line.with_max_x(x), 2.5, color);
    if handle {
        let knob = Rect::from_center_size(pos2(x, rect.center().y), vec2(10.0, 16.0));
        ui.painter().rect(knob, 5.0, Color32::from_rgb(47, 61, 73), Stroke::new(1.3, theme::TEXT), StrokeKind::Middle);
    }
    response
}

/// A length of time that is only an estimate.
pub fn about(l: Lang, seconds: f32) -> String {
    if seconds < 90.0 {
        return format!("{} {:.0} {}", l.t("yaklaşık", "about"), (seconds / 5.0).ceil() * 5.0, l.t("saniye", "seconds"));
    }
    let halves = (seconds / 30.0).round();
    let minutes = if halves < 20.0 && halves % 2.0 != 0.0 { format!("{:.1}", halves * 0.5) } else { format!("{:.0}", (halves * 0.5).round()) };
    format!("{} {minutes} {}", l.t("yaklaşık", "about"), l.t("dakika", "minutes"))
}

pub fn time_left(l: Lang, seconds: f32) -> String {
    let s = (seconds / 5.0).ceil() as u32 * 5;
    match (s / 60, s % 60) {
        (0, s) if l == Lang::Turkish => format!("yaklaşık {s} saniye kaldı"),
        (m, 0) if l == Lang::Turkish => format!("yaklaşık {m} dakika kaldı"),
        (m, s) if l == Lang::Turkish => format!("yaklaşık {m} dakika {s} saniye kaldı"),
        (0, s) => format!("about {s} s left"),
        (m, s) => format!("about {m} min {s} s left"),
    }
}

pub fn megabytes(bytes: u64) -> String {
    let mb = bytes as f32 / 1e6;
    if mb >= 1000.0 { format!("{:.1} GB", mb / 1000.0) } else { format!("{:.0} MB", mb.max(1.0)) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn times_and_sizes_read_well() {
        let l = Lang::Turkish;
        assert_eq!([12.0, 88.0, 100.0, 141.0, 178.0, 3000.0].map(|s| about(l, s)), ["yaklaşık 15 saniye", "yaklaşık 90 saniye", "yaklaşık 1.5 dakika", "yaklaşık 2.5 dakika", "yaklaşık 3 dakika", "yaklaşık 50 dakika"]);
        assert_eq!([3.0, 60.0, 79.0].map(|s| time_left(l, s)), ["yaklaşık 5 saniye kaldı", "yaklaşık 1 dakika kaldı", "yaklaşık 1 dakika 20 saniye kaldı"]);
        assert_eq!([540_000_000, 1_080_000_000, 5].map(megabytes), ["540 MB", "1.1 GB", "1 MB"]);
    }
}
