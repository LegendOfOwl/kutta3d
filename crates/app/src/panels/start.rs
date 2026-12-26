//! The first screen: what one wants to look at, the files used last, and a place for one's own.

use crate::{
    areas::{self, Start},
    shell::{
        app::{Replace, Studio},
        import::How,
        theme,
    },
};
use k3d_core::text::Lang;
use eframe::egui::*;
use std::{path::Path, time::SystemTime};

const GAP: f32 = 18.0;
/// Of a card below its picture: name, one line, the scenes.
const WORDS: f32 = 98.0;
const SIDE: f32 = 300.0;

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let bar = theme::frame();
    Panel::top("start menu").exact_size(46.0).frame(bar).show(ui, |ui| {
        ui.horizontal_centered(|ui| {
            super::bars::name(ui);
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                if theme::button(ui, l.t("English", "Türkçe")).clicked() {
                    app.set_language(l.other());
                }
            });
        });
    });
    let back = Frame::new().fill(theme::CANVAS).inner_margin(Margin::symmetric(36, 22));
    CentralPanel::default().frame(back).show(ui, |ui| {
        ui.label(RichText::new(l.t("Ne incelemek istiyorsun?", "What do you want to look at?")).size(28.0));
        ui.add_space(10.0);
        let room = ui.available_rect_before_wrap();
        let side = Rect::from_min_max(pos2(room.right() - SIDE, room.top()), room.max);
        let cards = room.with_max_x(side.left() - 40.0);
        choices(app, ui, cards);
        ui.scope_builder(UiBuilder::new().max_rect(side), |ui| files(app, ui));
    });
}

/// In two rows, as large as the window allows without stretching the pictures.
fn choices(app: &mut Studio, ui: &mut Ui, room: Rect) {
    let starts = areas::starts(app.lang);
    if app.start_pictures.is_empty() {
        app.start_pictures = starts.iter().map(|s| picture(ui.ctx(), s)).collect();
    }
    const COLUMNS: usize = 3;
    let width = (room.width() - (COLUMNS - 1) as f32 * GAP) / COLUMNS as f32;
    let tall = 0.5 * (room.height() - GAP) - WORDS;
    let picture = tall.min(width / 1.62).max(60.0);
    let size = vec2(width, picture + WORDS);
    for (i, start) in starts.iter().enumerate() {
        let at = room.min + vec2((i % COLUMNS) as f32 * (size.x + GAP), (i / COLUMNS) as f32 * (size.y + GAP));
        card(app, ui, start, i, Rect::from_min_size(at, size), picture);
    }
}

fn picture(ctx: &Context, start: &Start) -> TextureHandle {
    let image = image::load_from_memory(start.picture).map(|i| i.to_rgb8());
    let pixels = image.map_or_else(
        |_| ColorImage::filled([1, 1], theme::PANEL),
        |i| ColorImage::from_rgb([i.width() as usize, i.height() as usize], i.as_raw()),
    );
    ctx.load_texture(start.name, pixels, TextureOptions { mipmap_mode: Some(TextureFilter::Linear), ..TextureOptions::LINEAR })
}

fn card(app: &mut Studio, ui: &mut Ui, start: &Start, i: usize, rect: Rect, picture: f32) {
    let whole = ui.interact(rect, Id::unique(("start", i)), Sense::click()).on_hover_cursor(CursorIcon::PointingHand);
    theme::mark(ui, &format!("start {i}"), rect);
    let round = CornerRadius::same(9);
    ui.painter().rect_filled(rect, round, theme::PANEL);
    let top = rect.with_max_y(rect.top() + picture);
    // The middle of the picture, whatever shape the card has.
    let handle = &app.start_pictures[i];
    let (shown, own) = (top.aspect_ratio(), handle.aspect_ratio());
    let part = if shown > own { vec2(1.0, own / shown) } else { vec2(shown / own, 1.0) };
    let uv = Rect::from_center_size(pos2(0.5, 0.5), part);
    let corners = CornerRadius { sw: 0, se: 0, ..round };
    ui.painter().add(epaint::RectShape::filled(top, corners, Color32::WHITE).with_texture(handle.id(), uv));
    let edge = if whole.hovered() { theme::ACCENT } else { theme::RULE };
    ui.painter().rect_stroke(rect, round, Stroke::new(1.0, edge), StrokeKind::Inside);
    let words = Rect::from_min_max(top.left_bottom() + vec2(16.0, 10.0), rect.max - vec2(12.0, 8.0));
    let mut chosen = whole.clicked().then_some(start.scenes[0]);
    ui.scope_builder(UiBuilder::new().id_salt(("scenes", i)).max_rect(words), |ui| {
        ui.spacing_mut().item_spacing.y = 3.0;
        ui.add(Label::new(RichText::new(start.name).size(19.0)).selectable(false));
        ui.add(Label::new(RichText::new(start.about).color(theme::MUTED)).selectable(false));
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            let font = TextStyle::Button.resolve(ui.style());
            for name in start.scenes.iter().take(4) {
                let text = app.lang.name(name);
                let width = ui.painter().layout_no_wrap(text.into(), font.clone(), theme::TEXT).size().x + 2.0 * ui.spacing().button_padding.x;
                // In a narrow window the last ones are only in the menu at the top.
                if width <= ui.available_width() && theme::button(ui, text).clicked() {
                    chosen = Some(name);
                }
            }
        });
    });
    if let Some(name) = chosen {
        areas::open(app, name);
    }
}

fn files(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let known: Vec<_> = app.recent.iter().filter(|p| p.exists()).take(6).cloned().collect();
    if !known.is_empty() {
        ui.label(RichText::new(l.t("Son çalışmalar", "Recent")).size(16.0));
        ui.add_space(2.0);
        for path in known {
            let name = path.file_name().unwrap_or_default().to_string_lossy();
            let row = file_row(ui, &name, &age(&path, l)).on_hover_text(path.display().to_string());
            if row.clicked() {
                app.replace_scene(Replace::File(path));
            }
        }
        ui.add_space(20.0);
    }
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 118.0), Sense::click());
    theme::mark(ui, "start file", rect);
    let over = response.hovered() || ui.input(|i| !i.raw.hovered_files.is_empty());
    let edge = Stroke::new(1.0, if over { theme::ACCENT } else { Color32::from_rgb(61, 77, 91) });
    let c = rect.shrink(1.0);
    ui.painter().extend(Shape::dashed_line(&[c.left_top(), c.right_top(), c.right_bottom(), c.left_bottom(), c.left_top()], edge, 5.0, 4.0));
    let small = FontId::proportional(12.0);
    let line = |dy: f32, text: &str, font: FontId, color| ui.painter().text(rect.center() + vec2(0.0, dy), Align2::CENTER_CENTER, text, font, color);
    line(-30.0, l.t("Kendi modelini buraya bırak", "Drop your own model here"), FontId::proportional(15.0), theme::TEXT);
    line(-6.0, l.t("ya da dosya seç", "or choose a file"), FontId::proportional(14.0), theme::ACCENT);
    line(22.0, "STEP  STL  3MF  OBJ  GLB  PLY  OFF", small.clone(), theme::MUTED);
    line(39.0, "SVG  DAT  K3D  XFLR5 XML", small, theme::MUTED);
    if response.on_hover_cursor(CursorIcon::PointingHand).clicked() {
        app.open_dialog(How::Open);
    }
    if app.is_importing() {
        ui.add_space(12.0);
        ui.horizontal(|ui| {
            ui.spinner();
            theme::note(ui, l.t("Dosya okunuyor…", "Reading the file…"));
        });
    }
}

fn file_row(ui: &mut Ui, name: &str, age: &str) -> Response {
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 34.0), Sense::click());
    let color = if response.hovered() { theme::ACCENT } else { theme::TEXT };
    let when = ui.painter().text(rect.right_center(), Align2::RIGHT_CENTER, age, FontId::proportional(13.0), theme::MUTED);
    let mut job = text::LayoutJob::simple_singleline(name.into(), FontId::proportional(14.0), color);
    job.wrap = text::TextWrapping::truncate_at_width(when.left() - rect.left() - 12.0);
    let galley = ui.painter().layout_job(job);
    ui.painter().galley(pos2(rect.left(), rect.center().y - 0.5 * galley.size().y), galley, color);
    ui.painter().hline(rect.x_range(), rect.bottom(), Stroke::new(1.0, theme::RULE));
    response.on_hover_cursor(CursorIcon::PointingHand)
}

/// How long ago a file was written.
fn age(path: &Path, l: Lang) -> String {
    let since = path.metadata().and_then(|m| m.modified()).ok().and_then(|t| SystemTime::now().duration_since(t).ok());
    since.map_or_else(String::new, |s| in_words(s.as_secs() / 3600, l))
}

fn in_words(hours: u64, l: Lang) -> String {
    let count = |n: u64, tr: &str, en: &str| match l {
        Lang::Turkish => format!("{n} {tr} önce"),
        Lang::English => format!("{n} {en}{} ago", if n == 1 { "" } else { "s" }),
    };
    match hours {
        0 => l.t("az önce", "just now").into(),
        h @ 1..24 => count(h, "saat", "hour"),
        h if h < 24 * 60 => count(h / 24, "gün", "day"),
        h => count(h / (24 * 30), "ay", "month"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ages_in_words() {
        let tr = |h| in_words(h, Lang::Turkish);
        assert_eq!([tr(0), tr(3), tr(30), tr(24 * 70)], ["az önce", "3 saat önce", "1 gün önce", "2 ay önce"]);
        assert_eq!([1, 50].map(|h| in_words(h, Lang::English)), ["1 hour ago", "2 days ago"]);
    }
}
