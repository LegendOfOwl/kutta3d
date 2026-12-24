//! Menu bar and status bar.

use super::grouped;
use crate::{
    app::{Replace, Studio},
    files,
    i18n::Message,
    theme,
};
use eframe::egui::*;

pub fn top(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal_centered(|ui| {
        logo(ui);
        ui.label(RichText::new("Kutta 3D").size(20.0).strong());
        ui.add_space(6.0);
        ui.menu_button(l.t("Dosya", "File"), |ui| file_menu(app, ui));
        ui.menu_button(l.t("Düzen", "Edit"), |ui| edit_menu(app, ui));
        ui.menu_button(l.t("Pencere", "Window"), |ui| window_menu(app, ui));
        ui.separator();
        let running = app.playback.running;
        let label =
            if running { l.t("Akışı duraklat", "Pause flow") } else { l.t("Akışı sürdür", "Resume flow") };
        if theme::button(ui, label).on_hover_text("Space").clicked() {
            app.playback.running ^= true;
        }
        if theme::button(ui, l.t("Akışı sıfırla", "Reset flow")).on_hover_text(".").clicked() {
            app.engine.reset();
        }
        ui.separator();
        file_name(app, ui);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if theme::button(ui, l.t("Kısayollar", "Shortcuts")).on_hover_text("F1").clicked() {
                app.panels.help ^= true;
            }
            if theme::button(ui, l.t("English", "Türkçe")).clicked() {
                app.lang = l.other();
                app.select(app.selected);
            }
            if theme::toggle(ui, app.panels.analysis, l.t("Analiz", "Analysis")).on_hover_text("A").clicked() {
                app.panels.analysis ^= true;
            }
            compare_button(app, ui);
            let open = app.panels.timeline && app.section_editor.is_none();
            if theme::toggle(ui, open, l.t("Zaman çizelgesi", "Timeline")).clicked() {
                app.panels.timeline = !open;
                app.section_editor = None;
            }
            if !app.panels.right && theme::button(ui, l.t("Ölçümler", "Measurements")).clicked() {
                app.panels.right = true;
            }
            if !app.panels.left && theme::button(ui, l.t("Sahne", "Scene")).clicked() {
                app.panels.left = true;
            }
        });
    });
}

/// Greyed out with the reason where the card cannot do it. Pressed again it ends the comparison.
fn compare_button(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let on = app.history.beside.is_some();
    let trouble = if on { None } else { app.comparable().err() };
    let name = l.t("Karşılaştır", "Compare");
    let button = ui.add_enabled(on || trouble.is_none(), Button::selectable(on, name));
    theme::mark(ui, name, button.rect);
    let help = l.t(
        "Tasarımın şimdiki hâlini B olarak dondurur ve yanında gösterir; siz A'yı düzenlemeye devam edersiniz. Açı, rüzgâr, kamera ve katmanlar ikisinde de aynıdır. (C)",
        "Freezes the present design as B and shows it beside; you go on editing A. Angle, wind, camera and layers are the same for both. (C)",
    );
    let button = match trouble {
        Some(why) => button.on_disabled_hover_text(why.message().text(l)),
        None => button.on_hover_text(help),
    };
    if button.clicked() {
        app.toggle_comparison();
    }
}

fn logo(ui: &mut Ui) {
    let (rect, _) = ui.allocate_exact_size(vec2(32.0, 24.0), Sense::hover());
    let outline = [(1.0, 14.0), (6.0, 9.0), (14.0, 8.0), (30.0, 14.0), (13.0, 13.0), (4.0, 15.0)];
    let points = outline.iter().map(|(x, y)| rect.min + vec2(*x, *y)).collect();
    ui.painter().add(Shape::closed_line(points, Stroke::new(1.8, theme::ACCENT)));
}

/// The open file, with a dot while there are unsaved changes.
fn file_name(app: &Studio, ui: &mut Ui) {
    let name = match app.file.as_ref().and_then(|p| p.file_name()) {
        Some(name) => name.to_string_lossy().into_owned(),
        None => app.lang.name(&app.scene().name).to_string(),
    };
    let dirty = app.history.is_dirty();
    let text = if dirty { format!("{name} •") } else { name };
    let label = ui.add(Label::new(RichText::new(text).color(theme::MUTED)).truncate());
    if dirty {
        label.on_hover_text(app.lang.t("Kaydedilmemiş değişiklikler var", "There are unsaved changes"));
    }
}

/// A menu entry with its shortcut on the right. Closes the menu when clicked.
fn entry(ui: &mut Ui, enabled: bool, text: &str, shortcut: &str) -> bool {
    let button = Button::new(text).shortcut_text(shortcut);
    ui.add_enabled(enabled, button).clicked()
}

fn file_menu(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.set_min_width(230.0);
    if entry(ui, true, l.t("Yeni", "New"), "Ctrl+N") {
        app.replace_scene(Replace::Preset("wing".into()));
    }
    if entry(ui, true, l.t("Aç veya içe aktar…", "Open or import…"), "Ctrl+O") {
        app.open_dialog(crate::import::How::Open);
    }
    if entry(ui, app.compare.is_some() || app.comparable().is_ok(), l.t("B olarak aç…", "Open as B…"), "") {
        app.open_dialog(crate::import::How::Beside);
    }
    if entry(ui, true, l.t("Kaydet", "Save"), "Ctrl+S") {
        app.save(false);
    }
    if entry(ui, true, l.t("Farklı kaydet…", "Save as…"), "Ctrl+Shift+S") {
        app.save(true);
    }
    ui.separator();
    let has_polar = !app.engine.metrics.polar.is_empty();
    if entry(ui, has_polar, l.t("Poları CSV olarak aktar…", "Export polar as CSV…"), "") {
        let engine = &app.engine;
        let csv = files::polar_csv(&engine.metrics, engine.effective_re(), engine.cells_per_chord());
        app.export_csv("polar.csv", csv);
    }
    if entry(ui, true, l.t("Kuvvet geçmişini CSV olarak aktar…", "Export force history as CSV…"), "") {
        let csv = files::history_csv(&app.engine.metrics);
        app.export_csv("forces.csv", csv);
    }
    let wing = matches!(app.selected_object().map(|o| &o.shape), Some(k3d_geom::scene::Shape::Wing(_)));
    if entry(ui, wing, l.t("Seçili kanadı XFLR5 veya CSV olarak aktar…", "Export selected wing for XFLR5 or as CSV…"), "") {
        app.export_wing();
    }
    if entry(ui, true, l.t("Ekran görüntüsü…", "Screenshot…"), "") {
        app.screenshot_dialog();
    }
    ui.separator();
    if entry(ui, true, l.t("Çık", "Quit"), "") {
        app.replace_scene(Replace::Quit);
    }
}

fn edit_menu(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.set_min_width(190.0);
    if entry(ui, app.history.can_undo(), l.t("Geri al", "Undo"), "Ctrl+Z") {
        app.undo();
    }
    if entry(ui, app.history.can_redo(), l.t("Yinele", "Redo"), "Ctrl+Y") {
        app.redo();
    }
    ui.separator();
    let Some(index) = app.selected else { return };
    if entry(ui, true, l.t("Nesneyi çoğalt", "Duplicate object"), "Ctrl+D") {
        app.duplicate_object(index);
    }
    if entry(ui, true, l.t("Nesneyi sil", "Delete object"), "Delete") {
        app.remove_object(index);
    }
}

fn window_menu(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.set_min_width(210.0);
    ui.checkbox(&mut app.panels.left, l.t("Sahne paneli", "Scene panel"));
    ui.checkbox(&mut app.panels.right, l.t("Ölçümler", "Measurements"));
    ui.checkbox(&mut app.panels.timeline, l.t("Zaman çizelgesi", "Timeline"));
    ui.checkbox(&mut app.panels.overlay, l.t("Renk ölçekleri ve ipuçları", "Colour scales and hints"));
    ui.separator();
    if entry(ui, true, l.t("Arayüzü gizle", "Hide interface"), "") {
        app.panels.hidden = true;
        app.show_message(Message::new("Arayüzü geri getirmek için Esc", "Press Esc to bring the interface back"));
    }
    if entry(ui, true, l.t("Tam ekran", "Full screen"), "F11") {
        app.toggle_fullscreen();
    }
}

pub fn status(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal_centered(|ui| {
        let (dot, _) = ui.allocate_exact_size(vec2(8.0, 12.0), Sense::hover());
        let color = if app.playback.running { theme::ACCENT } else { theme::MUTED };
        ui.painter().circle_filled(dot.center(), 3.0, color);
        ui.small(if app.engine.is_building() {
            l.t("Geometri hazırlanıyor", "Building geometry")
        } else if app.playback.running {
            l.t("Akış sürüyor", "Flow running")
        } else {
            l.t("Duraklatıldı", "Paused")
        });
        ui.separator();
        if let Some(sim) = &app.engine.sim {
            let million = sim.domain().cells() as f32 / 1e6;
            let cells = l.t("M hücre", "M cells");
            let per_chord = app.engine.cells_name(l);
            ui.small(l.digits(format!("{million:.1} {cells} · {:.0} {per_chord}", app.engine.cells_per_chord())));
            ui.separator();
        }
        ui.small(format!("{} {}", l.t("Tünel Re", "Tunnel Re"), grouped(app.engine.effective_re())));
        ui.separator();
        let text = l.t("Sonuçlar nitel, doğrulanmış CFD değildir", "Results are qualitative, not validated CFD");
        ui.label(RichText::new(text).size(12.0).color(theme::MUTED));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            // While paused, pictures are drawn only when something changes.
            if app.playback.running {
                ui.small(format!("{:.0} fps", app.fps));
                ui.separator();
            }
            let (text, color) = if app.software {
                (l.t("Ekran kartı yok, işlemciyle çok yavaş", "No graphics card, very slow"), theme::WARNING)
            } else {
                (app.gpu_name.as_str(), theme::MUTED)
            };
            ui.add(Label::new(RichText::new(text).size(12.0).color(color)).truncate());
        });
    });
}
