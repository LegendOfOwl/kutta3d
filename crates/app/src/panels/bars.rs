//! The bar at the top with its menus.

use crate::{
    areas,
    shell::{
        app::{Replace, Studio},
        import::How,
        theme,
    },
};
use k3d_core::{
    project::export,
    text::Message,
};
use eframe::egui::*;

pub fn top(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal_centered(|ui| {
        let start = l.t("Başlangıç ekranı", "Start screen");
        let place = ui.scope(name).response.interact(Sense::click()).on_hover_text(start).on_hover_cursor(CursorIcon::PointingHand);
        theme::mark(ui, "logo", place.rect);
        if place.clicked() {
            app.panels.start = true;
        }
        ui.add_space(4.0);
        theme::menu(ui, areas::subject_name(app), "subject menu", |ui| subject_menu(app, ui));
        file_name(app, ui);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            theme::menu(ui, l.t("Diğer", "More"), "more menu", |ui| more_menu(app, ui));
            theme::menu(ui, l.t("Dosya", "File"), "file menu", |ui| file_menu(app, ui));
            compare_button(app, ui);
            if theme::toggle(ui, app.panels.analysis, l.t("Analiz", "Analysis")).on_hover_text("A").clicked() {
                app.panels.analysis ^= true;
            }
            if !app.panels.right && theme::button(ui, l.t("Ölçümler", "Measurements")).clicked() {
                app.panels.right = true;
            }
            if !app.panels.left && theme::button(ui, l.t("Ayarlar", "Settings")).clicked() {
                app.panels.left = true;
            }
        });
    });
}

/// Without what belongs to the tunnel. `more`: what the page puts to the left of the language.
pub fn small(app: &mut Studio, ui: &mut Ui, more: impl FnOnce(&mut Studio, &mut Ui)) {
    let l = app.lang;
    ui.horizontal_centered(|ui| {
        let place = ui.scope(name).response.interact(Sense::click()).on_hover_text(l.t("Başlangıç ekranı", "Start screen")).on_hover_cursor(CursorIcon::PointingHand);
        theme::mark(ui, "logo", place.rect);
        if place.clicked() {
            app.panels.start = true;
        }
        ui.add_space(4.0);
        theme::menu(ui, areas::subject_name(app), "subject menu", |ui| subject_menu(app, ui));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if theme::button(ui, l.t("English", "Türkçe")).clicked() {
                app.set_language(l.other());
            }
            ui.separator();
            more(app, ui);
        });
    });
}

/// The logo and the name beside it.
pub fn name(ui: &mut Ui) {
    logo(ui);
    ui.add(Label::new(RichText::new("Kutta 3D").size(20.0).strong()).selectable(false));
}

/// All ready scenes, by what they are about.
fn subject_menu(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.set_min_width(220.0);
    let current = if app.panels.shock { String::new() } else { app.scene().name.clone() };
    for start in areas::starts(l) {
        theme::caption(ui, start.name);
        ui.horizontal_wrapped(|ui| {
            ui.set_max_width(260.0);
            for name in start.scenes {
                if theme::toggle(ui, *name == current || areas::shock_is_current(app, name), l.name(name)).clicked() {
                    areas::open(app, name);
                    ui.close();
                }
            }
        });
    }
    ui.separator();
    if entry(ui, true, l.t("Başlangıç ekranı", "Start screen"), "Ctrl+N") {
        app.panels.start = true;
    }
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
pub fn entry(ui: &mut Ui, enabled: bool, text: &str, shortcut: &str) -> bool {
    let button = Button::new(text).shortcut_text(shortcut);
    ui.add_enabled(enabled, button).clicked()
}

fn file_menu(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.set_min_width(230.0);
    if entry(ui, true, l.t("Yeni", "New"), "Ctrl+N") {
        app.panels.start = true;
    }
    if entry(ui, true, l.t("Aç veya içe aktar…", "Open or import…"), "Ctrl+O") {
        app.open_dialog(How::Open);
    }
    if entry(ui, app.compare.is_some() || app.comparable().is_ok(), l.t("B olarak aç…", "Open as B…"), "") {
        app.open_dialog(How::Beside);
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
        let csv = export::polar_csv(&engine.metrics, engine.effective_re(), engine.cells_per_chord());
        app.export_csv("polar.csv", csv);
    }
    if entry(ui, true, l.t("Kuvvet geçmişini CSV olarak aktar…", "Export force history as CSV…"), "") {
        let csv = export::history_csv(&app.engine.metrics);
        app.export_csv("forces.csv", csv);
    }
    areas::export_entry(app, ui);
    if entry(ui, true, l.t("Ekran görüntüsü…", "Screenshot…"), "") {
        app.screenshot_dialog();
    }
    ui.separator();
    if entry(ui, true, l.t("Çık", "Quit"), "") {
        app.replace_scene(Replace::Quit);
    }
}

/// What one needs now and then.
fn more_menu(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.set_min_width(230.0);
    if entry(ui, app.history.can_undo(), l.t("Geri al", "Undo"), "Ctrl+Z") {
        app.undo();
    }
    if entry(ui, app.history.can_redo(), l.t("Yinele", "Redo"), "Ctrl+Y") {
        app.redo();
    }
    ui.separator();
    let mut timeline = app.panels.timeline && app.section_editor.is_none();
    if theme::checkbox(ui, &mut timeline, l.t("Zaman çizelgesi", "Timeline")).changed() {
        app.panels.timeline = timeline;
        app.section_editor = None;
    }
    ui.checkbox(&mut app.panels.left, l.t("Ayarlar, solda", "Settings, left"));
    ui.checkbox(&mut app.panels.right, l.t("Ölçümler, sağda", "Measurements, right"));
    ui.checkbox(&mut app.panels.overlay, l.t("Renk ölçekleri ve ipuçları", "Colour scales and hints"));
    if entry(ui, true, l.t("Arayüzü gizle", "Hide interface"), "") {
        app.panels.hidden = true;
        app.show_message(Message::new("Arayüzü geri getirmek için Esc", "Press Esc to bring the interface back"));
    }
    if entry(ui, true, l.t("Tam ekran", "Full screen"), "F11") {
        app.toggle_fullscreen();
    }
    ui.separator();
    if entry(ui, true, l.t("English", "Türkçe"), "") {
        app.set_language(l.other());
    }
    if entry(ui, true, l.t("Kısayollar", "Shortcuts"), "F1") {
        app.panels.help ^= true;
    }
}

/// Size of the grid, card and frame rate, at the end of the settings of the tunnel.
pub fn status(app: &Studio, ui: &mut Ui) {
    let l = app.lang;
    if let Some(sim) = &app.engine.sim {
        let million = sim.domain().cells() as f32 / 1e6;
        theme::row(ui, l.t("Hücre", "Cells"), format!("{million:.1} M · {:.0} {}", app.engine.cells_across(), app.engine.cells_name(l)));
    }
    // While paused, pictures are drawn only when something changes.
    if app.playback.running {
        theme::row(ui, l.t("Kare hızı", "Frame rate"), format!("{:.0} fps", app.fps));
    }
    let card = if app.software { l.t("Ekran kartı yok", "No graphics card") } else { &app.gpu_name };
    ui.add(Label::new(RichText::new(card).size(12.0).color(theme::MUTED)).truncate());
}
