//! The analysis window: its frame, its pages and the export menu. What stands on a page belongs to the area of
//! its subject, see `areas`.

use crate::{
    areas,
    shell::{app::Studio, theme},
};
use eframe::egui::*;

const SIDE: f32 = 250.0;
const PLACE: Pos2 = pos2(300.0, 84.0);

pub fn show(app: &mut Studio, ctx: &Context) {
    if !app.panels.analysis {
        return;
    }
    let l = app.lang;
    let pages = areas::pages(app);
    if pages.iter().all(|p| p.0 != app.analysis_page) {
        app.analysis_page = pages[0].0;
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
                ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| areas::page_settings(app, ui));
            });
            CentralPanel::default().show(ui, |ui| {
                ui.horizontal(|ui| {
                    for (page, name) in pages {
                        if theme::toggle(ui, app.analysis_page == page, name).clicked() {
                            app.analysis_page = page;
                        }
                    }
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| export_menu(app, ui));
                });
                ui.separator();
                ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| areas::page(app, ui));
            });
        });
    app.panels.analysis = open;
}

fn export_menu(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let name = l.t("Dışa aktar", "Export");
    let menu = ui.add_enabled_ui(areas::has_tables(app), |ui| {
        ui.menu_button(name, |ui| {
            ui.set_min_width(230.0);
            for (table, name, help) in areas::tables(app) {
                if theme::button(ui, name).on_hover_text(help).clicked() {
                    ui.close();
                    areas::export(app, table);
                }
            }
        })
    });
    theme::mark(ui, name, menu.response.rect);
}
