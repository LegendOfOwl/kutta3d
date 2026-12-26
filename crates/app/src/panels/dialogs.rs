//! Help, the unsaved-changes question, and messages.

use crate::shell::{app::Studio, theme};
use k3d_core::text::Lang;
use eframe::egui::*;
use std::time::Duration;

const KEYS_WIDTH: f32 = 118.0;
pub const MESSAGE_TIME: Duration = Duration::from_secs(8);

pub fn show(app: &mut Studio, ctx: &Context) {
    if app.panels.help {
        help(app, ctx);
    }
    if app.guarded.is_some() {
        unsaved_changes(app, ctx);
    }
    super::tape::dialog(app, ctx);
    message(app, ctx);
}

fn help(app: &mut Studio, ctx: &Context) {
    let l = app.lang;
    let window = Window::new(l.t("Klavye ve fare", "Keyboard and mouse")).id(Id::unique("help"));
    window
        .open(&mut app.panels.help)
        .resizable(false)
        .collapsible(false)
        .anchor(Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ctx, |ui| {
            ui.set_width(780.0);
            ui.columns(2, |columns| {
                for (column, groups) in columns.iter_mut().zip(shortcuts(l).chunks(2)) {
                    for (title, rows) in groups {
                        theme::caption(column, title);
                        for (keys, action) in rows {
                            column.horizontal(|ui| {
                                ui.allocate_ui_with_layout(
                                    vec2(KEYS_WIDTH, 20.0),
                                    Layout::left_to_right(Align::Center),
                                    |ui| {
                                        ui.set_min_width(KEYS_WIDTH);
                                        ui.label(RichText::new(*keys).color(theme::ACCENT));
                                    },
                                );
                                ui.label(*action);
                            });
                        }
                    }
                }
            });
        });
}

type Group = (&'static str, Vec<(&'static str, &'static str)>);

fn shortcuts(l: Lang) -> [Group; 4] {
    [
        (
            l.t("Akış", "Flow"),
            vec![
                ("Space", l.t("duraklat, sürdür", "pause, resume")),
                ("N", l.t("tek adım", "single step")),
                (".", l.t("akışı sıfırla", "reset the flow")),
                (l.t("yukarı, aşağı ok", "up, down arrow"), l.t("hücum açısı ±1°", "angle of attack ±1°")),
                ("[  ]", l.t("giriş hızı", "inlet speed")),
                ("Tab", l.t("sıradaki NACA kesiti", "next NACA section")),
                ("L", l.t("canlandırmayı oynat", "play the animation")),
            ],
        ),
        (
            l.t("Görünüm", "View"),
            vec![
                ("Q  D", l.t("duman, boya", "smoke, dye")),
                ("B  S", l.t("duman çizgileri, akım çizgileri", "smoke lines, streamlines")),
                ("H  P", l.t("hava ızgarası, yağmur ve toz", "air grid, rain and dust")),
                ("V", l.t("kesit: hız, basınç, girdap, helisellik, Q", "slice: speed, pressure, vorticity, helicity, Q")),
                ("A", l.t("analiz penceresi", "analysis window")),
                ("C", l.t("iki tasarımı karşılaştır", "compare two designs")),
                ("G", l.t("parlama", "glow")),
                ("F", l.t("modeli çerçevele", "frame the model")),
                ("1  3  7", l.t("yandan, arkadan, üstten", "side, back, top")),
                ("F11", l.t("tam ekran", "full screen")),
            ],
        ),
        (
            l.t("Düzenleme", "Editing"),
            vec![
                ("W  E  R", l.t("taşı, döndür, ölçekle", "move, rotate, scale")),
                ("Ctrl", l.t("sürüklerken adımlı", "snap while dragging")),
                ("Esc", l.t("seçim aracı", "select tool")),
                ("Delete", l.t("düğümü, anahtarı veya nesneyi sil", "delete node, key or object")),
                ("Ctrl+D", l.t("nesneyi çoğalt", "duplicate object")),
                ("Ctrl+Z  Ctrl+Y", l.t("geri al, yinele", "undo, redo")),
                ("Ctrl+S  O  N", l.t("kaydet, aç, yeni", "save, open, new")),
            ],
        ),
        (
            l.t("Fare", "Mouse"),
            vec![
                (l.t("sol sürükle", "left drag"), l.t("çevresinde dön", "orbit")),
                (l.t("sağ sürükle", "right drag"), l.t("kaydır", "pan")),
                (l.t("tekerlek", "wheel"), l.t("yakınlaş", "zoom")),
                (l.t("tıkla", "click"), l.t("nesne seç", "select an object")),
            ],
        ),
    ]
}

fn unsaved_changes(app: &mut Studio, ctx: &Context) {
    let l = app.lang;
    Modal::new(Id::unique("unsaved changes")).show(ctx, |ui| {
        ui.set_width(380.0);
        theme::heading(ui, l.t("Değişiklikler kaydedilsin mi?", "Save your changes?"));
        ui.add_space(4.0);
        ui.label(l.t(
            "Sahnede kaydedilmemiş değişiklikler var. Kaydetmezseniz kaybolur.",
            "The scene has unsaved changes. They are lost if you do not save them.",
        ));
        ui.add_space(8.0);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let save = theme::button(ui, l.t("Kaydet", "Save")).clicked();
            let discard = theme::button(ui, l.t("Kaydetme", "Do not save")).clicked();
            if theme::button(ui, l.t("Vazgeç", "Cancel")).clicked() {
                app.guarded = None;
            }
            if (discard || (save && app.save(false)))
                && let Some(next) = app.guarded.take()
            {
                app.replace_scene_now(next);
            }
        });
    });
}

fn message(app: &mut Studio, ctx: &Context) {
    let Some((message, since)) = &app.toast else { return };
    if since.elapsed() >= MESSAGE_TIME {
        app.toast = None;
        return;
    }
    let text = message.text(app.lang).to_string();
    let area = Area::new(Id::unique("message")).anchor(Align2::CENTER_TOP, vec2(0.0, 100.0)).order(Order::Foreground);
    let clicked = area
        .show(ctx, |ui| {
            Frame::popup(ui.style())
                .inner_margin(Margin::symmetric(14, 9))
                .show(ui, |ui| {
                    ui.set_max_width(520.0);
                    ui.add(Label::new(text).wrap().sense(Sense::click())).clicked()
                })
                .inner
        })
        .inner;
    if clicked {
        app.toast = None;
    }
}
