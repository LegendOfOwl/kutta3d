//! The picture and the bar over it.

use crate::{
    panels::player::{self, GO, time_left},
    shell::{
        app::Studio,
        theme,
        viewport,
    },
};
use eframe::egui::*;
use k3d_core::{
    flow::fast::{Phase, State},
    text::Lang,
};
use k3d_render::{BodyColor, Field, ViewSettings, field_color};

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let (rect, response) = ui.allocate_exact_size(ui.available_size().max(Vec2::splat(1.0)), Sense::click_and_drag());
    theme::mark(ui, "fast picture", rect);
    let scale = ui.ctx().pixels_per_point();
    let (l, page) = (app.lang, &mut app.shock_page.turbulent);
    page.pixels = [rect.width(), rect.height()].map(|n| (n * scale).round().max(1.0) as u32);
    let texture = page.texture;
    let Some((_, camera, view)) = page.desk.picture() else {
        ui.painter_at(rect).rect_filled(rect, 0.0, theme::CANVAS);
        return without_picture(app, ui, rect);
    };
    if let Some(texture) = texture {
        ui.painter_at(rect).image(texture, rect, Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0)), Color32::WHITE);
    }
    viewport::steer(camera, ui, &response, rect, true);
    if view.body.color == BodyColor::Cp {
        let (end, palette) = (view.body.pressure, view.palette);
        let corner = rect.right_top() + vec2(-22.0, 58.0);
        // Of the usual colours, whose ends stand at 1.5.
        viewport::color_scale(ui, corner, l.t("Basınç katsayısı, Cp", "Pressure coefficient, Cp"), [-end, end], |v| field_color(palette, Field::Cp, 1.5 * v / end, 1.0));
    }
    let playing = matches!(page.desk.state, State::Playing(_));
    let (title, text) = if playing {
        (l.t("Kayıt oynuyor.", "Playing the recording."), l.t("Kamera serbest: sürükleyerek çevresinde dönün", "The camera is free: drag to look around"))
    } else {
        (l.t("Kayıt hesaplanıyor.", "Calculating the recording."), l.t("Resim hesapla birlikte ilerler", "The picture moves on with it"))
    };
    player::state_line(ui, rect, title, text);
    player::bar(ui, rect, |ui| if playing { play(app, ui) } else { take(app, ui) });
}

/// Nothing was calculated yet, or a thread is at work.
fn without_picture(app: &mut Studio, ui: &mut Ui, rect: Rect) {
    let l = app.lang;
    let waits = !app.shock_page.turbulent.desk.is_empty();
    let text = if waits { l.t("Hazırlanıyor…", "Preparing…") } else { l.t("Soldan hızı seçip “Hesapla ve kaydet”e basın.", "Choose the speed on the left and press “Calculate and record”.") };
    ui.painter().text(rect.center(), Align2::CENTER_CENTER, text, FontId::proportional(16.0), theme::MUTED);
    if waits {
        player::bar(ui, rect, |ui| {
            ui.horizontal(|ui| {
                ui.label(text);
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if theme::button(ui, l.t("Vazgeç", "Cancel")).clicked() {
                        super::give_up(app);
                    }
                });
            });
        });
    }
}

fn take(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let State::Taking(run) = &mut app.shock_page.turbulent.desk.state else { return };
    let (settling, share) = match run.phase() {
        Phase::Settling(share) => (true, share),
        Phase::Taking(share) => (false, share),
        Phase::Done => (false, 1.0),
    };
    let (done, left) = (run.recorded(), run.left());
    let mut give_up = false;
    ui.horizontal(|ui| {
        let text = if settling { l.t("Akış oturuyor", "The flow is settling").into() } else { l.digits(format!("{}, {done:.1} / {:.0} s", l.t("Hesaplanıyor", "Computing"), run.seconds())) };
        ui.label(text);
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let finish = theme::button_if(ui, !settling && done > 0.2, l.t("Burada bitir", "Finish here")).clicked();
            give_up = theme::button(ui, l.t("Vazgeç", "Cancel")).clicked();
            if finish {
                run.finish_early();
            }
            if let Some(left) = left {
                ui.add_space(6.0);
                ui.label(RichText::new(time_left(l, left)).color(theme::MUTED));
            }
        });
    });
    player::track(ui, share, if settling { theme::MUTED } else { GO }, false);
    if give_up {
        super::give_up(app);
    }
}

fn play(app: &mut Studio, ui: &mut Ui) {
    /// Narrower than this the layers get a row of their own.
    const ONE_ROW: f32 = 700.0;
    let l = app.lang;
    let State::Playing(p) = &mut app.shock_page.turbulent.desk.state else { return };
    let one_row = ui.available_width() >= ONE_ROW;
    let mut leave = false;
    ui.horizontal(|ui| {
        player::pace(ui, l, &mut p.running, &mut p.speed);
        if one_row {
            ui.separator();
            layers(&mut p.show.view, ui, l);
        }
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| leave = theme::button(ui, l.t("Kapat", "Close")).clicked());
    });
    if !one_row {
        ui.horizontal(|ui| layers(&mut p.show.view, ui, l));
    }
    player::timeline(ui, l, p.show.tape.seconds(), &mut p.at, &mut p.running);
    if leave {
        super::close(app);
    }
}

fn layers(view: &mut ViewSettings, ui: &mut Ui, l: Lang) {
    let painted = view.body.color != BodyColor::Neutral;
    let mut paint = painted;
    let all = [
        (&mut view.shocks.on, l.t("Şoklar", "Shocks"), l.t("Havanın birden sıkıştığı yerler.", "Where the air is squeezed at once.")),
        (&mut view.vortices.on, l.t("Duman", "Smoke"), l.t("İz: basıncını geri gelmez biçimde yitirmiş hava.", "The wake: air that has lost pressure for good.")),
        (&mut view.smoke.on, l.t("Duman çizgileri", "Smoke lines"), ""),
        (&mut paint, l.t("Yüzey basıncı", "Surface pressure"), ""),
    ];
    for (on, text, help) in all {
        let button = theme::toggle(ui, *on, text);
        let button = if help.is_empty() { button } else { button.on_hover_text(help) };
        if button.clicked() {
            *on ^= true;
        }
    }
    if paint != painted {
        view.body.color = if paint { BodyColor::Cp } else { BodyColor::Neutral };
    }
}
