//! What to calculate, and what that will take.

use super::wanted;
use crate::{
    panels::player::{GO, about, megabytes},
    shell::{
        app::Studio,
        theme::{self, DEGREES, PLAIN},
    },
};
use eframe::egui::*;
use k3d_core::{
    analysis::supersonic,
    flow::{
        engine::Deck,
        fast::{ANGLES, Cost, Level, MACHS, SECONDS},
    },
    text::{Lang, Message},
};

pub fn show(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let (case, _) = wanted(app);
    let (costs, current) = app.shock_page.turbulent.desk.costs(&case);
    let making = app.shock_page.turbulent.desk.is_making();
    let from_scene = app.scene().is_led_by_rocket();
    ui.spacing_mut().item_spacing.y = 5.0;
    ui.add_enabled_ui(!making, |ui| {
        let page = &mut app.shock_page.turbulent;
        theme::caption(ui, l.t("Akış", "Flow"));
        let mut mach = page.mach as f32;
        if theme::slider(ui, "Mach", &mut mach, *MACHS.start() as f32..=*MACHS.end() as f32, PLAIN) {
            // As it is written.
            page.mach = (f64::from(mach) * 100.0).round() / 100.0;
        }
        let w = supersonic::wind(page.mach as f32);
        theme::note(ui, &l.digits(format!("{:.0} m/s, {:.0} km/{}", w.metres_per_second, 3.6 * w.metres_per_second, l.t("sa", "h"))));
        theme::slider(ui, l.t("Hücum açısı", "Angle of attack"), &mut page.alpha, ANGLES, DEGREES);
        page.alpha = (page.alpha * 10.0).round() / 10.0;
        let name = if from_scene { l.t("Sahnedeki roket", "Rocket of the scene") } else { l.t("Hazır roket", "Ready-made rocket") };
        theme::row(ui, l.t("Cisim", "Body"), name);
        if !from_scene {
            theme::note(ui, l.t("Sahnede roket yok. Bu akışta şimdilik yalnız roketler denendi.", "The scene has no rocket. Only rockets were tried in this flow so far."));
        }
        ui.add_space(4.0);
        theme::caption(ui, l.t("Hesap", "Calculation"));
        ui.horizontal(|ui| {
            for level in Level::ALL {
                if theme::toggle(ui, page.level == level, level.name(l)).clicked() {
                    page.level = level;
                }
            }
        })
        .response
        .on_hover_text(l.t("Resmin inceliği.", "How fine the picture is."));
    });
    let level = app.shock_page.turbulent.level;
    let cost = costs.map(|c| c[level as usize].clone());
    let tunnel = app.engine.sim.as_ref().map(|s| s.domain().cells()).zip(app.engine.controller.step_ms());
    let speed = app.shock_page.turbulent.desk.speed(tunnel);
    let obstacle = obstacle(app, cost.as_ref(), speed);
    let cost = cost.and_then(Result::ok);
    let dash = || String::from("–");
    let cells = |c: &Cost| match l {
        Lang::Turkish => format!("{:.0} milyon, çapta {:.0}", c.cells as f32 / 1e6, c.fineness),
        Lang::English => format!("{:.0} million, {:.0} per dia.", c.cells as f32 / 1e6, c.fineness),
    };
    theme::row(ui, l.t("Hücre", "Cells"), cost.as_ref().map_or_else(dash, cells));
    theme::row(ui, l.t("Bekleme", "Wait"), cost.as_ref().zip(speed).map_or_else(dash, |(c, s)| about(l, c.wait(SECONDS, s))));
    theme::row(ui, l.t("Yer", "Size"), cost.as_ref().map_or_else(dash, |c| format!("{} {}", l.t("yaklaşık", "about"), megabytes(c.bytes(SECONDS)))));
    ui.add_space(4.0);
    let go = Button::new(RichText::new(l.t("Hesapla ve kaydet", "Calculate and record")).color(theme::TEXT)).fill(GO);
    let go = ui.add_enabled_ui(!making && current && obstacle.is_none() && cost.is_some(), |ui| ui.add_sized([ui.available_width(), 32.0], go)).inner;
    theme::mark(ui, "fast go", go.rect);
    if go.clicked() {
        super::make(app);
    }
    if let Some(why) = obstacle.filter(|_| !making) {
        theme::warning(ui, why.text(l));
    }
    theme::note(ui, l.t(
        "Bu akış canlı değildir: önce hesaplanır, sonra istediğin hızda ve açıdan oynatılır.",
        "This flow is not live: it is worked out first, then played at any speed and from any side.",
    ));
}

/// Why it cannot be calculated here.
fn obstacle(app: &Studio, cost: Option<&Result<Cost, Message>>, speed: Option<f64>) -> Option<Message> {
    if app.software {
        return Some(Message::new("Bu hesap için bir ekran kartı gerekir.", "This calculation needs a graphics card."));
    }
    if matches!(app.engine.deck, Deck::Taking(_)) {
        return Some(Message::new("Tünelde bir kayıt hesaplanıyor; önce o bitsin.", "The tunnel is computing a recording; let it finish first."));
    }
    match cost? {
        Err(e) => Some(e.clone()),
        Ok(c) => c.obstacle(app.engine.tunnel.memory_budget, speed),
    }
}
