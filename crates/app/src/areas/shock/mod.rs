//! Faster than sound: a page of its own in place of the tunnel, with flows of its own. `slice` is live and simple, `turbulent` is worked out
//! first and then played.

mod slice;
mod turbulent;

use crate::{panels::bars, shell::{app::Studio, theme}};
use eframe::egui::*;
use k3d_core::{analysis::supersonic::Body, flow::tape::Tape};
use serde_json::{Value, json};
use std::sync::Arc;

pub use turbulent::{confirmed, current as current_recording, extras, follow_memory, is_shown as plays, shortcut, start_scripted, tape, video};

/// The names under which the start screen and the menu know the bodies.
pub const SCENES: [&str; 5] = ["shock wedge", "shock cone", "shock sphere", "shock rocket", "shock section"];

#[derive(Default)]
pub struct ShockPage {
    slice: slice::Page,
    turbulent: turbulent::Page,
    /// Which of the two is shown.
    recorded: bool,
}

/// From the start screen or the menu. Returns whether the name is one of these.
pub fn open(app: &mut Studio, name: &str) -> bool {
    let Some(i) = SCENES.iter().position(|s| *s == name) else { return false };
    slice::choose(app, Body::ALL[i]);
    show_page(app, false);
    true
}

/// The rocket of the scene, without its fins.
pub fn open_rocket(app: &mut Studio, mach: f32) {
    slice::choose_rocket(app, mach);
    app.panels.analysis = false;
    show_page(app, false);
}

/// A recording from a file.
pub fn open_recording(app: &mut Studio, tape: Arc<Tape>) {
    show_page(app, true);
    turbulent::open(app, tape);
}

/// The page with a recording: `fast`, or that of the tunnel.
pub fn show_recording(app: &mut Studio, fast: bool) {
    if fast {
        show_page(app, true);
    } else {
        (app.panels.shock, app.panels.start) = (false, false);
    }
}

fn show_page(app: &mut Studio, recorded: bool) {
    app.shock_page.recorded = recorded;
    (app.panels.shock, app.panels.start) = (true, false);
}

pub fn is_current(app: &Studio, name: &str) -> bool {
    app.panels.shock && !app.shock_page.recorded && SCENES.iter().position(|s| *s == name).is_some_and(|i| Body::ALL[i] == slice::body(app))
}

/// In place of the tunnel and its panels.
pub fn show(app: &mut Studio, ui: &mut Ui) {
    Panel::top("shock bar").exact_size(46.0).frame(theme::frame()).show(ui, |ui| bars::small(app, ui, kinds));
    if app.shock_page.recorded { turbulent::show(app, ui) } else { slice::show(app, ui) }
}

/// Which of the two flows, in the bar at the top, from right to left.
fn kinds(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let help = l.t("Kanatçıklarıyla bütün roket: önce hesaplanır, sonra istediğin hızda ve açıdan oynatılır.", "The whole rocket with its fins: worked out first, then played at any speed and from any side.");
    if theme::toggle(ui, app.shock_page.recorded, l.t("3B türbülanslı", "3D, turbulent")).on_hover_text(help).clicked() {
        app.shock_page.recorded = true;
    }
    if theme::toggle(ui, !app.shock_page.recorded, l.t("Kesit (canlı, 2B)", "Slice (live, 2D)")).clicked() {
        app.shock_page.recorded = false;
    }
}

/// For test scripts.
pub fn is_busy(app: &Studio) -> bool {
    app.panels.shock && if app.shock_page.recorded { turbulent::is_busy(app) } else { slice::is_busy(app) }
}

pub fn state(app: &Studio) -> Value {
    match app.panels.shock {
        false => Value::Null,
        true if app.shock_page.recorded => json!({ "recorded": turbulent::state(app) }),
        true => slice::state(app),
    }
}
