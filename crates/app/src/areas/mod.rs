//! The parts of the interface that belong to one subject only: fields in the inspector, rows in the measurements,
//! plots, pages of the analysis window. One area per subject; they do not call each other.
//!
//! This file alone knows which subjects there are. The shell and the panels ask here, and each function passes the
//! question to the area that has the answer; where none has, the panels do what suits any body. A new subject gets a
//! file, a place in `Subject` and a line in the functions below in which it differs from other bodies.
//!
//! What the areas show is calculated in `crates/core/src/analysis`.

mod rocket;
mod rotor;
mod shock;
mod wing;

/// A handle on a wing that the mouse holds. The window keeps it from one frame to the next.
pub use wing::stations::StationDrag;
/// What the page that changes one measure of the wing is asked for, and its answers.
pub use wing::sweep::SweepPage;
/// Faster than sound, in place of the tunnel.
pub use shock::{
    ShockPage, confirmed as leave_fast, current_recording as fast_recording, extras as extras_of_fast, follow_memory as follow_fast_memory, is_busy as shock_is_busy, is_current as shock_is_current, open_recording as open_fast, plays as plays_fast, shortcut as fast_shortcut,
    show as show_shock, show_recording, start_scripted as start_fast, tape as fast_tape, video as video_of_fast,
};
/// Put the motor of a file into the rocket of the scene.
pub use rocket::flight::take_motor;
/// Likewise the page about flying.
pub use wing::flight::FlightPage;

use crate::{
    panels::measure::Shares,
    shell::{
        app::{Plot, Studio},
        gizmo::Projection,
        plots::Chart,
    },
};
use k3d_core::{
    flow::engine::Engine,
    project::{export::Table, setup::Page},
    text::{Lang, Message},
};
use eframe::egui::{Pos2, Rect, Response, Ui};
use k3d_geom::{
    profile::Profile,
    scene::{Object, Scene, Shape},
};
use k3d_render::Lattice;
use serde_json::Value;

/// What a scene is about.
#[derive(Clone, Copy, PartialEq)]
enum Subject {
    /// Also with a propeller in front of it.
    Wing,
    Rotor,
    Rocket,
    /// Anything else, or nothing.
    Body,
}

impl Subject {
    const ALL: [Subject; 4] = [Subject::Wing, Subject::Rotor, Subject::Rocket, Subject::Body];

    fn of(scene: &Scene) -> Self {
        match () {
            () if scene.is_led_by_rotor() => Subject::Rotor,
            () if scene.is_led_by_rocket() => Subject::Rocket,
            () if scene.has_wing() => Subject::Wing,
            () => Subject::Body,
        }
    }
}

/// One choice of the start screen.
pub struct Start {
    pub name: &'static str,
    pub about: &'static str,
    /// JPEG.
    pub picture: &'static [u8],
    /// Presets, the first of which a click on the picture opens; four have a button of their own.
    pub scenes: &'static [&'static str],
}

fn start_of(subject: Subject, l: Lang) -> Start {
    match subject {
        Subject::Wing => Start {
            name: l.t("Kanat ve uçak", "Wings and aircraft"),
            about: l.t("Kaldırma, sürükleme, kesit ve denge", "Lift, drag, sections and balance"),
            picture: include_bytes!("../../assets/start/wing.jpg"),
            scenes: &["wing", "sailplane", "airliner", "winglet", "delta", "flap_demo"],
        },
        Subject::Rotor => Start {
            name: l.t("Pervane ve helikopter", "Propellers and helicopters"),
            about: l.t("İtki, güç ve arkadaki hava", "Thrust, power and the air behind"),
            picture: include_bytes!("../../assets/start/rotor.jpg"),
            scenes: &["propeller", "windmill", "propeller_wing", "helicopter"],
        },
        Subject::Rocket => Start {
            name: l.t("Roket", "Rockets"),
            about: l.t("Kararlı mı, ne kadar yükselir", "Is it stable, how high does it go"),
            picture: include_bytes!("../../assets/start/rocket.jpg"),
            scenes: &["rocket"],
        },
        Subject::Body => Start {
            name: l.t("Serbest cisim", "Any other body"),
            about: l.t("Kendi modelin ya da hazır bir cisim", "Your own model or a ready one"),
            picture: include_bytes!("../../assets/start/body.jpg"),
            scenes: &["car", "sphere", "cylinder", "neko"],
        },
    }
}

fn shocks(l: Lang) -> Start {
    Start {
        name: l.t("Süpersonik", "Supersonic"),
        about: l.t("Şok dalgaları: koni, küre, roket burnu", "Shock waves: cone, sphere, rocket nose"),
        picture: include_bytes!("../../assets/start/shock.jpg"),
        scenes: &shock::SCENES,
    }
}

/// What one can begin with.
pub fn starts(l: Lang) -> [Start; 5] {
    let [a, b, c, d] = Subject::ALL.map(|s| start_of(s, l));
    [a, b, c, shocks(l), d]
}

/// One of the scenes of a `Start`.
pub fn open(app: &mut Studio, name: &str) {
    if !shock::open(app, name) {
        app.open_preset(name);
    }
}

/// What the scene is about, in the bar at the top.
pub fn subject_name(app: &Studio) -> &'static str {
    if app.panels.shock {
        return shocks(app.lang).name;
    }
    let subject = match Subject::of(app.scene()) {
        // Its blades are walls like those of any body, but nobody would look for it there.
        Subject::Body if has_windmill(app) => Subject::Rotor,
        subject => subject,
    };
    start_of(subject, app.lang).name
}

/// The object whose fields are shown first: the wing of an aircraft, not its fuselage.
pub fn first_object(scene: &Scene) -> Option<usize> {
    let wing = scene.objects.iter().position(|o| matches!(o.shape, Shape::Wing(_)));
    wing.filter(|_| Subject::of(scene) == Subject::Wing).or((!scene.objects.is_empty()).then_some(0))
}

/// The forces of the simulation are those on a wing. This is about the flow, which follows a change of the scene a
/// moment later.
pub fn measures_wing(app: &Studio) -> bool {
    app.engine.reference.is_some_and(|r| r.is_wing)
}

// ---- the panel on the left ----

/// The fields of an object whose shape belongs to one of the subjects. Returns whether it does.
pub fn fields(app: &mut Studio, ui: &mut Ui, index: usize, object: &Object) -> bool {
    match &object.shape {
        Shape::Wing(p) => wing::fields::show(app, ui, index, object, p),
        Shape::Rotor(_) => rotor::fields(app, ui, index),
        Shape::Rocket(p) => rocket::fields(app, ui, index, p),
        _ => return false,
    }
    true
}

/// Below headings of their own: what one changes less often.
pub fn more_fields(app: &mut Studio, ui: &mut Ui, index: usize, object: &Object) {
    if let Shape::Wing(p) = &object.shape {
        wing::fields::more(app, ui, index, object, p);
    }
}

/// Whether the spin of the animation is offered for this shape. A rotor has a rotation of its own.
pub fn may_spin(shape: &Shape) -> bool {
    !matches!(shape, Shape::Rotor(_) | Shape::Rocket(_))
}

/// Whether an outline that is dropped on the window becomes a section of a selected object of this shape.
pub fn takes_outline(shape: &Shape) -> bool {
    matches!(shape, Shape::Wing(_) | Shape::Rotor(_))
}

/// Give the outline from the file `name` to such an object. Returns what to tell the user.
pub fn take_outline(app: &mut Studio, index: usize, outline: Profile, name: &str) -> Message {
    match app.scene().objects[index].shape {
        Shape::Rotor(_) => rotor::take_outline(app, outline, name),
        _ => wing::fields::take_outline(app, index, outline, name),
    }
}

/// Switches in the layers tab for what the areas draw on the model.
pub fn layer_switches(on: &mut Lattice, ui: &mut Ui, l: Lang) {
    wing::analysis::lattice_switches(on, ui, l);
}

/// What the cells of the tunnel are counted along.
pub fn cells_name(app: &Studio) -> &'static str {
    let l = app.lang;
    match Subject::of(app.scene()) {
        Subject::Rocket => l.t("Hücre/çap", "Cells/diameter"),
        _ if measures_wing(app) => l.t("Hücre/veter", "Cells/chord"),
        _ => l.t("Hücre/boy", "Cells/length"),
    }
}

/// What the choice of the tunnel does not say.
pub fn tunnel_note(app: &Studio, ui: &mut Ui) {
    rotor::tunnel_note(app, ui);
}

// ---- the measurement panel ----

/// Numbers of the fast analysis that stand above those of the simulation.
pub fn summary(app: &Studio, ui: &mut Ui) {
    // Also of a propeller in front of a wing.
    rotor::summary(app, ui);
    if Subject::of(app.scene()) == Subject::Rocket {
        rocket::summary(app, ui);
    }
}

/// The simulation measures forces on walls only, and a rotor is none.
pub fn has_forces(app: &Studio) -> bool {
    app.engine.has_walls() || app.scene().main_rotor().is_none()
}

/// Whether the simulated lift and drag may stand there as large numbers. The drag of a rocket is far too high, so its
/// area writes other ones.
pub fn has_coefficients(app: &Studio) -> bool {
    Subject::of(app.scene()) != Subject::Rocket
}

/// Whether they are what one looks for first. Beside a rotor that leads they are those of its cabin alone, and turning
/// blades are looked at for their wake.
pub fn leads_with_coefficients(app: &Studio) -> bool {
    has_coefficients(app) && Subject::of(app.scene()) != Subject::Rotor && !has_windmill(app)
}

fn has_windmill(app: &Studio) -> bool {
    Subject::of(app.scene()) == Subject::Body && app.scene().objects.iter().any(|o| o.visible && matches!(o.shape, Shape::Windmill { .. }))
}

/// What to know about the large drag number, where it is not that of just any body.
pub fn drag_help(app: &Studio) -> Option<&'static str> {
    (app.readout.fast || measures_wing(app)).then(|| wing::measure::drag_help(app))
}

/// Why the fast analysis is not the large number.
pub fn analysis_note(app: &Studio) -> Option<&'static str> {
    wing::measure::standing_note(app)
}

/// What the coefficients are taken over, where that is unusual.
pub fn coefficients_note(app: &Studio, ui: &mut Ui) {
    rotor::unit_note(app, ui);
}

/// Of the drag of the fast analysis, where that is the large number.
pub fn drag_shares(app: &Studio) -> Option<Shares> {
    wing::measure::drag_shares(app)
}

/// What follows from the reference values of a wing. Returns whether they are those of one.
pub fn reference_rows(app: &Studio, ui: &mut Ui) -> bool {
    let wing = measures_wing(app);
    if wing {
        wing::measure::rows(app, ui);
    }
    wing
}

/// In which state the flow is. Means something for wings only: a blunt body always has a dead zone behind it.
pub fn flow_row(app: &Studio, ui: &mut Ui) {
    if measures_wing(app) {
        wing::measure::flow_state(app, ui);
    }
}

/// One Reynolds number describes the real thing. The blades of a rotor have their own, and in hover there is no other.
pub fn has_real_re(app: &Studio) -> bool {
    Subject::of(app.scene()) != Subject::Rotor
}

/// Size and speed of the real thing stand with the other fields of the object.
pub fn has_size_fields(app: &Studio) -> bool {
    Subject::of(app.scene()) == Subject::Rocket
}

/// The speed alone, where the size of the real thing is one of the fields of its object. Returns whether it is.
pub fn real_speed(app: &mut Studio, ui: &mut Ui) -> bool {
    match Subject::of(app.scene()) {
        Subject::Rotor => rotor::real_speed(app, ui),
        Subject::Rocket => rocket::real_speed(app, ui),
        Subject::Wing | Subject::Body => return false,
    }
    true
}

/// The one curve that says most about the subject, with its name; above all others.
pub fn main_chart(app: &Studio) -> Option<(&'static str, Chart<'_>)> {
    match Subject::of(app.scene()) {
        Subject::Wing => wing::measure::lift_chart(app),
        Subject::Rocket => Some((app.lang.t("Statik marj, açıya göre", "Margin over angle"), rocket::margin_chart(app))),
        Subject::Rotor | Subject::Body => None,
    }
}

// ---- the plot below it ----

/// The two plots beside history and lift curve. Where the chosen one belongs to another subject, that in its place
/// is chosen.
pub fn own_plots(app: &mut Studio) -> [(Plot, &'static str); 2] {
    let own = plots_of(Subject::of(app.scene()), app.lang);
    let place = Subject::ALL.iter().find_map(|s| plots_of(*s, app.lang).iter().position(|p| p.0 == app.plot));
    if let Some(place) = place {
        app.plot = own[place].0;
    }
    own
}

fn plots_of(subject: Subject, l: Lang) -> [(Plot, &'static str); 2] {
    match subject {
        Subject::Rocket => rocket::plots(l),
        Subject::Wing | Subject::Rotor | Subject::Body => wing::measure::plots(l),
    }
}

/// The chosen plot, with the curves of both designs, where it is one that a single subject has.
pub fn own_chart(app: &Studio) -> Chart<'_> {
    match app.plot {
        Plot::DragOverSpeed => rocket::drag_chart(app),
        Plot::Margin => rocket::margin_chart(app),
        Plot::Span => wing::measure::span_chart(app),
        Plot::History | Plot::Polar | Plot::DragPolar | Plot::Way => Chart::default(),
    }
}

/// Change a plot that all subjects have.
pub fn adapt_chart<'a>(app: &'a Studio, chart: &mut Chart<'a>) {
    if Subject::of(app.scene()) == Subject::Rocket {
        rocket::adapt_chart(app, chart);
    }
}

/// Below the plot, in place of the button that sweeps the angles. Returns whether there is something.
pub fn plot_note(app: &Studio, ui: &mut Ui) -> bool {
    let own = Subject::of(app.scene()) == Subject::Rocket;
    if own {
        rocket::plot_note(app, ui);
    }
    own
}

// ---- the picture ----

/// Marks on the model of one of the two flows; with their names if `labelled`.
pub fn marks(engine: &Engine, l: Lang, ui: &Ui, view: Projection, labelled: bool) {
    wing::picture::marks(engine, l, ui, view, labelled);
    rocket::marks(engine, l, ui, view, labelled);
}

/// The key of the curves on the model.
pub fn legend(engine: &Engine, l: Lang, ui: &Ui, top_right: Pos2) {
    wing::picture::legend(engine, l, ui, top_right);
}

/// Handles on the model that change its shape. Returns whether one of them has the pointer.
pub fn handles(app: &mut Studio, ui: &Ui, response: &Response, view: Projection) -> bool {
    wing::stations::mark(app, ui, response, view)
}

/// How the model acts on the flow, beyond what one sees.
pub fn flow_notes(app: &Studio, ui: &Ui, rect: Rect, view: Projection) {
    rotor::flow_notes(app, ui, rect, view);
}

/// The one line at the bottom, when something needs explaining.
pub fn hint(app: &Studio) -> Option<&str> {
    rotor::hint(app)
}

// ---- the analysis window and files ----

/// The pages of the window that have something to say about this scene; at least one.
pub fn pages(app: &Studio) -> Vec<(Page, &'static str)> {
    let mut pages = vec![];
    match Subject::of(app.scene()) {
        Subject::Rotor => {}
        Subject::Rocket => pages.push(rocket::flight::page(app.lang)),
        subject => {
            pages.extend(wing::analysis::pages(app.lang));
            if subject == Subject::Wing {
                pages.extend([wing::flight::page(app.lang), wing::sweep::page(app.lang)]);
            }
        }
    }
    if app.scene().main_rotor().is_some() {
        pages.push(rotor::page::PAGE);
    }
    pages
}

/// What the chosen page is calculated for, on the left of the window.
pub fn page_settings(app: &mut Studio, ui: &mut Ui) {
    match app.analysis_page {
        Page::Rotor => rotor::page::settings(app, ui),
        Page::Measures => wing::sweep::compare(app, ui),
        Page::Flight if Subject::of(app.scene()) == Subject::Rocket => rocket::flight::settings(app, ui),
        Page::Flight => wing::flight::settings(app, ui),
        Page::Wing | Page::Section | Page::Span | Page::Stability => wing::analysis::settings(app, ui),
    }
}

/// The chosen page.
pub fn page(app: &mut Studio, ui: &mut Ui) {
    match app.analysis_page {
        Page::Rotor => rotor::page::show(app, ui),
        Page::Measures => wing::sweep::show(app, ui),
        Page::Flight if Subject::of(app.scene()) == Subject::Rocket => rocket::flight::show(app, ui),
        Page::Flight => wing::flight::show(app, ui),
        Page::Wing | Page::Section | Page::Span | Page::Stability => wing::analysis::show(app, ui),
    }
}

/// The tables that belong to the chosen page: kind, name, what is in it.
pub fn tables(app: &Studio) -> Vec<(Table, &'static str, &'static str)> {
    match app.analysis_page {
        Page::Rotor => rotor::page::tables(app.lang).into(),
        Page::Measures => wing::sweep::tables(app.lang).into(),
        Page::Flight if Subject::of(app.scene()) == Subject::Rocket => rocket::flight::tables(app.lang).into(),
        Page::Flight => wing::flight::tables(app.lang).into(),
        Page::Wing | Page::Section | Page::Span | Page::Stability => wing::export::tables(app.lang).into(),
    }
}

/// Whether there are results to put into them.
pub fn has_tables(app: &Studio) -> bool {
    match app.analysis_page {
        Page::Rotor => rotor::page::has_tables(app),
        Page::Measures => wing::sweep::has_tables(app),
        Page::Flight if Subject::of(app.scene()) == Subject::Rocket => rocket::flight::has_tables(app),
        Page::Flight => wing::flight::has_tables(app),
        Page::Wing | Page::Section | Page::Span | Page::Stability => app.analysis.report.is_some(),
    }
}

/// Ask where to put a table and write it.
pub fn export(app: &mut Studio, table: Table) {
    match table {
        Table::RotorCurve | Table::BladeLoads => rotor::page::export(app, table),
        Table::Measures => wing::sweep::export(app),
        Table::Flight => wing::flight::export(app),
        Table::Launch => rocket::flight::export(app),
        Table::WingPolar | Table::Span | Table::SectionPolars | Table::SectionTexts => wing::export::export(app, table),
    }
}

/// In the file menu, for the selected object.
pub fn export_entry(app: &mut Studio, ui: &mut Ui) {
    wing::export::menu_entry(app, ui);
}

/// For test scripts: name and value.
pub fn state(app: &Studio) -> [(&'static str, Value); 8] {
    let [sections, wing] = wing::fields::state(app);
    [("rotors", rotor::state(app)), ("rocket", rocket::state(app)), ("launch", rocket::flight::state(app)), ("sections", sections), ("wing", wing), ("measures", wing::sweep::state(app)), ("flight", wing::flight::state(app)), ("supersonic", shock::state(app))]
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::presets;

    #[test]
    fn every_scene_can_be_chosen_once() {
        let mut shown: Vec<&str> = starts(Lang::English).iter().flat_map(|s| s.scenes.to_vec()).filter(|s| !shock::SCENES.contains(s)).collect();
        let mut all = presets::NAMES.to_vec();
        shown.sort_unstable();
        all.sort_unstable();
        assert_eq!(shown, all);
        // The first is of the subject that its card names.
        assert!(image::load_from_memory(shocks(Lang::English).picture).is_ok_and(|i| i.width() == 760));
        for (subject, start) in Subject::ALL.map(|s| (s, start_of(s, Lang::English))) {
            let scene = presets::get(start.scenes[0]).unwrap();
            assert!(Subject::of(&scene) == subject, "{}", start.name);
            assert!(image::load_from_memory(start.picture).is_ok_and(|i| i.width() == 760));
        }
        let airliner = presets::get("airliner").unwrap();
        assert!(matches!(airliner.objects[first_object(&airliner).unwrap()].shape, Shape::Wing(_)));
    }
}
