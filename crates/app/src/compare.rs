//! Two designs side by side: A is the scene that is edited, B a frozen copy of an earlier state. B
//! has a flow, a renderer and a fast analysis of its own; everything else (air, angle, camera,
//! layers) is that of A. Both flows have the same box and cells and take the same steps.

use crate::{
    analysis::{Analysis, Report, same_re},
    app::Studio,
    builder::{Change, Tunnel},
    engine::{Engine, LiftTrust},
    i18n::{Lang, Message},
    metrics::Steadiness,
    readout::{Present, Readout, Standing},
    tuning::{self, TooWeak},
};
use eframe::{egui::TextureId, egui_wgpu::RenderState};
use k3d_geom::{
    rotor::RotorKind,
    scene::{Scene, Shape, SurfaceFlow},
    types::Domain,
};
use k3d_render::Camera;
use std::{sync::Arc, time::Instant};

/// The second flow, beside the engine of the first. Knows nothing of the window, so that films can
/// use it as well.
pub struct Pair {
    pub engine: Engine,
    /// As it was frozen.
    design: Arc<Scene>,
    /// What belongs to the air and not to the design, last taken from the first scene.
    air: (bool, SurfaceFlow),
    asked: Option<Domain>,
}

/// The design with the ground and the surface flow of the scene that it is compared with.
fn in_the_same_air(design: &Arc<Scene>, (ground, surface): (bool, SurfaceFlow)) -> Arc<Scene> {
    if (design.ground, design.surface) == (ground, surface) {
        return design.clone();
    }
    Arc::new(Scene { ground, surface, ..(**design).clone() })
}

/// The reference length is that of each model.
fn same_box(a: &Domain, b: &Domain) -> bool {
    Domain { ref_len: 0.0, ..*a } == Domain { ref_len: 0.0, ..*b }
}

impl Pair {
    /// The first flow gets a new box for both of `million_cells`.
    pub fn new(first: &mut Engine, design: Arc<Scene>, million_cells: u32) -> Self {
        first.tunnel = Tunnel { million_cells, ..first.tunnel.halved() };
        let air = (first.scene.ground, first.scene.surface);
        let scene = in_the_same_air(&design, air);
        first.beside = Some(scene.clone());
        first.request_again(Change::Tunnel);
        Pair { engine: first.twin(scene), design, air, asked: None }
    }

    pub fn design(&self) -> &Arc<Scene> {
        &self.design
    }

    pub fn set_design(&mut self, first: &mut Engine, design: Arc<Scene>) {
        self.design = design;
        self.engine.metrics.polar.clear();
        self.rebuild(first);
    }

    fn rebuild(&mut self, first: &mut Engine) {
        let scene = in_the_same_air(&self.design, self.air);
        first.beside = Some(scene.clone());
        // The first flow asks for another box by itself when the new pair needs one.
        first.request_again(Change::Geometry);
        self.engine.show_other(scene);
    }

    /// Call once per frame, after the first engine was updated. Returns whether both flows may
    /// advance now: until then neither does.
    pub fn follow(&mut self, first: &mut Engine) -> bool {
        self.engine.lost |= first.lost;
        if first.lost {
            return false;
        }
        self.engine.editing = first.editing;
        let air = (first.scene.ground, first.scene.surface);
        if air != self.air {
            self.air = air;
            self.engine.metrics.polar.clear();
            self.rebuild(first);
        }
        self.engine.update();
        if std::mem::take(&mut self.engine.wants_box) && !first.is_box_due() {
            first.request_again(Change::Tunnel);
        }
        self.engine.mirror(first);
        let Some(box_) = first.sim.as_ref().map(|s| *s.domain()) else { return false };
        let fits = self.engine.sim.as_ref().is_some_and(|s| same_box(s.domain(), &box_));
        if !fits {
            if !first.is_box_due() && !self.asked.is_some_and(|a| same_box(&a, &box_)) {
                self.asked = Some(box_);
                self.engine.follow_box(box_);
            }
            return false;
        }
        self.asked = Some(box_);
        if first.is_loading_scene() {
            return false;
        }
        // Rotors push both flows from the same step on, in the same wind.
        if !(first.rotors_ready() && self.engine.rotors_ready()) {
            return false;
        }
        let both = [&*first, &self.engine];
        let shared = both.iter().any(|e| e.rotors.good().next().is_some()).then(|| both.iter().map(|e| e.least_wind()).fold(first.real[1].max(0.01), f32::max));
        let shared = shared.map(|wind| [wind, first.wake_in(wind).max(self.engine.wake_in(wind))]);
        (first.shared_wind, self.engine.shared_wind) = (shared, shared);
        // One of them started anew: a new box, a reset by the user, an unstable flow.
        let steps = |e: &Engine| e.sim.as_ref().map_or(0, |s| s.steps_done());
        match steps(first).cmp(&steps(&self.engine)) {
            std::cmp::Ordering::Greater => first.reset(),
            std::cmp::Ordering::Less => self.engine.reset(),
            std::cmp::Ordering::Equal => {}
        }
        true
    }

    /// The frame of the second flow, after that of the first.
    pub fn tick(&mut self, first: &Engine, steps: u32, frame_ms: f32) {
        self.engine.note_playhead(first);
        if !first.lost {
            self.engine.tick(steps, frame_ms, None);
        }
    }

    /// Give the first flow its tunnel back.
    pub fn end(self, first: &mut Engine, tunnel: (u32, u64)) {
        (first.beside, first.shared_wind) = (None, None);
        (first.tunnel.million_cells, first.tunnel.memory_budget) = tunnel;
    }
}

/// A comparison in the window.
pub struct Comparison {
    pub pair: Pair,
    pub analysis: Analysis,
    pub readout: Readout,
    pub texture: TextureId,
    /// Cells and memory of the tunnel before.
    tunnel: (u32, u64),
    /// Both flows advanced in this frame.
    pub running: bool,
    /// The camera before, and as it was set for the two pictures.
    camera: [Camera; 2],
    /// B is another model than A: look again when it is there.
    look_again: bool,
}

impl Comparison {
    fn new(first: &mut Engine, design: Arc<Scene>, million_cells: u32, render_state: &RenderState) -> Self {
        let tunnel = (first.tunnel.million_cells, first.tunnel.memory_budget);
        let mut pair = Pair::new(first, design, million_cells);
        let (w, h) = first.render.size();
        pair.engine.render.resize(w, h);
        let texture = render_state.renderer.write().register_native_texture(
            &render_state.device,
            pair.engine.render.output(),
            wgpu::FilterMode::Linear,
        );
        let look_again = **pair.design() != *first.scene;
        Comparison {
            pair,
            analysis: Analysis::spawn(),
            readout: Readout::default(),
            texture,
            tunnel,
            running: false,
            camera: [first.camera; 2],
            look_again,
        }
    }
}

/// Ask the fast analysis for the model of an engine, and decide which numbers can be shown.
pub fn follow_analysis(engine: &mut Engine, analysis: &mut Analysis, readout: &mut Readout) {
    let e = engine;
    e.lattice.re = analysis.settings.re();
    if analysis.follow(&e.scene, if e.playing { 0.0 } else { e.playhead }, [e.alpha, e.beta]) {
        e.lattice.report = analysis.report.clone();
    }
    let present = Present {
        scene: &e.scene,
        alpha: e.alpha,
        beta: e.beta,
        re: analysis.settings.re(),
        playhead: e.playhead,
        playing: e.playing,
        moving: e.metrics.is_moving() || e.control_override.is_some(),
    };
    readout.follow(analysis.report.as_ref(), &present, Instant::now());
}

impl Studio {
    /// Why two flows cannot run on this card, or the cells for each of them.
    pub fn comparable(&self) -> Result<u32, TooWeak> {
        if self.software {
            return Err(TooWeak::Speed);
        }
        let e = &self.engine;
        let cells = e.sim.as_ref().map(|s| s.domain().cells() as f32 / 1e6);
        let per_million = e.controller.step_ms().zip(cells).map(|(ms, cells)| ms / cells);
        tuning::common(&e.tunnel, per_million)
    }

    /// Freeze the present design as B, or end the comparison.
    pub fn toggle_comparison(&mut self) {
        let design = self.history.beside.is_none().then(|| self.history.scene.clone());
        self.compare_with(design);
    }

    /// B becomes this design; None ends the comparison. One step of undo.
    pub fn compare_with(&mut self, design: Option<Arc<Scene>>) {
        if design.is_none() && self.history.beside.is_none() {
            return;
        }
        if self.compare.is_none()
            && let Err(why) = self.comparable()
        {
            return self.show_message(why.message());
        }
        self.note_setup();
        self.history.set_beside(design);
    }

    /// A becomes the present design as B again.
    pub fn update_beside(&mut self) {
        self.compare_with(Some(self.history.scene.clone()));
    }

    /// Edit B and keep A.
    pub fn swap_designs(&mut self) {
        self.end_sweep();
        self.note_setup();
        let before = self.history.scene.rotor_diameter();
        if self.history.swap() {
            if let (true, Some(before), Some(now)) = (self.scene().is_led_by_rotor(), before, self.scene().rotor_diameter()) {
                // Each rotor keeps its own size in metres.
                self.analysis.settings.chord_m *= now / before;
                let setup = self.setup();
                self.history.adopt(setup);
            }
            // The open file holds the other design; saving must not write this one over it.
            self.file = None;
            self.after_history_jump();
        }
    }

    /// Bring the second flow in line with the undo history, which decides whether there is one.
    pub fn follow_comparison(&mut self) {
        let full = std::mem::take(&mut self.engine.out_of_memory);
        let refused = std::mem::take(&mut self.engine.tunnel_refused);
        if let Some(c) = &mut self.compare {
            let error = c.pair.engine.error.take();
            if !(full || refused || c.pair.engine.tunnel_refused) {
                // Such as an unstable flow, which starts anew by itself.
                self.engine.error = self.engine.error.take().or(error);
            } else {
                let reason = error.or_else(|| self.engine.error.take());
                self.history.beside = None;
                self.close_comparison();
                let reason = match reason {
                    Some(m) if !full => m.text(self.lang).to_string(),
                    _ => TooWeak::Memory.message().text(self.lang).to_string(),
                };
                self.engine.error = Some(Message::with_detail("Karşılaştırma bitti", "The comparison ended", reason));
                return;
            }
        }
        match (self.history.beside.clone(), &mut self.compare) {
            (None, None) => {}
            (None, Some(_)) => self.close_comparison(),
            (Some(design), None) => match self.comparable() {
                Ok(cells) => self.open_comparison(design, cells),
                Err(why) => {
                    self.history.beside = None;
                    self.show_message(why.message());
                }
            },
            (Some(design), Some(c)) => {
                if !Arc::ptr_eq(&design, c.pair.design()) {
                    if *design == **c.pair.design() {
                        self.history.beside = Some(c.pair.design().clone());
                    } else {
                        c.pair.set_design(&mut self.engine, design);
                    }
                }
            }
        }
        let Some(c) = &mut self.compare else { return };
        c.running = c.pair.follow(&mut self.engine);
        if c.running && std::mem::take(&mut c.look_again) {
            self.frame_models();
        }
    }

    /// Point the camera at the model, or at both.
    pub fn frame_models(&mut self) {
        let other = self.compare.as_ref().and_then(|c| c.pair.engine.bounds());
        self.engine.frame_beside(other);
        if let Some(c) = &mut self.compare {
            c.camera[1] = self.engine.camera;
        }
    }

    fn open_comparison(&mut self, design: Arc<Scene>, cells: u32) {
        let render_state = self.render_state().clone();
        self.compare = Some(Comparison::new(&mut self.engine, design, cells, &render_state));
        self.engine.metrics.polar.clear();
        self.frame_soon();
    }

    fn close_comparison(&mut self) {
        let Some(c) = self.compare.take() else { return };
        self.render_state().renderer.write().free_texture(&c.texture);
        c.pair.end(&mut self.engine, c.tunnel);
        self.change_tunnel();
        self.analysis.beside = None;
        self.engine.lattice.beside = None;
        if self.engine.camera == c.camera[1] {
            self.engine.camera = c.camera[0];
        }
    }

    /// The fast analysis of B, for the same real size, speed and air.
    pub fn analyse_beside(&mut self) {
        let Some(c) = &mut self.compare else { return };
        let settings = self.analysis.settings;
        c.analysis.settings = crate::analysis::Settings { stability: false, ..settings };
        follow_analysis(&mut c.pair.engine, &mut c.analysis, &mut c.readout);
        c.pair.engine.lattice.beside.clone_from(&self.analysis.report);
        self.engine.lattice.beside.clone_from(&c.analysis.report);
        self.analysis.beside.clone_from(&c.analysis.report);
    }

    /// A drop of rain released at the same place in both flows.
    pub fn follow_drop(&mut self, aim: glam::Vec3) {
        let from = self.engine.follow_drop(aim);
        if let (Some(c), Some(from)) = (&mut self.compare, from) {
            c.pair.engine.render.follow(from);
        }
    }

    pub fn unfollow_drop(&mut self) {
        self.engine.render.unfollow();
        if let Some(c) = &mut self.compare {
            c.pair.engine.render.unfollow();
        }
    }
}

// ---- words and numbers ----

impl TooWeak {
    pub fn message(self) -> Message {
        match self {
            TooWeak::Memory => Message::new(
                "Karşılaştırma için ekran kartı belleği yetmiyor: iki akış aynı anda sığmıyor.",
                "Not enough graphics memory for a comparison: two flows at once do not fit.",
            ),
            TooWeak::Speed => Message::new(
                "Karşılaştırma bu ekran kartı için ağır: iki akış birlikte çok yavaş çalışır.",
                "A comparison is too much for this graphics card: two flows together would be very slow.",
            ),
        }
    }
}

/// Section, span and sweep of a wing, blades, pitch and rotation of a rotor; for anything else its name.
pub fn describe(scene: &Scene, l: Lang) -> String {
    if let (true, Some((p, _))) = (scene.is_led_by_rotor(), scene.main_rotor()) {
        let shape = match p.kind {
            RotorKind::Propeller => format!("{} {:.2}", l.t("hatve/çap", "pitch/diameter"), p.pitch / p.diameter),
            RotorKind::Helicopter => format!("{:.0} kg", p.mass),
        };
        return l.digits(format!("{} {} · {shape} · {:.0} {}", p.blades, l.t("pal", "blades"), p.rpm, crate::rotor::rpm_name(l)));
    }
    let wings = scene.objects.iter().filter(|o| o.visible).filter_map(|o| match &o.shape {
        Shape::Wing(w) => Some((w, w.span * o.base.scale)),
        _ => None,
    });
    let others = scene.objects.iter().any(|o| o.visible && !matches!(o.shape, Shape::Wing(_)));
    let Some((w, span)) = wings.max_by(|a, b| (a.1 * a.0.chord).total_cmp(&(b.1 * b.0.chord))) else {
        return l.name(&scene.name).to_string();
    };
    let label = w.root.label();
    // The label of a drawn section has a sign in it, see `SectionReport::foil_is_custom`.
    let section = if label.is_ascii() { label } else { l.t("özel kesit", "own section").into() };
    let mut parts = vec![section, format!("{} {span:.1}", l.t("açıklık", "span"))];
    let sweep = k3d_geom::wing::planform(w).sweep_deg;
    if sweep.abs() >= 0.5 {
        parts.push(format!("{} {sweep:.0}°", l.t("ok", "sweep")));
    }
    if !w.breaks.is_empty() {
        parts.push(format!("{} {}", w.breaks.len(), l.t("ara kesit", if w.breaks.len() == 1 { "break" } else { "breaks" })));
    }
    if w.winglet > 0.0 {
        parts.push(l.t("uç kanatçığı", "winglet").into());
    }
    if others {
        parts.insert(0, l.name(&scene.name).to_string());
    }
    l.digits(parts.join(" · "))
}

/// Both descriptions. Where they say the same although the designs differ, a word more.
pub fn descriptions(a: &Scene, b: &Scene, l: Lang) -> [String; 2] {
    let [x, y] = [a, b].map(|s| describe(s, l));
    if x != y {
        return [x, y];
    }
    let taper = |s: &Scene| s.objects.iter().find_map(|o| if let Shape::Wing(w) = &o.shape { Some((w.taper, w.chord, w.twist_deg, w.dihedral_deg)) } else { None });
    let (Some(p), Some(q)) = (taper(a), taper(b)) else { return [x, y] };
    let names = [l.t("sivrilme", "taper"), l.t("veter", "chord"), l.t("burulma", "twist"), l.t("dihedral", "dihedral")];
    let values = |t: (f32, f32, f32, f32)| [t.0, t.1, t.2, t.3];
    let area = |s: &Scene| s.reference().area;
    match (0..4).find(|i| values(p)[*i] != values(q)[*i]) {
        Some(i) => [(x, p), (y, q)].map(|(text, t)| l.digits(format!("{text} · {} {:.2}", names[i], values(t)[i]))),
        // The same trapezoid with other breaks.
        None if (area(a) - area(b)).abs() >= 0.005 => [(x, a), (y, b)].map(|(text, s)| l.digits(format!("{text} · {} {:.2}", l.t("alan", "area"), area(s)))),
        None => [x, y],
    }
}

/// A minus B.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Difference {
    Of(f32),
    /// Nothing that would show in the digits.
    None,
    /// Within the uncertainty of the two.
    Unclear,
}

/// One quantity of both designs, from one source.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Compared {
    pub a: f32,
    pub b: f32,
    pub difference: Difference,
}

impl Compared {
    /// `least` is the smallest difference that the digits show. An unknown `uncertainty` is infinite.
    pub fn new(a: f32, b: f32, least: f32, uncertainty: f32) -> Self {
        let d = a - b;
        let difference = match d.abs() {
            _ if a == b => Difference::None,
            size if size > uncertainty.max(least) => Difference::Of(d),
            size if size <= least && uncertainty == 0.0 => Difference::None,
            _ => Difference::Unclear,
        };
        Compared { a, b, difference }
    }
}

/// What a source says about both designs. A quantity that it does not know well enough for either
/// of them is None.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Table {
    pub cl: Compared,
    pub cd: Option<Compared>,
    pub ratio: Option<Compared>,
    pub cm: Compared,
}

/// Least differences that count: the last digit shown, and for the simulation what one place of
/// the model between the cells or another can do to a steady flow.
const FAST_LEAST: [f32; 4] = [5e-4, 5e-5, 0.05, 5e-4];
const SIMULATED_LEAST: [f32; 3] = [0.01, 0.01, 0.005];

pub fn fast_table(a: &Report, b: &Report) -> Option<Table> {
    let c = |r: &Report| r.now.as_ref().map(|n| [n.coef.cl, n.coef.cd, n.coef.cl / n.coef.cd, n.coef.cm].map(|v| v as f32));
    let at_what = |r: &Report| (r.request.alpha, r.request.beta, r.request.settings.re(), r.request.settings.ncrit, r.request.settings.trip);
    // While the angle is dragged one of the two may be a step behind.
    let together = at_what(a) == at_what(b);
    let (a, b) = (c(a)?, c(b)?);
    let at = |i: usize| Compared::new(a[i], b[i], FAST_LEAST[i], if together { 0.0 } else { f32::INFINITY });
    Some(Table { cl: at(0), cd: Some(at(1)), ratio: Some(at(2)), cm: at(3) })
}

/// The coefficients of a wing are made with its plan area, those of a body with its frontal area.
pub fn same_reference(a: &Engine, b: &Engine) -> bool {
    let wing = |e: &Engine| e.reference.is_some_and(|r| r.is_wing);
    wing(a) == wing(b)
}

/// From the averages of both flows. The simulated drag of a wing depends on the grid more than on the
/// wing, so it is left out.
pub fn simulated_table(a: &Engine, b: &Engine) -> Table {
    let (m, n) = (a.metrics.mean, b.metrics.mean);
    let (s, t) = (a.metrics.fluctuation(), b.metrics.fluctuation());
    let ready = [a, b].iter().all(|e| e.metrics.settled()) && same_reference(a, b);
    let at = |i: usize| Compared::new(m[i], n[i], SIMULATED_LEAST[i], if ready { s[i] + t[i] } else { f32::INFINITY });
    let wing = |e: &Engine| e.reference.is_some_and(|r| r.is_wing);
    let drag_means_something = !wing(a) && !wing(b) && [a, b].iter().all(|e| e.lift_trust() != LiftTrust::Coarse);
    Table { cl: at(0), cd: drag_means_something.then(|| at(1)), ratio: None, cm: at(2) }
}

/// The tables that can be shown, the more reliable one first.
pub fn tables(app: &Studio) -> (Option<Table>, Option<Table>) {
    let Some(c) = &app.compare else { return (None, None) };
    let says = |r: &Readout| matches!(r.standing, Standing::Good | Standing::Bodies);
    let fast = match (&app.analysis.report, &c.analysis.report) {
        (Some(a), Some(b)) if says(&app.readout) && says(&c.readout) => fast_table(a, b),
        _ => None,
    };
    let b = &c.pair.engine;
    let measured = [&app.engine, b].iter().all(|e| e.sim.as_ref().is_some_and(|s| s.steps_done() > 0));
    (fast, measured.then(|| simulated_table(&app.engine, b)))
}

/// Something the reader has to know about the two flows, if there is anything.
pub fn caveat(app: &Studio) -> Option<&'static str> {
    let (c, l) = (app.compare.as_ref()?, app.lang);
    let (a, b) = (&app.engine, &c.pair.engine);
    Some(if !same_reference(a, b) {
        l.t(
            "Kanadın katsayıları kanat alanıyla, öteki cismin ön kesit alanıyla hesaplanır; sayıları karşılaştırılamaz.",
            "The coefficients of a wing use its plan area, those of the other body its frontal area; the numbers cannot be compared.",
        )
    } else if !same_re(a.effective_re(), b.effective_re()) {
        l.t("Izgara iki model için farklı en yüksek Re veriyor.", "The grid allows a different highest Re for each model.")
    } else if a.laminar != b.laminar {
        l.t("Yüzey akışı birinde laminer, ötekinde türbülanslı.", "The surface flow is laminar on one and turbulent on the other.")
    } else if [a, b].iter().any(|e| e.metrics.steadiness() == Steadiness::Settling && !e.metrics.is_moving()) {
        l.t("Akış dengeleniyor; simülasyon farkları sonra belli olur.", "The flow is settling; the simulated differences come later.")
    } else {
        return None;
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::{Request, Settings, report_for};
    use k3d_geom::presets;

    fn winglet(size: f32) -> Arc<Scene> {
        let mut scene = presets::get("winglet").unwrap();
        let Shape::Wing(w) = &mut scene.objects[0].shape else { panic!() };
        w.winglet = size;
        Arc::new(scene)
    }

    #[test]
    fn differences_count_only_beyond_the_uncertainty() {
        let of = |a, b, uncertainty| Compared::new(a, b, 0.01, uncertainty).difference;
        assert!(matches!(of(0.60, 0.50, 0.04), Difference::Of(d) if (d - 0.1).abs() < 1e-6));
        assert!(matches!(of(0.50, 0.60, 0.04), Difference::Of(d) if d < 0.0));
        assert_eq!(of(0.60, 0.57, 0.04), Difference::Unclear);
        assert_eq!(of(0.60, 0.595, 0.0), Difference::None);
        // Still settling: nothing is known, unless both are the very same.
        assert_eq!(of(0.9, 0.1, f32::INFINITY), Difference::Unclear);
        assert_eq!(of(0.3, 0.3, f32::INFINITY), Difference::None);
    }

    #[test]
    fn the_fast_analysis_tells_a_winglet() {
        let at = |scene: Arc<Scene>, alpha| report_for(Request { scene, playhead: 0.0, alpha, beta: 0.0, settings: Settings::default() }).unwrap();
        let (with, without) = (at(winglet(0.45), 6.0), at(winglet(0.0), 6.0));
        let t = fast_table(&with, &without).unwrap();
        assert!(matches!(t.cl.difference, Difference::Of(d) if d > 0.01), "{t:?}");
        assert!(matches!(t.ratio.unwrap().difference, Difference::Of(d) if d > 0.1), "{t:?}");
        let same = fast_table(&with, &with).unwrap();
        for c in [Some(same.cl), same.cd, same.ratio, Some(same.cm)] {
            assert_eq!(c.unwrap().difference, Difference::None);
        }
        // Reports at two angles have no difference to show.
        assert_eq!(fast_table(&with, &at(winglet(0.0), 7.0)).unwrap().cl.difference, Difference::Unclear);
    }

    #[test]
    fn designs_are_told_apart() {
        let (a, b) = (winglet(0.45), winglet(0.0));
        let l = Lang::Turkish;
        assert_eq!(descriptions(&a, &b, l), ["NACA 2412 · açıklık 6,4 · ok 22° · uç kanatçığı", "NACA 2412 · açıklık 6,4 · ok 22°"]);
        let mut twisted = (*b).clone();
        let Shape::Wing(w) = &mut twisted.objects[0].shape else { panic!() };
        w.twist_deg = -5.0;
        let [x, y] = descriptions(&twisted, &b, Lang::English);
        assert!(x.ends_with("twist -5.00") && y.ends_with("twist -2.00"), "{x} | {y}");
        assert_eq!(describe(&presets::get("car").unwrap(), Lang::English), Lang::English.name("car"));
        // The ground is part of the air, not of the design.
        let car = Arc::new(presets::get("car").unwrap());
        assert!(car.ground && !in_the_same_air(&car, (false, car.surface)).ground);
        assert!(Arc::ptr_eq(&car, &in_the_same_air(&car, (car.ground, car.surface))));
    }
}
