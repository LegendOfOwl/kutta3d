//! Two flows side by side: that of the scene, and that of a frozen design in the same air, box and cells.
//! Knows nothing of the window, so that films can use it as well.

use crate::{
    analysis::{
        compare::{Compared, Table, fast_table},
        readout::{Present, Readout, Standing},
        wing::{Analysis, Report, same_re},
    },
    flow::{
        builder::{Change, Tunnel},
        engine::{Engine, LiftTrust},
        metrics::Steadiness,
    },
    text::Lang,
};
use k3d_geom::{
    scene::{Scene, SurfaceFlow},
    types::Domain,
};
use std::{sync::Arc, time::Instant};

/// The second flow, beside the engine of the first.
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

// ---- the fast analysis beside it ----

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

/// Least differences that count: what one place of the model between the cells or another can do to a
/// steady flow.
const SIMULATED_LEAST: [f32; 3] = [0.01, 0.01, 0.005];

/// The coefficients of a wing are made with its plan area, those of a body with its frontal area.
pub fn same_reference(a: &Engine, b: &Engine) -> bool {
    let wing = |e: &Engine| e.reference.is_some_and(|r| r.is_wing);
    wing(a) == wing(b)
}

/// From the averages of both flows. The simulated drag of a wing depends on the grid more than on the
/// wing, so it is left out.
pub(crate) fn simulated_table(a: &Engine, b: &Engine) -> Table {
    let (m, n) = (a.metrics.mean, b.metrics.mean);
    let (s, t) = (a.metrics.fluctuation(), b.metrics.fluctuation());
    let ready = [a, b].iter().all(|e| e.metrics.settled()) && same_reference(a, b);
    let at = |i: usize| Compared::new(m[i], n[i], SIMULATED_LEAST[i], if ready { s[i] + t[i] } else { f32::INFINITY });
    let wing = |e: &Engine| e.reference.is_some_and(|r| r.is_wing);
    // Nor does that of a rocket, whose fins are too thick in the flow.
    let drag_means_something = !wing(a) && !wing(b) && [a, b].iter().all(|e| e.lift_trust() != LiftTrust::Coarse && !e.scene.is_led_by_rocket());
    Table { cl: at(0), cd: drag_means_something.then(|| at(1)), ratio: None, cm: at(2) }
}

/// One of the two designs, with what both sources know about it.
pub struct Side<'a> {
    pub engine: &'a Engine,
    pub report: Option<&'a Arc<Report>>,
    pub readout: &'a Readout,
}

/// The tables that can be shown: fast analysis, simulation.
pub fn tables(a: &Side, b: &Side) -> (Option<Table>, Option<Table>) {
    let says = |r: &Readout| matches!(r.standing, Standing::Good | Standing::Bodies);
    let fast = match (a.report, b.report) {
        (Some(p), Some(q)) if says(a.readout) && says(b.readout) => fast_table(p, q),
        _ => None,
    };
    let measured = [a, b].iter().all(|s| s.engine.sim.as_ref().is_some_and(|s| s.steps_done() > 0));
    (fast, measured.then(|| simulated_table(a.engine, b.engine)))
}

/// Something the reader has to know about the two flows, if there is anything.
pub fn caveat(a: &Engine, b: &Engine, l: Lang) -> Option<&'static str> {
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
    use k3d_geom::presets;

    #[test]
    fn the_ground_is_part_of_the_air() {
        let car = Arc::new(presets::get("car").unwrap());
        assert!(car.ground && !in_the_same_air(&car, (false, car.surface)).ground);
        assert!(Arc::ptr_eq(&car, &in_the_same_air(&car, (car.ground, car.surface))));
    }
}
