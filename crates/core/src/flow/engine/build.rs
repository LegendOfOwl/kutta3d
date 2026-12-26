//! From an edit to the model in the tunnel: requests to the worker, and what comes back from it.

use super::{Engine, MAX_WALL_SPEED, NEW_BOX_DELAY, frame::fields};
use crate::flow::builder::{Built, Change, Failed, Request};
use k3d_geom::{
    scene::Scene,
    types::{Domain, Part},
};
use k3d_render::{BodyColor, Field, Prepared, SmokeTint, ViewSettings};
use std::{
    sync::Arc,
    time::{Duration, Instant},
};

/// Chord passages per second of animation.
pub(super) const DEFAULT_ANIM_RATE: f32 = 1.5;

impl Engine {
    /// Ask the worker for new geometry. Only the newest request is kept.
    pub fn request(&mut self, scene: Arc<Scene>, change: Change) {
        if self.lost {
            return;
        }
        let other_cells = self.drop_deck();
        self.generation += 1;
        let change = if other_cells { change.max(Change::Tunnel) } else { change };
        let change = if self.scene_failed { Change::Scene } else { change };
        let change = self.waiting.take().map_or(change, |(_, earlier)| earlier.max(change));
        self.newest = scene.clone();
        self.waiting = Some((scene, change));
        self.invalidate();
        self.dispatch();
    }

    /// The same scene once more, for something else that has changed.
    pub(crate) fn request_again(&mut self, change: Change) {
        self.request(self.newest.clone(), change);
    }

    pub fn is_building(&self) -> bool {
        self.in_flight.is_some() || self.waiting.is_some()
    }

    /// Another scene is on its way. Its angle and time are set already, so the old model would jump.
    pub(crate) fn is_loading_scene(&self) -> bool {
        self.in_flight == Some(Change::Scene) || self.waiting.as_ref().is_some_and(|(_, c)| *c == Change::Scene)
    }

    /// Whether something is due without any input: a new box after an edit, or the last loads.
    pub fn has_plans(&self) -> bool {
        self.new_box_at.is_some() || self.flowed_at.is_some_and(|t| t.elapsed() < Duration::from_millis(500))
    }

    fn dispatch(&mut self) {
        if self.in_flight.is_some() {
            return;
        }
        if let Some((scene, change)) = self.waiting.take() {
            self.builder.send(Request {
                generation: self.generation,
                scene,
                change,
                current: self.sim.as_ref().map(|s| *s.domain()),
                lacks_discs: self.sim.as_ref().is_some_and(|s| !s.has_disc_shaders()),
                tunnel: self.tunnel,
                alpha: self.alpha,
                beta: self.beta,
                beside: self.beside.clone(),
                follow: self.follows,
                given: self.given_box.take(),
            });
            self.in_flight = Some(change);
            self.sent_at = Instant::now();
        }
    }

    /// Take over finished geometry. Returns true when another scene was loaded.
    pub fn update(&mut self) -> bool {
        self.take_gpu_events();
        let jobs = self.rotor_jobs();
        if let Some(others) = self.rotors.follow(jobs) {
            self.discs_from = None;
            // Whoever turned the model has said so already, and one that moves by itself never comes to rest.
            if others {
                self.invalidate();
            }
        }
        let mut loaded = false;
        while let Some(result) = self.builder.try_recv() {
            self.in_flight = None;
            match result {
                Ok(built) if self.is_outdated(&built) => {
                    let scene = if self.shown > built.generation { self.scene.clone() } else { built.scene };
                    self.carry_over(scene, built.change);
                }
                Ok(built) => {
                    loaded |= built.change == Change::Scene;
                    self.install(built);
                    self.build_ms = self.sent_at.elapsed().as_secs_f32() * 1000.0;
                }
                // The scene that failed is not the current one any more; judge that one instead.
                Err(Failed { change, .. }) if self.waiting.is_some() => {
                    self.carry_over(self.scene.clone(), change);
                }
                Err(Failed { change, message }) => {
                    self.scene_failed |= change == Change::Scene;
                    self.tunnel_refused |= change > Change::Geometry;
                    // The tunnel that is still there goes on.
                    self.drop_deck();
                    self.error = Some(message);
                }
            }
            self.dispatch();
        }
        if self.scene_failed {
            // The box of the scene that is still on screen does not matter any more, and asking for
            // it would load that scene in place of the failed one.
            self.new_box_at = None;
        }
        if self.editing {
            self.new_box_at = self.new_box_at.map(|_| Instant::now() + NEW_BOX_DELAY);
        } else if self.new_box_at.is_some_and(|t| Instant::now() >= t) && !self.is_building() {
            self.new_box_at = None;
            if self.follows.is_some() {
                self.wants_box = true;
            } else {
                self.request(self.scene.clone(), Change::Tunnel);
            }
        }
        loaded
    }

    /// Whether a result no longer fits what happened since its request.
    fn is_outdated(&self, b: &Built) -> bool {
        let other_box_wanted = self.waiting.as_ref().is_some_and(|(_, change)| *change > Change::Geometry);
        // Poses and colours are shown at once, before the worker answers. A result from before such
        // an edit is still good for its geometry, unless the edited scene has other shapes.
        let same_shapes = || {
            let (old, new) = (&b.scene.objects, &self.scene.objects);
            old.len() == new.len() && old.iter().zip(new).all(|(a, b)| a.shape == b.shape)
        };
        let solver_gone = b.solver.is_none() && self.sim.is_none();
        self.lost || other_box_wanted || solver_gone || (self.shown > b.generation && !same_shapes())
    }

    /// A result was dropped: the next request has to do its work too.
    fn carry_over(&mut self, scene: Arc<Scene>, change: Change) {
        if self.lost {
            return;
        }
        let (scene, waiting) = self.waiting.take().unwrap_or((scene, change));
        self.waiting = Some((scene, waiting.max(change)));
    }

    fn install(&mut self, b: Built) {
        let new_solver = b.solver.is_some();
        if new_solver {
            self.discs_from = None;
        }
        if let Some(sim) = b.solver {
            self.render.bind_fields(&fields(&sim));
            self.sim = Some(sim);
        }
        if new_solver || b.change == Change::Scene {
            self.reset();
        }
        let same_parts = new_solver
            || self.parts.len() == b.parts.len()
                && self.parts.iter().zip(&b.parts).all(|(old, new)| Arc::ptr_eq(&old.sdf, &new.sdf));
        if let Some(sim) = &mut self.sim {
            if !same_parts {
                sim.set_parts(&b.parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
            }
            sim.set_moment_ref(b.pivot + self.shift);
        }
        if self.shown <= b.generation {
            self.scene = b.scene;
            self.shown = b.generation;
        }
        self.parts = b.parts;
        self.color_parts(b.vertices);
        self.outermost = b.outermost;
        self.reference = Some(b.reference);
        self.pivot = b.pivot;
        self.nose = b.nose;
        self.new_box_at = b.needs_new_box.then(|| Instant::now() + NEW_BOX_DELAY);
        self.teleport = true;
        self.invalidate();
        self.place_model();
        if b.change == Change::Scene {
            self.scene_failed = false;
            self.anim_rate = DEFAULT_ANIM_RATE.max(self.slowest_spin_rate());
            self.fit_view(&b.domain);
        }
    }

    /// Show an edit of the current scene that leaves all shapes alone, before the worker answers.
    pub fn show_edited(&mut self, scene: Arc<Scene>) {
        self.generation += 1;
        self.shown = self.generation;
        if let Some((waiting, _)) = &mut self.waiting {
            *waiting = scene.clone();
        }
        self.newest = scene.clone();
        self.scene = scene;
        self.color_parts(vec![]);
    }

    fn color_parts(&mut self, vertices: Prepared) {
        for part in &mut self.parts {
            if let Some(object) = self.scene.objects.get(part.object) {
                (part.color, part.own_colors) = (object.color, object.own_colors);
            }
        }
        self.render.set_prepared_parts(&self.parts, vertices);
        self.picture = None;
    }

    /// Animation pace at which the fastest spinning part stays within the solver's wall speed.
    fn slowest_spin_rate(&self) -> f32 {
        let turns_times_radius = |part: &Part| {
            let object = &self.scene.objects[part.object];
            if !object.shape.is_solid() {
                return 0.0;
            }
            let (lo, hi) = part.mesh.bounds();
            let far = lo.abs().max(hi.abs());
            object.spin.abs() * object.base.scale * far.y.max(far.z)
        };
        let fastest = self.parts.iter().map(turns_times_radius).fold(0.0, f32::max);
        // Wall speed / wind speed = 2 pi * turns * radius / (chord * rate). Keep 10 % in reserve.
        std::f32::consts::TAU * fastest * self.pace.unit / (0.9 * MAX_WALL_SPEED * self.chord())
    }

    /// Rake, slices and layers that suit a newly loaded model, and the camera. The palette is one
    /// choice for all models.
    fn fit_view(&mut self, domain: &Domain) {
        if let Some((lo, hi)) = self.render.bounds(&self.world, &self.visible) {
            let wing = self.reference.filter(|r| r.is_wing);
            let look = usize::from(wing.is_some());
            if let Some(old) = self.look.replace(look) {
                self.looks[old] = Some(self.view.clone());
            }
            let chosen = self.looks[look].clone();
            let is_new = chosen.is_none();
            if let Some(chosen) = chosen {
                self.view = ViewSettings { palette: self.view.palette, ..chosen };
            }
            let rows = self.view.rake.rows;
            self.view.fit(domain, lo, hi);
            if wing.is_some() {
                self.view.rake.height *= 0.4;
            }
            if is_new {
                tune_layers(&mut self.view, wing.is_some());
            } else {
                self.view.rake.rows = rows;
            }
            if let Some(wing) = wing {
                self.view.vortices.threshold = tip_vortex_threshold(self.cells_per_chord(), wing.aspect);
            }
        }
        self.frame_model();
    }
}

/// Layers that read well for wings and for blunt bodies.
fn tune_layers(view: &mut ViewSettings, is_wing: bool) {
    view.smoke.tint = SmokeTint::Swirl;
    if is_wing {
        view.body.color = BodyColor::Cp;
        view.slices.z.on = false;
        (view.rake.rows, view.rake.count) = (2, 96);
        (view.smoke.strength, view.smoke.radius, view.smoke.particles) = (0.55, 0.0045, 250_000);
    } else {
        view.body.color = BodyColor::Neutral;
        (view.slices.z.on, view.slices.z.field, view.slices.z.opacity) = (false, Field::Speed, 0.75);
        (view.rake.rows, view.rake.count) = (7, 84);
        (view.smoke.strength, view.smoke.radius, view.smoke.particles) = (0.45, 0.004, 200_000);
    }
}

/// Q value that shows the tip vortices and little else. Coarse grids smear a vortex over their
/// cells, and slender wings shed weaker ones; the numbers were chosen by eye on the presets.
fn tip_vortex_threshold(cells_per_chord: f32, aspect: f32) -> f32 {
    (4.0 * (cells_per_chord / 35.0).powi(2) * (aspect / 5.0).min(1.0)).clamp(0.3, 6.0)
}
