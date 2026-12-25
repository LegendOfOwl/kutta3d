//! Two flows side by side, seen from the engine: the second one has the box, the air and the view of the first.

use super::{Engine, frame::moves_by_itself, trust::solved_re};
use crate::flow::builder::Change;
use glam::Vec3;
use k3d_geom::{
    scene::{Scene, attitude},
    types::Domain,
};
use k3d_render::friction_range;
use std::sync::Arc;

impl Engine {
    /// One of two flows that are compared.
    pub(crate) fn is_paired(&self) -> bool {
        self.beside.is_some() || self.follows.is_some()
    }

    /// The first flow is about to get another box, or has none yet.
    pub(crate) fn is_box_due(&self) -> bool {
        let larger = |c: Change| c > Change::Geometry;
        self.sim.is_none() || self.in_flight.is_some_and(larger) || self.waiting.as_ref().is_some_and(|(_, c)| larger(*c))
    }

    /// Another design for the second flow. Before it has a box there is nothing to build yet.
    pub(crate) fn show_other(&mut self, scene: Arc<Scene>) {
        if self.follows.is_some() {
            self.request(scene, Change::Geometry);
        } else {
            (self.newest, self.scene) = (scene.clone(), scene);
        }
    }

    /// Build the tunnel of the second flow with the box of the first.
    pub(crate) fn follow_box(&mut self, box_: Domain) {
        self.follows = Some(box_);
        self.request_again(Change::Tunnel);
    }

    /// Take over camera, layers and the state of the air from the first flow, so that the two
    /// differ in the model alone. Call it before the frames of both.
    pub(crate) fn mirror(&mut self, first: &Engine) {
        self.camera = first.camera;
        if self.view != first.view {
            self.view = first.view.clone();
        }
        self.render.economy = first.render.economy;
        self.friction_end = first.sim.as_ref().map(|s| friction_range(solved_re(s)));
        (self.tunnel, self.lead, self.surface) = (first.tunnel, first.lead, first.surface);
        self.real = first.real;
        if self.chord() != first.chord() && self.scene.lead_length().is_some() && first.scene.lead_length().is_some() {
            // Rotors and rockets differ in size, and that is what one compares.
            self.real[0] = first.metres() * self.chord();
        }
        (self.wander, self.split_drag, self.playing) = (first.wander, first.split_drag, first.playing);
        // The same seconds of animation in the same wind.
        self.anim_rate = first.anim_rate * first.chord() / self.chord();

        let air = |e: &Engine| (e.re, e.speed, e.turbulence, e.control_override, e.driven, e.beta);
        if air(self) != air(first) {
            (self.re, self.speed, self.turbulence) = (first.re, first.speed, first.turbulence);
            (self.control_override, self.driven) = (first.control_override, first.driven);
            self.metrics.polar.clear();
            // The demo glides from the first frame on, without a jump and with running averages.
            if !first.driven {
                self.invalidate();
            }
            self.teleport |= first.teleport;
        }
        if (self.alpha, self.beta) != (first.alpha, first.beta) {
            (self.alpha, self.beta) = (first.alpha, first.beta);
            if first.teleport { self.attitude_changed() } else { self.check_box = true }
        }
        let jumped = first.playhead != self.seen_playhead;
        if jumped || first.scene.loop_len == self.scene.loop_len {
            self.playhead = first.playhead;
        }
        if jumped && moves_by_itself(&self.scene) {
            self.pose_jumped();
        }
        let shift = self.aligned_with(first);
        if shift.distance(self.shift) > 0.02 * first.sim.as_ref().map_or(0.0, |s| s.domain().dx) && !first.editing && !first.driven {
            self.shift = shift;
            self.attitude_changed();
        }
    }

    /// Call after the frame of the first flow.
    pub(crate) fn note_playhead(&mut self, first: &Engine) {
        self.seen_playhead = first.playhead;
    }

    /// The drag of thin noses depends on where they lie between the cells: see `shift`.
    fn aligned_with(&self, first: &Engine) -> Vec3 {
        let (Some(a), Some(b), Some(sim)) = (first.nose, self.nose, &first.sim) else { return self.shift };
        let place = |e: &Engine, p: Vec3| attitude(e.alpha, e.beta, e.pivot).transform_point3(p);
        let (d, dx) = (place(first, a) - place(self, b), sim.domain().dx);
        let part = d - (d / dx).round() * dx;
        let y = if sim.domain().ground { first.lowest() - self.lowest() } else { part.y };
        Vec3::new(part.x, y, 0.0)
    }

    /// Lowest point of the model at rest, without `shift`.
    fn lowest(&self) -> f32 {
        let world = self.scene.transforms(0.0, self.alpha, self.beta, self.pivot);
        self.render.bounds(&world, &self.visible).map_or(0.0, |b| b.0.y)
    }
}
