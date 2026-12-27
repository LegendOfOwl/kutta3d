//! One frame: move the model, advance the flow, draw the picture.

use super::{
    DRAG_COLOR, Deck, Engine, LIFT_COLOR, MAX_WALL_SPEED, NEW_BOX_DELAY, THRUST_COLOR,
    loads::Batch,
    trust::{catch_fits, laminar_fits, shear_fits, solved_re},
};
use crate::{
    analysis::lattice::{self, Seen},
    flow::builder,
};
use glam::{Mat4, Vec3};
use k3d_geom::scene::{Scene, Shape};
use k3d_render::{Arrow, Camera, DropMotion, Fields, Frame, ViewSettings, friction_range};
use k3d_sim::{SimParams, Solver};
use std::{sync::atomic::Ordering, time::Instant};

/// Arrow length in chords for a coefficient of 1. The same for lift and drag, so they compare.
const ARROW_SCALE: f32 = 2.2;

/// Pictures between two moments of a recording for which the volume smoke is shown as it was.
const SMOKE_RESTS: u32 = 3;

/// Everything the picture depends on while the flow stands still.
#[derive(PartialEq)]
pub(super) struct Picture {
    camera: Camera,
    view: ViewSettings,
    world: Vec<Mat4>,
    visible: Vec<bool>,
    selected: Option<usize>,
    /// None while they are hidden: the averages behind them go on changing for a moment.
    arrows: Option<Vec<Arrow>>,
    lattice: u64,
    /// Second of a recording.
    at: Option<f32>,
    params: SimParams,
    drops: DropMotion,
    size: (u32, u32),
}

impl Engine {
    /// Advance by `steps` and draw. Call once per frame; at most one submission. The picture stays
    /// as it is while another scene loads, and while nothing in it changes.
    pub fn tick(&mut self, steps: u32, frame_ms: f32, selected: Option<usize>) {
        if self.sim.is_none() || self.reference.is_none() || self.is_loading_scene() {
            self.ran_last_frame = false;
            return;
        }
        if let Deck::Playing(_) = &self.deck {
            self.ran_last_frame = false;
            return self.play(frame_ms, selected);
        }
        // Without its rotor the flow would begin as another one.
        let steps = if self.waits_for_rotors() { 0 } else { steps };
        self.set_pace();
        self.update_solver_params();
        self.read_loads(frame_ms);
        // Reading results is where a lost device shows first; encoding on it would panic.
        self.take_gpu_events();
        if self.gone.load(Ordering::Relaxed) {
            return;
        }
        let mut shot = false;
        let steps = match &self.deck {
            Deck::Taking(_) => {
                let Some((steps, due)) = self.taking_steps() else { return };
                shot = due;
                steps
            }
            _ => steps,
        };
        self.ran_last_frame = steps > 0;
        self.advance_animation(steps);
        self.turn_blades(steps);
        self.place_model();
        self.place_discs();
        self.place_lattice();
        self.check_box_after_turn();
        self.check_wall_speed(steps);
        let picture = self.describe_picture(selected);
        if steps > 0 || self.lead != self.shown_lead || self.picture != picture {
            self.picture = picture;
            self.shot_due = shot;
            self.submit(steps, selected, true);
        }
    }

    pub(super) fn describe_picture(&self, selected: Option<usize>) -> Option<Picture> {
        Some(Picture {
            camera: self.camera,
            view: self.view.clone(),
            world: self.world.clone(),
            visible: self.visible.clone(),
            selected,
            arrows: self.view.arrows.show.then(|| self.force_arrows()),
            lattice: self.lattice.version,
            at: if let Deck::Playing(p) = &self.deck { Some(p.at) } else { None },
            params: self.sim.as_ref()?.params(),
            drops: self.drop_motion(),
            size: self.render.size(),
        })
    }

    /// Flow time of `steps`, in chord passages.
    fn passages(&self, steps: u32) -> f32 {
        steps as f32 * self.pace.unit / self.cells_per_chord().max(1e-3)
    }

    /// Steps needed for a number of chord passages.
    pub(crate) fn steps_for(&self, passages: f32) -> u64 {
        (passages * self.cells_per_chord() / self.pace.unit).round() as u64
    }

    fn update_solver_params(&mut self) {
        let chord = self.chord();
        let Some(sim) = self.sim.as_mut() else { return };
        // The box keeps its reference length while the chord is edited.
        let ref_len = sim.domain().ref_len;
        // Counted with the measuring speed; the solver wants it for the wind.
        let re = self.re * ref_len / chord * self.pace.wind();
        let mut params =
            SimParams { u: self.pace.inlet, unit: self.pace.unit, re, turbulence: 0.01 * self.turbulence, wander: self.wander, friction: self.split_drag, ..sim.params() };
        if sim.params() != params {
            sim.set_params(params);
        }
        // The grid may not reach the Reynolds number asked for; what counts is the one it has.
        params.laminar = self.scene.is_laminar(solved_re(sim) * chord / ref_len) && laminar_fits(sim, &self.tunnel);
        params.shear = self.view.body.needs_shear() && shear_fits(sim, &self.tunnel, params.laminar);
        self.render.allow_catch = catch_fits(sim, &self.tunnel, params.laminar);
        let rebind = sim.params().shear != params.shear;
        if sim.params() != params {
            sim.set_params(params);
        }
        if rebind {
            self.render.bind_fields(&fields(sim));
        }
        let period = f64::from(self.wander * ref_len / chord);
        if self.metrics.period() != period {
            self.metrics.set_period(period);
            self.invalidate();
        }
        if self.laminar != params.laminar {
            self.laminar = params.laminar;
            self.metrics.polar.clear();
            self.invalidate();
        }
    }

    fn advance_animation(&mut self, steps: u32) {
        let plays = self.playing && self.scene.loop_len > 0.0 && steps > 0;
        if plays {
            let seconds = self.passages(steps) / self.anim_rate;
            self.playhead = (self.playhead + seconds).rem_euclid(self.scene.loop_len);
        }
        if steps > 0 {
            self.metrics.set_moving(plays && moves_by_itself(&self.scene) || self.driven);
        }
    }

    pub(super) fn place_model(&mut self) {
        self.world = match self.control_override {
            Some(angle) => {
                with_first_control(&self.scene, angle).transforms(self.playhead, self.alpha, self.beta, self.pivot)
            }
            None => self.scene.transforms(self.playhead, self.alpha, self.beta, self.pivot),
        };
        if self.shift != Vec3::ZERO {
            let shift = Mat4::from_translation(self.shift);
            self.world.iter_mut().for_each(|m| *m = shift * *m);
        }
        self.rotor_places.clear();
        for (part, m) in self.parts.iter().zip(&mut self.world) {
            if let Some(Shape::Rotor(p)) = self.scene.objects.get(part.object).map(|o| &o.shape) {
                self.rotor_places.push((part.object, *m));
                let turn = self.blade_turns.get(part.object).map_or(0.0, |t| t[0]);
                *m *= Mat4::from_axis_angle(p.axis(), turn);
            }
        }
        if let Some(sim) = &mut self.sim {
            sim.set_moment_ref(self.pivot + self.shift);
        }
        self.visible = self.parts.iter().map(|p| self.scene.objects.get(p.object).is_some_and(|o| o.visible)).collect();
    }

    fn check_box_after_turn(&mut self) {
        if !std::mem::take(&mut self.check_box) {
            return;
        }
        let Some(sim) = &self.sim else { return };
        if builder::sticks_out(sim.domain(), &self.parts, &self.world, &self.visible) {
            self.new_box_at = Some(Instant::now() + NEW_BOX_DELAY);
        }
    }

    fn check_wall_speed(&mut self, steps: u32) {
        self.wall_limited = false;
        let Some(sim) = &self.sim else { return };
        if !self.teleport && steps > 0 && self.last_world.len() == self.world.len() {
            let limit = MAX_WALL_SPEED * sim.domain().dx * steps as f32;
            self.wall_limited = self.outermost.iter().enumerate().any(|(i, points)| {
                let (new, old) = (self.world[i], self.last_world[i]);
                let too_fast = |p: &Vec3| new.transform_point3(*p).distance(old.transform_point3(*p)) > limit;
                self.visible[i] && new != old && self.is_wall(i) && points.iter().any(too_fast)
            });
        }
        self.last_world.clone_from(&self.world);
    }

    /// `solve`: with the solver, whose cells follow the walls even without a step.
    pub(super) fn submit(&mut self, steps: u32, selected: Option<usize>, solve: bool) {
        let arrows = self.force_arrows();
        let spinners = self.spinners();
        let drops = self.drop_motion();
        let friction_end = self.friction_end;
        // The solver does not see the blades.
        let walls: Vec<bool> = (0..self.parts.len()).map(|i| self.visible.get(i).copied().unwrap_or(false) && self.is_wall(i)).collect();
        let still: Vec<Mat4> = self.world.iter().enumerate().map(|(i, m)| if self.is_wall(i) { *m } else { Mat4::IDENTITY }).collect();
        let passages = self.passages(steps);
        let moved = (steps as f32 + self.lead - self.shown_lead).max(0.0);
        self.shown_lead = self.lead;
        // Two pictures of half the width: half of the points in each for the same density and cost.
        let mut thinned = self.recorded_view();
        if self.is_paired() {
            let view = thinned.get_or_insert_with(|| self.view.clone());
            view.dye.grains /= 2;
            view.smoke.particles /= 2;
        }
        if self.is_rain_off() {
            thinned.get_or_insert_with(|| self.view.clone()).drops.on = false;
        }
        // Gathering what there is to show of the volume smoke takes as long as two steps.
        self.render.smoke_rests = if matches!(self.deck, Deck::Taking(_)) && !self.shot_due { SMOKE_RESTS } else { 0 };
        let Some(sim) = self.sim.as_mut() else { return };
        if solve {
            sim.set_transforms(&still, &walls, self.teleport || steps == 0);
            self.teleport = false;
        }
        let mut encoder = self.dev.create_command_encoder(&Default::default());
        if solve {
            sim.encode(&mut encoder, steps);
        }
        self.render.render(
            &mut encoder,
            &Frame {
                camera: self.camera,
                view: thinned.as_ref().unwrap_or(&self.view),
                world: &self.world,
                visible: &self.visible,
                selected,
                flow_cells: moved * self.pace.unit,
                time: self.playhead,
                arrows: &arrows,
                friction_range: friction_end.unwrap_or_else(|| friction_range(solved_re(sim))),
                drops,
                wind: self.pace.wind(),
                spinners: &spinners,
            },
        );
        let done = sim.steps_done();
        if std::mem::take(&mut self.shot_due) {
            self.take_shot(&mut encoder, done);
        }
        self.queue.submit([encoder.finish()]);
        self.draws += 1;
        if steps > 0 {
            self.flowed_at = Some(Instant::now());
            self.flow_time += f64::from(passages);
            self.batches.push_back(Batch { last_step: done, time: self.flow_time, steps });
            // Results can get lost when the reader falls behind.
            if self.batches.len() > 128 {
                self.batches.pop_front();
            }
        }
    }

    pub(super) fn place_lattice(&mut self) {
        let chord = self.chord();
        let seen = Seen {
            scene: &self.scene,
            parts: &self.parts,
            world: &self.world,
            visible: &self.visible,
            layers: self.view.lattice,
            palette: self.view.palette,
            alpha: self.alpha,
            beta: self.beta,
            playhead: self.playhead,
            pivot: self.pivot,
            chord,
            overridden: self.control_override.is_some(),
        };
        let news = self.lattice.follow(&seen);
        let blades = self.view.arrows.show && self.rotors.good().next().is_some();
        if let Some(overlay) = &news {
            self.wing_overlay.clone_from(overlay);
        }
        if blades {
            // The strips turn with the blades, so they are made for every picture.
            let mut all = self.wing_overlay.clone().unwrap_or_default();
            for (report, world, radius) in self.placed_rotors() {
                lattice::blade_loads(report, world, radius, self.turn_of(report.job.object), &mut all);
            }
            self.render.set_overlay(Some(all));
        } else if news.is_some() || self.blades_drawn {
            self.render.set_overlay(self.wing_overlay.clone());
        }
        self.blades_drawn = blades;
    }

    /// How the particles of the layer "rain and dust" answer the air.
    pub fn drop_motion(&self) -> DropMotion {
        let d = &self.view.drops;
        DropMotion::of(d.kind, d.size, self.real[0] / self.chord(), self.unit_speed().max(0.1))
    }

    /// Stokes number on the mean chord.
    pub fn stokes_number(&self) -> f32 {
        self.drop_motion().stop / self.chord()
    }

    /// Follow a particle that would fly to `aim` if nothing disturbed it: released where it still
    /// flies like that, a chord before the model.
    /// Returns that point.
    pub fn follow_drop(&mut self, aim: Vec3) -> Option<Vec3> {
        let (low, _) = self.render.bounds(&self.world, &self.visible)?;
        let way = Vec3::new(1.0, -self.drop_motion().fall, 0.0);
        let from = aim - way * (aim.x - (low.x - self.chord())).max(0.0);
        self.render.follow(from);
        Some(from)
    }

    fn force_arrows(&self) -> Vec<Arrow> {
        // Beside a rotor all arrows have the scale of its thrust.
        let length = self.arrow_length() * self.coefficient_force();
        let (m, from) = (self.metrics.mean, self.pivot + self.shift);
        let mut arrows = vec![];
        if self.has_walls() {
            arrows.push(Arrow { from, to: from + Vec3::Y * m.x * length, color: LIFT_COLOR });
            arrows.push(Arrow { from, to: from + Vec3::X * m.y * length, color: DRAG_COLOR });
        }
        arrows.extend(self.thrust_arrows().map(|(from, to, _)| Arrow { from, to, color: THRUST_COLOR }));
        arrows
    }

    /// Newtons of a force coefficient of 1.
    pub fn coefficient_force(&self) -> f32 {
        let area = self.reference.map_or(0.0, |r| r.area) * self.metres().powi(2);
        0.5 * 1.225 * self.unit_speed().powi(2) * area
    }

    /// Length of an arrow per newton. A wing keeps the usual scale of its coefficients; where a rotor leads, its thrust
    /// grows with the load of the disc but stays within its size.
    pub(super) fn arrow_length(&self) -> f32 {
        let led = self.placed_rotors().max_by(|a, b| a.2.total_cmp(&b.2)).filter(|_| self.scene.is_led_by_rotor());
        let Some((r, _, radius)) = led else { return ARROW_SCALE * self.chord() / self.coefficient_force().max(1e-9) };
        let c = r.thrust().abs() / (0.5 * 1.225 * f64::from(self.unit_speed()).powi(2) * r.rotor.disc_area());
        1.8 * radius * (c / (1.0 + c) / r.thrust().abs().max(1e-9)) as f32
    }

    /// Whether the flow sees this part.
    pub(super) fn is_wall(&self, part: usize) -> bool {
        self.parts.get(part).and_then(|p| self.scene.objects.get(p.object)).is_some_and(|o| o.shape.is_solid())
    }

    /// A body whose forces the simulation measures.
    pub fn has_walls(&self) -> bool {
        self.scene.objects.iter().any(|o| o.visible && o.shape.is_solid())
    }
}

pub(super) fn fields(sim: &Solver) -> Fields<'_> {
    Fields {
        domain: *sim.domain(),
        macro_view: sim.macro_view(),
        derived_view: sim.derived_view(),
        geo: sim.geo_buffer(),
        shear: Some(sim.shear_buffer()),
    }
}

/// Whether playing the animation moves anything. A loop with a single key is as good as at rest.
pub(super) fn moves_by_itself(scene: &Scene) -> bool {
    scene.objects.iter().filter(|o| o.visible).any(|o| {
        let keys_differ = o.keys.windows(2).any(|k| k[0].pose != k[1].pose || k[0].ctl != k[1].ctl);
        o.spin != 0.0 || keys_differ
    })
}

/// A copy of the scene with the first control surface at `angle`, at every key. Cheap enough for
/// every frame: imported meshes are shared, not copied.
fn with_first_control(scene: &Scene, angle: f32) -> Scene {
    let mut scene = scene.clone();
    if let Some(object) = scene.objects.iter_mut().find(|o| !o.control_names().is_empty()) {
        let deflect = |ctl: &mut Vec<f32>| match ctl.first_mut() {
            Some(first) => *first = angle,
            None => ctl.push(angle),
        };
        deflect(&mut object.ctl);
        object.keys.iter_mut().for_each(|k| deflect(&mut k.ctl));
    }
    scene
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::{
        presets,
        scene::{Key, Pose},
    };

    #[test]
    fn only_differing_keys_or_spin_count_as_motion() {
        assert!(moves_by_itself(&presets::get("flap_demo").unwrap()));
        // The blades of a rotor do not count: they are no walls.
        assert!(!moves_by_itself(&presets::get("propeller").unwrap()));
        let mut scene = presets::get("wing").unwrap();
        scene.loop_len = 4.0;
        assert!(!moves_by_itself(&scene));
        let object = &mut scene.objects[0];
        object.set_key(Key::default());
        assert!(!moves_by_itself(&Scene { objects: vec![object.clone()], ..Default::default() }));
        object.set_key(Key { t: 1.0, ..Default::default() });
        assert!(!moves_by_itself(&scene));
        let raised = Pose { pos: Vec3::Y, ..Default::default() };
        scene.objects[0].set_key(Key { t: 2.0, pose: raised, ..Default::default() });
        assert!(moves_by_itself(&scene));
        scene.objects[0].visible = false;
        assert!(!moves_by_itself(&scene));
    }
}
