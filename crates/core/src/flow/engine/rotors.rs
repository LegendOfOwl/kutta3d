//! The rotors in the flow: wind and pace that suit them, the discs that act on the air, the blades on screen.

use super::Engine;
use crate::{
    analysis::{
        origin::Origin,
        rotor::{self, Job, Pace, RotorReport},
    },
    text::Message,
};
use glam::{Mat4, Vec3};
use k3d_geom::scene::{Shape, attitude};
use k3d_render::Spinner;
use k3d_sim::{Disc, Solver};
use std::sync::Arc;

/// Most that a blade turns between two pictures, as a share of the way to the next blade: more, and it
/// would seem to stand or to run backwards.
const TURN_LIMIT: f32 = 0.11;
/// The flow starts anew when its speed changes by more than this factor.
const OTHER_PACE: f32 = 1.3;
/// Rain is only shown while the wind has this share of the measuring speed.
const RAIN_WIND: f32 = 0.6;

impl Engine {
    /// The rotors of the scene as they stand in the wind now.
    pub(crate) fn rotor_jobs(&self) -> Vec<Job> {
        let objects = self.scene.objects.iter().enumerate().filter(|(_, o)| o.visible);
        let rotors = objects.filter_map(|(i, o)| if let Shape::Rotor(p) = &o.shape { Some((i, o, p)) } else { None });
        let mut rotors = rotors.take(rotor::MOST).peekable();
        if rotors.peek().is_none() || self.reference.is_none() {
            return vec![];
        }
        let (turn, metres) = (attitude(self.alpha, self.beta, self.pivot), f64::from(self.metres()));
        rotors
            .map(|(object, o, p)| {
                let pose = o.pose_at(self.playhead).0;
                let axis = (turn * pose.matrix()).transform_vector3(p.axis()).normalize_or_zero();
                Job {
                    object,
                    params: p.clone(),
                    metres: metres * f64::from(pose.scale.max(1e-3)),
                    speed: f64::from(self.real[1].max(0.0)),
                    // Turning about the wind changes nothing, and neither does the last digit.
                    lean: (f64::from(axis.x) * 1e4).round() * 1e-4,
                    ncrit: self.surface[0],
                    trip: self.surface[1],
                }
            })
            .collect()
    }

    /// The loads on screen are those of the scene as it is, and the flow can take them.
    pub fn rotors_ready(&self) -> bool {
        let jobs = self.rotor_jobs();
        jobs.is_empty() || self.rotors.is_current(&jobs) && self.sim.as_ref().is_none_or(Solver::has_disc_shaders)
    }

    /// There are loads of these very rotors, although perhaps of a moment ago, when they stood a little differently.
    pub(crate) fn rotors_known(&self) -> bool {
        let jobs = self.rotor_jobs();
        jobs.is_empty() || self.rotors.is_about(&jobs) && self.sim.as_ref().is_none_or(Solver::has_disc_shaders)
    }

    /// A flow does not begin before the first loads are there. Later ones come while it runs.
    pub(super) fn waits_for_rotors(&self) -> bool {
        let first = self.rotors.reports.is_empty() || self.sim.as_ref().is_some_and(|s| s.steps_done() == 0);
        first && !self.rotors_known()
    }

    /// Wait for the loads, for pictures without a window.
    pub(crate) fn finish_rotors(&mut self) {
        let jobs = self.rotor_jobs();
        if !jobs.is_empty() && !self.rotors.is_current(&jobs) {
            self.rotors.finish(jobs);
            self.discs_from = None;
        }
    }

    /// Lightest wind that the rotors of this scene need, m/s.
    pub(crate) fn least_wind(&self) -> f32 {
        self.rotors.good().map(|r| r.least_wind()).fold(0.0, f64::max) as f32
    }

    /// Fastest slipstream in this wind (m/s), over the wind.
    pub(crate) fn wake_in(&mut self, wind: f32) -> f32 {
        let from: Vec<_> = self.rotors.good().map(|r| Origin::of(Some(r))).collect();
        if (&self.wake.0, self.wake.1) != (&from, wind) {
            let wake = |r: &Arc<RotorReport>| {
                let lean = r.job.lean as f32;
                Disc { axis: Vec3::new(lean, (1.0 - lean * lean).max(0.0).sqrt(), 0.0), load: r.table(f64::from(wind)), ..Disc::uniform(Vec3::ZERO, 1.0, 0.0) }.wake_speed()
            };
            self.wake = (from, wind, self.rotors.good().map(wake).fold(1.0, f32::max));
        }
        self.wake.2
    }

    /// Nothing blows in reality; the tunnel keeps a breath of wind because the solver needs one.
    pub fn is_hovering(&self) -> bool {
        self.rotors.good().next().is_some() && self.wind > 1.001 * self.real[1]
    }

    /// Rain falls along the wind, and there is hardly any near hover.
    pub fn is_rain_off(&self) -> bool {
        self.view.drops.on && self.pace.wind() < RAIN_WIND
    }

    /// Choose the speeds of the tunnel for the rotors in it.
    pub(super) fn set_pace(&mut self) {
        if self.rotors.reports.is_empty() && self.shared_wind.is_none() {
            (self.wind, self.rotor_problem) = (self.real[1], None);
            self.use_pace(Pace::new(self.speed, 1.0));
            return;
        }
        let [wind, wake] = self.shared_wind.unwrap_or_else(|| {
            let wind = self.real[1].max(self.least_wind()).max(0.01);
            [wind, self.wake_in(wind)]
        });
        self.wind = wind;
        self.use_pace(Pace::new(self.speed, wake));
    }

    fn use_pace(&mut self, new: Pace) {
        let old = std::mem::replace(&mut self.pace, new);
        if old == new {
            return;
        }
        let far = |a: f32, b: f32| !(b / OTHER_PACE..=b * OTHER_PACE).contains(&a);
        // A user who moves the slider of the inlet speed sees the flow follow; another rotor or hover is another flow.
        if far(old.wind(), new.wind()) { self.reset() } else { self.invalidate() }
    }

    /// The grid takes only a part of the load of the rotors.
    pub fn is_load_held_back(&self) -> bool {
        !self.wake.0.is_empty() && self.pace.is_short_of(self.wake.2)
    }

    /// Reports with the world matrices of their objects, without the turning of the blades, and radii in the world.
    pub(super) fn placed_rotors(&self) -> impl Iterator<Item = (&Arc<RotorReport>, Mat4, f32)> {
        self.rotors.good().filter_map(|r| {
            let Shape::Rotor(p) = &self.scene.objects.get(r.job.object)?.shape else { return None };
            let world = self.rotor_places.iter().find(|w| w.0 == r.job.object)?.1;
            Some((r, world, p.radius() * world.x_axis.truncate().length()))
        })
    }

    /// What the rotors do to the air in a wind of the real thing.
    fn discs(&self, wind: f32) -> Vec<Disc> {
        self.placed_rotors()
            .map(|(r, world, radius)| Disc {
                centre: world.w_axis.truncate(),
                axis: world.transform_vector3(r.job.params.axis()).normalize_or_zero(),
                aft: Vec3::X,
                clockwise: false,
                radius,
                hub: r.rotor.root as f32 * radius,
                thickness: 3.0,
                load: r.table(f64::from(wind)),
            })
            .collect()
    }

    pub(super) fn place_discs(&mut self) {
        let now = Some((self.rotor_places.clone(), self.wind));
        let Some(sim) = &self.sim else { return };
        if !sim.has_disc_shaders() || (sim.discs().is_empty() && self.rotors.reports.is_empty()) || self.discs_from == now {
            return;
        }
        let mut discs = self.discs(self.wind);
        let domain = *sim.domain();
        self.rotor_problem = discs.iter().find_map(|d| {
            let cells = d.radius / domain.dx;
            (cells < 6.0).then(|| {
                Message::new(
                    format!("Pervanenin yarıçapı bu ızgarada yalnız {cells:.0} hücre; akışa etki etmesi için en az 6 gerekir. Tünel sekmesinde daha çok hücre seçin."),
                    format!("The rotor has a radius of only {cells:.0} cells on this grid and needs 6 to act on the air. Choose more cells in the Tunnel tab."),
                )
            })
        });
        // The box of a scene that was symmetric until now is on its way out.
        discs.retain(|d| d.radius / domain.dx >= 6.0 && !(domain.symmetric && d.centre.z.abs() < d.radius));
        if let Some(sim) = &mut self.sim {
            sim.set_discs(&discs);
        }
        self.discs_from = now;
    }

    pub(super) fn turn_of(&self, object: usize) -> f32 {
        self.blade_turns.get(object).map_or(0.0, |t| t[0])
    }

    /// The blades turn in the slow motion of the flow, so that they and the air keep their real proportion, but never
    /// so fast that the eye loses them.
    pub(super) fn turn_blades(&mut self, steps: u32) {
        let Some(sim) = &self.sim else { return };
        // Metres that the air of the measuring speed moves in one step, over that speed.
        let seconds = steps as f32 * self.pace.inlet * sim.domain().dx * self.metres() / self.wind.max(1e-3);
        let turns: Vec<(usize, f32)> = self
            .rotors
            .good()
            .map(|r| {
                let real = std::f32::consts::TAU * r.job.params.rpm / 60.0 * seconds;
                (r.job.object, real.min(TURN_LIMIT * std::f32::consts::TAU / r.rotor.blades as f32))
            })
            .collect();
        if !turns.is_empty() {
            self.blade_turns.resize(self.scene.objects.len(), [0.0; 2]);
        }
        for (object, by) in turns {
            if let Some(t) = self.blade_turns.get_mut(object) {
                *t = [(t[0] + by).rem_euclid(std::f32::consts::TAU), by];
            }
        }
    }

    pub(super) fn spinners(&self) -> Vec<Spinner> {
        let rotors = self.scene.objects.iter().enumerate().filter(|(_, o)| o.visible && !o.shape.is_solid());
        rotors
            .filter_map(|(object, o)| {
                let part = self.parts.iter().position(|p| p.object == object)?;
                let (Shape::Rotor(p), world) = (&o.shape, self.world.get(part)?) else { return None };
                Some(Spinner {
                    part,
                    centre: world.w_axis.truncate(),
                    axis: world.transform_vector3(p.axis()).normalize_or_zero(),
                    blade: world.transform_vector3(p.first_blade()).normalize_or_zero(),
                    radius: p.radius() * world.x_axis.truncate().length(),
                    blades: p.blades.clamp(1, 12),
                    turned: self.blade_turns.get(object).map_or(0.0, |t| t[1]),
                })
            })
            .take(k3d_render::MAX_SPINNERS)
            .collect()
    }

    /// Thrust at every hub: from, to, newtons.
    pub fn thrust_arrows(&self) -> impl Iterator<Item = (Vec3, Vec3, f64)> {
        let length = self.arrow_length();
        self.placed_rotors().map(move |(r, world, _)| {
            let from = world.w_axis.truncate();
            (from, from + world.transform_vector3(r.job.params.axis()).normalize_or_zero() * (r.thrust() as f32 * length), r.thrust())
        })
    }
}
