//! What belongs to a scene besides its objects: angles, tunnel, the real aircraft, the camera path.
//! Kept in the undo history together with the scene and written into the same `.k3d` file as extra
//! fields, which older versions of the program skip. Files without them open as they always did.

use crate::{
    analysis::{rotor, wing},
    flow::{
        engine::{Conditions, DEFAULT_TURBULENCE, Engine},
        tape::Tape,
    },
    project::camera_path::CameraKey,
    text::Message,
};
use k3d_geom::{
    presets,
    scene::{Scene, Shape},
};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::sync::Arc;

pub const ALPHA_LIMIT: f32 = 40.0;
pub(crate) const BETA_LIMIT: f32 = 20.0;
pub const SPEED_RANGE: std::ops::RangeInclusive<f32> = 0.02..=0.12;

/// The pages of the analysis window.
#[derive(Clone, Copy, PartialEq, Default, Debug, Serialize, Deserialize)]
pub enum Page {
    #[default]
    Wing,
    Section,
    Span,
    Stability,
    /// Glide, climb and range with the mass of the airplane.
    Flight,
    /// One measure of the wing over a range.
    Measures,
    /// Propeller or helicopter, where the scene has one.
    Rotor,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Setup {
    pub alpha: f32,
    pub beta: f32,
    /// Of the tunnel.
    pub re: f32,
    pub inlet_speed: f32,
    pub turbulence: f32,
    /// None: what suits the scene.
    pub margin: Option<f32>,
    pub clearance: f32,
    /// Mean chord and speed of the real aircraft.
    pub real_chord: f32,
    pub real_speed: f32,
    pub(crate) ncrit: f32,
    pub(crate) trip: f32,
    pub(crate) stability: bool,
    pub mass: f32,
    pub(crate) cg: f32,
    /// Motor and battery of the real aircraft.
    pub power: wing::flight::Power,
    pub camera_path: Vec<CameraKey>,
}

impl Default for Setup {
    fn default() -> Self {
        let s = wing::Settings::default();
        Setup {
            alpha: 0.0,
            beta: 0.0,
            re: 1e5,
            inlet_speed: 0.08,
            turbulence: DEFAULT_TURBULENCE,
            margin: None,
            clearance: 0.02,
            real_chord: s.chord_m,
            real_speed: s.speed,
            ncrit: s.ncrit,
            trip: s.trip,
            stability: s.stability,
            mass: s.mass,
            cg: s.cg,
            power: s.power,
            camera_path: vec![],
        }
    }
}

impl Setup {
    pub fn of(engine: &Engine, settings: &wing::Settings, camera_path: &[CameraKey]) -> Self {
        Setup {
            alpha: engine.alpha,
            beta: engine.beta,
            re: engine.re,
            inlet_speed: engine.speed,
            turbulence: engine.turbulence,
            margin: engine.tunnel.margin,
            clearance: engine.tunnel.clearance,
            real_chord: settings.chord_m,
            real_speed: settings.speed,
            ncrit: settings.ncrit,
            trip: settings.trip,
            stability: settings.stability,
            mass: settings.mass,
            cg: settings.cg,
            power: settings.power,
            camera_path: camera_path.to_vec(),
        }
    }

    /// A file may hold anything; the program works within the limits of its controls.
    fn within_limits(mut self) -> Self {
        let fresh = Setup::default();
        let fit = |v: &mut f32, low: f32, high: f32, or: f32| *v = if v.is_finite() { v.clamp(low, high) } else { or };
        fit(&mut self.alpha, -ALPHA_LIMIT, ALPHA_LIMIT, fresh.alpha);
        fit(&mut self.beta, -BETA_LIMIT, BETA_LIMIT, fresh.beta);
        fit(&mut self.re, 50.0, 1e7, fresh.re);
        fit(&mut self.inlet_speed, *SPEED_RANGE.start(), *SPEED_RANGE.end(), fresh.inlet_speed);
        fit(&mut self.turbulence, 0.0, 10.0, fresh.turbulence);
        fit(&mut self.clearance, 0.0, 3.0, fresh.clearance);
        // The diameter where a rotor leads the scene, which may also stand still in the air.
        fit(&mut self.real_chord, 0.02, 40.0, fresh.real_chord);
        fit(&mut self.real_speed, 0.0, 300.0, fresh.real_speed);
        fit(&mut self.ncrit, 1.0, 14.0, fresh.ncrit);
        fit(&mut self.trip, 0.02, 1.0, fresh.trip);
        fit(&mut self.mass, 0.05, 5e4, fresh.mass);
        fit(&mut self.cg, -20.0, 120.0, fresh.cg);
        self.power = self.power.within_limits();
        self.margin = self.margin.filter(|m| m.is_finite()).map(|m| m.clamp(0.6, 2.5));
        self.camera_path.retain(|k| k.is_sane());
        self.camera_path.sort_by(|a, b| a.t.total_cmp(&b.t));
        self
    }

    /// The part that the flow simulation needs.
    pub fn conditions(&self) -> Conditions {
        Conditions {
            alpha: self.alpha,
            beta: self.beta,
            re: self.re,
            speed: self.inlet_speed,
            turbulence: self.turbulence,
            margin: self.margin,
            clearance: self.clearance,
            real: [self.real_chord, self.real_speed],
            surface: [self.ncrit, self.trip],
        }
    }

    pub fn put_into_analysis(&self, s: &mut wing::Settings) {
        (s.chord_m, s.speed, s.ncrit, s.trip) = (self.real_chord, self.real_speed, self.ncrit, self.trip);
        (s.stability, s.mass, s.cg) = (self.stability, self.mass, self.cg);
        s.power = self.power;
    }
}

/// Size, speed and angle that suit a ready-made scene with a rotor, a rocket or a known size; nothing for the others.
pub fn of_preset(name: &str) -> Extras {
    let (real_chord, real_speed, alpha) = match name {
        "propeller" => (0.254, 10.0, 0.0),
        "propeller_wing" => (0.15, 10.0, 5.0),
        "helicopter" => (7.7, 0.0, 0.0),
        // 15 m of span, 350 kg, about 100 km/h.
        "sailplane" => {
            let setup = Setup { real_chord: 0.704, real_speed: 28.0, re: 1.31e6, alpha: 3.0, mass: 350.0, power: wing::flight::Power { on: false, ..Default::default() }, ..Default::default() };
            return Extras { setup: Some(setup), ..Default::default() };
        }
        // The Reynolds number of the real one, on its length; the grid resolves what it can.
        "rocket" => {
            let setup = Setup { real_chord: 0.9, real_speed: 100.0, re: 6e6, alpha: 4.0, ..Default::default() };
            return Extras { setup: Some(setup), ..Default::default() };
        }
        _ => return Extras::default(),
    };
    Extras { setup: Some(Setup { real_chord, real_speed, alpha, ..Default::default() }), ..Default::default() }
}

/// For the scene `new`, which brings no conditions of its own, in place of `old`.
pub fn left_for(new: &Scene, old: &Scene, mut now: Setup) -> Setup {
    let fresh = Setup::default();
    let leaves = |led: fn(&Scene) -> bool| led(old) && !led(new);
    let (rotor, rocket) = (leaves(Scene::is_led_by_rotor), leaves(Scene::is_led_by_rocket));
    if rotor || rocket {
        // Their size and speed say nothing about a wing or a car, nor does the Reynolds number that came with a rocket.
        if rocket && of_preset("rocket").setup.is_some_and(|s| s.re == now.re) {
            now.re = fresh.re;
        }
        (now.real_chord, now.real_speed) = (fresh.real_chord, fresh.real_speed);
    }
    without_preset(now)
}

/// Lowest speed of the real thing: only a rotor can stand still in the air.
pub fn least_speed(scene: &Scene) -> f32 {
    if scene.is_led_by_rotor() { 0.0 } else { 2.0 }
}

/// The size in metres that goes with the scene in the flow, while `real` is that of the edited one. The flow may still
/// show the rotor or rocket before the last change, and that one keeps its size.
pub fn size_in_flow(real: f32, edited: &Scene, in_flow: &Scene) -> f32 {
    edited.lead_length().map_or(real, |length| real * (in_flow.lead_length().unwrap_or(length) / length))
}

/// What a ready-made scene brought goes, what the user chose stays.
fn without_preset(now: Setup) -> Setup {
    let fresh = Setup::default();
    let brought = presets::NAMES.iter().filter_map(|name| of_preset(name).setup);
    let Some(p) = brought.into_iter().find(|p| (p.real_chord, p.real_speed) == (now.real_chord, now.real_speed)) else { return now };
    let back = |now: f32, brought: f32, fresh: f32| if now == brought { fresh } else { now };
    Setup {
        re: back(now.re, p.re, fresh.re),
        mass: back(now.mass, p.mass, fresh.mass),
        power: if now.power == p.power { fresh.power } else { now.power },
        real_chord: fresh.real_chord,
        real_speed: fresh.real_speed,
        ..now
    }
}

/// A scene as it was read or chosen, with rotations for the propellers of old files.
pub(crate) fn complete(mut scene: Scene, extras: &Extras) -> Scene {
    if scene.objects.iter().any(|o| matches!(&o.shape, Shape::Rotor(p) if p.is_unset())) {
        let s = extras.setup.clone().unwrap_or_default();
        rotor::adopt(&mut scene, s.real_chord, s.real_speed);
    }
    scene
}

/// Everything in a scene file that is not the scene.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct Extras {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub setup: Option<Setup>,
    /// Where one looked from.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub camera: Option<CameraKey>,
    /// The page of the analysis window, if it was open.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub analysis: Option<Page>,
    /// What the user should know about a file that could not be taken over as it is.
    #[serde(skip)]
    pub note: Option<Message>,
    /// The file was a recording of this scene.
    #[serde(skip)]
    pub tape: Option<Arc<Tape>>,
}

impl Extras {
    /// Damage costs only the field that has it.
    pub(crate) fn from_json(text: &str) -> Self {
        #[derive(Deserialize, Default)]
        struct Raw {
            #[serde(default)]
            setup: Value,
            #[serde(default)]
            camera: Value,
            #[serde(default)]
            analysis: Value,
        }
        let raw: Raw = serde_json::from_str(text).unwrap_or_default();
        Extras {
            setup: serde_json::from_value(raw.setup).ok().map(Setup::within_limits),
            camera: serde_json::from_value(raw.camera).ok().filter(CameraKey::is_sane),
            analysis: serde_json::from_value(raw.analysis).ok(),
            note: None,
            tape: None,
        }
    }

    /// Put the fields behind those of a scene that is JSON already.
    pub(crate) fn append_to(&self, scene: String) -> String {
        let own = serde_json::to_string(self).unwrap_or_default();
        match (scene.strip_suffix('}'), own.strip_prefix('{')) {
            (Some(front), Some(back)) if back != "}" => format!("{front},{back}"),
            _ => scene,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_sailplane_leaves_nothing_behind() {
        let brought = of_preset("sailplane").setup.unwrap();
        let after = without_preset(brought.clone());
        assert_eq!(after, Setup { alpha: brought.alpha, ..Default::default() });
        // Choices of the user stay.
        let own = Setup { re: 4e5, mass: 420.0, ..brought };
        let after = without_preset(own);
        assert_eq!((after.re, after.mass, after.real_speed), (4e5, 420.0, Setup::default().real_speed));
        let own = Setup { re: 4e5, real_speed: 31.0, ..Default::default() };
        assert_eq!(without_preset(own.clone()), own);
    }

    #[test]
    fn the_rocket_leaves_nothing_behind() {
        let brought = of_preset("rocket").setup.unwrap();
        assert_eq!(without_preset(brought.clone()), Setup { alpha: brought.alpha, ..Default::default() });
        let own = Setup { re: 4e5, ..brought };
        assert_eq!(without_preset(own).re, 4e5);
    }

    #[test]
    fn size_and_speed_of_a_rotor_or_rocket_go_with_it() {
        let scene = |name| presets::get(name).unwrap();
        let of = |name| of_preset(name).setup.unwrap();
        let fresh = Setup::default();
        for name in ["helicopter", "propeller", "rocket"] {
            // Also where the user changed them.
            let own = Setup { real_chord: 1.7, real_speed: 41.0, ..of(name) };
            let left = left_for(&scene("car"), &scene(name), own.clone());
            assert_eq!((left.real_chord, left.real_speed, left.re), (fresh.real_chord, fresh.real_speed, fresh.re), "{name}");
            // Another of the same kind keeps them.
            assert_eq!(left_for(&scene(name), &scene(name), own.clone()), own, "{name}");
        }
        // A Reynolds number that somebody chose stays, and so does everything between two wings.
        assert_eq!(left_for(&scene("car"), &scene("rocket"), Setup { re: 4e5, ..of("rocket") }).re, 4e5);
        let own = Setup { real_chord: 1.7, real_speed: 41.0, ..Default::default() };
        assert_eq!(left_for(&scene("delta"), &scene("wing"), own.clone()), own);
    }

    #[test]
    fn a_rocket_in_the_flow_keeps_its_size() {
        let short = presets::get("rocket").unwrap();
        let mut long = short.clone();
        long.objects[0].base.scale *= 2.0;
        // The edited one is twice as long and has 1.8 m; the flow still has the one of 0.9 m.
        assert!((size_in_flow(1.8, &long, &short) - 0.9).abs() < 1e-6);
        assert_eq!(size_in_flow(1.8, &long, &long), 1.8);
        // A wing in the flow has no such length, and an edited wing none to compare with.
        let wing = presets::get("wing").unwrap();
        assert_eq!((size_in_flow(1.8, &long, &wing), size_in_flow(0.2, &wing, &long)), (1.8, 0.2));
    }

    #[test]
    fn only_a_rotor_stands_still() {
        let least = |name| least_speed(&presets::get(name).unwrap());
        assert_eq!(["helicopter", "propeller", "propeller_wing", "rocket", "wing", "car"].map(least), [0.0, 0.0, 2.0, 2.0, 2.0, 2.0]);
    }

    #[test]
    fn values_from_a_file_stay_within_the_controls() {
        let wild = r#"{"setup": {"alpha": 900, "re": -3, "mass": 0, "margin": 77, "camera_path": [{"t": 1, "target": [0,0,0], "yaw": 0, "pitch": 0, "dist": -1}]}, "camera": 3}"#;
        let e = Extras::from_json(wild);
        let s = e.setup.unwrap();
        assert_eq!((s.alpha, s.re, s.mass, s.margin, s.camera_path.len()), (ALPHA_LIMIT, 50.0, 0.05, Some(2.5), 0));
        assert!(e.camera.is_none());
        // One field of the wrong kind loses the setup, not the file.
        assert_eq!(Extras::from_json(r#"{"setup": {"alpha": "steep"}, "objects": []}"#), Extras::default());
        assert_eq!(Extras::from_json("no json"), Extras::default());
    }
}
