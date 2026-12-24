//! What belongs to a scene besides its objects: angles, tunnel, the real aircraft, the camera path.
//! Kept in the undo history together with the scene and written into the same `.k3d` file as extra
//! fields, which older versions of the program skip. Files without them open as they always did.

use crate::{
    actions::{ALPHA_LIMIT, SPEED_RANGE},
    analysis,
    camera_path::CameraKey,
    engine::{DEFAULT_TURBULENCE, Engine},
    i18n::Message,
    panels::analysis::Page,
};
use k3d_geom::{
    presets,
    scene::{Scene, Shape},
};
use serde::{Deserialize, Serialize};
use serde_json::Value;

pub const BETA_LIMIT: f32 = 20.0;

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
    pub ncrit: f32,
    pub trip: f32,
    pub stability: bool,
    pub mass: f32,
    pub cg: f32,
    pub camera_path: Vec<CameraKey>,
}

impl Default for Setup {
    fn default() -> Self {
        let s = analysis::Settings::default();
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
            camera_path: vec![],
        }
    }
}

impl Setup {
    pub fn of(engine: &Engine, settings: &analysis::Settings, camera_path: &[CameraKey]) -> Self {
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
        fit(&mut self.real_speed, 0.0, 150.0, fresh.real_speed);
        fit(&mut self.ncrit, 1.0, 14.0, fresh.ncrit);
        fit(&mut self.trip, 0.02, 1.0, fresh.trip);
        fit(&mut self.mass, 0.05, 5e4, fresh.mass);
        fit(&mut self.cg, -20.0, 120.0, fresh.cg);
        self.margin = self.margin.filter(|m| m.is_finite()).map(|m| m.clamp(0.6, 2.5));
        self.camera_path.retain(|k| k.is_sane());
        self.camera_path.sort_by(|a, b| a.t.total_cmp(&b.t));
        self
    }

    /// The part that the flow simulation needs. The caller tells the engine what changed.
    pub fn put_into(&self, engine: &mut Engine) {
        (engine.alpha, engine.beta) = (self.alpha, self.beta);
        (engine.re, engine.speed, engine.turbulence) = (self.re, self.inlet_speed, self.turbulence);
        (engine.tunnel.margin, engine.tunnel.clearance) = (self.margin, self.clearance);
        engine.real = [self.real_chord, self.real_speed];
        engine.surface = [self.ncrit, self.trip];
    }

    pub fn put_into_analysis(&self, s: &mut analysis::Settings) {
        (s.chord_m, s.speed, s.ncrit, s.trip) = (self.real_chord, self.real_speed, self.ncrit, self.trip);
        (s.stability, s.mass, s.cg) = (self.stability, self.mass, self.cg);
    }
}

/// Size, speed and angle that suit a ready-made scene with a rotor or a known size; nothing for the others.
pub fn of_preset(name: &str) -> Extras {
    let (real_chord, real_speed, alpha) = match name {
        "propeller" => (0.254, 10.0, 0.0),
        "propeller_wing" => (0.15, 10.0, 5.0),
        "helicopter" => (7.7, 0.0, 0.0),
        // 15 m of span, 350 kg, about 100 km/h.
        "sailplane" => {
            let setup = Setup { real_chord: 0.704, real_speed: 28.0, re: 1.31e6, alpha: 3.0, mass: 350.0, ..Default::default() };
            return Extras { setup: Some(setup), ..Default::default() };
        }
        _ => return Extras::default(),
    };
    Extras { setup: Some(Setup { real_chord, real_speed, alpha, ..Default::default() }), ..Default::default() }
}

/// For a scene that brings no conditions of its own: what a ready-made one brought goes, what the user chose stays.
pub fn without_preset(now: Setup) -> Setup {
    let fresh = Setup::default();
    let brought = presets::NAMES.iter().filter_map(|name| of_preset(name).setup);
    let Some(p) = brought.into_iter().find(|p| (p.real_chord, p.real_speed) == (now.real_chord, now.real_speed)) else { return now };
    let back = |now: f32, brought: f32, fresh: f32| if now == brought { fresh } else { now };
    Setup {
        re: back(now.re, p.re, fresh.re),
        mass: back(now.mass, p.mass, fresh.mass),
        real_chord: fresh.real_chord,
        real_speed: fresh.real_speed,
        ..now
    }
}

/// A scene as it was read or chosen, with rotations for the propellers of old files.
pub fn complete(mut scene: Scene, extras: &Extras) -> Scene {
    if scene.objects.iter().any(|o| matches!(&o.shape, Shape::Rotor(p) if p.is_unset())) {
        let s = extras.setup.clone().unwrap_or_default();
        crate::rotor::adopt(&mut scene, s.real_chord, s.real_speed);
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
}

impl Extras {
    /// Damage costs only the field that has it.
    pub fn from_json(text: &str) -> Self {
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
        }
    }

    /// Put the fields behind those of a scene that is JSON already.
    pub fn append_to(&self, scene: String) -> String {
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
