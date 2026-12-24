//! The description of a rotor, and generators for sensible blades from a few numbers.

use super::{Air, Section};
use crate::foil::{Conditions, Foil};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Lift curve slope in the definition of the Lock number.
pub const LOCK_SLOPE: f64 = 5.73;

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BladeStation {
    /// Share of the radius.
    pub r: f64,
    /// Metres.
    pub chord: f64,
    /// Angle of the chord to the plane of rotation, without the collective, degrees.
    pub twist: f64,
    /// Index into the list of sections. Between stations with different ones the coefficients
    /// are mixed.
    #[serde(default)]
    pub section: usize,
}

/// How the blades flap. The blade is rigid with even mass along its length.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Flap {
    /// Flapping hinge, share of the radius.
    pub hinge: f64,
    /// Air forces over inertia at sea level: rho a c R^4 / I, usually 5 (heavy) to 12 (light).
    pub lock: f64,
}

impl Default for Flap {
    fn default() -> Self {
        Flap { hinge: 0.04, lock: 8.0 }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Rotor {
    pub blades: u32,
    /// Metres.
    pub radius: f64,
    /// Where the lifting part of the blade begins, share of the radius.
    pub root: f64,
    /// From root to tip.
    pub stations: Vec<BladeStation>,
    /// Only used in forward flight.
    #[serde(default)]
    pub flap: Flap,
}

/// The few numbers a propeller can be made from.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Simple {
    pub diameter: f64,
    pub blades: u32,
    /// Way per turn without slip, metres.
    pub pitch: f64,
    /// At 75 % of the radius, metres.
    pub chord: f64,
    /// Tip chord over the chord at half the radius.
    pub taper: f64,
}

impl Default for Simple {
    fn default() -> Self {
        Simple { diameter: 0.254, blades: 2, pitch: 0.127, chord: 0.02, taper: 0.5 }
    }
}

/// A blade element with everything that does not depend on the operating point.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Element {
    pub r: f64,
    pub dr: f64,
    pub chord: f64,
    /// Radians.
    pub twist: f64,
    pub section: [usize; 2],
    pub mix: f64,
}

impl Rotor {
    /// Constant geometric pitch, chord growing to half the radius and tapering to the tip.
    pub fn propeller(s: &Simple) -> Rotor {
        let radius = 0.5 * s.diameter;
        let taper = s.taper.clamp(0.1, 1.5);
        let shape = |x: f64| if x < 0.5 { 0.7 + 0.6 * x } else { 1.0 + (taper - 1.0) * (x - 0.5) / 0.5 };
        let stations = (0..=17)
            .map(|i| {
                let x = 0.15 + 0.05 * i as f64;
                let twist = (s.pitch / (2.0 * PI * x * radius)).atan().to_degrees();
                BladeStation { r: x, chord: s.chord * shape(x) / shape(0.75), twist, section: 0 }
            })
            .collect();
        Rotor { blades: s.blades, radius, root: 0.15, stations, flap: Flap::default() }
    }

    /// Straight blades with linear twist, `twist` degrees from the axis to the tip (usually
    /// negative). The pitch at 75 % of the radius is the collective.
    pub fn helicopter(diameter: f64, blades: u32, chord: f64, twist: f64) -> Rotor {
        let station = |r: f64| BladeStation { r, chord, twist: twist * (r - 0.75), section: 0 };
        Rotor { blades, radius: 0.5 * diameter, root: 0.15, stations: vec![station(0.15), station(1.0)], flap: Flap::default() }
    }

    pub fn disc_area(&self) -> f64 {
        PI * self.radius * self.radius
    }

    /// Chord (metres) and twist (degrees) at a share of the radius.
    pub fn at(&self, r: f64) -> (f64, f64) {
        let e = self.between(r);
        (e.chord, e.twist.to_degrees())
    }

    /// Blade area over disc area.
    pub fn solidity(&self) -> f64 {
        let sum: f64 = self.elements(60).iter().map(|e| e.chord * e.dr).sum();
        self.blades as f64 * sum / self.disc_area()
    }

    /// Length of the lifting part over its mean chord.
    pub fn aspect(&self) -> f64 {
        let length = self.radius * (1.0 - self.root);
        length * length * self.blades as f64 / (self.solidity() * self.disc_area())
    }

    fn between(&self, r: f64) -> Element {
        let s = &self.stations;
        let i = s.partition_point(|s| s.r <= r).clamp(1, s.len() - 1);
        let (a, b) = (s[i - 1], s[i]);
        // Constant beyond the ends of the table.
        let t = ((r - a.r) / (b.r - a.r).max(1e-9)).clamp(0.0, 1.0);
        Element {
            r: r * self.radius,
            dr: 0.0,
            chord: a.chord + (b.chord - a.chord) * t,
            twist: (a.twist + (b.twist - a.twist) * t).to_radians(),
            section: [a.section, b.section],
            mix: t,
        }
    }

    /// Elements crowded at both ends, where the losses change quickly.
    pub(crate) fn elements(&self, n: usize) -> Vec<Element> {
        let edge = |i: f64| self.root + (1.0 - self.root) * 0.5 * (1.0 - (PI * i / n as f64).cos());
        (0..n)
            .map(|i| Element { dr: (edge(i as f64 + 1.0) - edge(i as f64)) * self.radius, ..self.between(edge(i as f64 + 0.5)) })
            .collect()
    }

    /// Reynolds numbers the sections see between the root and the tip, with room for a
    /// `speed` through or along the disc.
    pub fn reynolds(&self, rpm: f64, speed: f64, air: &Air) -> [f64; 2] {
        let omega = rpm * PI / 30.0;
        let re = |x: f64, w: f64| self.at(x).0 * w / air.nu;
        let tip = omega * self.radius;
        let ends = [re(self.root.max(0.2), omega * self.root.max(0.2) * self.radius), re(0.95, tip + speed)];
        let middle = re(0.6, 0.6 * tip + speed);
        [0.7 * ends[0].min(middle), 1.1 * ends[1].max(middle)]
    }

    /// Solves the polars this rotor needs, one section per foil. `base` sets the transition:
    /// smooth blades in quiet air by default, `trip` near the nose for rough ones.
    pub fn sections(&self, foils: &[(String, Foil)], re: [f64; 2], base: &Conditions) -> Result<Vec<Section>, String> {
        let aspect = self.aspect();
        foils.par_iter().map(|(name, foil)| Section::solve(name, foil, re, base, aspect)).collect()
    }

    pub fn check(&self) -> Result<(), String> {
        if !(1..=64).contains(&self.blades) {
            return Err("a rotor needs 1 to 64 blades".into());
        }
        if !(self.radius > 0.0 && self.radius.is_finite() && self.root >= 0.02 && self.root < 0.9) {
            return Err("invalid radius or root cut-out".into());
        }
        if self.stations.len() < 2 {
            return Err("a blade needs two stations".into());
        }
        for s in &self.stations {
            if ![s.r, s.chord, s.twist].iter().all(|x| x.is_finite()) || s.chord <= 0.0 || s.chord > 2.0 * self.radius || s.twist.abs() > 90.0 {
                return Err(format!("invalid blade station at {}", s.r));
            }
        }
        if self.stations.windows(2).any(|w| w[1].r <= w[0].r) {
            return Err("blade stations must go from root to tip".into());
        }
        let f = &self.flap;
        if !(f.hinge.is_finite() && (0.0..=0.5).contains(&f.hinge) && f.lock.is_finite() && f.lock > 0.0) {
            return Err("invalid flapping hinge or Lock number".into());
        }
        Ok(())
    }

    pub(crate) fn check_with(&self, sections: &[Section], air: &Air) -> Result<(), String> {
        self.check()?;
        air.check()?;
        match self.stations.iter().map(|s| s.section).max() {
            Some(top) if top < sections.len() => Ok(()),
            _ => Err("a blade station names a section that is not there".into()),
        }
    }
}
