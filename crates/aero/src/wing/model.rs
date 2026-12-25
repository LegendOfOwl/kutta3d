//! Plain description of an airplane and of the flight condition.

use crate::body::Body;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub enum Kind {
    #[default]
    Main,
    Second,
    Tail,
    Fin,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Station {
    /// Leading edge; twist turns the chord about this point.
    pub le: [f64; 3],
    pub chord: f64,
    /// Nose up positive, degrees.
    pub twist_deg: f64,
    /// Position for `Sections`, 0 root .. 1 tip.
    pub eta: f64,
    /// Mean camber line as (x/c, dz/dx), x ascending; empty = use `alpha0`.
    #[serde(default)]
    pub camber: Vec<[f64; 2]>,
    /// Zero-lift angle in degrees, only used without a camber table.
    #[serde(default)]
    pub alpha0: f64,
    /// The wing changes its course here: a strip of the lattice has to end. Stations that only describe
    /// a curved outline leave this off.
    #[serde(default)]
    pub kink: bool,
    /// t/c, for drawing; the thin-surface methods do not use it.
    #[serde(default)]
    pub thickness: f64,
}

impl Station {
    pub fn new(le: [f64; 3], chord: f64, twist_deg: f64, eta: f64) -> Self {
        Station { le, chord, twist_deg, eta, ..Default::default() }
    }

    /// Camber slope at x/c.
    pub(crate) fn slope(&self, x: f64) -> f64 {
        let c = &self.camber;
        if c.is_empty() {
            return self.alpha0.to_radians().tan();
        }
        let i = c.partition_point(|p| p[0] < x);
        if i == 0 {
            c[0][1]
        } else if i == c.len() {
            c[i - 1][1]
        } else {
            let (a, b) = (c[i - 1], c[i]);
            a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]).max(1e-12)
        }
    }
}

/// A hinged trailing edge part.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct ControlRange {
    /// Ends as fractions of the semi-span, measured along the surface from the root.
    pub s0: f64,
    pub s1: f64,
    /// Hinge position, x/c.
    pub hinge: f64,
    /// Trailing edge down positive (on a fin: toward port for stations going up), degrees.
    pub deflection: f64,
    /// Opposite on the port side (aileron).
    pub anti: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Surface {
    pub name: String,
    #[serde(default)]
    pub kind: Kind,
    /// Root to tip (starboard half of a symmetric surface; a fin goes upward).
    pub stations: Vec<Station>,
    /// Mirrored in z = 0.
    pub symmetric: bool,
    /// Index into the list of section providers.
    #[serde(default)]
    pub section: usize,
    #[serde(default)]
    pub control: Vec<ControlRange>,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Reference {
    pub area: f64,
    pub chord: f64,
    pub span: f64,
    /// Moment reference point, normally the centre of gravity.
    pub point: [f64; 3],
}

/// Inertias use the flight mechanics names: `ixx` roll, `iyy` pitch, `izz` yaw, `ixz` the
/// product of the forward and downward coordinates, all about the centre of gravity.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Mass {
    pub mass: f64,
    pub cg: [f64; 3],
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
    pub ixz: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Airplane {
    pub surfaces: Vec<Surface>,
    pub reference: Reference,
    #[serde(default)]
    pub mass: Option<Mass>,
    /// Their drag counts with that of the sections; lift and moment of bodies are left out.
    #[serde(default)]
    pub bodies: Vec<Body>,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Flight {
    /// Degrees, nose up.
    pub alpha: f64,
    /// Degrees, positive with the wind from starboard.
    pub beta: f64,
    pub speed: f64,
    pub rho: f64,
    /// Kinematic viscosity.
    pub nu: f64,
    /// Roll (starboard down), pitch (nose up), yaw (nose to starboard) rate, rad/s, body axes
    /// through the centre of gravity.
    #[serde(default)]
    pub rates: [f64; 3],
    /// Height of the reference point over the ground, if there is a ground.
    #[serde(default)]
    pub ground: Option<f64>,
}

impl Default for Flight {
    fn default() -> Self {
        Flight { alpha: 0.0, beta: 0.0, speed: 20.0, rho: 1.225, nu: 1.5e-5, rates: [0.0; 3], ground: None }
    }
}

impl Flight {
    pub fn at(alpha: f64) -> Self {
        Flight { alpha, ..Default::default() }
    }

    pub(crate) fn check(&self) -> Result<(), String> {
        let ok = [self.alpha, self.beta, self.speed, self.rho, self.nu].iter().chain(&self.rates).all(|x| x.is_finite())
            && self.speed > 0.0 && self.rho > 0.0 && self.nu > 0.0
            && self.alpha.abs() < 89.0 && self.beta.abs() < 89.0
            && self.ground.is_none_or(|h| h.is_finite() && h > 0.0);
        if ok { Ok(()) } else { Err("invalid flight condition".into()) }
    }
}

impl Airplane {
    pub fn check(&self) -> Result<(), String> {
        let r = &self.reference;
        if !(r.area > 0.0 && r.chord > 0.0 && r.span > 0.0 && r.area.is_finite() && r.chord.is_finite() && r.span.is_finite())
            || !r.point.iter().all(|x| x.is_finite())
        {
            return Err("reference area, chord and span must be positive".into());
        }
        if self.surfaces.is_empty() {
            return Err("no surfaces".into());
        }
        for s in &self.surfaces {
            if s.stations.len() < 2 {
                return Err(format!("surface '{}' needs two stations", s.name));
            }
            for t in &s.stations {
                let finite = t.le.iter().chain([&t.chord, &t.twist_deg, &t.eta, &t.alpha0]).all(|x| x.is_finite())
                    && t.camber.iter().flatten().all(|x| x.is_finite());
                if !finite || t.chord < 0.0 {
                    return Err(format!("surface '{}' has an invalid station", s.name));
                }
            }
            for c in &s.control {
                if ![c.s0, c.s1, c.hinge, c.deflection].iter().all(|x| x.is_finite()) || c.deflection.abs() > 80.0 {
                    return Err(format!("surface '{}' has an invalid control", s.name));
                }
            }
        }
        if let Some(b) = self.bodies.iter().find(|b| !b.is_sound()) {
            return Err(format!("invalid body '{}'", b.name));
        }
        if let Some(m) = &self.mass {
            let ok = [m.mass, m.ixx, m.iyy, m.izz].iter().all(|x| x.is_finite() && *x > 0.0)
                && m.cg.iter().chain([&m.ixz]).all(|x| x.is_finite())
                && m.ixz * m.ixz < m.ixx * m.izz;
            if !ok {
                return Err("invalid mass or inertia".into());
            }
        }
        Ok(())
    }

    /// Centre of rotation and of the dynamic moments.
    pub fn cg(&self) -> [f64; 3] {
        self.mass.map_or(self.reference.point, |m| m.cg)
    }
}
