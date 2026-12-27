//! A finned rocket: normal force, centre of pressure and drag up to Mach 5.
//!
//! * `normal`: the method of J. S. and J. A. Barrowman, with the lift of the body at larger angles.
//! * `drag`: drag at zero angle, split into its causes.
//! * `flight`: thrust, weight and drag together, up to the highest point.
//! * `wave`: drag of noses and boat tails faster than sound, tables from the live flow of `k3d_gas`.
//!
//! Sources, all opened for this module:
//! * [1] Barrowman and Barrowman, The Theoretical Prediction of the Center of Pressure, 1966,
//!   <https://www.apogeerockets.com/education/downloads/Barrowman_report.pdf>
//! * [2] Barrowman, The Practical Calculation of the Aerodynamic Characteristics of Slender Finned
//!   Vehicles, 1967, <https://ntrs.nasa.gov/citations/20010047838>
//! * [3] Jorgensen, Prediction of Static Aerodynamic Characteristics for Slender Bodies, NASA TR R-474,
//!   1977, <https://ntrs.nasa.gov/citations/19770026166>
//! * [4] Ferris, Static Stability Investigation of a Single-Stage Sounding Rocket, NASA TN D-4013,
//!   1967, <https://ntrs.nasa.gov/citations/19670020050>: measurements, see `tests/rocket.rs`.
//! * [5] Nakka, Experimental Rocketry, appendix B: six fins, and the 10 degrees up to which the method
//!   holds, <https://www.nakka-rocketry.net/RD_Appendix_B.html>
//! * [6] Babb and Fuller, Static Stability Investigation of a Sounding-Rocket Vehicle at Mach Numbers From 1.50
//!   to 4.63, NASA TN D-4014, 1967, <https://ntrs.nasa.gov/citations/19670020031>: measurements.
//! * [7] Dupuis and Hathaway, Aeroballistic Range Tests of the Basic Finner Reference Projectile at Supersonic
//!   Velocities, DREV TM-9703, 1997, <https://archive.org/details/DTIC_ADA636861>: measurements in free flight.
//! * [8] Syvertson and Dennis, A Second-Order Shock-Expansion Method Applicable to Bodies of Revolution Near Zero
//!   Lift, NACA Report 1328, 1957, <https://ntrs.nasa.gov/citations/19930091011>: measurements in its tables.
//! * [9] Stoney, Collection of Zero-Lift Drag Data on Bodies of Revolution From Free-Flight Investigations, NASA TR
//!   R-100, 1961, <https://ntrs.nasa.gov/citations/19630004995>: flights of finned bodies through the speed of sound.
//!
//! SI units; angles in degrees in the interface. Lengths along the axis count from the tip of the
//! nose. Coefficients are over the frontal area of the body.

mod drag;
mod flight;
mod normal;
mod wave;

pub use drag::*;
pub use flight::*;
pub use normal::*;

use crate::rotor::Air;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Up to here no shocks are expected, and the methods of subsonic flight hold.
pub const SUBSONIC: f64 = 0.8;
/// From here on all of the flow counts as faster than sound. Between the two the drag is a bridge between both methods.
pub const SUPERSONIC: f64 = 1.2;
/// Up to here the measurements reach.
pub const MAX_MACH: f64 = 5.0;
/// Largest angle for which numbers are given, degrees ([5]).
pub const MAX_ANGLE: f64 = 10.0;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Nose {
    Cone,
    /// Tangent ogive.
    #[default]
    Ogive,
    /// Half an ellipsoid.
    Ellipse,
}

impl Nose {
    /// Radius over that of the body at a share `t` of the length; `fineness` is length over diameter.
    pub fn radius(self, t: f64, fineness: f64) -> f64 {
        let t = t.clamp(0.0, 1.0);
        match self {
            Nose::Cone => t,
            Nose::Ellipse => (1.0 - (1.0 - t).powi(2)).max(0.0).sqrt(),
            Nose::Ogive => {
                // The circle that meets the cylinder without a kink. A nose shorter than half a
                // diameter would bulge, so there it is the ellipse.
                if fineness <= 0.5 {
                    return Nose::Ellipse.radius(t, fineness);
                }
                // In radii of the body.
                let length = 2.0 * fineness;
                let circle = 0.5 * (length * length + 1.0);
                let x = (1.0 - t) * length;
                ((circle * circle - x * x).sqrt() + 1.0 - circle).clamp(0.0, 1.0)
            }
        }
    }
}

/// The section of a fin.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Edges {
    /// Cut from a sheet: a round front and a back as thick as the fin.
    #[default]
    Sheet,
    /// Sharp in front and behind, thickest in the middle.
    Sharp,
    /// Sharp in front, thickest at its back.
    Wedge,
}

impl Edges {
    fn has_back(self) -> bool {
        self != Edges::Sharp
    }
}

/// Identical fins, evenly spaced around the body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fins {
    pub count: u32,
    pub root: f64,
    pub tip: f64,
    /// From the body to the tip of one fin.
    pub span: f64,
    /// How far the front of the tip lies behind the front of the root.
    pub sweep: f64,
    pub thickness: f64,
    pub edges: Edges,
    /// Front of the root, from the tip of the nose.
    pub front: f64,
}

impl Fins {
    /// Of one fin.
    pub fn area(&self) -> f64 {
        0.5 * (self.root + self.tip) * self.span
    }

    /// Cosine of the sweep of the line that halves the chords.
    fn cos_middle(&self) -> f64 {
        let back = self.sweep + 0.5 * (self.tip - self.root);
        self.span / self.span.hypot(back)
    }
}

/// A cone frustum that narrows the body to its end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tail {
    pub length: f64,
    pub diameter: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rocket {
    pub nose: Nose,
    pub nose_length: f64,
    pub diameter: f64,
    /// From the tip of the nose to the base, all of it.
    pub length: f64,
    pub tail: Option<Tail>,
    pub fins: Option<Fins>,
    /// Height of the grains on the surface.
    pub roughness: f64,
}

/// What keeps a rocket from being calculated.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Problem {
    /// A dimension is not a positive number.
    Size,
    /// The nose and the tail leave no room for each other.
    TooShort,
    /// The fins do not sit on the body.
    FinPlace,
    FinCount,
    /// Faster than `MAX_MACH`; the Mach number.
    TooFast(f64),
    /// Without wind there is no force.
    NoSpeed,
}

/// Wetted and side areas of the parts of the body.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Skin {
    pub wetted: f64,
    /// Seen from the side, and the distance of its middle from the tip.
    pub side: f64,
    pub side_middle: f64,
}

impl Rocket {
    pub fn check(&self) -> Result<(), Problem> {
        let sizes = [self.nose_length, self.diameter, self.length];
        if sizes.iter().any(|v| !(*v > 0.0) || !v.is_finite()) || !(self.roughness >= 0.0) {
            return Err(Problem::Size);
        }
        let mut straight = self.length - self.nose_length;
        if let Some(t) = self.tail {
            if !(t.length > 0.0 && t.diameter > 0.0 && t.diameter <= self.diameter) {
                return Err(Problem::Size);
            }
            straight -= t.length;
        }
        if !(straight >= -1e-9 * self.length) {
            return Err(Problem::TooShort);
        }
        if let Some(f) = self.fins {
            if !(3..=6).contains(&f.count) {
                return Err(Problem::FinCount);
            }
            if !(f.root > 0.0 && f.tip >= 0.0 && f.span > 0.0 && f.thickness >= 0.0 && f.sweep.is_finite()) {
                return Err(Problem::Size);
            }
            let slack = 1e-6 * self.length;
            if !(f.front >= self.nose_length - slack && f.front + f.root <= self.length + slack) {
                return Err(Problem::FinPlace);
            }
        }
        Ok(())
    }

    /// Frontal area of the body, the measure of all coefficients.
    pub fn area(&self) -> f64 {
        0.25 * PI * self.diameter * self.diameter
    }

    /// Length over diameter.
    pub fn fineness(&self) -> f64 {
        self.length / self.diameter
    }

    pub fn base_diameter(&self) -> f64 {
        self.tail.map_or(self.diameter, |t| t.diameter)
    }

    fn tail_length(&self) -> f64 {
        self.tail.map_or(0.0, |t| t.length)
    }

    /// Of the body at a distance `x` from the tip.
    pub fn radius(&self, x: f64) -> f64 {
        let r = 0.5 * self.diameter;
        let from = self.length - self.tail_length();
        if x < self.nose_length {
            r * self.nose.radius(x / self.nose_length, self.nose_length / self.diameter)
        } else if let Some(t) = self.tail.filter(|_| x > from) {
            r + (0.5 * t.diameter - r) * ((x - from) / t.length).min(1.0)
        } else {
            r
        }
    }

    /// Integrals over the body from `a` to `b`.
    pub(crate) fn skin(&self, a: f64, b: f64) -> Skin {
        const N: usize = 400;
        let mut s = Skin { wetted: 0.0, side: 0.0, side_middle: 0.0 };
        if b <= a {
            return s;
        }
        // Dense at the front, where a round nose is steep.
        let at = |i: usize| a + (b - a) * (i as f64 / N as f64).powi(2);
        for i in 0..N {
            let (x, y) = (at(i), at(i + 1));
            let (r, q) = (self.radius(x), self.radius(y));
            s.wetted += PI * (r + q) * (y - x).hypot(q - r);
            let strip = (r + q) * (y - x);
            s.side += strip;
            s.side_middle += strip * 0.5 * (x + y);
        }
        s.side_middle /= s.side.max(1e-300);
        s
    }

    /// Everything at one speed. Fails beyond `MAX_MACH`.
    pub fn at(&self, speed: f64, air: &Air) -> Result<State, Problem> {
        self.check()?;
        if !(speed > 0.0) {
            return Err(Problem::NoSpeed);
        }
        let mach = speed / air.sound;
        if !(mach <= MAX_MACH) {
            return Err(Problem::TooFast(mach));
        }
        Ok(State { mach, speed, air: *air, lift: self.lift(mach), drag: self.drag(speed, air) })
    }
}

/// A rocket at one speed.
#[derive(Clone, Copy, Debug)]
pub struct State {
    pub mach: f64,
    pub speed: f64,
    pub air: Air,
    pub lift: Lift,
    pub drag: Drag,
}

impl State {
    pub fn dynamic_pressure(&self) -> f64 {
        0.5 * self.air.rho * self.speed * self.speed
    }
}

/// How a rocket behaves with this distance from the centre of gravity back to the centre of pressure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Verdict {
    /// Turns over.
    Unstable,
    /// Less than one calibre: no reserve. Near the speed of sound more is asked for, see `allowance`.
    Marginal,
    Stable,
    /// More than `MANY_CALIBRES`: turns strongly into a side wind.
    Overstable,
}

/// Rules of thumb among builders of model rockets, not theory.
pub const ONE_CALIBRE: f64 = 1.0;
pub const MANY_CALIBRES: f64 = 2.0;

/// From here on fins lose lift at small angles, which no linear method knows.
pub const FAST: f64 = 0.6;

/// What a verdict asks for beyond the usual calibre. The centre of the Arcas ([4]) was calculated up to 0.4
/// calibres too far back at Mach 0.6 and up to 1.2 at Mach 0.8; from Mach 1.2 on it lay behind the calculated one ([4],
/// [6]). The rule of one calibre lives with the first; the difference is added here, so that the same reserve is left. A
/// precaution after one rocket, not a correction. At Mach 1 the long Arcas was off by 1.8 calibres for a moment, which is
/// not asked for: a rocket passes it in a fraction of a second.
pub fn allowance(mach: f64) -> f64 {
    along(&[(FAST, 0.0), (SUBSONIC, 0.8), (1.05, 0.8), (SUPERSONIC, 0.0)], mach)
}

impl Verdict {
    /// With the calculated margin at zero angle.
    pub fn of(calibres: f64, mach: f64) -> Verdict {
        match calibres {
            c if !(c > 0.0) => Verdict::Unstable,
            c if c < ONE_CALIBRE + allowance(mach) => Verdict::Marginal,
            c if c <= MANY_CALIBRES => Verdict::Stable,
            _ => Verdict::Overstable,
        }
    }
}
