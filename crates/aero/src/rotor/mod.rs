//! Propellers and helicopter rotors: blade elements with momentum theory.
//!
//! * `section`: section coefficients at every angle, from polars of `foil`.
//! * `blade`: the description of a rotor and simple generators.
//! * `axial`: propeller, climb, hover, descent, windmill.
//! * `forward`: a rotor in edgewise flow with flapping blades, and its trim.
//! * `helicopter`: power over speed, hover margin, ceiling.
//!
//! Sources: Glauert, Airplane Propellers (Durand vol. IV, 1935); Leishman, Principles of
//! Helicopter Aerodynamics; Johnson, Helicopter Theory. Others are named where they are used.
//!
//! SI units; angles in degrees in the interface, radians inside. Thrust is positive along the
//! axis against a climb. Seen from above the blades turn counter-clockwise; azimuth 0 is over
//! the tail and 90 degrees the advancing side.

// `!(x > 0.0)` is meant: it also catches values that are not numbers.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

mod axial;
mod blade;
mod forward;
mod helicopter;
mod section;

pub use axial::*;
pub use blade::*;
pub use forward::*;
pub use helicopter::*;
pub use section::*;

use serde::{Deserialize, Serialize};

/// The air a rotor works in.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Air {
    pub rho: f64,
    /// Kinematic viscosity.
    pub nu: f64,
    pub sound: f64,
}

impl Default for Air {
    fn default() -> Self {
        Air::standard(0.0)
    }
}

impl Air {
    /// The standard atmosphere (ISO 2533) up to 11 km; viscosity by Sutherland's formula.
    pub fn standard(altitude: f64) -> Air {
        let t = 288.15 - 0.0065 * altitude.clamp(-1000.0, 11000.0);
        let rho = 1.225 * (t / 288.15).powf(4.25588);
        let mu = 1.458e-6 * t.powf(1.5) / (t + 110.4);
        Air { rho, nu: mu / rho, sound: (1.4 * 287.053 * t).sqrt() }
    }

    pub(crate) fn check(&self) -> Result<(), String> {
        let ok = [self.rho, self.nu, self.sound].iter().all(|x| x.is_finite() && *x > 0.0);
        if ok { Ok(()) } else { Err("invalid air".into()) }
    }
}
