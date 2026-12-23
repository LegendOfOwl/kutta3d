//! Sections: geometry, inviscid panels, boundary layers, polars.
//!
//! The viscous solution follows Drela's published theory: a stream function panel method with
//! sources for the displacement of the layers, two-equation integral layers with a lag of the
//! turbulent shear stress, e^N transition, all in one Newton system.

// `!(x > 0.0)` is meant: it also catches values that are not numbers.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

mod closure;
mod coupled;
mod dual;
mod geometry;
mod layer;
mod linear;
mod panels;
mod polar;
mod solution;
mod spline;

pub use geometry::{Facts, Foil, PANELS};
pub use polar::{at_cl, polar, polars};
pub use solution::{Inviscid, Side, Solution, WakeLine, inviscid, solve};

use serde::{Deserialize, Serialize};

/// Flow conditions of a section, on its chord.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Conditions {
    pub re: f64,
    pub mach: f64,
    /// Amplification exponent at transition: 9 in a quiet tunnel, 4-5 in a noisy one.
    pub ncrit: f64,
    /// Forced transition on the upper and lower side, x/c; 1 = free.
    pub trip: [f64; 2],
}

impl Default for Conditions {
    fn default() -> Self {
        Conditions { re: 1e6, mach: 0.0, ncrit: 9.0, trip: [1.0; 2] }
    }
}

/// One solved angle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Point {
    /// Degrees.
    pub alpha: f64,
    pub cl: f64,
    pub cd: f64,
    /// Pressure part of `cd`; the rest is friction.
    pub cdp: f64,
    /// About the quarter chord, nose up positive.
    pub cm: f64,
    /// Transition, x/c, upper and lower.
    pub xtr: [f64; 2],
    /// Lowest pressure coefficient.
    pub cp_min: f64,
}

/// Points sorted by angle; angles that did not converge are missing.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Polar {
    pub conditions: Conditions,
    pub points: Vec<Point>,
}
