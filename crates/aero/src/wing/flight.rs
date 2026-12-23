//! XFLR5's analysis types on top of the lattice, and the quantities derived from a solution.

use super::{Airplane, Flight, Lattice, Options, Sections, VlmResult};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

pub const GRAVITY: f64 = 9.80665;

/// Angles in degrees, speeds in m/s, mass in kg.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub enum Analysis {
    /// Type 1.
    FixedSpeed { alphas: Vec<f64> },
    /// Type 2: every angle flies at the speed where lift equals weight.
    FixedLift { mass: f64, alphas: Vec<f64> },
    /// Type 4.
    FixedAlpha { alpha: f64, speeds: Vec<f64> },
    /// Type 5.
    Sideslip { alpha: f64, betas: Vec<f64> },
}

/// Solve a series; `base` supplies everything the analysis does not vary. Points without
/// a solution (no positive lift at fixed lift) are left out.
pub fn polar(
    plane: &Airplane,
    sections: &[&dyn Sections],
    base: &Flight,
    analysis: &Analysis,
    options: &Options,
) -> Result<Vec<VlmResult>, String> {
    let lat = Lattice::new(plane, options)?;
    let flights: Vec<Flight> = match analysis {
        Analysis::FixedSpeed { alphas } | Analysis::FixedLift { alphas, .. } => {
            alphas.iter().map(|&alpha| Flight { alpha, ..*base }).collect()
        }
        Analysis::FixedAlpha { alpha, speeds } => {
            speeds.iter().map(|&speed| Flight { alpha: *alpha, speed, ..*base }).collect()
        }
        Analysis::Sideslip { alpha, betas } => betas.iter().map(|&beta| Flight { alpha: *alpha, beta, ..*base }).collect(),
    };
    for f in &flights {
        f.check()?;
    }
    if let Analysis::FixedLift { mass, .. } = analysis
        && !(*mass > 0.0 && mass.is_finite())
    {
        return Err("mass must be positive".into());
    }
    // A wake along x and no ground: one matrix serves all angles (one per symmetry case).
    let shared = (!options.wake_follows_flow && base.ground.is_none() && !flights.is_empty())
        .then(|| {
            // An asymmetric case needs the full matrix, which also serves the symmetric ones.
            let odd = flights.iter().find(|f| f.beta != 0.0 || f.rates[0] != 0.0 || f.rates[2] != 0.0);
            lat.factorize(odd.unwrap_or(&flights[0]))
        })
        .transpose()?;
    let solved: Vec<Result<Option<VlmResult>, String>> = flights
        .par_iter()
        .map(|f| {
            let own;
            let fac = match &shared {
                Some(s) => s,
                None => {
                    own = lat.factorize(f)?;
                    &own
                }
            };
            let mut f = *f;
            if let Analysis::FixedLift { mass, .. } = analysis {
                let cl = lat.solve_with(fac, &f, &[])?.coef.cl;
                if !(cl > 1e-4) {
                    return Ok(None);
                }
                f.speed = (2.0 * mass * GRAVITY / (f.rho * plane.reference.area * cl)).sqrt();
            }
            lat.solve_with(fac, &f, sections).map(Some)
        })
        .collect();
    solved.into_iter().filter_map(Result::transpose).collect()
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct Derived {
    pub lift_to_drag: f64,
    /// CL^1.5 / CD, the figure for minimum sink.
    pub power_factor: f64,
    /// CL^2 / (pi AR CDi) on the reference span.
    pub efficiency: f64,
    /// Centre of pressure along x; None near zero normal force.
    pub x_cp: Option<f64>,
}

impl VlmResult {
    pub fn derived(&self, plane: &Airplane) -> Derived {
        let c = &self.coef;
        let r = &plane.reference;
        let ar = r.span * r.span / r.area;
        let (s, co) = self.flight.alpha.to_radians().sin_cos();
        let normal = c.cl * co + c.cd * s;
        Derived {
            lift_to_drag: if c.cd.abs() > 1e-12 { c.cl / c.cd } else { 0.0 },
            power_factor: if c.cl > 0.0 && c.cd > 1e-12 { c.cl.powf(1.5) / c.cd } else { 0.0 },
            efficiency: if c.cdi > 1e-12 { c.cl * c.cl / (PI * ar * c.cdi) } else { 0.0 },
            x_cp: (normal.abs() > 1e-3).then(|| r.point[0] - c.cm * r.chord / normal),
        }
    }
}

impl VlmResult {
    /// Where the line of the total force crosses the level of the reference point; None near
    /// zero normal force.
    pub fn center_of_pressure(&self, plane: &Airplane) -> Option<[f64; 3]> {
        let (f, m, r) = (self.force, self.moment, plane.reference);
        let q = 0.5 * self.flight.rho * self.flight.speed * self.flight.speed;
        (f[1].abs() > 1e-3 * q * r.area).then(|| [r.point[0] + m[2] / f[1], r.point[1], r.point[2] - m[0] / f[1]])
    }
}

/// Neutral point (x) and static margin in reference chords, from two angles around the
/// flight condition, inviscid.
pub fn neutral_point(plane: &Airplane, f: &Flight, options: &Options) -> Result<(f64, f64), String> {
    let lat = Lattice::new(plane, options)?;
    let get = |d: f64| -> Result<(f64, f64), String> {
        let f = Flight { alpha: f.alpha + d, ..*f };
        let r = lat.solve_with(&lat.factorize(&f)?, &f, &[])?;
        let (s, c) = f.alpha.to_radians().sin_cos();
        Ok((r.coef.cl * c + r.coef.cdi * s, r.coef.cm))
    };
    let (a, b) = (get(-0.5)?, get(0.5)?);
    let dn = b.0 - a.0;
    if dn.abs() < 1e-9 {
        return Err("no lift slope".into());
    }
    let r = plane.reference;
    let x = r.point[0] - (b.1 - a.1) / dn * r.chord;
    Ok((x, (x - plane.cg()[0]) / r.chord))
}
