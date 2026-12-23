//! Nonlinear lifting line (the Multhopp collocation of NACA TN 1269, with section
//! data in place of a lift slope). Straight or mildly swept wings; dihedral is ignored.

use super::linalg::Lu;
use super::{Airplane, Flight, Sections, Surface};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Collocation points across the whole span (odd, so one sits at the root).
const POINTS: usize = 59;

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct LineStation {
    pub z: f64,
    pub chord: f64,
    pub cl: f64,
    /// Degrees, positive for downwash.
    pub alpha_i: f64,
    pub re: f64,
    pub cd: f64,
    pub xtr: [f64; 2],
    /// Lift moment of everything further out, N m.
    pub bending: f64,
    pub beyond_clmax: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct LineResult {
    pub flight: Flight,
    pub cl: f64,
    pub cdi: f64,
    pub cdv: f64,
    pub cd: f64,
    /// About the reference point, nose up.
    pub cm: f64,
    /// Port tip to starboard tip.
    pub stations: Vec<LineStation>,
    pub root_bending: f64,
    /// False past stall when the iteration keeps wandering: treat the numbers as rough.
    pub converged: bool,
    pub iterations: usize,
}

/// (chord, twist, x of the leading edge, eta) at distance `z` from the root.
fn planform(s: &Surface, z: f64) -> (f64, f64, f64, f64) {
    let st = &s.stations;
    let i = st.iter().position(|t| t.le[2] >= z).unwrap_or(st.len() - 1).max(1);
    let (a, b) = (&st[i - 1], &st[i]);
    let d = b.le[2] - a.le[2];
    let t = if d > 1e-12 { ((z - a.le[2]) / d).clamp(0.0, 1.0) } else { 0.0 };
    let l = |x: f64, y: f64| x + (y - x) * t;
    (l(a.chord, b.chord), l(a.twist_deg, b.twist_deg), l(a.le[0], b.le[0]), l(a.eta, b.eta))
}

/// `plane.surfaces[0]`, or the first surface of kind `Main`, alone in the stream.
pub fn lifting_line(plane: &Airplane, sections: &dyn Sections, f: &Flight) -> Result<LineResult, String> {
    plane.check()?;
    f.check()?;
    let wing = plane
        .surfaces
        .iter()
        .find(|s| s.kind == super::Kind::Main)
        .unwrap_or(&plane.surfaces[0]);
    let half = wing.stations.last().unwrap().le[2];
    if !wing.symmetric
        || !(half > 1e-9)
        || wing.stations[0].le[2].abs() > 1e-9
        || wing.stations.windows(2).any(|w| w[1].le[2] < w[0].le[2])
    {
        return Err("the lifting line needs a symmetric wing from z = 0 outward".into());
    }
    let b = 2.0 * half;
    let m = POINTS;
    let theta: Vec<f64> = (1..=m).map(|k| k as f64 * PI / (m + 1) as f64).collect();
    // z = -b/2 cos(theta): port tip to starboard tip.
    let z: Vec<f64> = theta.iter().map(|t| -half * t.cos()).collect();
    let plan: Vec<_> = z.iter().map(|z| planform(wing, z.abs())).collect();
    if plan.iter().any(|p| !(p.0 > 0.0)) {
        return Err("the wing has a part without chord".into());
    }
    // Sine coefficients of the circulation from its values (discrete orthogonality), then
    // the induced angle: gamma = 2 b V sum A_n sin(n theta).
    let series = |gamma: &[f64]| -> Vec<f64> {
        (1..=m)
            .map(|n| {
                let s: f64 = (0..m).map(|k| gamma[k] * (n as f64 * theta[k]).sin()).sum();
                s * 2.0 / ((m + 1) as f64 * 2.0 * b * f.speed)
            })
            .collect()
    };
    let mut d = vec![0.0; m * m];
    for j in 0..m {
        let mut e = vec![0.0; m];
        e[j] = 1.0;
        let a = series(&e);
        for k in 0..m {
            d[k * m + j] = (1..=m).map(|n| n as f64 * a[n - 1] * (n as f64 * theta[k]).sin()).sum::<f64>() / theta[k].sin();
        }
    }
    // Newton-like step with a thin-airfoil slope; the true curve enters through the residual.
    let mut jac = vec![0.0; m * m];
    for k in 0..m {
        for j in 0..m {
            jac[k * m + j] = 0.5 * f.speed * plan[k].0 * 2.0 * PI * d[k * m + j] + f64::from(u8::from(k == j));
        }
    }
    let jac = Lu::new(m, jac)?;

    let induced = |g: &[f64], k: usize| -> f64 { (0..m).map(|j| d[k * m + j] * g[j]).sum() };
    let re: Vec<f64> = plan.iter().map(|p| f.speed * p.0 / f.nu).collect();
    let mut gamma = vec![0.0; m];
    let mut relax: f64 = 1.0;
    let mut previous = f64::INFINITY;
    let mut converged = false;
    let mut iterations = 0;
    while iterations < 600 {
        iterations += 1;
        let mut res = vec![0.0; m];
        for k in 0..m {
            let (c, twist, _, eta) = plan[k];
            let alpha = f.alpha + twist - induced(&gamma, k).to_degrees();
            let p = sections.at(eta, re[k], alpha).ok_or("no section data at a needed angle")?;
            res[k] = 0.5 * f.speed * c * p.cl - gamma[k];
        }
        let worst = res.iter().fold(0.0f64, |a, r| a.max(r.abs()));
        if !worst.is_finite() {
            return Err("section data are not finite".into());
        }
        if worst < 1e-7 * f.speed * plane.reference.chord {
            converged = true;
            break;
        }
        relax = if worst > previous { (relax * 0.6).max(0.02) } else { (relax * 1.05).min(1.0) };
        previous = worst;
        for (g, s) in gamma.iter_mut().zip(jac.solve(&res)) {
            *g += relax * s;
        }
    }

    let a = series(&gamma);
    let r = plane.reference;
    let weight: Vec<f64> = theta.iter().map(|t| half * t.sin() * PI / (m + 1) as f64).collect();
    let mut out = LineResult { flight: *f, converged, iterations, ..Default::default() };
    out.cl = PI * a[0] * b * b / r.area;
    out.cdi = PI * b * b / r.area * (1..=m).map(|n| n as f64 * a[n - 1] * a[n - 1]).sum::<f64>();
    for k in 0..m {
        let (c, twist, x, eta) = plan[k];
        let ai = induced(&gamma, k);
        let alpha = f.alpha + twist - ai.to_degrees();
        let p = sections.at(eta, re[k], alpha).ok_or("no section data at a needed angle")?;
        let cl = 2.0 * gamma[k] / (f.speed * c);
        let beyond = super::at_cl(sections, eta, re[k], cl).is_some_and(|x| x.1)
            || sections.at(eta, re[k], alpha + 0.5).is_some_and(|n| n.cl < p.cl);
        out.cdv += c * p.cd * weight[k] / r.area;
        out.cm += (p.cm * c - cl * (x + 0.25 * c - r.point[0])) * c * weight[k] / (r.area * r.chord);
        out.stations.push(LineStation {
            z: z[k],
            chord: c,
            cl,
            alpha_i: ai.to_degrees(),
            re: re[k],
            cd: p.cd,
            xtr: p.xtr,
            bending: 0.0,
            beyond_clmax: beyond,
        });
    }
    out.cd = out.cdi + out.cdv;
    let lift: Vec<f64> = (0..m).map(|k| f.rho * f.speed * gamma[k] * weight[k]).collect();
    for k in 0..m {
        out.stations[k].bending = (0..m)
            .filter(|&j| {
                // The root station counts the starboard half only.
                if z[k].abs() < 1e-9 { z[j] > 1e-9 } else { z[j] * z[k] > 0.0 && z[j].abs() > z[k].abs() }
            })
            .map(|j| lift[j] * (z[j].abs() - z[k].abs()))
            .sum();
    }
    out.root_bending = (0..m).filter(|&j| z[j] > 0.0).map(|j| lift[j] * z[j]).sum();
    Ok(out)
}
