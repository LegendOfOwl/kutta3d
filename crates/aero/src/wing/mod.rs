//! Wings and airplanes: lifting line, vortex lattice, stability.
//!
//! Axes: x downstream, y up, z along the span (starboard = +z). The labels are those of the
//! viewer; every sign below is defined physically (nose up, starboard wing down, nose to
//! starboard), so nothing depends on the handedness of the frame.

use crate::foil::Point;

mod flight;
mod lifting;
mod linalg;
mod model;
mod stability;
mod vlm;

pub use flight::*;
pub use lifting::*;
pub use linalg::{Complex, eigenvalues};
pub use model::*;
pub use stability::*;
pub use vlm::*;

/// Section data for a wing method. `eta` is the position between the root (0) and tip (1)
/// section, `re` the local Reynolds number, `alpha` in degrees. None where nothing is known.
pub trait Sections: Sync {
    fn at(&self, eta: f64, re: f64, alpha: f64) -> Option<Point>;
}

/// The section point that carries a given lift coefficient, on the rising branch of the
/// curve. The flag is set when `cl` lies beyond what the sections are known to carry.
pub(crate) fn at_cl(s: &dyn Sections, eta: f64, re: f64, cl: f64) -> Option<(Point, bool)> {
    let pts: Vec<Point> = (-40..=50).filter_map(|i| s.at(eta, re, i as f64 * 0.5)).collect();
    let top = (0..pts.len()).max_by(|&a, &b| pts[a].cl.total_cmp(&pts[b].cl))?;
    let low = (0..=top).min_by(|&a, &b| pts[a].cl.total_cmp(&pts[b].cl))?;
    if cl > pts[top].cl {
        return Some((pts[top], true));
    }
    if cl < pts[low].cl {
        return Some((pts[low], true));
    }
    for w in pts[low..=top].windows(2) {
        let (a, b) = (w[0], w[1]);
        if cl >= a.cl.min(b.cl) && cl <= a.cl.max(b.cl) {
            let t = if (b.cl - a.cl).abs() < 1e-12 { 0.0 } else { (cl - a.cl) / (b.cl - a.cl) };
            let l = |x: f64, y: f64| x + (y - x) * t;
            let p = Point {
                alpha: l(a.alpha, b.alpha),
                cl,
                cd: l(a.cd, b.cd),
                cdp: l(a.cdp, b.cdp),
                cm: l(a.cm, b.cm),
                xtr: [l(a.xtr[0], b.xtr[0]), l(a.xtr[1], b.xtr[1])],
                cp_min: l(a.cp_min, b.cp_min),
            };
            return Some((p, false));
        }
    }
    Some((pts[top], false))
}
