//! Sweeps over the angle of attack.

use super::panels::Panels;
use super::solution::{Solved, attempt, describe};
use super::{Conditions, Foil, Point, Polar, Solution, inviscid};
use rayon::prelude::*;

/// Smallest step towards an angle that failed directly.
const MIN_STEP: f64 = 0.1;
/// Failures in a row, and degrees since the last solution, after which a branch counts as stalled
/// for good. Bubbles that open and close at the trailing edge can leave a gap of two degrees far below stall.
const GIVE_UP: (usize, f64) = (4, 4.0);
/// So near to the first solution, in degrees, no section stalls: lift that drops there by more than
/// `DROP` while the angle moves away belongs to a second, false solution.
const ATTACHED: f64 = 5.0;
const DROP: f64 = 0.1;
/// Angles tried for a first solution.
const SEEDS: usize = 8;

/// Walks `alphas` (ordered away from `seed`), each from the solution before it.
fn branch(panels: &Panels, c: &Conditions, alphas: &[f64], seed: Solved) -> Vec<Point> {
    let mut out = Vec::new();
    let first = seed.point.alpha;
    let mut solved = seed.point;
    let mut last = Some((first, seed));
    let mut failed = 0;
    for &a in alphas {
        let real = |p: &Point| (a - first).abs() > ATTACHED || (p.cl - solved.cl) * (a - first).signum() > -DROP;
        let mut next = attempt(panels, a, c, last.as_ref().map(|l| &l.1)).map(|r| r.1).filter(|s| real(&s.point));
        if next.is_none()
            && let Some((from, _)) = last
            && (a - from).abs() < 5.0
        {
            // Creep up on it.
            let mut at = from;
            let mut step = 0.5 * (a - from);
            while step.abs() >= MIN_STEP {
                let to = if (a - at).abs() <= step.abs() * 1.001 { a } else { at + step };
                match attempt(panels, to, c, last.as_ref().map(|l| &l.1)).filter(|r| real(&r.1.point)) {
                    Some((_, s)) if to == a => {
                        next = Some(s);
                        break;
                    }
                    Some((_, s)) => {
                        at = to;
                        last = Some((to, s));
                    }
                    None => step *= 0.5,
                }
            }
        }
        if let Some(s) = next {
            out.push(s.point);
            solved = s.point;
            last = Some((a, s));
            failed = 0;
        } else {
            failed += 1;
            if failed >= GIVE_UP.0 && (a - solved.alpha).abs() >= GIVE_UP.1 {
                break;
            }
        }
    }
    out
}

/// Solves all angles (degrees, any order), going outwards from the one nearest zero lift.
/// Angles without a solution are left out.
pub fn polar(foil: &Foil, conditions: &Conditions, alphas: &[f64]) -> Polar {
    let mut a: Vec<f64> = alphas.iter().copied().filter(|a| a.is_finite()).collect();
    a.sort_by(f64::total_cmp);
    a.dedup();
    // Zero lift from two inviscid angles; it only orders the sweep.
    let zero = match (inviscid(foil, 0.0, 0.0), inviscid(foil, 5.0, 0.0)) {
        (Some(p), Some(q)) if q.cl > p.cl => (-5.0 * p.cl / (q.cl - p.cl)).clamp(-10.0, 10.0),
        _ => 0.0,
    };
    let mut out = Polar { conditions: *conditions, points: Vec::new() };
    let Some(panels) = foil.influence() else { return out };
    // The first angle that works, nearest to zero lift first, carries the others.
    let mut order: Vec<usize> = (0..a.len()).collect();
    order.sort_by(|&i, &j| (a[i] - zero).abs().total_cmp(&(a[j] - zero).abs()));
    let Some((start, seed)) = order.into_iter().take(SEEDS).find_map(|i| Some((i, attempt(&panels, a[i], conditions, None)?.1))) else {
        return out;
    };
    let first = seed.point;
    let up = &a[start + 1..];
    let down: Vec<f64> = a[..start].iter().rev().copied().collect();
    let other = seed.clone();
    let (up, mut points) = rayon::join(|| branch(&panels, conditions, up, seed), || branch(&panels, conditions, &down, other));
    points.reverse();
    points.push(first);
    points.extend(up);
    out.points = points;
    out
}

/// Several polars of one section in parallel.
pub fn polars(foil: &Foil, conditions: &[Conditions], alphas: &[f64]) -> Vec<Polar> {
    conditions.par_iter().map(|c| polar(foil, c, alphas)).collect()
}

/// The angle below stall at which the section carries `cl`.
pub fn at_cl(foil: &Foil, cl: f64, c: &Conditions) -> Option<Solution> {
    if !cl.is_finite() {
        return None;
    }
    let panels = foil.influence()?;
    let (p, q) = (inviscid(foil, 0.0, c.mach)?, inviscid(foil, 5.0, c.mach)?);
    let slope = 0.9 * (q.cl - p.cl) / 5.0;
    let mut alpha = ((cl - p.cl) / slope).clamp(-25.0, 25.0);
    let mut last: Option<Solved> = None;
    let mut rate = slope;
    for _ in 0..25 {
        let (problem, s) = match attempt(&panels, alpha, c, last.as_ref()) {
            Some(r) => r,
            None => {
                // Too far out: come back halfway to what worked, or to zero lift.
                let from = last.as_ref().map_or(-p.cl / slope, |l| l.point.alpha);
                if (alpha - from).abs() < 0.02 {
                    return None;
                }
                alpha = 0.5 * (alpha + from);
                continue;
            }
        };
        let miss = cl - s.point.cl;
        if miss.abs() < 1e-5 {
            return Some(describe(&problem, &s));
        }
        if let Some(l) = &last {
            let d = alpha - l.point.alpha;
            if d != 0.0 {
                // Past the maximum the secant turns round; the slope is kept a lifting one.
                rate = ((s.point.cl - l.point.cl) / d).clamp(0.15 * slope, 2.0 * slope);
            }
        }
        last = Some(s);
        alpha += (miss / rate).clamp(-4.0, 4.0);
    }
    None
}

impl Polar {
    /// The text table that XFOIL, XFLR5 and most tools read. Some of them count lines and
    /// columns, so the first line names the program and every number keeps its place.
    pub fn to_text(&self, name: &str) -> String {
        let c = &self.conditions;
        let mut out = format!(
            "Kutta 3D\n\n Calculated polar for: {name}\n\n 1 1 Reynolds number fixed          Mach number fixed\n\n \
             xtrf = {:7.3} (top)     {:8.3} (bottom)\n Mach = {:7.3}     Re = {:9.3} e 6     Ncrit = {:7.3}\n\n",
            c.trip[0], c.trip[1], c.mach, c.re / 1e6, c.ncrit
        );
        out += "   alpha    CL        CD       CDp       CM     Top_Xtr  Bot_Xtr\n";
        out += "  ------ -------- --------- --------- -------- -------- --------\n";
        for p in &self.points {
            out += &format!(
                " {:7.3} {:8.4} {:9.5} {:9.5} {:8.4} {:8.4} {:8.4}\n",
                p.alpha, p.cl, p.cd, p.cdp, p.cm, p.xtr[0], p.xtr[1]
            );
        }
        out
    }

    /// Reads such a table. The columns are found by their names, so extra ones do no harm.
    pub fn from_text(text: &str) -> Result<Polar, String> {
        let mut out = Polar::default();
        let mut columns: Vec<String> = Vec::new();
        let after = |line: &str, key: &str| -> Option<f64> {
            let rest = line[line.find(key)? + key.len()..].trim_start().strip_prefix('=')?;
            // "0.200 e 6" is one number with spaces in it.
            let mut words = rest.split_whitespace();
            let v: f64 = words.next()?.parse().ok()?;
            match (words.next(), words.next()) {
                (Some("e"), Some(p)) => Some(v * 10f64.powi(p.parse().ok()?)),
                _ => Some(v),
            }
        };
        for line in text.lines() {
            if columns.is_empty() {
                if let Some(v) = after(line, "Mach") {
                    out.conditions.mach = v;
                }
                if let Some(v) = after(line, "Re") {
                    out.conditions.re = v;
                }
                if let Some(v) = after(line, "Ncrit") {
                    out.conditions.ncrit = v;
                }
                if let Some(v) = after(line, "xtrf") {
                    out.conditions.trip[0] = v;
                    if let Some(b) = line.split(')').nth(1).and_then(|r| r.split_whitespace().next()?.parse().ok()) {
                        out.conditions.trip[1] = b;
                    }
                }
                let words: Vec<String> = line.split([',', ' ', '\t']).filter(|w| !w.is_empty()).map(str::to_lowercase).collect();
                if words.iter().any(|w| w == "alpha") && words.iter().any(|w| w == "cl") {
                    columns = words;
                }
                continue;
            }
            let values: Option<Vec<f64>> = line.split([',', ' ', '\t']).filter(|w| !w.is_empty()).map(|w| w.trim().parse().ok()).collect();
            let Some(values) = values.filter(|v| v.len() >= 3 && v.iter().all(|x| x.is_finite())) else { continue };
            let get = |names: &[&str]| columns.iter().position(|c| names.contains(&c.as_str())).and_then(|i| values.get(i).copied());
            let (Some(alpha), Some(cl), Some(cd)) = (get(&["alpha"]), get(&["cl"]), get(&["cd"])) else {
                return Err("The table has no alpha, CL and CD columns.".into());
            };
            out.points.push(Point {
                alpha,
                cl,
                cd,
                cdp: get(&["cdp"]).unwrap_or(0.0),
                cm: get(&["cm"]).unwrap_or(0.0),
                xtr: [get(&["top_xtr", "xtr_top"]).unwrap_or(1.0), get(&["bot_xtr", "xtr_bot"]).unwrap_or(1.0)],
                cp_min: get(&["cpmin", "cp_min"]).unwrap_or(0.0),
            });
        }
        if columns.is_empty() {
            return Err("No line with the column names alpha and CL was found.".into());
        }
        out.points.sort_by(|a, b| a.alpha.total_cmp(&b.alpha));
        Ok(out)
    }
}
