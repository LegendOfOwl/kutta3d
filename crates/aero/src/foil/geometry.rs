//! Section outlines: reading, panelling, measures and edits.

use super::panels::Panels;
use super::spline::Curve;
use std::sync::{Arc, OnceLock};

/// Panels of a new section. More resolve short bubbles at high Reynolds numbers better, at a
/// cost growing with the third power.
pub const PANELS: usize = 160;
/// Below this gap (chords) the trailing edge counts as sharp.
const SHARP: f64 = 1e-4;

/// A section of unit chord. Panel corners run from the trailing edge over the top to the nose
/// and back along the bottom.
#[derive(Clone, Debug)]
pub struct Foil {
    nodes: Vec<[f64; 2]>,
    /// The outline the panels were cut from; edits start here, so they do not add up errors.
    outline: Vec<[f64; 2]>,
    facts: Facts,
    /// Influence matrices, made on first use and shared by copies.
    pub(super) panels: OnceLock<Option<Arc<Panels>>>,
}

/// Measures of a section, in chords.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Facts {
    pub thickness: f64,
    pub thickness_x: f64,
    /// Signed height of the mean line above the chord line where it is largest.
    pub camber: f64,
    pub camber_x: f64,
    pub nose_radius: f64,
    pub te_gap: f64,
    pub area: f64,
}

type P = [f64; 2];

fn dist(a: P, b: P) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn signed_area(p: &[P]) -> f64 {
    0.5 * (0..p.len()).map(|i| {
        let (a, b) = (p[i], p[(i + 1) % p.len()]);
        a[0] * b[1] - b[0] * a[1]
    }).sum::<f64>()
}

fn turn(a: P, b: P, c: P) -> f64 {
    let (u, v) = ([b[0] - a[0], b[1] - a[1]], [c[0] - b[0], c[1] - b[1]]);
    (u[0] * v[1] - u[1] * v[0]).atan2(u[0] * v[0] + u[1] * v[1])
}

/// Points where the outline has a real kink, as behind a flap hinge, and not just coarse
/// sampling of a tight curve.
fn corners(p: &[P]) -> Vec<usize> {
    let n = p.len();
    let t: Vec<f64> = (0..n).map(|i| if i == 0 || i + 1 == n { 0.0 } else { turn(p[i - 1], p[i], p[i + 1]).abs() }).collect();
    (2..n.saturating_sub(2)).filter(|&i| t[i] > 0.05 + 4.0 * t[i - 1].max(t[i + 1])).collect()
}

impl Foil {
    /// From any closed outline that starts at the trailing edge, in either direction. It is
    /// moved and scaled to a nose at the origin and unit chord, but not turned: angles of
    /// attack stay relative to the x axis of the given points.
    pub fn new(outline: &[[f64; 2]]) -> Result<Foil, String> {
        Foil::placed(outline).map(|p| p.0)
    }

    /// Like `new`, with the nose and the chord of the given points, to bring an edited section
    /// back to where it came from.
    pub fn placed(outline: &[[f64; 2]]) -> Result<(Foil, [f64; 2], f64), String> {
        let mut p = clean(outline)?;
        // Outlines that start elsewhere are turned until the rearmost point comes first.
        let right = p.iter().map(|q| q[0]).fold(f64::MIN, f64::max);
        let left = p.iter().map(|q| q[0]).fold(f64::MAX, f64::min);
        let size = right - left;
        if !(size > 0.0) {
            return Err("The outline has no length along x.".into());
        }
        if p[0][0].min(p[p.len() - 1][0]) < right - 0.05 * size {
            if dist(p[0], p[p.len() - 1]) < 1e-9 * size {
                p.pop();
            }
            let first = (0..p.len()).max_by(|&a, &b| p[a][0].total_cmp(&p[b][0])).unwrap_or(0);
            p.rotate_left(first);
            p.push(p[0]);
        }
        let te = mid(p[0], p[p.len() - 1]);
        let curve = Curve::new(&p, &corners(&p));
        let nose = curve.at(nose(&curve, te));
        let chord = dist(te, nose);
        if !(chord > 1e-9) {
            return Err("The outline has no chord.".into());
        }
        p.iter_mut().for_each(|q| *q = [(q[0] - nose[0]) / chord, (q[1] - nose[1]) / chord]);
        Ok((Foil::build(p, PANELS)?, nose, chord))
    }

    /// Takes the given points as panel corners, without moving them: 60 to 400 points in chord
    /// units, for comparisons with other programs on the same panels.
    pub fn on_points(outline: &[[f64; 2]]) -> Result<Foil, String> {
        let nodes = clean(outline)?;
        if !(60..=400).contains(&nodes.len()) {
            return Err("Panels from given points need 60 to 400 of them.".into());
        }
        let mut foil = Foil::build(nodes.clone(), nodes.len())?;
        foil.nodes = nodes;
        Ok(foil)
    }

    /// NACA four and five digit sections (`"2412"`, `"23012"`, reflexed `"23112"`), with the
    /// blunt trailing edge of the original definition.
    #[allow(clippy::approx_constant)] // 0.3180 is from the NACA report, not 1 / pi
    pub fn naca(code: &str) -> Result<Foil, String> {
        let code = code.trim();
        let bad = || format!("\"{code}\" is not a NACA four or five digit code.");
        let digits: Vec<f64> = code.chars().map(|c| c.to_digit(10).map(f64::from)).collect::<Option<_>>().ok_or_else(bad)?;
        let t = digits.iter().rev().take(2).zip([0.01, 0.1]).map(|(d, f)| d * f).sum::<f64>();
        // Mean line height and slope at x.
        let mean: Box<dyn Fn(f64) -> (f64, f64)> = match digits[..] {
            [m, p, _, _] => {
                let (m, p) = (m / 100.0, p / 10.0);
                if m > 0.0 && p == 0.0 {
                    return Err(bad());
                }
                Box::new(move |x| {
                    if m == 0.0 {
                        (0.0, 0.0)
                    } else if x < p {
                        (m / (p * p) * (2.0 * p * x - x * x), 2.0 * m / (p * p) * (p - x))
                    } else {
                        let q = (1.0 - p) * (1.0 - p);
                        (m / q * (1.0 - 2.0 * p + 2.0 * p * x - x * x), 2.0 * m / q * (p - x))
                    }
                })
            }
            [l, p, q, _, _] => {
                // NACA reports 537 and 610: r, k1 and k2/k1 for a design lift of 0.3.
                let (r, k1, k21): (f64, f64, f64) = match (p as u32, q as u32) {
                    (1, 0) => (0.0580, 361.4, 0.0),
                    (2, 0) => (0.1260, 51.64, 0.0),
                    (3, 0) => (0.2025, 15.957, 0.0),
                    (4, 0) => (0.2900, 6.643, 0.0),
                    (5, 0) => (0.3910, 3.230, 0.0),
                    (2, 1) => (0.1300, 51.990, 0.000764),
                    (3, 1) => (0.2170, 15.793, 0.00677),
                    (4, 1) => (0.3180, 6.520, 0.0303),
                    (5, 1) => (0.4410, 3.191, 0.1355),
                    _ => return Err(bad()),
                };
                let k = k1 * l / 2.0 / 6.0;
                Box::new(move |x: f64| {
                    let c = k21 * (1.0 - r).powi(3) + r.powi(3);
                    if x < r {
                        let d = x - r;
                        (k * (d.powi(3) - x * k21 * (1.0 - r).powi(3) - x * r.powi(3) + r.powi(3)), k * (3.0 * d * d - c))
                    } else if k21 == 0.0 {
                        (k * r.powi(3) * (1.0 - x), -k * r.powi(3))
                    } else {
                        let d = x - r;
                        (k * (k21 * d.powi(3) - x * k21 * (1.0 - r).powi(3) - x * r.powi(3) + r.powi(3)), k * (3.0 * k21 * d * d - c))
                    }
                })
            }
            _ => return Err(bad()),
        };
        if t < 0.01 {
            return Err(format!("NACA {code} has no thickness."));
        }
        let n = 100;
        let side = |i: usize, sign: f64| {
            // Quadratic bunching at the nose, mild at the tail.
            let f = i as f64 / n as f64;
            let x = 1.0 - (f * std::f64::consts::FRAC_PI_2).cos();
            let yt = 5.0 * t * (0.2969 * x.sqrt() - x * (0.1260 + x * (0.3516 - x * (0.2843 - x * 0.1015))));
            let (y, slope) = mean(x);
            let (sin, cos) = slope.atan().sin_cos();
            [x - sign * yt * sin, y + sign * yt * cos]
        };
        let mut p: Vec<P> = (0..=n).rev().map(|i| side(i, 1.0)).collect();
        p.extend((1..=n).map(|i| side(i, -1.0)));
        Foil::build(p, PANELS)
    }

    /// Panels an outline that is already in chord units.
    fn build(outline: Vec<P>, panels: usize) -> Result<Foil, String> {
        let outline = clean(&outline)?;
        if signed_area(&outline) < 1e-4 {
            return Err("The outline encloses no area, or crosses itself.".into());
        }
        let nodes = panel(&outline, panels);
        let facts = measure(&outline, &nodes);
        if !nodes.iter().flatten().all(|v| v.is_finite()) || !(facts.thickness > 1e-3) {
            return Err("The outline is too thin or damaged.".into());
        }
        Ok(Foil { nodes, outline, facts, panels: OnceLock::new() })
    }

    /// The same section with another number of panels, 60 to 400.
    pub fn with_panels(&self, panels: usize) -> Result<Foil, String> {
        Foil::build(self.outline.clone(), panels)
    }

    /// Panel corners, trailing edge over the top to the nose and back.
    pub fn nodes(&self) -> &[[f64; 2]] {
        &self.nodes
    }

    /// The outline the panels were cut from, in the same order. Finer than `nodes` where an edit
    /// needs it, as around a hinge.
    pub fn outline(&self) -> &[[f64; 2]] {
        &self.outline
    }

    pub fn facts(&self) -> Facts {
        self.facts
    }

    pub(super) fn is_sharp(&self) -> bool {
        self.facts.te_gap < SHARP
    }

    /// Turns everything behind the hinge, trailing edge down for positive angles. The hinge
    /// sits at `x`, `y_fraction` of the local thickness above the lower side. Chord and
    /// reference point stay those of the plain section.
    pub fn with_flap(&self, x: f64, y_fraction: f64, degrees: f64) -> Result<Foil, String> {
        if !(x > 0.05 && x < 0.98 && y_fraction.is_finite() && degrees.is_finite() && degrees.abs() <= 60.0) {
            return Err("A flap needs its hinge between 5 % and 98 % of the chord and at most 60 degrees.".into());
        }
        if degrees == 0.0 {
            return Ok(self.clone());
        }
        let sides = Sides::new(&self.outline);
        let (top, bottom) = (sides.y(0, x), sides.y(1, x));
        let hinge = [x, bottom + y_fraction.clamp(0.0, 1.0) * (top - bottom)];
        let (sin, cos) = (-degrees.to_radians()).sin_cos();
        let swing = |p: P| {
            let d = [p[0] - hinge[0], p[1] - hinge[1]];
            [hinge[0] + cos * d[0] - sin * d[1], hinge[1] + sin * d[0] + cos * d[1]]
        };
        // Each side from nose to tail: the fixed part, the joint, the turned part.
        let joined = [0, 1].map(|k| -> Result<Vec<P>, String> {
            let cut = [x, sides.y(k, x)];
            let radius = dist(cut, hinge);
            let opens = (k == 0) == (degrees > 0.0);
            let hidden = if opens || radius < 1e-4 { 0.0 } else { radius * (1.5 * degrees.abs().to_radians().tan() + 0.3) + 0.005 };
            let pts = sides.points(k);
            // Where the joint closes, both parts run on into each other and end at the
            // crossing, which lies off the hinge by its slope and the turn.
            let part = |keep: &dyn Fn(f64) -> bool, end: f64| -> (Vec<P>, P) {
                (pts.iter().copied().filter(|p| keep(p[0])).collect(), [end, sides.y(k, end)])
            };
            let (from, to) = ((x - hidden).max(0.02), (x + hidden).min(0.99));
            let (mut fore, end) = part(&|v| v < to - 1e-4, to);
            fore.push(end);
            let (rest, start) = part(&|v| v > from + 1e-4, from);
            let mut aft = vec![swing(start)];
            aft.extend(rest.into_iter().map(swing));
            if radius < 1e-4 {
                aft.remove(0);
            } else if opens {
                // The gap closes with the arc the hinge would show.
                let steps = (degrees.abs() / 5.0).ceil().max(2.0) as usize;
                let from = (cut[1] - hinge[1]).atan2(cut[0] - hinge[0]);
                for i in 1..steps {
                    let a = from - degrees.to_radians() * i as f64 / steps as f64;
                    fore.push([hinge[0] + radius * a.cos(), hinge[1] + radius * a.sin()]);
                }
            } else {
                let (i, j, p) = crossing(&fore, &aft).ok_or("The flap folds over the section.")?;
                fore.truncate(i + 1);
                fore.push(p);
                aft.drain(..=j);
            }
            fore.extend(aft);
            Ok(fore)
        });
        let [top, bottom] = joined;
        let (top, bottom): (Vec<P>, Vec<P>) = (top?, bottom?);
        let mut p: Vec<P> = top.into_iter().rev().collect();
        p.extend(bottom.into_iter().skip(1));
        Foil::build(p, self.nodes.len())
    }

    /// Multiplies thickness and camber.
    pub fn scaled(&self, thickness: f64, camber: f64) -> Result<Foil, String> {
        if !(thickness > 0.0 && thickness.is_finite() && camber.is_finite()) {
            return Err("Thickness and camber factors must be finite, thickness above zero.".into());
        }
        self.reshaped(|_, t, c| (t * thickness, c * camber))
    }

    /// Opens or closes the trailing edge to `gap`. `blend` is how far forward the change
    /// reaches: near 0 only the edge moves, 1 spreads it over the whole chord.
    pub fn with_te_gap(&self, gap: f64, blend: f64) -> Result<Foil, String> {
        if !((0.0..0.2).contains(&gap) && blend.is_finite()) {
            return Err("The trailing edge gap must be 0 to 0.2 chords.".into());
        }
        let blend = blend.clamp(0.01, 1.0);
        let more = gap - self.facts.te_gap;
        self.reshaped(|x, t, c| (t + more * x * (-(1.0 - x) * (1.0 / blend - 1.0)).max(-30.0).exp(), c))
    }

    /// Between this section (0) and another (1).
    pub fn blended(&self, other: &Foil, fraction: f64) -> Result<Foil, String> {
        if !fraction.is_finite() {
            return Err("The blend fraction is not a number.".into());
        }
        let f = fraction.clamp(0.0, 1.0);
        let o = Sides::new(&other.outline);
        self.reshaped(|x, t, c| {
            let (a, b) = o.pair(x);
            (t + f * (a - b - t), c + f * (0.5 * (a + b) - c))
        })
    }

    /// Rebuilds the outline from thickness and mean line over x, which runs from the foremost
    /// point (0) to the trailing edge (1).
    fn reshaped(&self, f: impl Fn(f64, f64, f64) -> (f64, f64)) -> Result<Foil, String> {
        let sides = Sides::new(&self.outline);
        let n = 120;
        let (mut top, mut bottom) = (Vec::new(), Vec::new());
        for i in 0..=n {
            let x = 1.0 - (i as f64 / n as f64 * std::f64::consts::FRAC_PI_2).cos();
            let (a, b) = sides.pair(x);
            let (t, c) = f(x, a - b, 0.5 * (a + b));
            let x = sides.x(x);
            // Both sides meet at the nose.
            let t = if i == 0 { 0.0 } else { t };
            top.push([x, c + 0.5 * t]);
            bottom.push([x, c - 0.5 * t]);
        }
        let mut p: Vec<P> = top.into_iter().rev().collect();
        p.extend(bottom.into_iter().skip(1));
        Foil::build(p, self.nodes.len())
    }
}

/// Drops repeated points, brings the direction to top first, rejects nonsense.
fn clean(p: &[P]) -> Result<Vec<P>, String> {
    if p.iter().flatten().any(|v| !v.is_finite() || v.abs() > 1e6) {
        return Err("The outline contains points that are not numbers.".into());
    }
    let size = p.iter().map(|q| dist(*q, p[0])).fold(0.0, f64::max);
    let mut out: Vec<P> = Vec::with_capacity(p.len());
    for &q in p {
        if out.last().is_none_or(|&l| dist(l, q) > 1e-6 * size) {
            out.push(q);
        }
    }
    if out.len() < 8 {
        return Err("An outline needs at least eight different points.".into());
    }
    if signed_area(&out) < 0.0 {
        out.reverse();
    }
    Ok(out)
}

fn mid(a: P, b: P) -> P {
    [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])]
}

/// Parameter of the point farthest from the trailing edge.
fn nose(c: &Curve, te: P) -> f64 {
    let n = c.s.len();
    let far = (0..n).max_by(|&a, &b| dist(c.at(c.s[a]), te).total_cmp(&dist(c.at(c.s[b]), te))).unwrap_or(n / 2).clamp(1, n - 2);
    c.root(c.s[far - 1], c.s[far + 1], |p, d| (p[0] - te[0]) * d[0] + (p[1] - te[1]) * d[1])
}

/// Upper and lower side as heights over x, parted at the foremost point.
struct Sides {
    curve: Curve,
    front: f64,
}

impl Sides {
    fn new(outline: &[P]) -> Sides {
        let curve = Curve::new(outline, &corners(outline));
        let n = outline.len();
        let i = (0..n).min_by(|&a, &b| outline[a][0].total_cmp(&outline[b][0])).unwrap_or(n / 2).clamp(1, n - 2);
        let front = curve.root(curve.s[i - 1], curve.s[i + 1], |_, d| d[0]);
        Sides { curve, front }
    }

    /// Position at a share of the way from the foremost point to the trailing edge.
    fn x(&self, share: f64) -> f64 {
        let (a, b, c) = (self.curve.at(self.front)[0], self.curve.at(0.0)[0], self.curve.at(self.curve.length())[0]);
        a + share * (0.5 * (b + c) - a)
    }

    /// Heights of both sides there.
    fn pair(&self, share: f64) -> (f64, f64) {
        let x = self.x(share);
        (self.y(0, x), self.y(1, x))
    }

    /// Height of the upper (0) or lower (1) side at `x`.
    fn y(&self, side: usize, x: f64) -> f64 {
        let end = if side == 0 { 0.0 } else { self.curve.length() };
        let (a, b) = (self.curve.at(self.front), self.curve.at(end));
        if x <= a[0] {
            return a[1];
        }
        if x >= b[0] {
            return b[1];
        }
        self.curve.at(self.curve.root(self.front, end, |p, _| p[0] - x))[1]
    }

    /// Outline points of a side, nose to tail.
    fn points(&self, side: usize) -> Vec<P> {
        let c = &self.curve;
        let mut out = vec![c.at(self.front)];
        if side == 0 {
            out.extend(c.s.iter().rev().filter(|&&s| s < self.front - 1e-7).map(|&s| c.at(s)));
        } else {
            out.extend(c.s.iter().filter(|&&s| s > self.front + 1e-7).map(|&s| c.at(s)));
        }
        out
    }
}

/// First crossing of two open polylines: span indices and the point.
fn crossing(a: &[P], b: &[P]) -> Option<(usize, usize, P)> {
    for i in (0..a.len() - 1).rev() {
        for j in 0..b.len() - 1 {
            let (p, q) = (a[i], b[j]);
            let (r, s) = ([a[i + 1][0] - p[0], a[i + 1][1] - p[1]], [b[j + 1][0] - q[0], b[j + 1][1] - q[1]]);
            let det = r[0] * s[1] - r[1] * s[0];
            if det.abs() < 1e-16 {
                continue;
            }
            let d = [q[0] - p[0], q[1] - p[1]];
            let (t, u) = ((d[0] * s[1] - d[1] * s[0]) / det, (d[0] * r[1] - d[1] * r[0]) / det);
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                return Some((i, j, [p[0] + t * r[0], p[1] + t * r[1]]));
            }
        }
    }
    None
}

/// Panel corners with a density that follows curvature and rises towards the trailing edge.
fn panel(outline: &[P], panels: usize) -> Vec<P> {
    let panels = panels.clamp(60, 400);
    let kinks = corners(outline);
    let curve = Curve::new(outline, &kinks);
    let len = curve.length();
    // Sampling fine enough for the nose; positions between samples are linear.
    let n = 2000;
    let h = len / n as f64;
    let raw: Vec<f64> = (0..=n).map(|i| {
        let s = i as f64 * h;
        let edge = s.min(len - s);
        // Curvature is capped, so a single bad point cannot draw in all panels.
        1.0 + 0.2 * curve.curvature(s).abs().min(400.0) + 3.0 * (-edge / 0.04).exp()
    }).collect();
    let density = smooth(&raw, 0.008 / h);
    let mut total = vec![0.0; n + 1];
    for i in 0..n {
        total[i + 1] = total[i] + 0.5 * (density[i] + density[i + 1]);
    }
    let place = |f: f64| {
        let t = f * total[n];
        let i = total.partition_point(|&v| v <= t).clamp(1, n) - 1;
        (i as f64 + (t - total[i]) / (total[i + 1] - total[i])) * h
    };
    let mut s: Vec<f64> = (0..panels).map(|i| place(i as f64 / (panels - 1) as f64)).collect();
    s[0] = 0.0;
    s[panels - 1] = len;
    // Kinks must stay corners of the panelling.
    for &k in &kinks {
        let at = curve.s[k];
        let i = s.partition_point(|&v| v < at).clamp(2, panels - 2);
        let i = if at - s[i - 1] < s[i] - at { i - 1 } else { i };
        s[i] = at;
    }
    let mut out: Vec<P> = s.iter().map(|&s| curve.at(s)).collect();
    if dist(out[0], out[panels - 1]) < SHARP {
        let m = mid(out[0], out[panels - 1]);
        out[0] = m;
        out[panels - 1] = m;
    }
    out
}

/// Implicit diffusion over `reach` samples, zero slope at the ends.
fn smooth(v: &[f64], reach: f64) -> Vec<f64> {
    let n = v.len();
    let k = reach * reach;
    let (mut up, mut out) = (vec![0.0; n], vec![0.0; n]);
    for i in 0..n {
        let low = if i == 0 { 0.0 } else { k };
        let high = if i + 1 == n { 0.0 } else { k };
        let (pu, po) = if i == 0 { (0.0, 0.0) } else { (up[i - 1], out[i - 1]) };
        let d = 1.0 + low + high - low * pu;
        up[i] = high / d;
        out[i] = (v[i] + low * po) / d;
    }
    for i in (0..n - 1).rev() {
        out[i] += up[i] * out[i + 1];
    }
    out
}

fn measure(outline: &[P], nodes: &[P]) -> Facts {
    let sides = Sides::new(outline);
    let gap = dist(nodes[0], nodes[nodes.len() - 1]);
    let mut f = Facts { te_gap: gap, area: signed_area(outline), ..Default::default() };
    let te = mid(nodes[0], nodes[nodes.len() - 1]);
    let front = sides.curve.at(sides.front);
    let n = 400;
    for i in 1..n {
        let x = front[0] + (te[0] - front[0]) * i as f64 / n as f64;
        let (a, b) = (sides.y(0, x), sides.y(1, x));
        if a - b > f.thickness {
            (f.thickness, f.thickness_x) = (a - b, x);
        }
        let chord = front[1] + (te[1] - front[1]) * i as f64 / n as f64;
        let c = 0.5 * (a + b) - chord;
        if c.abs() > f.camber.abs() + 1e-9 {
            (f.camber, f.camber_x) = (c, x);
        }
    }
    // A mean over a small arc, so that rounded coordinates do not decide it.
    let c = &sides.curve;
    let at = nose(c, te);
    let k = (-4..=4).map(|i| c.curvature((at + i as f64 * 0.0005).clamp(0.0, c.length())).abs()).sum::<f64>() / 9.0;
    f.nose_radius = 1.0 / k.max(1e-3);
    f
}
