//! Potential flow by a stream function method: linear vorticity on the panels, linear sources
//! where the boundary layer displaces the flow, stream function constant along the outline
//! (Drela 1989, sec. 2).
//!
//! Vorticity counts clockwise, so on the outline it equals the surface speed: along the upper
//! side positive towards the trailing edge, along the lower side negative.

use super::geometry::Foil;
use super::linear::{Matrix, axpy, solve};
use std::f64::consts::{PI, TAU};

type P = [f64; 2];

/// Panel from `a` to `b` seen from a field point: along (x) and across (y, left positive).
struct View {
    len: f64,
    dir: P,
    x: f64,
    y: f64,
}

impl View {
    fn new(p: P, a: P, b: P) -> View {
        let d = [b[0] - a[0], b[1] - a[1]];
        let len = d[0].hypot(d[1]);
        let dir = [d[0] / len, d[1] / len];
        let r = [p[0] - a[0], p[1] - a[1]];
        View { len, dir, x: r[0] * dir[0] + r[1] * dir[1], y: r[1] * dir[0] - r[0] * dir[1] }
    }

    /// ln r and squared distances to both ends; coinciding points give 0, where the logarithm
    /// only appears multiplied by the distance.
    fn logs(&self) -> [(f64, f64); 2] {
        [-self.x, self.len - self.x].map(|t| {
            let q = t * t + self.y * self.y;
            (if q > 1e-24 { 0.5 * q.ln() } else { 0.0 }, q)
        })
    }

    fn arc(&self) -> f64 {
        if self.y.abs() < 1e-14 { 0.0 } else { ((self.len - self.x) / self.y).atan() + (self.x / self.y).atan() }
    }

    /// Stream function per unit strength at the start and end, linear between.
    fn vortex(&self) -> P {
        let (t0, t1) = (-self.x, self.len - self.x);
        let [(l0, q0), (l1, q1)] = self.logs();
        let flat = t1 * l1 - t0 * l0 - self.len + self.y * self.arc();
        let first = 0.5 * (q1 * l1 - q0 * l0) - 0.25 * (q1 - q0) + self.x * flat;
        let b = first / self.len;
        [(flat - b) / TAU, b / TAU]
    }

    /// The same for sources. The angle has to be continuous along the outline, whose inside
    /// must not be cut: `turn` is the angle seen from the panel's middle, already unwrapped.
    fn source(&self, turn: f64) -> P {
        let (t0, t1) = (-self.x, self.len - self.x);
        let [(l0, q0), (l1, q1)] = self.logs();
        let y = if self.y.abs() < 1e-14 { 0.0 } else { self.y };
        let near = |a: f64| a + TAU * ((turn - a) / TAU).round();
        let a0 = if q0 > 1e-24 { near(y.atan2(-t0)) } else { turn };
        let a1 = if q1 > 1e-24 { near(y.atan2(-t1)) } else { turn };
        let flat = t1 * a1 - t0 * a0 - y * (l1 - l0);
        let first = 0.5 * (q1 * a1 - q0 * a0) - 0.5 * y * self.len + self.x * flat;
        let b = first / self.len;
        [(flat - b) / TAU, b / TAU]
    }

    /// Velocities of linear vortex and source strengths: [vortex, source][start, end].
    /// `floor` replaces the distance to a coinciding end; it cancels between neighbours.
    fn velocity(&self, floor: f64) -> [[P; 2]; 2] {
        let ln = |t: f64| (t * t + self.y * self.y).max(floor * floor).ln() * 0.5;
        let lg = ln(self.len - self.x) - ln(-self.x);
        let a = self.arc();
        let first_x = self.y * lg + self.x * a;
        let first_y = -(self.len - self.y * a) - self.x * lg;
        let turn = |u: f64, v: f64| [(u * self.dir[0] - v * self.dir[1]) / TAU, (u * self.dir[1] + v * self.dir[0]) / TAU];
        let split = |flat: P, first: P| {
            let b = [first[0] / self.len, first[1] / self.len];
            [turn(flat[0] - b[0], flat[1] - b[1]), turn(b[0], b[1])]
        };
        [split([a, lg], [first_x, -first_y]), split([-lg, a], [first_y, first_x])]
    }
}

/// Source strengths on a chain of panels from the flux through its nodes: each panel middle
/// gets the mean strength, nodes the interpolated one. Calls `put(node, factor)` for the
/// strength at the start, middle and end of panel `j`.
fn strengths(len: &[f64], j: usize, taper_end: bool, mut put: impl FnMut(usize, usize, f64)) {
    let last = len.len() - 1;
    let mut span = |slot: usize, k: usize, f: f64| {
        put(slot, k, -f / len[k]);
        put(slot, k + 1, f / len[k]);
    };
    if j == 0 {
        span(0, 0, 1.0);
    } else {
        let w = len[j] / (len[j - 1] + len[j]);
        span(0, j - 1, w);
        span(0, j, 1.0 - w);
    }
    span(1, j, 1.0);
    if j < last {
        let w = len[j + 1] / (len[j] + len[j + 1]);
        span(2, j, w);
        span(2, j + 1, 1.0 - w);
    } else if !taper_end {
        span(2, j, 1.0);
    }
}

/// What does not depend on the angle of attack.
#[derive(Clone, Debug)]
pub struct Panels {
    pub p: Vec<P>,
    /// Length along the outline.
    pub s: Vec<f64>,
    len: Vec<f64>,
    /// Vorticity per boundary value (stream function, last row unused with a sharp edge).
    inverse: Matrix,
    /// Surface speed (clockwise) at 0 and 90 degrees.
    pub base: [Vec<f64>; 2],
    /// Surface speed per flux through each node, counted along the outline.
    pub response: Matrix,
    /// Trailing edge panel: source and vortex strength per half the speed difference.
    te: Option<P>,
    /// Direction in which the flow leaves the trailing edge.
    leave: P,
}

/// The wake panels at one angle and their coupling.
#[derive(Clone, Debug)]
pub struct Wake {
    pub p: Vec<P>,
    /// Distance from the trailing edge.
    pub s: Vec<f64>,
    /// Inviscid speed along the wake.
    pub speed: Vec<f64>,
    /// Speed at all nodes (outline, then wake) per flux through all of them.
    pub response: Matrix,
}

fn unit(a: P, b: P) -> P {
    let d = [b[0] - a[0], b[1] - a[1]];
    let l = d[0].hypot(d[1]).max(1e-300);
    [d[0] / l, d[1] / l]
}

fn middle(a: P, b: P) -> P {
    [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])]
}

/// Stream function at the outline nodes per flux through the chain `q`. `own` when the chain
/// is the outline itself.
fn source_columns(p: &[P], q: &[P], len: &[f64], own: bool) -> Matrix {
    let mut b = Matrix::zeros(p.len(), q.len());
    for j in 0..q.len() - 1 {
        let m = middle(q[j], q[j + 1]);
        let halves = [(q[j], m), (m, q[j + 1])];
        let mut turns = [0.0f64; 2];
        let mut weights = Vec::with_capacity(12);
        strengths(len, j, !own, |slot, k, f| weights.push((slot, k, f)));
        // Seen from inside, a panel's own ends lie at exactly pi and 0. Every other angle
        // follows from its neighbour's without a jump, walking away from the panel both ways.
        let back = if own { j + 1 } else { 0 };
        for i in (0..back).rev().chain(back..p.len()) {
            let start = if own { i == j || i == j + 1 } else { i == 0 };
            let mut slots = [0.0; 3];
            for (h, &(a, c)) in halves.iter().enumerate() {
                let mut v = View::new(p[i], a, c);
                let turn = if own && start {
                    v.y = 0.0;
                    if i == j { PI } else { 0.0 }
                } else {
                    let raw = v.y.atan2(v.x - 0.5 * v.len);
                    if start { raw } else { raw + TAU * ((turns[h] - raw) / TAU).round() }
                };
                turns[h] = turn;
                let s = v.source(turn);
                slots[h] += s[0];
                slots[h + 1] += s[1];
            }
            let row = b.row_mut(i);
            for &(slot, k, f) in &weights {
                row[k] += f * slots[slot];
            }
        }
    }
    b
}

impl Panels {
    pub fn new(foil: &Foil) -> Option<Panels> {
        let p = foil.nodes().to_vec();
        let n = p.len();
        let len: Vec<f64> = p.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).collect();
        let mut s = vec![0.0; n];
        for i in 1..n {
            s[i] = s[i - 1] + len[i - 1];
        }
        let sharp = foil.is_sharp();
        let (a, b) = (unit(p[1], p[0]), unit(p[n - 2], p[n - 1]));
        let leave = unit([0.0; 2], [a[0] + b[0], a[1] + b[1]]);
        // The base is a free surface: fluid leaves it along the bisector at edge speed.
        let te = (!sharp).then(|| {
            let t = unit(p[n - 1], p[0]);
            [leave[0] * t[1] - leave[1] * t[0], -(leave[0] * t[0] + leave[1] * t[1])]
        });

        // Unknowns: vorticity at the nodes and the stream function of the outline.
        let mut m = Matrix::zeros(n + 1, n + 1);
        for i in 0..n {
            for j in 0..n - 1 {
                let v = View::new(p[i], p[j], p[j + 1]).vortex();
                *m.at(i, j) += v[0];
                *m.at(i, j + 1) += v[1];
            }
            if let Some([source, vortex]) = te {
                let mut v = View::new(p[i], p[n - 1], p[0]);
                let end = i == 0 || i == n - 1;
                if end {
                    v.y = 0.0;
                }
                let raw = if i == 0 { 0.0 } else if i == n - 1 { PI } else { v.y.atan2(v.x - 0.5 * v.len) };
                let raw = if raw < -0.5 * PI { raw + TAU } else { raw };
                let (g, q) = (v.vortex(), v.source(raw));
                let f = 0.5 * (vortex * (g[0] + g[1]) + source * (q[0] + q[1]));
                *m.at(i, 0) += f;
                *m.at(i, n - 1) -= f;
            }
            *m.at(i, n) = -1.0;
        }
        if sharp {
            // Both end nodes coincide; a smooth approach of the mean speed of both sides to
            // the edge takes the place of the second identical equation.
            let row = m.row_mut(n - 1);
            row.fill(0.0);
            for (j, f) in [(0, 1.0), (1, -2.0), (2, 1.0), (n - 3, -1.0), (n - 2, 2.0), (n - 1, -1.0)] {
                row[j] += f;
            }
        }
        // Kutta condition.
        *m.at(n, 0) = 1.0;
        *m.at(n, n - 1) = 1.0;
        let mut id = Matrix::zeros(n + 1, n + 1);
        for i in 0..=n {
            *id.at(i, i) = 1.0;
        }
        if !solve(&mut m, &mut id) {
            return None;
        }
        let mut inverse = Matrix::zeros(n, n);
        for i in 0..n {
            inverse.row_mut(i).copy_from_slice(&id.row(i)[..n]);
        }
        let used = if sharp { n - 1 } else { n };
        let base = [0, 1].map(|k| {
            // Free stream: psi = y at 0 degrees, -x at 90.
            (0..n).map(|i| (0..used).map(|j| inverse.get(i, j) * if k == 0 { -p[j][1] } else { p[j][0] }).sum()).collect()
        });
        let mut b = source_columns(&p, &p, &len, true);
        if sharp {
            b.row_mut(n - 1).fill(0.0);
        }
        b.a.iter_mut().for_each(|v| *v = -*v);
        let response = inverse.mul(&b);
        Some(Panels { p, s, len, inverse, base, response, te, leave })
    }

    /// Thickness of the dead air at the trailing edge and its change per length downstream.
    pub fn base_gap(&self) -> (f64, f64) {
        let n = self.p.len();
        let Some([source, _]) = self.te else { return (0.0, 0.0) };
        let gap = (self.p[0][0] - self.p[n - 1][0]).hypot(self.p[0][1] - self.p[n - 1][1]);
        let (a, b) = (unit(self.p[1], self.p[0]), unit(self.p[n - 2], self.p[n - 1]));
        (gap * source.abs(), b[0] * a[1] - b[1] * a[0])
    }

    pub fn speeds(&self, alpha: f64) -> Vec<f64> {
        let (sin, cos) = alpha.sin_cos();
        self.base[0].iter().zip(&self.base[1]).map(|(a, b)| cos * a + sin * b).collect()
    }

    /// Velocity at a point off the outline per node vorticity.
    fn at(&self, p: P) -> [Vec<f64>; 2] {
        let n = self.p.len();
        let mut out = [vec![0.0; n], vec![0.0; n]];
        for j in 0..n - 1 {
            let [g, _] = View::new(p, self.p[j], self.p[j + 1]).velocity(1e-9);
            for k in 0..2 {
                out[k][j] += g[0][k];
                out[k][j + 1] += g[1][k];
            }
        }
        if let Some([source, vortex]) = self.te {
            let [g, q] = View::new(p, self.p[n - 1], self.p[0]).velocity(1e-9);
            for k in 0..2 {
                let f = 0.5 * (vortex * (g[0][k] + g[1][k]) + source * (q[0][k] + q[1][k]));
                out[k][0] += f;
                out[k][n - 1] -= f;
            }
        }
        out
    }

    /// Follows the inviscid streamline off the trailing edge for one chord and couples it.
    pub fn wake(&self, alpha: f64) -> Wake {
        let n = self.p.len();
        let count = n / 8 + 4;
        let speeds = self.speeds(alpha);
        let (sin, cos) = alpha.sin_cos();
        // Steps grow geometrically from the size of the last panel to one chord in total.
        let first = 0.5 * (self.len[0] + self.len[n - 2]);
        let (mut lo, mut hi) = (1.0, 3.0);
        for _ in 0..50 {
            let r: f64 = 0.5 * (lo + hi);
            let sum: f64 = (0..count - 1).map(|i| first * r.powi(i as i32)).sum();
            if sum < 1.0 { lo = r } else { hi = r }
        }
        let te = middle(self.p[0], self.p[n - 1]);
        // A hair behind the edge, where the direction is still defined.
        let mut p = vec![[te[0] + 1e-4 * self.leave[0], te[1] + 1e-4 * self.leave[1]]];
        let mut dir = self.leave;
        let mut influence = vec![[Vec::new(), Vec::new()]];
        let mut step = first;
        for i in 1..count {
            let last = p[i - 1];
            let q = [last[0] + step * dir[0], last[1] + step * dir[1]];
            let v = self.at(q);
            let dot = |a: &[f64]| a.iter().zip(&speeds).map(|(a, b)| a * b).sum::<f64>();
            let u = [cos + dot(&v[0]), sin + dot(&v[1])];
            dir = unit([0.0; 2], u);
            p.push(q);
            influence.push(v);
            step *= lo;
        }
        let len: Vec<f64> = p.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).collect();
        let mut s = vec![0.0; count];
        for i in 1..count {
            s[i] = s[i - 1] + len[i - 1];
        }

        let mut b = source_columns(&self.p, &p, &len, false);
        if self.te.is_none() {
            b.row_mut(n - 1).fill(0.0);
        }
        b.a.iter_mut().for_each(|v| *v = -*v);
        let from_wake = self.inverse.mul(&b);
        let mut response = Matrix::zeros(n + count, n + count);
        for i in 0..n {
            let row = response.row_mut(i);
            row[..n].copy_from_slice(self.response.row(i));
            row[n..].copy_from_slice(from_wake.row(i));
        }
        let mut speed = vec![speeds[0]; count];
        // The wake starts with the speed of the trailing edge.
        let start = response.row(0).to_vec();
        response.row_mut(n).copy_from_slice(&start);
        for i in 1..count {
            let t = if i + 1 < count { unit(p[i - 1], p[i + 1]) } else { unit(p[i - 1], p[i]) };
            let along: Vec<f64> = (0..n).map(|j| t[0] * influence[i][0][j] + t[1] * influence[i][1][j]).collect();
            speed[i] = t[0] * cos + t[1] * sin + along.iter().zip(&speeds).map(|(a, b)| a * b).sum::<f64>();
            let mut row = vec![0.0; n + count];
            for (j, &f) in along.iter().enumerate() {
                axpy(&mut row, f, &response.a[j * (n + count)..(j + 1) * (n + count)]);
            }
            let floor = 0.1 * len[i - 1];
            self.sources_at(&self.p, &self.len, false, p[i], t, floor, &mut row[..n]);
            self.sources_at(&p, &len, true, p[i], t, floor, &mut row[n..]);
            response.row_mut(n + i).copy_from_slice(&row);
        }
        Wake { p, s, speed, response }
    }

    /// Adds the speed along `t` at `at` per flux through the chain `q`.
    #[allow(clippy::too_many_arguments)]
    fn sources_at(&self, q: &[P], len: &[f64], wake: bool, at: P, t: P, floor: f64, row: &mut [f64]) {
        for j in 0..q.len() - 1 {
            let m = middle(q[j], q[j + 1]);
            let mut slots = [0.0; 3];
            for (h, (a, b)) in [(q[j], m), (m, q[j + 1])].into_iter().enumerate() {
                let [_, v] = View::new(at, a, b).velocity(floor);
                slots[h] += v[0][0] * t[0] + v[0][1] * t[1];
                slots[h + 1] += v[1][0] * t[0] + v[1][1] * t[1];
            }
            strengths(len, j, wake, |slot, k, f| row[k] += f * slots[slot]);
        }
    }
}
