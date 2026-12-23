//! Viscous-inviscid coupling. Layer state and edge speed at every node of outline and wake are
//! solved together by Newton's method, which carries the solution through separation where
//! marching a layer under a given speed breaks down.
//!
//! The speed at each node depends on the mass defect at all of them. Amplification (or shear
//! stress) and momentum thickness couple only to the station upstream, so they are eliminated
//! on the way down each side; one dense system for the mass defects remains.

use super::Conditions;
use super::dual::Dual;
use super::layer::{self, Flow, Kind, Local, Station};
use super::linear::{Matrix, axpy, solve};
use super::panels::{Panels, Wake};

/// Convergence of the root mean square relative change of the unknowns.
const TOLERANCE: f64 = 1e-5;
const STEPS: usize = 60;
/// Shape parameters beyond which the first guess prescribes the profile, not the speed.
const SEPARATING: [f64; 2] = [3.6, 2.4];

/// Layer state per node: outline nodes first, then the wake.
#[derive(Clone, Debug)]
pub struct State {
    /// Edge speed in flow direction, always positive.
    pub u: Vec<f64>,
    pub theta: Vec<f64>,
    /// Displacement thickness without the dead air behind a blunt edge.
    pub ds: Vec<f64>,
    /// Amplification exponent before transition, root of the shear coefficient after it.
    pub c: Vec<f64>,
    pub turbulent: Vec<bool>,
    /// Last node of the upper side; the stagnation point lies between it and the next.
    pub stag: usize,
    /// Stagnation point, length along the outline.
    pub origin: f64,
    /// Transition per side, distance from the stagnation point.
    pub onset: [f64; 2],
}

pub struct Problem<'a> {
    pub panels: &'a Panels,
    pub wake: Wake,
    pub flow: Flow,
    /// Surface speed of the inviscid flow at this angle, clockwise.
    pub inviscid: Vec<f64>,
    /// Trips as length along the outline.
    trips: [Option<f64>; 2],
    /// Dead air thickness at the wake nodes.
    gap: Vec<f64>,
}

/// What an interval contains.
#[derive(Clone, Copy, PartialEq)]
enum Span {
    First,
    Smooth(Kind),
    Onset,
}

const VARS: usize = 9;

impl<'a> Problem<'a> {
    pub fn new(panels: &'a Panels, alpha: f64, c: &Conditions) -> Self {
        let wake = panels.wake(alpha);
        let n = panels.p.len();
        let nose = (0..n).min_by(|&a, &b| panels.p[a][0].total_cmp(&panels.p[b][0])).unwrap_or(n / 2);
        let trips = [0, 1].map(|side| {
            let t = c.trip[side];
            if t >= 1.0 {
                return None;
            }
            let nodes: Vec<usize> = if side == 0 { (0..=nose).rev().collect() } else { (nose..n).collect() };
            for w in nodes.windows(2) {
                let (a, b) = (panels.p[w[0]][0], panels.p[w[1]][0]);
                if a <= t && t < b {
                    return Some(panels.s[w[0]] + (t - a) / (b - a) * (panels.s[w[1]] - panels.s[w[0]]));
                }
            }
            Some(panels.s[nose])
        });
        let (gap, slope) = panels.base_gap();
        // The dead air closes over two and a half gaps, tangent to the surfaces at its start.
        let reach = 2.5 * gap;
        let slope = (slope * reach).clamp(-3.0 * gap, 3.0 * gap);
        let gap = wake.s.iter().map(|&s| {
            let z = if reach > 0.0 { s / reach } else { 1.0 };
            if z >= 1.0 {
                return 0.0;
            }
            let q = (1.0 - z) * (1.0 - z);
            (gap * q * (1.0 + 2.0 * z) + slope * z * q).max(0.0)
        }).collect();
        Problem { panels, wake, flow: Flow::new(c.re, c.mach, c.ncrit), inviscid: panels.speeds(alpha), trips, gap }
    }

    fn nodes(&self) -> usize {
        self.panels.p.len()
    }

    fn total(&self) -> usize {
        self.nodes() + self.wake.p.len()
    }

    /// Sign of the edge speed against the clockwise direction.
    fn sign(&self, st: &State, i: usize) -> f64 {
        if i > st.stag && i < self.nodes() { -1.0 } else { 1.0 }
    }

    /// Nodes of a side in flow direction.
    pub fn side(&self, st: &State, side: usize) -> Vec<usize> {
        if side == 0 { (0..=st.stag).rev().collect() } else { (st.stag + 1..self.nodes()).collect() }
    }

    pub fn x(&self, st: &State, i: usize) -> f64 {
        let n = self.nodes();
        // Along the wake only differences matter; it counts on from a typical side length.
        if i >= n { 1.0 + self.wake.s[i - n] } else { (self.panels.s[i] - st.origin).abs().max(1e-7) }
    }

    fn dead(&self, i: usize) -> f64 {
        if i >= self.nodes() { self.gap[i - self.nodes()] } else { 0.0 }
    }

    pub fn station(&self, st: &State, i: usize) -> Station<0> {
        let c = Dual::cst;
        Station { x: c(self.x(st, i)), c: c(st.c[i]), theta: c(st.theta[i]), ds: c(st.ds[i]), u: c(st.u[i]), gap: self.dead(i) }
    }

    /// Distance of the trip of a side, if it lies in `(a, b]` or has been passed.
    fn trip(&self, st: &State, side: usize, last: bool, b: f64) -> Option<f64> {
        let t = self.trips[side].map(|s| if side == 0 { st.origin - s } else { s - st.origin }.max(0.0));
        match t {
            Some(t) if t <= b => Some(t),
            // The wake is always turbulent.
            _ if last => Some(b),
            _ => None,
        }
    }

    /// Puts the stagnation point where the surface speed changes sign.
    fn place(&self, st: &mut State, q: &[f64]) {
        let n = self.nodes();
        // Of several sign changes the one nearest to the old place counts.
        let old = st.stag;
        let found = (1..n - 2).filter(|&i| q[i] > 0.0 && q[i + 1] <= 0.0).min_by_key(|&i| i.abs_diff(old));
        if let Some(i) = found {
            st.stag = i;
            for k in 0..n {
                st.u[k] = if k <= i { q[k] } else { -q[k] };
            }
        } else {
            for k in 0..n {
                st.u[k] = if k <= old { q[k] } else { -q[k] };
            }
        }
        st.u.iter_mut().for_each(|u| *u = u.max(1e-5));
        self.set_origin(st);
        // Nodes that changed sides start as the thin layer they are in.
        let i = st.stag;
        for k in old.min(i)..=(old.max(i) + 1).min(n - 1) {
            if old != i {
                let near = if i > old { (i + 2).min(n - 1) } else { i.saturating_sub(1) };
                st.theta[k] = st.theta[near];
                st.ds[k] = st.ds[near];
                st.c[k] = 0.0;
                st.turbulent[k] = false;
            }
        }
    }

    fn set_origin(&self, st: &mut State) {
        let i = st.stag;
        let (a, b) = (st.u[i], st.u[i + 1]);
        st.origin = self.panels.s[i] + a / (a + b) * (self.panels.s[i + 1] - self.panels.s[i]);
    }

    fn signed(&self, st: &State) -> Vec<f64> {
        (0..self.nodes()).map(|i| self.sign(st, i) * st.u[i]).collect()
    }

    /// First guess: layers marched under the inviscid speed.
    pub fn start(&self) -> Option<State> {
        let (n, total) = (self.nodes(), self.total());
        let mut u = vec![0.0; total];
        u[n..].copy_from_slice(&self.wake.speed);
        let mut st = State {
            u,
            theta: vec![1e-4; total],
            ds: vec![2.5e-4; total],
            c: vec![0.0; total],
            turbulent: vec![false; total],
            stag: n / 2,
            origin: 0.0,
            onset: [0.0; 2],
        };
        let q = self.inviscid.clone();
        if !(1..n - 2).any(|i| q[i] > 0.0 && q[i + 1] <= 0.0) {
            return None;
        }
        self.place(&mut st, &q);
        self.march(&mut st, false);
        Some(st)
    }

    /// Carries a solution over from a nearby angle.
    pub fn continued(&self, from: &State, before: &[f64], wake_before: &[f64]) -> State {
        let mut st = from.clone();
        let n = self.nodes();
        let q: Vec<f64> = self.signed(from).iter().zip(&self.inviscid).zip(before).map(|((q, a), b)| q + a - b).collect();
        for (i, (a, b)) in self.wake.speed.iter().zip(wake_before).enumerate() {
            st.u[n + i] = (st.u[n + i] + a - b).max(0.05);
        }
        self.place(&mut st, &q);
        st
    }

    /// Solves station after station downstream and finds transition on the way. For a first
    /// guess the speed is given. Later (`refresh`) each station answers to a change of its own
    /// mass defect as the outer flow would (Veldman's quasi-simultaneous law), which leaves a
    /// converged state alone and turns a half-updated one back into proper layers. True when a
    /// node changed between laminar and turbulent.
    fn march(&self, st: &mut State, refresh: bool) -> bool {
        let f = &self.flow;
        let mut moved = false;
        for side in 0..2 {
            let nodes = self.side(st, side);
            let mut turbulent = false;
            for (k, &i) in nodes.iter().enumerate() {
                let x = self.x(st, i);
                let last = k + 1 == nodes.len();
                let trip = self.trip(st, side, last, x);
                let was = st.turbulent[i];
                if k == 0 {
                    // Thwaites' value for a stagnation point.
                    let theta = (0.075 * x / (st.u[i] * f.re)).sqrt();
                    (st.theta[i], st.ds[i], st.c[i]) = (theta, 2.2 * theta, 0.0);
                    self.settle(st, None, i, Span::First, None, false);
                    st.turbulent[i] = false;
                    continue;
                }
                let up = nodes[k - 1];
                let before = [st.theta[i], st.ds[i], st.c[i], st.u[i]];
                if !refresh {
                    (st.theta[i], st.ds[i]) = (st.theta[up], st.ds[up]);
                }
                if !turbulent {
                    st.c[i] = st.c[up];
                    self.settle(st, Some(up), i, Span::Smooth(Kind::Laminar), None, refresh);
                    let n = layer::amplify(self.station(st, up), self.station(st, i), f);
                    st.c[i] = n;
                    if n >= f.ncrit || trip.is_some() {
                        turbulent = true;
                        if refresh {
                            [st.theta[i], st.ds[i], st.c[i], st.u[i]] = before;
                        } else {
                            st.ds[i] = st.ds[i].min(2.0 * st.theta[i]);
                        }
                        if !was {
                            st.c[i] = layer::fresh_shear(self.station(st, i), f);
                        }
                        self.settle(st, Some(up), i, Span::Onset, trip, refresh);
                    }
                } else {
                    if !was {
                        st.c[i] = st.c[up];
                    }
                    self.settle(st, Some(up), i, Span::Smooth(Kind::Turbulent), None, refresh);
                }
                st.turbulent[i] = turbulent;
                moved |= was != turbulent;
            }
        }
        let n = self.nodes();
        for i in n..self.total() {
            st.turbulent[i] = true;
            if i == n {
                let (a, b) = (0, n - 1);
                st.theta[i] = st.theta[a] + st.theta[b];
                st.ds[i] = st.ds[a] + st.ds[b];
                st.c[i] = (st.c[a] * st.theta[a] + st.c[b] * st.theta[b]) / st.theta[i];
                if !refresh {
                    st.u[i] = 0.5 * (st.u[a] + st.u[b]);
                }
            } else {
                if !refresh {
                    (st.theta[i], st.ds[i], st.c[i]) = (st.theta[i - 1], st.ds[i - 1], st.c[i - 1]);
                }
                self.settle(st, Some(i - 1), i, Span::Smooth(Kind::Wake), None, refresh);
            }
        }
        moved
    }

    /// Solves one station under its speed; near separation under a prescribed shape instead,
    /// which leaves the speed free. With `react` under the outer flow's local response.
    fn settle(&self, st: &mut State, up: Option<usize>, i: usize, span: Span, trip: Option<f64>, react: bool) {
        let f = &self.flow;
        let kind = match span {
            Span::Smooth(k) => k,
            Span::First => Kind::Laminar,
            Span::Onset => Kind::Turbulent,
        };
        let limit = SEPARATING[(kind != Kind::Laminar) as usize];
        let a = up.map(|k| self.station(st, k));
        let start = [st.c[i], st.theta[i], st.ds[i], st.u[i]];
        let mut y = start;
        let x = self.x(st, i);
        let mut target: Option<f64> = None;
        let own = self.wake.response.get(i, i) * if i < self.nodes() { -1.0 } else { 1.0 };
        let mut done = false;
        for _ in 0..40 {
            let v = |k: usize| Dual::<4>::var(y[k], k);
            let b = Station { x: Dual::cst(x), c: v(0), theta: v(1), ds: v(2), u: v(3), gap: self.dead(i) };
            let r = residual(span, a.map(|a| lift(&a)), b, trip.map(Dual::cst), f).0;
            let hk = Local::new(kind, b, f).hk;
            let last = match target {
                Some(t) => hk - t,
                None if react => (b.u - start[3]) - (b.u * b.ds - start[3] * start[2]) * own,
                None => Dual::var(0.0, 3),
            };
            let mut m = Matrix::zeros(4, 4);
            let mut rhs = Matrix::zeros(4, 1);
            for (k, e) in r.iter().chain([&last]).enumerate() {
                m.row_mut(k).copy_from_slice(&e.d);
                rhs.a[k] = -e.v;
            }
            if !solve(&mut m, &mut rhs) {
                break;
            }
            let mut size: f64 = 0.0;
            let mut relax: f64 = 1.0;
            for k in 0..4 {
                let scale = if k == 0 && kind == Kind::Laminar { 10.0 } else { y[k].abs().max(1e-12) };
                let q = (rhs.a[k] / scale).abs();
                size = size.max(q);
                relax = relax.min(0.3 / q.max(1e-30));
            }
            for k in 0..4 {
                y[k] += relax * rhs.a[k];
            }
            if kind != Kind::Laminar {
                y[0] = y[0].clamp(1e-5, 0.3);
            }
            let hk = y[2] / y[1];
            if target.is_none() && !react && hk > limit && span != Span::First && kind != Kind::Wake {
                // Laminar profiles keep separating slowly, turbulent ones recover.
                let before = a.map_or(limit, |a| a.ds.v / a.theta.v);
                let run = a.map_or(0.0, |a| (x - a.x.v) / a.theta.v);
                let rate = if kind == Kind::Laminar { 0.03 } else { -0.12 };
                target = Some((before + rate * run).clamp(limit, 8.0));
                y = [start[0], start[1], start[1] * before.clamp(1.5, limit), start[3]];
                continue;
            }
            if size < 1e-8 {
                done = true;
                break;
            }
        }
        if (done || !react) && y.iter().all(|v| v.is_finite()) && y[1] > 0.0 && y[2] > 0.0 && y[3] > 0.0 {
            [st.c[i], st.theta[i], st.ds[i], st.u[i]] = y;
        }
    }

    /// The full Newton step per node, [c, theta, ds, u], and the sum of squares of what is
    /// left of the equations. `None` when it broke down.
    fn direction(&self, st: &mut State) -> Option<(Vec<[f64; 4]>, f64)> {
        #[cfg(target_arch = "x86_64")]
        if std::arch::is_x86_feature_detected!("avx2") {
            // SAFETY: the processor has just been asked.
            return unsafe { self.direction_avx2(st) };
        }
        self.direction_body(st)
    }

    /// The same code with wider vectors. No fused operations, so results do not depend on the
    /// processor.
    #[cfg(target_arch = "x86_64")]
    #[target_feature(enable = "avx2")]
    fn direction_avx2(&self, st: &mut State) -> Option<(Vec<[f64; 4]>, f64)> {
        self.direction_body(st)
    }

    #[inline(always)]
    fn direction_body(&self, st: &mut State) -> Option<(Vec<[f64; 4]>, f64)> {
        let (n, total) = (self.nodes(), self.total());
        let f = &self.flow;
        let response = &self.wake.response;
        // Mass defects count along the outline for the sources, in flow direction here.
        let flux: Vec<f64> = (0..total).map(|i| if i < n { -self.sign(st, i) } else { 1.0 }).collect();
        let thick = |i: usize| st.ds[i] + self.dead(i);
        let mut speed = Matrix::zeros(total, total);
        let mut gap = vec![0.0; total];
        for i in 0..total {
            let s = self.sign(st, i);
            let row = speed.row_mut(i);
            let mut u = s * if i < n { self.inviscid[i] } else { self.wake.speed[i - n] };
            for j in 0..total {
                row[j] = s * flux[j] * response.a[i * total + j];
                u += row[j] * st.u[j] * thick(j);
            }
            gap[i] = u - st.u[i];
        }
        let mut left: f64 = gap.iter().map(|g| g * g).sum();
        // Movement of the stagnation point per change of speed at its two neighbours.
        let (ia, ib) = (st.stag, st.stag + 1);
        let sum = st.u[ia] + st.u[ib];
        let h = self.panels.s[ib] - self.panels.s[ia];
        let (da, db) = (h * st.u[ib] / (sum * sum), -h * st.u[ia] / (sum * sum));

        let width = total + 1;
        let mut system = Matrix::zeros(total, total);
        let mut rhs = Matrix::zeros(total, 1);
        // Eliminated unknowns: value = last column - row * mass changes, two rows per node.
        let mut back = Matrix::zeros(2 * total, width);
        let mut rows = Matrix::zeros(3, width);
        let mut line = |k: usize, rows: &mut Matrix, p: [[f64; 2]; 3], back: &mut Matrix| -> Option<()> {
            // The first equation always carries the first unknown; of the other two the
            // stronger one gives the momentum thickness.
            let (r0, rest) = rows.a.split_at_mut(width);
            let (r1, r2) = rest.split_at_mut(width);
            let mut p = p;
            let q = 1.0 / p[0][0];
            r0.iter_mut().for_each(|v| *v *= q);
            p[0][1] *= q;
            axpy(r1, -p[1][0], r0);
            axpy(r2, -p[2][0], r0);
            p[1][1] -= p[1][0] * p[0][1];
            p[2][1] -= p[2][0] * p[0][1];
            let (a, b, pa, pb) = if p[1][1].abs() >= p[2][1].abs() { (r1, r2, p[1][1], p[2][1]) } else { (r2, r1, p[2][1], p[1][1]) };
            if !(pa.abs() > 1e-30 && q.is_finite()) {
                return None;
            }
            let q = 1.0 / pa;
            a.iter_mut().for_each(|v| *v *= q);
            axpy(b, -pb, a);
            axpy(r0, -p[0][1], a);
            system.row_mut(k).copy_from_slice(&b[..total]);
            rhs.a[k] = b[total];
            back.row_mut(2 * k).copy_from_slice(r0);
            back.row_mut(2 * k + 1).copy_from_slice(a);
            Some(())
        };
        // Adds an equation's dependence on displacement thickness and speed at node `i`.
        let add = |row: &mut [f64], i: usize, d_ds: f64, d_u: f64| {
            let fu = d_u - d_ds * thick(i) / st.u[i];
            axpy(&mut row[..total], fu, speed.row(i));
            row[total] -= fu * gap[i];
            row[i] += d_ds / st.u[i];
        };
        let mut onset = st.onset;
        for side in 0..3 {
            let nodes = if side < 2 { self.side(st, side) } else { (n..total).collect() };
            for (k, &i) in nodes.iter().enumerate() {
                rows.a.fill(0.0);
                let mut p = [[0.0; 2]; 3];
                if side == 2 && k == 0 {
                    // The wake takes over both layers.
                    let (a, b) = (0, n - 1);
                    let theta = st.theta[a] + st.theta[b];
                    let res = [
                        st.c[i] * theta - st.c[a] * st.theta[a] - st.c[b] * st.theta[b],
                        st.theta[i] - theta,
                        st.ds[i] - st.ds[a] - st.ds[b],
                    ];
                    p[0][0] = theta;
                    p[1][1] = 1.0;
                    for (e, r) in res.iter().enumerate() {
                        left += r * r;
                        rows.row_mut(e)[total] = -r;
                    }
                    add(rows.row_mut(2), i, 1.0, 0.0);
                    for t in [a, b] {
                        add(rows.row_mut(2), t, -1.0, 0.0);
                        let (rc, rt) = (back.row(2 * t), back.row(2 * t + 1));
                        // The same with upstream values expressed through the mass changes.
                        axpy(rows.row_mut(0), st.theta[t], rc);
                        axpy(rows.row_mut(0), st.c[t] - st.c[i], rt);
                        axpy(rows.row_mut(1), 1.0, rt);
                    }
                    line(i, &mut rows, p, &mut back)?;
                    continue;
                }
                let x = self.x(st, i);
                let toward = if side == 0 { 1.0 } else { -1.0 };
                let place = |x: f64| {
                    let mut d = Dual::<VARS>::cst(x);
                    if side < 2 {
                        d.d[8] = toward;
                    }
                    d
                };
                let make = |i: usize, o: usize| Station {
                    x: place(self.x(st, i)),
                    c: Dual::var(st.c[i], o),
                    theta: Dual::var(st.theta[i], o + 1),
                    ds: Dual::var(st.ds[i], o + 2),
                    u: Dual::var(st.u[i], o + 3),
                    gap: self.dead(i),
                };
                let up = (k > 0).then(|| nodes[k - 1]);
                let span = match up {
                    None => Span::First,
                    _ if side == 2 => Span::Smooth(Kind::Wake),
                    Some(u) => match (st.turbulent[u], st.turbulent[i]) {
                        (false, false) => Span::Smooth(Kind::Laminar),
                        (false, true) => Span::Onset,
                        _ => Span::Smooth(Kind::Turbulent),
                    },
                };
                let trip = if span == Span::Onset { self.trip(st, side, k + 1 == nodes.len(), x) } else { None };
                let trip = trip.map(|t| if t == x || self.trips[side].is_some() { place(t) } else { Dual::cst(t) });
                let (res, xt) = residual(span, up.map(|u| make(u, 0)), make(i, 4), trip, f);
                if let Some(xt) = xt {
                    onset[side] = xt;
                }
                for (e, r) in res.iter().enumerate() {
                    if !r.v.is_finite() || r.d.iter().any(|v| !v.is_finite()) {
                        return None;
                    }
                    let row = rows.row_mut(e);
                    left += r.v * r.v;
                    row[total] = -r.v;
                    p[e] = [r.d[4], r.d[5]];
                    add(row, i, r.d[6], r.d[7]);
                    if let Some(u) = up {
                        add(row, u, r.d[2], r.d[3]);
                        axpy(row, -r.d[0], back.row(2 * u));
                        axpy(row, -r.d[1], back.row(2 * u + 1));
                    }
                    if r.d[8] != 0.0 {
                        for (node, d) in [(ia, da), (ib, db)] {
                            axpy(&mut row[..total], r.d[8] * d, speed.row(node));
                            row[total] -= r.d[8] * d * gap[node];
                        }
                    }
                }
                line(i, &mut rows, p, &mut back)?;
            }
        }
        st.onset = onset;
        if !solve(&mut system, &mut rhs) {
            return None;
        }
        let dm = &rhs.a;
        let dot = |row: &[f64]| row.iter().zip(dm).map(|(a, b)| a * b).sum::<f64>();
        let step = (0..total).map(|i| {
            let dc = back.row(2 * i)[total] - dot(&back.row(2 * i)[..total]);
            let dt = back.row(2 * i + 1)[total] - dot(&back.row(2 * i + 1)[..total]);
            let du = gap[i] + dot(speed.row(i));
            [dc, dt, (dm[i] - thick(i) * du) / st.u[i], du]
        }).collect();
        Some((step, left))
    }

    /// Relative size of a step and the share of it that may be taken.
    fn restraint(&self, st: &State, step: &[[f64; 4]]) -> (f64, f64) {
        let (mut size, mut relax) = (0.0, 1.0f64);
        for (i, [dc, dt, dd, du]) in step.iter().enumerate() {
            let qc = if st.turbulent[i] { dc / st.c[i] } else { dc / 10.0 };
            for q in [qc, dt / st.theta[i], dd / st.ds[i]] {
                size += q * q;
                // Thicknesses may grow faster than they shrink.
                let room = if q > 0.0 { 1.5 } else { 0.5 };
                relax = relax.min(room / q.abs().max(1e-30));
            }
            let q = du / 0.25;
            size += q * q;
            relax = relax.min(1.0 / q.abs().max(1e-30));
        }
        ((size / (4 * step.len()) as f64).sqrt(), relax)
    }

    fn advance(&self, st: &mut State, step: &[[f64; 4]], relax: f64) {
        let n = self.nodes();
        let mut q = vec![0.0; n];
        for (i, s) in step.iter().enumerate() {
            let [dc, dt, dd, du] = s.map(|v| v * relax);
            st.c[i] = if st.turbulent[i] { (st.c[i] + dc).clamp(1e-6, 0.3) } else { st.c[i] + dc };
            st.theta[i] += dt;
            // A profile can not be fuller than uniform flow.
            let least = if i < n { 1.02 } else { 1.00005 };
            st.ds[i] = (st.ds[i] + dd).max(least * st.theta[i]);
            if i < n {
                q[i] = self.sign(st, i) * (st.u[i] + du);
            } else {
                st.u[i] = (st.u[i] + du).max(1e-3);
            }
        }
        self.place(st, &q);
    }

    /// Newton iterations until the change is negligible.
    pub fn solve(&self, st: &mut State) -> bool {
        let mut stuck = 0;
        for it in 0..STEPS {
            let moved = self.march(st, true);
            let Some((step, _)) = self.direction(st) else { return false };
            let (size, mut relax) = self.restraint(st, &step);
            // Transition hopping between two panels is a cycle that shorter steps break.
            if it > 5 && moved {
                relax = relax.min(if it % 7 < 5 { 0.6 } else { 1.0 });
            }
            if !size.is_finite() {
                return false;
            }
            // Only slivers of steps allowed for long: it will not recover.
            stuck = if relax < 0.05 { stuck + 1 } else { 0 };
            if stuck > 10 {
                return false;
            }
            self.advance(st, &step, relax);
            if size < TOLERANCE && relax >= 1.0 && !moved {
                return true;
            }
        }
        false
    }
}

fn lift<const N: usize>(s: &Station<0>) -> Station<N> {
    let v = |d: Dual<0>| Dual::cst(d.v);
    Station { x: v(s.x), c: v(s.c), theta: v(s.theta), ds: v(s.ds), u: v(s.u), gap: s.gap }
}

/// Equations of an interval and where it turns turbulent.
fn residual<const N: usize>(span: Span, a: Option<Station<N>>, b: Station<N>, trip: Option<Dual<N>>, f: &Flow) -> ([Dual<N>; 3], Option<f64>) {
    match (span, a) {
        (Span::Smooth(kind), Some(a)) => (layer::interval(kind, a, b, f), None),
        (Span::Onset, Some(a)) => {
            let mut x = layer::onset(&a, &b, trip, f).unwrap_or(b.x);
            // A trip ahead of the interval acts at its start.
            if x.v < a.x.v {
                x = a.x;
            }
            (layer::transitional(a, b, x, f), Some(x.v))
        }
        _ => (layer::stagnation(b, f), None),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::foil::Foil;

    /// A small share of the Newton step must take the same share off the equations.
    #[test]
    fn step_follows_the_exact_derivatives() {
        let foil = Foil::naca("2412").unwrap();
        let panels = foil.influence().unwrap();
        for (alpha, mach) in [(0.0f64, 0.0), (4.0, 0.3), (9.0, 0.0)] {
            let problem = Problem::new(&panels, alpha.to_radians(), &Conditions { mach, ..Default::default() });
            let mut st = problem.start().unwrap();
            problem.march(&mut st, true);
            let (step, before) = problem.direction(&mut st).unwrap();
            let share = 1e-6;
            problem.advance(&mut st, &step, share);
            let (_, after) = problem.direction(&mut st).unwrap();
            let rate = (1.0 - (after / before).sqrt()) / share;
            assert!((rate - 1.0).abs() < 2e-3, "alpha {alpha}: rate {rate}");
        }
    }
}
