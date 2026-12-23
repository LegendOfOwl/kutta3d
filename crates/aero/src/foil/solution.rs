//! One angle: solving it and turning the solution into forces and curves to draw.

use super::coupled::{Problem, State};
use super::layer::{Flow, Kind, Local};
use super::panels::Panels;
use super::{Conditions, Foil, Point};
use std::sync::Arc;

/// The boundary layer along one side, from the stagnation point to the trailing edge.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Side {
    /// Distance from the stagnation point.
    pub s: Vec<f64>,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub delta_star: Vec<f64>,
    pub theta: Vec<f64>,
    /// Kinematic shape parameter; above about 4 (laminar) or 2.8 (turbulent) the flow at the
    /// wall runs backwards.
    pub h: Vec<f64>,
    /// Friction over the dynamic pressure of the free stream.
    pub cf: Vec<f64>,
    /// Edge speed over the free stream.
    pub ue: Vec<f64>,
    /// Amplification exponent; stays at the transition value behind it.
    pub n: Vec<f64>,
    /// Shear stress coefficient, 0 while laminar.
    pub ctau: Vec<f64>,
    /// Transition, x/c.
    pub xtr: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct WakeLine {
    pub s: Vec<f64>,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub delta_star: Vec<f64>,
    pub theta: Vec<f64>,
    pub h: Vec<f64>,
    pub ue: Vec<f64>,
}

/// A converged angle. `x`, `y`, `cp` go from the trailing edge over the top to the nose and back.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Solution {
    pub point: Point,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub cp: Vec<f64>,
    pub cp_inviscid: Vec<f64>,
    /// Upper and lower.
    pub sides: [Side; 2],
    pub wake: WakeLine,
}

/// Flow without friction.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Inviscid {
    pub alpha: f64,
    pub cl: f64,
    /// About the quarter chord.
    pub cm: f64,
    pub cp_min: f64,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub cp: Vec<f64>,
    /// Surface speed over the free stream, clockwise positive.
    pub speed: Vec<f64>,
}

/// A solved state with what the next angle needs of it.
#[derive(Clone)]
pub(super) struct Solved {
    pub state: State,
    pub inviscid: Vec<f64>,
    pub wake: Vec<f64>,
    pub point: Point,
}

fn valid(alpha: f64, c: &Conditions) -> bool {
    alpha.abs() <= 90.0
        && c.re.is_finite()
        && c.re >= 1e3
        && (0.0..0.8).contains(&c.mach)
        && c.ncrit > 0.0
        && c.ncrit <= 30.0
        && c.trip.iter().all(|t| *t >= 0.0)
}

impl Foil {
    pub(super) fn influence(&self) -> Option<Arc<Panels>> {
        self.panels.get_or_init(|| Panels::new(self).map(Arc::new)).clone()
    }
}

/// Lift, pressure drag and moment from the pressure along the outline.
fn integrate(p: &[[f64; 2]], cp: &[f64], alpha: f64) -> (f64, f64, f64) {
    let (sin, cos) = alpha.sin_cos();
    let n = p.len();
    let (mut lift, mut drag, mut moment) = (0.0, 0.0, 0.0);
    for i in 0..n {
        let j = (i + 1) % n;
        let (dx, dy) = (p[j][0] - p[i][0], p[j][1] - p[i][1]);
        let mean = 0.5 * (cp[i] + cp[j]);
        // Pressure pushes against the outward normal (dy, -dx).
        let (fx, fy) = (-mean * dy, mean * dx);
        lift += fy * cos - fx * sin;
        drag += fx * cos + fy * sin;
        // Exact for pressure linear along the panel.
        let bend = (cp[j] - cp[i]) / 12.0;
        let (rx, ry) = (0.5 * (p[i][0] + p[j][0]) - 0.25, 0.5 * (p[i][1] + p[j][1]));
        moment -= mean * (rx * dx + ry * dy) + bend * (dx * dx + dy * dy);
    }
    (lift, drag, moment)
}

/// Potential flow at `alpha` degrees. `None` for a mach number outside 0 to 0.8.
pub fn inviscid(foil: &Foil, alpha: f64, mach: f64) -> Option<Inviscid> {
    if !valid(alpha, &Conditions { mach, ..Default::default() }) {
        return None;
    }
    let panels = foil.influence()?;
    let speed = panels.speeds(alpha.to_radians());
    let flow = Flow::new(1e6, mach, 9.0);
    let cp: Vec<f64> = speed.iter().map(|&u| flow.cp(u)).collect();
    let (cl, _, cm) = integrate(&panels.p, &cp, alpha.to_radians());
    let cp_min = cp.iter().copied().fold(f64::MAX, f64::min);
    let (x, y) = panels.p.iter().map(|p| (p[0], p[1])).unzip();
    Some(Inviscid { alpha, cl, cm, cp_min, x, y, cp, speed })
}

/// Viscous flow at `alpha` degrees; `None` when it does not converge, mostly beyond stall.
pub fn solve(foil: &Foil, alpha: f64, c: &Conditions) -> Option<Solution> {
    let panels = foil.influence()?;
    let (problem, solved) = attempt(&panels, alpha, c, None)?;
    Some(describe(&problem, &solved))
}

/// Solves one angle, from a neighbouring solution where there is one.
pub(super) fn attempt<'a>(panels: &'a Panels, alpha: f64, c: &Conditions, near: Option<&Solved>) -> Option<(Problem<'a>, Solved)> {
    if !valid(alpha, c) {
        return None;
    }
    let problem = Problem::new(panels, alpha.to_radians(), c);
    let run = |mut st: State| problem.solve(&mut st).then_some(st);
    let mut found = near.and_then(|n| run(problem.continued(&n.state, &n.inviscid, &n.wake)));
    if found.is_none() {
        found = run(problem.start()?);
    }
    if found.is_none() && near.is_none() {
        // Layers tripped near the nose hold on longer and converge from further away; their
        // solution then leads to the free one.
        let easy = Conditions { trip: c.trip.map(|t| t.min(0.05)), ..*c };
        let tripped = Problem::new(panels, alpha.to_radians(), &easy);
        let mut st = tripped.start()?;
        if tripped.solve(&mut st) {
            found = run(st);
        }
    }
    let state = found?;
    let point = forces(&problem, &state, alpha);
    // Newton can settle on a mirage deep in stall; nothing real looks like this.
    let sane = point.cd > 0.0 && point.cd < 1.0 && point.cl.abs() < 6.0 && point.cm.is_finite();
    let (inviscid, wake) = (problem.inviscid.clone(), problem.wake.speed.clone());
    sane.then_some((problem, Solved { state, inviscid, wake, point }))
}

fn surface(problem: &Problem, st: &State) -> Vec<f64> {
    (0..problem.panels.p.len()).map(|i| problem.flow.cp(st.u[i])).collect()
}

/// Friction at a node over the free stream's dynamic pressure.
fn local(problem: &Problem, st: &State, i: usize) -> (Local<0>, f64) {
    let kind = match (i >= problem.panels.p.len(), st.turbulent[i]) {
        (true, _) => Kind::Wake,
        (_, true) => Kind::Turbulent,
        _ => Kind::Laminar,
    };
    let f = &problem.flow;
    let l = Local::new(kind, problem.station(st, i), f);
    let ue = l.ue.v;
    let density = (1.0 + 0.2 * f.m2 * (1.0 - ue * ue)).powf(2.5);
    let cf = l.cf.v * density * ue * ue;
    (l, cf)
}

fn onset_x(problem: &Problem, st: &State, side: usize) -> f64 {
    let p = problem.panels;
    let s = if side == 0 { st.origin - st.onset[0] } else { st.origin + st.onset[1] };
    let i = p.s.partition_point(|&v| v <= s).clamp(1, p.s.len() - 1);
    let w = ((s - p.s[i - 1]) / (p.s[i] - p.s[i - 1])).clamp(0.0, 1.0);
    p.p[i - 1][0] * (1.0 - w) + p.p[i][0] * w
}

fn forces(problem: &Problem, st: &State, alpha: f64) -> Point {
    let p = &problem.panels.p;
    let a = alpha.to_radians();
    let cp = surface(problem, st);
    let (cl, _, cm) = integrate(p, &cp, a);
    // Squire-Young: the wake's momentum defect carried on to infinity.
    let (end, _) = local(problem, st, st.u.len() - 1);
    let cd = 2.0 * end.s.theta.v * end.s.u.v.powf(0.5 * (5.0 + end.h.v));
    let mut friction = 0.0;
    let (sin, cos) = a.sin_cos();
    for side in 0..2 {
        let nodes = problem.side(st, side);
        for w in nodes.windows(2) {
            let (a, b) = (p[w[0]], p[w[1]]);
            let run = (b[0] - a[0]) * cos + (b[1] - a[1]) * sin;
            friction += 0.5 * (local(problem, st, w[0]).1 + local(problem, st, w[1]).1) * run;
        }
    }
    Point {
        alpha,
        cl,
        cd,
        cdp: cd - friction,
        cm,
        xtr: [0, 1].map(|k| onset_x(problem, st, k)),
        cp_min: cp.iter().copied().fold(f64::MAX, f64::min),
    }
}

pub(super) fn describe(problem: &Problem, solved: &Solved) -> Solution {
    let st = &solved.state;
    let p = &problem.panels.p;
    let n = p.len();
    let sides = [0, 1].map(|side| {
        let mut out = Side { xtr: solved.point.xtr[side], ..Default::default() };
        let mut amp = 0.0;
        for i in problem.side(st, side) {
            let (l, cf) = local(problem, st, i);
            if !st.turbulent[i] {
                amp = st.c[i];
            } else if amp > 0.0 {
                amp = problem.flow.ncrit;
            }
            out.s.push(problem.x(st, i));
            out.x.push(p[i][0]);
            out.y.push(p[i][1]);
            out.delta_star.push(st.ds[i]);
            out.theta.push(st.theta[i]);
            out.h.push(l.hk.v);
            out.cf.push(cf);
            out.ue.push(l.ue.v);
            out.n.push(amp);
            out.ctau.push(if st.turbulent[i] { st.c[i] * st.c[i] } else { 0.0 });
        }
        out
    });
    let mut wake = WakeLine { s: problem.wake.s.clone(), ..Default::default() };
    for (k, q) in problem.wake.p.iter().enumerate() {
        let (l, _) = local(problem, st, n + k);
        wake.x.push(q[0]);
        wake.y.push(q[1]);
        wake.delta_star.push(st.ds[n + k]);
        wake.theta.push(st.theta[n + k]);
        wake.h.push(l.hk.v);
        wake.ue.push(l.ue.v);
    }
    Solution {
        point: solved.point,
        x: p.iter().map(|q| q[0]).collect(),
        y: p.iter().map(|q| q[1]).collect(),
        cp: surface(problem, st),
        cp_inviscid: problem.inviscid.iter().map(|&u| problem.flow.cp(u)).collect(),
        sides,
        wake,
    }
}
