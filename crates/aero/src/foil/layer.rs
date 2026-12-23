//! The boundary layer on one interval between two stations: von Karman momentum, kinetic
//! energy shape parameter, and either wave amplification or the lag of the shear stress.
//! Differences are taken in logarithms, which are exact for the power laws near stagnation.

use super::closure as c;
use super::dual::{Dual, over};

/// Edge flow constants. Speeds are in units of the free stream.
#[derive(Clone, Copy, Debug)]
pub struct Flow {
    pub re: f64,
    pub m2: f64,
    /// Karman-Tsien parameter M^2 / (1 + beta)^2.
    pub kt: f64,
    pub ncrit: f64,
}

impl Flow {
    pub fn new(re: f64, mach: f64, ncrit: f64) -> Self {
        let beta = (1.0 - mach * mach).sqrt();
        Flow { re, m2: mach * mach, kt: mach * mach / ((1.0 + beta) * (1.0 + beta)), ncrit }
    }

    /// Compressible edge speed from the panel method's incompressible one.
    pub fn speed<const N: usize>(&self, u: Dual<N>) -> Dual<N> {
        if self.kt == 0.0 { u } else { u * (1.0 - self.kt) / (-(u.sq() * self.kt) + 1.0) }
    }

    pub fn cp(&self, u: f64) -> f64 {
        let beta = (1.0 - self.m2).sqrt();
        let cpi = 1.0 - u * u;
        cpi / (beta + 0.5 * self.m2 / (1.0 + beta) * cpi)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Laminar,
    Turbulent,
    Wake,
}

/// Unknowns at a station. `c` is the amplification exponent in a laminar layer and the square
/// root of the shear stress coefficient after it. `gap` is the dead air behind a blunt edge.
#[derive(Clone, Copy, Debug)]
pub struct Station<const N: usize> {
    pub x: Dual<N>,
    pub c: Dual<N>,
    pub theta: Dual<N>,
    pub ds: Dual<N>,
    pub u: Dual<N>,
    pub gap: f64,
}

/// Everything the equations need at a station.
#[derive(Clone, Copy, Debug)]
pub struct Local<const N: usize> {
    pub s: Station<N>,
    pub ue: Dual<N>,
    pub h: Dual<N>,
    pub hk: Dual<N>,
    pub hs: Dual<N>,
    pub hss: Dual<N>,
    pub me2: Dual<N>,
    pub rt: Dual<N>,
    pub cf: Dual<N>,
    /// 2 CD / H*.
    pub di: Dual<N>,
    pub us: Dual<N>,
    pub ceq: Dual<N>,
    pub delta: Dual<N>,
    /// Hk - 1 with the low-Reynolds correction.
    pub hkc: Dual<N>,
}

fn friction<const N: usize>(kind: Kind, hk: Dual<N>, rt: Dual<N>, me2: Dual<N>) -> Dual<N> {
    match kind {
        Kind::Laminar => c::cf_laminar(hk, rt),
        // Right behind transition at low Reynolds numbers the laminar value is the larger one.
        Kind::Turbulent => c::cf_turbulent(hk, rt, me2).larger(c::cf_laminar(hk, rt)),
        Kind::Wake => Dual::cst(0.0),
    }
}

impl<const N: usize> Local<N> {
    pub fn new(kind: Kind, s: Station<N>, f: &Flow) -> Self {
        let ue = f.speed(s.u);
        let (me2, rt) = if f.m2 == 0.0 {
            (Dual::cst(0.0), ue * s.theta * f.re)
        } else {
            // Isentropic edge state against the free stream, Sutherland viscosity.
            let t = (-ue.sq() + 1.0) * (0.2 * f.m2) + 1.0;
            let mu = t.powf(1.5) * 1.35 / (t + 0.35);
            (ue.sq() * f.m2 / t, t.powf(2.5) * ue * s.theta / mu * f.re)
        };
        let h = s.ds / s.theta;
        let hk = c::hk(h, me2).max(if kind == Kind::Wake { 1.00005 } else { 1.05 });
        let hss = c::hss(hk, me2);
        let zero = Dual::cst(0.0);
        let mut l =
            Local { s, ue, h, hk, hs: zero, hss, me2, rt, cf: friction(kind, hk, rt, me2), di: zero, us: zero, ceq: zero, delta: zero, hkc: hk - 1.0 };
        if kind == Kind::Laminar {
            l.hs = c::hs_laminar(hk);
            l.di = c::cd_laminar(hk, rt);
            return l;
        }
        l.hs = c::hs_turbulent(hk, rt, me2);
        l.us = c::slip(l.hs, hk, h).min(if kind == Kind::Wake { 0.99995 } else { 0.98 });
        if kind == Kind::Turbulent {
            l.hkc = (l.hkc - over(c::C_EQ, rt)).max(0.01);
        }
        l.ceq = c::shear_eq(l.hs, l.us, h, hk, l.hkc);
        l.delta = c::thickness(hk, s.theta, s.ds);
        let outer = -l.us + 0.995;
        let core = s.c.sq() * outer + outer.sq() * 0.15 / rt;
        l.di = if kind == Kind::Wake {
            // Both halves of the wake dissipate.
            let slow = (-over(1.0, hk) + 1.0).sq() * 1.1 / (hk * rt);
            core.larger(slow) * 4.0 / l.hs
        } else {
            // The wall part fades as Hk nears the value of a layer that is all wall region.
            let thin = ((hk - 1.0) * rt.ln().max(1.0) / 2.1).tanh() * 0.5 + 0.5;
            let wall = c::cf_turbulent(hk, rt, me2) * l.us * 0.5 * thin;
            ((wall + core) * 2.0 / l.hs).larger(c::cd_laminar(hk, rt))
        };
        l
    }
}

fn mean<const N: usize>(a: Dual<N>, b: Dual<N>) -> Dual<N> {
    (a + b) * 0.5
}

/// Weighted mean, `w` on the downstream side.
fn lean<const N: usize>(a: Dual<N>, b: Dual<N>, w: Dual<N>) -> Dual<N> {
    a * (-w + 1.0) + b * w
}

/// Downstream weight: central where the profile changes slowly, implicit where it jumps
/// (transition, reattachment), so the difference scheme does not ring.
fn upwind<const N: usize>(kind: Kind, a: &Local<N>, b: &Local<N>) -> Dual<N> {
    let l = ((b.hk - 1.0) / (a.hk - 1.0)).ln();
    let k = if kind == Kind::Wake { 1.0 } else { 5.0 };
    -((-(l.sq() * k / b.hk.sq())).exp() * 0.5) + 1.0
}

/// Momentum and shape residuals.
fn integral<const N: usize>(kind: Kind, a: &Local<N>, b: &Local<N>) -> [Dual<N>; 2] {
    let lx = (b.s.x / a.s.x).ln();
    let lu = (b.ue / a.ue).ln();
    let w = upwind(kind, a, b);
    let h = mean(a.h, b.h);
    // Dead air displaces the flow but carries neither momentum nor energy defect.
    let dead = (over(a.s.gap, a.s.theta) + over(b.s.gap, b.s.theta)) * 0.5;
    let ga = a.s.x / a.s.theta;
    let gb = b.s.x / b.s.theta;
    let mut momentum = (b.s.theta / a.s.theta).ln() + (h + dead + 2.0 - mean(a.me2, b.me2)) * lu;
    if kind != Kind::Wake {
        // Simpson-like weights with friction at the mean state in the middle.
        let mid = friction(kind, mean(a.hk, b.hk), mean(a.rt, b.rt), mean(a.me2, b.me2));
        let gm = (a.s.x + b.s.x) / (a.s.theta + b.s.theta);
        momentum = momentum - lx * (mid * gm * 0.5 + (a.cf * ga + b.cf * gb) * 0.25) * 0.5;
    }
    let source = lean(ga * (a.di - a.cf * 0.5), gb * (b.di - b.cf * 0.5), w);
    let shape = (b.hs / a.hs).ln() + ((a.hss + b.hss) * 2.0 / (a.hs + b.hs) + 1.0 - h - dead) * lu - lx * source;
    [momentum, shape]
}

fn growth<const N: usize>(a: &Local<N>, b: &Local<N>, ncrit: f64) -> Dual<N> {
    let ra = c::amplification(a.hk, a.s.theta, a.rt);
    let rb = c::amplification(b.hk, b.s.theta, b.rt);
    let sq = (ra.sq() + rb.sq()) * 0.5;
    let rate = if sq.v > 0.0 { sq.sqrt() } else { sq };
    // A trace of growth near the limit makes the crossing transversal; without it the exponent
    // can creep along just below on coarse panels.
    let near = (((mean(a.s.c, b.s.c) - ncrit) * 5.0).tanh() + 1.0) * 0.002 / (a.s.theta + b.s.theta);
    (rate + near) * (b.s.x - a.s.x)
}

fn lag<const N: usize>(kind: Kind, a: &Local<N>, b: &Local<N>) -> Dual<N> {
    let w = upwind(kind, a, b);
    let dx = b.s.x - a.s.x;
    let wake = if kind == Kind::Wake { 0.9 } else { 1.0 };
    let shear = lean(a.s.c, b.s.c, w);
    let ceq = lean(a.ceq, b.ceq, w);
    let cf = lean(a.cf, b.cf, w);
    let q = lean(a.hkc / a.hk, b.hkc / b.hk, w) / (c::A_EQ * wake);
    let ds = mean(a.s.ds, b.s.ds);
    let delta = mean(a.delta, b.delta);
    let k = over(5.6 * 4.0 / 3.0, mean(a.us, b.us) + 1.0);
    let ueq = (cf * 0.5 - q.sq()) / (ds * c::B_EQ);
    let lu = (b.ue / a.ue).ln();
    ((b.s.c / a.s.c).ln() + lu - ueq * dx) * 2.0 - k * (ceq - shear * wake) * dx / delta
}

/// First station: Falkner-Skan flow with the speed growing in proportion to the distance.
pub fn stagnation<const N: usize>(s: Station<N>, f: &Flow) -> [Dual<N>; 3] {
    let l = Local::new(Kind::Laminar, s, f);
    let g = s.x / s.theta;
    [s.c, l.h + 2.0 - l.me2 - g * l.cf * 0.5, l.hss * 2.0 / l.hs + 1.0 - l.h - g * (l.di - l.cf * 0.5)]
}

/// Residuals of the interval from `a` to `b`: [amplification or lag, momentum, shape].
pub fn interval<const N: usize>(kind: Kind, a: Station<N>, b: Station<N>, f: &Flow) -> [Dual<N>; 3] {
    let (a, b) = (Local::new(kind, a, f), Local::new(kind, b, f));
    let [m, s] = integral(kind, &a, &b);
    let first = if kind == Kind::Laminar { b.s.c - a.s.c - growth(&a, &b, f.ncrit) } else { lag(kind, &a, &b) };
    [first, m, s]
}

/// Amplification exponent at `b` of a laminar interval that starts with `a.c`.
pub fn amplify(a: Station<0>, mut b: Station<0>, f: &Flow) -> f64 {
    let la = Local::new(Kind::Laminar, a, f);
    b.c = a.c;
    // Only the trace term depends on the result itself; a few passes settle it.
    let mut n = a.c.v;
    for _ in 0..8 {
        b.c = Dual::cst(n);
        let next = a.c.v + growth(&la, &Local::new(Kind::Laminar, b, f), f.ncrit).v;
        if (next - n).abs() < 1e-10 {
            return next;
        }
        n = next;
    }
    n
}

/// The state at `x` inside an interval, everything linear between the ends.
fn between<const N: usize>(a: &Station<N>, b: &Station<N>, x: Dual<N>, n: Dual<N>) -> Station<N> {
    let w = (x - a.x) / (b.x - a.x);
    Station { x, c: n, theta: lean(a.theta, b.theta, w), ds: lean(a.ds, b.ds, w), u: lean(a.u, b.u, w), gap: 0.0 }
}

fn drop_partials<const N: usize>(s: &Station<N>) -> Station<0> {
    let v = |d: Dual<N>| Dual::<0>::cst(d.v);
    Station { x: v(s.x), c: v(s.c), theta: v(s.theta), ds: v(s.ds), u: v(s.u), gap: s.gap }
}

/// Where the interval turns turbulent: at the trip, or earlier where the exponent reaches
/// the limit. `None` when it stays laminar.
pub fn onset<const N: usize>(a: &Station<N>, b: &Station<N>, trip: Option<Dual<N>>, f: &Flow) -> Option<Dual<N>> {
    let trip = trip.filter(|t| t.v <= b.x.v * (1.0 + 1e-12));
    let (pa, pb) = (drop_partials(a), drop_partials(b));
    let limit = Dual::<0>::cst(f.ncrit);
    let la = Local::new(Kind::Laminar, pa, f);
    let miss = |x: f64| {
        let t = between(&pa, &pb, Dual::cst(x), limit);
        pa.c.v + growth(&la, &Local::new(Kind::Laminar, t, f), f.ncrit).v - f.ncrit
    };
    if miss(pb.x.v) < 0.0 {
        return trip;
    }
    let (mut lo, mut hi) = (pa.x.v, pb.x.v);
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if miss(mid) < 0.0 { lo = mid } else { hi = mid }
    }
    let x = 0.5 * (lo + hi);
    if let Some(t) = trip
        && t.v <= x
    {
        return trip;
    }
    // One Newton step in dual numbers carries the implicit derivative into the position.
    let eps = 1e-5 * (pb.x.v - pa.x.v);
    let slope = ((miss(x + eps) - miss(x - eps)) / (2.0 * eps)).max(1e-3 * f.ncrit / (pb.x.v - pa.x.v));
    let lim = Dual::cst(f.ncrit);
    let t = between(a, b, Dual::cst(x), lim);
    let r = a.c + growth(&Local::new(Kind::Laminar, *a, f), &Local::new(Kind::Laminar, t, f), f.ncrit) - f.ncrit;
    let mut out = -(r / slope);
    out.v = x.clamp(pa.x.v, pb.x.v);
    Some(out)
}

/// Interval with transition at `x`: a laminar and a turbulent piece share it.
pub fn transitional<const N: usize>(a: Station<N>, b: Station<N>, x: Dual<N>, f: &Flow) -> [Dual<N>; 3] {
    let t = between(&a, &b, x, Dual::cst(f.ncrit));
    let [m1, s1] = integral(Kind::Laminar, &Local::new(Kind::Laminar, a, f), &Local::new(Kind::Laminar, t, f));
    let mut start = Local::new(Kind::Turbulent, t, f);
    // Fresh turbulence is below equilibrium in thin profiles and above it in separated ones.
    let c0 = start.ceq * (over(-3.3, start.hk - 1.0)).exp() * 1.8;
    let t = Station { c: c0, ..t };
    start = Local::new(Kind::Turbulent, t, f);
    let end = Local::new(Kind::Turbulent, b, f);
    let [m2, s2] = integral(Kind::Turbulent, &start, &end);
    [lag(Kind::Turbulent, &start, &end), m1 + m2, s1 + s2]
}

/// Shear stress a station starts with when it has just become turbulent.
pub fn fresh_shear(s: Station<0>, f: &Flow) -> f64 {
    let l = Local::new(Kind::Turbulent, s, f);
    (l.ceq.v * 1.8 * (-3.3 / (l.hk.v - 1.0)).exp()).clamp(1e-4, 0.3)
}

#[cfg(test)]
mod tests {
    use super::*;

    const RE: f64 = 1e6;

    fn flow() -> Flow {
        Flow::new(RE, 0.0, 9.0)
    }

    fn station<const N: usize>(x: f64, y: [Dual<N>; 3], u: f64) -> Station<N> {
        Station { x: Dual::cst(x), c: y[0], theta: y[1], ds: y[2], u: Dual::cst(u), gap: 0.0 }
    }

    /// Newton for one station with the speed given.
    fn solve(mut y: [f64; 3], f: impl Fn([Dual<3>; 3]) -> [Dual<3>; 3]) -> [f64; 3] {
        for _ in 0..60 {
            let r = f([0, 1, 2].map(|i| Dual::var(y[i], i)));
            let mut m = crate::foil::linear::Matrix { rows: 3, cols: 3, a: r.iter().flat_map(|e| e.d).collect() };
            let mut b = crate::foil::linear::Matrix { rows: 3, cols: 1, a: r.iter().map(|e| -e.v).collect() };
            assert!(crate::foil::linear::solve(&mut m, &mut b));
            let big = (1..3).map(|i| (b.a[i] / y[i]).abs()).fold((b.a[0] / y[0].abs().max(0.02)).abs(), f64::max);
            let relax = (0.4 / big).min(1.0);
            (0..3).for_each(|i| y[i] += relax * b.a[i]);
            if big < 1e-12 {
                break;
            }
        }
        y
    }

    #[test]
    fn stagnation_is_hiemenz_flow() {
        // u = 2 x: theta = 0.2923 sqrt(nu / a), H = 2.216.
        let x = 1e-3;
        let y = solve([0.0, 1e-4, 2.3e-4], |y| stagnation(station(x, y, 2.0 * x), &flow()));
        assert!((y[1] / (0.2923 / (2.0 * RE).sqrt()) - 1.0).abs() < 0.03, "{y:?}");
        assert!((y[2] / y[1] - 2.216).abs() < 0.03, "{y:?}");
    }

    #[test]
    fn plate_is_blasius_flow_and_transitions_on_time() {
        let f = flow();
        let x0 = 0.01f64;
        let theta = |x: f64| 0.6641 * (x / RE).sqrt();
        let mut a = [0.0, theta(x0), 2.591 * theta(x0)];
        let mut at = x0;
        let mut crossed = None;
        for k in 1..=400 {
            let x = x0 + 5.0 * k as f64 / 400.0;
            let from = station(at, a.map(Dual::cst), 1.0);
            a = solve(a, |y| interval(Kind::Laminar, from, station(x, y, 1.0), &f));
            at = x;
            if a[0] >= 9.0 && crossed.is_none() {
                crossed = Some(x * RE);
            }
        }
        // The published fits put the plate at H = 2.57, one per cent under Blasius.
        assert!((a[1] / theta(at) - 1.0).abs() < 0.01 && (a[2] / a[1] - 2.591).abs() < 0.03, "{a:?}");
        // Quiet tunnels and free flight: 2.8e6 to 4e6 (Schubauer and Skramstad and later).
        let re = crossed.unwrap();
        assert!((2.5e6..4.2e6).contains(&re), "{re:e}");
    }

    #[test]
    fn turbulent_plate_friction() {
        let f = Flow::new(1e7, 0.0, 9.0);
        let mut a = [0.04, 2e-4, 3e-4];
        let mut at = 0.05;
        for k in 1..=200 {
            let x = 0.05 + 0.95 * k as f64 / 200.0;
            let from = station(at, a.map(Dual::cst), 1.0);
            a = solve(a, |y| interval(Kind::Turbulent, from, station(x, y, 1.0), &f));
            at = x;
        }
        let l = Local::new(Kind::Turbulent, station(at, a.map(Dual::<0>::cst), 1.0), &f);
        // Karman-Schoenherr friction on the local momentum thickness, so that the arbitrary
        // start of the layer does not matter.
        let lg = l.rt.v.log10();
        let law = 1.0 / (17.08 * lg * lg + 25.11 * lg + 6.012);
        assert!((l.cf.v / law - 1.0).abs() < 0.05, "{} against {law}", l.cf.v);
        assert!((1.25..1.45).contains(&l.h.v), "{}", l.h.v);
    }
}
