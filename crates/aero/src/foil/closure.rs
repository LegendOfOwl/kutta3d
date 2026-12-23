//! Closure relations of the two-equation integral boundary layer.
//!
//! Drela & Giles (AIAA J. 25(10), 1987) and Drela, "XFOIL" (1989), with the revised fits as
//! documented by Fidkowski, "A Coupled Inviscid-Viscous Airfoil Analysis Solver, Revisited"
//! (AIAA J. 60(5), 2022, appendix), whose equation numbers are given below.
//! `hk` is the kinematic shape parameter, `rt` the momentum-thickness Reynolds number.

use super::dual::{Dual, over};

/// Slopes of the equilibrium locus of turbulent layers, (Hk-1)/(A Hk) against pressure gradient.
pub const A_EQ: f64 = 6.7;
pub const B_EQ: f64 = 0.75;
/// Low-Reynolds correction of the same locus.
pub const C_EQ: f64 = 18.0;

/// Eq. 45, Whitfield.
pub fn hk<const N: usize>(h: Dual<N>, me2: Dual<N>) -> Dual<N> {
    (h - me2 * 0.29) / (me2 * 0.113 + 1.0)
}

/// Eq. 47.
pub fn hs_laminar<const N: usize>(hk: Dual<N>) -> Dual<N> {
    let t = hk - 4.35;
    if hk.v < 4.35 {
        (t.sq() * 0.0111 - t.sq() * t * 0.0278) / (hk + 1.0) + 1.528 - (t * hk).sq() * 0.0002
    } else {
        t.sq() * 0.015 / hk + 1.528
    }
}

/// Eq. 56, fits of Falkner-Skan flows.
pub fn cf_laminar<const N: usize>(hk: Dual<N>, rt: Dual<N>) -> Dual<N> {
    let f = if hk.v < 5.5 {
        let t = over(1.0, hk + 1.0);
        let q = -hk + 5.5;
        q.sq() * q * t * 0.0727 - 0.07
    } else {
        (-over(1.0, hk - 4.5) + 1.0).sq() * 0.015 - 0.07
    };
    f / rt
}

/// 2 CD / H*, Eq. 61.
pub fn cd_laminar<const N: usize>(hk: Dual<N>, rt: Dual<N>) -> Dual<N> {
    let f = if hk.v < 4.0 {
        (-hk + 4.0).powf(5.5) * 0.00205 + 0.207
    } else {
        let q = (hk - 4.0).sq();
        q * -0.0016 / (q * 0.02 + 1.0) + 0.207
    };
    f / rt
}

/// Whitfield's density-thickness shape parameter, Eq. 46.
pub fn hss<const N: usize>(hk: Dual<N>, me2: Dual<N>) -> Dual<N> {
    (over(0.064, hk - 0.8) + 0.251) * me2
}

/// Eqs. 49-54.
pub fn hs_turbulent<const N: usize>(hk: Dual<N>, rt: Dual<N>, me2: Dual<N>) -> Dual<N> {
    let h0 = if rt.v > 400.0 { over(400.0, rt) + 3.0 } else { Dual::cst(4.0) };
    let rt = rt.max(200.0);
    let base = over(4.0, rt) + 1.5;
    let hs = if hk.v < h0.v {
        let q = (h0 - hk) / (h0 - 1.0);
        (-over(4.0, rt) + 0.5) * q.sq() * over(1.5, hk + 0.5) + base
    } else {
        let (t, l) = (hk - h0, rt.ln());
        let b = t + over(4.0, l);
        t.sq() * (l * 0.007 / b.sq() + over(0.015, hk)) + base
    };
    (hs + me2 * 0.028) / (me2 * 0.014 + 1.0)
}

/// Swafford's skin friction, Eq. 57.
pub fn cf_turbulent<const N: usize>(hk: Dual<N>, rt: Dual<N>, me2: Dual<N>) -> Dual<N> {
    let fc = (me2 * 0.2 + 1.0).sqrt();
    let log = ((rt / fc).ln()).max(3.0) / std::f64::consts::LN_10;
    let main = (hk * -1.33).max(-20.0).exp() * 0.3 * (log.ln() * (hk * -0.31 - 1.74)).exp();
    (main + ((-hk / 0.875 + 4.0).tanh() - 1.0) * 0.00011) / fc
}

/// Equivalent slip velocity of the outer layer, Eq. 68.
pub fn slip<const N: usize>(hs: Dual<N>, hk: Dual<N>, h: Dual<N>) -> Dual<N> {
    hs * 0.5 * (-((hk - 1.0) / (h * B_EQ)) + 1.0)
}

/// Square root of the equilibrium shear stress coefficient. `hkc` is Hk-1 less the
/// low-Reynolds correction. Eq. 79.
pub fn shear_eq<const N: usize>(hs: Dual<N>, us: Dual<N>, h: Dual<N>, hk: Dual<N>, hkc: Dual<N>) -> Dual<N> {
    let c = 0.5 / (A_EQ * A_EQ * B_EQ);
    (hs * (hk - 1.0) * hkc.sq() * c / ((-us + 1.0) * h * hk.sq())).max(1e-10).sqrt()
}

/// Eq. 55.
pub fn thickness<const N: usize>(hk: Dual<N>, theta: Dual<N>, ds: Dual<N>) -> Dual<N> {
    (theta * (over(1.72, hk - 1.0) + 3.15) + ds).smaller(theta * 12.0)
}

/// Growth of the amplification exponent per unit length of the most amplified
/// Tollmien-Schlichting waves, from the envelope of Orr-Sommerfeld solutions (Eqs. 69-75).
pub fn amplification<const N: usize>(hk: Dual<N>, theta: Dual<N>, rt: Dual<N>) -> Dual<N> {
    let i = over(1.0, hk - 1.0);
    let crit = i.powf(0.43) * 2.492 + ((i * 14.0 - 9.24).tanh() + 1.0) * 0.7;
    let lg = rt.ln() / std::f64::consts::LN_10;
    // A smooth onset over a narrow band keeps Newton from chattering at the critical point.
    let r = (lg - crit + 0.08) / 0.16;
    if r.v <= 0.0 {
        return Dual::cst(0.0);
    }
    let on = if r.v >= 1.0 { Dual::cst(1.0) } else { r.sq() * (r * -2.0 + 3.0) };
    let dndr = (hk - 1.0) * 0.028 - (-(i * 3.87 - 2.52).sq()).exp() * 0.0345;
    let m = i * 2.7 - i.sq() * 5.5 + i.sq() * i * 3.0 + (i * -20.0).exp() * 0.1 - 0.05;
    m * dndr / theta * on
}
