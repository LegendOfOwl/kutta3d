//! Trim, stability and control derivatives by small differences of full solutions, and the
//! linearised motion about level flight in stability axes (Etkin & Reid ch. 4-6). The
//! aerodynamics are quasi-steady: terms in the rate of change of the angle of attack are
//! left out, which understates the short period damping of a tailed airplane somewhat.

use super::linalg::*;
use super::{Airplane, Factor, Flight, GRAVITY, Lattice, Mass, Options, Sections, VlmResult};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Trim {
    pub flight: Flight,
    /// Deflection of the trimming control, degrees.
    pub deflection: Option<f64>,
    pub result: VlmResult,
}

fn deflected(plane: &Airplane, control: (usize, usize), add: f64) -> Result<Airplane, String> {
    let mut p = plane.clone();
    p.surfaces
        .get_mut(control.0)
        .and_then(|s| s.control.get_mut(control.1))
        .ok_or("no such control")?
        .deflection += add;
    Ok(p)
}

fn solve(plane: &Airplane, sections: &[&dyn Sections], f: &Flight, o: &Options) -> Result<VlmResult, String> {
    let lat = Lattice::new(plane, o)?;
    lat.solve_with(&lat.factorize(f)?, f, sections)
}

/// Pitching moment coefficient about the centre of gravity.
fn cm_cg(plane: &Airplane, r: &VlmResult) -> f64 {
    let m = add(r.moment, cross(sub(plane.reference.point, plane.cg()), r.force));
    let q = 0.5 * r.flight.rho * r.flight.speed.powi(2);
    -m[2] / (q * plane.reference.area * plane.reference.chord)
}

/// Level flight with no pitching moment about the centre of gravity. With a control
/// (surface, control index) angle and deflection are found at `base.speed`; without one the
/// angle of zero moment is found and the speed follows from the weight.
pub fn trim(
    plane: &Airplane,
    sections: &[&dyn Sections],
    base: &Flight,
    control: Option<(usize, usize)>,
    o: &Options,
) -> Result<Trim, String> {
    plane.check()?;
    let mass = plane.mass.ok_or("trim needs a mass")?;
    let weight = mass.mass * GRAVITY;
    let area = plane.reference.area;
    let mut f = Flight { beta: 0.0, rates: [0.0; 3], ..*base };
    f.check()?;
    let start = control.map(|c| {
        plane.surfaces.get(c.0).and_then(|s| s.control.get(c.1)).map(|c| c.deflection).ok_or("no such control")
    });
    let start = start.transpose()?;
    let mut d = start.unwrap_or(0.0);
    for _ in 0..30 {
        let p = match control {
            Some(c) => deflected(plane, c, d - start.unwrap_or(0.0))?,
            None => plane.clone(),
        };
        let r = solve(&p, sections, &f, o)?;
        let cm = cm_cg(&p, &r);
        let f2 = Flight { alpha: f.alpha + 0.5, ..f };
        let ra = solve(&p, sections, &f2, o)?;
        let (cl_a, cm_a) = ((ra.coef.cl - r.coef.cl) / 0.5, (cm_cg(&p, &ra) - cm) / 0.5);
        let q = 0.5 * f.rho * f.speed * f.speed;
        let (da, dd, miss) = if let Some(c) = control {
            let pd = deflected(&p, c, 0.5)?;
            let rd = solve(&pd, sections, &f, o)?;
            let (cl_d, cm_d) = ((rd.coef.cl - r.coef.cl) / 0.5, (cm_cg(&pd, &rd) - cm) / 0.5);
            let need = weight / (q * area) - r.coef.cl;
            let det = cl_a * cm_d - cl_d * cm_a;
            if det.abs() < 1e-10 {
                return Err("this control cannot trim the airplane".into());
            }
            ((need * cm_d + cl_d * cm) / det, (-cm * cl_a - cm_a * need) / det, need.abs().max(cm.abs()))
        } else {
            if cm_a.abs() < 1e-9 {
                return Err("the moment does not change with angle".into());
            }
            if !(r.coef.cl > 1e-4) && cm.abs() < 1e-5 {
                return Err("zero moment only without lift".into());
            }
            let speed = if r.coef.cl > 1e-4 { (2.0 * weight / (f.rho * area * r.coef.cl)).sqrt() } else { f.speed };
            let miss = cm.abs().max((speed / f.speed - 1.0).abs());
            f.speed = speed;
            (-cm / cm_a, 0.0, miss)
        };
        if miss < 1e-5 {
            let result = solve(&p, sections, &f, o)?;
            return Ok(Trim { flight: f, deflection: control.map(|_| d), result });
        }
        f.alpha += da.clamp(-5.0, 5.0);
        d += dd.clamp(-10.0, 10.0);
        if !(f.alpha.abs() < 40.0 && d.abs() < 60.0) {
            break;
        }
    }
    Err("no trim within reasonable angles".into())
}

/// Nondimensional, per radian and per reduced rate (pb/2V, qc/2V, rb/2V). Moments about
/// the centre of gravity in stability axes.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct Derivatives {
    pub cl_alpha: f64,
    pub cd_alpha: f64,
    pub cm_alpha: f64,
    pub cl_q: f64,
    pub cm_q: f64,
    pub cy_beta: f64,
    pub croll_beta: f64,
    pub cn_beta: f64,
    pub cy_p: f64,
    pub croll_p: f64,
    pub cn_p: f64,
    pub cy_r: f64,
    pub croll_r: f64,
    pub cn_r: f64,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct ControlDerivative {
    pub surface: usize,
    pub control: usize,
    pub cl: f64,
    pub cd: f64,
    pub cm: f64,
    pub cy: f64,
    pub croll: f64,
    pub cn: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Mode {
    pub name: String,
    pub root: Complex,
    /// Damped frequency, Hz; 0 for a real root.
    pub frequency: f64,
    /// Undamped natural frequency, rad/s.
    pub omega_n: f64,
    pub damping: f64,
    pub time_to_half: Option<f64>,
    pub time_to_double: Option<f64>,
}

impl Mode {
    fn new(name: &str, root: Complex) -> Mode {
        let wn = root.abs();
        let t = |x: f64| std::f64::consts::LN_2 / x;
        Mode {
            name: name.into(),
            root,
            frequency: root.im.abs() / std::f64::consts::TAU,
            omega_n: wn,
            damping: if wn > 0.0 { -root.re / wn } else { 0.0 },
            time_to_half: (root.re < 0.0).then(|| t(-root.re)),
            time_to_double: (root.re > 0.0).then(|| t(root.re)),
        }
    }
}

/// x' = A x + B u. Longitudinal state: speed change, w (down, m/s), pitch rate, pitch angle.
/// Lateral: v (to starboard, m/s), roll rate, yaw rate, bank. SI units and radians; `b` has
/// one column per control in the order of `Stability::controls`.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct System {
    pub a: [[f64; 4]; 4],
    pub b: Vec<[f64; 4]>,
}

impl System {
    /// Exact response of the linear system from `x0` with a constant step of control
    /// `step.0` by `step.1` degrees. Returns (time, state).
    pub fn response(&self, x0: [f64; 4], step: Option<(usize, f64)>, dt: f64, duration: f64) -> Vec<(f64, [f64; 4])> {
        if !(dt > 0.0 && duration >= 0.0 && duration / dt < 1e6) || x0.iter().any(|x| !x.is_finite()) {
            return Vec::new();
        }
        let mut m = [0.0; 25];
        for i in 0..4 {
            for j in 0..4 {
                m[i * 5 + j] = self.a[i][j] * dt;
            }
            if let Some((c, deg)) = step
                && let Some(b) = self.b.get(c)
            {
                m[i * 5 + 4] = b[i] * deg.to_radians() * dt;
            }
        }
        let phi = expm(5, &m);
        let mut x = x0;
        let mut out = vec![(0.0, x)];
        for k in 1..=(duration / dt).round() as usize {
            x = std::array::from_fn(|i| (0..4).map(|j| phi[i * 5 + j] * x[j]).sum::<f64>() + phi[i * 5 + 4]);
            out.push((k as f64 * dt, x));
        }
        out
    }

    fn roots(&self) -> Vec<Complex> {
        let flat: Vec<f64> = self.a.iter().flatten().copied().collect();
        eigenvalues(4, &flat)
    }
}

/// One entry per real root or conjugate pair (positive imaginary part), fastest first.
fn distinct(roots: Vec<Complex>) -> Vec<Complex> {
    let mut r: Vec<Complex> = roots.into_iter().filter(|e| e.im >= 0.0).collect();
    r.sort_by(|a, b| b.abs().total_cmp(&a.abs()));
    r
}

fn longitudinal_modes(roots: Vec<Complex>) -> Vec<Mode> {
    let r = distinct(roots);
    // The two fastest roots make the short period, as a pair or split into two real ones.
    let mut taken = 0;
    r.into_iter()
        .map(|e| {
            let name = if taken < 2 { "short period" } else { "phugoid" };
            taken += if e.im > 0.0 { 2 } else { 1 };
            Mode::new(name, e)
        })
        .collect()
}

fn lateral_modes(roots: Vec<Complex>) -> Vec<Mode> {
    let r = distinct(roots);
    let reals = r.iter().filter(|e| e.im == 0.0).count();
    let mut seen = 0;
    r.into_iter()
        .map(|e| {
            let name = if e.im > 0.0 {
                if reals >= 2 { "dutch roll" } else { "coupled roll-spiral" }
            } else {
                seen += 1;
                if seen == 1 && reals > 1 { "roll" } else { "spiral" }
            };
            Mode::new(name, e)
        })
        .collect()
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Stability {
    pub flight: Flight,
    pub derivatives: Derivatives,
    /// (surface, control index) of every control, matching `System::b`.
    pub controls: Vec<ControlDerivative>,
    pub longitudinal: System,
    pub lateral: System,
    pub modes: Vec<Mode>,
}

/// Forces (x forward, y starboard, z down) and moments (roll, pitch, yaw) about the centre
/// of gravity in the stability axes of the trimmed angle, plus lift and drag coefficients.
#[derive(Clone, Copy)]
struct Loads {
    f: V3,
    m: V3,
    cl: f64,
    cd: f64,
}

/// Derivatives and modes about `f`, which should be a trimmed level flight (`trim`), with
/// the plane carrying the trim deflection.
pub fn stability(plane: &Airplane, sections: &[&dyn Sections], f: &Flight, o: &Options) -> Result<Stability, String> {
    plane.check()?;
    f.check()?;
    let mass: Mass = plane.mass.ok_or("stability needs a mass")?;
    let f = Flight { beta: 0.0, rates: [0.0; 3], ..*f };
    let (s, c) = f.alpha.to_radians().sin_cos();
    let axes: [V3; 3] = [[-c, -s, 0.0], [0.0, 0.0, 1.0], [s, -c, 0.0]];
    let loads = |p: &Airplane, r: VlmResult| {
        let m = add(r.moment, cross(sub(p.reference.point, p.cg()), r.force));
        Loads {
            f: axes.map(|a| dot(r.force, a)),
            // Moments turn the other way round than the axis vectors read in geometry axes.
            m: axes.map(|a| -dot(m, a)),
            cl: r.coef.cl,
            cd: r.coef.cd,
        }
    };
    let lat = Lattice::new(plane, o)?;
    let base: Factor = lat.factorize(&f)?;

    let v = f.speed;
    let r = plane.reference;
    let da = 0.5f64.to_radians();
    let du = 0.01 * v;
    let p_rate = 0.01 * v / r.span;
    let q_rate = 0.01 * v / r.chord;
    // Rates given in stability axes, turned into body axes.
    let body = |p: f64, q: f64, rr: f64| [p * c - rr * s, q, p * s + rr * c];
    // 0 alpha, 1 speed, 2 q, 3 beta, 4 p, 5 r
    let cases: Vec<Flight> = (0..6)
        .flat_map(|k| [-1.0, 1.0].map(|sg| {
            let mut x = f;
            match k {
                0 => x.alpha += sg * 0.5,
                1 => x.speed += sg * du,
                2 => x.rates = body(0.0, sg * q_rate, 0.0),
                3 => x.beta = sg * 0.5,
                4 => x.rates = body(sg * p_rate, 0.0, 0.0),
                _ => x.rates = body(0.0, 0.0, sg * p_rate),
            }
            x
        }))
        .collect();
    let solved: Vec<Loads> = cases
        .par_iter()
        .enumerate()
        .map(|(i, x)| {
            let res = match i / 2 {
                // Pitch and speed keep the wake and the symmetry of the trim state.
                1 | 2 => lat.solve_with(&base, x, sections)?,
                _ => lat.solve_with(&lat.factorize(x)?, x, sections)?,
            };
            Ok(loads(plane, res))
        })
        .collect::<Result<_, String>>()?;
    let diff = |k: usize, step: f64| {
        let (a, b) = (solved[2 * k], solved[2 * k + 1]);
        let d = |x: f64, y: f64| (y - x) / (2.0 * step);
        Loads {
            f: std::array::from_fn(|i| d(a.f[i], b.f[i])),
            m: std::array::from_fn(|i| d(a.m[i], b.m[i])),
            cl: d(a.cl, b.cl),
            cd: d(a.cd, b.cd),
        }
    };
    let al = diff(0, da);
    let sp = diff(1, du);
    let q = diff(2, q_rate);
    let be = diff(3, da);
    let p = diff(4, p_rate);
    let yr = diff(5, p_rate);

    let mut ids = Vec::new();
    for (i, sf) in plane.surfaces.iter().enumerate() {
        ids.extend((0..sf.control.len()).map(|j| (i, j)));
    }
    let ctl: Vec<Loads> = ids
        .par_iter()
        .map(|&id| {
            let at = |d: f64| -> Result<Loads, String> {
                let pl = deflected(plane, id, d)?;
                let res = solve(&pl, sections, &f, o)?;
                Ok(loads(&pl, res))
            };
            let (a, b) = (at(-0.5)?, at(0.5)?);
            let d = |x: f64, y: f64| (y - x) / (2.0 * da);
            Ok(Loads {
                f: std::array::from_fn(|i| d(a.f[i], b.f[i])),
                m: std::array::from_fn(|i| d(a.m[i], b.m[i])),
                cl: d(a.cl, b.cl),
                cd: d(a.cd, b.cd),
            })
        })
        .collect::<Result<_, String>>()?;

    let qs = 0.5 * f.rho * v * v * r.area;
    let (b2, c2) = (r.span / (2.0 * v), r.chord / (2.0 * v));
    let derivatives = Derivatives {
        cl_alpha: al.cl,
        cd_alpha: al.cd,
        cm_alpha: al.m[1] / (qs * r.chord),
        cl_q: q.cl / c2,
        cm_q: q.m[1] / (qs * r.chord * c2),
        cy_beta: be.f[1] / qs,
        croll_beta: be.m[0] / (qs * r.span),
        cn_beta: be.m[2] / (qs * r.span),
        cy_p: p.f[1] / (qs * b2),
        croll_p: p.m[0] / (qs * r.span * b2),
        cn_p: p.m[2] / (qs * r.span * b2),
        cy_r: yr.f[1] / (qs * b2),
        croll_r: yr.m[0] / (qs * r.span * b2),
        cn_r: yr.m[2] / (qs * r.span * b2),
    };
    let controls: Vec<ControlDerivative> = ids
        .iter()
        .zip(&ctl)
        .map(|(&(surface, control), l)| ControlDerivative {
            surface,
            control,
            cl: l.cl,
            cd: l.cd,
            cm: l.m[1] / (qs * r.chord),
            cy: l.f[1] / qs,
            croll: l.m[0] / (qs * r.span),
            cn: l.m[2] / (qs * r.span),
        })
        .collect();

    // Inertia from body to stability axes.
    let m = mass.mass;
    let (s2, c2a) = (2.0 * s * c, c * c - s * s);
    let ix = mass.ixx * c * c + mass.izz * s * s - mass.ixz * s2;
    let iz = mass.ixx * s * s + mass.izz * c * c + mass.ixz * s2;
    let ixz = mass.ixz * c2a + 0.5 * (mass.ixx - mass.izz) * s2;
    let iy = mass.iyy;
    let det = ix * iz - ixz * ixz;
    let roll_yaw = |l: f64, n: f64| ((iz * l + ixz * n) / det, (ixz * l + ix * n) / det);

    let longitudinal = System {
        a: [
            [sp.f[0] / m, al.f[0] / v / m, q.f[0] / m, -GRAVITY],
            [sp.f[2] / m, al.f[2] / v / m, q.f[2] / m + v, 0.0],
            [sp.m[1] / iy, al.m[1] / v / iy, q.m[1] / iy, 0.0],
            [0.0, 0.0, 1.0, 0.0],
        ],
        b: ctl.iter().map(|l| [l.f[0] / m, l.f[2] / m, l.m[1] / iy, 0.0]).collect(),
    };
    let (lv, nv) = roll_yaw(be.m[0] / v, be.m[2] / v);
    let (lp, np) = roll_yaw(p.m[0], p.m[2]);
    let (lr, nr) = roll_yaw(yr.m[0], yr.m[2]);
    let lateral = System {
        a: [
            [be.f[1] / v / m, p.f[1] / m, yr.f[1] / m - v, GRAVITY],
            [lv, lp, lr, 0.0],
            [nv, np, nr, 0.0],
            [0.0, 1.0, 0.0, 0.0],
        ],
        b: ctl
            .iter()
            .map(|l| {
                let (a, b) = roll_yaw(l.m[0], l.m[2]);
                [l.f[1] / m, a, b, 0.0]
            })
            .collect(),
    };
    let mut modes = longitudinal_modes(longitudinal.roots());
    modes.extend(lateral_modes(lateral.roots()));
    Ok(Stability { flight: f, derivatives, controls, longitudinal, lateral, modes })
}
