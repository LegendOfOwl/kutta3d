//! Flow along the axis: blade element momentum theory for propellers, climb, hover, descent
//! and windmills.
//!
//! Every ring is solved for its inflow angle alone, the idea of S. A. Ning, "A simple solution
//! method for the blade element momentum equations with guaranteed convergence", Wind Energy 17
//! (2014). The equations are written here for a rotor that may also stand still in the air:
//! both the axial speed V and the blade speed U follow from the angle as multiples of the
//! resulting speed W, and the residual V/W * U - U/W * V has no pole at V = 0.

use super::{Air, Corrections, Element, Rotor, Section};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::f64::consts::{FRAC_PI_2, PI};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxialOptions {
    pub elements: usize,
    pub tip_loss: bool,
    pub root_loss: bool,
    /// Rotation of the wake.
    pub swirl: bool,
    pub corrections: Corrections,
    /// Factor on the induced velocity, below 1 near the ground.
    pub induced: f64,
}

impl Default for AxialOptions {
    fn default() -> Self {
        AxialOptions { elements: 30, tip_loss: true, root_loss: true, swirl: true, corrections: Corrections::default(), induced: 1.0 }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Axial {
    /// Along the axis against the thrust: flight speed of a propeller, climb of a rotor.
    /// Negative in descent.
    pub speed: f64,
    pub rpm: f64,
    /// Added to the twist of the whole blade, degrees.
    pub collective: f64,
}

/// What the rotor does to the air.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum State {
    /// Thrust along the motion or in still air.
    #[default]
    Propeller,
    /// Thrust against the motion with power still going in.
    Brake,
    /// The air drives the rotor.
    Windmill,
    /// Descent into the own wake. The flow is unsteady; numbers are only a guide.
    VortexRing,
}

/// One ring. Forces and torque are those of all blades per metre of radius.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Ring {
    /// Share of the radius.
    pub r: f64,
    pub chord: f64,
    /// Chord to the plane of rotation, inflow angle, angle of attack; degrees.
    pub pitch: f64,
    pub inflow: f64,
    pub alpha: f64,
    pub cl: f64,
    pub cd: f64,
    pub re: f64,
    pub mach: f64,
    /// Resulting speed at the section.
    pub speed: f64,
    /// Induced speeds at the blade: along the axis, and around it with the rotation.
    pub induced: f64,
    pub swirl: f64,
    /// Prandtl's factor of tip and root.
    pub loss: f64,
    pub thrust: f64,
    pub torque: f64,
    pub stalled: bool,
    /// False if no inflow angle satisfied the equations; the ring then carries nothing.
    pub solved: bool,
}

/// Where the power goes. The parts add up to the shaft power.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AxialPower {
    /// Thrust times speed.
    pub useful: f64,
    pub induced: f64,
    pub swirl: f64,
    pub profile: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AxialResult {
    pub operating: Axial,
    pub state: State,
    pub thrust: f64,
    pub torque: f64,
    pub power: f64,
    pub split: AxialPower,
    /// Propeller coefficients: over rho n^2 D^4, rho n^2 D^5 and rho n^3 D^5.
    pub ct: f64,
    pub cq: f64,
    pub cp: f64,
    /// Advance ratio V/nD.
    pub j: f64,
    /// Useful over shaft power, for a propeller that pulls in the direction of motion.
    pub efficiency: Option<f64>,
    /// Rotor coefficients over the tip speed: rho A (Omega R)^2, and with (Omega R)^3. The
    /// torque coefficient of a rotor equals its power coefficient.
    pub rotor_ct: f64,
    pub rotor_cp: f64,
    /// Ideal over real power in hover.
    pub figure_of_merit: Option<f64>,
    /// Mean induced speed, weighted with the thrust.
    pub induced: f64,
    pub tip_mach: f64,
    /// Highest excess of the local Mach number over drag divergence; above zero the numbers
    /// are too good.
    pub mach_excess: f64,
    pub rings: Vec<Ring>,
}

impl AxialResult {
    /// Share of the blade length that is stalled.
    pub fn stalled_share(&self) -> f64 {
        let part = |w: &[Ring]| if w[0].stalled || w[1].stalled { w[1].r - w[0].r } else { 0.0 };
        let length = self.rings.last().map_or(0.0, |l| l.r) - self.rings.first().map_or(0.0, |f| f.r);
        self.rings.windows(2).map(part).sum::<f64>() / length.max(1e-9)
    }
}

/// Buhl's curve for the thrust coefficient of a heavily loaded ring (NREL/TP-500-36834, 2005):
/// it leaves momentum theory at a = 0.4 and reaches 2 at a = 1.
fn buhl(a: f64, f: f64) -> f64 {
    8.0 / 9.0 + (4.0 * f - 40.0 / 9.0) * a + (50.0 / 9.0 - 4.0 * f) * a * a
}

/// Axial flow over W, and induced flow over W, for a ring with inflow angle phi: s is its
/// sine, and `load` = solidity * cn / 4.
///
/// Momentum theory gives the induced flow as load / (F |s|). It fails where the induced flow
/// comes near the opposite of the axial speed; there a = -induced / axial solves
/// 4 |load| (1 - a)^2 / s^2 = Buhl(a) instead. For a > 1, where the flow through the disc has
/// turned round (descent close to hover), F times Buhl's curve for F = 1 is followed until
/// momentum theory for the turned flow, 4 F a (a - 1), exceeds it (a = 1.67, or a descent at
/// 0.94 times the induced speed of hover). At a = 1 the inflow angle is 0 and F is 1, so the
/// parts join.
fn axial_flow(s: f64, load: f64, f: f64) -> (f64, f64) {
    let size = s.abs().max(1e-7);
    let induced = load / (f * size);
    // Loading in units of momentum theory, positive if the induced flow opposes the disc flow.
    let kappa = if s >= 0.0 { -induced } else { induced } / size;
    if kappa > -1.0 && kappa <= 2.0 / 3.0 {
        return (s - induced, induced);
    }
    let (q, side, f) = if kappa > 0.0 { (4.0 * f * kappa, 1.0, f) } else { (-4.0 * kappa, -1.0, 1.0) };
    if side < 0.0 {
        let a = kappa / (kappa + 1.0);
        if !a.is_finite() || 4.0 * a * (a - 1.0) >= buhl(a, 1.0) {
            return (s - induced, induced);
        }
    }
    // q (1 - a)^2 = c0 + c1 a + c2 a^2; with a = 1 - side * e the root e > 0 is the smaller one
    // in size, written without cancellation.
    let (c1, c2) = (4.0 * f - 40.0 / 9.0, 50.0 / 9.0 - 4.0 * f);
    let (qa, qb, qc) = (q - c2, side * (c1 + 2.0 * c2), -2.0);
    let root = (qb * qb - 4.0 * qa * qc).max(0.0).sqrt();
    let e = if qb + root > 0.0 { -2.0 * qc / (qb + root) } else { (-qb + root) / (2.0 * qa) };
    let a = 1.0 - side * e;
    // The disc flow is (1 - a) times the axial flow.
    let axial = if s >= 0.0 { side } else { -side } * size / e;
    (axial, -a * axial)
}

struct Work<'a> {
    e: Element,
    sections: &'a [Section],
    air: &'a Air,
    o: &'a AxialOptions,
    blades: f64,
    solidity: f64,
    radius: f64,
    root: f64,
    /// Blade angle, radians.
    pitch: f64,
    v: f64,
    u: f64,
}

/// All that follows from an inflow angle.
#[derive(Clone, Copy, Default)]
struct Trial {
    residual: f64,
    cl: f64,
    cd: f64,
    stalled: bool,
    loss: f64,
    axial: f64,
    around: f64,
    induced: f64,
    swirl: f64,
}

impl Work<'_> {
    fn loss(&self, s: f64) -> f64 {
        let s = s.abs().max(1e-7);
        let one = |gap: f64| 2.0 / PI * (-0.5 * self.blades * gap / s).exp().min(1.0).acos();
        let r = self.e.r;
        let tip = if self.o.tip_loss { one((self.radius - r) / r) } else { 1.0 };
        let root = if self.o.root_loss { one((r - self.root) / self.root) } else { 1.0 };
        (tip * root).max(1e-4)
    }

    /// `w` is the speed that sets Reynolds and Mach number.
    fn trial(&self, phi: f64, w: f64) -> Trial {
        let (s, c) = phi.sin_cos();
        let x = coefficients(&self.e, self.sections, self.pitch - phi, w, self.air, &self.o.corrections);
        let (cn, ct) = (x.cl * c - x.cd * s, x.cl * s + x.cd * c);
        let f = self.loss(s);
        let load = 0.25 * self.solidity * cn;
        let (axial, induced) = axial_flow(s, load * self.o.induced, f);
        // The same air takes up thrust and torque.
        let swirl = match self.o.swirl {
            false => 0.0,
            true if cn.abs() > 1e-9 && induced != 0.0 => induced / self.o.induced * ct / cn,
            true => 0.25 * self.solidity * ct / (f * s.abs().max(1e-7)),
        };
        let around = c + swirl;
        Trial { residual: self.v * around - self.u * axial, cl: x.cl, cd: x.cd, stalled: x.stalled, loss: f, axial, around, induced, swirl }
    }

    /// The zero between two angles with residuals of opposite sign (Illinois method).
    fn root(&self, mut a: f64, mut fa: f64, mut b: f64, mut fb: f64, w: f64) -> Option<f64> {
        let size = fa.abs().max(fb.abs());
        let mut last = 0;
        for i in 0..80 {
            // A bisection now and then keeps kinks of the section table from slowing it down.
            let x = if i % 6 == 5 { 0.5 * (a + b) } else { (a * fb - b * fa) / (fb - fa) };
            let y = self.trial(x, w).residual;
            if y == 0.0 || (b - a).abs() < 1e-11 {
                return Some(x);
            }
            if (y > 0.0) == (fa > 0.0) {
                (a, fa) = (x, y);
                if last == 1 {
                    fb *= 0.5;
                }
                last = 1;
            } else {
                (b, fb) = (x, y);
                if last == 2 {
                    fa *= 0.5;
                }
                last = 2;
            }
        }
        // A jump is not a solution.
        (self.trial(0.5 * (a + b), w).residual.abs() < 1e-3 * size).then_some(0.5 * (a + b))
    }

    /// The inflow angle and its solution. Of several, the one with the least stalled section:
    /// this is the branch a rotor reaches from light loading.
    fn solve(&self, w: f64, near: Option<f64>) -> Option<(f64, Trial)> {
        if let Some(phi) = near {
            // Close to a known solution two trials usually suffice to bracket it.
            for d in [2e-3, 2e-2] {
                let (a, b) = (phi - d, phi + d);
                let (fa, fb) = (self.trial(a, w).residual, self.trial(b, w).residual);
                if (fa > 0.0) != (fb > 0.0) && let Some(x) = self.root(a, fa, b, fb, w) {
                    return Some((x, self.trial(x, w)));
                }
            }
        }
        const N: usize = 44;
        let mut best: Option<(f64, Trial)> = None;
        // Finer around zero, where hover and slow climb live. In a steep fall the swirl can take
        // the angle at the root past 90 degrees.
        let angle = |i: usize| {
            let x = 2.0 * i as f64 / N as f64 - 1.0;
            x * (0.3 + 0.7 * x.abs()) * 1.5 * FRAC_PI_2 + 1e-9
        };
        let mut a = angle(0);
        let mut fa = self.trial(a, w).residual;
        for i in 1..=N {
            let b = angle(i);
            let fb = self.trial(b, w).residual;
            if (fa > 0.0) != (fb > 0.0)
                && let Some(x) = self.root(a, fa, b, fb, w)
            {
                let t = self.trial(x, w);
                let better = best.as_ref().is_none_or(|(y, u)| {
                    (t.stalled, (self.pitch - x).abs()) < (u.stalled, (self.pitch - y).abs())
                });
                if better && t.residual.is_finite() && t.around > 0.0 {
                    best = Some((x, t));
                }
            }
            (a, fa) = (b, fb);
        }
        best
    }

    fn ring(&self) -> Ring {
        let e = &self.e;
        let mut w = self.v.hypot(self.u);
        let mut found = self.solve(w, None);
        // Reynolds and Mach number of the resulting speed instead of the undisturbed one.
        for _ in 0..12 {
            let Some((phi, t)) = found else { break };
            let next = speed(self.u, self.v, &t);
            let done = (next / w - 1.0).abs() < 1e-9;
            w = next;
            if done {
                break;
            }
            found = self.solve(w, Some(phi));
        }
        let mut ring = Ring { r: e.r / self.radius, chord: e.chord, pitch: self.pitch.to_degrees(), ..Default::default() };
        let Some((phi, t)) = found else { return ring };
        let w = speed(self.u, self.v, &t);
        let (s, c) = phi.sin_cos();
        let q = 0.5 * self.air.rho * w * w * self.blades * e.chord;
        ring.inflow = phi.to_degrees();
        ring.alpha = (self.pitch - phi).to_degrees();
        (ring.cl, ring.cd, ring.stalled, ring.loss) = (t.cl, t.cd, t.stalled, t.loss);
        (ring.re, ring.mach, ring.speed) = (w * e.chord / self.air.nu, w / self.air.sound, w);
        (ring.induced, ring.swirl) = (t.induced * w, t.swirl * w);
        ring.thrust = q * (t.cl * c - t.cd * s);
        ring.torque = q * (t.cl * s + t.cd * c) * e.r;
        ring.solved = true;
        ring
    }
}

/// Resulting speed: whichever of the two components is the larger one gives it more exactly.
fn speed(u: f64, v: f64, t: &Trial) -> f64 {
    (u * t.around + v * t.axial) / (t.around * t.around + t.axial * t.axial)
}

/// Coefficients of an element. `alpha` in radians.
pub(crate) fn coefficients(e: &Element, sections: &[Section], alpha: f64, w: f64, air: &Air, on: &Corrections) -> super::Coefficients {
    let mut a = alpha.to_degrees();
    if a > 180.0 {
        a -= 360.0;
    } else if a < -180.0 {
        a += 360.0;
    }
    let (re, mach, cr) = (w * e.chord / air.nu, w / air.sound, e.chord / e.r);
    let p = sections[e.section[0]].coefficients(a, re, mach, cr, on);
    if e.section[0] == e.section[1] || e.mix == 0.0 {
        return p;
    }
    let q = sections[e.section[1]].coefficients(a, re, mach, cr, on);
    let mix = |a: f64, b: f64| a + (b - a) * e.mix;
    super::Coefficients { cl: mix(p.cl, q.cl), cd: mix(p.cd, q.cd), stalled: if e.mix < 0.5 { p.stalled } else { q.stalled } }
}

/// One operating point.
pub fn axial(rotor: &Rotor, sections: &[Section], air: &Air, at: &Axial, o: &AxialOptions) -> Result<AxialResult, String> {
    rotor.check_with(sections, air)?;
    if !(at.speed.is_finite() && at.collective.is_finite() && at.rpm > 0.0 && at.rpm.is_finite()) {
        return Err("invalid speed, pitch or rotation; a rotor must turn".into());
    }
    if !(o.induced > 0.0 && o.induced <= 1.0) || !(4..=400).contains(&o.elements) {
        return Err("invalid options".into());
    }
    Ok(run(rotor, &rotor.elements(o.elements), sections, air, at, o))
}

/// Many operating points in parallel.
pub fn sweep(rotor: &Rotor, sections: &[Section], air: &Air, points: &[Axial], o: &AxialOptions) -> Result<Vec<AxialResult>, String> {
    points.par_iter().map(|p| axial(rotor, sections, air, p, o)).collect()
}

fn run(rotor: &Rotor, elements: &[Element], sections: &[Section], air: &Air, at: &Axial, o: &AxialOptions) -> AxialResult {
    let omega = at.rpm * PI / 30.0;
    let blades = rotor.blades as f64;
    let rings: Vec<Ring> = elements
        .iter()
        .map(|e| {
            Work {
                e: *e,
                sections,
                air,
                o,
                blades,
                solidity: blades * e.chord / (2.0 * PI * e.r),
                radius: rotor.radius,
                root: rotor.root * rotor.radius,
                pitch: e.twist + at.collective.to_radians(),
                v: at.speed,
                u: omega * e.r,
            }
            .ring()
        })
        .collect();
    let mut out = AxialResult { operating: *at, mach_excess: -1.0, ..Default::default() };
    for (r, e) in rings.iter().zip(elements) {
        out.thrust += r.thrust * e.dr;
        out.torque += r.torque * e.dr;
        out.split.induced += r.thrust * r.induced * e.dr;
        out.split.swirl += r.torque / e.r * r.swirl * e.dr;
        out.split.profile += 0.5 * air.rho * r.speed.powi(3) * blades * r.chord * r.cd * e.dr;
        let thickness = sections[e.section[0]].thickness;
        if thickness > 0.0 {
            out.mach_excess = out.mach_excess.max(r.mach - sections[e.section[0]].divergence(r.cl));
        }
    }
    out.split.useful = out.thrust * at.speed;
    out.power = out.torque * omega;
    let (n, d) = (at.rpm / 60.0, 2.0 * rotor.radius);
    out.ct = out.thrust / (air.rho * n * n * d.powi(4));
    out.cq = out.torque / (air.rho * n * n * d.powi(5));
    out.cp = 2.0 * PI * out.cq;
    out.j = at.speed / (n * d);
    let tip = omega * rotor.radius;
    let area = rotor.disc_area();
    out.rotor_ct = out.thrust / (air.rho * area * tip * tip);
    out.rotor_cp = out.power / (air.rho * area * tip.powi(3));
    out.tip_mach = tip.hypot(at.speed) / air.sound;
    out.induced = if out.thrust.abs() > 1e-12 { out.split.induced / out.thrust } else { 0.0 };
    out.efficiency = (out.split.useful > 0.0 && out.power > 0.0).then(|| out.split.useful / out.power);
    out.figure_of_merit = (at.speed == 0.0 && out.thrust > 0.0 && out.power > 0.0)
        .then(|| out.thrust * (out.thrust / (2.0 * air.rho * area)).sqrt() / out.power);
    out.state = if out.power < 0.0 {
        State::Windmill
    } else if out.split.useful >= 0.0 {
        State::Propeller
    } else if (at.speed + out.induced) * out.thrust > 0.0 && out.induced.abs() < 2.5 * at.speed.abs() {
        State::VortexRing
    } else {
        State::Brake
    };
    out.rings = rings;
    out
}

/// The collective at which the rotor gives `thrust` newtons, on the attached side.
pub fn axial_trim(rotor: &Rotor, sections: &[Section], air: &Air, speed: f64, rpm: f64, thrust: f64, o: &AxialOptions) -> Result<AxialResult, String> {
    let at = |collective: f64| axial(rotor, sections, air, &Axial { speed, rpm, collective }, o);
    if !thrust.is_finite() {
        return Err("invalid thrust".into());
    }
    // Climb from low pitch in steps until the thrust is passed, then close in.
    let (_, middle) = rotor.at(0.75);
    let mut a = (-8.0 - middle + (speed / (rpm * PI / 30.0 * 0.75 * rotor.radius)).atan().to_degrees(), 0.0);
    a.1 = at(a.0)?.thrust - thrust;
    let mut best = a.1;
    for _ in 0..24 {
        let b = a.0 + 2.0;
        let fb = at(b)?.thrust - thrust;
        if (fb >= 0.0) != (a.1 >= 0.0) {
            let (mut p, mut q) = (a, (b, fb));
            for i in 0..60 {
                let x = if i % 4 == 3 { 0.5 * (p.0 + q.0) } else { (p.0 * q.1 - q.0 * p.1) / (q.1 - p.1) };
                let r = at(x)?;
                let y = r.thrust - thrust;
                if y.abs() < 1e-7 * thrust.abs().max(1e-9) || (q.0 - p.0).abs() < 1e-10 {
                    return Ok(r);
                }
                if (y > 0.0) == (p.1 > 0.0) { p = (x, y) } else { q = (x, y) }
            }
            return at(0.5 * (p.0 + q.0));
        }
        best = best.max(fb);
        a = (b, fb);
    }
    Err(format!("the rotor stalls at {:.4} N, before the wanted {thrust:.4} N", best + thrust))
}
