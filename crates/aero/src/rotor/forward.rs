//! A rotor in edgewise flow: blade elements around the azimuth, momentum inflow after Glauert
//! with a linear gradient after Drees, rigid blades that flap on a hinge.
//!
//! Follows Johnson, Helicopter Theory, and Leishman, Principles of Helicopter
//! Aerodynamics; signs of the angles as in the NACA reports:
//! pitch = collective + twist - A1 cos(psi) - B1 sin(psi), flapping = a0 - a1 cos(psi) - b1 sin(psi).
//! Small flapping and inflow angles are used where these theories use them, the section
//! angles are exact, so reversed flow is included.

use super::axial::coefficients;
use super::{Air, Corrections, Element, LOCK_SLOPE, Rotor, Section};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

const GRAVITY: f64 = 9.80665;

/// Blade angles in degrees.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Controls {
    pub collective: f64,
    /// A1: lowers the blade over the tail.
    pub lateral: f64,
    /// B1: lowers the advancing blade; stick forward is positive.
    pub longitudinal: f64,
}

/// Degrees; a1 tilts the disc back, b1 towards the advancing side.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Flapping {
    pub coning: f64,
    pub back: f64,
    pub side: f64,
}

/// What is given and what is looked for.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Aim {
    /// Blade angles are given, the disc tilts freely.
    Controls(Controls),
    /// Collective is given, the cyclic keeps the disc square to the shaft.
    Level { collective: f64 },
    /// Thrust along the shaft in newtons is given; collective and cyclic are found, with the
    /// disc square to the shaft.
    Thrust(f64),
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Forward {
    pub speed: f64,
    /// Angle of the disc plane to the wind, degrees, nose up. A helicopter flies at negative
    /// angles, an autogyro at positive ones. In a climb the climb angle comes off it.
    pub alpha: f64,
    pub rpm: f64,
    pub aim: Aim,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ForwardOptions {
    pub elements: usize,
    pub azimuths: usize,
    /// Induced power over that of even inflow. Momentum theory with a linear gradient misses
    /// the losses of tip vortices; 1.15 is Leishman's usual figure. `Helicopter` takes the
    /// value from the blade element solution of the same rotor in hover instead.
    pub induced: f64,
    pub corrections: Corrections,
    /// Fill `ForwardResult::disc`.
    pub map: bool,
}

impl Default for ForwardOptions {
    fn default() -> Self {
        ForwardOptions { elements: 24, azimuths: 36, induced: 1.15, corrections: Corrections::default(), map: false }
    }
}

/// A place on the disc, for drawing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Cell {
    pub r: f64,
    /// Degrees from the tail in the direction of rotation.
    pub azimuth: f64,
    pub alpha: f64,
    pub cl: f64,
    pub mach: f64,
    /// Thrust per metre of one blade.
    pub thrust: f64,
    /// Force against the rotation per metre of one blade.
    pub drag: f64,
    pub stalled: bool,
    pub reversed: bool,
}

/// Parts of the shaft power; they add up to it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ForwardPower {
    pub induced: f64,
    pub profile: f64,
    /// Work of the rotor's own forces on the wind: overcoming the drag of the rest, and climb.
    pub parasite: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ForwardResult {
    pub controls: Controls,
    pub flapping: Flapping,
    /// Along the shaft, rearward in the disc plane, towards the advancing side.
    pub thrust: f64,
    pub rear: f64,
    pub side: f64,
    /// Across and along the wind.
    pub lift: f64,
    pub drag: f64,
    pub torque: f64,
    pub power: f64,
    pub split: ForwardPower,
    /// Thrust and power over rho A (Omega R)^2 and (Omega R)^3.
    pub ct: f64,
    pub cp: f64,
    pub solidity: f64,
    /// Speed in the disc plane over the tip speed.
    pub advance: f64,
    /// Mean induced speed.
    pub induced: f64,
    pub advancing_mach: f64,
    /// Highest excess of the local Mach number over drag divergence; above zero the power is
    /// too good.
    pub mach_excess: f64,
    /// Share of the disc that is stalled, without the region of reversed flow.
    pub stalled: f64,
    /// Share of the outer half of the retreating sector (210 to 330 degrees) that is stalled.
    pub retreating: f64,
    pub disc: Vec<Cell>,
}

impl ForwardResult {
    /// Lift over the drag that stands for the induced and profile power.
    pub fn lift_drag(&self, speed: f64) -> f64 {
        self.lift * speed / (self.split.induced + self.split.profile).max(1e-9)
    }

    /// Retreating blade stall: more than a tenth of the sector that counts.
    pub fn stall_warning(&self) -> bool {
        self.retreating > 0.1
    }
}

struct Work<'a> {
    elements: Vec<Element>,
    sections: &'a [Section],
    air: &'a Air,
    o: &'a ForwardOptions,
    rotor: &'a Rotor,
    tip: f64,
    /// Wind along the disc (from the nose) and through it (downwards), over the tip speed.
    along: f64,
    through: f64,
    solidity: f64,
    /// Sine and cosine of the azimuths.
    around: Vec<(f64, f64)>,
}

/// Radians.
#[derive(Clone, Copy, Default)]
struct Motion {
    inflow: f64,
    collective: f64,
    pitch: [f64; 2],
    coning: f64,
    flap: [f64; 2],
}

/// Averages around the azimuth in units of rho A (Omega R)^n.
#[derive(Clone, Copy, Default)]
struct Sums {
    ct: f64,
    ch: f64,
    cy: f64,
    cq: f64,
    induced: f64,
    profile: f64,
    /// Flap moment of one blade over rho (Omega R)^2 R^3: mean, cosine and sine part.
    moment: [f64; 3],
}

impl Work<'_> {
    /// Drees' gradient of the induced flow (in Leishman's form).
    fn gradient(&self, inflow: f64) -> (f64, f64) {
        let mu = self.along;
        let through = (self.through + inflow).abs();
        let total = mu.hypot(through);
        if total < 1e-9 || mu < 1e-9 {
            return (0.0, 0.0);
        }
        let (sin, cos) = (mu / total, through / total);
        (4.0 / 3.0 * (1.0 - cos - 1.8 * mu * mu) / sin, -2.0 * mu)
    }

    fn sums(&self, m: &Motion, ct: f64, mut map: Option<&mut Vec<Cell>>) -> Sums {
        let mut out = Sums::default();
        let blades = self.rotor.blades as f64;
        let radius = self.rotor.radius;
        let hinge = self.rotor.flap.hinge;
        let mu = self.along;
        let (kx, ky) = self.gradient(m.inflow);
        // Prandtl's tip loss as a shorter blade (in Leishman's approximation).
        let lifting = 1.0 - ct.max(0.0).sqrt() / blades;
        let share = 1.0 / self.around.len() as f64;
        for &(s, c) in &self.around {
            let flap = m.coning + m.flap[0] * c + m.flap[1] * s;
            let rate = -m.flap[0] * s + m.flap[1] * c;
            let pitch = m.collective + m.pitch[0] * c + m.pitch[1] * s;
            let (mut moment, mut thrust, mut x_force, mut r_force) = (0.0, 0.0, 0.0, 0.0);
            for e in &self.elements {
                let (x, dx) = (e.r / radius, e.dr / radius);
                let arm = (x - hinge).max(0.0);
                let ut = x + mu * s;
                let ur = mu * c;
                let vi = m.inflow * (1.0 + kx * x * c + ky * x * s);
                let up = self.through + vi + arm * rate + ur * flap;
                let w = ut.hypot(up);
                let all = w.hypot(ur);
                let phi = up.atan2(ut);
                let q = coefficients(e, self.sections, pitch + e.twist - phi, w * self.tip, self.air, &self.o.corrections);
                let kept = ((lifting - (x - 0.5 * dx)) / dx).clamp(0.0, 1.0);
                // Lift stands across the flow in the plane of the section. Drag points along
                // the whole flow, so a yawed blade also drags outwards (Johnson).
                let k = 0.5 * e.chord * dx / radius;
                let (lift, drag) = (k * q.cl * kept * w, k * q.cd * all);
                let fz = lift * ut - drag * up;
                let fx = lift * up + drag * ut;
                thrust += fz;
                x_force += fx;
                r_force += drag * ur - fz * flap;
                out.cq += fx * x * share;
                out.induced += fz * vi * share;
                out.profile += drag * all * all * share;
                moment += fz * arm;
                if let Some(map) = map.as_deref_mut() {
                    map.push(Cell {
                        r: x,
                        azimuth: s.atan2(c).to_degrees().rem_euclid(360.0),
                        alpha: (pitch + e.twist - phi + PI).rem_euclid(TAU).to_degrees() - 180.0,
                        cl: q.cl,
                        mach: w * self.tip / self.air.sound,
                        thrust: fz / dx * self.air.rho * self.tip * self.tip * radius,
                        drag: fx / dx * self.air.rho * self.tip * self.tip * radius,
                        stalled: q.stalled && ut > 0.0,
                        reversed: ut <= 0.0,
                    });
                }
            }
            out.ct += thrust * share;
            out.ch += (x_force * s + r_force * c) * share;
            out.cy += (r_force * s - x_force * c) * share;
            for (m, f) in out.moment.iter_mut().zip([1.0, 2.0 * c, 2.0 * s]) {
                *m += moment * f * share;
            }
        }
        // From blade loads over rho (Omega R)^2 R^2 to disc coefficients of all blades.
        for x in [&mut out.ct, &mut out.ch, &mut out.cy, &mut out.cq, &mut out.induced, &mut out.profile] {
            *x *= blades / PI;
        }
        out
    }
}

/// Unknowns: induced flow, coning, two harmonics (of flapping or of pitch), collective.
const SIZE: usize = 5;

fn solve(mut a: [[f64; SIZE]; SIZE], mut b: [f64; SIZE], n: usize) -> Option<[f64; SIZE]> {
    for i in 0..n {
        let p = (i..n).max_by(|&p, &q| a[p][i].abs().total_cmp(&a[q][i].abs()))?;
        if a[p][i].abs() < 1e-14 {
            return None;
        }
        a.swap(i, p);
        b.swap(i, p);
        for r in i + 1..n {
            let f = a[r][i] / a[i][i];
            let pivot = a[i];
            for (x, y) in a[r][i..n].iter_mut().zip(&pivot[i..n]) {
                *x -= f * y;
            }
            b[r] -= f * b[i];
        }
    }
    for i in (0..n).rev() {
        let rest: f64 = (i + 1..n).map(|k| a[i][k] * b[k]).sum();
        b[i] = (b[i] - rest) / a[i][i];
    }
    Some(b)
}

/// One steady flight state.
pub fn forward(rotor: &Rotor, sections: &[Section], air: &Air, at: &Forward, o: &ForwardOptions) -> Result<ForwardResult, String> {
    rotor.check_with(sections, air)?;
    let fine = at.speed >= 0.0 && at.speed.is_finite() && at.rpm > 0.0 && at.rpm.is_finite() && at.alpha.abs() <= 90.0;
    if !fine || !(4..=200).contains(&o.elements) || !(8..=720).contains(&o.azimuths) || !(o.induced > 0.0 && o.induced < 5.0) {
        return Err("invalid flight state or options".into());
    }
    let omega = at.rpm * PI / 30.0;
    let tip = omega * rotor.radius;
    let (sin, cos) = at.alpha.to_radians().sin_cos();
    let solidity = rotor.solidity();
    let work = Work {
        elements: rotor.elements(o.elements),
        sections,
        air,
        o,
        rotor,
        tip,
        along: at.speed * cos / tip,
        through: -at.speed * sin / tip,
        solidity,
        around: (0..o.azimuths).map(|i| ((i as f64 + 0.5) * TAU / o.azimuths as f64).sin_cos()).collect(),
    };
    let unit = air.rho * rotor.disc_area() * tip * tip;
    let hinge = rotor.flap.hinge;
    // Even blade: static over second moment about the hinge is 1.5 / (R (1 - e)).
    let stiffness = 1.0 + 1.5 * hinge / (1.0 - hinge);
    let weight = 1.5 * GRAVITY / (rotor.radius * (1.0 - hinge) * omega * omega);
    let gain = air.rho / 1.225 * rotor.flap.lock * rotor.radius / (LOCK_SLOPE * rotor.at(0.75).0);
    let (n, target, given) = match at.aim {
        Aim::Controls(c) => (4, 0.0, c),
        Aim::Level { collective } => (4, 0.0, Controls { collective, ..Default::default() }),
        Aim::Thrust(t) => (5, t / unit, Controls::default()),
    };
    if ![target, given.collective, given.lateral, given.longitudinal].iter().all(|x| x.is_finite()) {
        return Err("invalid thrust or controls".into());
    }
    let free = matches!(at.aim, Aim::Controls(_));
    let motion = |y: &[f64; SIZE]| {
        let collective = if n == 5 { y[4] } else { given.collective.to_radians() };
        let held = [-given.lateral.to_radians(), -given.longitudinal.to_radians()];
        let (pitch, flap) = if free { (held, [y[2], y[3]]) } else { ([y[2], y[3]], [0.0; 2]) };
        Motion { inflow: y[0], collective, pitch, coning: y[1], flap }
    };
    // Glauert's momentum equation, the flapping equation in three harmonics, the thrust.
    // Momentum theory gives the thrust for the tip loss, so nothing has to be iterated apart.
    let miss = |y: &[f64; SIZE]| {
        let m = motion(y);
        let flow = work.along.hypot(work.through + m.inflow);
        let momentum = 2.0 * m.inflow * flow / o.induced;
        let s = work.sums(&m, momentum, None);
        [
            (momentum - s.ct) / work.solidity,
            stiffness * m.coning - gain * s.moment[0] + weight,
            (stiffness - 1.0) * m.flap[0] - gain * s.moment[1],
            (stiffness - 1.0) * m.flap[1] - gain * s.moment[2],
            (s.ct - target) / work.solidity,
        ]
    };
    let size = |r: &[f64; SIZE]| r[..n].iter().map(|x| x * x).sum::<f64>().sqrt();
    // Start from thin blades: thrust from pitch in hover, or the wanted thrust.
    let (_, middle) = rotor.at(0.75);
    let guess = if n == 5 { target } else { solidity * (0.9 * (given.collective + middle).to_radians() + 0.6 * work.along * sin) };
    let flow = (0.5 * guess.abs()).sqrt();
    let start = guess / (2.0 * work.along.hypot(flow)).max(1e-3);
    let pitch = 6.0 * guess / (solidity * LOCK_SLOPE) + 1.5 * (start + work.through) - middle.to_radians();
    let mut y = [start, 0.05, 0.0, 0.0, pitch];
    let mut r = miss(&y);
    let mut best = size(&r);
    for _ in 0..60 {
        if best < 1e-9 {
            break;
        }
        let mut a = [[0.0; SIZE]; SIZE];
        for k in 0..n {
            const STEP: f64 = 1e-5;
            let mut z = y;
            z[k] += STEP;
            let q = miss(&z);
            for i in 0..n {
                a[i][k] = (q[i] - r[i]) / STEP;
            }
        }
        let Some(d) = solve(a, r, n) else { break };
        let longest = d[..n].iter().fold(0.0f64, |m, x| m.max(x.abs()));
        let mut part = (0.15 / longest).min(1.0);
        let mut moved = false;
        for _ in 0..12 {
            let mut z = y;
            for k in 0..n {
                z[k] -= part * d[k];
            }
            let q = miss(&z);
            let now = size(&q);
            if now < best {
                (y, r, best, moved) = (z, q, now, true);
                break;
            }
            part *= 0.5;
        }
        if !moved {
            break;
        }
    }
    if !(best < 1e-5) {
        return Err(match at.aim {
            Aim::Thrust(_) => "no trim: the blades stall before they carry this thrust".into(),
            _ => "the flapping motion did not settle; the rotor is far beyond stall".into(),
        });
    }
    let m = motion(&y);
    let ct = 2.0 * m.inflow * work.along.hypot(work.through + m.inflow) / o.induced;
    let mut disc = Vec::with_capacity(o.elements * o.azimuths);
    let s = work.sums(&m, ct, Some(&mut disc));
    let share = |keep: &dyn Fn(&Cell) -> bool| {
        let (mut all, mut stalled) = (0.0, 0.0);
        for (i, cell) in disc.iter().enumerate() {
            if !cell.reversed && keep(cell) {
                let area = cell.r * work.elements[i % o.elements].dr;
                all += area;
                stalled += if cell.stalled { area } else { 0.0 };
            }
        }
        stalled / f64::max(all, 1e-12)
    };
    let (stalled, retreating) = (share(&|_| true), share(&|c| c.r > 0.5 && (210.0..=330.0).contains(&c.azimuth)));
    let excess = |(i, c): (usize, &Cell)| {
        let section = &sections[work.elements[i % o.elements].section[0]];
        if section.thickness > 0.0 { c.mach - section.divergence(c.cl) } else { -1.0 }
    };
    let power = unit * tip;
    let mut out = ForwardResult {
        controls: Controls { collective: m.collective.to_degrees(), lateral: -m.pitch[0].to_degrees(), longitudinal: -m.pitch[1].to_degrees() },
        flapping: Flapping { coning: m.coning.to_degrees(), back: -m.flap[0].to_degrees(), side: -m.flap[1].to_degrees() },
        thrust: s.ct * unit,
        rear: s.ch * unit,
        side: s.cy * unit,
        torque: s.cq * unit * rotor.radius,
        power: s.cq * power,
        split: ForwardPower {
            induced: s.induced * power,
            profile: s.profile * power,
            parasite: (s.ct * work.through - s.ch * work.along) * power,
        },
        ct: s.ct,
        cp: s.cq,
        solidity,
        advance: work.along,
        induced: m.inflow * tip,
        advancing_mach: (tip + at.speed * cos) / air.sound,
        mach_excess: disc.iter().enumerate().map(excess).fold(-1.0, f64::max),
        stalled,
        retreating,
        ..Default::default()
    };
    out.lift = out.thrust * cos - out.rear * sin;
    out.drag = out.thrust * sin + out.rear * cos;
    if o.map {
        out.disc = disc;
    }
    Ok(out)
}
