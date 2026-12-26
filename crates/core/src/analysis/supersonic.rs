//! Simple bodies faster than sound: their outlines for the live flow (`k3d_gas`), what is measured in it, and the exact
//! answers beside that (`k3d_aero::supersonic`).

use k3d_aero::{
    rocket::{Nose, Rocket},
    supersonic as exact,
};
use k3d_gas::{Grid, Outline, Snapshot, Symmetry, depths};
use k3d_geom::profile::Profile;

/// Temperature of the air ahead, 15 degrees Celsius, and its speed of sound in metres per second.
const COLD: f64 = 288.15;
pub const SOUND: f64 = 340.3;

/// Part of the world that is calculated, in lengths: from 0 to `WIDE`, and half or all of this height.
pub const WIDE: f32 = 1.6;
pub const TALL: f32 = 1.4;
/// The part of the height that is worth showing: near the edges a little comes back from there.
pub const SHOWN: f32 = 1.2;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Body {
    Wedge,
    Cone,
    Sphere,
    /// The front of a rocket on a long tube.
    Rocket,
    /// A wing cut through: endless across the picture.
    Section,
}

impl Body {
    pub const ALL: [Body; 5] = [Body::Wedge, Body::Cone, Body::Sphere, Body::Rocket, Body::Section];
}

/// A rocket from its tip to its base, without fins: around an axis there are none.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Whole {
    /// Length over the diameter, and that of the cone that narrows the body to its end.
    pub long: f32,
    pub tail: f32,
    /// Diameter at the end over that of the body.
    pub narrow: f32,
}

/// What is looked at.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Case {
    pub body: Body,
    pub mach: f32,
    /// Half angle of wedge and cone, degrees.
    pub angle: f32,
    pub nose: Nose,
    /// Length of the nose over the diameter.
    pub slender: f32,
    /// Of the section, per cent of the chord, and its angle of attack.
    pub thickness: f32,
    pub alpha: f32,
    /// A section with a round nose (NACA 00xx) in place of the double wedge.
    pub round: bool,
    /// All of the rocket instead of its nose on an endless tube.
    pub whole: Option<Whole>,
}

impl Default for Case {
    fn default() -> Self {
        Case { body: Body::Wedge, mach: 2.0, angle: 12.0, nose: Nose::Ogive, slender: 3.0, thickness: 8.0, alpha: 3.0, round: false, whole: None }
    }
}

/// Below Mach 1.2 the flow around a body is partly slower than sound and needs a far larger picture.
pub const MACHS: std::ops::RangeInclusive<f32> = 1.2..=5.0;

const TIP: f32 = 0.4;
/// Wedge and cone end in a straight body of this half thickness. Without an end a shock that has left the tip would run
/// ahead for ever: nothing would tell it how far.
const THICK: f32 = 0.2;
const BALL: ([f32; 2], f32) = ([0.68, 0.0], 0.17);
const TUBE: f32 = 0.09;
/// Length for a whole rocket, and the least radius that has enough cells: a very slender one runs out of the picture.
const ROOM: f32 = 1.0;
const THIN: f32 = 0.028;
const CHORD: ([f32; 2], f32) = ([0.42, 0.5 * TALL], 0.7);
const AWAY: f32 = 4.0;

impl Case {
    pub fn symmetry(&self) -> Symmetry {
        match self.body {
            Body::Cone | Body::Sphere | Body::Rocket => Symmetry::Round,
            Body::Wedge => Symmetry::Mirrored,
            Body::Section => Symmetry::Open,
        }
    }

    /// `rows` cells for the whole height.
    pub fn grid(&self, rows: u32) -> Grid {
        let dx = TALL / rows as f32;
        let high = if self.symmetry() == Symmetry::Open { rows } else { rows / 2 };
        Grid { n: [(WIDE / dx).round() as u32, high], dx }
    }

    /// Whether another grid is needed for `other`.
    pub fn fits(&self, other: &Case) -> bool {
        self.symmetry() == other.symmetry()
    }

    /// Whether the outline is the same.
    pub fn same_shape(&self, other: &Case) -> bool {
        Case { mach: other.mach, ..*self } == *other
    }

    /// The same shape in front and behind as a real one.
    pub fn of_rocket(r: &Rocket, mach: f32) -> Case {
        let over = |v: f64| (v / r.diameter) as f32;
        let (tail, narrow) = r.tail.map_or((0.0, 1.0), |t| (over(t.length), over(t.diameter)));
        let whole = Some(Whole { long: over(r.length), tail, narrow });
        Case { body: Body::Rocket, mach: mach.clamp(*MACHS.start(), *MACHS.end()), nose: r.nose, slender: over(r.nose_length), whole, ..Default::default() }
    }

    /// Of the body of the rocket.
    fn radius(&self) -> f32 {
        self.whole.map_or(TUBE, |w| (0.5 * ROOM / w.long.max(1.0)).clamp(THIN, TUBE))
    }

    fn nose_length(&self) -> f32 {
        2.0 * self.radius() * self.slender
    }

    /// Where the tail cone begins and where the body ends, if there is such a cone in the picture.
    fn tail(&self) -> Option<(f32, f32)> {
        let w = self.whole.filter(|w| w.tail > 0.0 && w.narrow < 1.0)?;
        let end = self.front() + 2.0 * self.radius() * w.long;
        Some((end - 2.0 * self.radius() * w.tail, end)).filter(|t| t.1 < WIDE)
    }

    /// Where the rocket ends, unless it leaves the picture.
    pub fn base(&self) -> Option<f32> {
        self.whole.map(|w| self.front() + 2.0 * self.radius() * w.long).filter(|x| *x < WIDE - 0.05)
    }

    /// Where the slope of wedge and cone ends.
    fn shoulder(&self) -> f32 {
        TIP + THICK / self.angle.to_radians().tan()
    }

    /// Where the front of the rocket stands.
    fn front(&self) -> f32 {
        0.16
    }

    /// Where the picture begins when not all of it has room: the end of a whole rocket matters more than the air ahead.
    pub fn left(&self) -> f32 {
        if self.whole.is_some() { self.front() - 0.08 } else { 0.0 }
    }

    pub fn outline(&self) -> Outline {
        // Both halves, so that every body is closed.
        let mirrored = |upper: Vec<[f32; 2]>| {
            let lower: Vec<_> = upper.iter().rev().filter(|p| p[1] > 0.0).map(|p| [p[0], -p[1]]).collect();
            Outline(upper.into_iter().chain(lower).collect())
        };
        match self.body {
            Body::Wedge | Body::Cone => mirrored(vec![[TIP, 0.0], [self.shoulder(), THICK], [self.shoulder() + AWAY, THICK]]),
            Body::Sphere => {
                let ([x, y], r) = BALL;
                Outline((0..360).map(|i| (i as f32).to_radians().sin_cos()).map(|(s, c)| [x + r * c, y + r * s]).collect())
            }
            Body::Rocket => {
                let (length, front) = (self.nose_length(), self.front());
                let steps = 120;
                // Closer together at the tip, where the outline bends most.
                let nose = (0..=steps).map(|i| (i as f32 / steps as f32).powi(2));
                let r = self.radius();
                let line = nose.map(|t| [front + t * length, r * self.nose.radius(f64::from(t), f64::from(self.slender)) as f32]);
                let narrow = self.whole.map_or(1.0, |w| w.narrow);
                let back = match (self.base(), self.tail()) {
                    (Some(_), Some((from, to))) => vec![[from.max(front + length + 1e-4), r], [to, narrow * r], [to, 0.0]],
                    (Some(end), None) => vec![[end, r], [end, 0.0]],
                    (None, _) => vec![[front + length + AWAY, r]],
                };
                mirrored(line.chain(back).collect())
            }
            Body::Section => {
                let ([x, y], chord) = CHORD;
                let (sin, cos) = self.alpha.to_radians().sin_cos();
                // Turned about the middle.
                let place = |p: [f32; 2]| [x + chord * (0.5 + (p[0] - 0.5) * cos + p[1] * sin), y + chord * (p[1] * cos - (p[0] - 0.5) * sin)];
                let half = 0.005 * self.thickness;
                if self.round {
                    let code = format!("{:04}", self.thickness.round().clamp(1.0, 40.0) as u32);
                    return Outline(Profile::Naca(code).outline().iter().map(|p| place([p.x, p.y])).collect());
                }
                Outline([[0.0, 0.0], [0.5, -half], [1.0, 0.0], [0.5, half]].map(place).to_vec())
            }
        }
    }

    pub fn depths(&self, grid: &Grid) -> Vec<f32> {
        depths(grid, &[self.outline()])
    }
}

/// A number from the flow beside the exact one.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Pair {
    pub measured: Option<f64>,
    pub exact: Option<f64>,
}

/// What can be said about a case; what makes no sense for a body has neither number.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Answers {
    /// Between the shock and the wind, degrees.
    pub shock: Pair,
    /// On the skin of wedge and cone, over that of the air ahead.
    pub pressure: Pair,
    /// Of the air along that skin.
    pub skin_mach: Option<f64>,
    /// Between a sphere and its shock, over the radius.
    pub distance: Pair,
    /// On the foremost point of a blunt body.
    pub front: Pair,
    /// Over the frontal area of the nose, or the chord of the section.
    pub drag: Pair,
    /// Of the tail cone, over the frontal area.
    pub tail: Option<f64>,
    pub lift: Pair,
    /// It has even left the picture, so the wind in it is no longer that far ahead of the body.
    pub escaped: bool,
    /// The shock stands off ahead of a tip that is too blunt for this Mach number. The steepest half angle that would hold it.
    pub detached: Option<f64>,
}

/// What does not depend on the body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wind {
    /// Degrees.
    pub mach_angle: f64,
    pub metres_per_second: f64,
    /// Of air that a body brings to rest, degrees Celsius.
    pub stopped: f64,
}

pub fn wind(mach: f32) -> Wind {
    let m = f64::from(mach);
    Wind { mach_angle: exact::mach_angle(m), metres_per_second: m * SOUND, stopped: COLD * (1.0 + 0.2 * m * m) - 273.15 }
}

impl Case {
    fn attached(&self) -> Option<exact::Attached> {
        let (m, a) = (f64::from(self.mach), f64::from(self.angle));
        match self.body {
            Body::Wedge => exact::wedge(m, a),
            Body::Cone => exact::cone(m, a),
            _ => None,
        }
    }

    /// The exact answers alone, at once.
    pub fn exact(&self) -> Answers {
        let m = f64::from(self.mach);
        let known = |v: f64| Pair { measured: None, exact: Some(v) };
        match self.body {
            Body::Wedge | Body::Cone => match self.attached() {
                Some(a) => Answers { shock: known(a.shock), pressure: known(a.pressure), skin_mach: Some(a.mach), ..Default::default() },
                None => Answers { detached: Some(if self.body == Body::Wedge { exact::steepest_wedge(m) } else { exact::steepest_cone(m) }), ..Default::default() },
            },
            Body::Sphere => Answers { distance: Pair { measured: None, exact: (m >= 1.5).then(|| exact::sphere_distance(m)) }, front: known(exact::pitot(m)), ..Default::default() },
            Body::Rocket => {
                let half = (0.5 / f64::from(self.slender)).atan().to_degrees();
                // The skin of a cone has one pressure all over.
                let cone = if self.nose == Nose::Cone { exact::cone(m, half) } else { None };
                Answers { drag: Pair { measured: None, exact: cone.map(|c| exact::pressure_coefficient(c.pressure, m)) }, ..Default::default() }
            }
            Body::Section => {
                let both = if self.round { None } else { exact::double_wedge(m, f64::from(self.thickness) * 0.01, f64::from(self.alpha)) };
                Answers { lift: Pair { measured: None, exact: both.map(|b| b.0) }, drag: Pair { measured: None, exact: both.map(|b| b.1) }, ..Default::default() }
            }
        }
    }

    /// With what the flow shows at one moment.
    pub fn measure(&self, s: &Snapshot) -> Answers {
        let mut a = self.exact();
        let middle = if self.symmetry() == Symmetry::Open { 0.5 * TALL } else { 0.5 * s.grid.dx };
        a.escaped = s.at(6.0 * s.grid.dx, middle).is_some_and(|a| a[3] > 1.05);
        let m = f64::from(self.mach);
        let coefficient = |push: f32, over: f32| Some(f64::from(push / over) / (0.7 * m * m));
        match self.body {
            Body::Wedge | Body::Cone => {
                if let Some(e) = self.attached() {
                    a.shock.measured = self.shock_angle(s, e.shock);
                    a.pressure.measured = self.skin_pressure(s);
                }
            }
            Body::Sphere => {
                let ([x, _], r) = BALL;
                let middle = 0.5 * (1.0 + exact::normal_shock(m).1) as f32;
                let y = 0.5 * s.grid.dx;
                let steps = ((x - r) / (0.1 * s.grid.dx)) as usize;
                let at = (0..steps).map(|i| 0.1 * i as f32 * s.grid.dx).find(|x| s.at(*x, y).is_some_and(|a| a[3] >= middle));
                // At the edge of the picture it has not come to rest, or does not fit in.
                a.distance.measured = at.filter(|x| *x > 4.0 * s.grid.dx).map(|p| f64::from((x - r - p) / r));
                a.front.measured = s.on_skin(x - r, 0.0, [-1.0, 0.0]).map(f64::from);
            }
            Body::Rocket => {
                let end = self.front() + self.nose_length();
                let push = self.outline().push(s, true, (0.0, end));
                let area = std::f32::consts::PI * self.radius().powi(2);
                a.drag.measured = coefficient(push[0], area);
                a.tail = self.tail().and_then(|(from, to)| coefficient(self.outline().push(s, true, (from, to))[0], area));
            }
            Body::Section => {
                let push = self.outline().push(s, false, (0.0, WIDE));
                (a.drag.measured, a.lift.measured) = (coefficient(push[0], CHORD.1), coefficient(push[1], CHORD.1));
            }
        }
        a
    }

    /// Columns where the flow of a point has taken its shape and nothing tells of the shoulder yet.
    fn columns(&self, s: &Snapshot) -> impl Iterator<Item = f32> + use<> {
        let (end, dx) = (self.shoulder().min(WIDE - 0.05), s.grid.dx);
        let (from, to) = (TIP + 0.4 * (end - TIP), end - 4.0 * dx);
        (0..((to - from) / dx) as usize).map(move |i| from + dx * i as f32)
    }

    fn skin_pressure(&self, s: &Snapshot) -> Option<f64> {
        let (sin, cos) = self.angle.to_radians().sin_cos();
        let mut all: Vec<f32> = self.columns(s).filter_map(|x| s.on_skin(x, (x - TIP) * sin / cos, [-sin, cos])).collect();
        // The middle one, so that a few cells near tip and shoulder change nothing.
        all.sort_by(f32::total_cmp);
        all.get(all.len() / 2).map(|p| f64::from(*p))
    }

    /// From a line through the places where the pressure passes the middle of its jump. `near` is the angle that is expected; its
    /// jump decides what the middle is.
    fn shock_angle(&self, s: &Snapshot, near: f64) -> Option<f64> {
        let jump = exact::normal_shock(f64::from(self.mach) * near.to_radians().sin()).1;
        let middle = 0.5 * (1.0 + jump) as f32;
        let (dx, high) = (s.grid.dx, 0.5 * TALL);
        let find = |x: f32| {
            let over = |y: &f32| s.at(x, *y).is_some_and(|a| a[3] >= middle);
            // Cell by cell down to the shock, then a little back up.
            let rough = (2..(high / dx) as usize).map(|i| high - dx * i as f32).find(over)?;
            let y = (0..=20).map(|i| rough + dx * (1.0 - 0.05 * i as f32)).find(over)?;
            (y < high - 5.0 * dx).then_some((f64::from(x), f64::from(y)))
        };
        let points: Vec<(f64, f64)> = self.columns(s).filter_map(find).collect();
        if points.len() < 12 {
            return None;
        }
        let n = points.len() as f64;
        let (mx, my) = (points.iter().map(|p| p.0).sum::<f64>() / n, points.iter().map(|p| p.1).sum::<f64>() / n);
        let (a, b) = points.iter().fold((0.0, 0.0), |(a, b), p| (a + (p.0 - mx) * (p.1 - my), b + (p.0 - mx).powi(2)));
        Some((a / b).atan().to_degrees())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_gas::Gas;

    #[test]
    fn every_outline_lies_in_the_picture_and_is_closed() {
        for body in Body::ALL {
            for round in [false, true] {
                for (slender, nose) in [(1.0, Nose::Ellipse), (6.0, Nose::Ogive), (2.0, Nose::Cone)] {
                    let case = Case { body, round, slender, nose, ..Default::default() };
                    let grid = case.grid(160);
                    let d = case.depths(&grid);
                    let inside = d.iter().filter(|d| **d < 0.0).count();
                    assert!(inside > 100 && inside < d.len() / 2, "{case:?}: {inside} of {}", d.len());
                    // Wind comes in freely on the left.
                    assert!(d.iter().step_by(grid.n[0] as usize).all(|d| *d > 5.0), "{case:?}");
                }
            }
        }
    }

    #[test]
    fn a_real_rocket_fits_into_the_picture() {
        let params = k3d_geom::rocket::RocketParams { tail_length: 0.06, tail_diameter: 0.045, ..Default::default() };
        let rocket = params.rocket(2.0);
        let case = Case::of_rocket(&rocket, 0.5);
        assert!(case.mach == 1.2 && (case.slender - 0.22 / 0.066).abs() < 1e-5);
        let (from, to) = case.tail().unwrap();
        assert!(((to - from) / (2.0 * case.radius()) - 0.06 / 0.066).abs() < 1e-4 && to < WIDE - 0.1);
        let long = Case::of_rocket(&Rocket { length: 60.0 * rocket.diameter, ..rocket }, 2.0);
        assert!(long.tail().is_none() && long.base().is_none() && long.radius() == THIN);
        for c in [case, long] {
            let d = c.depths(&c.grid(368));
            assert!(d.iter().filter(|d| **d < 0.0).count() > 300);
        }
    }

    #[test]
    fn words_for_a_tip_that_is_too_blunt() {
        let case = Case { angle: 30.0, ..Default::default() };
        assert!((case.exact().detached.unwrap() - 22.97).abs() < 0.02 && case.exact().shock.exact.is_none());
        assert!(Case { body: Body::Cone, ..case }.exact().detached.is_none());
        let w = wind(2.0);
        assert!((w.mach_angle - 30.0).abs() < 1e-6 && (w.stopped - 245.5).abs() < 0.1);
    }

    /// What the window shows, for every body: near the exact answer where there is one.
    #[test]
    #[ignore = "needs a graphics card"]
    fn the_flow_agrees_with_the_exact_answers() {
        let gpu = k3d_sim::gpu::headless().unwrap();
        let d = Case::default();
        let cases = [
            d,
            Case { mach: 3.0, angle: 25.0, ..d },
            Case { body: Body::Cone, mach: 1.5, angle: 15.0, ..d },
            Case { body: Body::Cone, mach: 4.0, angle: 10.0, ..d },
            Case { body: Body::Sphere, ..d },
            Case { body: Body::Rocket, nose: Nose::Cone, ..d },
            Case { body: Body::Rocket, ..d },
            Case { slender: 3.0, whole: Some(Whole { long: 14.0, tail: 1.0, narrow: 0.65 }), body: Body::Rocket, nose: Nose::Cone, ..d },
            Case { body: Body::Section, ..d },
            Case { body: Body::Section, round: true, thickness: 12.0, ..d },
        ];
        for case in cases {
            let grid = case.grid(640);
            let mut gas = Gas::new(&gpu.device, &gpu.queue, grid, case.symmetry(), case.mach);
            gas.set_body(case.depths(&grid));
            let a = case.measure(&gas.settle(2.5));
            let line: Vec<String> = [("shock", a.shock), ("pressure", a.pressure), ("distance", a.distance), ("front", a.front), ("drag", a.drag), ("lift", a.lift), ("tail", Pair { measured: a.tail, exact: None })]
                .iter()
                .filter(|(_, p)| p.measured.is_some())
                .map(|(n, p)| format!("{n} {:.4} / {:.4}", p.measured.unwrap(), p.exact.unwrap_or(f64::NAN)))
                .collect();
            println!("{:?} Mach {}: {}", case.body, case.mach, line.join(", "));
            for (pair, by) in [(a.shock, 0.01), (a.pressure, 0.01), (a.distance, 0.13), (a.front, 0.03), (a.drag, 0.08), (a.lift, 0.08)] {
                if let Some(e) = pair.exact {
                    let m = pair.measured.unwrap();
                    assert!((m / e - 1.0).abs() < by, "{case:?}: {m} {e}");
                }
            }
        }
    }
}
