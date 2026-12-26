//! Normal force and centre of pressure: slender bodies and thin plates, part by part. Faster than sound the fins lose lift
//! and carry it further back, and the tube behind the nose begins to lift.

use super::*;

/// Drag coefficient of a long circular cylinder across the flow, below the drag crisis ([3], figure 1).
pub(crate) const CROSS_DRAG: f64 = 1.2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    Nose,
    /// The tube behind the nose, only faster than sound.
    Tube,
    Tail,
    Fins,
}

/// Slope of the normal force coefficient of one part, per radian, and where it acts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Share {
    pub part: Part,
    pub slope: f64,
    pub x: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Lift {
    shares: [Option<Share>; 4],
    /// Of all parts at zero angle, per radian.
    pub slope: f64,
    /// Centre of pressure at zero angle.
    pub centre: f64,
    /// Force of the body across the flow over the square of the sine, and where it acts.
    cross: [f64; 2],
}

impl Lift {
    pub fn shares(&self) -> impl Iterator<Item = &Share> {
        self.shares.iter().flatten()
    }

    /// Normal force coefficient and centre of pressure at an angle, degrees. None beyond `MAX_ANGLE`.
    pub fn at(&self, degrees: f64) -> Option<(f64, f64)> {
        if !(degrees.abs() <= MAX_ANGLE) {
            return None;
        }
        let a = degrees.abs().to_radians();
        if a < 1e-9 {
            return Some((0.0, self.centre));
        }
        let (mut force, mut moment) = (0.0, 0.0);
        let mut add = |f: f64, x: f64| {
            force += f;
            moment += f * x;
        };
        for s in self.shares() {
            // [3], equation 2.12: potential flow around an inclined body.
            let sine = if s.part == Part::Fins { a.sin() } else { 0.5 * (2.0 * a).sin() * (0.5 * a).cos() };
            add(s.slope * sine, s.x);
        }
        add(self.cross[0] * a.sin().powi(2), self.cross[1]);
        Some((force * degrees.signum(), moment / force))
    }

    /// From a centre of gravity back to the centre of pressure at this angle, in calibres.
    pub fn margin(&self, gravity: f64, diameter: f64, degrees: f64) -> Option<f64> {
        self.at(degrees).map(|(_, x)| (x - gravity) / diameter)
    }
}

/// Share of the drag of an endless cylinder that one of this length over diameter has ([3], figure 4).
pub(crate) fn end_loss(fineness: f64) -> f64 {
    const CURVE: [(f64, f64); 7] = [(1.0, 0.52), (2.0, 0.57), (3.0, 0.60), (5.0, 0.62), (10.0, 0.68), (20.0, 0.76), (40.0, 0.82)];
    let x = fineness.clamp(1.0, 40.0);
    let i = CURVE.partition_point(|p| p.0 < x).clamp(1, CURVE.len() - 1);
    let ((a, u), (b, v)) = (CURVE[i - 1], CURVE[i]);
    u + (v - u) * (x - a) / (b - a)
}

impl Fins {
    /// Of the whole set without the body, per radian over the area `frontal` ([2], equation 3-12). The
    /// sum of the squared sines of the fins is half their number, however the rocket is turned.
    pub fn slope(&self, frontal: f64, mach: f64) -> f64 {
        let aspect = 2.0 * self.span * self.span / self.area();
        let per_area = if mach < 1.0 {
            let beta = (1.0 - mach * mach).sqrt();
            2.0 * PI * aspect / (2.0 + (4.0 + (beta * aspect / self.cos_middle()).powi(2)).sqrt())
        } else {
            // Linear theory has exact answers for the rectangle and the triangle, see `tests/rocket.rs`. Other fins lie
            // between them by their taper.
            let beta = (mach * mach - 1.0).max(1e-12).sqrt();
            let x = beta * aspect;
            let rectangle = if x > 1.0 { 4.0 - 2.0 / x } else { 0.5 * PI * x + (2.0 - 0.5 * PI) * x * x };
            let m = (0.25 * x).min(1.0);
            // The elliptic integral after Ramanujan.
            let triangle = 2.0 * PI * m / (0.25 * PI * (3.0 * (1.0 + m) - ((3.0 + m) * (1.0 + 3.0 * m)).sqrt()));
            let full = self.fullness();
            (full * rectangle + (1.0 - full) * triangle) / beta
        };
        0.5 * f64::from(self.count) * per_area * self.area() / frontal
    }

    /// 1: a rectangle, 0: a triangle.
    fn fullness(&self) -> f64 {
        (self.tip / self.root).min(1.0)
    }

    /// The air that the body pushes aside meets the fins at a larger angle ([1], equation 77). What the
    /// fins do to the body is left out there on purpose, as the careful choice; the measurements of [4]
    /// agree. Six fins stand in each other's way, and only half of the gain is left ([5]); five lie between.
    pub fn interference(&self, radius: f64) -> f64 {
        let crowd = match self.count {
            0..=4 => 1.0,
            5 => 0.75,
            _ => 0.5,
        };
        1.0 + crowd * radius / (self.span + radius)
    }

    /// Behind the front of the root: the quarter point of the mean chord ([1], equation 76a), and faster than sound the
    /// point where linear theory has it: the middle for a triangle, close to it for a rectangle.
    pub fn centre(&self, mach: f64) -> f64 {
        let (a, b) = (self.root, self.tip);
        let mean = 2.0 / 3.0 * (a + b - a * b / (a + b));
        let aspect = 2.0 * self.span * self.span / self.area();
        // Here the waves of one tip just reach the other.
        let whole = (1.0 + 1.0 / (aspect * aspect)).sqrt();
        let share = if mach <= SUBSONIC {
            0.25
        } else if mach < whole {
            0.25 + (0.5 - self.fullness() / 6.0 - 0.25) * (mach - SUBSONIC) / (whole - SUBSONIC)
        } else {
            let x = aspect * (mach * mach - 1.0).sqrt();
            0.5 - self.fullness() * (0.5 - (x - 2.0 / 3.0) / (2.0 * x - 1.0))
        };
        self.sweep / 3.0 * (a + 2.0 * b) / (a + b) + share * mean
    }
}

impl Rocket {
    pub(crate) fn lift(&self, mach: f64) -> Lift {
        let all = self.skin(0.0, self.length);
        // [1], equation 29: the centre follows from the volume.
        let volume = |a: f64, b: f64| {
            const N: usize = 2000;
            let h = (b - a) / N as f64;
            (0..N).map(|i| PI * self.radius(a + (i as f64 + 0.5) * h).powi(2) * h).sum::<f64>()
        };
        let nose = Share { part: Part::Nose, slope: 2.0, x: self.nose_length - volume(0.0, self.nose_length) / self.area() };
        // The straight tube in calibres, and the speed on the scale of the nose. The numbers are fitted here to the
        // measurements in tables I and II of [8], Mach 3 to 5; at Mach 1 the lift is that of slender bodies again.
        let straight = (self.length - self.nose_length - self.tail_length()) / self.diameter;
        let k = (mach * mach - 1.0).max(0.0).sqrt() * self.diameter / self.nose_length;
        let tube = (k > 0.0 && straight > 0.0).then(|| Share {
            part: Part::Tube,
            slope: 1.9 * k / (k + 0.5) * (1.0 - (-0.5 * straight).exp()),
            x: self.nose_length + self.diameter * if self.nose == Nose::Cone { 3.0 } else { 1.3f64 }.min(0.4 * straight),
        });
        let tail = self.tail.filter(|t| t.diameter < self.diameter).map(|t| {
            let q = self.diameter / t.diameter;
            Share {
                part: Part::Tail,
                slope: 2.0 * (1.0 / (q * q) - 1.0),
                // [1], equation 44.
                x: self.length - t.length + t.length / 3.0 * (1.0 + (1.0 - q) / (1.0 - q * q)),
            }
        });
        let fins = self.fins.map(|f| {
            // A tail cone below the fins makes no difference to where their span begins.
            let slope = f.slope(self.area(), mach) * f.interference(0.5 * self.diameter);
            Share { part: Part::Fins, slope, x: f.front + f.centre(mach) }
        });
        let shares = [Some(nose), tube, tail, fins];
        let slope: f64 = shares.iter().flatten().map(|s| s.slope).sum();
        let centre = shares.iter().flatten().map(|s| s.slope * s.x).sum::<f64>() / slope;
        let cross = end_loss(self.fineness()) * CROSS_DRAG * all.side / self.area();
        Lift { shares, slope, centre, cross: [cross, all.side_middle] }
    }
}
