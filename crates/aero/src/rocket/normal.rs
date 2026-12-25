//! Normal force and centre of pressure: slender bodies and thin plates, part by part.

use super::*;

/// Drag coefficient of a long circular cylinder across the flow, below the drag crisis ([3], figure 1).
pub(crate) const CROSS_DRAG: f64 = 1.2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    Nose,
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
    shares: [Option<Share>; 3],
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
        let beta = (1.0 - mach * mach).sqrt();
        let per_fin = 2.0 * PI * aspect * (self.area() / frontal) / (2.0 + (4.0 + (beta * aspect / self.cos_middle()).powi(2)).sqrt());
        0.5 * f64::from(self.count) * per_fin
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

    /// Quarter point of the mean chord behind the front of the root ([1], equation 76a).
    pub fn centre(&self) -> f64 {
        let (a, b) = (self.root, self.tip);
        self.sweep / 3.0 * (a + 2.0 * b) / (a + b) + (a + b - a * b / (a + b)) / 6.0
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
            Share { part: Part::Fins, slope, x: f.front + f.centre() }
        });
        let shares = [Some(nose), tail, fins];
        let slope: f64 = shares.iter().flatten().map(|s| s.slope).sum();
        let centre = shares.iter().flatten().map(|s| s.slope * s.x).sum::<f64>() / slope;
        let cross = end_loss(self.fineness()) * CROSS_DRAG * all.side / self.area();
        Lift { shares, slope, centre, cross: [cross, all.side_middle] }
    }
}
