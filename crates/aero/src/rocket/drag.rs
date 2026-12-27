//! Drag at zero angle, from [2] chapter 4. Its corrections for compressibility are tied to the values
//! at Mach 1 that are given there; here they are written so that the values at rest stay as they are.
//! Faster than sound the drag of nose and tail comes from `wave`. Between Mach 0.9 and 1.05 the parts are led from one
//! method to the other as free flights of finned bodies show it ([9]); there the drag is the least certain.

use super::*;

/// Drag coefficients at zero angle, over the frontal area of the body.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drag {
    /// Friction on the body, and on the fins.
    pub body_friction: f64,
    pub fin_friction: f64,
    /// Pressure on the nose and along the body.
    pub nose: f64,
    /// Pressure on the tail cone, from the speed of sound on.
    pub tail: f64,
    /// Pressure on the fins, their backs included.
    pub fins: f64,
    /// Suction behind the base, with the motor off.
    pub base: f64,
}

impl Drag {
    pub fn friction(&self) -> f64 {
        self.body_friction + self.fin_friction
    }

    pub fn total(&self) -> f64 {
        self.friction() + self.nose + self.tail + self.fins + self.base
    }
}

/// Mean friction of a turbulent layer over a length, smooth or rough ([2], equations 4-4, 4-8 to 4-10, 4-12 with a
/// skin that takes on the temperature of the air, and 4-13). Turbulent from the start: small rockets with a very smooth
/// surface have less.
pub fn friction(re: f64, rough: f64, mach: f64) -> f64 {
    let m = mach * mach;
    // The equations for both sides of Mach 1 differ there by a few per cent; the faster ones follow the slower.
    let (thin, loose) = if mach < 1.0 { (1.0 - 0.09 * m, 1.0 - 0.12 * m) } else { (0.91 * (1.15 / (1.0 + 0.15 * m)).powf(0.58), 0.88 * 1.18 / (1.0 + 0.18 * m)) };
    let smooth = (3.46 * re.max(1e4).log10() - 5.6).powi(-2) * thin;
    let grains = 0.032 * rough.max(0.0).powf(0.2) * loose;
    smooth.max(grains)
}

/// From the value at rest to the one at Mach 1, as Prandtl's rule grows.
fn compressed(still: f64, sonic: f64, power: f64, mach: f64) -> f64 {
    let still = still.min(sonic);
    if still <= 0.0 {
        return 0.0;
    }
    let left = (still / sonic).powf(1.0 / power);
    still / (1.0 - (1.0 - left) * mach * mach).powf(power)
}

/// Where the drag of shocks begins on slender bodies with thin swept fins, and where all of it is there.
const ONSET: f64 = 0.9;
const RISEN: f64 = 1.05;

/// The share of it in between, from the flights of finned bodies in [9]: the same for eight noses, sixteen tails and twelve
/// bodies of other proportions within about a tenth.
fn risen(mach: f64) -> f64 {
    const CURVE: [(f64, f64); 5] = [(ONSET, 0.0), (0.95, 0.08), (0.975, 0.33), (1.0, 0.66), (RISEN, 1.0)];
    along(&CURVE, mach)
}

/// From the method for slow flight to the one for fast flight. `early`: by how much Mach number the shocks of this part come
/// before those of slender ones.
fn through_sound(mach: f64, early: f64, slow: impl Fn(f64) -> f64, fast: impl Fn(f64) -> f64) -> f64 {
    if mach >= RISEN {
        return fast(mach);
    }
    let left = slow(mach.min(ONSET - early));
    left + (fast(RISEN) - left) * risen(mach + early)
}

/// Straight between the points of a curve, level beyond its ends.
pub(super) fn along(curve: &[(f64, f64)], x: f64) -> f64 {
    let i = curve.partition_point(|p| p.0 < x).clamp(1, curve.len() - 1);
    let ((a, u), (b, v)) = (curve[i - 1], curve[i]);
    u + (v - u) * ((x - a) / (b - a)).clamp(0.0, 1.0)
}

/// Suction behind a blunt body faster than sound, over its base ([2], figure 4-8 without fins; beyond Mach 3.4 the
/// square law that fits there: 69 per cent of a vacuum, which the chamber pressures of [6] agree with).
fn suction(mach: f64) -> f64 {
    const CURVE: [(f64, f64); 11] =
        [(1.0, 0.185), (1.2, 0.182), (1.4, 0.176), (1.6, 0.166), (1.8, 0.155), (2.0, 0.144), (2.2, 0.133), (2.4, 0.121), (2.6, 0.112), (3.0, 0.098), (3.4, 0.085)];
    if mach > 3.4 { 0.983 / (mach * mach) } else { along(&CURVE, mach) }
}

/// How much the blunt backs of fins near the base deepen that suction, against Mach 1 (the same figure, with fins).
fn crowded(mach: f64) -> f64 {
    along(&[(1.6, 1.0), (2.1, 0.5)], mach)
}

/// Drag of a round front edge across the flow ([2], equations 4-17 to 4-19).
fn round_edge(mach: f64) -> f64 {
    match mach {
        m if m < 0.9 => (1.0 - m * m).powf(-0.417) - 1.0,
        m if m < 1.0 => 1.0 - 1.785 * (m - 0.9),
        m => 1.214 - 0.502 / (m * m) + 0.1095 / m.powi(4),
    }
}

impl Fins {
    /// Thick fins meet their shocks early, sweep delays them: the similarity rule for thin sections, thickness to the power 2/3,
    /// with the wind across the front edge.
    fn early(&self) -> f64 {
        let across = self.span / self.span.hypot(self.sweep);
        (1.2 * ((self.thickness / (0.5 * (self.root + self.tip))).powf(2.0 / 3.0) * across * across - 0.046)).clamp(0.0, 0.1)
    }

    /// Wave drag of sharp fins over their area: Ackeret's theory for swept wings, and near Mach 1 no more than the similarity
    /// rule for thin sections allows, thickness to the power 5/3. Its factor 4 is set here after the Arcas of [4].
    fn wave(&self, mach: f64) -> f64 {
        let t = self.thickness / self.root;
        let (strength, cos) = match self.edges {
            Edges::Sheet => return 0.0,
            Edges::Sharp => (4.0, self.cos_middle()),
            Edges::Wedge => (1.0, self.span / self.span.hypot(self.sweep)),
        };
        // Only the front half of the thickness pushes on a wedge, and that is half as steep.
        let sonic = strength * t.powf(5.0 / 3.0);
        let normal = (mach * cos).powi(2) - 1.0;
        let linear = if normal > 0.0 { strength * t * t * cos / normal.sqrt() } else { f64::MAX };
        linear.min(sonic) * risen(mach + if mach < RISEN { self.early() } else { 0.0 })
    }
}

impl Rocket {
    fn nose_early(&self) -> f64 {
        let f = self.nose_length / self.diameter;
        match self.nose {
            Nose::Cone => (0.09 / f).min(0.05),
            Nose::Ogive | Nose::Ellipse => 0.03 * ((2.5 - f) / 1.2).clamp(0.0, 1.0),
        }
    }

    /// Lengths of the nose, over the diameter, that the measured drag of noses covers.
    pub const NOSES: std::ops::RangeInclusive<f64> = 1.0..=10.0;

    /// Steeper tail cones, degrees from the axis, lose the flow, and the base drag is that of a larger base.
    pub const STEEP_TAIL: f64 = 15.0;

    /// Angle between the tail cone and the axis, degrees.
    pub fn tail_angle(&self) -> f64 {
        self.tail.map_or(0.0, |t| (0.5 * (self.diameter - t.diameter)).atan2(t.length).to_degrees())
    }

    pub(super) fn skins(&self) -> [f64; 2] {
        [self.length, self.nose_length].map(|x| self.skin(0.0, x).wetted)
    }

    pub(crate) fn drag(&self, speed: f64, air: &Air) -> Drag {
        self.drag_with(&self.skins(), speed, air)
    }

    /// `skins`: wetted areas of the body and of its nose, which take the longest to find.
    pub(super) fn drag_with(&self, [body, nose]: &[f64; 2], speed: f64, air: &Air) -> Drag {
        let (mach, area) = (speed / air.sound, self.area());
        let cf = |length: f64| friction(speed * length / air.nu, self.roughness / length, mach);
        let c = cf(self.length);
        let mut out = Drag { body_friction: (1.0 + 0.5 / self.fineness()) * c * body / area, ..Default::default() };

        // Equations 4-40, 4-42 and 4-43. There is no curve for the ellipse; it is taken as the ogive.
        let f = self.nose_length / self.diameter;
        let sonic = match self.nose {
            Nose::Cone => 0.88 / (f + 0.7).powf(1.29),
            Nose::Ogive | Nose::Ellipse => 0.88 / (f + 1.0).powf(2.22),
        };
        let slow = |m| compressed(6.0 * nose * c / (f.powi(3) * area), sonic, 0.6, m);
        out.nose = through_sound(mach, self.nose_early(), slow, |m| sonic + (wave::nose(self.nose, f, m) - sonic) * ((m - 1.0) / (SUPERSONIC - 1.0)).min(1.0));
        if let Some(t) = self.tail {
            out.tail = through_sound(mach, 0.05 * ((self.tail_angle() - 9.0) / 6.0).clamp(0.0, 1.0), |_| 0.0, |m| wave::tail(self.tail_angle(), t.diameter / self.diameter, m));
        }

        // Equations 4-48 to 4-51, with the thickness of the fins at the base.
        let base = 0.25 * PI * self.base_diameter().powi(2);
        let back = self.fins.filter(|f| f.edges.has_back()).map_or(0.0, |f| f.thickness / f.root).min(0.1);
        let still = 0.029 * (base / area) / (c * body / base).sqrt();
        let sonic = base / area * (0.185 + 1.15 * back);
        let slow = |m| compressed(still, sonic, 0.5, m);
        out.base = through_sound(mach, 0.0, slow, |m| base / area * suction(m) * (1.0 + 1.15 / 0.185 * back * crowded(m)));

        if let Some(f) = self.fins {
            let n = f64::from(f.count);
            let c = cf(f.area() / f.span);
            out.fin_friction = 2.0 * n * c * f.area() / area;
            // Thickness, equation 4-34 with K = 1.
            let t = f.thickness / f.root;
            let cos = f.cos_middle();
            // The corrections of slow flight end where shocks begin.
            let prandtl = |m: f64| (1.0 - (m * cos).powi(2)).sqrt();
            let below = mach.min(ONSET);
            out.fins = n * f.area() / area * (c * (4.0 * t * cos + 120.0 * t.powi(4) * cos * cos / prandtl(below).powi(3)) + f.wave(mach));
            let edge = n * f.span * f.thickness / area;
            if f.edges == Edges::Sheet {
                // Equation 4-22.
                let front = f.span / f.span.hypot(f.sweep);
                out.fins += edge * front * front * round_edge(mach);
            }
            if f.edges.has_back() && f.thickness > 0.0 {
                // A base drag in two dimensions, equations 4-28 and 4-29.
                let rub = 2.0 * c * f.root / f.thickness;
                let fast = |m: f64| (1.0 - 0.52 * m.powf(-1.19)) / (m * m);
                out.fins += edge * through_sound(mach, f.early(), |m| 0.135 / rub.cbrt() / prandtl(m), fast);
            }
        }
        out
    }
}
