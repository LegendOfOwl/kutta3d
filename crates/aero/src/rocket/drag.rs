//! Drag at zero angle, from [2] chapter 4. Its corrections for compressibility are tied to the values
//! at Mach 1 that are given there; here they are written so that the values at rest stay as they are.

use super::*;

/// Drag coefficients at zero angle, over the frontal area of the body.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Drag {
    /// Friction on the body, and on the fins.
    pub body_friction: f64,
    pub fin_friction: f64,
    /// Pressure on the nose and along the body.
    pub nose: f64,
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
        self.friction() + self.nose + self.fins + self.base
    }
}

/// Mean friction of a turbulent layer over a length, smooth or rough ([2], equations 4-4, 4-8 to 4-10).
/// Turbulent from the start: small rockets with a very smooth surface have less.
pub fn friction(re: f64, rough: f64, mach: f64) -> f64 {
    let smooth = (3.46 * re.max(1e4).log10() - 5.6).powi(-2) * (1.0 - 0.09 * mach * mach);
    let grains = 0.032 * rough.max(0.0).powf(0.2) * (1.0 - 0.12 * mach * mach);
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

impl Rocket {
    /// Lengths of the nose, over the diameter, that the measured drag of noses covers.
    pub const NOSES: std::ops::RangeInclusive<f64> = 1.0..=10.0;

    /// Steeper tail cones, degrees from the axis, lose the flow, and the base drag is that of a larger base.
    pub const STEEP_TAIL: f64 = 15.0;

    /// Angle between the tail cone and the axis, degrees.
    pub fn tail_angle(&self) -> f64 {
        self.tail.map_or(0.0, |t| (0.5 * (self.diameter - t.diameter)).atan2(t.length).to_degrees())
    }

    pub(crate) fn drag(&self, speed: f64, air: &Air) -> Drag {
        let (mach, area) = (speed / air.sound, self.area());
        let cf = |length: f64| friction(speed * length / air.nu, self.roughness / length, mach);
        let (body, nose) = (self.skin(0.0, self.length), self.skin(0.0, self.nose_length));
        let c = cf(self.length);
        let mut out = Drag { body_friction: (1.0 + 0.5 / self.fineness()) * c * body.wetted / area, ..Default::default() };

        // Equations 4-40, 4-42 and 4-43. There is no curve for the ellipse; it is taken as the ogive.
        let f = self.nose_length / self.diameter;
        let sonic = match self.nose {
            Nose::Cone => 0.88 / (f + 0.7).powf(1.29),
            Nose::Ogive | Nose::Ellipse => 0.88 / (f + 1.0).powf(2.22),
        };
        out.nose = compressed(6.0 * nose.wetted * c / (f.powi(3) * area), sonic, 0.6, mach);

        // Equations 4-48 to 4-51, with the thickness of the fins at the base.
        let base = 0.25 * PI * self.base_diameter().powi(2);
        let back = self.fins.filter(|f| f.blunt).map_or(0.0, |f| f.thickness / f.root);
        let still = 0.029 * (base / area) / (c * body.wetted / base).sqrt();
        out.base = compressed(still, base / area * (0.185 + 1.15 * back.min(0.1)), 0.5, mach);

        if let Some(f) = self.fins {
            let n = f64::from(f.count);
            let c = cf(f.area() / f.span);
            out.fin_friction = 2.0 * n * c * f.area() / area;
            // Thickness, equation 4-34 with K = 1.
            let t = f.thickness / f.root;
            let cos = f.cos_middle();
            let prandtl = (1.0 - (mach * cos).powi(2)).sqrt();
            out.fins = n * c * f.area() / area * (4.0 * t * cos + 120.0 * t.powi(4) * cos * cos / prandtl.powi(3));
            // Round front, equations 4-17 and 4-22.
            let front = f.span / f.span.hypot(f.sweep);
            out.fins += n * f.span * f.thickness / area * front * front * ((1.0 - mach * mach).powf(-0.417) - 1.0);
            if f.blunt && f.thickness > 0.0 {
                // Equation 4-28, a base drag in two dimensions.
                let rub = 2.0 * c * f.root / f.thickness;
                out.fins += 0.135 * n * f.span * f.thickness / area / rub.cbrt() / prandtl;
            }
        }
        out
    }
}
