//! Drag, lift and moment of streamlined bodies: fuselages, tail booms, engine pods.
//!
//! Friction of a turbulent layer on the skin, more by what the thickness of the body adds, and the force of the flow
//! across it when it is inclined. The layer is taken as turbulent from the nose, as behind propellers, seams and dust;
//! a short, very smooth body can have less.
//!
//! Sources:
//! * Hoerner, Fluid-Dynamic Drag, 1965, chapter 6: what thickness adds to the friction.
//! * [3] of `rocket`, Jorgensen, NASA TR R-474: the flow across the body.
//! * Abbott, Fuselage-Drag Tests in the Variable-Density Wind Tunnel, NACA TN 614, 1937,
//!   <https://ntrs.nasa.gov/citations/19930081378>, and Jacobs and Ward, Interference of Wing and Fuselage, NACA TR 540,
//!   1935, <https://ntrs.nasa.gov/citations/19930091613>: measurements, see `tests/body.rs`.
//!
//! The moment is that of a slender body in air without friction (Munk): where it grows thicker the flow across it pushes, where
//! it grows thinner it pulls, so the nose is lifted and nothing else. Beside a wing the flow at every slice is the one that the
//! wing leaves there, which is what Multhopp's method (NACA TM 1036, 1942) estimates with curves.
//!
//! * Munk, The Aerodynamic Forces on Airship Hulls, NACA Report 184, 1924, <https://ntrs.nasa.gov/citations/19930091249>.
//!
//! Without a term for the junction with the wing: in TR 540 a wing through the middle of a fuselage had 2 to 8 per cent
//! less drag than both alone, because each hides a part of the other. A wing that only touched the skin, without
//! fillets, had up to a third more.

use crate::rocket::{CROSS_DRAG, end_loss};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Body {
    pub name: String,
    /// Unit vector from the nose to the tail.
    pub axis: [f64; 3],
    pub length: f64,
    /// Of a circle with the largest cross-section.
    pub diameter: f64,
    /// Skin that the air touches.
    pub wetted: f64,
    /// Seen from the side, the same part.
    pub side: f64,
    /// Cross-sections from the nose to the tail, whether air touches them or not.
    #[serde(default)]
    pub slices: Vec<Slice>,
}

/// A cut across a body.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Slice {
    /// Its middle.
    pub at: [f64; 3],
    pub area: f64,
}

/// Difference of the apparent mass of an ellipsoid across and along the flow, over the mass of the air it displaces:
/// what a body of this length over its diameter keeps of the moment of an endless slender one.
fn slender(fineness: f64) -> f64 {
    let f = fineness.max(1.01);
    let e = (1.0 - 1.0 / (f * f)).sqrt();
    let log = ((1.0 + e) / (1.0 - e)).ln();
    let a = 2.0 * (1.0 - e * e) / e.powi(3) * (0.5 * log - e);
    let b = 1.0 / (e * e) - (1.0 - e * e) / (2.0 * e.powi(3)) * log;
    b / (2.0 - b) - a / (2.0 - a)
}

/// Mean friction of a turbulent layer on a smooth plate (Prandtl and Schlichting).
fn plate(re: f64) -> f64 {
    0.455 / re.max(1e4).log10().powf(2.58)
}

impl Body {
    /// Shorter ones are blunt: their wake decides, not their skin.
    pub const SHORTEST: f64 = 2.0;

    /// What the thickness adds to the friction, as a factor.
    pub fn form(&self) -> f64 {
        let f = (self.length / self.diameter).max(Self::SHORTEST);
        1.0 + 1.5 / f.powf(1.5) + 7.0 / f.powi(3)
    }

    /// Drag over dynamic pressure, square metres. `stream` is the unit vector of the wind.
    pub fn drag_area(&self, stream: [f64; 3], speed: f64, nu: f64) -> f64 {
        let along: f64 = self.axis.iter().zip(stream).map(|(a, b)| a * b).sum();
        let across = (1.0 - along * along).max(0.0).sqrt();
        let skin = plate(speed * self.length / nu) * self.form() * self.wetted;
        skin + end_loss(self.length / self.diameter) * CROSS_DRAG * self.side * across.powi(3)
    }

    /// Force and moment over the density, about the origin, of air that passes slice `i` with the velocity `wind(i)`; None
    /// where a wing leads it. `speed` is that of the flight.
    pub(crate) fn push(&self, speed: f64, wind: impl Fn(usize) -> Option<[f64; 3]>) -> [[f64; 3]; 2] {
        let (mut force, mut moment) = ([0.0; 3], [0.0; 3]);
        let across = |v: [f64; 3]| {
            let along: f64 = v.iter().zip(self.axis).map(|(a, b)| a * b).sum();
            std::array::from_fn::<f64, 3, _>(|i| v[i] - along * self.axis[i])
        };
        let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        let keep = slender(self.length / self.diameter);
        let drag = end_loss(self.length / self.diameter) * CROSS_DRAG;
        for i in 0..self.slices.len() {
            let Some(w) = wind(i).map(across) else { continue };
            let s = self.slices[i];
            let near = |k: usize| self.slices[k.min(self.slices.len() - 1)].at;
            let length = 0.5 * near(i + 1).iter().zip(near(i.saturating_sub(1))).map(|(a, b)| (a - b).powi(2)).sum::<f64>().sqrt();
            let couple = cross(self.axis, w);
            // The flow that leaves the sides of an inclined body behind pushes too, with the square of the angle.
            let size = w.iter().map(|v| v * v).sum::<f64>().sqrt();
            let f = w.map(|v| 0.5 * drag * v * size * 2.0 * (s.area / std::f64::consts::PI).sqrt() * length);
            let turn = cross(s.at, f);
            for k in 0..3 {
                force[k] += f[k];
                moment[k] += turn[k] - speed * keep * s.area * length * couple[k];
            }
        }
        [force, moment]
    }

    pub(crate) fn is_sound(&self) -> bool {
        let sizes = [self.length, self.diameter, self.wetted, self.side];
        let long = self.axis.iter().map(|v| v * v).sum::<f64>();
        self.length > 0.0 && self.diameter > 0.0 && sizes.iter().all(|v| v.is_finite() && *v >= 0.0) && (long - 1.0).abs() < 1e-3 && self.slices.iter().all(|s| s.at.iter().all(|v| v.is_finite()) && s.area >= 0.0 && s.area.is_finite())
    }
}
