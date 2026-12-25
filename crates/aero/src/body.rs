//! Drag of streamlined bodies: fuselages, tail booms, engine pods.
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

    pub(crate) fn is_sound(&self) -> bool {
        let sizes = [self.length, self.diameter, self.wetted, self.side];
        let long = self.axis.iter().map(|v| v * v).sum::<f64>();
        self.length > 0.0 && self.diameter > 0.0 && sizes.iter().all(|v| v.is_finite() && *v >= 0.0) && (long - 1.0).abs() < 1e-3
    }
}
