//! The measured lift along the span.

use crate::flow::engine::Engine;
use std::f32::consts::PI;

/// (z, lift per unit span over dynamic pressure and chord), and for a wing the ellipse with the same total.
pub fn curves(engine: &Engine) -> (Vec<[f32; 2]>, Option<Vec<[f32; 2]>>) {
    let chord = engine.chord();
    let mut points: Vec<[f32; 2]> = engine.span_load.iter().map(|[z, lift]| [*z, lift / chord]).collect();
    let domain = engine.sim.as_ref().map(|s| *s.domain());
    if domain.is_some_and(|d| d.symmetric) {
        let mirrored: Vec<_> = points.iter().rev().map(|[z, lift]| [-z, *lift]).collect();
        points.splice(0..0, mirrored);
    }
    let wing = engine.reference.filter(|r| r.is_wing).zip(domain);
    let ellipse = wing.map(|(r, d)| keep_wing_part(&mut points, r.z, d.dx));
    (points, ellipse)
}

/// Cut the curve to the wing, which reaches from `z.0` to `z.1`, with a small margin. Returns the
/// half ellipse over the wing that carries the same lift.
fn keep_wing_part(points: &mut Vec<[f32; 2]>, z: (f32, f32), dz: f32) -> Vec<[f32; 2]> {
    let (middle, half) = ((z.0 + z.1) * 0.5, ((z.1 - z.0) * 0.5).max(1e-3));
    points.retain(|p| (p[0] - middle).abs() <= half * 1.1);
    let total: f32 = points.iter().map(|p| p[1]).sum::<f32>() * dz;
    let peak = total * 2.0 / (PI * half);
    let point = |s: f32| [middle + s * half, peak * (1.0 - s * s).max(0.0).sqrt()];
    (0..=64).map(|i| point(i as f32 / 32.0 - 1.0)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ellipse_covers_a_shifted_one_sided_wing() {
        // An elliptic load from z = 1 to z = 4, and something else that lifts far away.
        let load = |z: f32| (1.0 - ((z - 2.5) / 1.5).powi(2)).max(0.0).sqrt() + if z < -3.0 { 5.0 } else { 0.0 };
        let mut points: Vec<[f32; 2]> = (0..1000).map(|i| i as f32 * 0.01 - 5.0).map(|z| [z, load(z)]).collect();
        let ellipse = keep_wing_part(&mut points, (1.0, 4.0), 0.01);
        assert!(points[0][0] < 1.0 && points[0][0] > 0.8 && points[points.len() - 1][0] > 4.0);
        assert!((ellipse[0][0] - 1.0).abs() < 1e-5 && (ellipse[64][0] - 4.0).abs() < 1e-5);
        assert!((ellipse[32][1] - 1.0).abs() < 0.01, "{:?}", ellipse[32]);
    }
}
