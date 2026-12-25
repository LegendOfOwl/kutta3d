//! What lies under a ray from the camera.

use crate::flow::engine::Engine;
use glam::Vec3;

/// Where a ray crosses the plane through the middle of the model that it meets most squarely.
pub fn point_in_the_air(engine: &Engine, eye: Vec3, dir: Vec3) -> Vec3 {
    let to = engine.pivot - eye;
    let axis = dir.abs().max_position();
    eye + dir * (to[axis] / dir[axis]).max(0.0)
}

/// Nearest visible object hit by a ray, and how far along the ray.
pub fn nearest_hit(engine: &Engine, (eye, dir): (Vec3, Vec3)) -> Option<(f32, usize)> {
    let mut nearest: Option<(f32, usize)> = None;
    for ((part, world), visible) in engine.parts.iter().zip(&engine.world).zip(&engine.visible) {
        if !visible {
            continue;
        }
        // The ray parameter is the same in the part's frame, so hits of different parts compare.
        let to_part = world.inverse();
        let (o, d) = (to_part.transform_point3(eye), to_part.transform_vector3(dir));
        for triangle in &part.mesh.tri {
            if let Some(t) = ray_triangle(o, d, part.mesh.corners(triangle))
                && nearest.is_none_or(|(best, _)| t < best)
            {
                nearest = Some((t, part.object));
            }
        }
    }
    nearest
}

/// Moeller-Trumbore, both sides.
fn ray_triangle(origin: Vec3, dir: Vec3, [a, b, c]: [Vec3; 3]) -> Option<f32> {
    let (e1, e2) = (b - a, c - a);
    let p = dir.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-12 {
        return None;
    }
    let s = origin - a;
    let u = s.dot(p) / det;
    let q = s.cross(e1);
    let v = dir.dot(q) / det;
    let t = e2.dot(q) / det;
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0 && t > 0.0).then_some(t)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn picking_works_in_scaled_frames_and_from_both_sides() {
        let triangle = [Vec3::ZERO, Vec3::X, Vec3::Y];
        let above = Vec3::new(0.2, 0.2, 2.0);
        assert_eq!(ray_triangle(above, -Vec3::Z * 0.5, triangle), Some(4.0));
        assert_eq!(ray_triangle(-above, Vec3::Z, triangle), None);
        assert!(ray_triangle(Vec3::new(0.2, 0.2, -1.0), Vec3::Z, triangle).is_some());
        assert!(ray_triangle(above, Vec3::Z, triangle).is_none());
    }
}
