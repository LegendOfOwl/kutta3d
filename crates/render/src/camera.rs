//! Orbit camera. Yaw 0 looks along -z (x to the right, y up: the side view of
//! the 2D original); positive yaw moves the eye downstream.

use glam::{Mat4, Vec2, Vec3, Vec4, vec3, vec4};
use serde::{Deserialize, Serialize};

/// Just short of straight up or down, where "up on the screen" stays defined.
pub const PITCH_LIMIT: f32 = 1.553; // 89 degrees

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Camera {
    pub target: Vec3,
    /// Radians.
    pub yaw: f32,
    /// Radians, positive looks down on the model. Clamped to +-89 degrees.
    pub pitch: f32,
    pub dist: f32,
    pub fov_deg: f32,
    /// Radians, tilts the horizon; positive turns the camera clockwise.
    #[serde(default)]
    pub roll: f32,
}

impl Default for Camera {
    fn default() -> Self {
        // Upstream, above and to the side: the leading edge faces the viewer
        // and the wake runs away to the right.
        Camera { target: vec3(0.6, 0.0, 0.0), yaw: -0.62, pitch: 0.36, dist: 9.0, fov_deg: 35.0, roll: 0.0 }
    }
}

impl Camera {
    fn pitch_c(&self) -> f32 {
        self.pitch.clamp(-PITCH_LIMIT, PITCH_LIMIT)
    }

    pub fn eye(&self) -> Vec3 {
        self.target - self.forward() * self.dist.max(1e-3)
    }

    pub fn forward(&self) -> Vec3 {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch_c().sin_cos();
        -vec3(sy * cp, sp, cy * cp)
    }

    pub fn right(&self) -> Vec3 {
        let (sy, cy) = self.yaw.sin_cos();
        let level = vec3(cy, 0.0, -sy);
        let (sr, cr) = self.roll.sin_cos();
        level * cr - level.cross(self.forward()) * sr
    }

    pub fn up(&self) -> Vec3 {
        self.right().cross(self.forward())
    }

    pub fn near(&self) -> f32 {
        self.dist.max(1e-3) * 0.01
    }

    fn focal(&self) -> f32 {
        1.0 / (self.fov_deg.clamp(5.0, 120.0).to_radians() * 0.5).tan()
    }

    pub fn view(&self) -> Mat4 {
        let (r, u, b, e) = (self.right(), self.up(), -self.forward(), self.eye());
        Mat4::from_cols(
            vec4(r.x, u.x, b.x, 0.0),
            vec4(r.y, u.y, b.y, 0.0),
            vec4(r.z, u.z, b.z, 0.0),
            vec4(-r.dot(e), -u.dot(e), -b.dot(e), 1.0),
        )
    }

    /// Infinite far plane, reversed z (1 at the near plane, 0 at infinity).
    pub fn proj(&self, aspect: f32) -> Mat4 {
        let f = self.focal();
        Mat4::from_cols(
            vec4(f / aspect.max(1e-3), 0.0, 0.0, 0.0),
            vec4(0.0, f, 0.0, 0.0),
            vec4(0.0, 0.0, 0.0, -1.0),
            vec4(0.0, 0.0, self.near(), 0.0),
        )
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        self.proj(aspect) * self.view()
    }

    /// Picking ray through a point in normalized device coordinates (x right,
    /// y up, both -1..1). Returns origin and unit direction.
    pub fn ray(&self, ndc: Vec2, aspect: f32) -> (Vec3, Vec3) {
        let f = self.focal();
        let d = self.forward() + self.right() * (ndc.x * aspect / f) + self.up() * (ndc.y / f);
        (self.eye(), d.normalize())
    }

    /// World point to normalized device coordinates; `None` behind the camera.
    pub fn project(&self, p: Vec3, aspect: f32) -> Option<Vec2> {
        let c: Vec4 = self.view_proj(aspect) * p.extend(1.0);
        (c.w > self.near() * 0.5).then(|| Vec2::new(c.x, c.y) / c.w)
    }

    /// World size of one pixel at point `p`: for gizmos of constant screen size.
    pub fn pixel_size(&self, p: Vec3, height_px: f32) -> f32 {
        2.0 * (p - self.eye()).dot(self.forward()).max(self.near()) / (self.focal() * height_px.max(1.0))
    }

    pub fn orbit(&mut self, dyaw: f32, dpitch: f32) {
        self.yaw = (self.yaw + dyaw).rem_euclid(std::f32::consts::TAU);
        self.pitch = (self.pitch + dpitch).clamp(-PITCH_LIMIT, PITCH_LIMIT);
    }

    /// Move the target so that the point under the cursor follows it. `d` is in
    /// pixels, y down.
    pub fn pan(&mut self, d: Vec2, height_px: f32) {
        let s = self.pixel_size(self.target, height_px);
        self.target += (self.up() * d.y - self.right() * d.x) * s;
    }

    /// Fit a box into the view, keeping the direction.
    pub fn frame(&mut self, lo: Vec3, hi: Vec3, aspect: f32) {
        if !(lo.is_finite() && hi.is_finite()) || lo.cmpgt(hi).any() {
            return;
        }
        self.target = (lo + hi) * 0.5;
        let (f, r, u, k) = (self.forward(), self.right(), self.up(), self.focal());
        let mut dist = 1e-2f32;
        for i in 0..8 {
            let c = Vec3::select(glam::BVec3::new(i & 1 > 0, i & 2 > 0, i & 4 > 0), hi, lo) - self.target;
            let need = (c.dot(r).abs() * k / aspect.max(1e-3)).max(c.dot(u).abs() * k);
            dist = dist.max(need - c.dot(f));
        }
        self.dist = dist * 1.15;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ray_and_project_are_inverse() {
        for (yaw, pitch) in [(0.0, 0.0), (0.7, 0.4), (-2.5, -1.2), (3.0, 1.55), (1.0, -9.0)] {
            let c = Camera { yaw, pitch, dist: 7.0, target: vec3(1.0, 0.3, -0.5), fov_deg: 40.0, roll: 0.2 };
            for ndc in [Vec2::ZERO, Vec2::new(0.8, -0.6), Vec2::new(-1.0, 1.0)] {
                let (o, d) = c.ray(ndc, 1.7);
                let back = c.project(o + d * 5.0, 1.7).unwrap();
                assert!((back - ndc).length() < 1e-3, "{back} {ndc}");
                assert!(c.project(o - d * 5.0, 1.7).is_none());
            }
        }
    }

    #[test]
    fn axes_and_depth() {
        let c = Camera { yaw: 0.0, pitch: 0.0, dist: 5.0, target: Vec3::ZERO, fov_deg: 40.0, roll: 0.0 };
        assert!((c.eye() - vec3(0.0, 0.0, 5.0)).length() < 1e-5);
        assert!(c.project(vec3(1.0, 0.0, 0.0), 1.0).unwrap().x > 0.1);
        assert!(c.project(vec3(0.0, 1.0, 0.0), 1.0).unwrap().y > 0.1);
        // Reversed z: nearer is larger.
        let z = |p: Vec3| {
            let q = c.view_proj(1.0) * p.extend(1.0);
            q.z / q.w
        };
        assert!(z(vec3(0.0, 0.0, 1.0)) > z(Vec3::ZERO));
        assert!((c.view_proj(1.5).inverse() * c.view_proj(1.5) - Mat4::IDENTITY).abs_diff_eq(Mat4::ZERO, 1e-3));
    }

    #[test]
    fn frame_keeps_every_corner_in_view() {
        let (lo, hi) = (vec3(-0.3, -0.2, -3.0), vec3(0.8, 0.3, 3.0));
        for (yaw, pitch) in [(0.0, 0.0), (1.57, 0.2), (-0.6, 0.4), (0.0, 1.5)] {
            let mut c = Camera { yaw, pitch, ..Default::default() };
            c.frame(lo, hi, 1.6);
            for x in [lo.x, hi.x] {
                for y in [lo.y, hi.y] {
                    for z in [lo.z, hi.z] {
                        let p = c.project(vec3(x, y, z), 1.6).unwrap();
                        assert!(p.abs().max_element() <= 1.0, "{p}");
                    }
                }
            }
        }
    }

    #[test]
    fn pan_follows_the_cursor() {
        let mut c = Camera::default();
        let p = c.target;
        c.pan(Vec2::new(100.0, 40.0), 900.0);
        let q = c.project(p, 1.6).unwrap();
        assert!((q.x * 0.5 * 1.6 * 900.0 - 100.0).abs() < 1.0 && (-q.y * 0.5 * 900.0 - 40.0).abs() < 1.0, "{q}");
    }
}
