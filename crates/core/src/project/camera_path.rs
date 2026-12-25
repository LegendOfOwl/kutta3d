//! Camera positions at given times, joined by a smooth path.

use k3d_render::Camera;
use serde::{Deserialize, Serialize};

/// A camera position. Angles in degrees, as people write them.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CameraKey {
    /// Seconds.
    pub t: f32,
    pub target: [f32; 3],
    pub yaw: f32,
    pub pitch: f32,
    pub dist: f32,
    #[serde(default = "default_fov")]
    pub fov: f32,
    /// Tilts the horizon.
    #[serde(default)]
    pub roll: f32,
}

fn default_fov() -> f32 {
    Camera::default().fov_deg
}

impl CameraKey {
    pub fn of(c: &Camera, t: f32) -> Self {
        // -180..180 reads better than 0..360, and paths take the short way more often.
        let yaw = (c.yaw.to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
        let (pitch, roll) = (c.pitch.to_degrees(), c.roll.to_degrees());
        CameraKey { t, target: c.target.to_array(), yaw, pitch, dist: c.dist, fov: c.fov_deg, roll }
    }

    /// Whether a key from a file can be looked through.
    pub(crate) fn is_sane(&self) -> bool {
        let all = [self.t, self.yaw, self.pitch, self.dist, self.fov, self.roll];
        all.iter().chain(&self.target).all(|v| v.is_finite()) && self.dist > 0.0 && (1.0..=170.0).contains(&self.fov) && self.t >= 0.0
    }

    pub fn camera(&self) -> Camera {
        Camera {
            target: self.target.into(),
            yaw: self.yaw.to_radians(),
            pitch: self.pitch.to_radians(),
            dist: self.dist,
            fov_deg: self.fov,
            roll: self.roll.to_radians(),
        }
    }
}

/// Value at `t` of a curve through `keys` (time, value), sorted by time. Cubic with the slopes of
/// Catmull and Rom, but flat at a turning point, so it never overshoots. With `ease` it starts
/// and stops gently; before the first and after the last key it holds.
pub(crate) fn curve(keys: &[[f32; 2]], t: f32, ease: bool) -> f32 {
    let (Some(first), Some(last)) = (keys.first(), keys.last()) else { return 0.0 };
    if t <= first[0] || keys.len() == 1 {
        return first[1];
    }
    if t >= last[0] {
        return last[1];
    }
    let i = keys.partition_point(|k| k[0] <= t) - 1;
    let step = |i: usize| (keys[i + 1][1] - keys[i][1]) / (keys[i + 1][0] - keys[i][0]).max(1e-6);
    let slope = |k: usize| {
        if k == 0 || k + 1 == keys.len() {
            return if ease { 0.0 } else { step(k.min(keys.len() - 2)) };
        }
        let (a, b) = (step(k - 1), step(k));
        if a * b <= 0.0 { 0.0 } else { 2.0 * a * b / (a + b) }
    };
    let h = keys[i + 1][0] - keys[i][0];
    let s = (t - keys[i][0]) / h;
    let (s2, s3) = (s * s, s * s * s);
    (2.0 * s3 - 3.0 * s2 + 1.0) * keys[i][1]
        + (s3 - 2.0 * s2 + s) * h * slope(i)
        + (3.0 * s2 - 2.0 * s3) * keys[i + 1][1]
        + (s3 - s2) * h * slope(i + 1)
}

/// The camera at time `t`; `keys` sorted by time.
pub fn camera_at(keys: &[CameraKey], t: f32, ease: bool) -> Option<Camera> {
    keys.first()?;
    let along = |f: &dyn Fn(&CameraKey) -> f32| curve(&keys.iter().map(|k| [k.t, f(k)]).collect::<Vec<_>>(), t, ease);
    let key = CameraKey {
        t,
        target: [0, 1, 2].map(|a| along(&|k| k.target[a])),
        yaw: along(&|k| k.yaw),
        pitch: along(&|k| k.pitch),
        // Equal ratios look like equal steps.
        dist: along(&|k| k.dist.max(1e-3).ln()).exp(),
        fov: along(&|k| k.fov),
        roll: along(&|k| k.roll),
    };
    Some(key.camera())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curves_pass_through_their_keys_without_overshoot() {
        let keys = [[0.0, 1.0], [1.0, 3.0], [3.0, 3.5], [4.0, 0.0]];
        for ease in [false, true] {
            for k in keys {
                assert!((curve(&keys, k[0], ease) - k[1]).abs() < 1e-5);
            }
            for i in -10..60 {
                let v = curve(&keys, i as f32 * 0.1, ease);
                assert!((-1e-4..=3.5001).contains(&v), "{v}");
            }
        }
        assert_eq!(curve(&[[2.0, 7.0]], 0.0, true), 7.0);
        // Eased ends stand still.
        assert!((curve(&keys, 0.01, true) - 1.0).abs() < 1e-3);
    }

    #[test]
    fn camera_keys_round_trip() {
        let c = Camera { yaw: -0.7, pitch: 0.4, roll: 0.1, dist: 5.0, ..Default::default() };
        let d = CameraKey::of(&c, 1.0).camera();
        assert!((c.eye() - d.eye()).length() < 1e-4 && (c.up() - d.up()).length() < 1e-5);
        assert!(camera_at(&[], 0.0, true).is_none());
        assert_eq!(camera_at(&[CameraKey::of(&c, 1.0)], 9.0, true).unwrap().dist, 5.0);
    }
}
