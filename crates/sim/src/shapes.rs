//! Analytic distance fields for tests and the validation example, independent
//! of the mesh baker in k3d-geom.

use glam::{Vec2, Vec3, vec2, vec3};
use k3d_geom::types::Sdf;
use std::sync::Arc;

/// Sample `dist` over the box `lo..hi` plus padding.
pub fn bake(lo: Vec3, hi: Vec3, vox: f32, dist: impl Fn(Vec3) -> f32) -> Arc<Sdf> {
    let band = 5.0 * vox;
    let origin = lo - 6.0 * vox;
    let dims = ((hi - lo) / vox + 13.0).ceil().as_uvec3();
    let mut data = Vec::with_capacity((dims.x * dims.y * dims.z) as usize);
    for z in 0..dims.z {
        for y in 0..dims.y {
            for x in 0..dims.x {
                data.push(dist(origin + vec3(x as f32, y as f32, z as f32) * vox).clamp(-band, band));
            }
        }
    }
    Arc::new(Sdf { dims: dims.to_array(), origin, vox, band, data })
}

pub fn sphere(d: f32, vox: f32) -> Arc<Sdf> {
    let r = Vec3::splat(0.5 * d);
    bake(-r, r, vox, |p| p.length() - 0.5 * d)
}

pub fn cuboid(size: Vec3, vox: f32) -> Arc<Sdf> {
    let h = 0.5 * size;
    bake(-h, h, vox, |p| {
        let q = p.abs() - h;
        q.max(Vec3::ZERO).length() + q.max_element().min(0.0)
    })
}

/// A 2D distance swept along z over `-half..half` with flat ends.
pub fn extrude(lo: Vec2, hi: Vec2, half: f32, vox: f32, d2: impl Fn(Vec2) -> f32) -> Arc<Sdf> {
    use std::{cell::RefCell, collections::HashMap};
    // The section distance repeats in every z slice, so compute it only once.
    let memo: RefCell<HashMap<(u32, u32), f32>> = Default::default();
    bake(lo.extend(-half), hi.extend(half), vox, |p| {
        let a = *memo.borrow_mut().entry((p.x.to_bits(), p.y.to_bits())).or_insert_with(|| d2(p.truncate()));
        let q = vec2(a, p.z.abs() - half);
        q.max(Vec2::ZERO).length() + q.max_element().min(0.0)
    })
}

/// Cylinder along z.
pub fn cylinder(d: f32, half: f32, vox: f32) -> Arc<Sdf> {
    let r = Vec2::splat(0.5 * d);
    extrude(-r, r, half, vox, |p| p.length() - 0.5 * d)
}

/// A long plate along x from the origin on, `thick` high, with an elliptic nose `nose` long.
pub fn plate(length: f32, thick: f32, nose: f32, half: f32, vox: f32) -> Arc<Sdf> {
    let front = (0..=48).map(|i| {
        let (s, c) = (std::f32::consts::PI * (i as f32 / 48.0 + 0.5)).sin_cos();
        vec2(nose * (1.0 + c), 0.5 * thick * s)
    });
    let o: Vec<Vec2> = [vec2(length, 0.5 * thick)].into_iter().chain(front).chain([vec2(length, -0.5 * thick)]).collect();
    extrude(vec2(0.0, -0.5 * thick), vec2(length, 0.5 * thick), half, vox, |p| polygon(p, &o))
}

/// Signed distance to a closed polygon.
pub fn polygon(p: Vec2, o: &[Vec2]) -> f32 {
    let mut d = f32::MAX;
    let mut inside = false;
    for i in 0..o.len() {
        let (a, b) = (o[i], o[(i + 1) % o.len()]);
        let e = b - a;
        let t = ((p - a).dot(e) / e.length_squared().max(1e-20)).clamp(0.0, 1.0);
        d = d.min(p.distance(a + e * t));
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * e.x {
            inside = !inside;
        }
    }
    if inside { -d } else { d }
}

/// Rectangular wing of unit chord, quarter chord on the z axis.
pub fn wing(naca: &str, span: f32, vox: f32) -> Arc<Sdf> {
    let o: Vec<Vec2> = k3d_geom::profile::naca(naca, 60).unwrap().iter().map(|p| *p - vec2(0.25, 0.0)).collect();
    let lo = o.iter().fold(Vec2::MAX, |a, b| a.min(*b));
    let hi = o.iter().fold(Vec2::MIN, |a, b| a.max(*b));
    extrude(lo, hi, 0.5 * span, vox, |p| polygon(p, &o))
}
