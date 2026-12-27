//! Bodies of triangles with their parts, the diameter as the unit, the wind along x.

use glam::{Mat4, Vec2, Vec3};
use k3d_gas::les::Mesh;
use k3d_geom::{mesh, mesh::TriMesh, rocket::RocketParams};
use std::f32::consts::TAU;

pub const PARTS: [&str; 3] = ["body", "fins", "base"];

/// The triangles from `fins` on belong to those; what looks downstream at the back of the body is its base.
pub fn body(m: &TriMesh, fins: usize) -> Mesh {
    let base = |t: &[u32; 3]| {
        let [a, b, c] = m.corners(t);
        (b - a).cross(c - a).normalize_or_zero().x > 0.99
    };
    let parts = m.tri.iter().enumerate().map(|(i, t)| if i >= fins { 1 } else { 2 * u8::from(base(t)) }).collect();
    Mesh::new(m.tri.iter().map(|t| m.corners(t).map(|p| p.to_array().map(f64::from))).collect(), parts, m.open_edge_fraction() < 0.02).unwrap()
}

/// NACA RM-10 (Report 1160, figure 1) in lengths of 1/15 of the whole parabola: a body of 12.2 diameters, four fins swept by 60 degrees with
/// sections of circular arcs, a tenth thick across the front edge.
pub fn rm10(fins: bool) -> Mesh {
    const L: f32 = 15.0;
    const END: f32 = 0.8133 * L;
    let radius = |x: f32| x / 7.5 * (1.0 - x / L);
    // The first ring and the last one close the ends.
    let mut m = mesh::revolve(402, 240, Vec2::ONE, |t| {
        let k = (t * 402.0).round();
        if k > 401.5 { (END, 0.0) } else { (k / 401.0 * END, radius(k / 401.0 * END)) }
    });
    let count = m.tri.len();
    if fins {
        let (chord, thick) = (0.0504 * 2.0 * L, 0.00504 * L);
        let (root, tip) = (radius(0.7167 * L), 0.0997 * L);
        const HALF: usize = 24;
        let outline = |front: f32| -> Vec<Vec2> {
            let bow = |s: f32| 2.0 * thick * s * (1.0 - s);
            let up = (0..HALF).map(|i| i as f32 / HALF as f32).map(|s| Vec2::new(front + chord * (1.0 - s), bow(s)));
            let down = (0..HALF).map(|i| i as f32 / HALF as f32).map(|s| Vec2::new(front + chord * s, -bow(s)));
            up.chain(down).collect()
        };
        let front = |r: f32| 0.7167 * L + (r - root) * 3f32.sqrt();
        // The root stays within the body, which narrows.
        let sections = [0.5 * radius(END), root, tip].map(|r| (r, outline(front(r))));
        let rings: Vec<Vec<Vec3>> = sections.iter().map(|(r, o)| o.iter().map(|p| p.extend(*r)).collect()).collect();
        let mut fin = mesh::loft(&rings, [&sections[0].1, &sections[2].1]);
        if fin.volume() < 0.0 {
            fin.tri.iter_mut().for_each(|t| t.swap(1, 2));
        }
        (0..4).for_each(|i| m.append(&fin.clone().transformed(Mat4::from_rotation_x(TAU * i as f32 / 4.0))));
    }
    body(&m, count)
}

/// A rocket of the program.
pub fn rocket(p: &RocketParams) -> Mesh {
    let alone = RocketParams { fins: 0, ..p.clone() }.mesh().tri.len();
    let size = Mat4::from_scale(Vec3::splat(1.0 / p.body_diameter()));
    body(&p.mesh().transformed(size), alone)
}

/// A cone from the origin along x with a flat end.
pub fn cone(half: f32, length: f32) -> Mesh {
    let m = mesh::revolve(2, 720, Vec2::ONE, |t| [(0.0, 0.0), (length, length * half.to_radians().tan()), (length, 0.0)][(2.0 * t).round() as usize]);
    body(&m, usize::MAX)
}

/// From `from` to the end at x = 0.
pub fn cylinder(from: f32, radius: f32) -> Mesh {
    let m = mesh::revolve(3, 720, Vec2::ONE, |t| [(from, 0.0), (from, radius), (0.0, radius), (0.0, 0.0)][(3.0 * t).round() as usize]);
    body(&m, usize::MAX)
}
