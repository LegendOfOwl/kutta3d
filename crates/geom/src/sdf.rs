//! Triangle mesh to signed distance field: exact point-triangle distance in a
//! narrow band, sign by a three-axis ray vote so that one bad column cannot
//! leak "inside" across the grid.

use crate::mesh::TriMesh;
use crate::types::Sdf;
use glam::{Vec3, vec3};
use rayon::prelude::*;

/// Band half width in voxels.
const BAND: f32 = 5.0;
pub const MAX_VOXELS: u64 = 24_000_000;

/// Bake `mesh` at voxel size `vox` (mesh units; coarsened if the grid would
/// exceed `MAX_VOXELS`). `shell = Some(t)` treats the mesh as an open surface
/// of half thickness t.
pub fn bake(mesh: &TriMesh, vox: f32, shell: Option<f32>) -> Sdf {
    let mut vox = crate::finite_or(vox, 1e-5).clamp(1e-5, f32::MAX / 16.0);
    let empty = |vox| Sdf { dims: [2; 3], origin: Vec3::ZERO, vox, band: BAND * vox, data: vec![BAND * vox; 8] };
    let (lo, hi) = if mesh.pos.is_empty() { (Vec3::ZERO, Vec3::ZERO) } else { mesh.bounds() };
    let ext = hi - lo;
    // Invalid coordinates cannot converge in either grid sizing or triangle subdivision.
    if !ext.is_finite() || mesh.pos.iter().any(|p| !p.is_finite())
        || mesh.tri.iter().flatten().any(|&i| i as usize >= mesh.pos.len())
    {
        return empty(vox);
    }
    let t = crate::finite_or(shell.unwrap_or(0.0), 0.0).max(0.0) as f64;
    let (dims, pad) = loop {
        let pad = (BAND as f64 + t / vox as f64).ceil() + 1.0;
        let d = ext.to_array().map(|v| (v as f64 / vox as f64).ceil() + 2.0 * pad + 1.0);
        let n = d.iter().product::<f64>();
        if n <= MAX_VOXELS as f64 {
            break (d.map(|v| v as usize), pad as f32);
        }
        let next = vox as f64 * (n / MAX_VOXELS as f64).cbrt().max(1.01);
        if next > (f32::MAX / 16.0) as f64 {
            return empty(vox);
        }
        vox = next as f32;
    };
    let origin = lo - Vec3::splat(pad * vox);
    if !origin.is_finite() {
        return empty(vox);
    }
    // Work in voxel units.
    let tris: Vec<[Vec3; 3]> = mesh.tri.iter().map(|i| mesh.corners(i).map(|p| (p - lo) / vox + Vec3::splat(pad))).collect();
    let t = t as f32;
    let reach = BAND + t / vox;
    let mut data = unsigned(&tris, dims, reach);
    let [nx, ny, nz] = dims;

    if shell.is_some() {
        data.par_iter_mut().for_each(|d| *d = (d.sqrt() * vox - t).clamp(-BAND * vox, BAND * vox));
    } else {
        let wound = mesh.open_edge_fraction() <= 0.02;
        let cols: Vec<Columns> = (0..3).into_par_iter().map(|a| Columns::new(&tris, dims, a)).collect();
        data.par_chunks_mut(nx * ny).enumerate().for_each(|(z, slice)| {
            let mut votes = vec![0u8; nx * ny];
            for y in 0..ny {
                cols[0].walk(y + ny * z, nx, wound, |x| votes[x + nx * y] += 1);
            }
            for x in 0..nx {
                cols[1].walk(z + nz * x, ny, wound, |y| votes[x + nx * y] += 1);
            }
            for (c, v) in votes.iter_mut().enumerate() {
                let (mut sum, mut count) = (0i32, 0u32);
                for &(_, w, s) in cols[2].column(c) {
                    if w > z as f32 {
                        sum += s as i32;
                        count += 1;
                    }
                }
                *v += if wound { (sum != 0) as u8 } else { (count & 1) as u8 };
            }
            for (d, v) in slice.iter_mut().zip(votes) {
                let dist = (d.sqrt() * vox).min(BAND * vox);
                *d = if v >= 2 { -dist } else { dist };
            }
        });
    }
    Sdf { dims: dims.map(|d| d as u32), origin, vox, band: BAND * vox, data }
}

/// Squared distance (voxel units) to the surface, capped at reach^2.
fn unsigned(tris: &[[Vec3; 3]], [nx, ny, nz]: [usize; 3], reach: f32) -> Vec<f32> {
    // Small pieces keep the bounding boxes tight.
    let mut pieces: Vec<[Vec3; 3]> = Vec::with_capacity(tris.len());
    let mut stack: Vec<[Vec3; 3]> = vec![];
    for t in tris {
        stack.push(*t);
        while let Some([a, b, c]) = stack.pop() {
            let l = [a.distance_squared(b), b.distance_squared(c), c.distance_squared(a)];
            let k = (0..3).max_by(|&i, &j| l[i].total_cmp(&l[j])).unwrap();
            if l[k] <= 64.0 {
                pieces.push([a, b, c]);
                continue;
            }
            let v = [a, b, c];
            let (p, q, r) = (v[k], v[(k + 1) % 3], v[(k + 2) % 3]);
            let m = (p + q) * 0.5;
            stack.push([p, m, r]);
            stack.push([m, q, r]);
        }
    }
    const SLAB: usize = 4;
    let mut bins: Vec<Vec<u32>> = vec![vec![]; nz.div_ceil(SLAB)];
    for (i, [a, b, c]) in pieces.iter().enumerate() {
        let z0 = (a.z.min(b.z).min(c.z) - reach).max(0.0) as usize / SLAB;
        let z1 = ((a.z.max(b.z).max(c.z) + reach) as usize / SLAB).min(bins.len() - 1);
        for bin in &mut bins[z0..=z1] {
            bin.push(i as u32);
        }
    }
    let mut data = vec![reach * reach; nx * ny * nz];
    data.par_chunks_mut(nx * ny * SLAB).zip(bins.par_iter()).enumerate().for_each(|(s, (chunk, bin))| {
        let zbase = s * SLAB;
        let zend = zbase + chunk.len() / (nx * ny);
        for &i in bin {
            let [a, b, c] = pieces[i as usize];
            let normal = (b - a).cross(c - a);
            if normal.length_squared() < 1e-12 {
                continue; // its edges belong to neighbouring faces
            }
            let n = normal.normalize();
            let lo = (a.min(b).min(c) - Vec3::splat(reach)).max(Vec3::ZERO).ceil();
            let hi = a.max(b).max(c) + Vec3::splat(reach);
            for z in (lo.z as usize).max(zbase)..zend.min(hi.z.floor() as usize + 1) {
                for y in lo.y as usize..ny.min(hi.y.floor() as usize + 1) {
                    // Restrict the row to the slab |plane distance| <= reach.
                    let base = n.y * (y as f32 - a.y) + n.z * (z as f32 - a.z) - n.x * a.x;
                    let (mut x0, mut x1) = (lo.x, hi.x.min(nx as f32 - 1.0));
                    if n.x.abs() > 1e-4 {
                        let (p, q) = ((-reach - base) / n.x, (reach - base) / n.x);
                        x0 = x0.max(p.min(q).ceil());
                        x1 = x1.min(p.max(q));
                    } else if base.abs() > reach + 1.0 {
                        continue;
                    }
                    if x1 < x0 {
                        continue;
                    }
                    let row = nx * (y + ny * (z - zbase));
                    for x in x0 as usize..=x1.floor() as usize {
                        let pd = base + n.x * x as f32;
                        let best = &mut chunk[row + x];
                        if pd * pd < *best {
                            *best = best.min(dist2(vec3(x as f32, y as f32, z as f32), a, b, c));
                        }
                    }
                }
            }
        }
    });
    data
}

/// Squared point-triangle distance (Ericson, Real-Time Collision Detection 5.1.5).
pub(crate) fn dist2(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f32 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.length_squared();
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return bp.length_squared();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return (ap - ab * (d1 / (d1 - d3))).length_squared();
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return cp.length_squared();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return (ap - ac * (d2 / (d2 - d6))).length_squared();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        return (bp - (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)))).length_squared();
    }
    let k = 1.0 / (va + vb + vc);
    (ap - ab * (vb * k) - ac * (vc * k)).length_squared()
}

/// Surface crossings of the grid lines along one axis, sorted per line.
struct Columns {
    start: Vec<u32>,
    hits: Vec<(u32, f32, i8)>,
}

impl Columns {
    fn new(tris: &[[Vec3; 3]], dims: [usize; 3], axis: usize) -> Columns {
        let (iu, iv) = ((axis + 1) % 3, (axis + 2) % 3);
        let (nu, nv) = (dims[iu], dims[iv]);
        // Rays sit a hair off the sample points so they rarely hit an edge exactly.
        const JU: f64 = 1.3e-3;
        const JV: f64 = 0.7e-3;
        // Evaluated in a canonical vertex order, so two triangles sharing an edge agree exactly.
        let edge = |a: (f64, f64), b: (f64, f64), p: (f64, f64)| {
            let f = |a: (f64, f64), b: (f64, f64)| (b.0 - a.0) * (p.1 - a.1) - (b.1 - a.1) * (p.0 - a.0);
            if a <= b { f(a, b) } else { -f(b, a) }
        };
        let owns = |a: (f64, f64), b: (f64, f64), e: f64| e > 0.0 || (e == 0.0 && (b.1 > a.1 || (b.1 == a.1 && b.0 < a.0)));
        let mut hits = vec![];
        for t in tris {
            let mut q = t.map(|p| (p[iu] as f64, p[iv] as f64));
            let mut w = t.map(|p| p[axis] as f64);
            let area = (q[1].0 - q[0].0) * (q[2].1 - q[0].1) - (q[1].1 - q[0].1) * (q[2].0 - q[0].0);
            if area == 0.0 {
                continue;
            }
            let sign = if area > 0.0 { 1i8 } else { -1 };
            if area < 0.0 {
                q.swap(1, 2);
                w.swap(1, 2);
            }
            let u0 = (q[0].0.min(q[1].0).min(q[2].0) - JU).ceil().max(0.0) as usize;
            let u1 = (q[0].0.max(q[1].0).max(q[2].0) - JU).floor().min(nu as f64 - 1.0) as usize;
            let v0 = (q[0].1.min(q[1].1).min(q[2].1) - JV).ceil().max(0.0) as usize;
            let v1 = (q[0].1.max(q[1].1).max(q[2].1) - JV).floor().min(nv as f64 - 1.0) as usize;
            for v in v0..=v1 {
                for u in u0..=u1 {
                    let p = (u as f64 + JU, v as f64 + JV);
                    let e = [edge(q[1], q[2], p), edge(q[2], q[0], p), edge(q[0], q[1], p)];
                    if owns(q[1], q[2], e[0]) && owns(q[2], q[0], e[1]) && owns(q[0], q[1], e[2]) {
                        let at = (e[0] * w[0] + e[1] * w[1] + e[2] * w[2]) / (e[0] + e[1] + e[2]);
                        hits.push(((u + nu * v) as u32, at as f32, sign));
                    }
                }
            }
        }
        hits.sort_unstable_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        let mut start = vec![0u32; nu * nv + 1];
        for h in &hits {
            start[h.0 as usize + 1] += 1;
        }
        for i in 1..start.len() {
            start[i] += start[i - 1];
        }
        Columns { start, hits }
    }

    fn column(&self, c: usize) -> &[(u32, f32, i8)] {
        &self.hits[self.start[c] as usize..self.start[c + 1] as usize]
    }

    /// Call `inside(i)` for every sample 0..len of line `c` that is inside, looking toward +axis.
    fn walk(&self, c: usize, len: usize, wound: bool, mut inside: impl FnMut(usize)) {
        let hits = self.column(c);
        if hits.is_empty() {
            return;
        }
        let mut sum: i32 = hits.iter().map(|h| h.2 as i32).sum();
        let mut k = 0;
        for i in 0..len {
            while k < hits.len() && hits[k].1 <= i as f32 {
                sum -= hits[k].2 as i32;
                k += 1;
            }
            if if wound { sum != 0 } else { (hits.len() - k) & 1 == 1 } {
                inside(i);
            }
        }
    }
}

/// Trilinear lookup at a part-local point; outside the grid reads as +band.
pub fn sample(s: &Sdf, p: Vec3) -> f32 {
    let c = (p - s.origin) / s.vox;
    let max = vec3(s.dims[0] as f32, s.dims[1] as f32, s.dims[2] as f32) - Vec3::ONE;
    if c.min_element() < 0.0 || c.cmpgt(max).any() {
        return s.band;
    }
    let i = c.floor().min(max - Vec3::ONE);
    let f = c - i;
    let (nx, ny) = (s.dims[0] as usize, s.dims[1] as usize);
    let at = |x: usize, y: usize, z: usize| s.data[i.x as usize + x + nx * (i.y as usize + y + ny * (i.z as usize + z))];
    let lerp = |a: f32, b: f32, t: f32| a + (b - a) * t;
    let face = |z| lerp(lerp(at(0, 0, z), at(1, 0, z), f.x), lerp(at(0, 1, z), at(1, 1, z), f.x), f.y);
    lerp(face(0), face(1), f.z)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh;
    use crate::profile::{self, Profile};
    use crate::wing::{self, WingParams};
    use glam::{Vec2, vec2};

    fn each(s: &Sdf, mut f: impl FnMut(Vec3, f32)) {
        let [nx, ny, _] = s.dims.map(|d| d as usize);
        for (i, &d) in s.data.iter().enumerate() {
            let p = s.origin + vec3((i % nx) as f32, (i / nx % ny) as f32, (i / nx / ny) as f32) * s.vox;
            f(p, d);
        }
    }

    fn against(s: &Sdf, tol: f32, exact: impl Fn(Vec3) -> f32) {
        let (mut signs, mut worst) = (0, 0.0f32);
        each(s, |p, d| {
            let e = exact(p);
            if e.abs() > tol && (e < 0.0) != (d < 0.0) {
                signs += 1;
            }
            if e.abs() < 0.8 * s.band {
                worst = worst.max((d - e).abs());
            }
        });
        assert_eq!(signs, 0, "sign errors");
        assert!(worst < tol, "distance error {worst}");
    }

    #[test]
    fn sphere_and_box_match_analytic() {
        let m = mesh::ellipsoid(Vec3::ONE);
        against(&bake(&m, 0.031, None), 0.004, |p| p.length() - 0.5);
        let b = vec3(1.0, 0.4, 0.7);
        let exact = |p: Vec3| {
            let q = p.abs() - b * 0.5;
            q.max(Vec3::ZERO).length() + q.max_element().min(0.0)
        };
        against(&bake(&mesh::cuboid(b), 0.033, None), 2e-4, exact);
        // Faces exactly on sample planes must not leak.
        against(&bake(&mesh::cuboid(b), 0.05, None), 2e-4, exact);
    }

    /// A slice of a straight wing against point-in-polygon, including the thin tail.
    #[test]
    fn wing_slice_signs() {
        let p = WingParams { taper: 1.0, sweep_deg: 0.0, controls: vec![], ..Default::default() };
        let m = &wing::build(&p)[0].mesh;
        for vox in [0.008, 0.021, 0.04] {
            let s = bake(m, vox, None);
            let poly: Vec<Vec2> = Profile::Naca("2412".into()).outline().iter().map(|q| *q - vec2(0.25, 0.0)).collect();
            let edge_dist = |q: Vec2| {
                (0..poly.len())
                    .map(|i| {
                        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                        let t = ((q - a).dot(b - a) / (b - a).length_squared().max(1e-12)).clamp(0.0, 1.0);
                        q.distance(a.lerp(b, t))
                    })
                    .fold(f32::MAX, f32::min)
            };
            let (mut checked, mut bad) = (0, 0);
            each(&s, |p, d| {
                if p.z.abs() > 2.0 {
                    return;
                }
                let q = vec2(p.x, p.y);
                let far = edge_dist(q) > 0.0025;
                if far {
                    checked += 1;
                    if profile::inside(q, &poly) != (d < 0.0) {
                        bad += 1;
                    }
                }
            });
            assert!(checked > 1000 && bad == 0, "vox {vox}: {bad}/{checked}");
        }
    }

    #[test]
    fn open_meshes_and_shells() {
        let mut m = mesh::ellipsoid(Vec3::ONE);
        m.tri.truncate(m.tri.len() * 9 / 10);
        assert!(m.open_edge_fraction() > 0.0);
        let s = bake(&m, 0.04, Some(0.05));
        assert!(sample(&s, Vec3::ZERO) > 0.0);
        assert!(sample(&s, vec3(-0.5, 0.0, 0.0)) < -0.03);
        let s = bake(&mesh::ellipsoid(Vec3::ONE), 0.04, Some(0.05));
        each(&s, |p, d| {
            let e = (p.length() - 0.5).abs() - 0.05;
            assert!(e.abs() < 0.01 || (e < 0.0) == (d < 0.0));
        });
    }

    #[test]
    fn voxel_cap_coarsens() {
        let s = bake(&mesh::cuboid(Vec3::splat(1.0)), 0.001, None);
        assert!(s.data.len() as u64 <= MAX_VOXELS && s.vox > 0.001);
    }

    #[test]
    fn bad_geometry_bakes_as_empty_space() {
        for (lo, hi) in [(f32::NAN, 1.0), (0.0, f32::INFINITY), (-2e38, 2e38)] {
            let m = TriMesh { pos: vec![vec3(lo, 0.0, 0.0), vec3(hi, 0.0, 0.0), Vec3::Y], tri: vec![[0, 1, 2]], ..Default::default() };
            let s = bake(&m, 0.05, None);
            assert!(s.origin.is_finite() && s.vox.is_finite());
            assert!(s.data.iter().all(|&d| d == s.band && d > 0.0));
            assert_eq!(sample(&s, Vec3::ZERO), s.band);
        }
    }

    /// cargo test --release -p k3d-geom bake_time -- --nocapture
    #[test]
    fn bake_time() {
        let m = &wing::build(&WingParams::default())[0].mesh;
        for vox in [0.012, 0.01] {
            let t = std::time::Instant::now();
            let s = bake(m, vox, None);
            println!("wing main {} tris -> {:?} in {:?}", m.tri.len(), s.dims, t.elapsed());
        }
    }
}
