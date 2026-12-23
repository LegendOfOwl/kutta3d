//! Triangle meshes: lofts, primitives and STL/OBJ/GLB import.

use crate::profile::{self, resample};
use glam::{Mat4, Vec2, Vec3, vec3};
use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Clone, Default, Debug)]
pub struct TriMesh {
    pub pos: Vec<Vec3>,
    pub tri: Vec<[u32; 3]>,
    /// Index into `materials` per triangle. Empty when the mesh has no materials of its own.
    pub mat: Vec<u8>,
    pub materials: Vec<Material>,
}

/// How a surface looks. Only for the picture; the flow does not know it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Material {
    /// sRGB, 0..1.
    pub color: [f32; 3],
    /// 0 = mirror, 1 = chalk.
    pub rough: f32,
    pub metal: f32,
}

impl Default for Material {
    fn default() -> Self {
        Material { color: [0.78, 0.80, 0.84], rough: 0.45, metal: 0.0 }
    }
}

/// One corner for the renderer: position (3 x f32), normal and metalness (4 x snorm16), sRGB
/// colour and roughness (4 x unorm8).
pub type RenderVertex = [u32; 6];

impl TriMesh {
    pub fn bounds(&self) -> (Vec3, Vec3) {
        self.pos.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), p| (a.min(*p), b.max(*p)))
    }

    pub fn corners(&self, t: &[u32; 3]) -> [Vec3; 3] {
        t.map(|i| self.pos[i as usize])
    }

    /// Material indices are taken over as they are.
    pub fn append(&mut self, o: &TriMesh) {
        let base = self.pos.len() as u32;
        self.pos.extend(&o.pos);
        self.tri.extend(o.tri.iter().map(|t| t.map(|i| i + base)));
        self.mat.extend(&o.mat);
    }

    /// Add a piece in one material, which joins an equal one that is there already.
    fn append_in(&mut self, o: &TriMesh, m: Material) {
        let known = self.materials.iter().position(|k| *k == m);
        let i = known.unwrap_or_else(|| {
            // Nobody tells more than 256 apart; the rest take the last one.
            if self.materials.len() < 256 {
                self.materials.push(m);
            }
            self.materials.len() - 1
        });
        self.append(o);
        self.mat.resize(self.tri.len(), i as u8);
    }

    /// The material that covers the largest area.
    pub fn main_material(&self) -> Option<Material> {
        let mut area = vec![0.0f32; self.materials.len()];
        for (t, m) in self.tri.iter().zip(&self.mat) {
            let [a, b, c] = self.corners(t);
            if let Some(sum) = area.get_mut(*m as usize) {
                *sum += (b - a).cross(c - a).length();
            }
        }
        let largest = (0..area.len()).max_by(|a, b| area[*a].total_cmp(&area[*b]))?;
        Some(self.materials[largest])
    }

    pub fn transformed(mut self, m: Mat4) -> Self {
        for p in &mut self.pos {
            *p = m.transform_point3(*p);
        }
        if m.determinant() < 0.0 {
            for t in &mut self.tri {
                t.swap(1, 2);
            }
        }
        self
    }

    pub fn volume(&self) -> f32 {
        self.tri.iter().map(|t| self.corners(t)).map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum()
    }

    /// Area of the mesh's shadow along each axis (x = frontal, y = planform).
    pub fn projected_area(&self) -> Vec3 {
        // Half the summed |projected| area: exact for convex bodies and for
        // lofted wings; an overestimate for shapes that shadow themselves.
        self.tri
            .iter()
            .map(|t| self.corners(t))
            .map(|[a, b, c]| (b - a).cross(c - a).abs() * 0.25)
            .sum()
    }

    /// Share of edges that do not join exactly two opposed triangles. Zero for
    /// a watertight, consistently wound mesh.
    pub fn open_edge_fraction(&self) -> f32 {
        use std::collections::HashMap;
        // Importers often duplicate vertices per face, so match by position.
        let (lo, hi) = self.bounds();
        let q = 1e5 / (hi - lo).max_element().max(1e-9);
        let key = |i: u32| ((self.pos[i as usize] - lo) * q).round().as_ivec3().to_array();
        let mut e: HashMap<([i32; 3], [i32; 3]), i32> = HashMap::new();
        for t in &self.tri {
            for k in 0..3 {
                let (a, b) = (key(t[k]), key(t[(k + 1) % 3]));
                if a == b {
                    continue;
                }
                let (k, s) = if a < b { ((a, b), 1) } else { ((b, a), -1) };
                *e.entry(k).or_default() += s;
            }
        }
        if e.is_empty() {
            return 1.0;
        }
        e.values().filter(|v| **v != 0).count() as f32 / e.len() as f32
    }

    /// Flat vertex stream with normals smoothed across edges shallower than about 40 degrees.
    pub fn render_vertices(&self) -> Vec<RenderVertex> {
        use std::collections::HashMap;
        let (lo, hi) = self.bounds();
        let q = 1e4 / (hi - lo).max_element().max(1e-9);
        let key = |p: Vec3| ((p - lo) * q).round().as_ivec3().to_array();
        let look = |i: usize| self.mat.get(i).and_then(|m| self.materials.get(*m as usize)).copied().unwrap_or_default();
        let faces: Vec<([Vec3; 3], Vec3, Material)> = self
            .tri
            .iter()
            .enumerate()
            .map(|(i, t)| (self.corners(t), look(i)))
            .map(|(c, m)| (c, (c[1] - c[0]).cross(c[2] - c[0]), m))
            .filter(|(_, n, _)| n.length_squared() > 1e-20)
            .map(|(c, n, m)| (c, n.normalize(), m))
            .collect();
        // Faces around each place, as chains: (face normal weighted by the angle there, next).
        let mut first: HashMap<[i32; 3], u32> = HashMap::with_capacity(faces.len());
        let mut chain: Vec<(Vec3, Vec3, u32)> = Vec::with_capacity(faces.len() * 3);
        let mut heads = Vec::with_capacity(faces.len() * 3);
        for (c, n, _) in &faces {
            for k in 0..3 {
                let (a, b) = (c[(k + 1) % 3] - c[k], c[(k + 2) % 3] - c[k]);
                let angle = a.angle_between(b);
                let here = chain.len() as u32;
                let head = key(c[k]);
                let next = first.insert(head, here).unwrap_or(u32::MAX);
                chain.push((*n, *n * if angle.is_finite() { angle } else { 0.0 }, next));
                heads.push(head);
            }
        }
        let byte = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u32;
        let short = |v: f32| ((v.clamp(-1.0, 1.0) * 32767.0).round() as i16) as u16 as u32;
        let mut out = Vec::with_capacity(heads.len());
        for (f, (c, n, m)) in faces.iter().enumerate() {
            let [r, g, b] = m.color.map(byte);
            let color = r | g << 8 | b << 16 | byte(m.rough) << 24;
            for k in 0..3 {
                let (mut s, mut i) = (Vec3::ZERO, first[&heads[f * 3 + k]]);
                while let Some((normal, weighted, next)) = chain.get(i as usize) {
                    if normal.dot(*n) > 0.76 {
                        s += *weighted;
                    }
                    i = *next;
                }
                let (p, s) = (c[k], s.normalize_or(*n));
                let normal = [short(s.x) | short(s.y) << 16, short(s.z) | short(m.metal) << 16];
                out.push([p.x.to_bits(), p.y.to_bits(), p.z.to_bits(), normal[0], normal[1], color]);
            }
        }
        out
    }
}

/// Skin a sequence of rings (equal point counts, each counter-clockwise seen
/// from +z) and close both ends. Rings must be ordered along +z.
pub fn loft(rings: &[Vec<Vec3>], cap_shape: [&[Vec2]; 2]) -> TriMesh {
    let n = rings[0].len();
    let mut m = TriMesh::default();
    for r in rings {
        debug_assert_eq!(r.len(), n);
        m.pos.extend(r);
    }
    for k in 0..rings.len() - 1 {
        for i in 0..n {
            let j = (i + 1) % n;
            let (a, b) = ((k * n + i) as u32, (k * n + j) as u32);
            let (c, d) = (a + n as u32, b + n as u32);
            m.tri.push([a, b, d]);
            m.tri.push([a, d, c]);
        }
    }
    let last = ((rings.len() - 1) * n) as u32;
    m.tri.extend(profile::triangulate(cap_shape[0]).iter().map(|t| [t[0], t[2], t[1]]));
    m.tri.extend(profile::triangulate(cap_shape[1]).iter().map(|t| t.map(|i| i + last)));
    m
}

/// A section swept straight across the span, with optionally rounded edges:
/// the 3D reading of any 2D drawing (a car side view, a cat).
pub fn prism(outline: &[Vec2], width: f32, round: f32) -> TriMesh {
    // Keep the drawn vertices so corners stay crisp; only very dense outlines are thinned.
    let mut o = if outline.len() > 400 { resample(outline, 400) } else { outline.to_vec() };
    o.dedup_by(|a, b| a.distance(*b) < 1e-6);
    if o.len() > 1 && o[0].distance(o[o.len() - 1]) < 1e-6 {
        o.pop();
    }
    let o = profile::orient(o);
    let c = o.iter().sum::<Vec2>() / o.len() as f32;
    let half = width * 0.5;
    let round = crate::finite_or(round, 0.0).clamp(0.0, 1.0);
    // Quarter-ellipse shoulders, outermost station first: the section shrinks toward its centroid.
    let k = if round > 0.0 { 6 } else { 0 };
    let mut st: Vec<(f32, f32)> = (0..=k)
        .map(|i| {
            let a = std::f32::consts::FRAC_PI_2 * i as f32 / k.max(1) as f32;
            let s = if k == 0 { 1.0 } else { 1.0 - 0.45 * round * (1.0 - a.sin()) };
            (-half + round * half * (1.0 - a.cos()), s)
        })
        .collect();
    let mirror: Vec<(f32, f32)> = st.iter().rev().map(|s| (-s.0, s.1)).collect();
    st.extend(mirror);
    st.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-6);
    let rings: Vec<Vec<Vec3>> =
        st.iter().map(|(z, s)| o.iter().map(|p| (c + (*p - c) * *s).extend(*z)).collect()).collect();
    loft(&rings, [&o, &o])
}

/// Body of revolution about x. `r(t)` gives (x, radius) for t in 0..1, front to
/// back; both ends must have radius 0. `squash` scales height and width.
pub fn revolve(n: usize, m: usize, squash: Vec2, r: impl Fn(f32) -> (f32, f32)) -> TriMesh {
    let mut out = TriMesh::default();
    for i in 0..=n {
        let (x, rad) = r(i as f32 / n as f32);
        for j in 0..m {
            let a = std::f32::consts::TAU * j as f32 / m as f32;
            out.pos.push(vec3(x, rad * a.cos() * squash.x, rad * a.sin() * squash.y));
        }
    }
    for i in 0..n {
        for j in 0..m {
            let k = (j + 1) % m;
            let (a, b) = ((i * m + j) as u32, (i * m + k) as u32);
            let (c, d) = (a + m as u32, b + m as u32);
            out.tri.push([a, d, b]);
            out.tri.push([a, c, d]);
        }
    }
    if out.volume() < 0.0 {
        out.tri.iter_mut().for_each(|t| t.swap(1, 2));
    }
    out
}

pub fn ellipsoid(d: Vec3) -> TriMesh {
    use std::f32::consts::PI;
    revolve(48, 64, Vec2::new(d.y, d.z), |t| (-0.5 * d.x * (PI * t).cos(), 0.5 * (PI * t).sin().max(0.0)))
}

/// Cylinder of diameter `d` along the span (z).
pub fn cylinder(d: f32, len: f32) -> TriMesh {
    let o: Vec<Vec2> = (0..96)
        .map(|i| Vec2::from_angle(std::f32::consts::TAU * i as f32 / 96.0) * d * 0.5)
        .collect();
    let rings: Vec<Vec<Vec3>> = [-0.5, 0.5].iter().map(|z| o.iter().map(|p| p.extend(z * len)).collect()).collect();
    loft(&rings, [&o, &o])
}

pub fn cuboid(s: Vec3) -> TriMesh {
    let o: Vec<Vec2> =
        [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)].iter().map(|p| Vec2::new(p.0 * s.x, p.1 * s.y)).collect();
    let rings: Vec<Vec<Vec3>> = [-0.5, 0.5].iter().map(|z| o.iter().map(|p| p.extend(z * s.z)).collect()).collect();
    loft(&rings, [&o, &o])
}

/// Load STL, OBJ, GLB or glTF as one merged mesh in file coordinates.
pub fn load(path: &Path) -> Result<TriMesh, String> {
    let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    let m = match ext.as_str() {
        "stl" => load_stl(&std::fs::read(path).map_err(|e| e.to_string())?)?,
        "obj" => {
            let opt = tobj::LoadOptions { triangulate: true, single_index: true, ..Default::default() };
            let (models, library) = tobj::load_obj(path, &opt).map_err(|e| e.to_string())?;
            // Without its .mtl the model is still good, in one colour.
            let library = library.unwrap_or_default();
            let mut m = TriMesh::default();
            for o in models {
                let part = TriMesh {
                    pos: o.mesh.positions.chunks_exact(3).map(|c| vec3(c[0], c[1], c[2])).collect(),
                    tri: o.mesh.indices.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect(),
                    ..Default::default()
                };
                m.append_in(&part, o.mesh.material_id.and_then(|i| library.get(i)).map(obj_material).unwrap_or_default());
            }
            m
        }
        "glb" | "gltf" => {
            let (doc, buffers, images) = gltf::import(path).map_err(|e| e.to_string())?;
            let mut m = TriMesh::default();
            let scene = doc.default_scene().or_else(|| doc.scenes().next()).ok_or("glTF: no scene")?;
            for n in scene.nodes() {
                gltf_node(&n, Mat4::IDENTITY, &buffers, &images, &mut m);
            }
            m
        }
        _ => return Err(format!("unsupported format: .{ext}")),
    };
    if m.tri.is_empty() {
        return Err("no triangles in file".into());
    }
    if m.pos.iter().any(|p| !p.is_finite()) || m.tri.iter().flatten().any(|i| *i as usize >= m.pos.len()) {
        return Err("corrupt geometry".into());
    }
    Ok(m)
}

/// sRGB from linear light.
fn srgb(c: f32) -> f32 {
    let c = c.clamp(0.0, 1.0);
    if c <= 0.0031308 { c * 12.92 } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 }
}

/// Bodies are drawn opaque. Clear glass is seen as the dark inside behind it.
fn behind_glass(color: [f32; 3], opacity: f32) -> [f32; 3] {
    const INSIDE: f32 = 0.10;
    color.map(|c| INSIDE + (c - INSIDE) * opacity.clamp(0.0, 1.0))
}

fn obj_material(m: &tobj::Material) -> Material {
    let color = m.diffuse.map_or(Material::default().color, |c| c.map(|v| if v.is_finite() { v.clamp(0.0, 1.0) } else { 0.8 }));
    // Width of a Phong highlight as roughness.
    let rough = m.shininess.filter(|n| n.is_finite() && *n > 0.0).map_or(Material::default().rough, |n| (2.0 / (n + 2.0)).sqrt().sqrt());
    Material { color: behind_glass(color, m.dissolve.unwrap_or(1.0)), rough, metal: 0.0 }
}

/// `average` is what the texture shows on this piece, linear.
fn gltf_material(m: &gltf::Material, average: Option<Vec3>) -> Material {
    let p = m.pbr_metallic_roughness();
    let [r, g, b, a] = p.base_color_factor();
    let color = (Vec3::new(r, g, b) * average.unwrap_or(Vec3::ONE)).to_array().map(srgb);
    let opacity = if m.alpha_mode() == gltf::material::AlphaMode::Blend { a } else { 1.0 };
    // With a texture the factors are only its scale.
    let (rough, metal) = match p.metallic_roughness_texture() {
        Some(_) => (0.5, 0.0),
        None => (p.roughness_factor().clamp(0.0, 1.0), p.metallic_factor().clamp(0.0, 1.0)),
    };
    Material { color: behind_glass(color, opacity), rough, metal }
}

/// Mean colour of a texture where the triangles use it, linear. Textures themselves are not kept.
fn texture_average(image: &gltf::image::Data, uv: &[[f32; 2]], tri: &[[u32; 3]]) -> Option<Vec3> {
    use gltf::image::Format;
    let bytes = match image.format {
        Format::R8G8B8 => 3,
        Format::R8G8B8A8 => 4,
        _ => return None,
    };
    let (w, h) = (image.width as usize, image.height as usize);
    let (mut sum, mut n) = (Vec3::ZERO, 0.0);
    for t in tri.iter().step_by(tri.len() / 20_000 + 1) {
        let c = t.iter().filter_map(|i| uv.get(*i as usize)).fold(Vec2::ZERO, |s, p| s + Vec2::from(*p) / 3.0);
        if !c.is_finite() {
            continue;
        }
        let at = |v: f32, size: usize| ((v.rem_euclid(1.0) * size as f32) as usize).min(size.max(1) - 1);
        let i = (at(c.y, h) * w + at(c.x, w)) * bytes;
        if let Some(p) = image.pixels.get(i..i + 3) {
            sum += Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32).map(|v| (v / 255.0).powf(2.2));
            n += 1.0;
        }
    }
    (n > 0.0).then(|| sum / n)
}

fn gltf_node(n: &gltf::Node, parent: Mat4, buf: &[gltf::buffer::Data], images: &[gltf::image::Data], out: &mut TriMesh) {
    let m = parent * Mat4::from_cols_array_2d(&n.transform().matrix());
    if let Some(mesh) = n.mesh() {
        for p in mesh.primitives().filter(|p| p.mode() == gltf::mesh::Mode::Triangles) {
            let r = p.reader(|b| Some(&buf[b.index()]));
            let Some(pos) = r.read_positions() else { continue };
            let pos: Vec<Vec3> = pos.map(Vec3::from).collect();
            let idx: Vec<u32> = match r.read_indices() {
                Some(i) => i.into_u32().collect(),
                None => (0..pos.len() as u32).collect(),
            };
            let tri: Vec<[u32; 3]> = idx.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect();
            let texture = p.material().pbr_metallic_roughness().base_color_texture();
            let average = texture.and_then(|t| {
                let uv: Vec<[f32; 2]> = r.read_tex_coords(t.tex_coord())?.into_f32().collect();
                texture_average(images.get(t.texture().source().index())?, &uv, &tri)
            });
            let material = match p.material().index() {
                Some(_) => gltf_material(&p.material(), average),
                None => Material::default(),
            };
            out.append_in(&TriMesh { pos, tri, ..Default::default() }.transformed(m), material);
        }
    }
    for c in n.children() {
        gltf_node(&c, m, buf, images, out);
    }
}

fn load_stl(b: &[u8]) -> Result<TriMesh, String> {
    let mut m = TriMesh::default();
    let mut push = |v: [Vec3; 3]| {
        let k = m.pos.len() as u32;
        m.pos.extend(v);
        m.tri.push([k, k + 1, k + 2]);
    };
    let count = b.get(80..84).map(|c| u32::from_le_bytes(c.try_into().unwrap()) as usize);
    // Some binary files also begin with "solid", so trust the size, not the tag.
    if let Some(n) = count
        && n > 0
        && b.len() >= 84 + n.saturating_mul(50)
    {
        for t in b[84..].chunks_exact(50).take(n) {
            let f = |i: usize| f32::from_le_bytes(t[i..i + 4].try_into().unwrap());
            push([0, 1, 2].map(|k| vec3(f(12 + k * 12), f(16 + k * 12), f(20 + k * 12))));
        }
        return Ok(m);
    }
    let s = std::str::from_utf8(b).map_err(|_| "not a valid STL file")?;
    let v: Vec<Vec3> = s
        .lines()
        .filter_map(|l| l.trim().strip_prefix("vertex"))
        .filter_map(|l| {
            let c: Vec<f32> = l.split_whitespace().filter_map(|t| t.parse().ok()).collect();
            (c.len() == 3).then(|| vec3(c[0], c[1], c[2]))
        })
        .collect();
    v.chunks_exact(3).for_each(|c| push([c[0], c[1], c[2]]));
    Ok(m)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn primitives_are_watertight_and_outward() {
        let sph = ellipsoid(Vec3::ONE);
        assert!((sph.volume() - std::f32::consts::FRAC_PI_6).abs() < 0.005, "{}", sph.volume());
        assert!((sph.projected_area().x - 0.785).abs() < 0.01);
        let cyl = cylinder(1.0, 2.0);
        assert!((cyl.volume() - std::f32::consts::FRAC_PI_2).abs() < 0.01);
        let cub = cuboid(vec3(1., 2., 3.));
        assert!((cub.volume() - 6.0).abs() < 1e-4);
        let pr = prism(&profile::naca("2412", 40).unwrap(), 1.0, 0.5);
        assert!(pr.volume() > 0.04);
        for m in [sph, cyl, cub, pr] {
            assert!(m.open_edge_fraction() < 1e-6);
        }
    }

    #[test]
    fn stl_ascii_and_binary() {
        let a = b"solid x\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid";
        assert_eq!(load_stl(a).unwrap().tri.len(), 1);
        let mut b = vec![0u8; 84 + 50];
        b[80] = 1;
        b[84 + 12..84 + 16].copy_from_slice(&2.0f32.to_le_bytes());
        assert_eq!(load_stl(&b).unwrap().pos[0].x, 2.0);
    }
}
