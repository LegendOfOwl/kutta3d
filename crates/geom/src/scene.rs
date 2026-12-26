//! The scene: objects with shapes, keyframed poses and live control
//! deflections; baking into solver parts, per-part transforms, reference values
//! and the automatic simulation box. Saved as JSON (`.k3d`).

use crate::finite_or;
use crate::mesh::{self, Material, TriMesh};
use crate::profile::Profile;
use crate::rocket::RocketParams;
use crate::rotor::{RotorKind, RotorParams};
use crate::sdf;
use crate::types::{Domain, MAX_PARTS, Part, Sdf};
use crate::wing::{self, WingParams};
use glam::{EulerRot, Mat4, Quat, Vec2, Vec3, vec3};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

pub const EXTENSION: &str = "k3d";
const KEY_EPS: f32 = 1e-3;
/// Least thickness of the fins of a rocket in the flow, cells.
pub const FIN_CELLS: f32 = 1.5;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Scene {
    pub version: u32,
    pub name: String,
    pub objects: Vec<Object>,
    /// Animation loop length in seconds (0 = no loop).
    pub loop_len: f32,
    pub ground: bool,
    /// The boundary layer that the simulation assumes on the walls.
    pub surface: SurfaceFlow,
}

/// What the air does along the walls, where the grid cannot tell.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum SurfaceFlow {
    /// Laminar for smooth round bodies below their drag crisis, else turbulent.
    #[default]
    Auto,
    Turbulent,
    /// Leaves the wall early and does not come back.
    Laminar,
}

/// Reynolds number from which the layer on a smooth sphere becomes turbulent before it separates.
pub const DRAG_CRISIS: f32 = 3e5;

impl Default for Scene {
    fn default() -> Self {
        Scene { version: 1, name: String::new(), objects: vec![], loop_len: 0.0, ground: false, surface: SurfaceFlow::Auto }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Object {
    pub name: String,
    pub shape: Shape,
    pub color: [f32; 3],
    /// Show the materials an imported model came with instead of `color`.
    pub own_colors: bool,
    pub visible: bool,
    pub base: Pose,
    /// Sorted by time.
    pub keys: Vec<Key>,
    /// Live deflection in degrees, one per wing control (missing = 0).
    pub ctl: Vec<f32>,
    /// Revolutions per second of animation time about the local x axis.
    pub spin: f32,
}

impl Default for Object {
    fn default() -> Self {
        Object {
            name: String::new(),
            shape: Shape::Ellipsoid { size: Vec3::ONE },
            color: Material::default().color,
            own_colors: true,
            visible: true,
            base: Pose::default(),
            keys: vec![],
            ctl: vec![],
            spin: 0.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Pose {
    pub pos: Vec3,
    /// Euler degrees, applied x then y then z. +z turns counter-clockwise in the x-y plane (nose down).
    pub rot: Vec3,
    pub scale: f32,
}

impl Default for Pose {
    fn default() -> Self {
        Pose { pos: Vec3::ZERO, rot: Vec3::ZERO, scale: 1.0 }
    }
}

impl Pose {
    pub fn at(pos: Vec3) -> Self {
        Pose { pos, ..Default::default() }
    }

    pub fn matrix(&self) -> Mat4 {
        let r = self.rot * (std::f32::consts::PI / 180.0);
        let q = Quat::from_euler(EulerRot::ZYX, r.z, r.y, r.x);
        Mat4::from_scale_rotation_translation(Vec3::splat(self.scale.max(1e-3)), q, self.pos)
    }

    fn lerp(&self, o: &Pose, u: f32) -> Pose {
        Pose { pos: self.pos.lerp(o.pos, u), rot: self.rot.lerp(o.rot, u), scale: self.scale + (o.scale - self.scale) * u }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Key {
    pub t: f32,
    pub pose: Pose,
    pub ctl: Vec<f32>,
    /// Ease (smoothstep) from this key to the next.
    pub smooth: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Shape {
    Wing(WingParams),
    /// `profile * chord` in x-y (origin = profile origin), extruded over z = ±width/2; `round` 0..1.
    Prism { profile: Profile, chord: f32, width: f32, round: f32 },
    Ellipsoid { size: Vec3 },
    /// Axis along the span (z).
    Cylinder { d: f32, len: f32 },
    Box { size: Vec3 },
    /// Along x, centred; `nose` and `tail` are fractions of the length. The tail sweeps up.
    Fuselage { length: f32, diameter: f32, nose: f32, tail: f32 },
    /// A propeller or a helicopter rotor. Its blades are only drawn; on the air it acts as a disc.
    #[serde(alias = "Propeller")]
    Rotor(RotorParams),
    /// A propeller whose blades are walls that turn in the flow, so that their wakes and tip vortices are really there. The
    /// solver allows a tip speed of about 1.35 times the wind: at that pace no blade angle gives thrust, the wind turns it.
    Windmill { diameter: f32, blades: u32, chord: f32, pitch_deg: f32, hub: f32 },
    /// A finned rocket without its motor's jet.
    Rocket(RocketParams),
    /// An imported mesh, centred, its longest extent scaled to `size`.
    Model { path: String, mesh: Arc<EmbeddedMesh>, size: f32, up_z: bool, shell: bool },
}

/// A mesh stored compactly inside the scene file: positions quantized to 16 bits
/// over the bounds, indices delta coded, both base64. Megabytes for a detailed model, so shapes
/// share it: editors copy objects every frame and undo keeps many scenes.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct EmbeddedMesh {
    pub lo: Vec3,
    pub hi: Vec3,
    pub pos: String,
    pub tri: String,
    /// Runs of triangles in one material: index and length as varints, base64. Empty in files
    /// from before there were materials, and for models with one or none.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub mat: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub materials: Vec<Material>,
}

impl PartialEq for EmbeddedMesh {
    fn eq(&self, o: &Self) -> bool {
        // Copies of a scene share the mesh; do not compare megabytes with themselves.
        std::ptr::eq(self, o) || (self.lo == o.lo && self.hi == o.hi && self.pos == o.pos && self.tri == o.tri && self.mat == o.mat && self.materials == o.materials)
    }
}

impl EmbeddedMesh {
    pub fn from_mesh(m: &TriMesh) -> Self {
        if m.pos.is_empty() {
            return Self::default();
        }
        let (lo, hi) = m.bounds();
        let ext = hi - lo;
        if !ext.is_finite() || m.pos.iter().any(|p| !p.is_finite()) {
            return Self::default();
        }
        let k = Vec3::splat(65535.0) / ext.max(Vec3::splat(1e-9));
        let mut seen: HashMap<[u16; 3], u32> = HashMap::new();
        let mut pos = vec![];
        let remap: Vec<u32> = m
            .pos
            .iter()
            .map(|p| {
                let q = ((*p - lo) * k).round();
                let q = [q.x as u16, q.y as u16, q.z as u16];
                let n = seen.len() as u32;
                *seen.entry(q).or_insert_with(|| {
                    q.iter().for_each(|c| pos.extend(c.to_le_bytes()));
                    n
                })
            })
            .collect();
        let mut tri = vec![];
        let mut last = 0i64;
        let mut runs: Vec<(u8, u64)> = vec![];
        for (k, t) in m.tri.iter().enumerate() {
            let t = t.map(|i| remap[i as usize]);
            if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] {
                continue;
            }
            let mat = m.mat.get(k).copied().unwrap_or(0);
            match runs.last_mut() {
                Some((last, n)) if *last == mat => *n += 1,
                _ => runs.push((mat, 1)),
            }
            for i in t {
                // Zigzag varint of the difference: neighbours in a mesh have close indices.
                let d = i as i64 - last;
                last = i as i64;
                varint(((d << 1) ^ (d >> 63)) as u64, &mut tri);
            }
        }
        let (mut mat, mut materials) = (vec![], vec![]);
        if m.materials.len() > 1 {
            for (i, n) in runs {
                varint(i as u64, &mut mat);
                varint(n, &mut mat);
            }
            materials.clone_from(&m.materials);
        }
        EmbeddedMesh { lo, hi, pos: b64(&pos), tri: b64(&tri), mat: b64(&mat), materials }
    }

    /// Whether the model came with several materials.
    pub fn has_materials(&self) -> bool {
        self.materials.len() > 1
    }

    /// Damaged data yields a mesh with the broken triangles dropped.
    pub fn to_mesh(&self) -> TriMesh {
        let ext = self.hi - self.lo;
        if !ext.is_finite() || ext.min_element() < 0.0 {
            return TriMesh::default();
        }
        let pos: Vec<Vec3> = unb64(&self.pos)
            .chunks_exact(6)
            .map(|c| {
                let f = |i: usize| u16::from_le_bytes([c[i], c[i + 1]]) as f32;
                self.lo + (vec3(f(0), f(2), f(4)) / 65535.0) * ext
            })
            .collect();
        let mut last = 0i64;
        let idx: Vec<i64> = varints(&unb64(&self.tri))
            .map(|z| {
                last = last.wrapping_add((z >> 1) as i64 ^ -((z & 1) as i64));
                last
            })
            .collect();
        let count = idx.len() / 3;
        let mut mats: Vec<u8> = vec![];
        if self.has_materials() {
            let runs: Vec<u64> = varints(&unb64(&self.mat)).collect();
            for r in runs.chunks_exact(2) {
                let n = r[1].min((count - mats.len()) as u64) as usize;
                mats.resize(mats.len() + n, r[0].min(self.materials.len() as u64 - 1).min(255) as u8);
            }
            mats.resize(count, 0);
        }
        let n = pos.len() as i64;
        let (mut tri, mut mat) = (Vec::with_capacity(count), vec![]);
        for (k, t) in idx.chunks_exact(3).enumerate() {
            if t.iter().all(|i| (0..n).contains(i)) {
                tri.push([t[0] as u32, t[1] as u32, t[2] as u32]);
                mat.extend(mats.get(k));
            }
        }
        let materials = if mat.is_empty() { vec![] } else { self.materials.clone() };
        TriMesh { pos, tri, mat, materials }
    }
}

fn varint(mut v: u64, out: &mut Vec<u8>) {
    while v >= 128 {
        out.push(v as u8 | 128);
        v >>= 7;
    }
    out.push(v as u8);
}

fn varints(bytes: &[u8]) -> impl Iterator<Item = u64> {
    let (mut v, mut shift) = (0u64, 0);
    bytes.iter().filter_map(move |b| {
        v |= ((b & 127) as u64) << shift;
        if b & 128 != 0 && shift < 56 {
            shift += 7;
            return None;
        }
        shift = 0;
        Some(std::mem::take(&mut v))
    })
}

const B64: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

fn b64(d: &[u8]) -> String {
    let mut s = String::with_capacity(d.len().div_ceil(3) * 4);
    for c in d.chunks(3) {
        let v = c.iter().enumerate().fold(0u32, |v, (i, b)| v | (*b as u32) << (16 - 8 * i));
        for i in 0..4 {
            s.push(if i <= c.len() { B64[(v >> (18 - 6 * i) & 63) as usize] as char } else { '=' });
        }
    }
    s
}

fn unb64(s: &str) -> Vec<u8> {
    let (mut out, mut v, mut bits) = (vec![], 0u32, 0);
    for c in s.bytes() {
        let Some(x) = B64.iter().position(|b| *b == c) else { continue };
        v = v << 6 | x as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((v >> bits) as u8);
        }
    }
    out
}

/// Rotation of a piece about an axis in its object's frame: angle = `sign * ctl[control]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hinge {
    pub origin: Vec3,
    pub axis: Vec3,
    pub control: usize,
    pub sign: f32,
}

#[derive(Clone, Debug)]
pub struct Piece {
    pub name: String,
    pub mesh: TriMesh,
    pub hinge: Option<Hinge>,
}

impl Shape {
    /// Whether it is a wall for the flow.
    pub fn is_solid(&self) -> bool {
        !matches!(self, Shape::Rotor(_))
    }

    /// Load a model file into a self-contained shape.
    pub fn import_model(path: &Path) -> Result<Shape, String> {
        Ok(Self::load_model(path)?.0)
    }

    fn load_model(path: &Path) -> Result<(Shape, Option<Material>), String> {
        let m = mesh::load(path)?;
        let embedded = EmbeddedMesh::from_mesh(&m);
        let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
        let shape = Shape::Model {
            path: path.display().to_string(),
            shell: embedded.to_mesh().open_edge_fraction() > 0.1,
            mesh: Arc::new(embedded),
            size: 1.5,
            // CAD programs and 3D printing mostly have z up; glTF and most OBJ have y.
            up_z: matches!(ext.as_str(), "stl" | "step" | "stp" | "3mf"),
        };
        Ok((shape, m.main_material()))
    }

    fn pieces(&self) -> Vec<Piece> {
        let one = |name: &str, mesh| vec![Piece { name: name.into(), mesh, hinge: None }];
        let pos = |v: f32| finite_or(v, 0.005).max(0.005);
        let size3 = |v: Vec3| Vec3::from_array(v.to_array().map(pos));
        match self {
            Shape::Wing(p) => wing::build(p),
            Shape::Prism { profile, chord, width, round } => {
                let o: Vec<Vec2> = profile.outline().iter().map(|p| *p * pos(*chord)).filter(|p| p.is_finite()).collect();
                let o = if o.len() < 3 { Profile::default().outline() } else { o };
                one("prism", mesh::prism(&o, pos(*width), *round))
            }
            Shape::Ellipsoid { size } => one("ellipsoid", mesh::ellipsoid(size3(*size))),
            Shape::Cylinder { d, len } => one("cylinder", mesh::cylinder(pos(*d), pos(*len))),
            Shape::Box { size } => one("box", mesh::cuboid(size3(*size))),
            Shape::Fuselage { length, diameter, nose, tail } => {
                one("fuselage", fuselage(pos(*length), pos(*diameter), *nose, *tail))
            }
            Shape::Rotor(p) => one("rotor", p.mesh()),
            Shape::Windmill { diameter, blades, chord, pitch_deg, hub } => {
                one("windmill", windmill(pos(*diameter), (*blades).clamp(1, 12), pos(*chord), *pitch_deg, pos(*hub)))
            }
            Shape::Rocket(p) => one("rocket", p.mesh()),
            Shape::Model { mesh, size, up_z, .. } => {
                let mut m = mesh.to_mesh();
                if m.tri.is_empty() {
                    m = mesh::cuboid(Vec3::splat(0.1));
                }
                let (lo, hi) = m.bounds();
                let ext = hi - lo;
                let len = ext.max_element().max(1e-9);
                for p in &mut m.pos {
                    let q = ((*p - lo) / len - 0.5 * (ext / len)) * pos(*size);
                    *p = if *up_z { vec3(q.x, q.z, -q.y) } else { q };
                }
                one("model", m)
            }
        }
    }
}

/// The length of the tail of a fuselage as it is built, and its radius as a share of the largest one at length fraction t.
fn fuselage_shape(nose: f32, tail: f32) -> (f32, impl Fn(f32) -> f32) {
    let nose = finite_or(nose, 0.25).clamp(0.02, 0.6);
    let tail = finite_or(tail, 0.25).clamp(0.02, 0.95 - nose);
    let shape = move |t: f32| {
        if t < nose {
            let u = 1.0 - t / nose;
            (1.0 - u * u).max(0.0).sqrt()
        } else if t > 1.0 - tail {
            let u = (t - (1.0 - tail)) / tail;
            (1.0 - u.powf(1.8)).max(0.0)
        } else {
            1.0
        }
    };
    (tail, shape)
}

/// Height of the middle and radius of a `Shape::Fuselage` at x. None before its nose and behind its tail.
pub fn fuselage_line(length: f32, diameter: f32, nose: f32, tail: f32, x: f32) -> Option<(f32, f32)> {
    let (tail, shape) = fuselage_shape(nose, tail);
    let (r, t) = (diameter * 0.5, x / length + 0.5);
    if !(0.0..=1.0).contains(&t) {
        return None;
    }
    let radius = r * shape(t);
    Some((if t > 1.0 - tail { (r - radius) * 0.65 } else { 0.0 }, radius))
}

fn fuselage(length: f32, diameter: f32, nose: f32, tail: f32) -> TriMesh {
    let r = diameter * 0.5;
    let (tail, shape) = fuselage_shape(nose, tail);
    // Cluster stations toward both ends, where the curvature is.
    let ease = |t: f32| 0.5 * t + 0.25 * (1.0 - (std::f32::consts::PI * t).cos());
    let mut m = mesh::revolve(72, 48, Vec2::ONE, |i| {
        let t = ease(i);
        let rad = if i <= 0.0 || i >= 1.0 { 0.0 } else { r * shape(t) };
        ((t - 0.5) * length, rad)
    });
    for p in &mut m.pos {
        let t = p.x / length + 0.5;
        if t > 1.0 - tail {
            p.y += (r - r * shape(t.min(1.0))) * 0.65;
        }
    }
    m
}

/// Blades of constant pitch on a hub with a spinner.
fn windmill(diameter: f32, blades: u32, chord: f32, pitch_deg: f32, hub: f32) -> TriMesh {
    let tip = diameter * 0.5;
    let hub = hub.min(diameter * 0.4);
    let root = hub * 0.35;
    let section = crate::profile::naca("4412", 24).unwrap();
    let advance = 0.75 * tip * finite_or(pitch_deg, 0.0).clamp(0.0, 80.0).to_radians().tan();
    let stations = 20;
    let rings: Vec<Vec<Vec3>> = (0..=stations)
        .map(|k| {
            let f = k as f32 / stations as f32;
            let r = root + (tip - root) * f;
            // Constant geometric pitch: the blade flattens toward the tip.
            let beta = (advance / r).atan();
            let c = chord * (0.55 + 0.45 * (std::f32::consts::PI * (0.15 + 0.7 * f)).sin()) * (1.0 - f.powi(6) * 0.75);
            let thick = 1.5 - f * 0.7;
            let t = vec3(beta.sin(), 0.0, -beta.cos());
            let n = vec3(-beta.cos(), 0.0, -beta.sin());
            section.iter().map(|p| Vec3::Y * r + t * ((p.x - 0.4) * c) + n * (p.y * c * thick)).collect()
        })
        .collect();
    let cap: Vec<Vec2> = section.clone();
    let blade = mesh::loft(&rings, [&cap, &cap]);
    let len = hub * 1.6;
    let mut m = mesh::revolve(32, 40, Vec2::ONE, |t| {
        // Pointed spinner ahead, flat-ish back.
        let rad = if t <= 0.0 || t >= 1.0 { 0.0 } else if t < 0.6 { (1.0 - (1.0 - t / 0.6).powi(2)).sqrt() } else { (1.0 - ((t - 0.6) / 0.4).powi(8)).sqrt() };
        ((t - 0.6) * len, rad * hub * 0.5)
    });
    for i in 0..blades {
        let a = std::f32::consts::TAU * i as f32 / blades as f32;
        m.append(&blade.clone().transformed(Mat4::from_rotation_x(a)));
    }
    m
}

impl Object {
    pub fn new(name: &str, shape: Shape) -> Self {
        Object { name: name.into(), shape, ..Default::default() }
    }

    /// An object from a model file, in the colour that covers most of it.
    pub fn import_model(name: &str, path: &Path) -> Result<Object, String> {
        let (shape, main) = Shape::load_model(path)?;
        let mut o = Object::new(name, shape);
        o.color = main.map_or(o.color, |m| m.color);
        Ok(o)
    }

    /// Names of the controls, in `ctl` order.
    pub fn control_names(&self) -> Vec<String> {
        match &self.shape {
            Shape::Wing(p) => p.controls.iter().map(|c| c.name.clone()).collect(),
            _ => vec![],
        }
    }

    /// Changes exactly when the meshes change (not with pose, keys, deflection or colour).
    pub fn geometry_key(&self) -> u64 {
        struct W(std::hash::DefaultHasher);
        impl std::io::Write for W {
            fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
                std::hash::Hasher::write(&mut self.0, b);
                Ok(b.len())
            }
            fn flush(&mut self) -> std::io::Result<()> {
                Ok(())
            }
        }
        let mut w = W(Default::default());
        let _ = match &self.shape {
            // The rotation and the weight of the helicopter bend no blade.
            Shape::Rotor(p) => serde_json::to_writer(&mut w, &("rotor", p.drawn())),
            // Nor does its weight a rocket.
            Shape::Rocket(p) => serde_json::to_writer(&mut w, &("rocket", p.drawn())),
            shape => serde_json::to_writer(&mut w, shape),
        };
        std::hash::Hasher::finish(&w.0)
    }

    /// Rigid pieces in the object's frame.
    pub fn build_meshes(&self) -> Vec<Piece> {
        self.shape.pieces()
    }

    /// The hinge of each piece `build_meshes` returns (cheap).
    pub fn hinges(&self) -> Vec<Option<Hinge>> {
        match &self.shape {
            Shape::Wing(p) => wing::hinges(p),
            _ => vec![None],
        }
    }

    /// Pose and control deflections at time `t`.
    pub fn pose_at(&self, t: f32) -> (Pose, Vec<f32>) {
        let n = match &self.shape { Shape::Wing(p) => p.controls.len(), _ => 0 };
        let at = |c: &[f32], i| c.get(i).copied().unwrap_or(0.0);
        let fit = |c: &[f32]| (0..n).map(|i| at(c, i)).collect::<Vec<_>>();
        if self.keys.is_empty() {
            return (self.base, fit(&self.ctl));
        }
        let i = self.keys.partition_point(|k| k.t <= t);
        if i == 0 || i == self.keys.len() {
            let k = &self.keys[i.saturating_sub(1)];
            return (k.pose, fit(&k.ctl));
        }
        let (a, b) = (&self.keys[i - 1], &self.keys[i]);
        let mut u = (t - a.t) / (b.t - a.t).max(1e-6);
        if a.smooth {
            u = u * u * (3.0 - 2.0 * u);
        }
        let ctl = (0..n).map(|i| {
            let x = at(&a.ctl, i);
            x + (at(&b.ctl, i) - x) * u
        }).collect();
        (a.pose.lerp(&b.pose, u), ctl)
    }

    /// Insert a key in time order, replacing one within 1 ms. Returns its index.
    pub fn set_key(&mut self, key: Key) -> usize {
        if let Some((i, _)) = self.keys.iter().enumerate().map(|(i, k)| (i, (k.t - key.t).abs()))
            .filter(|(_, d)| *d < KEY_EPS).min_by(|a, b| a.1.total_cmp(&b.1))
        {
            self.keys.remove(i);
        }
        let i = self.keys.partition_point(|k| k.t.total_cmp(&key.t).is_lt());
        self.keys.insert(i, key);
        i
    }

    /// Remove the key within 1 ms of `t`.
    pub fn delete_key(&mut self, t: f32) -> bool {
        let n = self.keys.len();
        self.keys.retain(|k| (k.t - t).abs() >= KEY_EPS);
        n != self.keys.len()
    }

    /// object_from_piece for a given pose, spin angle and deflections.
    fn local(pose: Pose, spin: f32, hinge: &Option<Hinge>, ctl: &[f32]) -> Mat4 {
        pose.matrix() * Mat4::from_rotation_x(spin) * Self::deflection(hinge, ctl)
    }

    fn deflection(hinge: &Option<Hinge>, ctl: &[f32]) -> Mat4 {
        match hinge {
            Some(h) => {
                let a = (h.sign * ctl.get(h.control).copied().unwrap_or(0.0)).to_radians();
                Mat4::from_translation(h.origin)
                    * Mat4::from_quat(Quat::from_axis_angle(h.axis, a))
                    * Mat4::from_translation(-h.origin)
            }
            None => Mat4::IDENTITY,
        }
    }
}

struct Baked {
    /// Voxel size it was baked for, object-local units.
    vox: f32,
    used: bool,
    pieces: Vec<(String, Arc<TriMesh>, Arc<Sdf>)>,
}

fn bake_piece(p: Piece, vox: f32, shell: Option<f32>) -> (String, Arc<TriMesh>, Arc<Sdf>) {
    let mut s = sdf::bake(&p.mesh, vox, shell);
    // A piece thinner than a voxel would have no inside and the flow would not
    // see it at all; thicken it to about one voxel.
    if s.data.iter().all(|d| *d >= 0.0) {
        let grow = 0.6 * s.vox;
        s.data.iter_mut().for_each(|d| *d -= grow);
    }
    (p.name, Arc::new(p.mesh), Arc::new(s))
}

/// Stands for what the flow does not see; the solver leaves out a field without extent.
fn no_wall() -> Sdf {
    Sdf { dims: [1; 3], origin: Vec3::ZERO, vox: 1.0, band: 1.0, data: vec![1.0] }
}

/// Baked geometry kept between builds; keep one per worker thread.
#[derive(Default)]
pub struct BakeCache {
    /// Per geometry, one entry per resolution (the same shape may appear at several scales).
    map: HashMap<u64, Vec<Baked>>,
    /// Objects actually baked by the last build (the rest were reused).
    pub baked: usize,
    /// Bake again for every other resolution, also for a slightly different one.
    pub exact: bool,
}

/// Area and length scales for force coefficients.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RefValues {
    pub area: f32,
    pub chord: f32,
    pub span: f32,
    pub aspect: f32,
    pub is_wing: bool,
    /// Where the main wing begins and ends along z at rest, else the extent of the model.
    pub z: (f32, f32),
}

/// Inputs of `Scene::auto_domain`.
#[derive(Clone, Copy, Debug)]
pub struct DomainParams {
    pub alpha: (f32, f32),
    pub beta: f32,
    pub budget_cells: u64,
    /// Scales the free space around the model (1 = default).
    pub margin: f32,
    pub symmetric: bool,
    pub ground: bool,
    /// Gap under the lowest point with `ground`; None = 0.12 of the body height.
    pub clearance: Option<f32>,
}

impl Default for DomainParams {
    fn default() -> Self {
        DomainParams {
            alpha: (-5.0, 15.0),
            beta: 0.0,
            budget_cells: 6_000_000,
            margin: 1.0,
            symmetric: false,
            ground: false,
            clearance: None,
        }
    }
}

/// Model-to-world rotation for angle of attack (+ = nose up) and sideslip (+ = nose toward +z).
pub fn attitude(alpha_deg: f32, beta_deg: f32, pivot: Vec3) -> Mat4 {
    Mat4::from_translation(pivot)
        * Mat4::from_rotation_y(beta_deg.to_radians())
        * Mat4::from_rotation_z(-alpha_deg.to_radians())
        * Mat4::from_translation(-pivot)
}

impl Scene {
    pub fn to_json(&self) -> String {
        serde_json::to_string(self).unwrap_or_default()
    }

    pub fn from_json(s: &str) -> Result<Scene, String> {
        let mut s: Scene = serde_json::from_str(s).map_err(|e| e.to_string())?;
        if s.version > 1 {
            return Err(format!("scene version {} is newer than this program", s.version));
        }
        for o in &mut s.objects {
            match &o.shape {
                Shape::Wing(p) => p.check()?,
                Shape::Rocket(p) => {
                    p.check().map_err(|e| format!("rocket: {}", crate::rocket::explain(e)))?;
                    if !p.launch.is_sound() {
                        return Err("rocket: the motor or the launch has an impossible number".into());
                    }
                }
                _ => {}
            }
            o.keys.sort_by(|a, b| a.t.total_cmp(&b.t));
        }
        Ok(s)
    }

    pub fn save(&self, path: &Path) -> Result<(), String> {
        std::fs::write(path, self.to_json()).map_err(|e| e.to_string())
    }

    pub fn load(path: &Path) -> Result<Scene, String> {
        Self::from_json(&std::fs::read_to_string(path).map_err(|e| e.to_string())?)
    }

    /// (object index, hinge) of every part, in `build` order.
    fn layout(&self) -> Vec<(usize, Option<Hinge>)> {
        self.objects.iter().enumerate().flat_map(|(i, o)| o.hinges().into_iter().map(move |h| (i, h))).take(MAX_PARTS).collect()
    }

    pub fn part_count(&self) -> usize {
        self.layout().len()
    }

    /// Mesh and bake every object (hidden ones too, so toggling is free), at
    /// most `MAX_PARTS` parts. `vox` is the SDF voxel in world units, normally
    /// the domain's dx. Unchanged objects come from `cache`.
    pub fn build(&self, vox: f32, cache: &mut BakeCache) -> Vec<Part> {
        cache.baked = 0;
        cache.map.values_mut().flatten().for_each(|b| b.used = false);
        let mut parts = vec![];
        for (i, o) in self.objects.iter().enumerate() {
            let entries = cache.map.entry(o.geometry_key()).or_default();
            let want = vox / o.pose_at(0.0).0.scale.max(1e-3);
            // A modest change of scale or resolution is not worth a rebake.
            let good = |b: &Baked| if cache.exact { b.vox == want } else { (0.75..1.34).contains(&(b.vox / want)) };
            let k = entries.iter().position(good).unwrap_or_else(|| {
                let shell = matches!(o.shape, Shape::Model { shell: true, .. }).then_some(1.5 * want);
                let bake = |p: Piece| if let Shape::Rocket(r) = &o.shape {
                    // Thin fins would slip through between the cells; the picture keeps the true ones.
                    let walls = r.mesh_with(FIN_CELLS * want);
                    (p.name, Arc::new(p.mesh), Arc::new(sdf::bake(&walls, 0.5 * want, None)))
                } else if o.shape.is_solid() { bake_piece(p, want, shell) } else { (p.name, Arc::new(p.mesh), Arc::new(no_wall())) };
                let pieces = o.build_meshes().into_iter().map(bake).collect();
                entries.push(Baked { vox: want, used: false, pieces });
                cache.baked += 1;
                entries.len() - 1
            });
            entries[k].used = true;
            let pieces = &entries[k].pieces;
            for (name, mesh, sdf) in pieces {
                if parts.len() == MAX_PARTS {
                    break;
                }
                let name = if pieces.len() == 1 { o.name.clone() } else { format!("{} {name}", o.name) };
                parts.push(Part { name, object: i, mesh: mesh.clone(), sdf: sdf.clone(), color: o.color, own_colors: o.own_colors });
            }
        }
        cache.map.retain(|_, v| {
            v.retain(|b| b.used);
            !v.is_empty()
        });
        parts
    }

    /// world_from_part for every part, in `build` order.
    pub fn transforms(&self, t: f32, alpha_deg: f32, beta_deg: f32, pivot: Vec3) -> Vec<Mat4> {
        let att = attitude(alpha_deg, beta_deg, pivot);
        let poses: Vec<(Pose, Vec<f32>)> = self.objects.iter().map(|o| o.pose_at(t)).collect();
        self.layout()
            .iter()
            .map(|(i, hinge)| {
                let (pose, ctl) = &poses[*i];
                let spin = std::f32::consts::TAU * (self.objects[*i].spin * t).fract();
                att * Object::local(*pose, spin, hinge, ctl)
            })
            .collect()
    }

    /// Whether the walls get a laminar boundary layer at this Reynolds number.
    pub fn is_laminar(&self, re: f32) -> bool {
        let round = |o: &Object| matches!(o.shape, Shape::Ellipsoid { .. } | Shape::Cylinder { .. });
        let mut visible = self.objects.iter().filter(|o| o.visible && o.shape.is_solid()).peekable();
        match self.surface {
            SurfaceFlow::Auto => re < DRAG_CRISIS && visible.peek().is_some() && visible.all(round),
            SurfaceFlow::Turbulent => false,
            SurfaceFlow::Laminar => true,
        }
    }

    /// Whether mirroring z changes nothing, so only half needs simulating.
    pub fn is_symmetric(&self, beta_deg: f32) -> bool {
        if !beta_deg.is_finite() || beta_deg.abs() > 1e-4 {
            return false;
        }
        let vis: Vec<&Object> = self.objects.iter().filter(|o| o.visible).collect();
        let tracks = |o: &Object| {
            let mut v = vec![(o.base, o.ctl.clone(), 0.0, false)];
            if !o.keys.is_empty() {
                v = o.keys.iter().map(|k| (k.pose, k.ctl.clone(), k.t, k.smooth)).collect();
            }
            v
        };
        vis.iter().all(|o| {
            if matches!(o.shape, Shape::Model { .. } | Shape::Rotor(_) | Shape::Windmill { .. }) || o.spin != 0.0 {
                return false;
            }
            let keys = tracks(o);
            let centred = keys.iter().all(|k| k.0.pos.z.abs() < 1e-5);
            let upright = keys.iter().all(|k| k.0.rot.x.abs() < 1e-4 && k.0.rot.y.abs() < 1e-4);
            if let Shape::Wing(p) = &o.shape {
                let used = |i: usize| keys.iter().any(|k| k.1.get(i).is_some_and(|v| v.abs() > 1e-4));
                if p.both_sides {
                    return centred && upright && !p.controls.iter().enumerate().any(|(i, c)| c.anti && used(i));
                }
                // A centred upright fin is its own mirror image if nothing bends it to one side.
                let flat = |s: &Profile| {
                    let o = s.outline();
                    let (lo, hi) = o.iter().fold((0.0f32, 0.0f32), |(a, b), p| (a.min(p.y), b.max(p.y)));
                    (lo + hi).abs() < 2e-3 && matches!(s, Profile::Naca(c) if c.starts_with("00"))
                };
                let roll = 90.0 * keys[0].0.rot.x.signum();
                return centred
                    && keys.iter().all(|k| (k.0.rot.x - roll).abs() < 1e-3 && k.0.rot.y.abs() < 1e-4)
                    && flat(&p.root)
                    && p.tip.as_ref().is_none_or(flat)
                    && p.dihedral_deg == 0.0
                    && p.twist_deg == 0.0
                    && p.winglet == 0.0
                    && p.breaks.iter().all(|b| b.section.as_ref().is_none_or(flat) && b.dihedral_deg == 0.0 && b.twist_deg == 0.0)
                    && !(0..p.controls.len()).any(used);
            }
            if !upright || matches!(&o.shape, Shape::Rocket(p) if !p.is_mirrored()) {
                return false;
            }
            // Off-centre objects need a mirrored twin (wheels, nacelles).
            centred
                || vis.iter().any(|b| {
                    let mirrored: Vec<_> = tracks(b)
                        .into_iter()
                        .map(|mut k| {
                            k.0.pos.z = -k.0.pos.z;
                            k
                        })
                        .collect();
                    b.shape == o.shape && mirrored == keys
                })
        })
    }

    fn main_wing(&self) -> Option<(&WingParams, Pose)> {
        let wings = self.objects.iter().filter(|o| o.visible).filter_map(|o| match &o.shape {
            Shape::Wing(p) => {
                let pose = o.pose_at(0.0).0;
                let scale = pose.scale.max(1e-3);
                // A one-sided lifting surface can be the main wing, but a roughly vertical fin cannot.
                let horizontal = pose.matrix().transform_vector3(Vec3::Y).y.abs() > scale * std::f32::consts::FRAC_1_SQRT_2;
                (p.both_sides || horizontal).then(|| (p, pose, wing::planform(p).area * scale * scale))
            }
            _ => None,
        });
        wings.max_by(|a, b| a.0.both_sides.cmp(&b.0.both_sides).then(a.2.total_cmp(&b.2))).map(|(p, pose, _)| (p, pose))
    }

    /// Box around the visible model at rest. Imported meshes count with their own box, which is
    /// quick and, for a turned one, a little large. The rest is meshed, so not for every frame.
    pub fn bounds(&self) -> Option<(Vec3, Vec3)> {
        let (mut lo, mut hi) = (Vec3::MAX, Vec3::MIN);
        let mut add = |p: Vec3| (lo, hi) = (lo.min(p), hi.max(p));
        for o in self.objects.iter().filter(|o| o.visible) {
            if let Shape::Model { mesh, size, up_z, .. } = &o.shape {
                let m = o.pose_at(0.0).0.matrix();
                let ext = mesh.hi - mesh.lo;
                let half = 0.5 * finite_or(*size, 0.005).max(0.005) * ext / ext.max_element().max(1e-9);
                let half = if *up_z { vec3(half.x, half.z, half.y) } else { half };
                for i in 0..8 {
                    let side = |bit: i32| if i & bit == 0 { -1.0 } else { 1.0 };
                    add(m.transform_point3(half * vec3(side(1), side(2), side(4))));
                }
            } else {
                rest_triangles(o, &o.build_meshes()).flatten().chain(rest_rim(o)).for_each(&mut add);
            }
        }
        (lo.x <= hi.x).then_some((lo, hi))
    }

    /// Visible vertices in model space (no angle of attack) at t = 0.
    fn rest_triangles(&self, which: impl Fn(&Object) -> bool) -> Vec<[Vec3; 3]> {
        let mut out = vec![];
        for o in self.objects.iter().filter(|o| o.visible && which(o)) {
            out.extend(rest_triangles(o, &o.build_meshes()));
        }
        out
    }

    /// Planform and mean aerodynamic chord of the main wing, else frontal area and length.
    /// Without a wing this meshes the scene: call it on changes, not every frame (same for `pivot`).
    pub fn reference(&self) -> RefValues {
        if let Some((p, pose)) = self.main_wing() {
            let pf = wing::planform(p);
            let s = pose.scale.max(1e-3);
            let (area, span) = (pf.area * s * s, pf.span * s);
            let ends = if p.both_sides { (-0.5, 0.5) } else { (0.0, 1.0) };
            let along = pose.matrix().transform_vector3(Vec3::Z * pf.span).z;
            let (a, b) = (pose.pos.z + ends.0 * along, pose.pos.z + ends.1 * along);
            let z = (a.min(b), a.max(b));
            return RefValues { area, chord: pf.mac * s, span, aspect: span * span / area, is_wing: true, z };
        }
        // The frontal area is that of the body alone, as everybody counts it for rockets.
        if let (true, Some((_, p, pose))) = (self.is_led_by_rocket(), self.main_rocket()) {
            let s = pose.scale.max(1e-3);
            let (area, span, z) = (p.frontal_area() * s * s, p.body_diameter() * s, pose.pos.z);
            return RefValues { area, chord: p.full_length() * s, span, aspect: span * span / area, is_wing: false, z: (z - 0.5 * span, z + 0.5 * span) };
        }
        let tris = self.rest_triangles(|o| o.shape.is_solid());
        let shadow = |tris: &[[Vec3; 3]]| {
            let (lo, hi) = tris.iter().flatten().fold((Vec3::MAX, Vec3::MIN), |(a, b), p| (a.min(*p), b.max(*p)));
            (lo, hi, frontal_area(tris, lo, hi).max(1e-6))
        };
        // A rotor gives the scale of the scene. The area is that of the bodies, whose forces are measured, if there are any.
        if let (Some(d), Some((_, pose))) = (self.rotor_diameter(), self.main_rotor()) {
            let z = pose.pos.z;
            let area = if tris.is_empty() { 0.25 * std::f32::consts::PI * d * d } else { shadow(&tris).2 };
            return RefValues { area, chord: d, span: d, aspect: d * d / area, is_wing: false, z: (z - 0.5 * d, z + 0.5 * d) };
        }
        if tris.is_empty() {
            return RefValues { area: 1.0, chord: 1.0, span: 1.0, aspect: 1.0, is_wing: false, z: (-0.5, 0.5) };
        }
        let (lo, hi, area) = shadow(&tris);
        let span = hi.z - lo.z;
        RefValues { area, chord: (hi.x - lo.x).max(1e-3), span, aspect: span * span / area, is_wing: false, z: (lo.z, hi.z) }
    }

    /// The largest rotor in sight.
    pub fn main_rotor(&self) -> Option<(&RotorParams, Pose)> {
        self.rotors().map(|(_, p)| p).max_by(|a, b| (a.0.radius() * a.1.scale).total_cmp(&(b.0.radius() * b.1.scale)))
    }

    /// Every rotor in sight with its object and its pose at rest.
    pub fn rotors(&self) -> impl Iterator<Item = (usize, (&RotorParams, Pose))> {
        self.objects.iter().enumerate().filter(|(_, o)| o.visible).filter_map(|(i, o)| match &o.shape {
            Shape::Rotor(p) => Some((i, (p, o.pose_at(0.0).0))),
            _ => None,
        })
    }

    /// Of the largest rotor, in scene units.
    pub fn rotor_diameter(&self) -> Option<f32> {
        self.main_rotor().map(|(p, pose)| 2.0 * p.radius() * pose.scale.max(1e-3))
    }

    /// Without a wing the diameter of its rotor is the size of a scene.
    pub fn is_led_by_rotor(&self) -> bool {
        self.main_wing().is_none() && self.main_rotor().is_some()
    }

    /// The longest rocket in sight with its object and its pose at rest.
    pub fn main_rocket(&self) -> Option<(usize, &RocketParams, Pose)> {
        let rockets = self.objects.iter().enumerate().filter(|(_, o)| o.visible).filter_map(|(i, o)| match &o.shape {
            Shape::Rocket(p) => Some((i, p, o.pose_at(0.0).0)),
            _ => None,
        });
        rockets.max_by(|a, b| (a.1.full_length() * a.2.scale).total_cmp(&(b.1.full_length() * b.2.scale)))
    }

    /// Without a wing and a rotor the rocket is what a scene is about.
    pub fn is_led_by_rocket(&self) -> bool {
        self.main_wing().is_none() && self.main_rotor().is_none() && self.main_rocket().is_some()
    }

    /// Diameter of the rotor or length of the rocket where one of them is the measure of the scene.
    pub fn lead_length(&self) -> Option<f32> {
        if self.is_led_by_rotor() {
            return self.rotor_diameter();
        }
        let (_, p, pose) = self.main_rocket().filter(|_| self.is_led_by_rocket())?;
        Some(p.full_length() * pose.scale.max(1e-3))
    }

    pub fn has_wing(&self) -> bool {
        self.objects.iter().any(|o| o.visible && matches!(o.shape, Shape::Wing(_)))
    }

    /// Default rotation centre for angle of attack and moments: the quarter
    /// point of the main wing's mean chord, else the middle of the model. The middle of a
    /// spinning body lies on its axis: blades reach further to one side than to the other, and
    /// about any other point the thrust along the axis would look like a pitching moment.
    pub fn pivot(&self) -> Vec3 {
        if let Some((p, pose)) = self.main_wing() {
            return pose.matrix().transform_point3(wing::planform(p).quarter_mac);
        }
        if let (true, Some((_, _, pose))) = (self.is_led_by_rocket(), self.main_rocket()) {
            // The middle of its axis; fins may reach further to one side than to the other.
            return pose.pos;
        }
        let tris = self.rest_triangles(|_| true);
        if tris.is_empty() {
            return Vec3::ZERO;
        }
        let (lo, hi) = tris.iter().flatten().fold((Vec3::MAX, Vec3::MIN), |(a, b), p| (a.min(*p), b.max(*p)));
        self.middle(lo, hi)
    }

    /// Middle of the bounds, moved onto the axis of the only body that spins.
    fn middle(&self, lo: Vec3, hi: Vec3) -> Vec3 {
        let middle = lo * 0.5 + hi * 0.5;
        let mut spinning = self.objects.iter().filter(|o| o.visible && (o.spin != 0.0 || !o.shape.is_solid()));
        let (Some(o), None) = (spinning.next(), spinning.next()) else { return middle };
        let pose = o.pose_at(0.0).0;
        let axis = if let Shape::Rotor(p) = &o.shape { p.axis() } else { Vec3::X };
        let axis = pose.matrix().transform_vector3(axis).normalize_or_zero();
        pose.pos + axis * (middle - pose.pos).dot(axis)
    }

    /// Leading edge of the main wing at its root, else the foremost point, in model space at t = 0.
    /// Without a wing this meshes the scene.
    pub fn nose(&self) -> Option<Vec3> {
        if let Some((p, pose)) = self.main_wing() {
            let root = &wing::stations(p).list[0];
            let (sin, cos) = root.twist_deg.to_radians().sin_cos();
            return Some(pose.matrix().transform_point3(root.quarter + vec3(-cos, sin, 0.0) * 0.25 * root.chord));
        }
        self.rest_triangles(|_| true).into_iter().flatten().min_by(|a, b| a.x.total_cmp(&b.x))
    }

    /// Box around the model over the whole loop and the alpha range (about
    /// `pivot()`), with a lattice of at most `budget_cells`.
    pub fn auto_domain(&self, d: &DomainParams) -> Domain {
        fit_domain(self.extent(d), d)
    }

    /// One box that suits this scene and also `other`, for two flows that are to be compared.
    /// On the ground both touch the same belt. The reference length is that of `self`.
    pub fn auto_domain_beside(&self, other: &Scene, d: &DomainParams) -> Domain {
        let (own, mut b) = (self.extent(d), other.extent(d));
        if d.ground {
            let down = own.lo.y - b.lo.y;
            for y in [&mut b.lo.y, &mut b.hi.y, &mut b.height.0, &mut b.height.1] {
                *y += down;
            }
        }
        let both = Extent {
            lo: own.lo.min(b.lo),
            hi: own.hi.max(b.hi),
            height: (own.height.0.min(b.height.0), own.height.1.max(b.height.1)),
            chord: own.chord.max(b.chord),
            room: own.room.max(b.room),
        };
        Domain { ref_len: own.chord, ..fit_domain(both, d) }
    }

    fn extent(&self, d: &DomainParams) -> Extent {
        let objects: Vec<_> = self.objects.iter().filter(|o| o.visible).map(|o| (o, o.build_meshes())).collect();
        let mut room = None;
        let (pivot, chord) = if let Some((p, pose)) = self.main_wing() {
            let pf = wing::planform(p);
            (pose.matrix().transform_point3(pf.quarter_mac), pf.mac * pose.scale.max(1e-3))
        } else if let (true, Some((_, p, pose))) = (self.is_led_by_rocket(), self.main_rocket()) {
            // A slender body disturbs the air no further than a few of its diameters.
            room = Some(1.5 * p.body_diameter() * pose.scale.max(1e-3));
            (pose.pos, p.full_length() * pose.scale.max(1e-3))
        } else {
            // The fallback chord needs only the rest bounds, not the rasterized frontal area.
            let (lo, hi) = objects.iter().flat_map(|(o, pieces)| rest_triangles(o, pieces)).flatten()
                .fold((Vec3::MAX, Vec3::MIN), |(lo, hi), p| (lo.min(p), hi.max(p)));
            let length = self.rotor_diameter().unwrap_or(hi.x - lo.x);
            if lo.x <= hi.x { (self.middle(lo, hi), length.max(1e-3)) } else { (Vec3::ZERO, 1.0) }
        };
        let mut breaks = vec![0.0, finite_or(self.loop_len, 0.0).max(0.0)];
        breaks.extend(objects.iter().flat_map(|(o, _)| o.keys.iter().map(|k| k.t)).filter(|t| t.is_finite()));
        breaks.sort_by(f32::total_cmp);
        breaks.dedup();
        // Short intervals need intermediate samples even when they fall between loop samples.
        let mut times = vec![breaks[0]];
        for w in breaks.windows(2) {
            times.extend((1..16).map(|i| w[0] + (w[1] - w[0]) * (i as f32 / 16.0)));
            times.push(w[1]);
        }
        let (a, b) = (finite_or(d.alpha.0, 0.0), finite_or(d.alpha.1, 0.0));
        let (a0, a1) = (a.min(b), a.max(b));
        let alphas = [a0, a1, 0f32.clamp(a0, a1), (a0 + a1) * 0.5];
        let attitudes = alphas.map(|a| attitude(a, d.beta, pivot));
        let (mut lo, mut hi) = (Vec3::MAX, Vec3::MIN);
        // Height of the body alone, for the ground clearance.
        let (mut ylo, mut yhi) = (f32::MAX, f32::MIN);
        for (o, pieces) in objects {
            let static_pose = o.keys.len() <= 1;
            let times = if static_pose { &times[..1] } else { &times };
            let spinning = o.spin.is_finite() && o.spin != 0.0;
            let poses: Vec<_> = times.iter().map(|&t| o.pose_at(t)).collect();
            for piece in pieces {
                let reduced;
                let pts = if let Shape::Rotor(p) = &o.shape {
                    // The blades sweep the disc. That of a helicopter blows down, which needs room as well.
                    let below = if p.kind == RotorKind::Helicopter && !d.ground { 1.6 * p.radius() } else { 0.0 };
                    reduced = p.rim().chain(p.rim().map(|q| q - p.axis() * below)).collect();
                    &reduced
                } else if times.len() * alphas.len() > 200 {
                    reduced = extremes(&piece.mesh.pos);
                    &reduced
                } else {
                    &piece.mesh.pos
                };
                for (pose, ctl) in &poses {
                    let pose = pose.matrix();
                    let hinge = Object::deflection(&piece.hinge, ctl);
                    for (i, att) in attitudes.iter().enumerate() {
                        let m = *att * pose;
                        let (mut p_lo, mut p_hi) = (Vec3::MAX, Vec3::MIN);
                        if spinning {
                            // A deflected vertex sweeps a circle around local x. Bound the whole
                            // circle so the box also works when playback restarts at any phase.
                            let y = m.y_axis.truncate();
                            let z = m.z_axis.truncate();
                            let reach = (y * y + z * z).sqrt();
                            for &p in pts {
                                let p = hinge.transform_point3(p);
                                let center = m.transform_point3(Vec3::X * p.x);
                                let r = reach * p.y.hypot(p.z);
                                (p_lo, p_hi) = (p_lo.min(center - r), p_hi.max(center + r));
                            }
                        } else {
                            let m = m * hinge;
                            for &p in pts {
                                let w = m.transform_point3(p);
                                (p_lo, p_hi) = (p_lo.min(w), p_hi.max(w));
                            }
                        }
                        (lo, hi) = (lo.min(p_lo), hi.max(p_hi));
                        if i == 2 {
                            (ylo, yhi) = (ylo.min(p_lo.y), yhi.max(p_hi.y));
                        }
                    }
                }
            }
        }
        if lo.x > hi.x {
            (lo, hi, ylo, yhi) = (Vec3::splat(-0.5), Vec3::splat(0.5), -0.5, 0.5);
        }
        Extent { lo, hi, height: (ylo, yhi), chord, room: room.unwrap_or(chord) }
    }
}

/// What a scene needs of the space around it.
struct Extent {
    lo: Vec3,
    hi: Vec3,
    /// Of the body alone, for the ground clearance.
    height: (f32, f32),
    chord: f32,
    /// The length that the free space goes by, normally the chord.
    room: f32,
}

fn fit_domain(Extent { lo, hi, height: (ylo, yhi), chord, room }: Extent, d: &DomainParams) -> Domain {
    let ext = hi - lo;
    let margin = finite_or(d.margin, 1.0).clamp(0.2, 5.0);
    // Disturbances scale with the lifting surfaces, not the overall length: the caps keep
    // an assembly many chords long (an airliner) from getting an ocean of empty cells.
    let l = ext.x.max(ext.y).max(room).min((4.0 * room).max(2.0 * ext.y));
    let m = (0.5 * l).max(1.2 * ext.y.max(ext.z.min(l).min(3.0 * room))) * margin;
    let mut min = vec3(lo.x - (1.2 * l * margin).max(m), lo.y - m, lo.z - m);
    let max = vec3(hi.x + (2.8 * l * margin).max(m), hi.y + m, hi.z + m);
    if d.ground {
        min.y = lo.y - d.clearance.unwrap_or(0.12 * (yhi - ylo)).max(0.0);
    }
    let symmetric = d.symmetric;
    if symmetric {
        min.z = 0.0;
    }
    let size = (max - min).max(Vec3::splat(0.01));
    let budget = d.budget_cells.max(4096);
    let mut dx = (size.x as f64 * size.y as f64 * size.z as f64 / budget as f64).cbrt() as f32;
    dx = dx.max(size.max_element() / 1024.0);
    let n = loop {
        // Round outward so meeting the cell budget never clips the requested margin.
        let n = size.to_array().map(|s| ((s as f64 / dx as f64 / 4.0).ceil().max(2.0) as u32) * 4);
        if n.iter().map(|v| *v as u64).product::<u64>() <= budget {
            break n;
        }
        dx *= 1.003;
    };
    // Spread the rounding evenly, but keep the floor and the mirror plane where they are.
    let real = vec3(n[0] as f32, n[1] as f32, n[2] as f32) * dx;
    let mut low = min - (real - size) * 0.5;
    if d.ground {
        low.y = min.y;
    }
    if symmetric {
        low.z = 0.0;
    }
    Domain { n, dx, origin: low + Vec3::splat(dx * 0.5), symmetric, ground: d.ground, ref_len: chord }
}

/// The circle that the blades of a rotor reach.
fn rest_rim(o: &Object) -> impl Iterator<Item = Vec3> + use<> {
    let m = o.pose_at(0.0).0.matrix();
    let rim = if let Shape::Rotor(p) = &o.shape { Some(p.rim()) } else { None };
    rim.into_iter().flatten().map(move |p| m.transform_point3(p))
}

fn rest_triangles<'a>(o: &Object, pieces: &'a [Piece]) -> impl Iterator<Item = [Vec3; 3]> + use<'a> {
    let m = o.pose_at(0.0).0.matrix();
    pieces.iter().flat_map(move |p| p.mesh.tri.iter().map(move |t| p.mesh.corners(t).map(|v| m.transform_point3(v))))
}

/// The points that can matter for a bounding box under any rotation.
fn extremes(p: &[Vec3]) -> Vec<Vec3> {
    const DIRS: usize = 200;
    if p.len() <= DIRS * 4 {
        return p.to_vec();
    }
    (0..DIRS)
        .map(|i| {
            // Fibonacci sphere.
            let y = 1.0 - 2.0 * (i as f32 + 0.5) / DIRS as f32;
            let a = i as f32 * 2.399_963;
            let d = vec3((1.0 - y * y).sqrt() * a.cos(), y, (1.0 - y * y).sqrt() * a.sin());
            *p.iter().max_by(|a, b| a.dot(d).total_cmp(&b.dot(d))).unwrap()
        })
        .collect()
}

/// Area of the union of the triangles' shadows on the y-z plane.
fn frontal_area(tris: &[[Vec3; 3]], lo: Vec3, hi: Vec3) -> f32 {
    const N: usize = 384;
    let cell = ((hi.y - lo.y).max(hi.z - lo.z) / N as f32).max(1e-9);
    let mut hit = vec![false; (N + 1) * (N + 1)];
    for t in tris {
        let q = t.map(|p| Vec2::new((p.z - lo.z) / cell, (p.y - lo.y) / cell));
        let area = (q[1] - q[0]).perp_dot(q[2] - q[0]);
        if area.abs() < 1e-9 {
            continue;
        }
        let (a, b) = (q[0].min(q[1]).min(q[2]), q[0].max(q[1]).max(q[2]));
        for y in a.y as usize..=(b.y as usize).min(N) {
            for z in a.x as usize..=(b.x as usize).min(N) {
                let p = Vec2::new(z as f32 + 0.5, y as f32 + 0.5);
                if (0..3).all(|i| (q[(i + 1) % 3] - q[i]).perp_dot(p - q[i]) * area >= 0.0) {
                    hit[z + (N + 1) * y] = true;
                }
            }
        }
    }
    hit.iter().filter(|h| **h).count() as f32 * cell * cell
}
