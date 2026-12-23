//! Parametric wing: one watertight loft from the left tip to the right tip,
//! with control surfaces cut out as separate pieces that stay sealed against
//! the wing at any deflection.
//!
//! Local origin: root quarter chord; x chordwise (downstream), y up, z span.
//! A one-sided wing grows toward +z.

use crate::finite_or;
use crate::mesh::{self, TriMesh};
use crate::profile::Profile;
use crate::scene::{Hinge, Piece};
use crate::types::MAX_PARTS;
use glam::{Vec2, Vec3, vec2, vec3};
use serde::{Deserialize, Serialize};
use std::{cell::RefCell, collections::VecDeque};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WingParams {
    pub root: Profile,
    /// None keeps the root section all the way out.
    pub tip: Option<Profile>,
    /// Tip to tip; with `both_sides == false` it is the length of the one side.
    pub span: f32,
    /// Root chord.
    pub chord: f32,
    /// Tip chord / root chord.
    pub taper: f32,
    /// Quarter-chord sweep.
    pub sweep_deg: f32,
    /// Tip incidence relative to the root; negative is washout.
    pub twist_deg: f32,
    pub dihedral_deg: f32,
    /// Winglet height, 0 = none.
    pub winglet: f32,
    /// Winglet angle from the horizontal; 90 is upright.
    pub winglet_cant_deg: f32,
    pub controls: Vec<Control>,
    pub both_sides: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Control {
    pub name: String,
    /// Hinge position, x/c.
    pub hinge: f32,
    /// Start and end as fractions of the semi-span.
    pub s0: f32,
    pub s1: f32,
    /// Aileron: the two halves deflect in opposite directions.
    pub anti: bool,
}

impl Control {
    pub fn new(name: &str, hinge: f32, s0: f32, s1: f32, anti: bool) -> Self {
        Control { name: name.into(), hinge, s0, s1, anti }
    }
}

impl Default for Control {
    fn default() -> Self {
        Control::new("flap", 0.75, 0.05, 0.5, false)
    }
}

impl Default for WingParams {
    fn default() -> Self {
        WingParams {
            root: Profile::default(),
            tip: None,
            // Aspect ratio 6 at taper 0.6.
            span: 4.8,
            chord: 1.0,
            taper: 0.6,
            sweep_deg: 10.0,
            twist_deg: 0.0,
            dihedral_deg: 0.0,
            winglet: 0.0,
            winglet_cant_deg: 80.0,
            controls: vec![Control::new("flap", 0.72, 0.05, 0.5, false), Control::new("aileron", 0.75, 0.55, 0.92, true)],
            both_sides: true,
        }
    }
}

/// Planform of the wing without winglets.
#[derive(Clone, Copy, Debug)]
pub struct Planform {
    pub area: f32,
    /// Mean aerodynamic chord.
    pub mac: f32,
    pub span: f32,
    /// Quarter chord of the mean aerodynamic chord, local frame.
    pub quarter_mac: Vec3,
}

pub fn planform(p: &WingParams) -> Planform {
    let p = sane(p);
    let semi = semi_span(&p);
    let l = p.taper;
    let sides = if p.both_sides { 2.0 } else { 1.0 };
    let z = semi * (1.0 + 2.0 * l) / (3.0 * (1.0 + l));
    Planform {
        area: semi * p.chord * (1.0 + l) * 0.5 * sides,
        mac: 2.0 / 3.0 * p.chord * (1.0 + l + l * l) / (1.0 + l),
        span: p.span,
        quarter_mac: vec3(
            z * p.sweep_deg.to_radians().tan(),
            z * p.dihedral_deg.to_radians().tan(),
            if p.both_sides { 0.0 } else { z },
        ),
    }
}

/// Keep slider extremes from producing inverted or infinite geometry.
fn sane(p: &WingParams) -> WingParams {
    let mut p = p.clone();
    p.chord = finite_or(p.chord, 1.0).max(0.01);
    p.span = finite_or(p.span, 4.8).max(0.05);
    p.taper = finite_or(p.taper, 0.6).clamp(0.03, 3.0);
    p.sweep_deg = finite_or(p.sweep_deg, 0.0).clamp(-75.0, 75.0);
    p.dihedral_deg = finite_or(p.dihedral_deg, 0.0).clamp(-45.0, 45.0);
    p.twist_deg = finite_or(p.twist_deg, 0.0).clamp(-30.0, 30.0);
    p.winglet = finite_or(p.winglet, 0.0).max(0.0);
    p.winglet_cant_deg = finite_or(p.winglet_cant_deg, 80.0).clamp(-100.0, 100.0);
    p
}

fn semi_span(p: &WingParams) -> f32 {
    if p.both_sides { p.span * 0.5 } else { p.span }
}

/// Chordwise panels per surface.
const N: usize = 40;
/// Half thickness floor (chord units): a slightly blunt trailing edge avoids degenerate faces.
const MIN_HALF: f32 = 0.0012;

/// A section sampled as upper and lower surfaces at shared chord stations, so
/// root and tip can be blended and cut at a hinge without changing topology.
#[derive(Clone)]
struct Section {
    x: Vec<f32>,
    up: Vec<f32>,
    lo: Vec<f32>,
}

impl Section {
    fn sample(profile: &Profile, x: &[f32]) -> Section {
        let mut o = profile.outline();
        o.retain(|p| p.is_finite());
        if o.len() < 3 {
            o = Profile::Naca("0012".into()).outline();
        }
        let (a, b) = o.iter().fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p.x), b.max(p.x)));
        let k = 1.0 / (b - a).max(1e-6);
        o.iter_mut().for_each(|p| *p = vec2((p.x - a) * k, p.y * k));
        let (mut up, mut lo) = (Vec::new(), Vec::new());
        for &xi in x {
            let q = xi.clamp(2e-4, 1.0 - 2e-4);
            let (mut hi, mut low) = (f32::MIN, f32::MAX);
            for i in 0..o.len() {
                let (p0, p1) = (o[i], o[(i + 1) % o.len()]);
                if (p0.x <= q) != (p1.x <= q) {
                    let y = p0.y + (p1.y - p0.y) * (q - p0.x) / (p1.x - p0.x);
                    hi = hi.max(y);
                    low = low.min(y);
                }
            }
            if hi < low {
                (hi, low) = (0.0, 0.0);
            }
            let (mid, half) = ((hi + low) * 0.5, ((hi - low) * 0.5).max(MIN_HALF));
            up.push(mid + half);
            lo.push(mid - half);
        }
        Section { x: x.to_vec(), up, lo }
    }

    fn blend(&self, o: &Section, t: f32) -> Section {
        let f = |a: &[f32], b: &[f32]| a.iter().zip(b).map(|(a, b)| a + (b - a) * t).collect();
        Section { x: self.x.clone(), up: f(&self.up, &o.up), lo: f(&self.lo, &o.lo) }
    }

    fn surface_at(&self, x: f32) -> (f32, f32) {
        let i = self.x.partition_point(|v| *v < x).clamp(1, self.x.len() - 1);
        let t = ((x - self.x[i - 1]) / (self.x[i] - self.x[i - 1]).max(1e-9)).clamp(0.0, 1.0);
        let f = |v: &[f32]| v[i - 1] + (v[i] - v[i - 1]) * t;
        (f(&self.up), f(&self.lo))
    }

    fn max_abs(&self) -> (f32, f32) {
        let half = self.up.iter().zip(&self.lo).map(|(u, l)| (u - l) * 0.5).fold(0.0, f32::max);
        let off = self.up.iter().chain(&self.lo).map(|v| v.abs()).fold(0.0, f32::max);
        (half, off)
    }

    /// Upper surface from the tail to the nose, then lower back to the tail.
    /// Points behind `cut` fold onto the hinge face.
    fn ring(&self, cut: Option<f32>) -> Vec<Vec2> {
        let face = cut.map(|h| (h, self.surface_at(h)));
        let point = |i: usize, upper: bool| {
            let x = self.x[i];
            match face {
                Some((h, (yu, yl))) if x > h + 1e-6 => {
                    let (f, mid) = ((x - h) / (1.0 - h), (yu + yl) * 0.5);
                    let (from, to) = if upper { (yu, mid + 2e-4) } else { (yl, mid - 2e-4) };
                    vec2(h, from + (to - from) * f)
                }
                _ => vec2(x, if upper { self.up[i] } else { self.lo[i] }),
            }
        };
        let n = self.x.len();
        (0..n).rev().map(|i| point(i, true)).chain((0..n).map(|i| point(i, false))).collect()
    }
}

/// Where a section sits: quarter-chord point, chord, twist, and the roll of the section plane.
#[derive(Clone, Copy)]
struct Place {
    q: Vec3,
    chord: f32,
    twist: f32,
    roll: f32,
}

impl Place {
    fn point(&self, s: Vec2) -> Vec3 {
        let v = Vec2::from_angle(-self.twist).rotate(vec2(s.x - 0.25, s.y) * self.chord);
        self.q + vec3(v.x, v.y * self.roll.cos(), -v.y * self.roll.sin())
    }
}

struct Builder {
    p: WingParams,
    root: Section,
    tip: Section,
    semi: f32,
    /// Controls that survive clamping: (index, hinge, u0, u1) with u in world span units.
    controls: Vec<(usize, f32, f32, f32)>,
    /// Span length taken by the rounded tip (0 with a winglet).
    cap: f32,
}

impl Builder {
    fn new(p: &WingParams) -> Builder {
        let p = sane(p);
        let semi = semi_span(&p);
        let hinges: Vec<f32> = p.controls.iter().map(|c| finite_or(c.hinge, 0.75).clamp(0.4, 0.95)).collect();
        let mut x: Vec<f32> = (0..=N).map(|i| 0.5 * (1.0 - (std::f32::consts::PI * i as f32 / N as f32).cos())).collect();
        // A station exactly on every hinge keeps the cut faces planar.
        for h in &hinges {
            x.retain(|v| (v - h).abs() > 0.008);
            x.push(*h);
        }
        x.sort_by(f32::total_cmp);
        x.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        let root = Section::sample(&p.root, &x);
        let tip = p.tip.as_ref().map_or_else(|| root.clone(), |p| Section::sample(p, &x));
        let cap = if p.winglet > 0.0 { 0.0 } else { (tip.max_abs().0 * p.chord * p.taper).min(0.3 * semi) };
        // Controls stop short of the tip so the tip itself stays whole.
        let limit = semi - cap - 0.005 * semi;
        let controls = p
            .controls
            .iter()
            .enumerate()
            .filter_map(|(k, c)| {
                let u0 = finite_or(c.s0, 0.0).clamp(0.0, 1.0) * semi;
                let u1 = (finite_or(c.s1, 0.0).clamp(0.0, 1.0) * semi).min(limit);
                (u1 - u0 > 0.02 * semi).then_some((k, hinges[k], u0, u1))
            })
            .collect();
        Builder { p, root, tip, semi, controls, cap }
    }

    fn section(&self, u: f32) -> Section {
        self.root.blend(&self.tip, (u / self.semi).clamp(0.0, 1.0))
    }

    /// Placement of the straight wing at span station u (0..semi).
    fn place(&self, u: f32) -> Place {
        let p = &self.p;
        let e = u / self.semi;
        Place {
            q: vec3(u * p.sweep_deg.to_radians().tan(), u * p.dihedral_deg.to_radians().tan(), u),
            chord: p.chord * (1.0 + (p.taper - 1.0) * e),
            twist: p.twist_deg.to_radians() * e,
            roll: 0.0,
        }
    }

    fn ring(&self, pl: Place, s: &Section, cut: Option<f32>) -> Vec<Vec3> {
        s.ring(cut).iter().map(|v| pl.point(*v)).collect()
    }

    /// Rings of the right half, root to tip.
    fn half(&self) -> Vec<Vec<Vec3>> {
        let end = self.semi - self.cap;
        let mut brk: Vec<f32> = (0..=10).map(|i| end * i as f32 / 10.0).collect();
        brk.extend(self.controls.iter().flat_map(|c| [c.2, c.3]));
        brk.sort_by(f32::total_cmp);
        brk.dedup_by(|a, b| (*a - *b).abs() < 1e-4 * self.semi);
        let mut st: Vec<(f32, Option<f32>)> = vec![];
        for w in brk.windows(2) {
            let m = (w[0] + w[1]) * 0.5;
            let cut = self.controls.iter().filter(|c| c.2 < m && m < c.3).map(|c| c.1).min_by(f32::total_cmp);
            for u in [w[0], w[1]] {
                if st.last() != Some(&(u, cut)) {
                    st.push((u, cut));
                }
            }
        }
        let mut rings: Vec<Vec<Vec3>> =
            st.iter().map(|&(u, cut)| self.ring(self.place(u), &self.section(u), cut)).collect();
        if self.p.winglet > 0.0 {
            self.winglet(&mut rings);
        } else {
            for k in 1..=4 {
                let a = (85.0 * k as f32 / 4.0f32).to_radians();
                let u = end + self.cap * a.sin();
                rings.push(self.ring(self.place(u), &shrink(&self.tip, a.cos()), None));
            }
        }
        rings
    }

    /// The path of the winglet from the wing tip, and its length.
    fn winglet_path(&self) -> (impl Fn(f32) -> Place + use<>, f32, f32) {
        let p = &self.p;
        let base = self.place(self.semi);
        let h = p.winglet;
        let (a0, a1) = (p.dihedral_deg.to_radians(), p.winglet_cant_deg.to_radians());
        let turn = a1 - a0;
        let off = self.tip.max_abs().1;
        // Twist moves the trailing edge away from the bend centerline, increasing the radius needed.
        let depth = off + 0.75 * base.twist.sin().abs();
        let radius = (0.45 * h / turn.abs().max(0.05)).max(2.5 * depth * base.chord);
        let arc = radius * turn.abs();
        let arc = if arc < 1e-4 { 0.0 } else { arc };
        let straight = (h - arc).max(0.35 * h);
        let total = arc + straight;
        let sweep = p.sweep_deg.max(35.0).to_radians().tan();
        let at = move |s: f32| {
            let delta = if arc > 0.0 { turn * (s / arc).min(1.0) } else { 0.0 };
            let a = a0 + delta;
            let length = 2.0 * radius * (0.5 * delta).sin().abs();
            let (sin, cos) = (a0 + 0.5 * delta).sin_cos();
            let (mut z, mut y) = (length * cos, length * sin);
            if s > arc {
                z += (s - arc) * a1.cos();
                y += (s - arc) * a1.sin();
            }
            Place {
                q: base.q + vec3(s * sweep, y, z),
                chord: base.chord * (1.0 - 0.55 * s / total),
                twist: base.twist,
                // Blend from the vertical tip section to one square to the path.
                roll: (if arc > 0.0 { a } else { a1 }) * (s / total).min(1.0),
            }
        };
        (at, arc, straight)
    }

    /// Continue the loft along a circular blend from the wing plane up to the cant angle, then straight.
    fn winglet(&self, rings: &mut Vec<Vec<Vec3>>) {
        let (at, arc, straight) = self.winglet_path();
        let total = arc + straight;
        let p = &self.p;
        let a1 = p.winglet_cant_deg.to_radians();
        let sweep = p.sweep_deg.max(35.0).to_radians().tan();
        let half = self.tip.max_abs().0;
        if arc > 0.0 {
            for k in 1..=8 {
                rings.push(self.ring(at(arc * k as f32 / 8.0), &self.tip, None));
            }
        }
        for k in 1..=3 {
            rings.push(self.ring(at(arc + straight * k as f32 / 3.0), &self.tip, None));
        }
        let end = at(total);
        let r = half * end.chord;
        let dir = vec3(sweep, a1.sin(), a1.cos());
        for k in 1..=4 {
            let a = (85.0 * k as f32 / 4.0f32).to_radians();
            let pl = Place { q: end.q + dir * (r * a.sin()), ..end };
            rings.push(self.ring(pl, &shrink(&self.tip, a.cos()), None));
        }
    }

    fn main_mesh(&self) -> TriMesh {
        let right = self.half();
        let rings = if self.p.both_sides {
            let mut all: Vec<Vec<Vec3>> = right.iter().rev().map(|r| mirror(r)).collect();
            // The root ring is shared by both halves.
            all.pop();
            all.extend(right);
            all
        } else {
            right
        };
        let n = self.root.x.len() - 1;
        let mut cap: Vec<[usize; 3]> = vec![];
        for i in 0..n {
            let (u0, u1, l0, l1) = (n - i, n - i - 1, n + 1 + i, n + 2 + i);
            cap.push([u0, l0, l1]);
            cap.push([u0, l1, u1]);
        }
        capped(&rings, &cap)
    }

    /// The surface aft of the hinge, with a round nose centred on the hinge axis.
    fn control(&self, hinge: f32, u0: f32, u1: f32, left: bool) -> TriMesh {
        const ARC: usize = 8;
        let gap = (0.003 * self.p.chord).min((u1 - u0) * 0.1);
        let mut m = 0;
        let mut rings: Vec<Vec<Vec3>> = (0..=6)
            .map(|k| {
                let u = u0 + gap + (u1 - u0 - 2.0 * gap) * k as f32 / 6.0;
                let s = self.section(u);
                let aft: Vec<usize> = (0..s.x.len()).filter(|&i| s.x[i] > hinge - 1e-6).collect();
                m = aft.len();
                let (yu, yl) = s.surface_at(hinge);
                let (mid, r) = ((yu + yl) * 0.5, (yu - yl) * 0.5);
                let mut ring: Vec<Vec2> = aft.iter().rev().map(|&i| vec2(s.x[i], s.up[i])).collect();
                ring.extend((1..=ARC).map(|k| {
                    let a = std::f32::consts::PI * (0.5 + k as f32 / (ARC + 1) as f32);
                    vec2(hinge + r * a.cos(), mid + r * a.sin())
                }));
                ring.extend(aft.iter().map(|&i| vec2(s.x[i], s.lo[i])));
                let pl = self.place(u);
                ring.iter().map(|v| pl.point(*v)).collect()
            })
            .collect();
        if left {
            rings = rings.iter().rev().map(|r| mirror(r)).collect();
        }
        let lower = |i: usize| m + ARC + i;
        let mut cap = vec![];
        for i in 0..m - 1 {
            let (a, b) = (m - 1 - i, m - 2 - i);
            cap.push([a, lower(i), lower(i + 1)]);
            cap.push([a, lower(i + 1), b]);
        }
        // Nose: a fan from the upper hinge point round to the lower one.
        for k in m..m + ARC {
            cap.push([m - 1, k, k + 1]);
        }
        capped(&rings, &cap)
    }

    fn hinge(&self, k: usize, h: f32, u0: f32, u1: f32, left: bool) -> Hinge {
        let at = |u: f32| {
            let (yu, yl) = self.section(u).surface_at(h);
            let p = self.place(u).point(vec2(h, (yu + yl) * 0.5));
            if left { vec3(p.x, p.y, -p.z) } else { p }
        };
        let (mut a, mut b) = (at(u0), at(u1));
        if left {
            (a, b) = (b, a);
        }
        // The axis points toward +z on both sides, so a negative turn lowers the trailing edge.
        let sign = if left && self.p.controls[k].anti { 1.0 } else { -1.0 };
        Hinge { origin: (a + b) * 0.5, axis: (b - a).normalize_or(Vec3::Z), control: k, sign }
    }

    /// (name, control slot, left side) for every control piece, in build order.
    fn control_pieces(&self) -> impl Iterator<Item = (String, (usize, f32, f32, f32), bool)> {
        self.controls.iter().flat_map(move |&c| {
            let name = &self.p.controls[c.0].name;
            let sides: &[bool] = if self.p.both_sides { &[false, true] } else { &[false] };
            sides.iter().map(move |&left| {
                let side = if !self.p.both_sides { "" } else if left { " L" } else { " R" };
                (format!("{name}{side}"), c, left)
            })
        })
    }
}

fn mirror(r: &[Vec3]) -> Vec<Vec3> {
    r.iter().map(|p| vec3(p.x, p.y, -p.z)).collect()
}

/// Thin a section about its camber line and pull the ends in, for rounded tips.
fn shrink(s: &Section, f: f32) -> Section {
    let c = 1.0 - 0.07 * (1.0 - f);
    let mut out = s.clone();
    for i in 0..s.x.len() {
        let (mid, half) = ((s.up[i] + s.lo[i]) * 0.5, (s.up[i] - s.lo[i]) * 0.5);
        out.x[i] = 0.5 + (s.x[i] - 0.5) * c;
        out.up[i] = mid + half * f;
        out.lo[i] = mid - half * f;
    }
    out
}

/// Loft plus end caps given as ring-index triangles, counter-clockwise seen from +z.
fn capped(rings: &[Vec<Vec3>], cap: &[[usize; 3]]) -> TriMesh {
    let mut m = mesh::loft(rings, [&[], &[]]);
    let last = ((rings.len() - 1) * rings[0].len()) as u32;
    m.tri.extend(cap.iter().map(|t| [t[0] as u32, t[2] as u32, t[1] as u32]));
    m.tri.extend(cap.iter().map(|t| t.map(|i| i as u32 + last)));
    m
}

/// Rigid pieces: the fixed wing first, then every control (right, then left).
/// A section of the bare lifting surface, for methods that need no solid shape.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Station {
    /// Quarter-chord point, local frame.
    pub quarter: Vec3,
    pub chord: f32,
    /// Nose up positive.
    pub twist_deg: f32,
    /// 0 at the root section, 1 at the tip section and along a winglet.
    pub eta: f32,
}

/// The right half from root to tip, with the winglet, and the share of its length that is wing.
pub fn stations(p: &WingParams) -> (Vec<Station>, f32) {
    let b = Builder::new(p);
    let station = |pl: Place, eta| Station { quarter: pl.q, chord: pl.chord, twist_deg: pl.twist.to_degrees(), eta };
    let mut out = vec![station(b.place(0.0), 0.0), station(b.place(b.semi), 1.0)];
    let mut length = 0.0;
    if b.p.winglet > 0.0 {
        let (at, arc, straight) = b.winglet_path();
        length = arc + straight;
        let bends = if arc > 0.0 { vec![arc * 0.5, arc] } else { vec![] };
        out.extend(bends.into_iter().chain([length]).map(|s| station(at(s), 1.0)));
    }
    let semi = b.semi * vec2(1.0, b.p.dihedral_deg.to_radians().tan()).length();
    (out, semi / (semi + length))
}

/// The lofted surface as a function of span and chord, for drawing on the wing.
pub struct Skin {
    b: Builder,
    /// (share of the length as in `stations`, distance along the builder's path)
    path: Vec<[f32; 2]>,
    winglet: Option<Box<dyn Fn(f32) -> Place + Send>>,
}

impl Skin {
    pub fn new(p: &WingParams) -> Skin {
        let b = Builder::new(p);
        let (list, _) = stations(p);
        let mut along = vec![0.0, b.semi];
        let mut winglet: Option<Box<dyn Fn(f32) -> Place + Send>> = None;
        if b.p.winglet > 0.0 {
            let (at, arc, straight) = b.winglet_path();
            let bends = if arc > 0.0 { vec![arc * 0.5, arc] } else { vec![] };
            along.extend(bends.into_iter().chain([arc + straight]).map(|s| b.semi + s));
            winglet = Some(Box::new(at));
        }
        let mut length = vec![0.0];
        for w in list.windows(2) {
            let d = w[1].quarter - w[0].quarter;
            length.push(length[length.len() - 1] + d.y.hypot(d.z));
        }
        let total = length[length.len() - 1];
        let path = length.iter().zip(along).map(|(l, s)| [l / total, s]).collect();
        Skin { b, path, winglet }
    }

    /// Distance along the builder's path.
    fn along(&self, share: f32) -> f32 {
        let k = self.path.partition_point(|p| p[0] < share).clamp(1, self.path.len() - 1);
        let (a, b) = (self.path[k - 1], self.path[k]);
        a[1] + (b[1] - a[1]) * ((share - a[0]) / (b[0] - a[0]).max(1e-9)).clamp(0.0, 1.0)
    }

    /// Local frame. `share` runs from the root (0) along the wing and its winglet (1), `x` along
    /// the chord; `side` is 1 on the upper surface, -1 on the lower one, 0 on the mean line.
    pub fn point(&self, left: bool, share: f32, x: f32, side: f32) -> Vec3 {
        let (s, semi, cap) = (self.along(share), self.b.semi, self.b.cap);
        // The rounded tip of `half`: thinner and a little shorter in chord toward its end.
        let round = if cap > 0.0 { ((s - semi + cap) / cap).clamp(0.0, 85f32.to_radians().sin()) } else { 0.0 };
        let thin = (1.0 - round * round).sqrt();
        let place = match &self.winglet {
            Some(at) if s > semi => at(s - semi),
            _ if round > 0.0 => self.b.place(semi - cap + cap * round),
            _ => self.b.place(s.min(semi)),
        };
        let t = (s / semi).min(1.0);
        let (a, b) = (self.b.root.surface_at(x), self.b.tip.surface_at(x));
        let (up, lo) = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
        let y = (up + lo) * 0.5 + (up - lo) * 0.5 * side * thin;
        let p = place.point(vec2(0.5 + (x - 0.5) * (1.0 - 0.07 * (1.0 - thin)), y));
        if left { vec3(p.x, p.y, -p.z) } else { p }
    }

    /// Which piece of `build` carries this point: 0 is the fixed wing, the others are controls.
    pub fn piece(&self, left: bool, share: f32, x: f32) -> usize {
        let u = self.along(share);
        // The order of `control_pieces`, without its names.
        let sides = if self.b.p.both_sides { 2 } else { 1 };
        let hit = self.b.controls.iter().position(|c| c.1 < x && c.2 < u && u < c.3);
        hit.map_or(0, |i| 1 + i * sides + usize::from(left))
    }
}

pub fn build(p: &WingParams) -> Vec<Piece> {
    let b = Builder::new(p);
    let mut out = vec![Piece { name: "wing".into(), mesh: b.main_mesh(), hinge: None }];
    for (name, (k, h, u0, u1), left) in b.control_pieces() {
        out.push(Piece { name, mesh: b.control(h, u0, u1, left), hinge: Some(b.hinge(k, h, u0, u1, left)) });
    }
    out
}

/// Hinges of the pieces `build` returns, without meshing.
pub fn hinges(p: &WingParams) -> Vec<Option<Hinge>> {
    if p.controls.is_empty() {
        return vec![None];
    }
    // Frame updates reuse the exact build layout without resampling the profiles.
    type Entry = (WingParams, Vec<Option<Hinge>>);
    thread_local! { static CACHE: RefCell<VecDeque<Entry>> = const { RefCell::new(VecDeque::new()) }; }
    CACHE.with_borrow_mut(|cache| {
        let entry = if let Some(i) = cache.iter().position(|(old, _)| old == p) {
            cache.remove(i).unwrap()
        } else {
            let b = Builder::new(p);
            let mut out = vec![None];
            out.extend(b.control_pieces().map(|(_, (k, h, u0, u1), left)| Some(b.hinge(k, h, u0, u1, left))));
            (p.clone(), out)
        };
        let out = entry.1.clone();
        cache.push_front(entry);
        cache.truncate(MAX_PARTS);
        out
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check(p: &WingParams, what: &str) {
        let pieces = build(p);
        assert_eq!(pieces.len(), hinges(p).len(), "{what}");
        for pc in &pieces {
            let o = pc.mesh.open_edge_fraction();
            assert!(o < 1e-6, "{what} {}: open {o}", pc.name);
            assert!(pc.mesh.volume() > 0.0, "{what} {}: volume {}", pc.name, pc.mesh.volume());
        }
    }

    #[test]
    fn the_skin_lies_on_the_loft() {
        let bent = WingParams { twist_deg: -4.0, dihedral_deg: 6.0, sweep_deg: 35.0, tip: Some(Profile::Naca("0009".into())), ..Default::default() };
        for p in [WingParams::default(), WingParams { winglet: 0.5, ..bent.clone() }, bent] {
            let (skin, pieces) = (Skin::new(&p), build(&p));
            let tris: Vec<Vec<[Vec3; 3]>> =
                pieces.iter().map(|p| p.mesh.tri.iter().map(|t| p.mesh.corners(t)).collect()).collect();
            let mut on_controls = 0;
            for i in 0..=24 {
                for (x, side) in [(0.0, 0.0), (0.2, 1.0), (0.5, -1.0), (0.9, 1.0), (1.0, 0.0)] {
                    for left in [false, true] {
                        let share = (i as f32 + 0.1) / 25.0;
                        let (at, k) = (skin.point(left, share, x, side), skin.piece(left, share, x));
                        on_controls += usize::from(k > 0);
                        let d = tris[k].iter().map(|t| crate::sdf::dist2(at, t[0], t[1], t[2])).fold(f32::MAX, f32::min).sqrt();
                        assert!(d < 0.004, "{p:?} share {share} x {x} side {side} left {left}: {d} off piece {k}");
                    }
                }
            }
            assert!(on_controls > 20);
        }
    }

    #[test]
    fn lofts_are_watertight() {
        let base = WingParams::default();
        check(&base, "default");
        let bent = WingParams { twist_deg: -4.0, dihedral_deg: 6.0, sweep_deg: 35.0, ..base.clone() };
        check(&bent, "bent");
        check(&WingParams { winglet: 0.4, ..bent.clone() }, "winglet");
        check(&WingParams { winglet: 0.15, winglet_cant_deg: 90.0, taper: 0.25, ..bent.clone() }, "small winglet");
        check(&WingParams { controls: vec![], ..base.clone() }, "clean");
        check(&WingParams { controls: vec![Control::new("f", 0.7, 0.0, 1.0, false)], ..base.clone() }, "full flap");
        check(&WingParams { both_sides: false, span: 2.0, ..bent.clone() }, "one side");
        check(&WingParams { both_sides: false, controls: vec![Control::new("r", 0.65, 0.0, 0.9, false)], ..base.clone() }, "fin");
        let custom = Profile::Custom(Profile::Naca("4415".into()).nodes());
        check(&WingParams { tip: Some(custom), ..base }, "custom tip");
    }

    #[test]
    fn planform_of_the_default_wing() {
        let pf = planform(&WingParams::default());
        assert!((pf.span * pf.span / pf.area - 6.0).abs() < 1e-3, "{}", pf.span * pf.span / pf.area);
        let (lo, hi) = build(&WingParams::default())[0].mesh.bounds();
        assert!((hi.z - 2.4).abs() < 0.01 && (lo.z + 2.4).abs() < 0.01, "{lo} {hi}");
    }

    #[test]
    fn invalid_wing_parameters_produce_finite_geometry() {
        let p = WingParams {
            span: f32::INFINITY, taper: f32::NAN, sweep_deg: f32::NAN,
            twist_deg: f32::NAN, dihedral_deg: f32::NAN, winglet: f32::INFINITY,
            controls: vec![Control::new("flap", f32::NAN, 0.1, 0.5, false)],
            ..Default::default()
        };
        let pf = planform(&p);
        assert!(pf.area.is_finite() && pf.quarter_mac.is_finite());
        let parts = build(&p);
        assert_eq!(parts.len(), 3);
        assert!(parts.iter().flat_map(|p| &p.mesh.pos).all(|p| p.is_finite()));
    }

    #[test]
    fn hinge_layout_matches_meshes() {
        for both_sides in [false, true] {
            let p = WingParams {
                tip: Some(Profile::Custom(Profile::Naca("4415".into()).nodes())),
                twist_deg: -15.0, both_sides,
                controls: vec![
                    Control::new("tip", 0.78, 0.5, 1.0, false),
                    Control::new("skipped", 0.72, 0.4, 0.401, false),
                    Control::new("root", 0.65, 0.0, 0.4, true),
                ],
                ..Default::default()
            };
            let expected: Vec<_> = build(&p).into_iter().map(|p| p.hinge).collect();
            assert_eq!(hinges(&p), expected);
            assert_eq!(hinges(&p), expected);
        }
    }

    /// Triangles of a mesh must not cross each other (checked on the winglet and tip).
    #[test]
    fn winglet_does_not_self_intersect() {
        for p in [
            WingParams { winglet: 0.35, controls: vec![], ..Default::default() },
            WingParams { winglet: 0.1, controls: vec![], ..Default::default() },
            WingParams { winglet: 0.3, dihedral_deg: 20.0, winglet_cant_deg: 20.0, controls: vec![], ..Default::default() },
            WingParams { winglet: 0.3, dihedral_deg: 20.0, winglet_cant_deg: 20.1, controls: vec![], ..Default::default() },
            WingParams { winglet: 0.15, twist_deg: -15.0, controls: vec![], ..Default::default() },
            WingParams { controls: vec![], ..Default::default() },
        ] {
            let b = Builder::new(&p);
            let rings = b.half();
            assert!(rings.windows(2).all(|r| r[0] != r[1]), "coincident rings: {p:?}");
            let m = &build(&p)[0].mesh;
            let far: Vec<[Vec3; 3]> = m.tri.iter().map(|t| m.corners(t)).filter(|c| c.iter().any(|v| v.z > 2.25)).collect();
            let hit = |a: Vec3, b: Vec3, t: &[Vec3; 3]| {
                let (e1, e2, d) = (t[1] - t[0], t[2] - t[0], b - a);
                let h = d.cross(e2);
                let det = e1.dot(h);
                if det.abs() < 1e-12 {
                    return false;
                }
                let s = a - t[0];
                let u = s.dot(h) / det;
                let q = s.cross(e1);
                let v = d.dot(q) / det;
                let w = e2.dot(q) / det;
                u > 1e-3 && v > 1e-3 && u + v < 1.0 - 1e-3 && w > 1e-3 && w < 1.0 - 1e-3
            };
            let mut crossings = 0;
            for (i, a) in far.iter().enumerate() {
                for (j, b) in far.iter().enumerate() {
                    if i != j && !a.iter().any(|v| b.iter().any(|w| v.distance(*w) < 1e-5)) {
                        crossings += (0..3).filter(|&k| hit(a[k], a[(k + 1) % 3], b)).count();
                    }
                }
            }
            assert_eq!(crossings, 0, "{p:?}");
        }
    }
}
