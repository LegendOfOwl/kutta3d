//! Parametric wing: one watertight loft from the left tip to the right tip,
//! with control surfaces cut out as separate pieces that stay sealed against
//! the wing at any deflection.
//!
//! Local origin: root quarter chord; x chordwise (downstream), y up, z span.
//! A one-sided wing grows toward +z.

use crate::finite_or;
use crate::mesh::{self, TriMesh};
use crate::profile::{self, Profile};
use crate::scene::{Hinge, Piece};
use crate::types::MAX_PARTS;
use glam::{Vec2, Vec3, vec2, vec3};
use k3d_aero::foil::Foil;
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
    /// Stations between root and tip, from the root outward. Without any the wing is one trapezoid.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub breaks: Vec<Break>,
}

/// A station between root and tip where the wing may change its course. Sweep and dihedral belong to
/// the panel that begins here; those of the wing itself to the first panel.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Break {
    /// Share of the semi-span, like the ends of the controls.
    pub at: f32,
    /// Chord / root chord, like `taper`.
    pub chord: f32,
    pub sweep_deg: f32,
    pub dihedral_deg: f32,
    /// Incidence relative to the root.
    pub twist_deg: f32,
    /// None blends the sections on both sides.
    pub section: Option<Profile>,
}

impl Default for Break {
    fn default() -> Self {
        Break { at: 0.5, chord: 1.0, sweep_deg: 0.0, dihedral_deg: 0.0, twist_deg: 0.0, section: None }
    }
}

pub const MAX_BREAKS: usize = 6;
/// Shortest panel, as a share of the semi-span.
pub const MIN_PANEL: f32 = 0.01;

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
            breaks: vec![],
        }
    }
}

impl WingParams {
    /// Root, breaks and tip as (share of the semi-span, chord / root chord, twist).
    fn outlines(&self) -> Vec<[f32; 3]> {
        let inner = self.breaks.iter().map(|b| [b.at, b.chord, b.twist_deg]);
        std::iter::once([0.0, 1.0, 0.0]).chain(inner).chain([[1.0, self.taper, self.twist_deg]]).collect()
    }

    /// Sweep and dihedral of panel `k`, counted from the root.
    pub fn angles(&self, k: usize) -> [f32; 2] {
        match k.checked_sub(1).and_then(|i| self.breaks.get(i)) {
            Some(b) => [b.sweep_deg, b.dihedral_deg],
            None => [self.sweep_deg, self.dihedral_deg],
        }
    }

    pub fn angles_mut(&mut self, k: usize) -> [&mut f32; 2] {
        match k.checked_sub(1) {
            Some(i) if i < self.breaks.len() => {
                let b = &mut self.breaks[i];
                [&mut b.sweep_deg, &mut b.dihedral_deg]
            }
            _ => [&mut self.sweep_deg, &mut self.dihedral_deg],
        }
    }

    /// A break in the middle of the longest panel, which leaves the shape as it is. Returns its index.
    pub fn add_break(&mut self) -> Option<usize> {
        if self.breaks.len() >= MAX_BREAKS {
            return None;
        }
        let o = self.outlines();
        let length = |k: &usize| o[k + 1][0] - o[*k][0];
        // The innermost of equally long ones.
        let k = (0..o.len() - 1).rev().max_by(|a, b| length(a).total_cmp(&length(b)))?;
        if length(&k) < 2.0 * MIN_PANEL {
            return None;
        }
        let mean = |i: usize| 0.5 * (o[k][i] + o[k + 1][i]);
        let [sweep_deg, dihedral_deg] = self.angles(k);
        self.breaks.insert(k, Break { at: mean(0), chord: mean(1), twist_deg: mean(2), sweep_deg, dihedral_deg, section: None });
        Some(k)
    }

    /// Joins the two panels at break `i`. All other stations stay where they are.
    pub fn remove_break(&mut self, i: usize) {
        if i >= self.breaks.len() {
            return;
        }
        let o = self.outlines();
        let (inner, outer) = (o[i + 1][0] - o[i][0], o[i + 2][0] - o[i + 1][0]);
        let (a, b) = (self.angles(i), self.angles(i + 1));
        self.breaks.remove(i);
        for (angle, (a, b)) in self.angles_mut(i).into_iter().zip(a.into_iter().zip(b)) {
            if a != b {
                *angle = ((a.to_radians().tan() * inner + b.to_radians().tan() * outer) / (inner + outer)).atan().to_degrees();
            }
        }
    }

    /// How far break `i` can move between its neighbours.
    pub fn room(&self, i: usize) -> std::ops::RangeInclusive<f32> {
        let o = self.outlines();
        let low = o[i][0] + MIN_PANEL;
        low..=(o[i + 2][0] - MIN_PANEL).max(low)
    }

    /// Why the breaks make no wing.
    pub fn check(&self) -> Result<(), &'static str> {
        if self.breaks.len() > MAX_BREAKS {
            return Err("wing: too many breaks");
        }
        // Rounding in a file must not make a panel of just the shortest length invalid.
        if self.outlines().windows(2).any(|w| !(w[1][0] - w[0][0] >= 0.99 * MIN_PANEL)) {
            return Err("wing: panel without length");
        }
        let good = |b: &Break| [b.sweep_deg, b.dihedral_deg, b.twist_deg].iter().all(|v| v.is_finite()) && b.chord > 0.0 && b.chord.is_finite();
        if self.breaks.iter().all(good) { Ok(()) } else { Err("wing: station without chord") }
    }

    /// The section of break `i`: its own, or the blend of those on both sides.
    pub fn section_of_break(&self, i: usize) -> Profile {
        if let Some(own) = &self.breaks[i].section {
            return own.clone();
        }
        let at = self.breaks[i].at;
        let all = anchors(self);
        let k = all.partition_point(|a| a.0 < at).clamp(1, all.len() - 1);
        let (a, b) = (&all[k - 1], &all[k]);
        if a.1 == b.1 {
            return a.1.clone();
        }
        let share = (at - a.0) / (b.0 - a.0);
        let foil = |p: &Profile| Foil::new(&profile::open_path(p).iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect::<Vec<_>>());
        let path: Vec<Vec2> = match foil(a.1).and_then(|f| f.blended(&foil(b.1)?, f64::from(share))) {
            Ok(f) => f.outline().iter().map(|p| vec2(p[0] as f32, p[1] as f32)).collect(),
            // Drawn shapes that are no wing sections.
            Err(_) => {
                let x: Vec<f32> = (0..=60).map(|i| 0.5 * (1.0 - (std::f32::consts::PI * i as f32 / 60.0).cos())).collect();
                Section::sample(a.1, &x).blend(&Section::sample(b.1, &x), share).ring(None)
            }
        };
        Profile::Custom(profile::fit(&path, 2e-4))
    }
}

/// The sections that are given, with their shares of the semi-span; between them the wing blends.
fn anchors(p: &WingParams) -> Vec<(f32, &Profile)> {
    let inner = p.breaks.iter().filter_map(|b| Some((b.at, b.section.as_ref()?)));
    std::iter::once((0.0, &p.root)).chain(inner).chain([(1.0, p.tip.as_ref().unwrap_or(&p.root))]).collect()
}

/// The sections between which the wing blends, with their places as `Station::eta`: root, breaks with a section
/// of their own, tip.
pub fn sections(p: &WingParams) -> Vec<(f32, Profile)> {
    anchors(&sane(p)).into_iter().map(|(at, s)| (at, s.clone())).collect()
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
    /// Of the straight line between the quarter points of root and tip.
    pub sweep_deg: f32,
}

pub fn planform(p: &WingParams) -> Planform {
    let p = sane(p);
    let semi = semi_span(&p);
    let l = p.taper;
    let sides = if p.both_sides { 2.0 } else { 1.0 };
    if !p.breaks.is_empty() {
        return cranked(&p, semi, sides);
    }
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
        sweep_deg: p.sweep_deg,
    }
}

/// `planform` of several panels: the place of the mean chord is the mean over the area.
fn cranked(p: &WingParams, semi: f32, sides: f32) -> Planform {
    let knots = knots(p, semi);
    let (mut area, mut square, mut at) = (0.0, 0.0, Vec3::ZERO);
    for w in knots.windows(2) {
        let (d, c0, c1) = (w[1].u - w[0].u, w[0].chord, w[1].chord);
        let own = 0.5 * d * (c0 + c1);
        area += own;
        square += d * (c0 * c0 + c0 * c1 + c1 * c1) / 3.0;
        // The mean over the area of what is linear along the panel.
        at += w[0].q.lerp(w[1].q, (c0 + 2.0 * c1) / (3.0 * (c0 + c1))) * own;
    }
    let (at, tip) = (at / area, knots[knots.len() - 1].q);
    Planform {
        area: area * p.chord * sides,
        mac: square / area * p.chord,
        span: p.span,
        quarter_mac: vec3(at.x, at.y, if p.both_sides { 0.0 } else { at.z }),
        sweep_deg: (tip.x / semi).atan().to_degrees(),
    }
}

/// A station of the bare wing. Chords are shares of the root chord.
#[derive(Clone, Copy)]
struct Knot {
    u: f32,
    q: Vec3,
    chord: f32,
    /// Radians.
    twist: f32,
    /// Tangents of sweep and dihedral of the panel from here outward.
    run: [f32; 2],
}

/// Root, breaks and tip of a wing that went through `sane`.
fn knots(p: &WingParams, semi: f32) -> Vec<Knot> {
    let mut out: Vec<Knot> = vec![];
    for (k, [at, chord, twist]) in p.outlines().into_iter().enumerate() {
        let u = if at == 1.0 { semi } else { at * semi };
        let q = out.last().map_or(Vec3::ZERO, |a| a.at(u));
        out.push(Knot { u, q, chord, twist: twist.to_radians(), run: p.angles(k).map(|a| a.to_radians().tan()) });
    }
    out
}

impl Knot {
    /// Quarter point at `u` on the panel from here.
    fn at(&self, u: f32) -> Vec3 {
        let d = u - self.u;
        vec3(self.q.x + d * self.run[0], self.q.y + d * self.run[1], u)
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
    if !p.breaks.is_empty() {
        sane_breaks(&mut p);
    }
    p
}

/// In order, apart, with the limits of the wing itself, and without those that change nothing: a break that
/// only lies on the wing leaves mesh, lattice and numbers as they were.
fn sane_breaks(p: &mut WingParams) {
    let mut raw = std::mem::take(&mut p.breaks);
    raw.truncate(MAX_BREAKS);
    let n = raw.len();
    raw.iter_mut().for_each(|b| b.at = finite_or(b.at, 0.5));
    raw.sort_by(|a, b| a.at.total_cmp(&b.at));
    let mut last = 0.0;
    for (i, b) in raw.iter_mut().enumerate() {
        b.at = b.at.clamp(last + MIN_PANEL, 1.0 - MIN_PANEL * (n - i) as f32);
        b.chord = finite_or(b.chord, 1.0).clamp(0.03, 3.0);
        b.sweep_deg = finite_or(b.sweep_deg, 0.0).clamp(-75.0, 75.0);
        b.dihedral_deg = finite_or(b.dihedral_deg, 0.0).clamp(-45.0, 45.0);
        b.twist_deg = finite_or(b.twist_deg, 0.0).clamp(-30.0, 30.0);
        last = b.at;
    }
    p.breaks = raw;
    let mut i = 0;
    while i < p.breaks.len() {
        let (o, b) = (p.outlines(), &p.breaks[i]);
        let (before, after) = (o[i], o[i + 2]);
        let t = (b.at - before[0]) / (after[0] - before[0]);
        let on = |k: usize, tolerance: f32| (o[i + 1][k] - before[k] - (after[k] - before[k]) * t).abs() < tolerance;
        let (a, c) = (p.angles(i), p.angles(i + 1));
        let straight = on(1, 2e-5) && on(2, 1e-3) && (0..2).all(|k| (a[k] - c[k]).abs() < 1e-3);
        let all = anchors(p);
        let k = all.partition_point(|a| a.0 < b.at).clamp(1, all.len() - 1);
        let plain = b.section.as_ref().is_none_or(|s| all[k - 1].1 == s && all[k + 1].1 == s);
        if straight && plain {
            p.breaks.remove(i);
        } else {
            i += 1;
        }
    }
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
    /// The given sections and where they are.
    sections: Vec<(f32, Section)>,
    knots: Vec<Knot>,
    semi: f32,
    /// Controls that survive clamping: (index, hinge, u0, u1) with u in world span units. One whose
    /// hinge line bends at a break is several pieces with the same index.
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
        let sections: Vec<_> = anchors(&p).into_iter().map(|(at, s)| (at * semi, Section::sample(s, &x))).collect();
        let knots = knots(&p, semi);
        let last = semi - knots[knots.len() - 2].u;
        let half = sections[sections.len() - 1].1.max_abs().0;
        let cap = if p.winglet > 0.0 { 0.0 } else { (half * p.chord * p.taper).min(0.3 * semi).min(0.5 * last) };
        // Controls stop short of the tip so the tip itself stays whole.
        let limit = semi - cap - 0.005 * semi;
        let mut b = Builder { p, sections, knots, semi, controls: vec![], cap };
        b.controls = b
            .p
            .controls
            .iter()
            .enumerate()
            .filter_map(|(k, c)| {
                let u0 = finite_or(c.s0, 0.0).clamp(0.0, 1.0) * semi;
                let u1 = (finite_or(c.s1, 0.0).clamp(0.0, 1.0) * semi).min(limit);
                (u1 - u0 > 0.02 * semi).then_some((k, hinges[k], u0, u1))
            })
            .flat_map(|(k, h, u0, u1)| b.straight(h, u0, u1).into_iter().map(move |[u0, u1]| (k, h, u0, u1)))
            .collect();
        b
    }

    fn tip(&self) -> &Section {
        &self.sections[self.sections.len() - 1].1
    }

    /// The given sections around u, and the share of the outer one.
    fn around(&self, u: f32) -> (&Section, &Section, f32) {
        let s = &self.sections;
        let k = s.partition_point(|s| s.0 < u).clamp(1, s.len() - 1);
        (&s[k - 1].1, &s[k].1, ((u - s[k - 1].0) / (s[k].0 - s[k - 1].0)).clamp(0.0, 1.0))
    }

    fn section(&self, u: f32) -> Section {
        let (a, b, t) = self.around(u);
        a.blend(b, t)
    }

    /// Middle of the hinge at u.
    fn hinge_point(&self, h: f32, u: f32) -> Vec3 {
        let (yu, yl) = self.section(u).surface_at(h);
        self.place(u).point(vec2(h, (yu + yl) * 0.5))
    }

    /// A stiff surface turns about a straight line: parted where the hinge line bends by more than half a degree.
    fn straight(&self, h: f32, u0: f32, u1: f32) -> Vec<[f32; 2]> {
        let shortest = 0.02 * self.semi;
        let inner = self.knots.iter().map(|k| k.u).filter(|u| *u - u0 > shortest && u1 - *u > shortest);
        let stops: Vec<f32> = std::iter::once(u0).chain(inner).chain([u1]).collect();
        let along = |a: f32, b: f32| (self.hinge_point(h, b) - self.hinge_point(h, a)).normalize_or(Vec3::Z);
        let mut out = vec![[u0, u1]];
        for w in stops.windows(3) {
            let last = out.len() - 1;
            if w[1] - out[last][0] > shortest && along(w[0], w[1]).cross(along(w[1], w[2])).length() > 0.0087 {
                out[last][1] = w[1];
                out.push([w[1], u1]);
            }
        }
        out
    }

    /// Put the breaks between the ends of a list of stations, in place of those close by.
    fn with_breaks(&self, mut list: Vec<f32>) -> Vec<f32> {
        let (a, b) = (list[0], list[list.len() - 1]);
        let near = 0.01 * (b - a);
        for u in self.knots.iter().map(|k| k.u).filter(|u| a < *u && *u < b) {
            list.retain(|v| *v == a || *v == b || (*v - u).abs() > near);
            list.push(u);
        }
        list.sort_by(f32::total_cmp);
        list.dedup_by(|x, y| (*x - *y).abs() < 1e-4 * (b - a));
        list
    }

    /// Placement of the straight wing at span station u (0..semi).
    fn place(&self, u: f32) -> Place {
        let k = self.knots.partition_point(|k| k.u < u).clamp(1, self.knots.len() - 1);
        let (a, b) = (&self.knots[k - 1], &self.knots[k]);
        let e = (u - a.u) / (b.u - a.u);
        Place { q: a.at(u), chord: self.p.chord * (a.chord + (b.chord - a.chord) * e), twist: a.twist + (b.twist - a.twist) * e, roll: 0.0 }
    }

    fn ring(&self, pl: Place, s: &Section, cut: Option<f32>) -> Vec<Vec3> {
        s.ring(cut).iter().map(|v| pl.point(*v)).collect()
    }

    /// Rings of the right half, root to tip.
    fn half(&self) -> Vec<Vec<Vec3>> {
        let end = self.semi - self.cap;
        let mut brk = self.with_breaks((0..=10).map(|i| end * i as f32 / 10.0).collect());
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
                rings.push(self.ring(self.place(u), &shrink(self.tip(), a.cos()), None));
            }
        }
        rings
    }

    /// The path of the winglet from the wing tip, and its length.
    fn winglet_path(&self) -> (impl Fn(f32) -> Place + use<>, f32, f32) {
        let p = &self.p;
        let base = self.place(self.semi);
        let h = p.winglet;
        let [last_sweep, last_dihedral] = p.angles(p.breaks.len());
        let (a0, a1) = (last_dihedral.to_radians(), p.winglet_cant_deg.to_radians());
        let turn = a1 - a0;
        let off = self.tip().max_abs().1;
        // Twist moves the trailing edge away from the bend centerline, increasing the radius needed.
        let depth = off + 0.75 * base.twist.sin().abs();
        let radius = (0.45 * h / turn.abs().max(0.05)).max(2.5 * depth * base.chord);
        let arc = radius * turn.abs();
        let arc = if arc < 1e-4 { 0.0 } else { arc };
        let straight = (h - arc).max(0.35 * h);
        let total = arc + straight;
        let sweep = last_sweep.max(35.0).to_radians().tan();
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
        let sweep = p.angles(p.breaks.len())[0].max(35.0).to_radians().tan();
        let half = self.tip().max_abs().0;
        if arc > 0.0 {
            for k in 1..=8 {
                rings.push(self.ring(at(arc * k as f32 / 8.0), self.tip(), None));
            }
        }
        for k in 1..=3 {
            rings.push(self.ring(at(arc + straight * k as f32 / 3.0), self.tip(), None));
        }
        let end = at(total);
        let r = half * end.chord;
        let dir = vec3(sweep, a1.sin(), a1.cos());
        for k in 1..=4 {
            let a = (85.0 * k as f32 / 4.0f32).to_radians();
            let pl = Place { q: end.q + dir * (r * a.sin()), ..end };
            rings.push(self.ring(pl, &shrink(self.tip(), a.cos()), None));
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
        let n = self.tip().x.len() - 1;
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
        let list = self.with_breaks((0..=6).map(|k| u0 + gap + (u1 - u0 - 2.0 * gap) * k as f32 / 6.0).collect());
        let mut rings: Vec<Vec<Vec3>> = list
            .into_iter()
            .map(|u| {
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
            let p = self.hinge_point(h, u);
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
        self.controls.iter().enumerate().flat_map(move |(i, &c)| {
            let name = &self.p.controls[c.0].name;
            // Beyond a break the same surface goes on as "flap R 2".
            let part = self.controls[..i].iter().filter(|o| o.0 == c.0).count();
            let number = if part > 0 { format!(" {}", part + 1) } else { String::new() };
            let sides: &[bool] = if self.p.both_sides { &[false, true] } else { &[false] };
            sides.iter().map(move |&left| {
                let side = if !self.p.both_sides { "" } else if left { " L" } else { " R" };
                (format!("{name}{side}{number}"), c, left)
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

/// The right half of a wing from root to tip, with the winglet.
pub struct Stations {
    pub list: Vec<Station>,
    /// How many of them are the wing itself: root, breaks and tip.
    pub wing: usize,
    /// (share of the semi-span, share of the way from the root to the end of the winglet) of these.
    way: Vec<[f32; 2]>,
}

impl Stations {
    /// Where a share of the semi-span, as the ends of the controls are given, lies on the way to the end.
    pub fn share(&self, of_span: f32) -> f32 {
        let k = self.way.partition_point(|w| w[0] < of_span).clamp(1, self.way.len() - 1);
        let (a, b) = (self.way[k - 1], self.way[k]);
        a[1] + (b[1] - a[1]) * ((of_span - a[0]) / (b[0] - a[0]))
    }
}

/// Breaks that lie on the wing without changing it are left out.
pub fn stations(p: &WingParams) -> Stations {
    let b = Builder::new(p);
    let station = |pl: Place, eta| Station { quarter: pl.q, chord: pl.chord, twist_deg: pl.twist.to_degrees(), eta };
    let shares: Vec<f32> = b.p.outlines().iter().map(|o| o[0]).collect();
    let mut list: Vec<Station> = b.knots.iter().zip(&shares).map(|(k, s)| station(b.place(k.u), *s)).collect();
    let wing = list.len();
    let mut length = 0.0;
    if b.p.winglet > 0.0 {
        let (at, arc, straight) = b.winglet_path();
        length = arc + straight;
        let bends = if arc > 0.0 { vec![arc * 0.5, arc] } else { vec![] };
        list.extend(bends.into_iter().chain([length]).map(|s| station(at(s), 1.0)));
    }
    let mut way = vec![0.0];
    for w in b.knots.windows(2) {
        way.push(way[way.len() - 1] + (w[1].u - w[0].u) * vec2(1.0, w[0].run[1]).length());
    }
    let total = way[wing - 1] + length;
    Stations { list, wing, way: shares.into_iter().zip(way).map(|(s, w)| [s, w / total]).collect() }
}

/// The section lines at shares of the semi-span of the right half, local frame, from the trailing edge over the nose
/// back to it.
pub fn outlines_at(p: &WingParams, shares: &[f32]) -> Vec<Vec<Vec3>> {
    let b = Builder::new(p);
    let line = |share: &f32| {
        let u = share.clamp(0.0, 1.0) * b.semi;
        b.ring(b.place(u), &b.section(u), None)
    };
    shares.iter().map(line).collect()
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
        let list = stations(p).list;
        let mut along: Vec<f32> = b.knots.iter().map(|k| k.u).collect();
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
        let (inner, outer, t) = self.b.around(s.min(semi));
        let (a, b) = (inner.surface_at(x), outer.surface_at(x));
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
        for p in [WingParams::default(), WingParams { winglet: 0.5, ..bent.clone() }, bent, cranked_wing(), WingParams { winglet: 0.4, ..cranked_wing() }] {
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

    /// Three panels: gull-like, with a long middle one and a section of its own at the first break.
    fn cranked_wing() -> WingParams {
        WingParams {
            twist_deg: -3.0,
            tip: Some(Profile::Naca("0010".into())),
            breaks: vec![
                Break { at: 0.35, chord: 0.8, sweep_deg: 25.0, dihedral_deg: 2.0, twist_deg: -1.0, section: Some(Profile::Naca("4412".into())) },
                Break { at: 0.7, chord: 0.7, sweep_deg: 35.0, dihedral_deg: 12.0, twist_deg: -1.5, section: None },
            ],
            dihedral_deg: 8.0,
            ..Default::default()
        }
    }

    /// Numbers from 0 to 1, always the same ones.
    fn dice(mut state: u64) -> impl FnMut() -> f32 {
        move || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (state >> 40) as f32 / (1u64 << 24) as f32
        }
    }

    fn random_wing(next: &mut impl FnMut() -> f32) -> WingParams {
        let mut within = |a: f32, b: f32| a + (b - a) * next();
        let n = within(1.0, MAX_BREAKS as f32 + 0.99) as usize;
        // Shares that leave every panel its least length.
        let cuts: Vec<f32> = (0..=n).map(|_| within(0.0, 1.0)).collect();
        let (free, total) = (1.0 - MIN_PANEL * (n + 1) as f32, cuts.iter().sum::<f32>().max(1e-3));
        let mut at = 0.0;
        let codes = ["2412", "0008", "4415", "23012", "6409"];
        let breaks = cuts[..n]
            .iter()
            .map(|c| {
                at += MIN_PANEL + free * c / total;
                Break {
                    at, chord: within(0.2, 1.4), sweep_deg: within(-30.0, 60.0), dihedral_deg: within(-45.0, 45.0), twist_deg: within(-12.0, 12.0),
                    section: (within(0.0, 1.0) < 0.5).then(|| Profile::Naca(codes[within(0.0, 4.99) as usize].into())),
                }
            })
            .collect();
        let s = within(0.0, 0.6);
        WingParams {
            span: within(1.0, 12.0), taper: within(0.1, 1.2), sweep_deg: within(-30.0, 60.0), dihedral_deg: within(-45.0, 45.0), twist_deg: within(-12.0, 12.0),
            winglet: if within(0.0, 1.0) < 0.4 { within(0.05, 0.6) } else { 0.0 },
            winglet_cant_deg: within(30.0, 95.0),
            both_sides: within(0.0, 1.0) < 0.7,
            controls: vec![Control::new("flap", within(0.5, 0.9), s, within(s, 1.0), false), Control::new("aileron", 0.75, 0.7, 0.95, true)],
            breaks,
            ..Default::default()
        }
    }

    #[test]
    fn random_breaks_give_watertight_wings() {
        let mut next = dice(7);
        let mut parted = 0;
        for i in 0..300 {
            let p = random_wing(&mut next);
            assert_eq!(p.check(), Ok(()), "{p:?}");
            check(&p, &format!("{i}: {p:?}"));
            parted += usize::from(build(&p).len() > 1 + p.controls.len() * if p.both_sides { 2 } else { 1 });
        }
        println!("{parted} of 300 have a control surface in several pieces");
        assert!(parted > 50);
    }

    #[test]
    fn a_new_break_changes_nothing() {
        let bent = WingParams { twist_deg: -4.0, dihedral_deg: 6.0, winglet: 0.4, tip: Some(Profile::Naca("0009".into())), ..Default::default() };
        for start in [WingParams::default(), bent, cranked_wing()] {
            let mut p = start.clone();
            while p.breaks.len() < MAX_BREAKS {
                let i = p.add_break().unwrap();
                assert!(p.breaks[i].section.is_none() && p.check().is_ok());
                let (a, b) = (build(&start), build(&p));
                assert_eq!(a.len(), b.len());
                for (x, y) in a.iter().zip(&b) {
                    assert_eq!(x.mesh.tri, y.mesh.tri);
                    let off = x.mesh.pos.iter().zip(&y.mesh.pos).map(|(p, q)| p.distance(*q)).fold(0.0, f32::max);
                    assert!(off < 2e-6, "{off}");
                }
                assert_eq!(stations(&p).list.len(), stations(&start).list.len());
            }
            assert_eq!(p.add_break(), None);
            // And back again.
            while p.breaks.len() > start.breaks.len() {
                let i = (0..p.breaks.len()).find(|i| !start.breaks.iter().any(|b| b.at == p.breaks[*i].at)).unwrap();
                p.remove_break(i);
            }
            assert_eq!(p, start);
        }
    }

    #[test]
    fn removing_a_break_leaves_the_other_stations() {
        let p = cranked_wing();
        let mut q = p.clone();
        q.remove_break(0);
        let (a, b) = (stations(&p).list, stations(&q).list);
        assert!(a[2].quarter.distance(b[1].quarter) < 1e-5 && a[3].quarter.distance(b[2].quarter) < 1e-5, "{a:?} {b:?}");
    }

    #[test]
    fn breaks_that_make_no_wing_are_refused() {
        let ok = cranked_wing();
        assert_eq!(ok.check(), Ok(()));
        let with = |f: &dyn Fn(&mut WingParams)| {
            let mut p = ok.clone();
            f(&mut p);
            // Whatever they are, the geometry stays finite and closed.
            check(&p, "refused");
            assert!(planform(&p).area.is_finite());
            p.check().unwrap_err()
        };
        assert_eq!(with(&|p| p.breaks[1].at = p.breaks[0].at), "wing: panel without length");
        assert_eq!(with(&|p| p.breaks[1].at = 1.0), "wing: panel without length");
        assert_eq!(with(&|p| p.breaks[0].at = 0.0), "wing: panel without length");
        assert_eq!(with(&|p| p.breaks.swap(0, 1)), "wing: panel without length");
        assert_eq!(with(&|p| p.breaks[0].at = f32::NAN), "wing: panel without length");
        assert_eq!(with(&|p| p.breaks[0].chord = 0.0), "wing: station without chord");
        assert_eq!(with(&|p| p.breaks = vec![Break::default(); 7]), "wing: too many breaks");
    }

    #[test]
    fn planform_of_a_cranked_wing() {
        let p = WingParams { chord: 1.2, span: 5.0, ..cranked_wing() };
        let (pf, k) = (planform(&p), knots(&p, 2.5));
        // Strip by strip.
        let n = 20000;
        let (mut area, mut square, mut x, mut y) = (0.0f64, 0.0, 0.0, 0.0);
        for i in 0..n {
            let u = 2.5 * (i as f32 + 0.5) / n as f32;
            let j = k.partition_point(|k| k.u < u) - 1;
            let c = f64::from(1.2 * (k[j].chord + (k[j + 1].chord - k[j].chord) * (u - k[j].u) / (k[j + 1].u - k[j].u)));
            let q = k[j].at(u);
            (area, square, x, y) = (area + c, square + c * c, x + c * f64::from(q.x), y + c * f64::from(q.y));
        }
        let close = |a: f32, b: f64| assert!((f64::from(a) / b - 1.0).abs() < 1e-4, "{a} {b}");
        close(pf.area, area * 5.0 / f64::from(n));
        close(pf.mac, square / area);
        close(pf.quarter_mac.x, x / area);
        close(pf.quarter_mac.y, y / area);
        // Breaks that only just count give the numbers of the trapezoid.
        let plain = planform(&WingParams::default());
        let mut q = WingParams::default();
        q.add_break();
        q.breaks[0].chord += 1e-4;
        let split = planform(&q);
        assert!((plain.area - split.area).abs() < 1e-3 && (plain.mac - split.mac).abs() < 1e-3 && plain.quarter_mac.distance(split.quarter_mac) < 1e-3);
    }

    /// A flap over a bend of its hinge line is parted there; over one of the chord alone it stays whole.
    #[test]
    fn controls_across_a_break() {
        let flap = |hinge| vec![Control::new("flap", hinge, 0.1, 0.9, false)];
        let bent = WingParams { controls: flap(0.7), breaks: vec![Break { at: 0.5, chord: 0.8, sweep_deg: 10.0, dihedral_deg: 10.0, ..Default::default() }], ..Default::default() };
        let names: Vec<String> = build(&bent).into_iter().map(|p| p.name).collect();
        assert_eq!(names, ["wing", "flap R", "flap L", "flap R 2", "flap L 2"]);
        let h: Vec<Hinge> = hinges(&bent).into_iter().flatten().collect();
        assert!(h.iter().all(|h| h.control == 0));
        assert!((h[2].axis.y.atan2(h[2].axis.z).to_degrees() - 10.0).abs() < 0.5 && h[0].axis.y.abs() < 0.01, "{h:?}");
        // Straight trailing edge and hinge, bent leading edge: the hinge line at 0.7 stays straight if the quarter line gives way.
        let (c, run) = (0.7f32, 2.4 * 0.5);
        let back = |c0: f32, c1: f32| ((0.45 * (c0 - c1)) / run).atan().to_degrees();
        let one = WingParams {
            controls: flap(0.7), taper: 0.6, sweep_deg: back(1.0, c),
            breaks: vec![Break { at: 0.5, chord: c, sweep_deg: back(c, 0.6), ..Default::default() }],
            ..Default::default()
        };
        assert_eq!(build(&one).len(), 3);
        check(&one, "one flap");
        // The way along the wing is longer where it is steeper.
        let s = stations(&bent);
        assert!(s.share(0.0) == 0.0 && (s.share(1.0) - 1.0).abs() < 1e-6 && s.share(0.5) < 0.5 && s.wing == 3);
    }

    #[test]
    fn a_blended_section_lies_between_its_neighbours() {
        let p = cranked_wing();
        assert_eq!(p.section_of_break(0), Profile::Naca("4412".into()));
        let thickness = |s: &Profile| {
            let o = s.outline();
            o.iter().map(|p| p.y).fold(0.0, f32::max) - o.iter().map(|p| p.y).fold(0.0, f32::min)
        };
        let blend = p.section_of_break(1);
        assert!(matches!(&blend, Profile::Custom(n) if n.len() < 40), "{}", blend.label());
        let all = [0, 1].map(|i| thickness(&p.section_of_break(i)));
        assert!(all[1] < all[0] && all[1] > thickness(&Profile::Naca("0010".into())), "{all:?}");
        // Written down as a section of its own it changes nothing.
        let mut q = p.clone();
        q.breaks[1].section = Some(blend);
        let off = build(&p)[0].mesh.pos.iter().zip(&build(&q)[0].mesh.pos).map(|(a, b)| a.distance(*b)).fold(0.0, f32::max);
        assert!(off < 2e-3, "{off}");
    }

    #[test]
    fn old_files_have_no_breaks_and_plain_wings_write_none() {
        let json = serde_json::to_string(&WingParams::default()).unwrap();
        assert!(!json.contains("breaks") && serde_json::from_str::<WingParams>(&json).unwrap() == WingParams::default());
        let json = serde_json::to_string(&cranked_wing()).unwrap();
        assert_eq!(serde_json::from_str::<WingParams>(&json).unwrap(), cranked_wing());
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

    fn crossings(m: &TriMesh, chosen: impl Fn(Vec3) -> bool) -> usize {
    let far: Vec<[Vec3; 3]> = m.tri.iter().map(|t| m.corners(t)).filter(|c| c.iter().any(|v| chosen(*v))).collect();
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
        crossings
    }

    #[test]
    fn strong_changes_of_dihedral_do_not_fold_the_skin() {
        let break_at = |at, dihedral_deg| Break { at, chord: 1.0, dihedral_deg, sweep_deg: 0.0, twist_deg: -4.0, section: None };
        let mut next = dice(3);
        let mut wings = vec![
            WingParams { dihedral_deg: 45.0, taper: 1.0, breaks: vec![break_at(0.5, -45.0)], controls: vec![], ..Default::default() },
            WingParams { dihedral_deg: -45.0, taper: 0.4, breaks: vec![break_at(0.3, 45.0), break_at(0.32, -30.0)], winglet: 0.3, controls: vec![], ..Default::default() },
        ];
        wings.extend((0..6).map(|_| WingParams { controls: vec![], both_sides: true, winglet: 0.0, ..random_wing(&mut next) }));
        for p in wings {
            assert_eq!(crossings(&build(&p)[0].mesh, |v| v.z > -0.05), 0, "{p:?}");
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
            let crossings = crossings(m, |v| v.z > 2.25);
            assert_eq!(crossings, 0, "{p:?}");
        }
    }
}
