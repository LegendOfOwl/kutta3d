//! 2D sections. A section is a closed loop of nodes, each with a symmetric
//! Bezier tangent (zero = sharp corner), in chord units: x runs 0..1 from the
//! leading to the trailing edge, y is up. NACA codes stay symbolic until the
//! user edits them, so a scene file keeps saying "2412".

use glam::{DVec2, Vec2, vec2};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Node {
    pub p: Vec2,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub h: Vec2,
}

fn is_zero(v: &Vec2) -> bool {
    *v == Vec2::ZERO
}

impl Node {
    pub fn corner(x: f32, y: f32) -> Self {
        Node { p: vec2(x, y), h: Vec2::ZERO }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Profile {
    Naca(String),
    Custom(Vec<Node>),
}

impl Default for Profile {
    fn default() -> Self {
        Profile::Naca("2412".into())
    }
}

impl Profile {
    pub fn label(&self) -> String {
        match self {
            Profile::Naca(c) => format!("NACA {c}"),
            Profile::Custom(n) => format!("∿ {}", n.len()),
        }
    }

    /// The closed outline as a polyline. Airfoils start at the trailing edge and
    /// run over the upper surface to the nose and back along the lower one.
    pub fn outline(&self) -> Vec<Vec2> {
        match self {
            Profile::Naca(code) => naca(code, 64).unwrap_or_else(|| naca("0012", 64).unwrap()),
            Profile::Custom(nodes) => {
                let mut o = orient(flatten(nodes));
                // Start at the rear-most point so lofts line up section to section.
                if let Some(k) = (0..o.len()).max_by(|&a, &b| o[a].x.total_cmp(&o[b].x)) {
                    o.rotate_left(k);
                }
                o
            }
        }
    }

    /// Editable nodes. A NACA section is fitted with a small set of smooth nodes.
    pub fn nodes(&self) -> Vec<Node> {
        match self {
            Profile::Custom(n) => n.clone(),
            Profile::Naca(code) => {
                // Cosine-spaced stations are dense at the nose, where it matters.
                let pts = naca(code, 9).unwrap_or_else(|| naca("0012", 9).unwrap());
                let mut nodes: Vec<Node> = pts.iter().map(|&p| Node { p, h: Vec2::ZERO }).collect();
                auto_smooth(&mut nodes, 50.0);
                nodes
            }
        }
    }
}

/// What is wrong with a NACA code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NacaProblem {
    /// Not four or five digits.
    Digits,
    /// Per cent of the chord; 1 to 60 can be drawn.
    Thickness(u32),
    /// Camber, but the place of its maximum is 0.
    CamberPlace,
    /// The second and third digit of a five-digit code name no known mean line.
    MeanLine,
}

/// None for a code that `naca` draws.
pub fn naca_problem(code: &str) -> Option<NacaProblem> {
    let code = code.trim();
    let digits = code.chars().filter(char::is_ascii_digit).count();
    if digits != code.chars().count() || !(4..=5).contains(&digits) {
        return Some(NacaProblem::Digits);
    }
    if naca(code, 8).is_some() {
        return None;
    }
    let thickness = code[digits - 2..].parse().unwrap_or(0);
    Some(match digits {
        _ if !(1..=60).contains(&thickness) => NacaProblem::Thickness(thickness),
        4 => NacaProblem::CamberPlace,
        _ => NacaProblem::MeanLine,
    })
}

/// Outline of a NACA 4- or 5-digit section with `n` panels per side, or None if
/// the code is not a valid one.
pub fn naca(code: &str, n: usize) -> Option<Vec<Vec2>> {
    let code = code.trim();
    let d: Vec<u32> = code.chars().map(|c| c.to_digit(10)).collect::<Option<_>>()?;
    let t = match d.len() {
        4 | 5 => (d[d.len() - 2] * 10 + d[d.len() - 1]) as f32 / 100.0,
        _ => return None,
    };
    if !(0.01..=0.6).contains(&t) {
        return None;
    }
    let camber: Box<dyn Fn(f32) -> (f32, f32)> = if d.len() == 4 {
        let (m, p) = (d[0] as f32 / 100.0, d[1] as f32 / 10.0);
        if m > 0.0 && p == 0.0 {
            return None;
        }
        Box::new(move |x| {
            if m == 0.0 {
                (0.0, 0.0)
            } else if x < p {
                (m / (p * p) * (2.0 * p * x - x * x), 2.0 * m / (p * p) * (p - x))
            } else {
                let q = (1.0 - p) * (1.0 - p);
                (m / q * (1.0 - 2.0 * p + 2.0 * p * x - x * x), 2.0 * m / q * (p - x))
            }
        })
    } else {
        // Standard (non-reflexed) camber lines, tabulated at design CL = 0.3.
        let (m, k1) = match d[1] * 10 + d[2] {
            10 => (0.0580, 361.4),
            20 => (0.1260, 51.64),
            30 => (0.2025, 15.957),
            40 => (0.2900, 6.643),
            50 => (0.3910, 3.230),
            _ => return None,
        };
        let k1 = k1 * d[0] as f32 / 2.0;
        Box::new(move |x| {
            if x < m {
                let y = k1 / 6.0 * (x * x * x - 3.0 * m * x * x + m * m * (3.0 - m) * x);
                (y, k1 / 6.0 * (3.0 * x * x - 6.0 * m * x + m * m * (3.0 - m)))
            } else {
                (k1 * m * m * m / 6.0 * (1.0 - x), -k1 * m * m * m / 6.0)
            }
        })
    };
    let side = |x: f32, s: f32| {
        // The last coefficient is the closed-trailing-edge variant (-0.1036).
        let yt = 5.0 * t * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x * x + 0.2843 * x.powi(3) - 0.1036 * x.powi(4));
        let (yc, dy) = camber(x);
        let th = dy.atan();
        vec2(x - s * yt * th.sin(), yc + s * yt * th.cos())
    };
    let st = |i: usize| 0.5 * (1.0 + (std::f32::consts::PI * i as f32 / n as f32).cos());
    let mut out: Vec<Vec2> = (0..=n).map(|i| side(st(i), 1.0)).collect();
    out.extend((1..n).map(|i| side(st(n - i), -1.0)));
    Some(out)
}

pub fn cubic(p0: Vec2, c1: Vec2, c2: Vec2, p3: Vec2, t: f32) -> Vec2 {
    let u = 1.0 - t;
    p0 * (u * u * u) + c1 * (3.0 * u * u * t) + c2 * (3.0 * u * t * t) + p3 * (t * t * t)
}

/// Point at parameter `t` on the edge leaving node `i`.
pub fn edge_at(nodes: &[Node], i: usize, t: f32) -> Vec2 {
    let (a, b) = (nodes[i], nodes[(i + 1) % nodes.len()]);
    cubic(a.p, a.p + a.h, b.p - b.h, b.p, t)
}

/// Flatten the closed node loop; straight edges contribute a single segment.
pub fn flatten(nodes: &[Node]) -> Vec<Vec2> {
    let mut out = Vec::new();
    for i in 0..nodes.len() {
        let (a, b) = (nodes[i], nodes[(i + 1) % nodes.len()]);
        out.push(a.p);
        if a.h != Vec2::ZERO || b.h != Vec2::ZERO {
            let steps = 12;
            out.extend((1..steps).map(|k| edge_at(nodes, i, k as f32 / steps as f32)));
        }
    }
    out.dedup_by(|a, b| a.distance(*b) < 1e-6);
    out
}

pub fn area(p: &[Vec2]) -> f32 {
    (0..p.len()).map(|i| p[i].perp_dot(p[(i + 1) % p.len()])).sum::<f32>() * 0.5
}

/// Force counter-clockwise winding (upper surface first, from the tail).
pub fn orient(mut p: Vec<Vec2>) -> Vec<Vec2> {
    if area(&p) < 0.0 {
        p.reverse();
    }
    p
}

/// Catmull-Rom tangents, leaving corners sharper than `corner_deg` alone.
pub fn auto_smooth(nodes: &mut [Node], corner_deg: f32) {
    let n = nodes.len();
    let p: Vec<Vec2> = nodes.iter().map(|n| n.p).collect();
    for i in 0..n {
        let (a, b, c) = (p[(i + n - 1) % n], p[i], p[(i + 1) % n]);
        let (e0, e1) = (b - a, c - b);
        let turn = e0.angle_to(e1).abs().to_degrees();
        nodes[i].h = if turn > 180.0 - corner_deg {
            Vec2::ZERO
        } else {
            // Scale by the shorter neighbour so handles never overshoot a node.
            (c - a).normalize_or_zero() * e0.length().min(e1.length()) / 3.0
        };
    }
}

/// The outline as an open path from the trailing edge over the top and the nose back to the
/// trailing edge. A blunt trailing edge lies between its ends; at a sharp one the ends meet.
pub fn open_path(profile: &Profile) -> Vec<Vec2> {
    let mut p = profile.outline();
    let n = p.len();
    let (left, right) = p.iter().fold((f32::MAX, f32::MIN), |(a, b), q| (a.min(q.x), b.max(q.x)));
    let size = right - left;
    // The outline runs forward on the upper side, so it climbs along a blunt edge.
    let climbs = |i: usize| {
        let (a, b) = (p[i], p[(i + 1) % n]);
        let blunt = a.x.min(b.x) > right - 0.05 * size && b.y - a.y > 1.5 * (b.x - a.x).abs();
        (blunt && b.y - a.y > 2e-4 * size).then_some(b.y - a.y)
    };
    let edge = (0..n).filter_map(|i| Some((i, climbs(i)?))).max_by(|a, b| a.1.total_cmp(&b.1));
    match edge {
        Some((i, _)) => p.rotate_left((i + 1) % n),
        None => p.extend(p.first().copied()),
    }
    p
}

/// Smooth nodes along an open path (see `open_path`), as few as keep it within `tolerance` but at
/// most `MAX_FITTED`. Real corners of the path stay corners.
pub fn fit(path: &[Vec2], tolerance: f32) -> Vec<Node> {
    let n = path.len();
    if n < 3 {
        return path.iter().map(|p| Node { p: *p, h: Vec2::ZERO }).collect();
    }
    let turn = |i: usize| if i == 0 || i + 1 >= n { 0.0 } else { (path[i] - path[i - 1]).angle_to(path[i + 1] - path[i]).abs() };
    let is_corner = |i: usize| turn(i) > 0.05 + 4.0 * turn(i - 1).max(turn(i + 1));
    let mut ends = vec![0];
    ends.extend((2..n.saturating_sub(2)).filter(|&i| is_corner(i)));
    ends.push(n - 1);
    let mut nodes: Vec<Node> = vec![];
    for w in ends.windows(2) {
        let mut piece = Piece::new(&path[w[0]..=w[1]]);
        let mut edges = 1;
        while piece.error > f64::from(tolerance) && nodes.len() + edges < MAX_FITTED {
            // Even counts put a node on the nose of a symmetric section.
            edges = if edges < 4 { edges + 1 } else { edges + 2 };
            piece.place(edges);
        }
        nodes.extend(piece.nodes().take(piece.at.len() - 1));
    }
    if path[0].distance(path[n - 1]) > 1e-5 {
        nodes.push(Node { p: path[n - 1], h: Vec2::ZERO });
    }
    nodes
}

pub const MAX_FITTED: usize = 60;

/// A smooth stretch between two corners.
struct Piece {
    path: Vec<DVec2>,
    /// Length along the path, and how many nodes it wants up to there, in no unit.
    s: Vec<f64>,
    want: Vec<f64>,
    /// Points of the path that are nodes, and their handles.
    at: Vec<usize>,
    h: Vec<DVec2>,
    /// Largest distance from the path.
    error: f64,
}

impl Piece {
    fn new(path: &[Vec2]) -> Self {
        let path: Vec<DVec2> = path.iter().map(|p| p.as_dvec2()).collect();
        let n = path.len();
        let mut s = vec![0.0];
        for w in path.windows(2) {
            s.push(s[s.len() - 1] + w[0].distance(w[1]));
        }
        // Shorter edges where the outline is curved.
        let mut gap: Vec<f64> = (0..n)
            .map(|i| {
                let k = i.clamp(1, (n - 2).max(1));
                if n < 3 {
                    return 1.0;
                }
                let turn = (path[k] - path[k - 1]).angle_to(path[k + 1] - path[k]).abs();
                1.0 / (1.0 + 0.5 * (turn / (0.5 * (s[k + 1] - s[k - 1])).max(1e-9)).sqrt())
            })
            .collect();
        // A handle is as long on both sides, so neighbouring edges must not differ much.
        for i in 1..n {
            gap[i] = gap[i].min(gap[i - 1] + 3.0 * (s[i] - s[i - 1]));
        }
        for i in (0..n - 1).rev() {
            gap[i] = gap[i].min(gap[i + 1] + 3.0 * (s[i + 1] - s[i]));
        }
        let mut want = vec![0.0];
        for i in 1..n {
            want.push(want[i - 1] + (s[i] - s[i - 1]) * 0.5 * (1.0 / gap[i] + 1.0 / gap[i - 1]));
        }
        let mut piece = Piece { path, s, want, at: vec![], h: vec![], error: 0.0 };
        piece.place(1);
        piece
    }

    fn nodes(&self) -> impl Iterator<Item = Node> + '_ {
        self.at.iter().zip(&self.h).map(|(i, h)| Node { p: self.path[*i].as_vec2(), h: h.as_vec2() })
    }

    fn place(&mut self, edges: usize) {
        let last = self.path.len() - 1;
        let target = |k: usize| self.want[last] * k as f64 / edges as f64;
        let nearest = |v: f64| {
            let i = self.want.partition_point(|w| *w < v).clamp(1, last);
            if v - self.want[i - 1] < self.want[i] - v { i - 1 } else { i }
        };
        self.at = (0..=edges).map(|k| nearest(target(k))).collect();
        (self.at[0], self.at[edges]) = (0, last);
        self.at.dedup();
        self.solve();
    }

    /// Handles that bring the curve closest to the path in the sense of least squares, with the
    /// place of every point along the curve found anew a few times.
    fn solve(&mut self) {
        let m = self.at.len();
        let mut t: Vec<f64> = vec![0.0; self.path.len()];
        for w in self.at.windows(2) {
            let (from, to) = (self.s[w[0]], self.s[w[1]]);
            (w[0]..w[1]).for_each(|i| t[i] = (self.s[i] - from) / (to - from).max(1e-12));
        }
        self.h = vec![DVec2::ZERO; m];
        for _ in 0..5 {
            // Normal equations: a band of three, the ends are corners and stay without a handle.
            let (mut diagonal, mut next, mut right) = (vec![1e-12; m], vec![0.0; m], vec![DVec2::ZERO; m]);
            for (e, w) in self.at.windows(2).enumerate() {
                let (a, b) = (self.path[w[0]], self.path[w[1]]);
                for i in w[0] + 1..w[1] {
                    let (t, u) = (t[i], 1.0 - t[i]);
                    let (p, q) = (3.0 * u * u * t, -3.0 * u * t * t);
                    let rest = self.path[i] - a * (u * u * u + p) - b * (t * t * t - q);
                    diagonal[e] += p * p;
                    diagonal[e + 1] += q * q;
                    next[e] += p * q;
                    right[e] += rest * p;
                    right[e + 1] += rest * q;
                }
            }
            for k in [0, m - 1] {
                (diagonal[k], right[k]) = (1.0, DVec2::ZERO);
            }
            (next[0], next[m - 2]) = (0.0, 0.0);
            for k in 1..m {
                let f = next[k - 1] / diagonal[k - 1];
                diagonal[k] -= f * next[k - 1];
                let before = right[k - 1];
                right[k] -= before * f;
            }
            self.h[m - 1] = right[m - 1] / diagonal[m - 1];
            for k in (0..m - 1).rev() {
                self.h[k] = (right[k] - self.h[k + 1] * next[k]) / diagonal[k];
            }
            self.error = 0.0;
            for e in 0..m - 1 {
                for i in self.at[e] + 1..self.at[e + 1] {
                    t[i] = self.nearest(e, self.path[i]);
                    let d = self.on(e, t[i]).0.distance(self.path[i]);
                    self.error = self.error.max(d);
                }
            }
        }
    }

    /// Point and direction on edge `e`.
    fn on(&self, e: usize, t: f64) -> (DVec2, DVec2) {
        let (a, b) = (self.path[self.at[e]], self.path[self.at[e + 1]]);
        let (c, d, u) = (a + self.h[e], b - self.h[e + 1], 1.0 - t);
        (
            a * (u * u * u) + c * (3.0 * u * u * t) + d * (3.0 * u * t * t) + b * (t * t * t),
            (c - a) * (3.0 * u * u) + (d - c) * (6.0 * u * t) + (b - d) * (3.0 * t * t),
        )
    }

    /// Place on edge `e` closest to `p`. Halving, because beside a corner the curve starts from rest,
    /// where Newton steps go astray.
    fn nearest(&self, e: usize, p: DVec2) -> f64 {
        let (mut low, mut high) = (0.0, 1.0);
        for _ in 0..14 {
            let t = 0.5 * (low + high);
            let (q, d) = self.on(e, t);
            if (q - p).dot(d) < 0.0 { low = t } else { high = t }
        }
        0.5 * (low + high)
    }
}

/// Resample a closed outline to `n` points at equal arc length.
pub fn resample(p: &[Vec2], n: usize) -> Vec<Vec2> {
    let m = p.len();
    let mut acc = vec![0.0f32];
    for i in 0..m {
        acc.push(acc[i] + p[i].distance(p[(i + 1) % m]));
    }
    let total = acc[m];
    let mut k = 0;
    (0..n)
        .map(|i| {
            let s = total * i as f32 / n as f32;
            while k + 1 < m && acc[k + 1] < s {
                k += 1;
            }
            let t = (s - acc[k]) / (acc[k + 1] - acc[k]).max(1e-9);
            p[k].lerp(p[(k + 1) % m], t.clamp(0.0, 1.0))
        })
        .collect()
}

/// Split a section along the straight line between two of its nodes, giving two
/// closed sections. This is the wing -> wing + flap cut of the 2D editor.
pub fn cut(nodes: &[Node], a: usize, b: usize) -> Option<(Vec<Node>, Vec<Node>)> {
    let n = nodes.len();
    let (a, b) = (a.min(b), a.max(b));
    if b >= n || b - a < 2 || n - (b - a) < 2 {
        return None;
    }
    let sharpen = |mut v: Vec<Node>| {
        // The two nodes on the cut become corners: their tangents belonged to
        // the uncut outline.
        let l = v.len() - 1;
        v[0].h = Vec2::ZERO;
        v[l].h = Vec2::ZERO;
        v
    };
    let first = sharpen(nodes[a..=b].to_vec());
    let second = sharpen(nodes[b..].iter().chain(&nodes[..=a]).copied().collect());
    Some((first, second))
}

/// The outline in the order of Selig: a line with the name, then from the trailing edge over the
/// upper side to the nose and back below. `parse_dat` gives the very same points back.
pub fn to_dat(profile: &Profile, name: &str) -> String {
    let name = name.lines().next().unwrap_or("").trim();
    // A name of two numbers would be read as the first point.
    let numbers = name.split_whitespace().all(|w| w.parse::<f32>().is_ok());
    let mut out = if numbers { format!("Section {name}").trim().to_string() } else { name.to_string() };
    for p in open_path(profile) {
        out += &format!("\n{:>12} {:>12}", p.x, p.y);
    }
    out + "\n"
}

/// Parse a Selig or Lednicer `.dat` airfoil file.
pub fn parse_dat(src: &str) -> Option<Vec<Vec2>> {
    let mut blocks: Vec<Vec<Vec2>> = vec![vec![]];
    for line in src.lines() {
        let v: Vec<f32> = line.split_whitespace().map_while(|t| t.parse().ok()).collect();
        if let [x, y] = v[..] {
            if x.is_finite() && y.is_finite() {
                blocks.last_mut().unwrap().push(vec2(x, y));
            }
        } else if !blocks.last().unwrap().is_empty() {
            blocks.push(vec![]);
        }
    }
    blocks.retain(|b| !b.is_empty());
    // Lednicer files open with a "17. 17." point-count line, then two blocks
    // that both run nose to tail.
    if blocks.first()?.first()?.x > 1.5 {
        blocks[0].remove(0);
        blocks.retain(|b| !b.is_empty());
    }
    let mut pts = if blocks.len() >= 2 {
        let mut up = blocks[0].clone();
        up.reverse();
        up.extend(blocks[1].iter().skip(1));
        up
    } else {
        blocks.pop()?
    };
    pts.dedup_by(|a, b| a.distance(*b) < 1e-6);
    if pts.len() > 1 && pts[0].distance(*pts.last().unwrap()) < 1e-6 {
        pts.pop();
    }
    (pts.len() >= 3).then_some(pts)
}

/// Ear-clipping triangulation of a simple counter-clockwise polygon.
pub fn triangulate(p: &[Vec2]) -> Vec<[u32; 3]> {
    let mut idx: Vec<usize> = (0..p.len()).collect();
    let mut out = Vec::new();
    let p: Vec<_> = p.iter().map(|v| v.as_dvec2()).collect();
    let cross = |a: usize, b: usize, c: usize| (p[b] - p[a]).perp_dot(p[c] - p[a]);
    while idx.len() > 3 {
        let n = idx.len();
        let mut best = None;
        for i in 0..n {
            let (a, b, c) = (idx[(i + n - 1) % n], idx[i], idx[(i + 1) % n]);
            let k = cross(a, b, c);
            if k < 0.0 || (k == 0.0 && (p[b] - p[a]).dot(p[c] - p[b]) < 0.0) {
                continue;
            }
            let clear = idx.iter().all(|&q| {
                q == a || q == b || q == c || p[q] == p[a] || p[q] == p[b] || p[q] == p[c]
                    || if k == 0.0 {
                        // Keep the boundary edges on a straight segment, unless a vertex blocks it.
                        cross(a, c, q) != 0.0 || (p[q] - p[a]).dot(p[q] - p[c]) > 0.0
                    } else {
                        cross(a, b, q) < 0.0 || cross(b, c, q) < 0.0 || cross(c, a, q) < 0.0
                    }
            });
            if clear {
                best = Some(i);
                break;
            }
        }
        // A self-intersecting outline has no ear left; clip anything to finish.
        let i = best.unwrap_or(0);
        out.push([idx[(i + n - 1) % n] as u32, idx[i] as u32, idx[(i + 1) % n] as u32]);
        idx.remove(i);
    }
    if idx.len() == 3 {
        out.push([idx[0] as u32, idx[1] as u32, idx[2] as u32]);
    }
    out
}

pub fn inside(p: Vec2, poly: &[Vec2]) -> bool {
    let mut c = false;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
            c = !c;
        }
    }
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn naca_thickness_and_camber() {
        let o = naca("2412", 100).unwrap();
        let ymax = o.iter().map(|p| p.y).fold(f32::MIN, f32::max);
        let ymin = o.iter().map(|p| p.y).fold(f32::MAX, f32::min);
        assert!((ymax - ymin - 0.12).abs() < 0.006, "{}", ymax - ymin);
        assert!(ymax > -ymin);
        assert!(area(&o) > 0.0, "counter-clockwise");
        assert!(naca("23012", 20).is_some());
        assert!(naca("24", 20).is_none() && naca("abcd", 20).is_none() && naca("2012", 20).is_none());
    }

    #[test]
    fn fitted_nodes_follow_the_airfoil() {
        let exact = naca("4412", 200).unwrap();
        let fit = flatten(&Profile::Naca("4412".into()).nodes());
        let worst = fit
            .iter()
            .map(|q| exact.iter().map(|e| e.distance(*q)).fold(f32::MAX, f32::min))
            .fold(0.0, f32::max);
        assert!(worst < 0.012, "{worst}");
    }

    fn off(points: &[Vec2], path: &[Vec2]) -> f32 {
        let to_edge = |q: Vec2, a: Vec2, b: Vec2| {
            let d = b - a;
            q.distance(a + d * ((q - a).dot(d) / d.length_squared().max(1e-20)).clamp(0.0, 1.0))
        };
        let nearest = |q: &Vec2| path.windows(2).map(|w| to_edge(*q, w[0], w[1])).fold(f32::MAX, f32::min);
        points.iter().map(nearest).fold(0.0, f32::max)
    }

    #[test]
    fn a_few_nodes_fit_a_dense_outline() {
        for code in ["0006", "2412", "4412", "23012", "6424"] {
            let mut path = naca(code, 120).unwrap();
            path.push(path[0]);
            let nodes = fit(&path, 2e-4);
            let mut curve = flatten(&nodes);
            curve.push(curve[0]);
            let (a, b) = (off(&curve, &path), off(&path, &curve));
            println!("{code}: {} nodes, {a:.5} {b:.5}", nodes.len());
            assert!(a < 4e-4 && b < 4e-4 && nodes.len() <= 40, "{code}: {a} {b} {}", nodes.len());
            assert!(nodes[0].h == Vec2::ZERO && nodes[1..].iter().all(|n| n.h != Vec2::ZERO));
        }
    }

    #[test]
    fn corners_and_a_blunt_edge_survive() {
        // A blunt wedge with a kink on top.
        let line = |a: Vec2, b: Vec2| (0..20).map(move |i| a.lerp(b, i as f32 / 20.0));
        let corners = [vec2(1.0, 0.01), vec2(0.6, 0.08), vec2(0.0, 0.0), vec2(1.0, -0.01)];
        let mut path: Vec<Vec2> = corners.windows(2).flat_map(|w| line(w[0], w[1])).collect();
        path.push(corners[3]);
        let nodes = fit(&path, 1e-4);
        assert_eq!(nodes.iter().map(|n| n.p).collect::<Vec<_>>(), corners);
        let back = open_path(&Profile::Custom(nodes));
        assert_eq!((back[0], back[back.len() - 1]), (corners[0], corners[3]));
        let sharp = open_path(&Profile::default());
        assert!(sharp[0] == sharp[sharp.len() - 1] && sharp[0].distance(vec2(1.0, 0.0)) < 1e-6, "{:?}", sharp[0]);
    }

    #[test]
    fn triangulation_covers_a_concave_polygon() {
        let p = [vec2(0., 0.), vec2(4., 0.), vec2(4., 3.), vec2(2., 1.), vec2(0., 3.)];
        let a: f32 = triangulate(&p).iter().map(|t| area(&t.map(|i| p[i as usize]))).sum();
        assert!((a - area(&p)).abs() < 1e-5);
    }

    #[test]
    fn cut_preserves_area() {
        let nodes: Vec<Node> = naca("0012", 10).unwrap().iter().map(|p| Node { p: *p, h: Vec2::ZERO }).collect();
        let (a, b) = cut(&nodes, 4, 16).unwrap();
        let sum = area(&flatten(&a)) + area(&flatten(&b));
        assert!((sum - area(&flatten(&nodes))).abs() < 1e-5);
        assert!(cut(&nodes, 3, 4).is_none());
    }

    #[test]
    fn dat_round_trip() {
        let blunt = vec![Node::corner(1.0, 0.01), Node::corner(0.4, 0.08), Node::corner(0.0, 0.0), Node::corner(0.5, -0.03), Node::corner(1.0, -0.01)];
        let smooth = Profile::Custom(Profile::Naca("4412".into()).nodes());
        for profile in [Profile::default(), Profile::Naca("23012".into()), Profile::Custom(blunt), smooth] {
            let text = to_dat(&profile, "NACA 2412");
            assert!(text.starts_with("NACA 2412\n") && text.is_ascii());
            let points = parse_dat(&text).unwrap();
            let mut path = open_path(&profile);
            if path[0] == path[path.len() - 1] {
                path.pop();
            }
            assert_eq!(points, path);
            // And as a section of the scene: the same outline, saved the same way again.
            let back = Profile::Custom(points.iter().map(|p| Node::corner(p.x, p.y)).collect());
            assert_eq!(to_dat(&back, "NACA 2412"), text);
        }
        assert_eq!(parse_dat(&to_dat(&Profile::default(), "0.5 12")).unwrap(), parse_dat(&to_dat(&Profile::default(), "x")).unwrap());
    }

    #[test]
    fn problems_of_naca_codes() {
        for good in ["2412", "0012", "23012", " 4412 "] {
            assert_eq!(naca_problem(good), None, "{good}");
        }
        for (code, problem) in [
            ("9999", NacaProblem::Thickness(99)),
            ("2400", NacaProblem::Thickness(0)),
            ("0000", NacaProblem::Thickness(0)),
            ("2012", NacaProblem::CamberPlace),
            ("29912", NacaProblem::MeanLine),
            ("", NacaProblem::Digits),
            ("241", NacaProblem::Digits),
            ("abcd", NacaProblem::Digits),
            ("٢٤١٢", NacaProblem::Digits),
        ] {
            assert_eq!(naca_problem(code), Some(problem), "{code}");
        }
    }

    #[test]
    fn dat_both_formats() {
        let selig = "NAME\n1.0 0.0\n0.5 0.1\n0.0 0.0\n0.5 -0.1\n1.0 0.0\n";
        assert_eq!(parse_dat(selig).unwrap().len(), 4);
        let led = "NAME\n 3. 3.\n\n0.0 0.0\n0.5 0.1\n1.0 0.0\n\n0.0 0.0\n0.5 -0.1\n1.0 0.0\n";
        assert_eq!(parse_dat(led).unwrap().len(), 4);
    }

    #[test]
    fn dat_ignores_non_finite_coordinates_and_incomplete_headers() {
        assert!(parse_dat("17. 17.\n").is_none());
        assert!(parse_dat("1 0\nNaN 0\n0 inf\n0 0\n").is_none());
        assert_eq!(parse_dat("1 0\nNaN 0\n0.5 0.1\n0 0\n0.5 -0.1\n"),
            parse_dat("1 0\n0.5 0.1\n0 0\n0.5 -0.1\n"));
    }

    #[test]
    fn small_concave_cap_has_no_inverted_triangles() {
        let p = [vec2(2., 1.), vec2(0., 3.), vec2(0., 0.), vec2(4., 0.), vec2(4., 3.)].map(|p| p * 1e-6);
        let areas: Vec<_> = triangulate(&p).iter().map(|t| area(&t.map(|i| p[i as usize]))).collect();
        assert!(areas.iter().all(|&a| a > 0.0), "{areas:?}");
        assert!((areas.iter().sum::<f32>() - area(&p)).abs() < 1e-16);
    }
}
