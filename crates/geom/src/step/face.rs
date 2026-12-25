//! Triangles for one face: its edges are laid out in the parameters of the surface, unrolled where that is
//! closed, and the inside is filled with a constrained Delaunay triangulation. Neighbours share the points of
//! their edges exactly, so the shell stays closed.

use super::{
    curve::{Curve, Frame, point},
    part21::{File, Value},
    surface::Surface,
};
use glam::{DVec2, DVec3, dvec2};
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::{collections::HashMap, sync::Mutex};

pub type Triangle = [DVec3; 3];

/// More points inside one face than this would only slow everything down.
const MOST_INSIDE: usize = 20_000;

pub struct Faces<'a> {
    pub file: &'a File<'a>,
    /// Size of the whole model.
    pub size: f64,
    pub tolerance: f64,
    edges: Mutex<HashMap<u32, Vec<DVec3>>>,
}

/// A closed line in the parameters, with its points in space.
struct Ring {
    q: Vec<DVec2>,
    p: Vec<DVec3>,
    /// Times round in either parameter.
    winds: [i32; 2],
}

impl<'a> Faces<'a> {
    pub fn new(file: &'a File<'a>, size: f64) -> Self {
        let tolerance = if size > 0.0 { 4e-4 * size } else { f64::INFINITY };
        Faces { file, size, tolerance, edges: Mutex::default() }
    }

    /// `None` if nothing could be made of it. `angle` is the unit of angles.
    pub fn triangles(&self, id: u32, angle: f64) -> Option<Vec<Triangle>> {
        let face = self.file.get(id)?;
        // ADVANCED_FACE and FACE_SURFACE: name, bounds, surface, same sense.
        let same = face.arg(3).is_true();
        let loops: Vec<Vec<DVec3>> = face.arg(1).list().iter().filter_map(|b| self.outline(b)).filter(|l| l.len() > 2).collect();
        let surface = Surface::read(self.file, face.arg(2), angle, 0);
        let made = surface.and_then(|s| self.fill(&s, &loops, same)).filter(|t| !t.is_empty());
        made.or_else(|| self.flat(&loops))
    }

    /// The last resort: a flat patch across the longest outline.
    /// The outline runs round the normal of the face, so that needs no turning.
    fn flat(&self, loops: &[Vec<DVec3>]) -> Option<Vec<Triangle>> {
        let around = |l: &Vec<DVec3>| (0..l.len()).map(|i| (l[i] - l[0]).cross(l[(i + 1) % l.len()] - l[0])).sum::<DVec3>();
        let normal = loops.iter().map(around).max_by(|a, b| a.length().total_cmp(&b.length()))?.try_normalize()?;
        let plane = Surface::Plane(Frame::new(loops[0][0], normal, DVec3::X));
        self.fill(&plane, loops, true).filter(|t| !t.is_empty())
    }

    fn outline(&self, bound: &Value) -> Option<Vec<DVec3>> {
        let bound = self.file.at(bound)?;
        let ring = self.file.at(bound.arg(1))?;
        let mut out: Vec<DVec3> = vec![];
        match ring.name() {
            "EDGE_LOOP" => {
                for e in ring.arg(1).list() {
                    let oriented = self.file.at(e)?;
                    let mut line = self.edge(oriented.arg(3).id()?)?;
                    if !oriented.arg(4).is_true() {
                        line.reverse();
                    }
                    line.pop();
                    out.extend(line);
                }
            }
            "POLY_LOOP" => out = ring.arg(1).list().iter().filter_map(|p| point(self.file, p)).collect(),
            _ => return None,
        }
        out.dedup();
        while out.len() > 1 && out.first() == out.last() {
            out.pop();
        }
        if !bound.arg(2).is_true() {
            out.reverse();
        }
        Some(out)
    }

    fn edge(&self, id: u32) -> Option<Vec<DVec3>> {
        if let Some(e) = self.edges.lock().unwrap().get(&id) {
            return Some(e.clone());
        }
        let e = self.file.get(id)?;
        let end = |v: &Value| point(self.file, self.file.at(v)?.arg(1));
        let (p, q) = (end(e.arg(1))?, end(e.arg(2))?);
        let line = Curve::read(self.file, e.arg(3), 0).map(|c| c.between(p, q, e.arg(4).is_true(), self.tolerance));
        let line = line.filter(|l| l.iter().all(|p| p.is_finite())).unwrap_or_else(|| vec![p, q]);
        self.edges.lock().unwrap().insert(id, line.clone());
        Some(line)
    }

    fn fill(&self, s: &Surface, loops: &[Vec<DVec3>], same: bool) -> Option<Vec<Triangle>> {
        let rings: Vec<Ring> = loops.iter().map(|l| self.unroll(s, l)).collect::<Option<_>>()?;
        // Edges that do not lie on their surface: one of the two was misunderstood.
        for r in &rings {
            let far = r.q.iter().zip(&r.p).map(|(q, p)| s.at(*q).distance(*p)).fold(0.0, f64::max);
            let extent = r.p.iter().map(|p| p.distance(r.p[0])).fold(0.0, f64::max);
            if !(far <= 0.05 * extent) {
                return None;
            }
        }
        let rings = self.close(s, rings, same)?;
        let mut t = self.mesh(s, &rings)?;
        if !same {
            t.iter_mut().for_each(|t| t.swap(1, 2));
        }
        Some(t)
    }

    /// Points of a closed line in parameters that do not jump where the surface closes.
    fn unroll(&self, s: &Surface, points: &[DVec3]) -> Option<Ring> {
        let period = s.period();
        let mut hint = None;
        let raw: Vec<(DVec2, [bool; 2])> = points
            .iter()
            .map(|p| {
                let q = s.parameters(*p, hint);
                hint = Some(q);
                (q, s.collapsed(q, self.size))
            })
            .collect();
        let n = points.len();
        let start = (0..n).find(|i| raw[*i].1 == [false; 2])?;
        let mut ring = Ring { q: vec![raw[start].0], p: vec![points[start]], winds: [0; 2] };
        let mut last = raw[start].0;
        let mut pole = None;
        for k in 1..=n {
            let i = (start + k) % n;
            let (mut q, lost) = raw[i];
            for a in 0..2 {
                if lost[a] {
                    q[a] = last[a];
                } else if let Some(p) = period[a] {
                    q[a] += p * ((last[a] - q[a]) / p).round();
                }
            }
            if let Some((at, p, axis)) = pole.take()
                && lost == [false; 2]
            {
                // Along the pole to where the next edge leaves it.
                let mut at: DVec2 = at;
                at[axis] = q[axis];
                ring.q.push(at);
                ring.p.push(p);
            }
            if k == n {
                for a in 0..2 {
                    if let Some(p) = period[a] {
                        ring.winds[a] = ((q[a] - ring.q[0][a]) / p).round() as i32;
                    }
                }
                break;
            }
            ring.q.push(q);
            ring.p.push(points[i]);
            if let Some(axis) = lost.iter().position(|l| *l) {
                pole = Some((q, points[i], axis));
            }
            last = q;
        }
        ring.q.iter().all(|q| q.is_finite()).then_some(ring)
    }

    /// Outlines that close in the plane of the parameters: lines round the surface are cut open and joined.
    fn close(&self, s: &Surface, rings: Vec<Ring>, same: bool) -> Option<Vec<Ring>> {
        let (round, mut flat): (Vec<Ring>, Vec<Ring>) = rings.into_iter().partition(|r| r.winds != [0; 2]);
        let mut out = vec![];
        if let Some(first) = round.first() {
            let k = if first.winds[0] != 0 { 0 } else { 1 };
            if round.iter().any(|r| r.winds[k].abs() != 1 || r.winds[1 - k] != 0) {
                return None;
            }
            out.push(self.band(s, round, k, same)?);
        } else {
            let area = |r: &Ring| (0..r.q.len()).map(|i| r.q[i].perp_dot(r.q[(i + 1) % r.q.len()])).sum::<f64>();
            let outer = flat.iter().enumerate().max_by(|a, b| area(a.1).abs().total_cmp(&area(b.1).abs()));
            match outer {
                None => out.push(self.whole(s, None)?),
                Some((i, r)) => {
                    // On a closed surface an outline the other way round leaves out what it surrounds.
                    let outside = (area(r) > 0.0) != same && s.period()[0].is_some() && s.domain().iter().all(|d| d.is_some_and(|d| (d.1 - d.0).is_finite()));
                    if outside && matches!(s, Surface::Sphere(..) | Surface::Torus(..)) {
                        let middle = r.q.iter().sum::<DVec2>() / r.q.len() as f64;
                        out.push(self.whole(s, Some(middle))?);
                    } else {
                        out.push(flat.swap_remove(i));
                    }
                }
            }
        }
        // Holes that were laid out one turn away.
        for mut r in flat {
            let at = |k: usize, n: i32| s.period()[k].map_or(0.0, |p| p * n as f64);
            let tries = [0, 1, -1, 2, -2];
            let shift = tries.iter().flat_map(|a| tries.map(|b| dvec2(at(0, *a), at(1, b)))).find(|d| {
                let hits = r.q.iter().step_by(r.q.len() / 8 + 1).filter(|q| inside(&out[..1], **q + *d)).count();
                hits * 2 > r.q.iter().step_by(r.q.len() / 8 + 1).count()
            });
            r.q.iter_mut().for_each(|q| *q += shift.unwrap_or_default());
            out.push(r);
        }
        Some(out)
    }

    /// A band between two lines round the surface, or a cap between one of them and a pole.
    fn band(&self, s: &Surface, mut round: Vec<Ring>, k: usize, same: bool) -> Option<Ring> {
        let o = 1 - k;
        let period = s.period()[k]?;
        let mean = |r: &Ring| r.q.iter().map(|q| q[o]).sum::<f64>() / r.q.len() as f64;
        // Whether the face lies towards greater values of the other parameter: it is on the left of its outline.
        let above = |r: &Ring| (r.winds[k] > 0) == (same == (k == 0));
        let turned = |r: &mut Ring, up: bool| {
            if (r.winds[k] > 0) != up {
                r.q.reverse();
                r.p.reverse();
                r.winds[k] = -r.winds[k];
            }
        };
        let mut b = if round.len() == 2 { round.pop() } else { None };
        let mut a = round.pop().filter(|_| round.is_empty())?;
        let mut end = None;
        if let Some(b) = &mut b {
            if let Some(p) = s.period()[o] {
                if !above(&a) && above(b) {
                    std::mem::swap(&mut a, b);
                }
                let shift = p * ((mean(&a) - mean(b)) / p).ceil();
                b.q.iter_mut().for_each(|q| q[o] += shift);
            }
        } else {
            let (lo, hi) = s.domain()[o]?;
            let pole = |t: f64| {
                let mut q = a.q[0];
                q[o] = t;
                t.is_finite() && s.collapsed(q, self.size)[k]
            };
            let ends = if above(&a) { [hi, lo] } else { [lo, hi] };
            end = Some(ends.into_iter().find(|t| pole(*t))?);
        }
        turned(&mut a, true);
        let first = a.q[0];
        let mut last = first;
        last[k] += period;
        let mut out = Ring { q: a.q.clone(), p: a.p.clone(), winds: [0; 2] };
        out.q.push(last);
        out.p.push(a.p[0]);
        // The far side, from where the cut arrives to one turn back.
        let mut far: Vec<(DVec2, DVec3)> = vec![];
        if let Some(mut b) = b {
            turned(&mut b, false);
            let turns = |q: DVec2| ((last[k] - q[k]) / period).round();
            let j = (0..b.q.len()).min_by(|i, j| {
                let gap = |i: usize| (last[k] - b.q[i][k] - period * turns(b.q[i])).abs();
                gap(*i).total_cmp(&gap(*j))
            })?;
            let shift = period * turns(b.q[j]);
            for i in 0..=b.q.len() {
                let at = (j + i) % b.q.len();
                let mut q = b.q[at];
                q[k] += shift - if j + i >= b.q.len() { period } else { 0.0 };
                far.push((q, b.p[at]));
            }
        } else {
            for u in [last, first] {
                let mut q = u;
                q[o] = end?;
                far.push((q, s.at(q)));
            }
        }
        let cut = |from: DVec2, to: DVec2| -> Vec<DVec2> {
            let n = s.pieces(o, from.min(to), from.max(to), self.tolerance).clamp(1, 64);
            (1..n).map(|i| from.lerp(to, i as f64 / n as f64)).collect()
        };
        let way = cut(last, far[0].0);
        for q in &way {
            out.q.push(*q);
            out.p.push(s.at(*q));
        }
        for (q, p) in &far {
            out.q.push(*q);
            out.p.push(*p);
        }
        for q in way.iter().rev() {
            out.p.push(s.at(*q));
            let mut q = *q;
            q[k] -= period;
            out.q.push(q);
        }
        Some(out)
    }

    /// The outline of a surface without edges, or with a hole around `middle`.
    fn whole(&self, s: &Surface, middle: Option<DVec2>) -> Option<Ring> {
        let [u, v] = s.domain();
        let (mut lo, mut hi) = (dvec2(u?.0, v?.0), dvec2(u?.1, v?.1));
        if !(hi - lo).is_finite() {
            return None;
        }
        for k in 0..2 {
            if let (Some(m), Some(p)) = (middle, s.period()[k]) {
                (lo[k], hi[k]) = (m[k] - 0.5 * p, m[k] + 0.5 * p);
            }
        }
        let n = [0, 1].map(|k| s.pieces(k, lo, hi, self.tolerance).max(2));
        let mut q = vec![];
        for (from, to, n) in [(lo, dvec2(hi.x, lo.y), n[0]), (dvec2(hi.x, lo.y), hi, n[1]), (hi, dvec2(lo.x, hi.y), n[0]), (dvec2(lo.x, hi.y), lo, n[1])] {
            q.extend((0..n).map(|i| from.lerp(to, i as f64 / n as f64)));
        }
        Some(Ring { p: q.iter().map(|q| s.at(*q)).collect(), q, winds: [0; 2] })
    }

    fn mesh(&self, s: &Surface, rings: &[Ring]) -> Option<Vec<Triangle>> {
        let all = || rings.iter().flat_map(|r| &r.q);
        let (lo, hi) = all().fold((DVec2::MAX, DVec2::MIN), |(a, b), q| (a.min(*q), b.max(*q)));
        // Lengths in space along the parameters, so that near in one is near in the other.
        let mut scale = DVec2::ZERO;
        for f in [dvec2(0.5, 0.5), dvec2(0.2, 0.3), dvec2(0.8, 0.3), dvec2(0.2, 0.7), dvec2(0.8, 0.7)] {
            let [u, v] = s.slopes(lo + (hi - lo) * f);
            scale += dvec2(u.length(), v.length()) / 5.0;
        }
        let extent = (hi - lo) * scale;
        let whole = extent.max_element();
        if !(whole > 0.0 && extent.min_element() > 0.0) {
            return None;
        }
        let place = |q: DVec2| (q - lo) * scale / whole;
        let mut n = [0, 1].map(|k| s.pieces(k, lo, hi, self.tolerance));
        if n != [1, 1] {
            // Cells not longer than four times their width.
            let cell = [extent.x / n[0] as f64, extent.y / n[1] as f64];
            for k in 0..2 {
                n[k] = n[k].max(((cell[k] / (4.0 * cell[1 - k])).ceil() as usize).min(64) * n[k]).min(256);
            }
            while n[0] * n[1] > MOST_INSIDE {
                n = n.map(|n| n * 3 / 4 + 1);
            }
        }
        let mut t = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
        let mut points: Vec<DVec3> = vec![];
        let mut add = |t: &mut ConstrainedDelaunayTriangulation<Point2<f64>>, q: DVec2, p: DVec3| {
            let q = place(q);
            let h = t.insert(Point2::new(q.x, q.y)).ok()?;
            if h.index() == points.len() {
                points.push(p);
            }
            Some(h)
        };
        for r in rings {
            let h: Vec<_> = r.q.iter().zip(&r.p).map(|(q, p)| add(&mut t, *q, *p)).collect::<Option<_>>()?;
            for i in 0..h.len() {
                let (a, b) = (h[i], h[(i + 1) % h.len()]);
                if a != b && t.can_add_constraint(a, b) {
                    t.add_constraint(a, b);
                }
            }
        }
        let edges: Vec<(DVec2, DVec2)> = rings.iter().flat_map(|r| (0..r.q.len()).map(|i| (place(r.q[i]), place(r.q[(i + 1) % r.q.len()])))).collect();
        let step = (hi - lo) / dvec2(n[0] as f64, n[1] as f64);
        let clear = 0.3 * (step * scale / whole).min_element();
        for i in 1..n[0] {
            for j in 1..n[1] {
                let q = lo + step * dvec2(i as f64, j as f64);
                if crossings(&edges, place(q), clear) == Some(true) {
                    add(&mut t, q, s.at(q))?;
                }
            }
        }
        let mut out = Vec::with_capacity(t.num_inner_faces());
        for f in t.inner_faces() {
            let v = f.vertices();
            let c = v.iter().map(|v| dvec2(v.position().x, v.position().y)).sum::<DVec2>() / 3.0;
            if crossings(&edges, c, 0.0) == Some(true) {
                let p = v.map(|v| points[v.fix().index()]);
                if p[0] != p[1] && p[1] != p[2] && p[0] != p[2] {
                    out.push(p);
                }
            }
        }
        Some(out)
    }
}

/// Whether a point lies inside the outlines, counting how often a line from it crosses them. `None` if it is nearer than `clear` to one.
fn crossings(edges: &[(DVec2, DVec2)], q: DVec2, clear: f64) -> Option<bool> {
    let mut odd = false;
    for (a, b) in edges {
        if clear > 0.0 {
            let d = *b - *a;
            let t = ((q - *a).dot(d) / d.length_squared().max(1e-300)).clamp(0.0, 1.0);
            if (*a + d * t).distance_squared(q) < clear * clear {
                return None;
            }
        }
        if (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            odd = !odd;
        }
    }
    Some(odd)
}

fn inside(rings: &[Ring], q: DVec2) -> bool {
    let edges: Vec<_> = rings.iter().flat_map(|r| (0..r.q.len()).map(|i| (r.q[i], r.q[(i + 1) % r.q.len()]))).collect();
    crossings(&edges, q, 0.0) == Some(true)
}
