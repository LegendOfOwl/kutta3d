//! Bodies: what lies in them, and where the way from one centre of a cell to the next meets their skin.

use super::Space;
use rayon::prelude::*;

/// Where a way meets the skin: how far it went, and the unit normal there, out of the body.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Skin {
    pub gone: f64,
    pub normal: [f64; 3],
    /// Which part of the body, as the caller named it.
    pub part: u8,
}

/// A body among the cells of a space.
pub struct Found<'a> {
    /// Per cell: its centre is not free.
    pub inside: Vec<bool>,
    /// Per cell and axis: a wall on the way to the next centre.
    pub ahead: Vec<[bool; 3]>,
    /// The wall of a free cell on a side: to and from along x, y, z. Only where there is one.
    pub skin: Box<dyn Fn(usize, usize) -> Skin + Sync + 'a>,
}

pub trait Body: Sync {
    fn find<'a>(&'a self, space: &'a Space) -> Found<'a>;

    /// Distance to the skin, for the layer that comes in with the body, where the body knows it.
    fn height(&self, _: [f64; 3]) -> Option<f64> {
        None
    }
}

/// Centres nearer to the skin than this share of a cell are not free: they could not tell on which side of the wall they lie.
const TOUCH: f64 = 1e-3;

/// A distance to the skin, negative inside, is a body.
impl<F: Fn([f64; 3]) -> f64 + Sync> Body for F {
    fn find<'a>(&'a self, space: &'a Space) -> Found<'a> {
        let deep: Vec<f32> = (0..space.cells())
            .into_par_iter()
            .map(|i| space.cell(i))
            .map(|c| (self(space.centre(c)) - TOUCH * space.narrow(c)) as f32)
            .collect();
        let ahead = (0..space.cells())
            .into_par_iter()
            .map(|i| {
                let c = space.cell(i);
                std::array::from_fn(|a| {
                    space.next(c, a, 1).is_some_and(|d| {
                        let (here, there) = (deep[i], deep[space.place(d)]);
                        let way = space.axes[a].centre(d[a]) - space.axes[a].centre(c[a]);
                        (here < 0.0) != (there < 0.0) || (here >= 0.0 && f64::from(here + there) < way && meets(self, space.centre(c), a, way).is_some())
                    })
                })
            })
            .collect();
        let skin = move |i: usize, side: usize| {
            let (c, axis, sign) = (space.cell(i), side / 2, sign(side));
            let (x, small) = (space.centre(c), space.narrow(c));
            let way = space.way(c, side);
            let gone = meets(self, x, axis, way).unwrap_or(way.abs());
            let mut at = x;
            at[axis] += sign * gone;
            let slope = [0, 1, 2].map(|a| {
                let near = |s: f64| self(std::array::from_fn(|b| if a == b { at[b] + s * 0.01 * small } else { at[b] }));
                near(1.0) - near(-1.0)
            });
            let long = slope.iter().map(|v| v * v).sum::<f64>().sqrt();
            let mut normal = slope.map(|v| v / long.max(1e-300));
            // On an edge the slope is a mean of both faces and shorter than one: there the way into the body decides.
            if !(normal[axis] * sign < -1e-3 && long > 0.02 * small * 0.95) {
                normal = against(axis, sign);
            }
            Skin { gone, normal, part: 0 }
        };
        Found { inside: deep.iter().map(|d| *d < 0.0).collect(), ahead, skin: Box::new(skin) }
    }

    fn height(&self, x: [f64; 3]) -> Option<f64> {
        Some(self(x))
    }
}

fn sign(side: usize) -> f64 {
    if side % 2 == 1 { 1.0 } else { -1.0 }
}

fn against(axis: usize, sign: f64) -> [f64; 3] {
    std::array::from_fn(|a| if a == axis { -sign } else { 0.0 })
}

/// How far along an axis from a free place the body begins, if it does within `way`, which may be negative.
fn meets(depth: &(impl Fn([f64; 3]) -> f64 + ?Sized), mut x: [f64; 3], axis: usize, way: f64) -> Option<f64> {
    let (from, mut gone) = (x[axis], 0.0);
    // No step passes a skin that is no nearer than its length. A way along the skin, `TOUCH` from it, takes the most of them.
    for _ in 0..(2.0 / TOUCH) as u32 {
        x[axis] = from + gone * way.signum();
        let d = depth(x);
        if d < 1e-5 * way.abs() {
            return Some(gone);
        }
        gone += d;
        if gone > way.abs() {
            return None;
        }
    }
    None
}

/// Closed surfaces of triangles, which may overlap: what lies in any of them is body. The ways between the centres are cut with the
/// triangles themselves, so nothing is too thin.
pub struct Mesh {
    triangles: Vec<[[f64; 3]; 3]>,
    normals: Vec<[f64; 3]>,
    parts: Vec<u8>,
    /// All triangles turn the same way round, so that surfaces within each other can be counted.
    wound: bool,
}

/// A way along an axis goes through the skin of the whole.
#[derive(Clone, Copy)]
struct Pass {
    at: f64,
    into: bool,
    triangle: u32,
}

/// The passes of all lines of centres along one axis.
struct Lines {
    axis: usize,
    first: Vec<u32>,
    passes: Vec<Pass>,
}

impl Mesh {
    /// Triangles with their corners against the clock as seen from outside, and a part for each. `wound`: whether that holds.
    pub fn new(triangles: Vec<[[f64; 3]; 3]>, parts: Vec<u8>, wound: bool) -> Result<Mesh, String> {
        if triangles.is_empty() || triangles.len() != parts.len() {
            return Err("a body needs triangles and a part for each".into());
        }
        if triangles.iter().flatten().flatten().any(|v| !v.is_finite()) {
            return Err("the body has places that are not numbers".into());
        }
        let normals = triangles.iter().map(cross).map(|n| n.map(|v| v / dot(n, n).sqrt().max(1e-300))).collect();
        Ok(Mesh { triangles, normals, parts, wound })
    }

    pub fn triangles(&self) -> &[[[f64; 3]; 3]] {
        &self.triangles
    }

    fn lines(&self, space: &Space, axis: usize) -> Lines {
        // Lines are counted along u, then v.
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        let (us, vs) = (&space.axes[u], &space.axes[v]);
        let mut hits: Vec<(u32, f64, bool, u32)> = (0..self.triangles.len())
            .into_par_iter()
            .flat_map_iter(|k| {
                let t = &self.triangles[k];
                let range = |a: usize, on: &super::Axis| {
                    let (lo, hi) = t.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(p[a]), hi.max(p[a])));
                    (0..on.cells()).skip(on.find(lo).saturating_sub(1)).take_while(move |i| on.centre(*i) <= hi).filter(move |i| on.centre(*i) >= lo).collect::<Vec<_>>()
                };
                let (rows, columns) = (range(v, vs), range(u, us));
                let turned = self.normals[k][axis];
                let mut found = vec![];
                if turned != 0.0 {
                    for j in rows {
                        for i in &columns {
                            if let Some(at) = pierce(t, [us.centre(*i), vs.centre(j)], axis, u, v) {
                                found.push(((*i + us.cells() * j) as u32, at, turned < 0.0, k as u32));
                            }
                        }
                    }
                }
                found
            })
            .collect();
        hits.par_sort_unstable_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)).then(b.2.cmp(&a.2)));
        // Only the skin of the whole: where the number of surfaces around the way leaves 0 or comes back to it.
        let mut lines = Lines { axis, first: vec![0], passes: vec![] };
        let mut rest = hits.as_slice();
        for line in 0..us.cells() * vs.cells() {
            let (these, others) = rest.split_at(rest.partition_point(|h| h.0 as usize == line));
            rest = others;
            let mut around = 0i32;
            for (_, at, into, triangle) in these {
                let before = around;
                around = if !self.wound { 1 - around } else { (around + if *into { 1 } else { -1 }).max(0) };
                if (before > 0) != (around > 0) {
                    lines.passes.push(Pass { at: *at, into: around > 0, triangle: *triangle });
                }
            }
            lines.first.push(lines.passes.len() as u32);
        }
        lines
    }
}

impl Lines {
    fn on(&self, space: &Space, c: [usize; 3]) -> &[Pass] {
        let (u, v) = ((self.axis + 1) % 3, (self.axis + 2) % 3);
        let line = c[u] + space.axes[u].cells() * c[v];
        &self.passes[self.first[line] as usize..self.first[line + 1] as usize]
    }

    /// The skin that the centre of a cell touches along this axis.
    fn touches(&self, space: &Space, c: [usize; 3]) -> Option<&Pass> {
        let (on, x, near) = (self.on(space, c), space.centre(c)[self.axis], TOUCH * space.narrow(c));
        let k = on.partition_point(|p| p.at < x);
        on[k.saturating_sub(1)..(k + 1).min(on.len())].iter().find(|p| (p.at - x).abs() < near)
    }
}

impl Body for Mesh {
    fn find<'a>(&'a self, space: &'a Space) -> Found<'a> {
        let lines = [0, 1, 2].map(|a| self.lines(space, a));
        // A hole lets the lines of one axis astray, seldom those of two.
        let inside: Vec<bool> = (0..space.cells())
            .into_par_iter()
            .map(|i| {
                let c = space.cell(i);
                let x = space.centre(c);
                let mut votes = 0;
                for l in &lines {
                    if l.touches(space, c).is_some() {
                        return true;
                    }
                    let on = l.on(space, c);
                    let k = on.partition_point(|p| p.at < x[l.axis]);
                    votes += u32::from(k > 0 && on[k - 1].into);
                }
                votes > 1
            })
            .collect();
        let ahead = (0..space.cells())
            .into_par_iter()
            .map(|i| {
                let c = space.cell(i);
                std::array::from_fn(|a| {
                    space.next(c, a, 1).is_some_and(|d| {
                        let on = lines[a].on(space, c);
                        let from = on.partition_point(|p| p.at < space.axes[a].centre(c[a]));
                        inside[i] != inside[space.place(d)] || (!inside[i] && on.get(from).is_some_and(|p| p.at < space.axes[a].centre(d[a])))
                    })
                })
            })
            .collect();
        let skin = move |i: usize, side: usize| {
            let (c, axis, sign) = (space.cell(i), side / 2, sign(side));
            let (x, way) = (space.centre(c)[axis], space.way(c, side));
            let on = lines[axis].on(space, c);
            let k = on.partition_point(|p| p.at < x);
            // The first place where the way enters the body. A centre that only touches the skin has it a little behind itself, perhaps on
            // the line of another axis. Where a hole hides it all, the wall stands at the next centre.
            let first = if sign > 0.0 { on[k..].iter().find(|p| p.into) } else { on[..k].iter().rev().find(|p| !p.into) };
            let first = first.filter(|p| (p.at - x).abs() <= way.abs());
            let touched = || {
                let d = space.next(c, axis, if sign > 0.0 { 1 } else { -1 })?;
                lines.iter().find_map(|l| l.touches(space, d))
            };
            let Some(pass) = first.or_else(touched) else { return Skin { gone: way.abs(), normal: against(axis, sign), part: 0 } };
            let n = self.normals[pass.triangle as usize];
            let normal = if n[axis] * sign < -1e-3 {
                n
            } else if !self.wound && n[axis] * sign > 1e-3 {
                n.map(|v| -v)
            } else {
                against(axis, sign)
            };
            Skin { gone: first.map_or(way.abs(), |p| (p.at - x).abs()), normal, part: self.parts[pass.triangle as usize] }
        };
        Found { inside, ahead, skin: Box::new(skin) }
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Twice the area of a triangle along its normal.
pub(super) fn cross([a, b, c]: &[[f64; 3]; 3]) -> [f64; 3] {
    let (p, q) = ([0, 1, 2].map(|i| b[i] - a[i]), [0, 1, 2].map(|i| c[i] - a[i]));
    [p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0]]
}

/// Where a line along an axis goes through a triangle. Of triangles that share an edge exactly one is met.
fn pierce(t: &[[f64; 3]; 3], at: [f64; 2], axis: usize, u: usize, v: usize) -> Option<f64> {
    // On which side of an edge, decided alike for both triangles that have it.
    let side = |a: &[f64; 3], b: &[f64; 3]| {
        let turned = [a[u], a[v]] > [b[u], b[v]];
        let (p, q) = if turned { (b, a) } else { (a, b) };
        let s = (q[u] - p[u]) * (at[1] - p[v]) - (q[v] - p[v]) * (at[0] - p[u]);
        ((s >= 0.0) != turned, if turned { -s } else { s })
    };
    let [a, b, c] = t;
    let (x, y, z) = (side(b, c), side(c, a), side(a, b));
    let whole = x.1 + y.1 + z.1;
    (x.0 == y.0 && y.0 == z.0 && whole != 0.0).then(|| (x.1 * a[axis] + y.1 * b[axis] + z.1 * c[axis]) / whole)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::les::Axis;

    fn block(lo: [f64; 3], hi: [f64; 3]) -> Vec<[[f64; 3]; 3]> {
        let p = |k: usize| std::array::from_fn(|a| if k >> a & 1 == 1 { hi[a] } else { lo[a] });
        [[0, 4, 6, 2], [1, 3, 7, 5], [0, 1, 5, 4], [2, 6, 7, 3], [0, 2, 3, 1], [4, 5, 7, 6]].iter().flat_map(|q| [[p(q[0]), p(q[1]), p(q[2])], [p(q[0]), p(q[2]), p(q[3])]]).collect()
    }

    /// Centres in the body and walls, from triangles and as they should be.
    #[test]
    fn parts_that_overlap_are_one_body_and_a_hole_does_not_leak() {
        let space = Space { axes: [0, 1, 2].map(|_| Axis::even(-1.03, 1.0, 40)) };
        let (a, b) = (([-0.5, -0.4, -0.3], [0.2, 0.4, 0.3]), ([-0.1, -0.2, -0.6], [0.7, 0.1, 0.6]));
        let mut all = block(a.0, a.1);
        all.extend(block(b.0, b.1));
        let lies = |x: [f64; 3]| [a, b].iter().any(|(lo, hi)| (0..3).all(|k| x[k] > lo[k] && x[k] < hi[k]));
        for lost in [None, Some(3), Some(20)] {
            let mut left = all.clone();
            if let Some(k) = lost {
                left.remove(k);
            }
            let parts = vec![0; left.len()];
            let mesh = Mesh::new(left, parts, true).unwrap();
            let found = mesh.find(&space);
            let wrong = (0..space.cells()).filter(|i| found.inside[*i] != lies(space.centre(space.cell(*i)))).count();
            assert_eq!(wrong, 0, "without {lost:?}");
            if lost.is_none() {
                let walls = (0..space.cells()).flat_map(|i| (0..3).map(move |a| (i, a))).filter(|(i, a)| found.ahead[*i][*a]).count();
                let changes = |i: usize, a: usize| space.next(space.cell(i), a, 1).is_some_and(|d| found.inside[i] != found.inside[space.place(d)]);
                assert_eq!(walls, (0..space.cells()).flat_map(|i| (0..3).map(move |a| (i, a))).filter(|(i, a)| changes(*i, *a)).count());
            }
        }
    }

    /// A sheet between two centres is a wall for both, with its own two sides.
    #[test]
    fn a_sheet_thinner_than_a_cell_is_a_wall() {
        let space = Space { axes: [0, 1, 2].map(|_| Axis::even(0.0, 1.0, 10)) };
        let sheet = block([0.2, 0.48, 0.2], [0.8, 0.51, 0.8]);
        let mesh = Mesh::new(sheet.clone(), vec![7; 12], true).unwrap();
        let found = mesh.find(&space);
        assert!(found.inside.iter().all(|i| !i));
        let (below, above) = (space.place([5, 4, 5]), space.place([5, 5, 5]));
        assert!(found.ahead[below][1] && !found.ahead[above][1]);
        let (a, b) = ((found.skin)(below, 3), (found.skin)(above, 2));
        assert!((a.gone - 0.03).abs() < 1e-12 && (b.gone - 0.04).abs() < 1e-12, "{a:?} {b:?}");
        assert_eq!((a.normal, b.normal, a.part), ([0.0, -1.0, 0.0], [0.0, 1.0, 0.0], 7));
        // Turned inside out it is the same when nobody relies on the way round.
        let turned = sheet.iter().map(|t| [t[0], t[2], t[1]]).collect();
        let mesh = Mesh::new(turned, vec![7; 12], false).unwrap();
        assert_eq!((mesh.find(&space).skin)(below, 3), a);
    }
}
