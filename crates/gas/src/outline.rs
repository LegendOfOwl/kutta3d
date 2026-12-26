//! Closed outlines and the distance of every cell from them.

use crate::{Grid, Snapshot};
use rayon::prelude::*;

/// Points one after the other around the body; the last is joined with the first.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Outline(pub Vec<[f32; 2]>);

impl Outline {
    pub fn sides(&self) -> impl Iterator<Item = [[f32; 2]; 2]> + Clone + '_ {
        let p = &self.0;
        (0..p.len()).map(move |i| [p[i], p[(i + 1) % p.len()]])
    }

    /// Positive: against the clock.
    pub fn area(&self) -> f32 {
        self.sides().map(|[a, b]| 0.5 * (a[0] * b[1] - b[0] * a[1])).sum()
    }

    /// The point and the outward direction in the middle of short pieces, with their lengths.
    pub fn pieces(&self, longest: f32) -> Vec<([f32; 2], [f32; 2], f32)> {
        let turn = self.area().signum();
        let mut out = vec![];
        for [a, b] in self.sides() {
            let d = [b[0] - a[0], b[1] - a[1]];
            let length = d[0].hypot(d[1]);
            if length < 1e-9 {
                continue;
            }
            let count = (length / longest).ceil().clamp(1.0, 1e5) as usize;
            let normal = [turn * d[1] / length, -turn * d[0] / length];
            out.extend((0..count).map(|i| {
                let t = (i as f32 + 0.5) / count as f32;
                ([a[0] + t * d[0], a[1] + t * d[1]], normal, length / count as f32)
            }));
        }
        out
    }

    /// Corners that point into the air more sharply than this many degrees, and how sharply.
    fn tips(&self, sharper: f32) -> Vec<([f32; 2], f32)> {
        let (p, n, turn) = (&self.0, self.0.len(), self.area().signum());
        let corner = |i: usize| {
            let (a, b, c) = (p[(i + n - 1) % n], p[i], p[(i + 1) % n]);
            let (u, v) = ([a[0] - b[0], a[1] - b[1]], [c[0] - b[0], c[1] - b[1]]);
            let (cross, dot) = (v[0] * u[1] - v[1] * u[0], u[0] * v[0] + u[1] * v[1]);
            let inside = (turn * cross).atan2(dot).to_degrees();
            (inside > 0.0 && inside < sharper).then_some((b, inside))
        };
        (0..n).filter_map(corner).collect()
    }

    /// Pressure less that of the air ahead, summed over the skin: along the wind and across it, over the pressure ahead.
    /// Around an axis the first is that of the whole turned body and the second means nothing. Only from `x` on behind
    /// `within.0` and before `within.1`. What lies outside the picture does not count.
    pub fn push(&self, s: &Snapshot, round: bool, within: (f32, f32)) -> [f32; 2] {
        // As long as the body is thinner than about seven cells they see a sharp tip as a blunt one, with a pressure that a point
        // does not have. There the pressure further back on the same side counts. On the axis the mirror image helps.
        let longest = 0.2 * self.0.iter().map(|p| p[0]).fold(f32::MIN, f32::max).min(s.grid.n[0] as f32 * s.grid.dx);
        let reach = |inside: f32| (s.grid.dx * (3.5 / (0.5 * inside).to_radians().tan()).max(3.0)).min(longest);
        let tips: Vec<([f32; 2], f32)> = self.tips(75.0).into_iter().filter(|(p, _)| p[1] > s.grid.dx).map(|(p, inside)| (p, reach(inside))).collect();
        let mut sum = [0.0; 2];
        for (p, n, length) in self.pieces(0.5 * s.grid.dx) {
            if p[0] < within.0 || p[0] > within.1 || (round && p[1] <= 0.0) {
                continue;
            }
            let mut q = p;
            for (t, reach) in &tips {
                let d = [q[0] - t[0], q[1] - t[1]];
                let far = d[0].hypot(d[1]).max(1e-9);
                if far < *reach {
                    q = [t[0] + d[0] * reach / far, t[1] + d[1] * reach / far];
                }
            }
            let Some(pressure) = s.on_skin(q[0], q[1], n) else { continue };
            let push = (pressure - 1.0) * length * if round { std::f32::consts::TAU * p[1] } else { 1.0 };
            sum[0] -= push * n[0];
            sum[1] -= push * n[1];
        }
        sum
    }

    /// Distance from the outline, negative inside.
    pub fn distance(&self, x: f32, y: f32) -> f32 {
        let (mut nearest, mut inside) = (f32::MAX, false);
        for [a, b] in self.sides() {
            let (d, q) = ([b[0] - a[0], b[1] - a[1]], [x - a[0], y - a[1]]);
            let t = ((q[0] * d[0] + q[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-20)).clamp(0.0, 1.0);
            nearest = nearest.min((q[0] - t * d[0]).powi(2) + (q[1] - t * d[1]).powi(2));
            if (a[1] > y) != (b[1] > y) && x < a[0] + (y - a[1]) / (b[1] - a[1]) * d[0] {
                inside = !inside;
            }
        }
        if inside { -nearest.sqrt() } else { nearest.sqrt() }
    }
}

/// Of every cell from the nearest of several bodies, in cells, negative inside.
pub fn depths(grid: &Grid, bodies: &[Outline]) -> Vec<f32> {
    let [nx, ny] = grid.n.map(|n| n as usize);
    let row = |j: usize| {
        (0..nx).map(move |i| {
            let (x, y) = ((i as f32 + 0.5) * grid.dx, (j as f32 + 0.5) * grid.dx);
            bodies.iter().map(|b| b.distance(x, y)).fold(1e3 * grid.dx, f32::min) / grid.dx
        })
    };
    (0..ny).into_par_iter().flat_map_iter(row).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_square_from_inside_and_outside() {
        for points in [vec![[1.0, 1.0], [3.0, 1.0], [3.0, 3.0], [1.0, 3.0]], vec![[1.0, 1.0], [1.0, 3.0], [3.0, 3.0], [3.0, 1.0]]] {
            let o = Outline(points);
            assert_eq!(o.distance(2.0, 2.0), -1.0);
            assert_eq!(o.distance(0.0, 2.0), 1.0);
            assert!((o.distance(0.0, 0.0) - 2f32.sqrt()).abs() < 1e-6);
            let pieces = o.pieces(0.5);
            assert_eq!(pieces.len(), 16);
            assert!(o.tips(80.0).is_empty() && o.tips(100.0).len() == 4);
            // Outward everywhere, whichever way around the points go.
            assert!(pieces.iter().all(|(p, n, _)| o.distance(p[0] + 0.1 * n[0], p[1] + 0.1 * n[1]) > 0.0));
        }
        let grid = Grid { n: [4, 4], dx: 1.0 };
        let d = depths(&grid, &[Outline(vec![[1.0, 1.0], [3.0, 1.0], [3.0, 3.0], [1.0, 3.0]])]);
        assert!(d[5] == -0.5 && d[4] == 0.5 && d[0] > 0.5);
    }
}
