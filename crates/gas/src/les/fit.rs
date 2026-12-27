//! Cells for a body of triangles: narrow where the skin stands across an axis, behind a blunt end and in its wake, wider elsewhere.

use super::{Axis, Mesh, Space, body::cross};

/// What the cells should do. Lengths in those of the body, the wind along x.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Fit {
    /// Diameter, or what else counts as the size across the wind.
    pub across: f64,
    /// Narrowest cells per `across`.
    pub cells: f64,
    pub mach: f64,
    /// How far the narrow cells go on behind the body, over `across`.
    pub wake: f64,
    /// Of the middle of the body against the corner of a cell, in cells. On a corner the cells print a cross into the wake.
    pub shift: [f64; 2],
}

/// The widest cells on the body, over the narrowest.
const WIDE: f64 = 3.0;
/// A skin that leans by this much against an axis gets the narrowest cells along it.
const LEAN: f64 = 0.25;
/// Growth from cell to cell on the body and away from it.
const NEAR: f64 = 0.05;
const FAR: f64 = 0.08;
/// Places for the wanted width along an axis.
const PLACES: usize = 4000;

impl Fit {
    pub fn space(&self, body: &Mesh) -> Space {
        let all: Vec<([f64; 3], [f64; 3], [f64; 3])> = body
            .triangles()
            .iter()
            .map(|t| {
                let edge = |f: fn(f64, f64) -> f64| [0, 1, 2].map(|a| f(f(t[0][a], t[1][a]), t[2][a]));
                (edge(f64::min), edge(f64::max), cross(t).map(|v| 0.5 * v))
            })
            .collect();
        let (lo, hi) = all.iter().fold(([f64::MAX; 3], [f64::MIN; 3]), |(lo, hi), t| (std::array::from_fn(|a| lo[a].min(t.0[a])), std::array::from_fn(|a| hi[a].max(t.1[a]))));
        let dx = self.across / self.cells;
        let size = |n: &[f64; 3]| n.iter().map(|v| v * v).sum::<f64>().sqrt();
        // The blunt end: where most of the skin that looks downstream lies.
        let mut ends: Vec<(f64, f64)> = all.iter().filter(|t| t.2[0] > 0.7 * size(&t.2)).map(|t| (0.5 * (t.0[0] + t.1[0]), t.2[0])).collect();
        ends.sort_by(|a, b| a.0.total_cmp(&b.0));
        let within = |x: f64| ends.iter().filter(|e| (e.0 - x).abs() < 0.05 * self.across).map(|e| e.1).sum::<f64>();
        let blunt = ends.iter().map(|e| (e.0, within(e.0))).max_by(|a, b| a.1.total_cmp(&b.1)).filter(|e| e.1 > 0.03 * self.across * self.across);
        let end = blunt.map_or(hi[0], |e| e.0);
        let slow = (self.mach * self.mach - 1.0).sqrt().max(0.5);
        // What a side throws back shall not meet the body again.
        let side = (0.6 * (hi[0] - lo[0] + self.wake * self.across) / slow).max(2.0 * self.across);
        let axes = [0, 1, 2].map(|a| {
            let (from, to) = if a == 0 { (lo[0] - 0.6 * self.across, end.max(hi[0]) + (self.wake + 3.0) * self.across) } else { (lo[a] - side, hi[a] + side) };
            let step = (to - from) / PLACES as f64;
            let place = |x: f64| (((x - from) / step) as usize).min(PLACES - 1);
            // Skin that stands across the axis, and all skin, by place.
            let (mut across, mut whole) = (vec![0.0; PLACES], vec![0.0; PLACES]);
            for (l, h, n) in &all {
                let (i, j) = (place(l[a]), place(h[a]));
                for k in i..=j {
                    across[k] += n[a].abs() / (j - i + 1) as f64;
                    whole[k] += size(n) / (j - i + 1) as f64;
                }
            }
            // Across the wind what looks downstream makes the wake.
            let behind = all.iter().filter(|t| t.2[0] > 0.3 * size(&t.2)).fold((f64::MAX, f64::MIN), |(l, h), t| (l.min(t.0[a]), h.max(t.1[a])));
            let narrow = |x: f64| match a {
                0 => x > end - 0.1 * self.across && x < end + self.wake * self.across,
                _ => blunt.is_some() && x > behind.0 - 0.15 * self.across && x < behind.1 + 0.15 * self.across,
            };
            let mut wanted: Vec<f64> = (0..PLACES)
                .map(|k| {
                    let x = from + (k as f64 + 0.5) * step;
                    let lean = if whole[k] > 0.0 { across[k] / whole[k] } else { 0.0 };
                    if narrow(x) {
                        dx
                    } else if x > lo[a] - dx && x < hi[a] + dx {
                        dx * (LEAN / lean.max(1e-9)).clamp(1.0, WIDE)
                    } else {
                        f64::MAX
                    }
                })
                .collect();
            // No cell much wider than the one beside it.
            let grow = |k: usize| {
                let x = from + (k as f64 + 0.5) * step;
                step * if x > lo[a] && x < hi[a] { NEAR } else { FAR }
            };
            (1..PLACES).for_each(|k| wanted[k] = wanted[k].min(wanted[k - 1] + grow(k)));
            (0..PLACES - 1).rev().for_each(|k| wanted[k] = wanted[k].min(wanted[k + 1] + grow(k)));
            // Counted in cells from the lower end.
            let mut count = vec![0.0];
            wanted.iter().for_each(|w| count.push(count[count.len() - 1] + step / w));
            let at = |x: f64| {
                let k = place(x);
                count[k] + (x - from - k as f64 * step) / wanted[k]
            };
            // The blunt end lies between two cells, the middle a little beside a corner.
            let first = if a == 0 { at(end).fract() } else { (at(0.5 * (lo[a] + hi[a])) + self.shift[a - 1]).rem_euclid(1.0) };
            let faces = (0..).map(|i| first + f64::from(i)).take_while(|c| *c <= count[PLACES]).map(|c| {
                let k = count.partition_point(|v| *v <= c).clamp(1, PLACES) - 1;
                from + step * k as f64 + (c - count[k]) * wanted[k]
            });
            Axis(faces.collect())
        });
        Space { axes }
    }

    /// The finest cells that a budget of them allows, no finer than those of `self`.
    pub fn within(mut self, body: &Mesh, budget: usize) -> Result<(Fit, Space), String> {
        const LEAST: f64 = 16.0;
        let space = self.space(body);
        if space.cells() <= budget {
            return Ok((self, space));
        }
        let (mut low, mut high) = (LEAST, self.cells.max(LEAST));
        self.cells = LEAST;
        let least = self.space(body).cells();
        if least > budget {
            return Err(format!("this body needs {:.1} million cells for {LEAST} across it, {:.1} are allowed", least as f64 / 1e6, budget as f64 / 1e6));
        }
        while high - low > 0.5 {
            self.cells = 0.5 * (low + high);
            if self.space(body).cells() <= budget { low = self.cells } else { high = self.cells }
        }
        self.cells = low;
        let space = self.space(body);
        Ok((self, space))
    }
}
