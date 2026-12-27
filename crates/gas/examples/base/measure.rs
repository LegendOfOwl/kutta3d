//! What the flow behind the cylinder is judged by: pressure on the base, the bubble on the axis, shear stress, and how much of the
//! motion goes around the axis in waves.

use k3d_gas::les::{Batch, Les, SUMS, Space, primitive};
use rayon::prelude::*;
use std::f64::consts::TAU;

/// Places along x with a look at the waves around the axis.
pub const STATIONS: [f64; 5] = [0.5, 1.0, 2.0, 3.0, 4.0];
const RADII: usize = 12;
const ANGLES: usize = 64;
const WAVES: usize = 25;
const EACH: usize = RADII * WAVES * 9;

/// Lengths in radii, velocities over the wind.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Wake {
    /// Mean Cp of the base, and of its middle third.
    pub base: f64,
    pub middle: f64,
    /// Where the mean flow on the axis turns from back to forth.
    pub still: f64,
    /// Fastest mean flow back on the axis, and its place.
    pub back: [f64; 2],
    /// Largest -u'v' over U², and its place.
    pub stress: [f64; 2],
}

/// The motion in a slice.
pub struct Motion {
    /// RMS of the three velocities together.
    pub rms: f64,
    /// Share of its energy in the waves m = 0, 1, ... around the axis.
    pub shares: Vec<f64>,
    /// A square cross that stands still in the mean flow: the print of the cells.
    pub cross: f64,
}

impl Motion {
    /// Share of the waves with four and more periods around the axis.
    pub fn fine(&self) -> f64 {
        self.shares[4..].iter().sum()
    }
}

/// All that is gathered over a run.
pub struct Measured {
    space: Space,
    mach: f64,
    rings: usize,
    /// Cells along x whose slices every batch must bring.
    pub slices: Vec<usize>,
    on_base: Vec<usize>,
    circle: Vec<[f64; 2]>,
    /// Sums over blocks for every slice and ring: `SUMS` numbers and the count of cells.
    means: Vec<f64>,
    /// Per station, radius, wave: cosine and sine of three velocities, then their squares.
    waves: Vec<f64>,
    pub blocks: Vec<Wake>,
    pub samples: f64,
    steps: f64,
    helped: [f64; 2],
    pub minutes: f64,
}

impl Measured {
    pub fn new(space: Space, mach: f64) -> Measured {
        let n = space.n();
        let dx = space.axes[0].width(0);
        let base = space.axes[0].find(0.5 * dx);
        let rings = (2.5 / dx) as usize;
        Measured {
            mach,
            rings,
            slices: [base].into_iter().chain(STATIONS.map(|x| space.axes[0].find(x))).collect(),
            on_base: (0..n[1] * n[2]).filter(|i| space.axes[1].centre(i % n[1]).hypot(space.axes[2].centre(i / n[1])) < 1.0).collect(),
            circle: (0..ANGLES).map(|a| (TAU * a as f64 / ANGLES as f64).sin_cos()).map(|(s, c)| [c, s]).collect(),
            means: vec![0.0; n[0] * rings * (SUMS + 1)],
            waves: vec![0.0; STATIONS.len() * EACH],
            blocks: vec![],
            samples: 0.0,
            steps: 0.0,
            helped: [0.0; 2],
            minutes: 0.0,
            space,
        }
    }

    fn cp(&self, pressure: f64) -> f64 {
        (1.4 * pressure - 1.0) / (0.7 * self.mach * self.mach)
    }

    /// Cp of the base at this moment.
    pub fn base_now(&self, batch: &Batch) -> f64 {
        let p = self.on_base.iter().map(|i| f64::from(primitive(&batch.slices[0][5 * i..5 * i + 5])[4])).sum::<f64>() / self.on_base.len() as f64;
        self.cp(p)
    }

    pub fn add(&mut self, batch: &Batch) {
        let (space, circle) = (&self.space, &self.circle);
        self.waves.par_chunks_mut(EACH).zip(&batch.slices[1..]).for_each(|(k, s)| turn(s, space, k, circle));
        self.samples += 1.0;
        self.steps += f64::from(batch.steps);
        self.helped[0] += batch.helped.faces as f64;
        self.helped[1] += batch.helped.cells as f64;
    }

    /// Takes the sums from the card and starts them anew.
    pub fn end_block(&mut self, les: &mut Les) {
        let block = self.by_rings(les);
        les.clear_sums();
        self.blocks.push(self.judge(&block));
        block.iter().zip(&mut self.means).for_each(|(a, b)| *b += a);
    }

    fn by_rings(&self, les: &Les) -> Vec<f64> {
        let (sums, count) = les.sums();
        let [_, ny, nz] = self.space.n();
        let dx = self.space.axes[0].width(0);
        let mut all = vec![0.0; self.means.len()];
        all.par_chunks_mut(self.rings * (SUMS + 1)).enumerate().for_each(|(x, row)| {
            for i in 0..ny * nz {
                let c = [x, i % ny, i / ny];
                let [px, y, z] = self.space.centre(c);
                let r = y.hypot(z);
                let ring = (r / dx) as usize;
                if ring >= self.rings || (px < 0.0 && r < 1.0) {
                    continue;
                }
                let from = SUMS * self.space.place(c);
                let to = ring * (SUMS + 1);
                (0..SUMS).for_each(|q| row[to + q] += f64::from(sums[from + q]) / f64::from(count));
                row[to + SUMS] += 1.0;
            }
        });
        all
    }

    fn mean(&self, means: &[f64], x: usize, ring: usize, q: usize) -> f64 {
        let k = (x * self.rings + ring) * (SUMS + 1);
        means[k + q] / means[k + SUMS].max(1e-9)
    }

    /// Cp of the base over the radius, from the middle on.
    fn over_base(&self, means: &[f64]) -> Vec<f64> {
        (0..self.edge()).map(|r| self.cp(self.mean(means, self.slices[0], r, 3))).collect()
    }

    /// Rings on the base.
    fn edge(&self) -> usize {
        (1.0 / self.space.axes[0].width(0)).round() as usize
    }

    fn judge(&self, means: &[f64]) -> Wake {
        let get = |x: usize, r: usize, q: usize| self.mean(means, x, r, q);
        let (over, base, edge) = (self.over_base(means), self.slices[0], self.edge());
        let weight = |r: usize| r as f64 + 0.5;
        let upto = |end: usize| (0..end).map(|r| over[r] * weight(r)).sum::<f64>() / (0..end).map(weight).sum::<f64>();
        let n = self.space.n()[0];
        let at = |x: usize| self.space.axes[0].centre(x);
        // The last such place: close to the base the flow may turn as well.
        let still = (base..n - 1).rev().find(|x| get(*x, 0, 0) < 0.0).map_or(0.0, |x| {
            let (a, b) = (get(x, 0, 0), get(x + 1, 0, 0));
            at(x) + (at(x + 1) - at(x)) * a / (a - b)
        });
        let largest = |a: [f64; 2], b: [f64; 2]| if b[0] > a[0] { b } else { a };
        let back = (base..n).map(|x| [-get(x, 0, 0) / self.mach, at(x)]).fold([0.0; 2], largest);
        // Not in the shock at the edge.
        let behind = (self.space.axes[0].find(0.5)..n).filter(|x| at(*x) < 6.0);
        let shear = |x: usize, r: usize| [-(get(x, r, 7) - get(x, r, 0) * get(x, r, 1)) / (self.mach * self.mach), at(x)];
        let stress = behind.flat_map(|x| (0..edge).map(move |r| (x, r))).map(|(x, r)| shear(x, r)).fold([0.0; 2], largest);
        Wake { base: upto(edge), middle: upto(edge / 3), still, back, stress }
    }

    /// Over all blocks.
    pub fn wake(&self) -> Wake {
        self.judge(&self.means)
    }

    pub fn motion(&self, station: usize) -> Motion {
        let kept = &self.waves[station * EACH..][..EACH];
        let (mut eddies, mut still) = (vec![0.0; WAVES], vec![0.0; WAVES]);
        for r in 0..RADII {
            for m in 0..WAVES {
                for q in 0..3 {
                    let k = 9 * (r * WAVES + m) + 3 * q;
                    let [a, b, square] = [0, 1, 2].map(|i| kept[k + i] / self.samples);
                    let share = 0.1 * (r + 1) as f64 * if m == 0 { 1.0 } else { 2.0 } / (self.mach * self.mach);
                    eddies[m] += share * (square - a * a - b * b);
                    still[m] += share * (a * a + b * b);
                }
            }
        }
        let whole: f64 = eddies.iter().sum();
        let area = 0.1 * (RADII * (RADII + 1) / 2) as f64;
        Motion { rms: (whole / area).sqrt(), shares: eddies.iter().map(|e| e / whole).collect(), cross: (still[4] / area).sqrt() }
    }

    /// For the pictures.
    pub fn means(&self) -> &[f64] {
        &self.means
    }

    pub fn report(&self) {
        let all = self.wake();
        let spread = |of: fn(&Wake) -> f64| {
            let count = self.blocks.len() as f64;
            let m = self.blocks.iter().map(of).sum::<f64>() / count;
            (self.blocks.iter().map(|b| (of(b) - m).powi(2)).sum::<f64>() / (count - 1.0).max(1.0)).sqrt()
        };
        println!("RESULT {} blocks, {} samples, {:.1} minutes", self.blocks.len(), self.samples, self.minutes);
        println!(
            "  base Cp {:.4} +- {:.4} (middle third {:.4}), stagnation {:.2} +- {:.2} R, reverse {:.3} +- {:.3} U at {:.2} R, stress {:.4} at {:.2} R",
            all.base, spread(|b| b.base), all.middle, all.still, spread(|b| b.still), all.back[0], spread(|b| b.back[0]), all.back[1], all.stress[0], all.stress[1]
        );
        let (over, edge) = (self.over_base(&self.means), self.edge());
        let tenth: Vec<String> = (0..10).map(|k| &over[k * edge / 10..(k + 1) * edge / 10]).map(|v| format!("{:.4}", v.iter().sum::<f64>() / v.len() as f64)).collect();
        println!("  Cp from the middle to the edge: {}", tenth.join(" "));
        println!("  helped a step: {:.1} faces, {:.2} cells", self.helped[0] / 2.0 / self.steps, self.helped[1] / self.steps);
        for (k, x) in STATIONS.iter().enumerate() {
            let m = self.motion(k);
            let shares: Vec<String> = m.shares.iter().take(12).map(|e| format!("{:.1}", 100.0 * e)).collect();
            println!(
                "  x {x} R: rms {:.3} U, m >= 4 {:.0}%, m = 0 {:.0}%, m = 0..11 {} %, standing m = 4 {:.4} U",
                m.rms, 100.0 * m.fine(), 100.0 * m.shares[0], shares.join(" "), m.cross
            );
        }
    }

    /// One row of numbers for a file; `load` takes it back.
    pub fn save(&self) -> Vec<f64> {
        let mut all = vec![self.samples, self.steps, self.helped[0], self.helped[1], self.minutes];
        all.extend(&self.means);
        all.extend(&self.waves);
        all.extend(self.blocks.iter().flat_map(|b| [b.base, b.middle, b.still, b.back[0], b.back[1], b.stress[0], b.stress[1]]));
        all
    }

    pub fn load(&mut self, all: &[f64]) {
        [self.samples, self.steps, self.helped[0], self.helped[1], self.minutes] = std::array::from_fn(|i| all[i]);
        let (means, rest) = all[5..].split_at(self.means.len());
        let (waves, blocks) = rest.split_at(self.waves.len());
        self.means.copy_from_slice(means);
        self.waves.copy_from_slice(waves);
        self.blocks = blocks.chunks_exact(7).map(|b| Wake { base: b[0], middle: b[1], still: b[2], back: [b[3], b[4]], stress: [b[5], b[6]] }).collect();
    }
}

/// Adds the waves around the axis in a slice.
fn turn(slice: &[f32], space: &Space, kept: &mut [f64], waves: &[[f64; 2]]) {
    let ny = space.n()[1];
    for r in 0..RADII {
        let radius = 0.1 * (r + 1) as f64;
        let ring: Vec<[f64; 3]> = (0..ANGLES)
            .map(|a| {
                let (s, c) = (TAU * a as f64 / ANGLES as f64).sin_cos();
                let (y, z) = (space.axes[1].between(radius * c), space.axes[2].between(radius * s));
                let mut v = [0.0; 3];
                for k in 0..4 {
                    let w = [1.0 - y.1, y.1][k & 1] * [1.0 - z.1, z.1][k >> 1];
                    let i = 5 * (y.0 + (k & 1) + ny * (z.0 + (k >> 1)));
                    let air = primitive(&slice[i..i + 5]);
                    (0..3).for_each(|q| v[q] += w * f64::from(air[q + 1]));
                }
                [v[0], v[1] * c + v[2] * s, v[2] * c - v[1] * s]
            })
            .collect();
        for m in 0..WAVES {
            for q in 0..3 {
                let (mut a, mut b) = (0.0, 0.0);
                for (t, v) in ring.iter().enumerate() {
                    let [c, s] = waves[(m * t) % ANGLES];
                    a += c * v[q];
                    b += s * v[q];
                }
                let (a, b) = (a / ANGLES as f64, b / ANGLES as f64);
                let k = 9 * (r * WAVES + m) + 3 * q;
                kept[k] += a;
                kept[k + 1] += b;
                kept[k + 2] += a * a + b * b;
            }
        }
    }
}
