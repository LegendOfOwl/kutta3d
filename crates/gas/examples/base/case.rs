//! The blunt cylinder of Herrin and Dutton (AIAA Journal 32, 1994) as cells, body, wind and first air. Lengths in radii, the wind along x,
//! the end at x = 0, times in diameters over the speed of the wind.

use crate::measure::Measured;
use k3d_gas::les::{Axis, Batch, Layer, Les, Scheme, Space, Wind, calm};
use k3d_sim::gpu::Gpu;
use std::time::Instant;

pub struct Case {
    pub mach: f64,
    /// Per diameter.
    pub cells: f64,
    pub scheme: Scheme,
    /// Of the wall layer.
    pub thick: f64,
    pub noise: f32,
    pub seed: u64,
    /// Over the diameter, for the friction on the side; 0: none.
    pub reynolds: f64,
    /// Of the axis against the middle of the cells, in cells.
    pub shift: [f64; 2],
    pub side: f64,
    /// Ends of the fine cells and of the air behind.
    pub fine: f64,
    pub end: f64,
    pub growth: f64,
    pub ahead: f64,
    /// Means start, blocks of them, the end, the eddies at the inlet stop.
    pub settle: f64,
    pub block: f64,
    pub until: f64,
    pub quiet: f64,
}

impl Default for Case {
    fn default() -> Self {
        Case {
            mach: 2.46,
            cells: 60.0,
            scheme: Scheme::default(),
            thick: 3.24 / 31.75,
            noise: 0.04,
            seed: 1,
            reynolds: 0.0,
            // An axis on the corner of a cell prints a cross into the wake.
            shift: [0.19, -0.31],
            side: 5.0,
            fine: 6.0,
            end: 14.0,
            growth: 1.06,
            ahead: 1.0,
            settle: 40.0,
            block: 20.0,
            until: 200.0,
            quiet: 1e9,
        }
    }
}

impl Case {
    pub fn space(&self) -> Space {
        let dx = 2.0 / self.cells;
        // Whole cells on either side, so that the skin lies the same way on every grid.
        let half = (1.3 / dx).ceil() * dx;
        let across = |shift: f64| Axis::stretched(dx, [-half - shift * dx, half - shift * dx], [-self.side, self.side], self.growth);
        Space { axes: [Axis::stretched(dx, [-self.ahead, self.fine], [-self.ahead, self.end], self.growth), across(self.shift[0]), across(self.shift[1])] }
    }

    /// In units of the solver.
    pub fn unit(&self) -> f64 {
        2.0 / self.mach
    }

    pub fn flow(&self, gpu: &Gpu) -> Les {
        let mach = self.mach;
        let layer = Layer { thick: self.thick, noise: self.noise, seed: self.seed };
        let viscosity = if self.reynolds > 0.0 { 2.0 * mach / self.reynolds } else { 0.0 };
        let wind = Wind { layer: Some(layer), viscosity, ..Wind::along_x(mach) };
        let start = |x: [f64; 3]| {
            let r = x[1].hypot(x[2]);
            let still = if r < 1.0 { (x[0] / 6.0).clamp(0.0, 1.0) } else { 1.0 };
            let hot = 1.0 + 0.89 * 0.2 * mach * mach * (1.0 - still * still);
            let mut air = calm([mach * still, 0.0, 0.0]);
            air[4] *= 0.6 + 0.4 * still;
            air[0] = 1.4 * air[4] / hot;
            air
        };
        Les::new(&gpu.device, &gpu.queue, self.space(), self.scheme, wind, &body, &start).unwrap()
    }

    /// Until the end, or until `limit` seconds are over; true at the end. `tell` hears after every batch: time, and what it did.
    pub fn run(&self, les: &mut Les, seen: &mut Measured, limit: f64, mut tell: impl FnMut(f64, &Batch, &Measured)) -> bool {
        let begin = Instant::now();
        let (unit, mut last) = (self.unit(), 0.0);
        let mut done = les.time / unit >= self.until - 1e-6;
        while !done && begin.elapsed().as_secs_f64() < limit {
            let now = les.time / unit;
            les.set_noise(if now >= self.quiet { 0.0 } else { self.noise });
            let averaging = now >= self.settle * (1.0 - 1e-9);
            let past = ((now - self.settle) / self.block + 1e-6).floor();
            let goal = if averaging { self.settle + self.block * (past + 1.0) } else { self.settle }.min(self.until);
            let batch = les.advance(goal * unit, if averaging { 4 } else { 0 }, &seen.slices);
            let now = les.time / unit;
            if averaging {
                seen.add(&batch);
            }
            done = now >= self.until - 1e-6;
            let full = averaging && now >= goal - 1e-6;
            if full {
                seen.end_block(les);
            }
            tell(now, &batch, seen);
            if full {
                // A block that is cut short would be lost.
                let spent = begin.elapsed().as_secs_f64();
                if spent + 1.05 * (spent - last) > limit {
                    break;
                }
                last = spent;
            }
        }
        seen.minutes += begin.elapsed().as_secs_f64() / 60.0;
        done
    }
}

fn body(x: [f64; 3]) -> f64 {
    let (a, b) = (x[1].hypot(x[2]) - 1.0, x[0]);
    if a > 0.0 && b > 0.0 { a.hypot(b) } else { a.max(b) }
}
