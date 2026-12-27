//! Turbulent flow faster than sound in three directions around any body given by its distance function, calculated first and
//! looked at afterwards. A prototype without a window: `examples/base`, `tests/les.rs`. Finite volumes on cells whose widths change
//! along each axis; face states of third or fifth order, limited ones at shocks and at the body; fluxes HLLC and HLL; eddies smaller than
//! the cells are lost in the fluxes (implicit large eddy simulation). No friction at the wall. Published methods, written anew:
//!
//! * E. F. Toro, M. Spruce, W. Speares, Restoration of the contact surface in the HLL-Riemann solver, Shock Waves 4, 1994.
//! * B. Thornber and others, An improved reconstruction method for compressible flows with low Mach number features, Journal of
//!   Computational Physics 227, 2008.
//! * F. Ducros and others, Large-eddy simulation of the shock/turbulence interaction, Journal of Computational Physics 152, 1999.

mod body;
mod card;
mod fit;
mod readout;
mod sample;
mod setup;
mod space;

pub use body::{Body, Mesh, Skin};
pub use fit::Fit;
pub use sample::{Even, Sampler, Shocks};
pub use setup::{Air, Layer, Order, Scheme, Sensor, Wind, calm, primitive};
pub use space::{Axis, Space, Wall};

use card::{Card, Params};
use std::time::Instant;
use wgpu::BufferUsages;

const G: f64 = crate::GAMMA as f64;
/// No submission shall take longer, in seconds: Windows takes the card away from those that do.
const LONGEST: f64 = 0.12;
/// Numbers per cell in the sums for means.
pub const SUMS: usize = 9;

/// How often something had to be helped, both numbers over all stages.
#[derive(Clone, Copy, Default, PartialEq, Debug)]
pub struct Helped {
    /// Faces that got the means of their cells and HLL; each counts twice, once from either side.
    pub faces: u64,
    /// Cells whose density or pressure would have fallen below the floor.
    pub cells: u64,
}

pub struct Batch {
    pub steps: u32,
    pub seconds: f64,
    pub helped: Helped,
    /// State of the slices asked for, as conserved quantities, five numbers per cell.
    pub slices: Vec<Vec<f32>>,
}

pub struct Les {
    card: Card,
    pub space: Space,
    pub scheme: Scheme,
    /// Lengths over the speed of sound since the start.
    pub time: f64,
    pub steps: u64,
    /// The same number of steps in every submission, so that a run repeats itself exactly; else as many as the card can do.
    pub batch: Option<u32>,
    params: Params,
    summed: u32,
    /// Seconds, measured.
    per_step: f64,
}

impl Les {
    /// Fails where the card cannot hold the cells. `body`: a function that gives the distance to the skin, negative inside, or a `Mesh`. `start`: the air at the start.
    pub fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        space: Space,
        scheme: Scheme,
        wind: Wind,
        body: &dyn Body,
        start: &(dyn Fn([f64; 3]) -> Air + Sync),
    ) -> Result<Les, String> {
        let (card, params) = Card::new(device, queue, &space, &scheme, &wind, body, start)?;
        Ok(Les { card, space, scheme, time: 0.0, steps: 0, batch: None, params, summed: 0, per_step: 0.0 })
    }

    /// Bytes on the card.
    pub fn memory(&self) -> u64 {
        self.card.memory
    }

    /// Faces of free cells that are walls: those with a free cell on the other side as well, and all.
    pub fn walls(&self) -> [usize; 2] {
        [self.card.thin, self.card.walls.len()]
    }

    /// All of these faces, in the order of `pushes`.
    pub fn wall_list(&self) -> &[Wall] {
        &self.card.walls
    }

    /// The line along the wind around which `sums` splits the velocity.
    pub fn set_axis(&mut self, axis: [f64; 2]) {
        self.params.axis = axis.map(|v| v as f32);
    }

    pub fn set_noise(&mut self, noise: f32) {
        self.params.noise = noise;
    }

    fn write_params(&self) {
        let keep: &[f32] = if self.scheme.stages == 2 { &[0.0, 0.5] } else { &[0.0, 0.75, 1.0 / 3.0] };
        for (keep, b) in keep.iter().zip(&self.card.uniforms) {
            self.card.queue.write_buffer(b, 0, bytemuck::bytes_of(&Params { keep: *keep, ..self.params }));
        }
    }

    /// Some steps, no more than the card does in `LONGEST` seconds and none beyond `end`. Adds to the sums and the pushes on the walls after every `sum`th step,
    /// if that is not 0, and brings the slices of cells at these places along x.
    pub fn advance(&mut self, end: f64, sum: u32, slices: &[usize]) -> Batch {
        self.try_advance(end, sum, slices).unwrap_or_else(|e| panic!("{e}"))
    }

    /// The same, for those who can do something about a flow that broke. It cannot go on then.
    pub fn try_advance(&mut self, end: f64, sum: u32, slices: &[usize]) -> Result<Batch, String> {
        // How fast signals are now decides about the next steps.
        self.write_params();
        self.card.queue.write_buffer(&self.card.tally, 0, &[0; 16]);
        let mut encoder = self.card.device.create_command_encoder(&Default::default());
        self.card.hurry.run(&mut encoder.begin_compute_pass(&Default::default()));
        self.card.queue.submit([encoder.finish()]);
        let fastest = f64::from(f32::from_bits(bytemuck::cast_slice::<u8, u32>(&self.card.try_read(&self.card.tally, 8, 4)?)[0]));
        if !(fastest.is_finite() && fastest > 0.0) {
            return Err(format!("the flow is broken after {} steps", self.steps));
        }
        let dt = self.scheme.cfl / fastest;
        let room = if self.per_step > 0.0 { (LONGEST / self.per_step) as u32 } else { 1 };
        let left = ((end - self.time) / dt).ceil().max(1.0);
        // The end is met by shorter steps, not by one very short one.
        let steps = self.batch.unwrap_or(room).clamp(1, 200).min(left as u32);
        let dt = if f64::from(steps) >= left { dt.min((end - self.time) / f64::from(steps)) } else { dt };
        self.params.dt = dt as f32;
        self.write_params();
        self.card.wait();

        let begin = Instant::now();
        let mut encoder = self.card.device.create_command_encoder(&Default::default());
        for k in 1..=steps {
            for (i, stage) in self.card.stages.iter().enumerate() {
                if i == 1 && self.card.stages.len() == 3 {
                    encoder.copy_buffer_to_buffer(&self.card.states[0], 0, &self.card.states[2], 0, self.card.states[0].size());
                }
                let mut pass = encoder.begin_compute_pass(&Default::default());
                let first = self.card.before.iter().filter(|_| i == 0);
                first.chain(stage).for_each(|p| p.run(&mut pass));
            }
            if sum > 0 && (self.steps + u64::from(k)).is_multiple_of(u64::from(sum)) {
                let mut pass = encoder.begin_compute_pass(&Default::default());
                self.card.press.run(&mut pass);
                if self.scheme.means {
                    self.card.add_up.run(&mut pass);
                }
                self.summed += 1;
            }
        }
        let one = 20 * (self.space.n()[1] * self.space.n()[2]) as u64;
        let usage = BufferUsages::COPY_DST | BufferUsages::MAP_READ;
        let copy = self.card.device.create_buffer(&wgpu::BufferDescriptor { label: Some("les slices"), size: 16 + one * slices.len() as u64, usage, mapped_at_creation: false });
        encoder.copy_buffer_to_buffer(&self.card.tally, 0, &copy, 0, 16);
        for (k, x) in slices.iter().enumerate() {
            encoder.copy_buffer_to_buffer(&self.card.states[0], one * *x as u64, &copy, 16 + one * k as u64, one);
        }
        self.card.queue.submit([encoder.finish()]);
        let bytes = self.card.map(&copy)?;
        let seconds = begin.elapsed().as_secs_f64();
        self.per_step = seconds / f64::from(steps);
        self.steps += u64::from(steps);
        self.time += dt * f64::from(steps);
        let tally: Vec<u32> = bytes[..16].chunks_exact(4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect();
        let slices = bytes[16..].chunks_exact(one as usize).map(bytemuck::pod_collect_to_vec).collect();
        Ok(Batch { steps, seconds, helped: Helped { faces: tally[0].into(), cells: tally[1].into() }, slices })
    }
}
