//! What a recording will take, told before it is made.

use super::recorder::MOST_CLOUD;
use crate::flow::{
    engine::Engine,
    tape::{PARTICLES, RATE, length},
};
use k3d_render::{cloud_bytes, smoke_particles};
use std::sync::atomic::Ordering;

/// Offered for a recording, million cells.
const GRIDS: [u32; 3] = [8, 20, 30];
/// Longer than this nobody waits without having chosen it, seconds.
const PATIENCE: f32 = 300.0;
/// Pictures cost this share on top of the steps, measured with 30 million cells.
const PICTURES: f32 = 1.05;
/// And with volume smoke this on top of that.
const CLOUD: f32 = 1.07;
/// Share of the tunnel that the smoke fills behind most models.
const USUAL_SHARE: f32 = 0.05;

/// What a recording will take, before it is made.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cost {
    /// None while the speed of the card is unknown.
    pub seconds: Option<f32>,
    pub bytes: u64,
}

/// How much of the tunnel the volume smoke fills.
#[derive(Default)]
pub(in crate::flow::engine) struct Watch {
    share: Option<f32>,
    /// `Engine::draws` when that was looked at.
    at: u64,
}

impl Engine {
    /// Million cells to choose from for a recording; on a small card those of the live flow.
    pub fn tape_grids(&self) -> Vec<u32> {
        let all: Vec<u32> = GRIDS.into_iter().filter(|c| self.tunnel.affords(*c)).collect();
        if all.is_empty() { vec![self.tunnel.million_cells] } else { all }
    }

    /// The finest of them that is done before anybody loses patience.
    pub fn suitable_tape_grid(&self, seconds: f32) -> u32 {
        let all = self.tape_grids();
        let quick = |c: &&u32| self.tape_cost(seconds, **c).seconds.is_none_or(|s| s < PATIENCE);
        *all.iter().rev().find(quick).unwrap_or(&all[0])
    }

    pub fn tape_cost(&self, seconds: f32, million_cells: u32) -> Cost {
        let seconds = length(seconds);
        let particles = self.sim.as_ref().map_or(PARTICLES, |sim| {
            // The longer the tunnel in cells, the more nodes a line has.
            let mut d = *sim.domain();
            d.n[0] = (d.n[0] as f32 * (million_cells as f32 * 1e6 / d.cells() as f32).cbrt()) as u32;
            let (smoke, rake) = self.recorded_lines();
            smoke_particles(&smoke, &rake, &d)
        });
        let moments = (seconds * RATE) as u32 + 1;
        let bytes = u64::from(particles) * 6 * u64::from(moments);
        let (more_bytes, more_time) = if self.records_cloud() { (self.expected_cloud(million_cells, moments), CLOUD) } else { (0, 1.0) };
        let known = self.controller.step_ms().zip(self.sim.as_ref()).map(|(ms, sim)| {
            let d = sim.domain();
            let more = million_cells as f32 * 1e6 / d.cells() as f32;
            let steps = (self.warmup(d) as f64 + self.steps_per_second() * f64::from(seconds)) as f32 * more.cbrt();
            steps * ms * more * PICTURES * more_time * 1e-3
        });
        Cost { seconds: known, bytes: bytes + more_bytes }
    }

    /// What the volume smoke will take, if it fills as much of the tunnel as now. With finer cells it is a little less,
    /// because the blocks at the edge of the smoke are smaller.
    fn expected_cloud(&self, million_cells: u32, moments: u32) -> u64 {
        let more = million_cells as f32 * 1e6 / self.sim.as_ref().map_or(1e6, |s| s.domain().cells() as f32);
        let share = self.watch.share.unwrap_or(USUAL_SHARE) * more.powf(-0.15);
        u64::from(moments) * cloud_bytes(u64::from(million_cells) * 1_000_000, share, MOST_CLOUD / u64::from(moments))
    }

    /// See how much of the tunnel the volume smoke fills, for `tape_cost`. To be called for every picture while somebody thinks
    /// about a recording. Returns whether the first answer is still to come; the flow may stand still meanwhile.
    pub fn watch_smoke(&mut self) -> bool {
        /// Pictures from one look to the next.
        const EVERY: u64 = 60;
        if !self.is_live() || !self.records_cloud() || self.sim.is_none() || self.gone.load(Ordering::Relaxed) {
            return false;
        }
        if let Some(share) = self.render.smoke_share() {
            self.watch.share = Some(share);
        }
        let due = self.watch.share.is_none() || self.draws >= self.watch.at + EVERY;
        if due && !self.render.is_counting() {
            let mut encoder = self.dev.create_command_encoder(&Default::default());
            if self.render.count_smoke(&mut encoder) {
                self.queue.submit([encoder.finish()]);
                self.watch.at = self.draws;
            }
        }
        self.watch.share.is_none()
    }

    /// Nobody thinks about a recording any more.
    pub fn forget_smoke(&mut self) {
        self.watch = Watch::default();
    }
}
