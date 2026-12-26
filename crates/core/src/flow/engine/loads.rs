//! The forces that come back from the solver a few frames later, and their averages.

use super::Engine;
use crate::text::Message;
use glam::{Vec3, Vec4};
use k3d_sim::Loads;

/// A batch of steps on its way through the GPU.
pub(super) struct Batch {
    pub(super) last_step: u64,
    /// Flow time at its end, chord passages since the reset.
    pub(super) time: f64,
    pub(super) steps: u32,
}

impl Engine {
    pub(super) fn read_loads(&mut self, frame_ms: f32) {
        let Some(loads) = self.sim.as_mut().and_then(|s| s.poll()) else { return };
        #[cfg(test)]
        self.last_discs.clone_from(&loads.discs);
        if loads.unstable {
            self.go_live();
            self.reset();
            self.error = Some(Message::new(
                "Akış kararsızlaştı ve yeniden başlatıldı. Giriş hızını düşürmeyi deneyin.",
                "The flow became unstable and was restarted. Try a lower inlet speed.",
            ));
            return;
        }
        let now = self.coefficients(&loads);
        self.note_loads(loads.step, now.x, now.y);
        while self.batches.front().is_some_and(|b| b.last_step < loads.step) {
            self.batches.pop_front();
        }
        // Taken out, because a paused solver keeps reporting the same step.
        let Some(batch) = self.batches.pop_front_if(|b| b.last_step == loads.step) else { return };
        if self.ran_last_frame {
            // The other flow takes as long, and both have to fit in the frame.
            let flows = if self.is_paired() { 2.0 } else { 1.0 };
            self.controller.observe(loads.gpu_ms.map(|ms| ms * flows), frame_ms, batch.steps);
        }
        if loads.step > self.stale_until {
            let dt = batch.time - self.last_sample_time;
            self.last_sample_time = batch.time;
            let weight = self.metrics.sample(now, dt, self.alpha);
            self.average_span_load(&loads, weight);
            self.average_drag_parts(&loads, weight);
        }
    }

    fn coefficients(&self, loads: &Loads) -> Vec4 {
        let Some(r) = self.reference else { return Vec4::NAN };
        let force: Vec3 = loads.parts.iter().map(|p| p.force).sum();
        let moment_z: f32 = loads.parts.iter().map(|p| p.moment.z).sum();
        let wet: f32 = loads.parts.iter().map(|p| p.wet).sum();
        let reversed: f32 = loads.parts.iter().map(|p| p.reversed).sum();
        // Moments about +z are nose down.
        Vec4::new(force.y / r.area, force.x / r.area, -moment_z / (r.area * r.chord), reversed / wet.max(1.0))
    }

    fn average_drag_parts(&mut self, loads: &Loads, weight: f32) {
        let friction: f32 = loads.parts.iter().map(|p| p.friction.x).sum();
        let Some(r) = self.reference.filter(|_| self.split_drag && friction != 0.0) else {
            self.drag_parts = None;
            return;
        };
        let new = [loads.parts.iter().map(|p| p.pressure.x).sum::<f32>() / r.area, friction / r.area];
        let old = self.drag_parts.unwrap_or(new);
        self.drag_parts = Some([0, 1].map(|i| old[i] + weight * (new[i] - old[i])));
    }

    fn average_span_load(&mut self, loads: &Loads, weight: f32) {
        let Some(sim) = &self.sim else { return };
        let d = sim.domain();
        if self.span_load.len() != loads.span.len() {
            self.span_load = (0..loads.span.len()).map(|k| [d.origin.z + k as f32 * d.dx, loads.span[k].y]).collect();
        }
        for (average, force) in self.span_load.iter_mut().zip(&loads.span) {
            average[1] += weight * (force.y - average[1]);
        }
    }
}
