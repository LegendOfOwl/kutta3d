//! What comes back from the card: the flow, sums for means, and all that a later run needs to go on.

use super::{Les, card::Card};
use std::sync::mpsc;
use wgpu::BufferUsages;

impl Card {
    pub fn wait(&self) {
        let _ = self.device.poll(wgpu::PollType::wait_indefinitely());
    }

    /// Fails when the card is lost.
    pub fn map(&self, copy: &wgpu::Buffer) -> Result<Vec<u8>, String> {
        let (tell, heard) = mpsc::channel();
        copy.slice(..).map_async(wgpu::MapMode::Read, move |r| {
            let _ = tell.send(r.is_ok());
        });
        self.wait();
        let silent = || String::from("the card gave nothing back");
        if heard.recv() != Ok(true) {
            return Err(silent());
        }
        Ok(copy.slice(..).get_mapped_range().map_err(|_| silent())?.to_vec())
    }

    pub fn read(&self, from: &wgpu::Buffer, offset: u64, size: u64) -> Vec<u8> {
        self.try_read(from, offset, size).unwrap_or_else(|e| panic!("{e}"))
    }

    pub fn try_read(&self, from: &wgpu::Buffer, offset: u64, size: u64) -> Result<Vec<u8>, String> {
        let usage = BufferUsages::COPY_DST | BufferUsages::MAP_READ;
        let copy = self.device.create_buffer(&wgpu::BufferDescriptor { label: Some("les copy"), size, usage, mapped_at_creation: false });
        let mut encoder = self.device.create_command_encoder(&Default::default());
        encoder.copy_buffer_to_buffer(from, offset, &copy, 0, size);
        self.queue.submit([encoder.finish()]);
        self.map(&copy)
    }
}

impl Les {
    /// The whole flow, conserved quantities, five numbers per cell.
    pub fn state(&self) -> Vec<f32> {
        bytemuck::pod_collect_to_vec(&self.card.read(&self.card.states[0], 0, self.card.states[0].size()))
    }

    /// Share of the limited face states in every cell as the last stage took it, 2 at strong shocks.
    pub fn limited(&self) -> Vec<f32> {
        bytemuck::pod_collect_to_vec(&self.card.read(&self.card.sense, 0, self.card.sense.size()))
    }

    /// What the air pushed on every wall since the last `clear_sums`, less the pressure of the air ahead, as a mean, and the pressure beside it.
    pub fn pushes(&self) -> Result<Vec<[f32; 4]>, String> {
        let all: Vec<[f32; 4]> = bytemuck::pod_collect_to_vec(&self.card.try_read(&self.card.pushed, 0, 16 * self.card.walls.len().max(1) as u64)?);
        Ok(all.into_iter().take(self.card.walls.len()).map(|p| p.map(|v| v / self.summed.max(1) as f32)).collect())
    }

    /// Mass that leaves every cell now through its walls and through the edges of all cells, over the time. Not while sums are gathered.
    pub fn budget(&mut self) -> Vec<[f32; 2]> {
        assert_eq!(self.summed, 0);
        self.write_params();
        let mut encoder = self.card.device.create_command_encoder(&Default::default());
        {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            // As a stage does, without its last part.
            self.card.stages[0][..2].iter().chain([&self.card.gauge]).for_each(|p| p.run(&mut pass));
        }
        self.card.queue.submit([encoder.finish()]);
        let all = bytemuck::pod_collect_to_vec(&self.card.read(&self.card.total, 0, 8 * self.space.cells() as u64));
        self.clear_sums();
        all
    }

    /// What `add_up` gathered, `SUMS` numbers per cell, and how often it did.
    pub fn sums(&self) -> (Vec<f32>, u32) {
        (bytemuck::pod_collect_to_vec(&self.card.read(&self.card.total, 0, self.card.total.size())), self.summed)
    }

    pub fn clear_sums(&mut self) {
        let mut encoder = self.card.device.create_command_encoder(&Default::default());
        encoder.clear_buffer(&self.card.total, 0, None);
        encoder.clear_buffer(&self.card.pushed, 0, None);
        self.card.queue.submit([encoder.finish()]);
        self.summed = 0;
    }

    /// Everything that a later run on the same cells needs to go on.
    pub fn save(&self) -> Vec<u8> {
        let mut all: Vec<u8> = bytemuck::cast_slice(&[self.time, self.steps as f64]).to_vec();
        all.extend(self.card.read(&self.card.clock, 0, 4));
        all.extend(self.card.read(&self.card.states[0], 0, self.card.states[0].size()));
        all
    }

    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        if bytes.len() as u64 != 20 + self.card.states[0].size() {
            return Err("this flow belongs to other cells".into());
        }
        let head: Vec<f64> = bytemuck::pod_collect_to_vec(&bytes[..16]);
        (self.time, self.steps) = (head[0], head[1] as u64);
        self.card.queue.write_buffer(&self.card.clock, 0, &bytes[16..20]);
        for (k, part) in bytes[20..].chunks(1 << 26).enumerate() {
            self.card.queue.write_buffer(&self.card.states[0], (k << 26) as u64, part);
            self.card.queue.submit([]);
        }
        Ok(())
    }
}
