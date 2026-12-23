//! Headless helpers shared by the examples.
#![allow(dead_code)]

use k3d_render::*;
use std::path::PathBuf;
use wgpu::*;

pub struct Gpu {
    pub dev: Device,
    pub queue: Queue,
    pub name: String,
    stamps: QuerySet,
    resolve: Buffer,
    read: Buffer,
}

impl Gpu {
    /// `limits` joins what the renderer needs with what the caller needs.
    pub fn new(limits: impl Fn(&Adapter, Limits) -> Limits) -> Gpu {
        let mut desc = InstanceDescriptor::new_without_display_handle();
        desc.backends = Backends::VULKAN;
        desc.flags = InstanceFlags::from_env_or_default();
        let inst = Instance::new(desc);
        let ad = pollster::block_on(inst.request_adapter(&RequestAdapterOptions {
            power_preference: PowerPreference::HighPerformance,
            ..Default::default()
        }))
        .expect("no Vulkan adapter");
        let (dev, queue) = pollster::block_on(ad.request_device(&DeviceDescriptor {
            label: None,
            required_features: Renderer::required_features(&ad)
                | Features::TIMESTAMP_QUERY
                | Features::TIMESTAMP_QUERY_INSIDE_ENCODERS,
            required_limits: limits(&ad, Renderer::required_limits(&ad)),
            ..Default::default()
        }))
        .expect("device");
        let b = |usage| dev.create_buffer(&BufferDescriptor { label: None, size: 16, usage, mapped_at_creation: false });
        Gpu {
            stamps: dev.create_query_set(&QuerySetDescriptor { label: None, ty: QueryType::Timestamp, count: 2 }),
            resolve: b(BufferUsages::QUERY_RESOLVE | BufferUsages::COPY_SRC),
            read: b(BufferUsages::MAP_READ | BufferUsages::COPY_DST),
            name: ad.get_info().name,
            dev,
            queue,
        }
    }

    pub fn wait(&self) {
        self.dev.poll(PollType::wait_indefinitely()).unwrap();
    }

    /// Render one frame and return its GPU time in milliseconds.
    pub fn frame(&self, r: &mut Renderer, f: &Frame) -> f32 {
        let mut enc = self.dev.create_command_encoder(&Default::default());
        enc.write_timestamp(&self.stamps, 0);
        r.render(&mut enc, f);
        enc.write_timestamp(&self.stamps, 1);
        enc.resolve_query_set(&self.stamps, 0..2, &self.resolve, 0);
        enc.copy_buffer_to_buffer(&self.resolve, 0, &self.read, 0, 16);
        self.queue.submit([enc.finish()]);
        self.read.map_async(MapMode::Read, .., |r| r.unwrap());
        self.wait();
        let t: Vec<u64> = bytemuck::pod_collect_to_vec(&self.read.get_mapped_range(..).unwrap()[..]);
        self.read.unmap();
        (t[1] - t[0]) as f32 * self.queue.get_timestamp_period() * 1e-6
    }

    pub fn pixels(&self, r: &Renderer) -> (u32, u32, Vec<u8>) {
        let (w, h) = r.size();
        let row = (w * 4).next_multiple_of(256);
        let buf = self.dev.create_buffer(&BufferDescriptor {
            label: None,
            size: (row * h) as u64,
            usage: BufferUsages::MAP_READ | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut enc = self.dev.create_command_encoder(&Default::default());
        enc.copy_texture_to_buffer(
            r.output_texture().as_image_copy(),
            TexelCopyBufferInfo {
                buffer: &buf,
                layout: TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: None },
            },
            Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        );
        self.queue.submit([enc.finish()]);
        buf.map_async(MapMode::Read, .., |r| r.unwrap());
        self.wait();
        let m = buf.get_mapped_range(..).unwrap();
        let px = m.chunks(row as usize).flat_map(|l| l[..w as usize * 4].iter().copied()).collect();
        (w, h, px)
    }

    pub fn save(&self, r: &Renderer, name: &str) {
        let (w, h, px) = self.pixels(r);
        let dir = std::env::var("SHOTS").map(PathBuf::from).unwrap_or_else(|_| "shots".into());
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join(format!("{name}.png"));
        image::save_buffer(&path, &px, w, h, image::ColorType::Rgba8).unwrap();
        println!("  {}", path.display());
    }
}

/// Median GPU time of a few frames.
pub fn median_ms(gpu: &Gpu, r: &mut Renderer, f: &Frame) -> f32 {
    let mut t: Vec<f32> = (0..15).map(|_| gpu.frame(r, f)).collect();
    t.sort_by(f32::total_cmp);
    t[t.len() / 2]
}
