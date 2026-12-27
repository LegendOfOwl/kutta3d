//! What the tests of the layers share: a graphics card, and a wind without a solver.

use super::*;

pub(crate) fn domain() -> Domain {
    Domain { n: [320, 120, 100], dx: 0.02, origin: vec3(-1.5, -1.2, 0.01), symmetric: true, ground: false, ref_len: 1.0 }
}

/// The first of five cells that count as near a wall.
pub(crate) const WALL: u64 = 1000;

pub(crate) struct Gpu {
    pub dev: Device,
    pub q: Queue,
}

pub(crate) fn gpu() -> Gpu {
    let inst = Instance::new(InstanceDescriptor::new_without_display_handle());
    let high = RequestAdapterOptions { power_preference: PowerPreference::HighPerformance, ..Default::default() };
    let ad = pollster::block_on(inst.request_adapter(&high)).expect("a graphics card");
    let limits = Renderer::required_limits(&ad).or_better_values_from(&k3d_sim::Solver::required_limits(&ad));
    let desc = DeviceDescriptor { required_limits: limits, ..Default::default() };
    let (dev, q) = pollster::block_on(ad.request_device(&desc)).unwrap();
    Gpu { dev, q }
}

impl Gpu {
    /// Bind a uniform wind without any body.
    pub fn blow(&self, r: &mut Renderer, d: Domain) {
        self.blow_past(r, d, &[]);
    }

    /// The same with cells full of smoke, as at a wall.
    pub fn blow_past(&self, r: &mut Renderer, d: Domain, smoky: &[u64]) {
        let size = Extent3d { width: d.n[0], height: d.n[1], depth_or_array_layers: d.n[2] };
        let usage = TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING | TextureUsages::COPY_DST;
        let wind = self.dev.create_texture(&TextureDescriptor {
            label: None,
            size,
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D3,
            format: TextureFormat::Rgba16Float,
            usage,
            view_formats: &[],
        });
        let cells = (d.n[0] * d.n[1] * d.n[2]) as usize;
        // 1.0 as half floats: velocity (1, 0, 0), Cp 0.
        let texels = [0x3c00u16, 0, 0, 0].repeat(cells);
        let rows = TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(8 * d.n[0]), rows_per_image: Some(d.n[1]) };
        self.q.write_texture(wind.as_image_copy(), bytemuck::cast_slice(&texels), rows, size);
        let still = volume_texture(&self.dev, "still", d.n, usage);
        let usage = BufferUsages::STORAGE | BufferUsages::COPY_DST;
        let geo = self.dev.create_buffer(&BufferDescriptor { label: None, size: 4 * cells as u64, usage, mapped_at_creation: false });
        // 8.0 as a half float: far from any wall.
        self.q.write_buffer(&geo, 0, bytemuck::cast_slice(&vec![0x4800u32; cells]));
        // Two cells off a wall, somewhere.
        self.q.write_buffer(&geo, 4 * WALL, bytemuck::cast_slice(&[0x4000u32; 5]));
        for cell in smoky {
            self.q.write_buffer(&geo, 4 * cell, bytemuck::cast_slice(&[0x3800u32]));
        }
        r.bind_fields(&Fields { domain: d, macro_view: &wind.create_view(&Default::default()), derived_view: &still, geo: &geo, shear: None });
    }

    pub fn frame(&self, r: &mut Renderer, view: &ViewSettings, world: &[Mat4], cells: f32) {
        self.frame_with(r, view, world, cells, DropMotion::default());
    }

    pub fn frame_with(&self, r: &mut Renderer, view: &ViewSettings, world: &[Mat4], cells: f32, drops: DropMotion) {
        let camera = Camera::default();
        let f = Frame { camera, view, world, visible: &[], selected: None, flow_cells: cells, time: 0.0, arrows: &[], friction_range: 0.015, drops, wind: 1.0, spinners: &[] };
        let mut enc = self.dev.create_command_encoder(&Default::default());
        r.render(&mut enc, &f);
        self.q.submit([enc.finish()]);
        self.dev.poll(PollType::wait_indefinitely()).unwrap();
    }

    pub fn read<T: Pod>(&self, from: &Buffer) -> Vec<T> {
        let usage = BufferUsages::MAP_READ | BufferUsages::COPY_DST;
        let buf = self.dev.create_buffer(&BufferDescriptor { label: None, size: from.size(), usage, mapped_at_creation: false });
        let mut enc = self.dev.create_command_encoder(&Default::default());
        enc.copy_buffer_to_buffer(from, 0, &buf, 0, from.size());
        self.q.submit([enc.finish()]);
        buf.map_async(MapMode::Read, .., |r| r.unwrap());
        self.dev.poll(PollType::wait_indefinitely()).unwrap();
        bytemuck::pod_collect_to_vec(&buf.get_mapped_range(..).unwrap()[..])
    }
}

#[test]
fn friction_scale_is_round_and_fits_a_plate() {
    for (re, end) in [(1e5, 0.015), (1e6, 0.01), (1e7, 0.005), (100.0, 0.15)] {
        assert!((friction_range(re) / end - 1.0).abs() < 1e-3, "{re}: {}", friction_range(re));
    }
}
