//! Body and flow in the even box as the renderer wants them.

use glam::{Mat4, Vec3};
use k3d_geom::{
    scene::Scene,
    sdf,
    types::{Domain, Part},
};
use k3d_render::{Camera, DropMotion, Fields, Frame, Renderer, ViewSettings};
use rayon::prelude::*;
use wgpu::*;

/// Beyond this many cells the distance to a body is of no interest, as in the tunnel.
const FAR: f32 = 8.0;

pub(super) struct Stage {
    pub device: Device,
    pub queue: Queue,
    pub render: Renderer,
    pub domain: Domain,
    pub parts: Vec<Part>,
    pub world: Vec<Mat4>,
    /// Of the parts: whether the solver knows them.
    solid: Vec<bool>,
    /// See `Fields::geo`.
    pub geo: Buffer,
}

impl Stage {
    /// Nothing is seen before `bind`. `render`: a new one, perhaps the twin of another.
    pub fn new((device, queue, mut render): (&Device, &Queue, Renderer), domain: Domain, scene: &Scene, parts: Vec<Part>, world: Vec<Mat4>) -> Stage {
        let solid: Vec<bool> = parts.iter().map(|p| scene.objects[p.object].visible && scene.objects[p.object].shape.is_solid()).collect();
        let words = distances(&domain, &parts, &world, &solid);
        let usage = BufferUsages::STORAGE | BufferUsages::COPY_DST;
        let geo = device.create_buffer(&BufferDescriptor { label: Some("fast geo"), size: 4 * words.len() as u64, usage, mapped_at_creation: false });
        queue.write_buffer(&geo, 0, bytemuck::cast_slice(&words));
        render.set_parts(&parts);
        render.take_smoke_of_flow();
        Stage { device: device.clone(), queue: queue.clone(), render, domain, parts, world, solid, geo }
    }

    /// Velocity over that of the wind with the pressure, and the rotation with the smoke.
    pub fn bind(&mut self, field: &TextureView, rotation: &TextureView) {
        self.render.bind_fields(&Fields { domain: self.domain, macro_view: field, derived_view: rotation, geo: &self.geo, shear: None });
    }

    /// `cells` that the wind moved since the last picture.
    pub fn draw(&mut self, encoder: &mut CommandEncoder, view: &ViewSettings, camera: Camera, cells: f32) {
        let frame = Frame {
            camera,
            view,
            world: &self.world,
            visible: &self.solid,
            selected: None,
            flow_cells: cells,
            time: 0.0,
            arrows: &[],
            friction_range: 1.0,
            drops: DropMotion::default(),
            wind: 1.0,
            spinners: &[],
        };
        self.render.render(encoder, &frame);
    }

    /// Of the skin in the wind.
    pub fn area(&self) -> f32 {
        let parts = self.parts.iter().zip(&self.world).zip(&self.solid);
        parts.filter(|(_, solid)| **solid).map(|((p, m), _)| p.mesh.area() * m.x_axis.truncate().length_squared()).sum()
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        self.render.bounds(&self.world, &self.solid).unwrap_or((Vec3::splat(-1.0), Vec3::ONE))
    }
}

impl Stage {
    /// The bodies and the first of their wake in view, from a direction in radians.
    pub fn look_from(&self, yaw: f32, pitch: f32) -> Camera {
        let (lo, hi) = self.bounds();
        let (w, h) = self.render.size();
        let mut camera = Camera { yaw, pitch, ..Default::default() };
        camera.frame(lo, hi + Vec3::X * 0.22 * (hi.x - lo.x), w as f32 / h as f32);
        camera
    }
}

/// Distance to the nearest body in cells as half a float, and its part above that.
fn distances(d: &Domain, parts: &[Part], world: &[Mat4], solid: &[bool]) -> Vec<u32> {
    let [nx, ny, _] = d.n.map(|n| n as usize);
    let mut words = vec![u32::from(half(FAR)); d.cells() as usize];
    let near: Vec<_> = parts
        .iter()
        .zip(world)
        .map(|(part, m)| {
            let scale = m.x_axis.truncate().length();
            let s = &part.sdf;
            let size = Vec3::from_array(s.dims.map(|n| (n - 1) as f32)) * s.vox;
            let corners = (0..8).map(|k| m.transform_point3(s.origin + size * Vec3::from_array([0, 1, 2].map(|a| (k >> a & 1) as f32))));
            let (lo, hi) = corners.fold((Vec3::MAX, Vec3::MIN), |(lo, hi), p| (lo.min(p), hi.max(p)));
            (m.inverse(), scale / d.dx, d.to_cell(lo), d.to_cell(hi))
        })
        .collect();
    words.par_chunks_mut(nx * ny).enumerate().for_each(|(z, slice)| {
        for (id, (part, (inverse, scale, lo, hi))) in parts.iter().zip(&near).enumerate() {
            if !solid[id] || (z as f32) < lo.z || z as f32 > hi.z {
                continue;
            }
            let range = |lo: f32, hi: f32, n: usize| lo.ceil().max(0.0) as usize..((hi.floor() + 1.0).max(0.0) as usize).min(n);
            for y in range(lo.y, hi.y, ny) {
                for x in range(lo.x, hi.x, nx) {
                    let here = d.to_world(Vec3::new(x as f32, y as f32, z as f32));
                    let own = sdf::sample(&part.sdf, inverse.transform_point3(here));
                    if own >= 0.999 * part.sdf.band {
                        continue;
                    }
                    let own = (own * scale).clamp(-FAR, FAR);
                    let word = &mut slice[x + nx * y];
                    if own < full(*word as u16) {
                        *word = u32::from(half(own)) | (id as u32) << 16;
                    }
                }
            }
        }
    });
    words
}

/// The nearest half float to a value between -8 and 8.
fn half(v: f32) -> u16 {
    let bits = v.to_bits();
    let sign = (bits >> 16 & 0x8000) as u16;
    let size = v.abs();
    if size < 6.1e-5 {
        return sign;
    }
    // Exponent and the upper ten bits of the fraction, rounded.
    let rounded = (size.to_bits() + 0x1000) >> 13;
    sign | (rounded - (112 << 10)) as u16
}

fn full(h: u16) -> f32 {
    if h & 0x7fff == 0 {
        return 0.0;
    }
    f32::from_bits(u32::from(h & 0x8000) << 16 | (u32::from(h & 0x7fff) + (112 << 10)) << 13)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn halves_come_back() {
        for v in [0.0, 1.0, -1.0, 8.0, -8.0, 0.3333, -2.75, 7.999, 0.01] {
            assert!((full(half(v)) - v).abs() <= 5e-4 * v.abs(), "{v}: {}", full(half(v)));
        }
        assert_eq!((half(1.0), half(-2.0), half(8.0)), (0x3c00, 0xc000, 0x4800));
    }
}
