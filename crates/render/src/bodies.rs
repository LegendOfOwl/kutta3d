//! The bodies in the flow: their meshes, where they are, what is painted on them, and the outline of a selected one.

use crate::{
    Frame, Moment, Prepared,
    gpu::{Card, Draw, Maker, OPAQUE, Targets, group},
    view::{Body, BodyColor},
};
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3, Vec4};
use k3d_geom::{
    mesh::{Material, TriMesh},
    types::{MAX_PARTS, Part},
};
use std::sync::Arc;
use wgpu::*;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct PartU {
    m: Mat4,
    /// Linear; w: 1 if visible.
    color: Vec4,
    /// x: 1 = the vertices bring their own colours; y, z: roughness and metalness otherwise.
    look: Vec4,
}

pub(crate) struct PartGpu {
    pub mesh: Arc<TriMesh>,
    buf: Option<Buffer>,
    count: u32,
    /// Corners of its box in its own frame.
    pub bounds: Option<[Vec3; 2]>,
    object: usize,
    color: [f32; 3],
    own_colors: bool,
}

pub(crate) struct Pipes {
    body: RenderPipeline,
    glass: RenderPipeline,
    mask: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        // `RenderVertex`
        let vertex = VertexBufferLayout {
            array_stride: 24,
            step_mode: VertexStepMode::Vertex,
            attributes: &vertex_attr_array![0 => Float32x3, 1 => Snorm16x4, 2 => Unorm8x4],
        };
        let draw = |label, fs, write| Draw {
            group: Some(&m.l.parts),
            vertex: Some(vertex.clone()),
            strip: false,
            ..Draw::in_scene(label, "vs_body", fs, (CompareFunction::Greater, write))
        };
        Pipes {
            body: m.draw(Draw { targets: OPAQUE, ..draw("body", "fs_body", true) }),
            glass: m.draw(draw("glass", "fs_glass", false)),
            mask: m.draw(Draw { targets: &[(TextureFormat::R8Unorm, None)], depth: None, ..draw("mask", "fs_mask", true) }),
        }
    }
}

pub(crate) struct Layer {
    pub parts: Vec<PartGpu>,
    /// One `PartU` for each.
    pub buf: Buffer,
    group: BindGroup,
    /// The surfaces read their catch of particles from here when there is none.
    no_catch: Buffer,
}

fn bind(card: &Card, parts: &Buffer, catch: &Buffer) -> BindGroup {
    group(&card.dev, &card.l.parts, &[(0, parts.as_entire_binding()), (1, catch.as_entire_binding())])
}

impl Layer {
    pub fn new(card: &Card) -> Layer {
        let buffer = |label, size| {
            let usage = BufferUsages::STORAGE | BufferUsages::COPY_DST;
            card.dev.create_buffer(&BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false })
        };
        let buf = buffer("parts", (MAX_PARTS * size_of::<PartU>()) as u64);
        let no_catch = buffer("no catch", 16);
        Layer { parts: vec![], group: bind(card, &buf, &no_catch), buf, no_catch }
    }

    /// `None`: nothing is caught.
    pub fn bind_catch(&mut self, card: &Card, caught: Option<&Buffer>) {
        self.group = bind(card, &self.buf, caught.unwrap_or(&self.no_catch));
    }

    /// Returns whether the meshes are others than before.
    pub fn set(&mut self, card: &Card, parts: &[Part], mut ready: Prepared) -> bool {
        let mut old = std::mem::take(&mut self.parts);
        let before: Vec<Arc<TriMesh>> = old.iter().map(|o| o.mesh.clone()).collect();
        for p in parts.iter().take(MAX_PARTS) {
            let known = old
                .iter()
                .position(|o| Arc::ptr_eq(&o.mesh, &p.mesh))
                .map(|i| old.swap_remove(i));
            let mut g = known.unwrap_or_else(|| {
                let own = ready.iter().position(|r| Arc::ptr_eq(&r.0, &p.mesh)).map(|i| ready.swap_remove(i).1);
                let v = own.unwrap_or_else(|| p.mesh.render_vertices());
                let bytes: &[u8] = bytemuck::cast_slice(&v);
                let fits = !bytes.is_empty() && bytes.len() as u64 <= card.dev.limits().max_buffer_size;
                let buf = fits.then(|| {
                    let b = card.dev.create_buffer(&BufferDescriptor {
                        label: Some(&p.name),
                        size: bytes.len() as u64,
                        usage: BufferUsages::VERTEX | BufferUsages::COPY_DST,
                        mapped_at_creation: false,
                    });
                    card.queue.write_buffer(&b, 0, bytes);
                    b
                });
                let bounds = p.mesh.pos.iter().fold(None, |b: Option<[Vec3; 2]>, v| Some(b.map_or([*v; 2], |[lo, hi]| [lo.min(*v), hi.max(*v)])));
                PartGpu { mesh: p.mesh.clone(), buf, count: v.len() as u32, bounds, object: 0, color: [0.8; 3], own_colors: false }
            });
            g.object = p.object;
            g.color = p.color;
            g.own_colors = p.own_colors && p.mesh.materials.len() > 1;
            self.parts.push(g);
        }
        before.len() != self.parts.len() || before.iter().zip(&self.parts).any(|(a, b)| !Arc::ptr_eq(a, &b.mesh))
    }

    /// World bounds of the visible parts.
    pub fn bounds(&self, world: &[Mat4], visible: &[bool]) -> Option<(Vec3, Vec3)> {
        let mut b: Option<(Vec3, Vec3)> = None;
        for (i, p) in self.parts.iter().enumerate() {
            if !visible.get(i).copied().unwrap_or(true) || p.count == 0 {
                continue;
            }
            let m = world.get(i).copied().unwrap_or(Mat4::IDENTITY);
            for v in &p.mesh.pos {
                let q = m.transform_point3(*v);
                let (lo, hi) = b.get_or_insert((q, q));
                (*lo, *hi) = (lo.min(q), hi.max(q));
            }
        }
        b
    }

    /// Write where the parts are and what they look like. Returns those that are drawn.
    pub fn place(&self, queue: &Queue, f: &Frame) -> Vec<usize> {
        let mut pu = [PartU::zeroed(); MAX_PARTS];
        let mut drawn = vec![];
        for (i, p) in self.parts.iter().enumerate() {
            let m = f.world.get(i).copied().unwrap_or(Mat4::IDENTITY);
            // Part colours are picked on screen, so they are sRGB.
            let color = Vec3::from(p.color.map(|c| c.clamp(0.0, 1.0).powf(2.2)));
            let plain = Material::default();
            let look = Vec4::new(p.own_colors as u32 as f32, plain.rough, plain.metal, f.is_blade(i) as u32 as f32);
            pu[i] = PartU { m, color: color.extend(f.is_visible(i) as u32 as f32), look };
            if f.view.body.show && p.buf.is_some() && f.is_visible(i) {
                drawn.push(i);
            }
        }
        queue.write_buffer(&self.buf, 0, bytemuck::cast_slice(&pu));
        drawn
    }

    /// Whether anything of the selected object can be outlined.
    pub fn has_outline(&self, f: &Frame) -> bool {
        f.selected.is_some_and(|s| self.parts.iter().enumerate().any(|(i, p)| p.object == s && f.is_visible(i)))
    }

    pub fn draw(&self, p: &mut RenderPass, pipes: &Pipes, parts: impl Iterator<Item = usize>) {
        p.set_bind_group(1, &self.group, &[]);
        p.set_pipeline(&pipes.body);
        self.draw_parts(p, parts);
    }

    pub fn draw_glass(&self, p: &mut RenderPass, pipes: &Pipes, parts: impl Iterator<Item = usize>) {
        let mut parts = parts.peekable();
        if parts.peek().is_some() {
            p.set_bind_group(1, &self.group, &[]);
            p.set_pipeline(&pipes.glass);
            self.draw_parts(p, parts);
        }
    }

    fn draw_parts(&self, p: &mut RenderPass, parts: impl Iterator<Item = usize>) {
        for i in parts {
            let part = &self.parts[i];
            if let Some(buf) = &part.buf {
                p.set_vertex_buffer(0, buf.slice(..));
                p.draw(0..part.count, i as u32..i as u32 + 1);
            }
        }
    }

    /// The shape of the selected object, whose edge the last pass draws.
    pub fn mask(&self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, t: &Targets, drawn: &[usize], selected: Option<usize>) {
        let mut p = enc.begin_render_pass(&RenderPassDescriptor {
            label: Some("selection"),
            color_attachments: &[Some(RenderPassColorAttachment {
                view: &t.mask_ms,
                depth_slice: None,
                resolve_target: Some(&t.mask),
                ops: Operations { load: LoadOp::Clear(Color::BLACK), store: StoreOp::Discard },
            })],
            ..Default::default()
        });
        p.set_bind_group(0, globals, &[]);
        p.set_bind_group(1, &self.group, &[]);
        p.set_pipeline(&card.p.bodies.mask);
        self.draw_parts(&mut p, drawn.iter().copied().filter(|i| Some(self.parts[*i].object) == selected));
    }
}

/// Number of what is painted on the surfaces; nothing while there is no field for it. `catch`: there is one of that.
pub(crate) fn paint(m: &Moment, v: &Body, catch: bool) -> f32 {
    match v.color {
        BodyColor::Friction if !m.shear => 0.0,
        BodyColor::Catch if !catch => 0.0,
        c => c as u32 as f32,
    }
}
