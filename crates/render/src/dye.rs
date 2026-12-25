//! Dye: fine passive grains that seep from ports spread over the surface of the bodies. `dye.wgsl` moves
//! them, `dye_draw.wgsl` sums them in targets of their own, `dye_over.wgsl` lays the sum over the picture.

use crate::{
    Moment,
    gpu::{Card, Draw, HDR, MSAA, Maker, OVER, SUM, TAU, Targets, cleared, group},
    view::Dye,
};
use bytemuck::{Pod, Zeroable};
use glam::{Vec3, Vec4};
use k3d_geom::mesh::TriMesh;
use wgpu::*;

/// Optical depth of one grain at its own size, for a million of them.
const DYE_DEPTH: f32 = 0.32;
/// Half width of a grain in cells.
const DYE_SIZE: f32 = 0.16;
/// See `Renderer::economy`.
const ECONOMY_GRAINS: u32 = 150_000;

/// A point on a body where dye seeps out, in the frame of its part.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Debug)]
struct Port {
    pos: Vec3,
    part: f32,
    n: Vec3,
    pad: f32,
}

/// Many enough to cover a wing evenly, few enough that a port gives a thread.
const DYE_PORTS: usize = 9000;

/// Spread the ports over the surface by area.
fn dye_ports(parts: &[&TriMesh]) -> Vec<Port> {
    // Running total of the area, with the corners of each triangle.
    let mut faces: Vec<(f64, usize, [Vec3; 3])> = vec![];
    let mut area = 0.0;
    for (i, m) in parts.iter().enumerate() {
        for t in &m.tri {
            let c = t.map(|k| m.pos[k as usize]);
            let a = (c[1] - c[0]).cross(c[2] - c[0]).length() as f64;
            if a > 0.0 && a.is_finite() {
                area += a;
                faces.push((area, i, c));
            }
        }
    }
    let mut out = Vec::with_capacity(DYE_PORTS);
    for k in 0..if faces.is_empty() { 0 } else { DYE_PORTS } {
        let at = (k as f64 + 0.5) / DYE_PORTS as f64 * area;
        let (_, part, c) = faces[faces.partition_point(|f| f.0 < at).min(faces.len() - 1)];
        // A low-discrepancy point of the square, folded into the triangle.
        let [mut u, mut v] = [0.754_877_666_246_69, 0.569_840_290_998_05].map(|r: f64| ((k + 1) as f64 * r).fract() as f32);
        if u + v > 1.0 {
            (u, v) = (1.0 - u, 1.0 - v);
        }
        let (e, f) = (c[1] - c[0], c[2] - c[0]);
        out.push(Port { pos: c[0] + e * u + f * v, part: part as f32, n: e.cross(f).normalize_or_zero(), pad: 0.0 });
    }
    out
}

pub(crate) struct Pipes {
    advect: ComputePipeline,
    splat: RenderPipeline,
    over: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        Pipes {
            advect: m.compute("cs_dye", "dye", &m.l.dye_rw),
            splat: m.draw(Draw {
                vs: "vs_dye",
                strip: true,
                ..Draw::full("dye", "dye_draw", "fs_dye", &m.l.dye, &[(HDR, Some(SUM)), (TAU, Some(SUM))])
            }),
            over: m.draw(Draw {
                depth: Some((CompareFunction::Always, false)),
                samples: MSAA,
                ..Draw::full("dye over", "dye_over", "fs_dye_over", &m.l.dye_over, &[(HDR, Some(OVER))])
            }),
        }
    }
}

/// What the grains are bound with besides their own buffers.
#[derive(Clone, Copy)]
pub(crate) struct Around<'a> {
    pub t: &'a Targets,
    /// Where the parts are.
    pub parts: &'a Buffer,
    pub light: &'a TextureView,
}

pub(crate) struct Layer {
    grains: Buffer,
    /// The friction lines start there too.
    pub ports: Buffer,
    pub has_ports: bool,
    rw: BindGroup,
    ro: BindGroup,
    /// Grains and life the dye was filled in with; `None` asks for a refill.
    plan: Option<(u32, f32)>,
    /// Lives gone by, whole and fraction.
    clock: f64,
}

/// What one picture has to do.
pub(crate) struct Work {
    pub on: bool,
    grains: u32,
    /// Cells of flow.
    life: f32,
    advance: f32,
}

fn bind(card: &Card, around: Around, grains: &Buffer, ports: &Buffer) -> (BindGroup, BindGroup) {
    let (dev, l, t) = (&card.dev, &card.l, around.t);
    let view = |v| BindingResource::TextureView(v);
    (
        group(dev, &l.dye_rw, &[(0, grains.as_entire_binding()), (1, ports.as_entire_binding()), (2, around.parts.as_entire_binding())]),
        group(dev, &l.dye, &[(0, grains.as_entire_binding()), (1, view(&t.vol)), (2, view(&t.hit)), (3, view(&t.depth)), (4, view(around.light))]),
    )
}

impl Layer {
    pub fn new(card: &Card, around: Around) -> Layer {
        let buffer = |label, size, usage| card.dev.create_buffer(&BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false });
        let grains = buffer("dye grains", 32, BufferUsages::STORAGE);
        let ports = buffer("dye ports", (DYE_PORTS * size_of::<Port>()) as u64, BufferUsages::STORAGE | BufferUsages::COPY_DST);
        let (rw, ro) = bind(card, around, &grains, &ports);
        Layer { grains, ports, has_ports: false, rw, ro, plan: None, clock: 0.0 }
    }

    /// The targets or the light are new.
    pub fn rebind(&mut self, card: &Card, around: Around) {
        (self.rw, self.ro) = bind(card, around, &self.grains, &self.ports);
    }

    /// Fill the wake anew with the next picture.
    pub fn forget(&mut self) {
        self.plan = None;
    }

    pub fn set_bodies(&mut self, queue: &Queue, meshes: &[&TriMesh]) {
        let ports = dye_ports(meshes);
        self.has_ports = !ports.is_empty();
        queue.write_buffer(&self.ports, 0, bytemuck::cast_slice(&ports));
    }

    pub fn prepare(&mut self, card: &Card, around: Around, m: &Moment, v: &Dye) -> Work {
        let on = m.flow && v.on && v.strength > 0.0 && self.has_ports;
        let grains = v.grains.clamp(50_000, if m.economy { ECONOMY_GRAINS } else { 3_000_000 });
        let life = (m.d.n[0] as f32 * 1.2 * v.length.clamp(0.1, 1.5)).max(8.0);
        let mut work = Work { on, grains, life, advance: m.advance };
        if !on {
            self.plan = None;
            return work;
        }
        self.clock = (self.clock + (m.advance / life) as f64) % 1024.0;
        if self.plan != Some((grains, life)) {
            self.plan = Some((grains, life));
            // A whole life at once fills the wake.
            work.advance = life;
            let size = grains as u64 * 32;
            if size != self.grains.size() {
                let usage = BufferUsages::STORAGE;
                self.grains = card.dev.create_buffer(&BufferDescriptor { label: Some("dye grains"), size, usage, mapped_at_creation: false });
                self.rebind(card, around);
            }
        }
        work
    }

    pub fn uniforms(&self, w: &Work, v: &Dye, dx: f32) -> [Vec4; 2] {
        [
            Vec4::new(w.grains as f32, w.life, self.clock.fract() as f32, w.advance),
            Vec4::new(
                v.strength.clamp(0.0, 4.0) * DYE_DEPTH * 1e6 / w.grains as f32,
                DYE_SIZE * dx,
                v.color as u32 as f32,
                self.clock.floor() as f32,
            ),
        ]
    }

    pub fn compute(&self, p: &mut ComputePass, pipes: &Pipes, w: &Work) {
        if w.on {
            p.set_pipeline(&pipes.advect);
            p.set_bind_group(1, &self.rw, &[]);
            p.dispatch_workgroups(w.grains.div_ceil(64), 1, 1);
        }
    }

    pub fn splat(&self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, t: &Targets, w: &Work) {
        let mut p = enc.begin_render_pass(&RenderPassDescriptor {
            label: Some("dye"),
            color_attachments: &[cleared(&t.dye[0]), cleared(&t.dye[1])],
            ..Default::default()
        });
        p.set_bind_group(0, globals, &[]);
        p.set_bind_group(1, &self.ro, &[]);
        p.set_pipeline(&card.p.dye.splat);
        p.draw(0..4, 0..w.grains);
    }

    pub fn lay_over(&self, p: &mut RenderPass, pipes: &Pipes, w: &Work, t: &Targets) {
        if w.on {
            p.set_pipeline(&pipes.over);
            p.set_bind_group(1, &t.dye_over, &[]);
            p.draw(0..3, 0..1);
        }
    }
}
