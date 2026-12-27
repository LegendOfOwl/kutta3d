//! Shocks of a flow faster than sound as veils of light, in a box of their own: they reach much farther than the smoke and need fewer cells.
//! `shocks.wgsl` marches through them. They come from a solver or, between two moments, from a recording (tape_cloud.rs).

use crate::{
    Moment,
    gpu::{Card, Draw, HDR, MSAA, Maker, OVER, Targets, group},
    view::Shocks,
};
use bytemuck::{Pod, Zeroable};
use k3d_geom::types::Domain;
use wgpu::*;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct VeilU {
    lo: [f32; 3],
    dx: f32,
    hi: [f32; 3],
    strength: f32,
    /// From the first moment to the second.
    mix: f32,
    /// Whether there is volume smoke that may hide them.
    smoke: f32,
    unused: [f32; 2],
}

pub(crate) struct Pipes {
    veils: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        let targets = &[(HDR, Some(OVER))];
        let draw = Draw { depth: Some((CompareFunction::Always, false)), samples: MSAA, ..Draw::full("shocks", "shocks", "fs_shocks", &m.l.shocks, targets) };
        Pipes { veils: m.draw(draw) }
    }
}

pub(crate) struct Layer {
    domain: Option<Domain>,
    /// From a solver.
    live: Option<TextureView>,
    uniform: Buffer,
    /// 0: they are not shown.
    strength: f32,
    group: Option<BindGroup>,
}

impl Layer {
    pub fn new(card: &Card) -> Layer {
        let usage = BufferUsages::UNIFORM | BufferUsages::COPY_DST;
        let uniform = card.dev.create_buffer(&BufferDescriptor { label: Some("shocks"), size: size_of::<VeilU>() as u64, usage, mapped_at_creation: false });
        Layer { domain: None, live: None, uniform, strength: 0.0, group: None }
    }

    pub fn bind(&mut self, d: Domain, live: Option<TextureView>) {
        (self.domain, self.live) = (Some(d), live);
    }

    pub fn domain(&self) -> Option<Domain> {
        self.domain
    }

    pub fn live(&self) -> Option<(&TextureView, Domain)> {
        self.live.as_ref().zip(self.domain)
    }

    pub fn is_on(&self) -> bool {
        self.strength > 0.0
    }

    pub fn prepare(&mut self, m: &Moment, v: &Shocks) {
        self.strength = if m.flow && v.on && self.domain.is_some() { v.strength.clamp(0.0, 2.0) } else { 0.0 };
    }

    /// `recorded`: two moments and how far it is from the first to the second, instead of the solver.
    pub fn show(&mut self, card: &Card, recorded: Option<([&TextureView; 2], f32)>, t: &Targets, smoke: bool) {
        self.group = None;
        let Some(d) = self.domain.filter(|_| self.is_on()) else { return };
        let Some(([a, b], mix)) = recorded.or(self.live.as_ref().map(|l| ([l, l], 0.0))) else { return };
        let (lo, hi) = d.bounds();
        let all = VeilU { lo: lo.into(), dx: d.dx, hi: hi.into(), strength: self.strength, mix, smoke: f32::from(u8::from(smoke)), unused: [0.0; 2] };
        card.queue.write_buffer(&self.uniform, 0, bytemuck::bytes_of(&all));
        let view = |v| BindingResource::TextureView(v);
        let own = [(0, self.uniform.as_entire_binding()), (1, view(a)), (2, view(b)), (3, view(&t.depth)), (4, view(&t.vol)), (5, view(&t.hit))];
        self.group = Some(group(&card.dev, &card.l.shocks, &own));
    }

    pub fn draw(&self, p: &mut RenderPass, pipes: &Pipes) {
        if let Some(own) = &self.group {
            p.set_pipeline(&pipes.veils);
            p.set_bind_group(1, own, &[]);
            p.draw(0..3, 0..1);
        }
    }
}
