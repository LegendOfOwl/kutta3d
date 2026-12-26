//! Smoke: filaments of particles from the rake or from the whole inlet. The particles form a ring by
//! age, so a clock says how old each is. `smoke.wgsl` moves them, `smoke_draw.wgsl` draws them.

use crate::{
    Moment, ViewSettings,
    gpu::{Card, Draw, Maker, Targets, group},
    tape,
    view::{Rake, Smoke, SmokeTint},
};
use glam::{Vec3, Vec4};
use k3d_geom::types::Domain;
use wgpu::*;

pub(crate) const MAX_FILAMENTS: u32 = 2048;

/// How the particle budget is spread: filaments * strands * nodes.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Plan {
    filaments: u32,
    strands: u32,
    nodes: u32,
    inlet: bool,
}

impl Plan {
    fn new(s: &Smoke, r: &Rake, d: &Domain) -> Plan {
        let total = s.particles.clamp(10_000, 1_000_000);
        // One node per ~0.9 cells of flow is as smooth as the field itself.
        let ideal = (life(d) / 0.9).ceil().max(16.0) as u32;
        if s.inlet {
            let nodes = ideal.min(total / 16);
            return Plan { filaments: total / nodes, strands: 1, nodes, inlet: true };
        }
        let filaments = r.count.clamp(1, MAX_FILAMENTS);
        let nodes = ideal.min(total / filaments).max(4);
        Plan { filaments, strands: (total / (filaments * nodes)).clamp(1, 48), nodes, inlet: false }
    }

    fn particles(&self) -> u32 {
        self.filaments * self.strands * self.nodes
    }
}

/// How many there will be with these settings.
pub fn particles(s: &Smoke, r: &Rake, d: &Domain) -> u32 {
    Plan::new(s, r, d).particles()
}

/// Life of a smoke particle in cells of flow: the tunnel length plus a
/// reserve for the slow air of the wake.
pub fn life(d: &Domain) -> f32 {
    d.n[0] as f32 * 1.3
}

pub(crate) struct Pipes {
    advect: ComputePipeline,
    draw: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        Pipes {
            advect: m.compute("cs_smoke", "smoke", &m.l.nodes_rw),
            draw: m.draw(Draw {
                shader: "smoke_draw",
                group: Some(&m.l.smoke),
                ..Draw::in_scene("smoke", "vs_smoke", "fs_smoke", (CompareFunction::Greater, false))
            }),
        }
    }
}

pub(crate) struct Layer {
    pub nodes: Buffer,
    rw: BindGroup,
    ro: BindGroup,
    /// `None` asks for a refill.
    plan: Option<Plan>,
    /// Fraction of a smoke life, 0..1. f64: it accumulates for hours.
    pub clock: f64,
}

/// What one picture has to do.
pub(crate) struct Work {
    pub on: bool,
    /// The nodes come from a recording, see tape.rs.
    pub tape: bool,
    plan: Plan,
    /// Cells of flow.
    life: f32,
    advance: f32,
}

impl Work {
    pub fn moves(&self) -> bool {
        self.on && !self.tape && self.advance > 0.0
    }

    pub fn particles(&self) -> u32 {
        self.plan.particles()
    }
}

fn bind(card: &Card, t: &Targets, nodes: &Buffer) -> (BindGroup, BindGroup) {
    (group(&card.dev, &card.l.nodes_rw, &[(0, nodes.as_entire_binding())]), t.sprites(card, nodes))
}

impl Layer {
    pub fn new(card: &Card, t: &Targets) -> Layer {
        let usage = BufferUsages::STORAGE | BufferUsages::COPY_DST;
        let nodes = card.dev.create_buffer(&BufferDescriptor { label: Some("smoke nodes"), size: 64, usage, mapped_at_creation: false });
        let (rw, ro) = bind(card, t, &nodes);
        Layer { nodes, rw, ro, plan: None, clock: 0.0 }
    }

    /// The targets are new.
    pub fn rebind(&mut self, card: &Card, t: &Targets) {
        (self.rw, self.ro) = bind(card, t, &self.nodes);
    }

    /// Fill the tunnel anew with the next picture.
    pub fn forget(&mut self) {
        self.plan = None;
    }

    pub fn prepare(&mut self, card: &Card, t: &Targets, m: &Moment, v: &ViewSettings) -> Work {
        let on = m.flow && v.smoke.on && v.smoke.strength > 0.0;
        let mut work = Work { on, tape: false, plan: Plan::new(&v.smoke, &v.rake, &m.d), life: life(&m.d), advance: m.advance };
        if !on {
            // Stale once the flow moves on without it.
            self.plan = None;
            return work;
        }
        self.clock = (self.clock + (m.advance / work.life) as f64).fract();
        if self.plan != Some(work.plan) {
            self.plan = Some(work.plan);
            // A whole life at once fills the tunnel.
            work.advance = work.life;
            self.make_room(card, t, work.plan.particles() as u64 * 16);
        }
        work
    }

    fn make_room(&mut self, card: &Card, t: &Targets, size: u64) {
        if size > self.nodes.size() || size < self.nodes.size() / 4 {
            let usage = BufferUsages::STORAGE | BufferUsages::COPY_SRC;
            self.nodes = card.dev.create_buffer(&BufferDescriptor { label: Some("smoke nodes"), size, usage, mapped_at_creation: false });
            self.rebind(card, t);
        }
    }

    /// The same for a picture from a recording. The live smoke begins anew afterwards.
    pub fn prepare_tape(&mut self, card: &Card, t: &Targets, m: &Moment, v: &ViewSettings, player: &tape::Player) -> Work {
        let on = m.flow && v.smoke.on && v.smoke.strength > 0.0;
        let work = Work { on, tape: true, plan: Plan::new(&v.smoke, &v.rake, &m.d), life: life(&m.d), advance: player.span() };
        self.plan = None;
        self.clock = player.clock(work.life).rem_euclid(1.0);
        // Behind the nodes stand their speeds.
        self.make_room(card, t, work.plan.particles() as u64 * 32);
        work
    }

    pub fn uniforms(&self, w: &Work, v: &Smoke, l: f32) -> [Vec4; 2] {
        [
            Vec4::new(w.plan.nodes as f32, w.life, self.clock as f32, w.advance),
            Vec4::new(
                v.radius.clamp(1e-4, 1.0) * l,
                v.strength.clamp(0.0, 4.0),
                if w.tape && v.tint != SmokeTint::White { 3.0 } else { v.tint as u32 as f32 },
                (w.on && v.inlet) as u32 as f32,
            ),
        ]
    }

    pub fn compute(&self, p: &mut ComputePass, pipes: &Pipes, w: &Work) {
        if w.moves() {
            p.set_pipeline(&pipes.advect);
            p.set_bind_group(1, &self.rw, &[]);
            p.dispatch_workgroups(w.plan.particles().div_ceil(64), 1, 1);
        }
    }

    pub fn draw(&self, p: &mut RenderPass, pipes: &Pipes, w: &Work) {
        if w.on {
            p.set_pipeline(&pipes.draw);
            p.set_bind_group(1, &self.ro, &[]);
            p.draw(0..4, 0..w.plan.particles());
        }
    }
}

/// Points on the rake where the filaments of the smoke and the streamlines start.
#[derive(Clone, Copy)]
pub(crate) struct Seeds {
    pub pos: Vec3,
    pub rows: u32,
    pub filaments: u32,
    /// Of the smoke, in one filament.
    strands: u32,
}

impl Seeds {
    /// The streamlines start where the smoke does while both are shown.
    pub fn new(m: &Moment, r: &Rake, smoke: &Work) -> Seeds {
        let filaments = if smoke.on { smoke.plan.filaments } else { r.count.clamp(1, MAX_FILAMENTS) };
        Seeds { pos: r.pos.clamp(m.lo + m.d.dx, m.hi - m.d.dx), rows: r.rows.clamp(1, 64).min(filaments), filaments, strands: smoke.plan.strands }
    }

    pub fn uniforms(&self, r: &Rake) -> [Vec4; 2] {
        [self.pos.extend(self.rows as f32), Vec4::new(r.height, r.width, self.filaments as f32, self.strands as f32)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::domain;

    #[test]
    fn particle_budget_is_respected() {
        let d = domain();
        for particles in [10_000, 300_000, 1_000_000] {
            for count in [1, 7, 160, 2048] {
                for inlet in [false, true] {
                    let s = Smoke { particles, inlet, ..Default::default() };
                    let p = Plan::new(&s, &Rake { count, ..Default::default() }, &d);
                    assert!(p.particles() <= particles && p.nodes >= 4 && p.strands >= 1, "{p:?}");
                }
            }
        }
    }
}
