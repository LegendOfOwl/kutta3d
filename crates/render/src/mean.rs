//! Running average of the flow, for the streamlines traced through it and for the grid of air:
//! lines through one instant of a turbulent wake are kinked and jump. `mean.wgsl` adds to it,
//! `stream_cs.wgsl` traces the streamlines, `stream_draw.wgsl` draws them.

use crate::{
    Moment,
    gpu::{Card, Draw, Maker, group, over_cells, volume_texture},
    smoke::{MAX_FILAMENTS, Seeds},
    view::Streamlines,
};
use glam::{Mat4, Vec4};
use wgpu::*;

/// Points per streamline.
const STREAM_POINTS: u32 = 448;
/// Time over which the streamlines average the flow, in reference lengths of wind.
const MEAN_TIME: f32 = 0.7;
/// The same while the grid of air is shown, whose lines remember every gust they passed through.
const MEAN_TIME_AIR: f32 = 1.5;
/// And while a body moves.
const MEAN_TIME_MOVING: f32 = 0.3;

pub(crate) struct Pipes {
    add: ComputePipeline,
    trace: ComputePipeline,
    draw: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        Pipes {
            add: m.compute("cs_mean", "mean", &m.l.mean_w),
            trace: m.compute("cs_stream", "stream_cs", &m.l.lines_rw),
            draw: m.draw(Draw {
                shader: "stream_draw",
                group: Some(&m.l.stream),
                ..Draw::in_scene("stream", "vs_stream", "fs_stream", (CompareFunction::Greater, true))
            }),
        }
    }
}

/// Two generations of the average.
struct Mean {
    now: usize,
    add: [BindGroup; 2],
    trace: [BindGroup; 2],
    field: [TextureView; 2],
    /// Wind since the start, since the last addition and since a body moved, in reference lengths.
    age: f32,
    owed: f32,
    still: f32,
    world: Vec<Mat4>,
}

impl Mean {
    fn new(card: &Card, n: [u32; 3], points: &Buffer, world: &[Mat4]) -> Mean {
        let (dev, l) = (&card.dev, &card.l);
        let usage = TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING;
        let t = ["mean 0", "mean 1"].map(|label| volume_texture(dev, label, n, usage));
        let v = |i: usize| BindingResource::TextureView(&t[i]);
        Mean {
            now: 0,
            add: [0, 1].map(|i| group(dev, &l.mean_w, &[(0, v(i)), (1, v(1 - i))])),
            trace: [0, 1].map(|i| group(dev, &l.lines_rw, &[(0, points.as_entire_binding()), (1, v(i))])),
            age: 0.0,
            owed: 0.0,
            still: 0.0,
            world: world.to_vec(),
            field: t.clone(),
        }
    }

    /// Share of the present flow that the average takes on with this picture, 0 for none.
    fn blend(&mut self, m: &Moment, air: bool, world: &[Mat4]) -> f32 {
        let way = |cells: f32| cells * m.d.dx / m.l;
        self.age += way(m.advance);
        self.owed += way(m.advance);
        self.still += way(m.advance);
        if m.advance > 0.0 && self.world != world {
            world.clone_into(&mut self.world);
            self.still = 0.0;
        }
        // Around a moving body an old average would show where it has been.
        let time = match air {
            true if self.still < MEAN_TIME_MOVING => MEAN_TIME_MOVING,
            true => MEAN_TIME_AIR,
            false => MEAN_TIME,
        };
        // Not more often than the grid needs it: this pass goes over all cells.
        if self.owed <= 0.0 || (air && self.owed < way(1.0)) {
            return 0.0;
        }
        // A young average weighs everything it has seen alike.
        let blend = (1.0 - (-self.owed / time).exp()).max(if air { self.owed / self.age } else { 0.0 });
        self.owed = 0.0;
        blend
    }
}

pub(crate) struct Layer {
    /// Only while something is shown that needs it.
    mean: Option<Mean>,
    /// Of the streamlines.
    points: Buffer,
    ro: BindGroup,
    /// Distance the free stream has moved, in reference lengths.
    travelled: f64,
}

/// What one picture has to do.
pub(crate) struct Work {
    /// Whether streamlines are shown.
    pub on: bool,
    /// Share of the present flow that the average takes on.
    pub blend: f32,
}

impl Layer {
    pub fn new(card: &Card) -> Layer {
        let points = card.dev.create_buffer(&BufferDescriptor {
            label: Some("streamline points"),
            size: (MAX_FILAMENTS * STREAM_POINTS * 16) as u64,
            usage: BufferUsages::STORAGE | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let ro = group(&card.dev, &card.l.stream, &[(0, points.as_entire_binding())]);
        Layer { mean: None, points, ro, travelled: 0.0 }
    }

    /// Start the average anew with the next picture.
    pub fn forget(&mut self) {
        self.mean = None;
    }

    /// `air`: the grid of air is shown. `world` places the bodies that disturb the average when they move.
    pub fn prepare(&mut self, card: &Card, m: &Moment, v: &Streamlines, air: bool, world: &[Mat4]) -> Work {
        self.travelled = (self.travelled + (m.advance * m.d.dx / m.l) as f64) % 9000.0;
        let on = m.flow && v.on;
        let mut blend = 0.0;
        if !on && !air {
            self.mean = None;
        } else if let Some(mean) = &mut self.mean {
            blend = mean.blend(m, air, world);
        } else {
            self.mean = Some(Mean::new(card, m.d.n, &self.points, world));
            blend = 1.0;
        }
        Work { on, blend }
    }

    pub fn uniform(&self, v: &Streamlines, l: f32) -> Vec4 {
        Vec4::new(STREAM_POINTS as f32, v.radius.clamp(1e-4, 1.0) * l, v.pulse.clamp(0.0, 1.0), self.travelled as f32)
    }

    pub fn compute(&mut self, p: &mut ComputePass, pipes: &Pipes, m: &Moment, w: &Work, seeds: &Seeds) {
        let Some(mean) = &mut self.mean else { return };
        if w.blend > 0.0 {
            p.set_pipeline(&pipes.add);
            p.set_bind_group(1, &mean.add[mean.now], &[]);
            over_cells(p, m.d.n);
            mean.now ^= 1;
        }
        if w.on {
            p.set_pipeline(&pipes.trace);
            p.set_bind_group(1, &mean.trace[mean.now], &[]);
            p.dispatch_workgroups(seeds.filaments.div_ceil(8), 1, 1);
        }
    }

    /// The average, once `compute` has brought it up to date.
    pub fn field(&self) -> Option<&TextureView> {
        self.mean.as_ref().map(|m| &m.field[m.now])
    }

    pub fn draw(&self, p: &mut RenderPass, pipes: &Pipes, w: &Work, seeds: &Seeds) {
        if w.on {
            p.set_pipeline(&pipes.draw);
            p.set_bind_group(1, &self.ro, &[]);
            p.draw(0..4, 0..seeds.filaments * STREAM_POINTS);
        }
    }
}
