//! The last passes: glow of what is bright, then tone mapping, vignette and the edge of the selection. `post.wgsl`

use crate::{
    gpu::{ADD, BLOOM_LEVELS, Card, Draw, HDR, Maker, OPAQUE, OUT, Targets},
    view::Post,
};
use glam::Vec4;
use wgpu::*;

pub(crate) struct Pipes {
    bright: RenderPipeline,
    down: RenderPipeline,
    up: RenderPipeline,
    last: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        Pipes {
            bright: m.draw(Draw::full("bright", "post", "fs_bright", &m.l.post, OPAQUE)),
            down: m.draw(Draw::full("down", "post", "fs_down", &m.l.post, OPAQUE)),
            up: m.draw(Draw::full("up", "post", "fs_up", &m.l.post, &[(HDR, Some(ADD))])),
            last: m.draw(Draw::full("last", "post", "fs_final", &m.l.last, &[(OUT, None)])),
        }
    }
}

/// `outline`: something is selected.
pub(crate) fn uniform(v: &Post, outline: bool) -> Vec4 {
    Vec4::new(v.exposure.max(0.0), v.bloom.max(0.0), v.vignette.clamp(0.0, 1.0), outline as u32 as f32)
}

pub(crate) fn encode(enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, t: &Targets, bloom: bool) {
    let pipes = &card.p.post;
    let mut pass = |label, pipe: &RenderPipeline, bind: &BindGroup, to: &TextureView, load| {
        let mut p = enc.begin_render_pass(&RenderPassDescriptor {
            label: Some(label),
            color_attachments: &[Some(RenderPassColorAttachment {
                view: to,
                depth_slice: None,
                resolve_target: None,
                ops: Operations { load, store: StoreOp::Store },
            })],
            ..Default::default()
        });
        p.set_bind_group(0, globals, &[]);
        p.set_bind_group(1, bind, &[]);
        p.set_pipeline(pipe);
        p.draw(0..3, 0..1);
    };
    let clear = LoadOp::Clear(Color::BLACK);
    if bloom {
        pass("bloom bright", &pipes.bright, &t.post[0], &t.bloom[0], clear);
        for i in 1..BLOOM_LEVELS {
            pass("bloom down", &pipes.down, &t.post[i], &t.bloom[i], clear);
        }
        for i in (1..BLOOM_LEVELS).rev() {
            pass("bloom up", &pipes.up, &t.post[i + 1], &t.bloom[i - 1], LoadOp::Load);
        }
    }
    pass("final", &pipes.last, &t.last, &t.out, clear);
}
