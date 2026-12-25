//! Thin graphics over the model, laid out on the processor for every picture: force arrows, the results of
//! the fast analysis, the path of a followed particle.

use crate::{
    Arrow, Camera, Frame, InkVertex, Overlay, SheetVertex, Stroke, Track, TrackPoint,
    gpu::{Card, Draw, Dynamic, Maker, OPAQUE},
};
use glam::{Vec3, Vec4, vec3};
use wgpu::*;

pub(crate) struct Pipes {
    arrow: RenderPipeline,
    /// The same behind something, faint; so with the others.
    arrow_ghost: RenderPipeline,
    sheet: RenderPipeline,
    ink: RenderPipeline,
    ink_hidden: RenderPipeline,
    /// The studio draws its lines with it too.
    pub line: RenderPipeline,
    line_hidden: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        use CompareFunction::{Greater, Less};
        let corners = |array_stride, attributes| Some(VertexBufferLayout { array_stride, step_mode: VertexStepMode::Vertex, attributes });
        let arrow_attr = vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x3];
        let arrow = Draw { vertex: corners(36, &arrow_attr), strip: false, ..Draw::in_scene("arrow", "vs_arrow", "fs_arrow", (Greater, true)) };
        let sheet_attr = vertex_attr_array![0 => Float32x3, 1 => Float32x2, 2 => Float32x3];
        let sheet = Draw { vertex: corners(size_of::<SheetVertex>() as u64, &sheet_attr), strip: false, ..Draw::in_scene("sheet", "vs_sheet", "fs_sheet", (Greater, true)) };
        let ink_attr = vertex_attr_array![0 => Float32x3, 1 => Float32x4];
        let ink = |label, fs, compare| {
            m.draw(Draw { vertex: corners(size_of::<InkVertex>() as u64, &ink_attr), strip: false, ..Draw::in_scene(label, "vs_ink", fs, (compare, false)) })
        };
        let line_attr = vertex_attr_array![0 => Float32x4, 1 => Float32x4, 2 => Float32x4];
        let line = |label, fs, compare| {
            let vertex = VertexBufferLayout { array_stride: 48, step_mode: VertexStepMode::Instance, attributes: &line_attr };
            m.draw(Draw { vertex: Some(vertex), ..Draw::in_scene(label, "vs_line", fs, (compare, false)) })
        };
        Pipes {
            arrow: m.draw(Draw { targets: OPAQUE, ..arrow.clone() }),
            arrow_ghost: m.draw(Draw { label: "arrow ghost", fs: "fs_arrow_ghost", depth: Some((Less, false)), ..arrow }),
            sheet: m.draw(Draw { targets: OPAQUE, ..sheet }),
            ink: ink("ink", "fs_ink", Greater),
            ink_hidden: ink("ink hidden", "fs_ink_hidden", Less),
            line: line("line", "fs_line", Greater),
            line_hidden: line("line hidden", "fs_line_hidden", Less),
        }
    }
}

pub(crate) struct Layer {
    overlay: Option<Overlay>,
    arrows: Dynamic,
    /// Filled when the overlay is set, unlike the others.
    sheet: (Dynamic, u32),
    ink: Dynamic,
    strokes: Dynamic,
}

/// How many vertices or lines one picture has.
pub(crate) struct Work {
    arrows: u32,
    ink: u32,
    strokes: u32,
}

impl Layer {
    pub fn new(dev: &Device) -> Layer {
        Layer {
            overlay: None,
            arrows: Dynamic::new(dev, "arrows", 65536),
            sheet: (Dynamic::new(dev, "analysis sheet", 256), 0),
            ink: Dynamic::new(dev, "analysis fill", 256),
            strokes: Dynamic::new(dev, "analysis lines", 256),
        }
    }

    pub fn set(&mut self, card: &Card, overlay: Option<Overlay>) {
        if let Some(o) = &overlay {
            self.sheet.1 = self.sheet.0.fill(card, &o.sheet);
        }
        self.overlay = overlay;
    }

    /// Parts drawn as glass, so that the sheet inside shows.
    pub fn is_glass(&self, part: usize) -> bool {
        self.overlay.as_ref().is_some_and(|o| o.glass.get(part) == Some(&true))
    }

    /// Widths and heads depend on the camera, so these are laid out for every picture.
    pub fn prepare(&mut self, card: &Card, f: &Frame, height: f32, track: Option<&Track>) -> Work {
        let c = &f.camera;
        let mut arrows = vec![];
        if f.view.arrows.show {
            for a in f.arrows {
                arrow_mesh(a, c, height, f.view.arrows.size.clamp(0.1, 10.0), &mut arrows);
            }
        }
        let (mut ink, mut strokes) = (vec![], vec![]);
        if let Some(o) = &self.overlay {
            ink.extend_from_slice(&o.fill);
            stroke_mesh(&o.strokes, c, height, &mut ink, &mut strokes);
        }
        if let Some(t) = track {
            let ways = [(&t.air, TRACK_COLORS[1]), (&t.heavy, TRACK_COLORS[0])].map(|(way, color)| track_strokes(way, color));
            stroke_mesh(&ways.concat(), c, height, &mut ink, &mut strokes);
        }
        Work { arrows: self.arrows.fill(card, &arrows), ink: self.ink.fill(card, &ink), strokes: self.strokes.fill(card, &strokes) }
    }

    pub fn draw_sheet(&self, p: &mut RenderPass, pipes: &Pipes) {
        if self.overlay.is_some() && self.sheet.1 > 0 {
            p.set_pipeline(&pipes.sheet);
            p.set_vertex_buffer(0, self.sheet.0.buf.slice(..));
            p.draw(0..self.sheet.1, 0..1);
        }
    }

    pub fn draw_arrows(&self, p: &mut RenderPass, pipes: &Pipes, w: &Work) {
        self.draw_arrows_with(p, &pipes.arrow, w);
    }

    /// Those parts of the arrows that are inside or behind something.
    pub fn draw_hidden_arrows(&self, p: &mut RenderPass, pipes: &Pipes, w: &Work) {
        self.draw_arrows_with(p, &pipes.arrow_ghost, w);
    }

    fn draw_arrows_with(&self, p: &mut RenderPass, pipe: &RenderPipeline, w: &Work) {
        if w.arrows > 0 {
            p.set_pipeline(pipe);
            p.set_vertex_buffer(0, self.arrows.buf.slice(..));
            p.draw(0..w.arrows, 0..1);
        }
    }

    pub fn draw_ink(&self, p: &mut RenderPass, pipes: &Pipes, w: &Work) {
        if w.ink > 0 {
            p.set_vertex_buffer(0, self.ink.buf.slice(..));
            for pipe in [&pipes.ink_hidden, &pipes.ink] {
                p.set_pipeline(pipe);
                p.draw(0..w.ink, 0..1);
            }
        }
        if w.strokes > 0 {
            p.set_vertex_buffer(0, self.strokes.buf.slice(..));
            for pipe in [&pipes.line_hidden, &pipes.line] {
                p.set_pipeline(pipe);
                p.draw(0..4, 0..w.strokes);
            }
        }
    }
}

/// Lines for the line pipeline and flat arrow heads that face the camera.
fn stroke_mesh(strokes: &[Stroke], c: &Camera, height: f32, ink: &mut Vec<InkVertex>, lines: &mut Vec<[Vec4; 3]>) {
    let scale = height.max(300.0) / 900.0;
    let eye = c.eye();
    // The main lines get a dark edge first, without which they drown in bright smoke.
    let edges = strokes.iter().filter(|s| s.width >= 1.6).map(|s| {
        let grown = (s.to - s.from).normalize_or_zero() * if s.head { c.pixel_size(s.to, height.max(300.0)) * scale * 2.0 } else { 0.0 };
        Stroke { to: s.to + grown, color: [0.02, 0.03, 0.05, 0.5 * s.color[3]], width: s.width + 2.4, ..*s }
    });
    for s in edges.collect::<Vec<_>>().iter().chain(strokes) {
        let d = s.to - s.from;
        let len = d.length();
        if !len.is_finite() || len <= 0.0 {
            continue;
        }
        let mut end = s.to;
        if s.head {
            let px = c.pixel_size(s.to, height.max(300.0)) * scale;
            let side = d.cross(eye - s.to).normalize_or_zero();
            let head = (px * (7.0 + 2.2 * s.width)).min(0.6 * len);
            end = s.to - d * (head / len);
            let half = side * head * 0.32;
            ink.extend([s.to, end + half, end - half].map(|pos| InkVertex { pos, color: s.color }));
        }
        let [r, g, b, a] = s.color;
        let linear = |v: f32| if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) };
        lines.push([s.from.extend(s.width * scale), end.extend(0.0), Vec4::new(linear(r), linear(g), linear(b), a)]);
    }
}

/// Colours of the followed particle and of the air released with it, sRGB.
pub const TRACK_COLORS: [[f32; 3]; 2] = [[1.0, 0.76, 0.30], [0.42, 0.80, 1.0]];

/// A followed path as strokes of a length that shows no joints, with a head where it is now.
fn track_strokes(way: &[TrackPoint], [r, g, b]: [f32; 3]) -> Vec<Stroke> {
    let step = way.len().div_ceil(200).max(1);
    let mut points: Vec<Vec3> = way.iter().step_by(step).map(|p| p.pos).collect();
    points.extend(way.last().map(|p| p.pos));
    points.dedup();
    let n = points.len().saturating_sub(1);
    let line = |(i, w): (usize, &[Vec3])| Stroke { from: w[0], to: w[1], color: [r, g, b, 1.0], width: 2.0, head: i + 1 == n };
    points.windows(2).enumerate().map(line).collect()
}

/// Shaft and head as triangles (position, normal, colour), about as thick on
/// screen at any distance.
fn arrow_mesh(a: &Arrow, c: &Camera, height: f32, size: f32, out: &mut Vec<[f32; 9]>) {
    let d = a.to - a.from;
    let len = d.length();
    let px = c.pixel_size(a.from, height.max(300.0));
    if !len.is_finite() || len < px {
        return;
    }
    let x = d / len;
    let y = x.any_orthonormal_vector();
    let z = x.cross(y);
    let r = (px * 2.6 * height.max(300.0) / 900.0 * size).min(len * 0.12);
    let head = (r * 7.0).min(len * 0.5);
    // (distance along, radius, normal along, normal outward)
    let hn = vec3(2.6 * r, head, 0.0).normalize();
    let profile = [
        [(0.0, 0.0, -1.0, 0.0), (0.0, r, -1.0, 0.0)],
        [(0.0, r, 0.0, 1.0), (len - head, r, 0.0, 1.0)],
        [(len - head, r, -1.0, 0.0), (len - head, 2.6 * r, -1.0, 0.0)],
        [(len - head, 2.6 * r, hn.x, hn.y), (len, 0.0, hn.x, hn.y)],
    ];
    const N: usize = 20;
    for i in 0..N {
        let dir = [i, i + 1].map(|k| {
            let (s, c) = (std::f32::consts::TAU * k as f32 / N as f32).sin_cos();
            y * c + z * s
        });
        let vert = |p: (f32, f32, f32, f32), d: Vec3| {
            let (q, n) = (a.from + x * p.0 + d * p.1, x * p.2 + d * p.3);
            [q.x, q.y, q.z, n.x, n.y, n.z, a.color[0], a.color[1], a.color[2]]
        };
        for [p, q] in profile {
            let (v00, v01, v10, v11) = (vert(p, dir[0]), vert(p, dir[1]), vert(q, dir[0]), vert(q, dir[1]));
            out.extend([v00, v10, v11, v00, v11, v01]);
        }
    }
}
