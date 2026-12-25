//! The room around the flow: background, floor, outline of the tunnel, the rake, and the slice planes in it.

use crate::{
    Moment, ViewSettings,
    gpu::{Card, Draw, Dynamic, Maker, OPAQUE},
    smoke::Seeds,
};
use glam::{Vec3, Vec4, vec3};
use wgpu::*;

pub(crate) struct Pipes {
    background: RenderPipeline,
    floor: RenderPipeline,
    slice: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        use CompareFunction::{Always, Greater, GreaterEqual};
        let slice = VertexBufferLayout {
            array_stride: 32,
            step_mode: VertexStepMode::Instance,
            attributes: &vertex_attr_array![0 => Float32x4, 1 => Float32x4],
        };
        Pipes {
            background: m.draw(Draw { strip: false, targets: OPAQUE, ..Draw::in_scene("background", "vs_full", "fs_background", (Always, false)) }),
            floor: m.draw(Draw::in_scene("floor", "vs_floor", "fs_floor", (Greater, false))),
            slice: m.draw(Draw { vertex: Some(slice), ..Draw::in_scene("slice", "vs_slice", "fs_slice", (GreaterEqual, false)) }),
        }
    }
}

pub(crate) struct Layer {
    lines: Dynamic,
    slices: Dynamic,
}

/// What one picture has to do.
pub(crate) struct Work {
    floor: bool,
    lines: u32,
    slices: u32,
}

impl Layer {
    pub fn new(dev: &Device) -> Layer {
        Layer { lines: Dynamic::new(dev, "lines", 4096), slices: Dynamic::new(dev, "slices", 512) }
    }

    /// `rake`: where its wires are, if something starts there.
    pub fn prepare(&mut self, card: &Card, m: &Moment, v: &ViewSettings, rake: Option<&Seeds>, eye: Vec3) -> Work {
        let (lo, hi) = (m.lo, m.hi);
        let (pos, opacity) = ([v.slices.x.pos, v.slices.y.pos, v.slices.z.pos], slice_opacity(m, v));
        let mut lines: Vec<[Vec4; 3]> = vec![];
        if m.flow && v.studio.tunnel {
            box_lines(lo, hi, &mut lines);
        }
        for i in 0..3 {
            // A thin frame shows where a mostly transparent plane is.
            if opacity[i] > 0.0 {
                let (mut a, mut b) = (lo, hi);
                (a[i], b[i]) = (pos[i], pos[i]);
                box_lines(a, b, &mut lines);
            }
        }
        if let Some(seeds) = rake.filter(|_| v.studio.rake) {
            let (r, n) = (&v.rake, seeds.rows);
            for i in 0..n {
                let y = if n > 1 { r.height * (i as f32 / (n - 1) as f32 - 0.5) } else { 0.0 };
                let e = |z: f32| (seeds.pos + vec3(0.0, y, z * (0.5 * r.width + 0.04 * m.l))).clamp(lo, hi);
                lines.push([e(-1.0).extend(1.0), e(1.0).extend(0.0), Vec4::new(0.45, 0.55, 0.66, 0.45)]);
            }
        }
        let mut quads = vec![];
        sort_slices(&pos, &opacity.to_array(), eye, lo, hi, 0, &mut quads);
        Work { floor: v.studio.grid, lines: self.lines.fill(card, &lines), slices: self.slices.fill(card, &quads) }
    }

    pub fn draw_background(&self, p: &mut RenderPass, pipes: &Pipes) {
        p.set_pipeline(&pipes.background);
        p.draw(0..3, 0..1);
    }

    pub fn draw_floor_and_lines(&self, p: &mut RenderPass, card: &Card, w: &Work) {
        if w.floor {
            p.set_pipeline(&card.p.studio.floor);
            p.draw(0..4, 0..1);
        }
        if w.lines > 0 {
            p.set_pipeline(&card.p.overlay.line);
            p.set_vertex_buffer(0, self.lines.buf.slice(..));
            p.draw(0..4, 0..w.lines);
        }
    }

    pub fn draw_slices(&self, p: &mut RenderPass, pipes: &Pipes, w: &Work) {
        if w.slices > 0 {
            p.set_pipeline(&pipes.slice);
            p.set_vertex_buffer(0, self.slices.buf.slice(..));
            p.draw(0..4, 0..w.slices);
        }
    }
}

/// 0 for planes that are not shown.
fn slice_opacity(m: &Moment, v: &ViewSettings) -> Vec3 {
    let s = [&v.slices.x, &v.slices.y, &v.slices.z];
    let on = |i: usize| m.flow && s[i].on && s[i].opacity > 0.0 && s[i].pos > m.lo[i] && s[i].pos < m.hi[i];
    Vec3::from_array([0, 1, 2].map(|i| if on(i) { s[i].opacity.clamp(0.0, 1.0) } else { 0.0 }))
}

/// Places, opacities and fields of the slice planes.
pub(crate) fn slice_uniforms(m: &Moment, v: &ViewSettings) -> [Vec4; 3] {
    let s = [&v.slices.x, &v.slices.y, &v.slices.z];
    [
        Vec3::from_array(s.map(|s| s.pos)).extend(v.slices.contours.clamp(0.0, 1.0)),
        slice_opacity(m, v).extend(v.slices.fade_neutral.clamp(0.0, 1.0)),
        Vec3::from_array(s.map(|s| s.field as u32 as f32)).extend(v.slices.vorticity_range.max(1e-3)),
    ]
}

/// A round grid pitch that suits the size of the scene.
pub(crate) fn floor_pitch(m: &Moment) -> f32 {
    let raw = if m.flow { (m.hi - m.lo).max_element() / 24.0 } else { 0.25 };
    let p = 10f32.powf(raw.log10().floor());
    p * [1.0, 2.5, 5.0, 10.0].into_iter().min_by(|a, b| (a - raw / p).abs().total_cmp(&(b - raw / p).abs())).unwrap()
}

fn box_lines(lo: Vec3, hi: Vec3, out: &mut Vec<[Vec4; 3]>) {
    let color = Vec4::new(0.30, 0.42, 0.56, 0.42);
    for axis in 0..3 {
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        for k in 0..4 {
            let mut a = lo;
            if k & 1 > 0 {
                a[u] = hi[u];
            }
            if k & 2 > 0 {
                a[v] = hi[v];
            }
            let mut b = a;
            b[axis] = hi[axis];
            // A flat box has every edge twice, or as a point.
            let twice = (k & 1 > 0 && lo[u] == hi[u]) || (k & 2 > 0 && lo[v] == hi[v]);
            if a == b || twice {
                continue;
            }
            out.push([a.extend(1.0), b.extend(1.0), color]);
        }
    }
}

/// Split the slice planes at each other and list the pieces back to front.
fn sort_slices(pos: &[f32; 3], op: &[f32; 3], eye: Vec3, lo: Vec3, hi: Vec3, axis: usize, out: &mut Vec<[Vec4; 2]>) {
    if axis == 3 {
        return;
    }
    let next = |lo, hi, out: &mut _| sort_slices(pos, op, eye, lo, hi, axis + 1, out);
    let x = pos[axis];
    if op[axis] <= 0.0 || x <= lo[axis] || x >= hi[axis] {
        return next(lo, hi, out);
    }
    let (mut below, mut above) = (hi, lo);
    below[axis] = x;
    above[axis] = x;
    let quad = [above.extend(axis as f32), below.extend(0.0)];
    if eye[axis] > x {
        next(lo, below, out);
        out.push(quad);
        next(above, hi, out);
    } else {
        next(above, hi, out);
        out.push(quad);
        next(lo, below, out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slices_are_sorted_back_to_front() {
        let (lo, hi) = (Vec3::splat(-1.0), Vec3::splat(1.0));
        for eye in [vec3(5.0, 4.0, 3.0), vec3(-5.0, 0.3, 3.0), vec3(0.2, -0.1, 0.4)] {
            let mut q = vec![];
            sort_slices(&[0.1, 0.0, -0.2], &[1.0; 3], eye, lo, hi, 0, &mut q);
            assert_eq!(q.len(), 7);
            // Some plane must have the later piece on the eye's side (or in
            // it) and the earlier one on the far side (or in it), not both in it.
            let pos = vec3(0.1, 0.0, -0.2);
            let side = |q: &[Vec4; 2], a: usize| {
                let d = ((q[0] + q[1])[a] * 0.5 - pos[a]) * (eye[a] - pos[a]).signum();
                if d.abs() < 1e-6 { 0.0 } else { d.signum() }
            };
            for i in 0..q.len() {
                for j in i + 1..q.len() {
                    let ok = (0..3).any(|a| {
                        let (far, near) = (side(&q[i], a), side(&q[j], a));
                        far <= 0.0 && near >= 0.0 && far != near
                    });
                    assert!(ok, "{i} {j} {eye}");
                }
            }
        }
    }
}
