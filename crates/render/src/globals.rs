//! The uniform block that all shaders share, `Globals` in `common.wgsl`.

use crate::{Frame, MAX_SPINNERS, Moment, palette};
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec4, vec3};

/// What belongs to one layer stands together, and only that layer fills it.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub(crate) struct Globals {
    pub vp: Mat4,
    pub eye: Vec4,
    pub right: Vec4,
    pub up: Vec4,
    pub fwd: Vec4,
    pub lo: Vec4,
    pub hi: Vec4,
    pub origin: Vec4,
    pub n: Vec4,
    pub res: Vec4,
    pub slices: [Vec4; 3],
    pub rake: [Vec4; 2],
    pub smoke: [Vec4; 2],
    pub stream: Vec4,
    /// `vort`, `vort2` and `cloud`, whose last place belongs to the mean flow.
    pub vortices: [Vec4; 3],
    pub dye: [Vec4; 2],
    pub post: Vec4,
    pub misc: Vec4,
    pub oil: Vec4,
    pub air: [Vec4; 4],
    pub drops: [Vec4; 6],
    pub colors: palette::Uniforms,
    pub wind: Vec4,
    pub spinners: [Vec4; 3 * MAX_SPINNERS],
}

impl Globals {
    /// Camera, box, colours and wind; the rest is left at zero for the layers.
    pub fn new(m: &Moment, f: &Frame, (w, h): (u32, u32)) -> Globals {
        let (w, h) = (w as f32, h as f32);
        let aspect = w / h;
        let (c, d) = (&f.camera, &m.d);
        let half = (c.fov_deg.clamp(5.0, 120.0).to_radians() * 0.5).tan();
        Globals {
            vp: c.view_proj(aspect),
            eye: c.eye().extend(2.0 * half / h),
            right: c.right().extend(half * aspect),
            up: c.up().extend(half),
            fwd: c.forward().extend(c.near()),
            lo: m.lo.extend(d.dx),
            hi: m.hi.extend(m.flow as u32 as f32),
            origin: d.origin.extend(d.symmetric as u32 as f32),
            n: vec3(d.n[0] as f32, d.n[1] as f32, d.n[2] as f32).extend(m.l),
            res: Vec4::new(w, h, 1.0 / w, 1.0 / h),
            colors: f.view.palette.uniforms(),
            wind: Vec4::new(f.wind, f.spinners.len().min(MAX_SPINNERS) as f32, f.view.body.pressure.max(1e-3), 0.0),
            ..Globals::zeroed()
        }
    }
}

/// `swept`: the angles over which the blades leave smoke.
pub(crate) fn spinners(f: &Frame, swept: [f32; MAX_SPINNERS]) -> [Vec4; 3 * MAX_SPINNERS] {
    let mut out = [Vec4::ZERO; 3 * MAX_SPINNERS];
    for ((s, swept), out) in f.spinners.iter().zip(swept).zip(out.chunks_exact_mut(3)) {
        let gap = std::f32::consts::TAU / s.blades.max(1) as f32;
        out.copy_from_slice(&[s.centre.extend(s.radius), s.axis.extend(gap), s.blade.extend(swept)]);
    }
    out
}
