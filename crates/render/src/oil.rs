//! Friction lines: short lines on the bodies along the wall shear, as oil shows them. `oil.wgsl` traces
//! them from the ports of the dye, `oil_draw.wgsl` draws them.

use crate::{
    Moment, dye,
    gpu::{Card, Draw, Maker, group},
    view::Body,
};
use glam::Vec4;
use wgpu::*;

/// Lines on all bodies together, and points on each.
const LINES: u32 = 5000;
const POINTS: u32 = 12;

pub(crate) struct Pipes {
    trace: ComputePipeline,
    draw: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        Pipes {
            trace: m.compute("cs_oil", "oil", &m.l.dye_rw),
            draw: m.draw(Draw {
                shader: "oil_draw",
                group: Some(&m.l.stream),
                ..Draw::in_scene("friction lines", "vs_oil", "fs_oil", (CompareFunction::Greater, false))
            }),
        }
    }
}

#[derive(Default)]
pub(crate) struct Layer {
    /// The points, bound to trace and to draw them; made when first shown.
    lines: Option<(Buffer, BindGroup, BindGroup)>,
}

impl Layer {
    /// Returns whether they are shown.
    pub fn prepare(&mut self, card: &Card, m: &Moment, v: &Body, dye: &dye::Layer, parts: &Buffer) -> bool {
        if !(m.flow && m.shear && v.show && v.friction_lines && dye.has_ports) {
            return false;
        }
        self.lines.get_or_insert_with(|| {
            let points = card.dev.create_buffer(&BufferDescriptor {
                label: Some("friction lines"),
                size: (LINES * POINTS) as u64 * 16,
                usage: BufferUsages::STORAGE | BufferUsages::COPY_SRC,
                mapped_at_creation: false,
            });
            let trace = [(0, points.as_entire_binding()), (1, dye.ports.as_entire_binding()), (2, parts.as_entire_binding())];
            let (rw, ro) = (group(&card.dev, &card.l.dye_rw, &trace), group(&card.dev, &card.l.stream, &[(0, points.as_entire_binding())]));
            (points, rw, ro)
        });
        true
    }

    pub fn compute(&self, p: &mut ComputePass, pipes: &Pipes, on: bool) {
        if let Some((_, rw, _)) = self.lines.as_ref().filter(|_| on) {
            p.set_pipeline(&pipes.trace);
            p.set_bind_group(1, rw, &[]);
            p.dispatch_workgroups(LINES.div_ceil(64), 1, 1);
        }
    }

    pub fn draw(&self, p: &mut RenderPass, pipes: &Pipes, on: bool) {
        if let Some((_, _, ro)) = self.lines.as_ref().filter(|_| on) {
            p.set_pipeline(&pipes.draw);
            p.set_bind_group(1, ro, &[]);
            p.draw(0..4, 0..LINES * POINTS);
        }
    }
}

pub(crate) fn uniform(m: &Moment, friction_range: f32) -> Vec4 {
    Vec4::new(friction_range.max(1e-9), m.shear as u32 as f32, LINES as f32, POINTS as f32)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BodyColor, Fields, Renderer, ViewSettings, tests::gpu};

    /// Friction lines lie on the body, start at the stagnation point and run with the wind.
    #[test]
    #[ignore = "needs a graphics card"]
    fn friction_lines_run_along_the_surface() {
        use k3d_geom::{presets, scene::{BakeCache, DomainParams}};
        let gpu = gpu();
        let scene = presets::get("sphere").unwrap();
        let domain = scene.auto_domain(&DomainParams {
            alpha: (0.0, 0.0), beta: 0.0, budget_cells: 1_000_000, margin: 1.0, symmetric: true, ground: false, clearance: None,
        });
        let parts = scene.build(domain.dx, &mut BakeCache::default());
        let world = scene.transforms(0.0, 0.0, 0.0, scene.pivot());
        // Turbulent walls: attached almost to the rear.
        let p = k3d_sim::SimParams { u: 0.08, re: 1e6, shear: true, ..Default::default() };
        let mut sim = k3d_sim::Solver::new(&gpu.dev, &gpu.q, domain, p);
        sim.set_parts(&parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
        sim.set_transforms(&world, &[true], true);
        for _ in 0..60 {
            sim.run(20);
        }
        let mut r = Renderer::new(&gpu.dev, &gpu.q);
        r.resize(320, 200);
        r.set_parts(&parts);
        let mut view = ViewSettings::default();
        (view.dye.on, view.vortices.on) = (false, false);
        view.body = Body { show: true, color: BodyColor::Friction, friction_lines: true, ..Default::default() };
        let bind = |r: &mut Renderer, sim: &k3d_sim::Solver| {
            r.bind_fields(&Fields { domain, macro_view: sim.macro_view(), derived_view: sim.derived_view(), geo: sim.geo_buffer(), shear: Some(sim.shear_buffer()) });
            gpu.frame(r, &view, &world, 1.0);
        };
        bind(&mut r, &sim);
        let points: Vec<Vec4> = gpu.read(&r.oil.lines.as_ref().unwrap().0);
        let (lo, hi) = r.bounds(&world, &[true]).unwrap();
        let (centre, radius) = (0.5 * (lo + hi), 0.5 * (hi.x - lo.x));
        let (mut lines, mut worst, mut with_wind, mut behind) = (0, 0.0f32, 0, 0);
        for l in points.chunks(POINTS as usize).filter(|l| l.iter().all(|p| p.w > -2.0)) {
            lines += 1;
            worst = l.iter().map(|p| (p.truncate().distance(centre) - radius).abs()).fold(worst, f32::max);
            with_wind += usize::from(l[l.len() - 1].x > l[0].x);
            behind += usize::from(l[0].z < centre.z);
        }
        println!("{lines} whole lines, {:.2} cells off the sphere at most, {with_wind} along the wind, {behind} in the mirrored half", worst / domain.dx);
        assert!(lines > LINES as usize * 7 / 10 && worst < 0.5 * domain.dx, "{lines} {worst}");
        assert!(with_wind * 100 > lines * 90 && (behind * 2).abs_diff(lines) < lines / 10);
        // Without the field nothing is drawn, and nothing breaks.
        sim.set_params(k3d_sim::SimParams { shear: false, ..p });
        bind(&mut r, &sim);
        assert!(!r.has_shear);
    }
}
