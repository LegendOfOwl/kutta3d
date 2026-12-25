//! A square mesh of lines in the oncoming air that the flow carries away and bends. Its points form a
//! ring by age like those of the smoke. `air.wgsl` moves them through the averaged flow, `air_draw.wgsl` draws them.

use crate::{
    Moment,
    gpu::{Card, Draw, Maker, Targets, group},
    view::{AirGrid, Sheets, world_box},
};
use glam::Vec4;
use k3d_geom::types::Domain;
use wgpu::*;

/// How the grid of air is laid out: rows released `fine` apart, in columns that follow each other
/// at the same distance.
#[derive(Clone, Copy, PartialEq, Debug)]
struct Plan {
    cols: u32,
    upright: u32,
    level: u32,
    /// Points per mesh.
    sub: u32,
    /// Distance between points, world units.
    fine: f32,
    /// Cells of flow.
    life: f32,
    /// Lowest y and z of the upright sheet, y and first z of the level one.
    at: Vec4,
}

/// Keeps both sheets with the finest mesh well below a millisecond.
const AIR_POINTS: u32 = 160_000;

impl Plan {
    fn new(a: &AirGrid, d: &Domain) -> Plan {
        let (lo, hi) = world_box(d);
        let mesh = a.spacing.clamp(0.05, 2.0) * d.ref_len.max(1e-6);
        let reach = [lo, hi].map(|p| p.clamp(lo + 1.5 * d.dx, hi - 1.5 * d.dx));
        // Lines at odd multiples of half a mesh about `middle`: none of them runs into the nose.
        let lines = |axis: usize, middle: f32| {
            let k = |v: f32| (v - middle) / mesh - 0.5;
            let (first, last) = (k(reach[0][axis]).ceil(), k(reach[1][axis]).floor());
            ((last - first).max(0.0) as u32 + 1, middle + (first + 0.5) * mesh)
        };
        let (n_up, y0) = lines(1, a.y);
        let (n_level, z0) = lines(2, 0.5 * (lo.z + hi.z));
        let n_time = (d.n[0] as f32 * 1.3 * d.dx / mesh).ceil().max(2.0) as u32;
        let points = |sub: u32| {
            let rows = |n: u32, on: bool| if on { (n - 1) * sub + 1 } else { 0 };
            (n_time * sub, rows(n_up, a.sheets != Sheets::Level), rows(n_level, a.sheets != Sheets::Upright))
        };
        let mut sub = (mesh / (0.5 * d.dx)).round().clamp(4.0, 40.0) as u32;
        while sub > 1 && points(sub).0 * (points(sub).1 + points(sub).2) > AIR_POINTS {
            sub -= 1;
        }
        let (cols, upright, level) = points(sub);
        let inside = |v: f32, axis: usize| v.clamp(reach[0][axis], reach[1][axis]);
        Plan {
            cols,
            upright,
            level,
            sub,
            fine: mesh / sub as f32,
            life: n_time as f32 * mesh / d.dx,
            at: Vec4::new(y0, inside(a.z, 2), inside(a.y, 1), z0),
        }
    }

    fn points(&self) -> u32 {
        self.cols * self.rows()
    }

    fn rows(&self) -> u32 {
        self.upright + self.level
    }

    /// Links of the timelines and of the streak lines.
    fn links(&self) -> u32 {
        let streaks = self.upright.div_ceil(self.sub) + self.level.div_ceil(self.sub);
        self.cols / self.sub * (self.rows() - 1) + streaks * self.cols
    }
}

pub(crate) struct Pipes {
    advect: ComputePipeline,
    lines: RenderPipeline,
    /// The same behind something, faint.
    hidden: RenderPipeline,
    fill: RenderPipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        let draw = |label, vs, fs, compare| {
            m.draw(Draw { shader: "air_draw", group: Some(&m.l.smoke), ..Draw::in_scene(label, vs, fs, (compare, false)) })
        };
        Pipes {
            advect: m.compute("cs_air", "air", &m.l.lines_rw),
            lines: draw("air grid", "vs_air", "fs_air", CompareFunction::Greater),
            hidden: draw("air grid hidden", "vs_air", "fs_air_hidden", CompareFunction::Less),
            fill: draw("air cells", "vs_air_fill", "fs_air_fill", CompareFunction::Greater),
        }
    }
}

pub(crate) struct Layer {
    points: Buffer,
    ro: BindGroup,
    /// `None` asks for a refill.
    plan: Option<Plan>,
    /// Fraction of a life, 0..1.
    clock: f64,
}

/// What one picture has to do.
pub(crate) struct Work {
    pub on: bool,
    plan: Plan,
    /// Cells of flow.
    advance: f32,
}

impl Work {
    pub fn moves(&self) -> bool {
        self.on && self.advance > 0.0
    }
}

impl Layer {
    pub fn new(card: &Card, t: &Targets) -> Layer {
        let usage = BufferUsages::STORAGE | BufferUsages::COPY_DST;
        let points = card.dev.create_buffer(&BufferDescriptor { label: Some("air grid"), size: 64, usage, mapped_at_creation: false });
        Layer { ro: t.sprites(card, &points), points, plan: None, clock: 0.0 }
    }

    /// The targets are new.
    pub fn rebind(&mut self, card: &Card, t: &Targets) {
        self.ro = t.sprites(card, &self.points);
    }

    /// Fill the tunnel anew with the next picture.
    pub fn forget(&mut self) {
        self.plan = None;
    }

    pub fn prepare(&mut self, card: &Card, t: &Targets, m: &Moment, v: &AirGrid) -> Work {
        let on = m.flow && v.on && v.strength > 0.0;
        let plan = Plan::new(v, &m.d);
        let mut work = Work { on, plan, advance: m.advance };
        if !on {
            self.plan = None;
            return work;
        }
        self.clock = (self.clock + (m.advance / plan.life) as f64).fract();
        if self.plan != Some(plan) {
            self.plan = Some(plan);
            work.advance = plan.life;
            let size = plan.points() as u64 * 16;
            if size != self.points.size() {
                let usage = BufferUsages::STORAGE | BufferUsages::COPY_SRC;
                self.points = card.dev.create_buffer(&BufferDescriptor { label: Some("air grid"), size, usage, mapped_at_creation: false });
                self.rebind(card, t);
            }
        }
        work
    }

    pub fn uniforms(&self, w: &Work, v: &AirGrid) -> [Vec4; 4] {
        let Plan { cols, sub, upright, fine, life, at, .. } = w.plan;
        let strength = v.strength.clamp(0.0, 1.0);
        [
            Vec4::new(cols as f32, w.plan.rows() as f32, self.clock as f32, w.advance),
            Vec4::new(fine, sub as f32, life, upright as f32),
            at,
            Vec4::new(strength, 0.16 * strength, 0.0, 0.0),
        ]
    }

    /// `flow`: the averaged one.
    pub fn compute(&self, p: &mut ComputePass, card: &Card, w: &Work, flow: &TextureView) {
        if !w.moves() {
            return;
        }
        let bind = group(&card.dev, &card.l.lines_rw, &[(0, self.points.as_entire_binding()), (1, BindingResource::TextureView(flow))]);
        p.set_pipeline(&card.p.air.advect);
        p.set_bind_group(1, &bind, &[]);
        // Rows of 65536 points, because a dispatch is limited to 65535 groups.
        let n = w.plan.points();
        p.dispatch_workgroups(n.min(65536).div_ceil(64), n.div_ceil(65536), 1);
    }

    pub fn draw(&self, p: &mut RenderPass, pipes: &Pipes, w: &Work) {
        if !w.on {
            return;
        }
        p.set_bind_group(1, &self.ro, &[]);
        p.set_pipeline(&pipes.fill);
        p.draw(0..4, 0..w.plan.cols * (w.plan.rows() - 1));
        for pipe in [&pipes.hidden, &pipes.lines] {
            p.set_pipeline(pipe);
            p.draw(0..4, 0..w.plan.links());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Fields, Renderer, ViewSettings, tests::{domain, gpu}};
    use glam::{Vec3, vec3};
    use k3d_geom::types::Part;

    #[test]
    fn air_grid_is_square_and_within_bounds() {
        for symmetric in [false, true] {
            for (n, dx) in [([320, 120, 100], 0.02), ([720, 260, 200], 0.012), ([40, 20, 20], 0.2)] {
                let d = Domain { n, dx, origin: vec3(-1.5, -1.2, 0.5 * dx), symmetric, ..domain() };
                let (lo, hi) = world_box(&d);
                for sheets in [Sheets::Upright, Sheets::Level, Sheets::Both] {
                    for spacing in [0.08, 0.2, 0.6] {
                        let p = Plan::new(&AirGrid { sheets, spacing, z: 99.0, y: 0.1, ..Default::default() }, &d);
                        let what = format!("{p:?} {n:?}");
                        assert!(p.points() <= AIR_POINTS && p.cols.is_multiple_of(p.sub) && p.sub >= 1, "{what}");
                        // Two columns are as far apart in the wind as two rows are at the start.
                        assert!((p.life * dx / p.cols as f32 / p.fine - 1.0).abs() < 1e-4, "{what}");
                        assert!((p.fine * p.sub as f32 - spacing).abs() < 1e-5, "{what}");
                        assert!(p.at.x > lo.y && p.at.x + p.upright.saturating_sub(1) as f32 * p.fine < hi.y, "{what}");
                        assert!(p.at.w > lo.z && p.at.w + p.level.saturating_sub(1) as f32 * p.fine < hi.z, "{what}");
                        assert!(p.at.y < hi.z && p.at.z > lo.y, "{what}");
                    }
                }
            }
        }
    }

    fn only_air(sheets: Sheets) -> ViewSettings {
        let mut v = ViewSettings::default();
        (v.dye.on, v.vortices.on, v.arrows.show) = (false, false, false);
        (v.air_grid.on, v.air_grid.sheets) = (true, sheets);
        v
    }

    /// Nothing but the wind: the mesh has to arrive downstream as it was released.
    #[test]
    #[ignore = "needs a graphics card"]
    fn air_grid_stays_square_in_a_uniform_stream() {
        let gpu = gpu();
        let d = Domain { n: [240, 80, 40], dx: 0.025, origin: vec3(-1.5, -1.0, 0.0125), symmetric: true, ground: false, ref_len: 1.0 };
        let mut r = Renderer::new(&gpu.dev, &gpu.q);
        gpu.blow(&mut r, d);
        let view = only_air(Sheets::Both);
        let plan = Plan::new(&view.air_grid, &d);
        // The steps of a busy, uneven frame rate, for more than a life of the grid.
        let mut moved = 0.0;
        for k in 0.. {
            let cells = [0.4, 1.6, 0.0, 2.9, 0.72][k % 5];
            gpu.frame(&mut r, &view, &[], cells);
            moved += cells;
            if moved > 1.2 * plan.life {
                break;
            }
        }
        let nodes: Vec<[f32; 4]> = gpu.read(&r.air.points);
        let (lo, mesh) = (world_box(&d).0, view.air_grid.spacing);
        let (mut worst, mut alive) = (0f32, 0);
        for (i, n) in nodes.iter().enumerate().filter(|(_, n)| n[3] > 0.0) {
            let (row, col) = (i as u32 / plan.cols, i as u32 % plan.cols);
            let age = (col as f64 / plan.cols as f64 + r.air.clock).fract() as f32 * plan.life;
            let x = lo.x + (1.5 + age) * d.dx;
            let (y, z) = match row.checked_sub(plan.upright) {
                None => (plan.at.x + row as f32 * plan.fine, plan.at.y),
                Some(k) => (plan.at.z, plan.at.w + k as f32 * plan.fine),
            };
            worst = worst.max(Vec3::new(n[0], n[1], n[2]).distance(vec3(x, y, z)) / mesh);
            alive += 1;
        }
        println!("{alive} of {} points in the tunnel, worst error {:.4} % of the mesh", nodes.len(), 100.0 * worst);
        assert!(alive > nodes.len() * 6 / 10 && worst < 0.01, "{worst}");
    }

    /// Air that passes over a lifting wing arrives at the trailing edge before the air that was
    /// next to it and passes below. How much before follows from the circulation: about CL / 2
    /// chord passages at the surface.
    #[test]
    #[ignore = "needs a graphics card, 30 s"]
    fn upper_air_arrives_first() {
        use k3d_geom::{presets, scene::{BakeCache, DomainParams}};
        let gpu = gpu();
        let scene = presets::get("wing").unwrap();
        for alpha in [4.0, 8.0] {
            let domain = scene.auto_domain(&DomainParams {
                alpha: (alpha, alpha),
                beta: 0.0,
                budget_cells: 6_000_000,
                margin: 1.0,
                symmetric: true,
                ground: false,
                clearance: None,
            });
            let parts: Vec<Part> = scene.build(domain.dx, &mut BakeCache::default());
            let world = scene.transforms(0.0, alpha, 0.0, scene.pivot());
            let visible = vec![true; parts.len()];
            let p = k3d_sim::SimParams { u: 0.08, re: 1e5, ..Default::default() };
            let mut sim = k3d_sim::Solver::new(&gpu.dev, &gpu.q, domain, p);
            sim.set_parts(&parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
            sim.set_transforms(&world, &visible, true);
            sim.reset();
            let mut r = Renderer::new(&gpu.dev, &gpu.q);
            r.set_parts(&parts);
            r.bind_fields(&Fields { domain, macro_view: sim.macro_view(), derived_view: sim.derived_view(), geo: sim.geo_buffer(), shear: Some(sim.shear_buffer()) });
            let mut view = only_air(Sheets::Upright);
            let (lo, hi) = r.bounds(&world, &visible).unwrap();
            view.fit(&domain, lo, hi);
            for _ in 0..(12.0 * domain.ref_len / domain.dx / p.u / 40.0) as u32 {
                sim.run(40);
            }
            let mut force = Vec3::ZERO;
            let mut frames = 0.0;
            for _ in 0..(7.0 * domain.ref_len / domain.dx / p.u / 20.0) as u32 {
                force += sim.run(20).parts.iter().map(|p| p.force).sum::<Vec3>();
                frames += 1.0;
                gpu.frame(&mut r, &view, &world, 20.0 * p.u);
            }
            let cl = force.y / frames / scene.reference().area;

            // The section at the sheet, in the world.
            let z = view.air_grid.z;
            let near = |p: &Vec3| (p.z - z).abs() < 0.12 * domain.ref_len;
            let points: Vec<Vec3> = parts.iter().zip(&world).flat_map(|(p, m)| p.mesh.pos.iter().map(|v| m.transform_point3(*v))).filter(near).collect();
            let edge = *points.iter().max_by(|a, b| a.x.total_cmp(&b.x)).unwrap();
            let nose = points.iter().map(|p| p.x).fold(f32::MAX, f32::min);
            let chord = edge.x - nose;

            let plan = r.air.plan.unwrap();
            let nodes: Vec<Vec4> = gpu.read(&r.air.points);
            // Where every row crosses the plane of the trailing edge, and how old it is there.
            let mut crossings: Vec<(f32, f32)> = vec![];
            for row in nodes.chunks(plan.cols as usize) {
                for k in 0..row.len() {
                    let (a, b) = (row[k], row[(k + 1) % row.len()]);
                    if a.w > 0.0 && b.w > a.w && a.x <= edge.x && b.x > edge.x {
                        let s = (edge.x - a.x) / (b.x - a.x);
                        let passages = (a.w + s * (b.w - a.w) - 1.0) * domain.dx / chord;
                        crossings.push(((a.y + s * (b.y - a.y) - edge.y) / chord, passages));
                    }
                }
            }
            let at = |h: f32| crossings.iter().min_by(|a, b| (a.0 - h).abs().total_cmp(&(b.0 - h).abs())).unwrap().1;
            println!("{alpha} deg, CL {cl:.3}, local chord {chord:.2}, {:.0} cells per chord", chord / domain.dx);
            for h in [0.1, 0.15, 0.2, 0.3, 0.5] {
                println!("  {h:.2} c off the trailing edge: upper line {:.3} chord passages earlier", at(-h) - at(h));
            }
            let lead = at(-0.15) - at(0.15);
            assert!(lead > 0.2 * cl && lead < 1.2 * cl, "{lead} at CL {cl}");
        }
    }
}
