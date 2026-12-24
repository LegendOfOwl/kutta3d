//! Checks the particles with weight:
//!
//!     cargo run --release -p k3d-render --example catch
//!
//! 1. How fast each kind falls in still air, from the drag law alone.
//! 2. Catch efficiency of a cylinder and of a sphere against the Stokes number. The reference is worked
//!    out here: particles with Stokes drag in the exact potential flow, the way that just touches the body
//!    found by halving. Beside it the fits to the curves of Langmuir and Blodgett (1946) as they are usually
//!    quoted; K = Stokes number on the radius:
//!      cylinder  E = K / (K + pi/2)  for K > 1.1,  0.466 (log10 8K)^2  for 1/8 < K <= 1.1
//!      sphere    E = K^2 / (K + 1/2)^2  for K > 0.2
//!    Measured are the particles of the renderer, once in the same potential flow put on the grid and once
//!    in that of the solver.
//! 3. How often the sign of the helicity differs from the sense of rotation about the wind (`helicity`).

mod common;

use common::*;
use glam::{Mat4, Vec3, vec3};
use k3d_geom::scene::{BakeCache, DomainParams};
use k3d_geom::{presets, types::Domain};
use k3d_render::*;
use k3d_sim::{SimParams, Solver};
use wgpu::*;

/// Velocity of the potential flow around a body of radius 1 at the origin, along and across the wind.
fn potential(sphere: bool, x: f64, y: f64) -> (f64, f64) {
    let r2 = (x * x + y * y).max(0.25);
    if sphere {
        let (r3, r5) = (r2.powf(1.5), r2.powf(2.5));
        (1.0 + 0.5 / r3 - 1.5 * x * x / r5, -1.5 * x * y / r5)
    } else {
        (1.0 - (x * x - y * y) / (r2 * r2), -2.0 * x * y / (r2 * r2))
    }
}

/// Whether a particle that starts far upstream at the height `y` strikes. `re` is its Reynolds number at slip U.
fn strikes(sphere: bool, k: f64, re: f32, start: f64, mut y: f64) -> bool {
    let (mut x, mut u, mut v) = (start, 1.0, 0.0);
    while x < 1.0 {
        let near = ((x * x + y * y).sqrt() - 1.0).max(0.0);
        let h = (0.02 * near).clamp(0.0004, 0.02);
        let (a, b) = potential(sphere, x + 0.5 * h * u, y + 0.5 * h * v);
        let slip = re * ((a - u).powi(2) + (b - v).powi(2)).sqrt() as f32;
        let rate = f64::from(drag_factor(slip)) / k;
        let mean = -(-rate * h).exp_m1() / (rate * h);
        x += (a + (u - a) * mean) * h;
        y += (b + (v - b) * mean) * h;
        (u, v) = (a + (u - a) * (1.0 - rate * h * mean), b + (v - b) * (1.0 - rate * h * mean));
        if x * x + y * y <= 1.0 {
            return true;
        }
    }
    false
}

/// Share of the frontal area whose particles strike.
fn reference(sphere: bool, k: f64, re: f32, start: f64) -> f64 {
    let (mut low, mut high) = (0.0, 1.0);
    if !strikes(sphere, k, re, start, 1e-6) {
        return 0.0;
    }
    for _ in 0..22 {
        let y = 0.5 * (low + high);
        if strikes(sphere, k, re, start, y) { low = y } else { high = y }
    }
    if sphere { low * low } else { low }
}

fn langmuir_blodgett(sphere: bool, k: f64) -> f64 {
    match sphere {
        true if k > 0.2 => (k / (k + 0.5)).powi(2),
        false if k > 1.1 => k / (k + std::f64::consts::FRAC_PI_2),
        false if k > 0.125 => 0.466 * (8.0 * k).log10().powi(2),
        _ => f64::NAN,
    }
}

fn half(v: f32) -> u16 {
    let bits = v.to_bits();
    let (sign, e, m) = ((bits >> 16) & 0x8000, ((bits >> 23) & 255) as i32 - 112, bits & 0x7f_ffff);
    if e <= 0 { sign as u16 } else { ((sign | ((e as u32) << 10) | (m >> 13)) + ((m >> 12) & 1)) as u16 }
}

struct Tunnel {
    sim: Solver,
    domain: Domain,
    world: Vec<Mat4>,
    radius: f32,
    centre: Vec3,
    render: Renderer,
    exact: TextureView,
}

fn tunnel(gpu: &Gpu, sphere: bool, million: f32) -> Tunnel {
    let scene = presets::get(if sphere { "sphere" } else { "cylinder" }).unwrap();
    let domain = scene.auto_domain(&DomainParams {
        alpha: (0.0, 0.0),
        beta: 0.0,
        budget_cells: (million * 1e6) as u64,
        margin: 2.0,
        symmetric: true,
        ground: false,
        clearance: None,
    });
    let parts = scene.build(domain.dx, &mut BakeCache::default());
    let world = scene.transforms(0.0, 0.0, 0.0, scene.pivot());
    let p = SimParams { u: 0.08, re: 1e5, turbulence: 0.0, ..Default::default() };
    let mut sim = Solver::new(&gpu.dev, &gpu.queue, domain, p);
    sim.set_parts(&parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
    sim.set_transforms(&world, &[true], true);
    for _ in 0..(16.0 * domain.ref_len / domain.dx / p.u / 40.0) as u32 {
        sim.run(40);
    }
    let mut render = Renderer::new(&gpu.dev, &gpu.queue);
    render.resize(320, 200);
    render.set_parts(&parts);
    let (lo, hi) = render.bounds(&world, &[true]).unwrap();
    let (centre, radius) = (0.5 * (lo + hi), 0.5 * (hi.y - lo.y));

    let [nx, ny, nz] = domain.n;
    let size = Extent3d { width: nx, height: ny, depth_or_array_layers: nz };
    let exact = gpu.dev.create_texture(&TextureDescriptor {
        label: None,
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: TextureDimension::D3,
        format: TextureFormat::Rgba16Float,
        usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST,
        view_formats: &[],
    });
    let mut texels: Vec<u16> = Vec::with_capacity((nx * ny * nz * 4) as usize);
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let q = (domain.origin + domain.dx * vec3(i as f32, j as f32, k as f32) - centre) / radius;
                let across = if sphere { q.y.hypot(q.z) } else { q.y };
                let (u, v) = potential(sphere, f64::from(q.x), f64::from(across));
                let v = v as f32 / if sphere { across.max(1e-6) } else { 1.0 };
                let vel = if sphere { [u as f32, v * q.y, v * q.z] } else { [u as f32, v, 0.0] };
                texels.extend(vel.map(half));
                texels.push(0);
            }
        }
    }
    let rows = TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(8 * nx), rows_per_image: Some(ny) };
    gpu.queue.write_texture(exact.as_image_copy(), bytemuck::cast_slice(&texels), rows, size);
    Tunnel { sim, domain, world, radius, centre, render, exact: exact.create_view(&Default::default()) }
}

impl Tunnel {
    /// Catch efficiency over some lengths of wind.
    fn measure(&mut self, gpu: &Gpu, exact: bool, drops: DropMotion) -> Caught {
        let (sim, d) = (&mut self.sim, self.domain);
        let macro_view = if exact { &self.exact } else { sim.macro_view() };
        self.render.bind_fields(&Fields { domain: d, macro_view, derived_view: sim.derived_view(), geo: sim.geo_buffer(), shear: None });
        let mut view = ViewSettings::default();
        (view.dye.on, view.vortices.on, view.drops.on) = (false, false, true);
        self.render.reset_smoke();
        let cells = 1.6;
        for _ in 0..(12.0 * d.ref_len / d.dx / cells) as u32 {
            let f = Frame { camera: Camera::default(), view: &view, world: &self.world, visible: &[], selected: None, flow_cells: cells, time: 0.0, arrows: &[], friction_range: 0.015, drops, wind: 1.0, spinners: &[] };
            if exact { gpu.frame(&mut self.render, &f) } else {
                let mut enc = gpu.dev.create_command_encoder(&Default::default());
                self.sim.encode(&mut enc, 20);
                gpu.queue.submit([enc.finish()]);
                gpu.frame(&mut self.render, &f)
            };
        }
        self.render.caught().unwrap()
    }
}

fn read_texture(gpu: &Gpu, view: &TextureView) -> Vec<[f32; 4]> {
    let t = view.texture();
    let (w, h, d) = (t.width(), t.height(), t.depth_or_array_layers());
    let row = (w * 8).next_multiple_of(256);
    let buf = gpu.dev.create_buffer(&BufferDescriptor { label: None, size: u64::from(row * h) * u64::from(d), usage: BufferUsages::MAP_READ | BufferUsages::COPY_DST, mapped_at_creation: false });
    let mut enc = gpu.dev.create_command_encoder(&Default::default());
    let layout = TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(h) };
    enc.copy_texture_to_buffer(t.as_image_copy(), TexelCopyBufferInfo { buffer: &buf, layout }, t.size());
    gpu.queue.submit([enc.finish()]);
    buf.map_async(MapMode::Read, .., |r| r.unwrap());
    gpu.wait();
    let m = buf.get_mapped_range(..).unwrap();
    let float = |b: &[u8]| {
        let h = u16::from_le_bytes([b[0], b[1]]);
        let (e, f) = (i32::from(h >> 10 & 31), f32::from(h & 1023) / 1024.0);
        let v = if e == 0 { f * 2f32.powi(-14) } else { (1.0 + f) * 2f32.powi(e - 15) };
        if h >> 15 > 0 { -v } else { v }
    };
    m.chunks(row as usize).flat_map(|l| l[..w as usize * 8].chunks(8).map(|t| [0, 2, 4, 6].map(|i| float(&t[i..i + 2]))).collect::<Vec<_>>()).collect()
}

/// Over all cells with vorticity worth showing: how much of it has a helicity of the other sign than its part
/// along the wind, which is what the vortex layer is coloured by.
fn helicity(gpu: &Gpu) {
    for (preset, alpha) in [("wing", 8.0), ("wing", 18.0), ("sphere", 0.0), ("car", 0.0)] {
        let Some(scene) = presets::get(preset) else { continue };
        let domain = scene.auto_domain(&DomainParams { alpha: (alpha, alpha), beta: 0.0, budget_cells: 3_000_000, margin: 1.0, symmetric: true, ground: scene.ground, clearance: None });
        let parts = scene.build(domain.dx, &mut BakeCache::default());
        let p = SimParams { u: 0.08, re: 1e5, turbulence: 0.01, ..Default::default() };
        let mut sim = Solver::new(&gpu.dev, &gpu.queue, domain, p);
        sim.set_parts(&parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
        sim.set_transforms(&scene.transforms(0.0, alpha, 0.0, scene.pivot()), &vec![true; parts.len()], true);
        for _ in 0..(12.0 * domain.ref_len / domain.dx / p.u / 40.0) as u32 {
            sim.run(40);
        }
        let (u, w) = (read_texture(gpu, sim.macro_view()), read_texture(gpu, sim.derived_view()));
        let (mut all, mut other) = (0.0, 0.0);
        for (u, w) in u.iter().zip(&w) {
            let turn = (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt();
            let h = u[0] * w[0] + u[1] * w[1] + u[2] * w[2];
            // Weighted by what is seen of it: the part along the wind.
            if turn > 2.0 * HELICITY_FLOOR {
                all += w[0].abs();
                other += if h * w[0] < 0.0 { w[0].abs() } else { 0.0 };
            }
        }
        // The oncoming air: a tenth of the tunnel behind the inlet.
        let nx = domain.n[0] as usize;
        let oncoming: Vec<f32> = w.chunks(nx).flat_map(|row| row[2..nx / 10].iter().map(|w| w[0] * w[0] + w[1] * w[1] + w[2] * w[2])).collect();
        let rms = (oncoming.iter().sum::<f32>() / oncoming.len() as f32).sqrt();
        println!("  {preset:7} {alpha:4.0} deg: {:.1} % has the other sign; vorticity of the oncoming air {rms:.2} U / length", 100.0 * other / all);
    }
}

fn main() {
    let only: Vec<String> = std::env::args().skip(1).collect();
    let wants = |name: &str| only.is_empty() || only.iter().any(|o| o == name);
    if wants("fall") {
        println!("Falling in still air, m/s: from the drag law");
        for kind in DropKind::ALL {
            for size in [0.5, 1.0, 2.0] {
                let m = DropMotion::of(kind, size, 1.0, 10.0);
                println!("  {kind:?} {:6.3} mm  {:.4} m/s, Reynolds number {:.3}", kind.diameter() * size * 1e3, m.fall * 10.0, m.fall * m.re);
            }
        }
    }
    let gpu = Gpu::new(|a, l| l.or_better_values_from(&Solver::required_limits(a)));
    if wants("helicity") {
        println!("Helicity against the sense of rotation about the wind");
        helicity(&gpu);
    }
    for sphere in [false, true] {
        let name = if sphere { "sphere" } else { "cylinder" };
        if !wants(name) {
            continue;
        }
        for million in [1.5, 5.0] {
            let mut t = tunnel(&gpu, sphere, million);
            let start = f64::from((t.domain.origin.x - t.centre.x) / t.radius);
            println!("{name}, {:.0} cells across, inlet {:.1} radii before it", 2.0 * t.radius / t.domain.dx, -start);
            println!("      K | Langmuir-Blodgett | potential flow, far / from the inlet | on the grid | in the solver");
            for k in [0.2, 0.35, 0.6, 1.0, 2.0, 5.0, 20.0] {
                let drops = DropMotion::new(k as f32 * t.radius, 0.0, 0.0);
                let [grid, flow] = [true, false].map(|exact| t.measure(&gpu, exact, drops));
                let e = |c: Caught| c.efficiency().unwrap_or(f32::NAN);
                println!(
                    "  {k:5.2} | {:17.3} | {:9.3} / {:.3}                    | {:11.3} | {:.3}   ({} would strike)",
                    langmuir_blodgett(sphere, k),
                    reference(sphere, k, 0.0, -40.0),
                    reference(sphere, k, 0.0, start),
                    e(grid),
                    e(flow),
                    flow.straight
                );
            }
        }
    }
}
