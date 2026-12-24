//! Renders an invented flow (no solver) to PNGs: a lifting wing with rolled-up
//! tip vortices and a noisy wake, and a sphere. Checks the renderer alone.
//!
//!     SHOTS=out cargo run --release -p k3d-render --example synthetic [name filter]

mod common;

use common::*;
use glam::{Mat4, Vec2, Vec3, Vec3Swizzles, vec2, vec3};
use k3d_geom::types::{Domain, Part, Sdf};
use k3d_geom::{mesh, profile};
use k3d_render::*;
use std::f32::consts::{PI, TAU};
use std::sync::Arc;
use wgpu::*;

fn f16(v: f32) -> u16 {
    let b = v.to_bits();
    let s = ((b >> 16) & 0x8000) as u16;
    let e = ((b >> 23) & 255) as i32 - 112;
    let m = b & 0x7f_ffff;
    match e {
        ..=0 => s,
        31.. => s | 0x7bff,
        _ => s | (((e as u32) << 10) | (m >> 13)) as u16,
    }
}

/// Run `f(k)` for every z layer on all cores.
fn layers<T: Send + Clone + Default>(d: &Domain, f: impl Fn(usize, &mut [T]) + Sync) -> Vec<T> {
    let nl = (d.n[0] * d.n[1]) as usize;
    let mut out = vec![T::default(); nl * d.n[2] as usize];
    let jobs = std::sync::Mutex::new(out.chunks_mut(nl).enumerate());
    std::thread::scope(|s| {
        for _ in 0..std::thread::available_parallelism().map_or(4, |n| n.get()) {
            s.spawn(|| {
                loop {
                    let Some((k, l)) = jobs.lock().unwrap().next() else { break };
                    f(k, l);
                }
            });
        }
    });
    out
}

struct Flow {
    domain: Domain,
    parts: Vec<Part>,
    world: Vec<Mat4>,
    macro_view: TextureView,
    derived_view: TextureView,
    geo: Buffer,
}

fn upload(gpu: &Gpu, d: Domain, parts: Vec<Part>, world: Vec<Mat4>, phi: &[f32], vel: &[Vec3]) -> Flow {
    let [nx, ny, nz] = d.n.map(|v| v as usize);
    let at = |x: usize, y: usize, z: usize| x + nx * (y + ny * z);
    let macro_: Vec<[u16; 4]> = vel
        .iter()
        .zip(phi)
        .map(|(v, p)| [f16(v.x), f16(v.y), f16(v.z), f16(if *p > 0.0 { 1.0 - v.length_squared() } else { 0.0 })])
        .collect();
    let derived: Vec<[u16; 4]> = layers(&d, |z, out| {
        for y in 0..ny {
            for x in 0..nx {
                let i = at(x, y, z);
                if phi[i] < 1.2 {
                    continue;
                }
                let g = |a: usize, b: usize| (vel[b] - vel[a]) * (0.5 * d.ref_len / d.dx);
                let dx = g(at(x.max(1) - 1, y, z), at((x + 1).min(nx - 1), y, z));
                let dy = g(at(x, y.max(1) - 1, z), at(x, (y + 1).min(ny - 1), z));
                let dz = g(at(x, y, z.max(1) - 1), at(x, y, (z + 1).min(nz - 1)));
                let w = vec3(dy.z - dz.y, dz.x - dx.z, dx.y - dy.x);
                let q = -0.5 * (dx.x * dx.x + dy.y * dy.y + dz.z * dz.z) - dy.x * dx.y - dz.x * dx.z - dz.y * dy.z;
                out[y * nx + x] = [f16(w.x), f16(w.y), f16(w.z), f16(q)];
            }
        }
    });
    let tex = |data: &[[u16; 4]]| {
        let size = Extent3d { width: d.n[0], height: d.n[1], depth_or_array_layers: d.n[2] };
        let t = gpu.dev.create_texture(&TextureDescriptor {
            label: None,
            size,
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D3,
            format: TextureFormat::Rgba16Float,
            usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST,
            view_formats: &[],
        });
        let layout = TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(d.n[0] * 8), rows_per_image: Some(d.n[1]) };
        gpu.queue.write_texture(t.as_image_copy(), bytemuck::cast_slice(data), layout, size);
        t.create_view(&Default::default())
    };
    let packed: Vec<u32> = phi.iter().map(|p| f16(p.clamp(-8.0, 8.0)) as u32).collect();
    let geo = gpu.dev.create_buffer(&BufferDescriptor {
        label: None,
        size: packed.len() as u64 * 4,
        usage: BufferUsages::STORAGE | BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    gpu.queue.write_buffer(&geo, 0, bytemuck::cast_slice(&packed));
    Flow { domain: d, parts, world, macro_view: tex(&macro_), derived_view: tex(&derived), geo }
}

fn part(name: &str, m: mesh::TriMesh) -> Part {
    let sdf = Sdf { dims: [1; 3], origin: Vec3::ZERO, vox: 1.0, band: 1.0, data: vec![1.0] };
    Part { name: name.into(), object: 0, mesh: Arc::new(m), sdf: Arc::new(sdf), color: [0.80, 0.81, 0.82], own_colors: true }
}

/// Divergence-free noise from a few random waves, as the curl of a potential.
fn noise(p: Vec3, k0: f32) -> Vec3 {
    let mut v = Vec3::ZERO;
    let mut s = 7u32;
    let mut r = || {
        s = s.wrapping_mul(1664525).wrapping_add(1013904223);
        (s >> 8) as f32 / 16777216.0
    };
    for i in 0..22 {
        let k = k0 * 1.12f32.powi(i % 11);
        let (z, a) = (2.0 * r() - 1.0, TAU * r());
        let h = (1.0 - z * z).sqrt();
        let d = vec3(h * a.cos(), h * a.sin(), z);
        let e = vec3(r() - 0.5, r() - 0.5, r() - 0.5).cross(d).normalize();
        v += e * (p.dot(d) * k + TAU * r()).cos() * (k0 / k);
    }
    v * 0.3
}

/// Velocity of a straight vortex segment with a Gaussian core.
fn segment(p: Vec3, a: Vec3, b: Vec3, gamma: f32, core: f32) -> Vec3 {
    let (r0, r1, r2) = (b - a, p - a, p - b);
    let c = r1.cross(r2);
    let c2 = c.length_squared();
    if c2 < 1e-10 {
        return Vec3::ZERO;
    }
    let h2 = c2 / r0.length_squared();
    c * (gamma / (4.0 * PI) / c2 * r0.dot(r1 / r1.length() - r2 / r2.length()) * (1.0 - (-h2 / (core * core)).exp()))
}

const SEMI: f32 = 2.4;

fn wing_section(z: f32) -> (f32, Vec2) {
    // Chord and leading edge at span position z.
    let s = (z.abs() / SEMI).min(1.0);
    let c = (1.25 * (1.0 - 0.4 * s)) * if s > 0.97 { ((1.0 - s) / 0.03).max(0.0).sqrt() * 0.7 + 0.3 } else { 1.0 };
    (c, vec2(-0.31 + 0.42 * s, 0.0))
}

fn wing(gpu: &Gpu, alpha: f32) -> Flow {
    let dx = 0.026;
    let n = [264, 104, 128];
    let d = Domain { n, dx, origin: vec3(-1.7, -1.35, dx * 0.5), symmetric: true, ground: false, ref_len: 1.0 };
    let foil = profile::naca("2412", 40).unwrap();
    let zs: Vec<f32> = (0..=60).map(|i| -SEMI * (PI * i as f32 / 60.0).cos()).collect();
    let rings: Vec<Vec<Vec3>> = zs
        .iter()
        .map(|&z| {
            let (c, le) = wing_section(z);
            foil.iter().map(|p| (le + *p * c).extend(z)).collect()
        })
        .collect();
    let m = mesh::loft(&rings, [&foil, &foil]);
    let world = Mat4::from_rotation_z(-alpha.to_radians());
    let inv = world.inverse();
    let [nx, ny, nz] = n.map(|v| v as usize);
    let phi = layers(&d, |k, out: &mut [f32]| {
        for y in 0..ny {
            for x in 0..nx {
                let q = inv.transform_point3(d.to_world(vec3(x as f32, y as f32, k as f32)));
                let (c, le) = wing_section(q.z.min(SEMI));
                let u = (q.xy() - le) / c;
                let b = &mut out[y * nx + x];
                *b = 8.0;
                if u.cmplt(vec2(-0.3, -0.4)).any() || u.cmpgt(vec2(1.3, 0.5)).any() {
                    continue;
                }
                let mut r = f32::MAX;
                for i in 0..foil.len() {
                    let (a, e) = (foil[i], foil[(i + 1) % foil.len()] - foil[i]);
                    let t = ((u - a).dot(e) / e.length_squared().max(1e-12)).clamp(0.0, 1.0);
                    r = r.min((u - a - e * t).length());
                }
                let r = if profile::inside(u, &foil) { -r } else { r } * c;
                let over = q.z - SEMI;
                let r = if over > 0.0 { r.max(0.0).hypot(over) } else { r.max(over) };
                *b = (r / dx).clamp(-8.0, 8.0);
            }
        }
    });
    let gamma = 0.055 * alpha.max(0.1);
    let te = |z: f32| {
        let (c, le) = wing_section(z);
        world.transform_point3(vec3(le.x + c, 0.0, z))
    };
    let vel = layers(&d, |k, out: &mut [Vec3]| {
        for y in 0..ny {
            for x in 0..nx {
                let i = x + nx * (y + ny * k);
                if phi[i] <= 0.0 {
                    continue;
                }
                let p = d.to_world(vec3(x as f32, y as f32, k as f32));
                let mut v = Vec3::X;
                let tz = SEMI * 0.965;
                let (l, r) = (te(-tz), te(tz));
                for (s, a) in [(-1.0, l), (1.0, r)] {
                    // Trailing pair, sinking slowly, growing with distance.
                    let core = 0.085 + 0.018 * (p.x - a.x).max(0.0);
                    let far = a + vec3(40.0, -3.0, -s * 1.5);
                    let shift = vec3(0.0, 0.02 * (p.x * 2.2).sin(), 0.015 * (p.x * 2.6).cos()) * (p.x - a.x).clamp(0.0, 1.5);
                    v -= segment(p - shift, a, far, s * gamma, core);
                }
                let q = |z: f32| world.transform_point3(vec3(-0.31 + 0.42 * z.abs() / SEMI + 0.35, 0.0, z));
                v -= segment(p, q(-tz), q(0.0), gamma, 0.32) + segment(p, q(0.0), q(tz), gamma, 0.32);
                // Thin wake sheet with some life in it.
                let t = te(p.z.min(tz));
                let back = p.x - t.x;
                if back > -0.1 && p.z < tz + 0.1 {
                    let h = 0.045 + 0.05 * back.max(0.0).sqrt();
                    let e = (-((p.y - t.y + 0.05 * back) / h).powi(2)).exp() * ((back + 0.1) * 6.0).clamp(0.0, 1.0);
                    v += noise(p, 17.0) * 0.38 * e;
                    v.x -= 0.34 * e / (1.0 + 1.4 * back.max(0.0));
                }
                out[y * nx + x] = v * (phi[i] / 2.6).clamp(0.0, 1.0).powf(0.6);
            }
        }
    });
    let _ = nz;
    upload(gpu, d, vec![part("wing", m)], vec![world], &phi, &vel)
}

fn sphere(gpu: &Gpu, ground: bool) -> Flow {
    let dx = 0.022;
    let n = [264, 112, 112];
    let y0 = if ground { -0.62 } else { -1.23 };
    let d = Domain { n, dx, origin: vec3(-1.6, y0 + dx * 0.5, -1.23), symmetric: false, ground, ref_len: 1.0 };
    let [nx, ny, _] = n.map(|v| v as usize);
    let p_at = |x: usize, y: usize, z: usize| d.to_world(vec3(x as f32, y as f32, z as f32));
    let phi = layers(&d, |k, out: &mut [f32]| {
        for y in 0..ny {
            for x in 0..nx {
                out[y * nx + x] = ((p_at(x, y, k).length() - 0.5) / dx).clamp(-8.0, 8.0);
            }
        }
    });
    let vel = layers(&d, |k, out: &mut [Vec3]| {
        for y in 0..ny {
            for x in 0..nx {
                let i = x + nx * (y + ny * k);
                let p = p_at(x, y, k);
                if phi[i] <= 0.0 {
                    continue;
                }
                let r = p.length();
                let a = 0.125 / (r * r * r);
                let mut v = Vec3::X * (1.0 + 0.5 * a) - p * (1.5 * a * p.x / (r * r));
                let s = p.yz().length();
                let w = 0.42 + 0.07 * p.x.max(0.0);
                let e = 1.0 / (1.0 + ((s - w) * 16.0).exp()) * ((p.x - 0.1) * 5.0).clamp(0.0, 1.0);
                let grow = ((p.x - 0.4) * 1.2).clamp(0.05, 1.0);
                v = v.lerp(vec3(0.12 + 0.2 * p.x.max(0.0), 0.0, 0.0), e * 0.85) + noise(p, 9.0) * (e * 0.5 * grow);
                out[y * nx + x] = v * (phi[i] / 3.0).clamp(0.0, 1.0).powf(0.6);
            }
        }
    });
    upload(gpu, d, vec![part("sphere", mesh::ellipsoid(Vec3::ONE))], vec![Mat4::IDENTITY], &phi, &vel)
}

fn still(camera: Camera, view: &ViewSettings) -> Frame<'_> {
    Frame { camera, view, world: &[], visible: &[], selected: None, flow_cells: 1.2, time: 0.0, arrows: &[], friction_range: 0.015, drops: DropMotion::default(), wind: 1.0, spinners: &[] }
}

fn main() {
    let filter: Vec<String> = std::env::args().skip(1).collect();
    let want = |n: &str| filter.is_empty() || filter.iter().any(|f| n.contains(f.as_str()));
    let gpu = Gpu::new(|_, l| l);
    println!("{}", gpu.name);
    let mut r = Renderer::new(&gpu.dev, &gpu.queue);
    let size = (1600, 900);
    let view = ViewSettings::default();

    // Degenerate sizes, and a frame before any field or part exists.
    for (w, h) in [(0, 0), (1, 1), (3, 700), (700, 2), size] {
        r.resize(w, h);
        gpu.frame(&mut r, &still(Camera::default(), &view));
    }
    if want("empty") {
        gpu.save(&r, "empty");
    }

    let f = wing(&gpu, 11.0);
    r.set_parts(&f.parts);
    r.bind_fields(&Fields { domain: f.domain, macro_view: &f.macro_view, derived_view: &f.derived_view, geo: &f.geo, shear: None });
    let (lo, hi) = r.bounds(&f.world, &[]).unwrap();
    let mut base = ViewSettings::default();
    base.fit(&f.domain, lo, hi);
    let arrows = [
        Arrow { from: vec3(0.15, 0.0, 0.0), to: vec3(0.15, 0.95, 0.0), color: [0.35, 0.92, 0.62] },
        Arrow { from: vec3(0.15, 0.0, 0.0), to: vec3(0.55, 0.0, 0.0), color: [1.0, 0.42, 0.36] },
    ];
    let aspect = size.0 as f32 / size.1 as f32;
    let cam = |yaw: f32, pitch: f32, k: f32| {
        let mut c = Camera { yaw, pitch, ..Default::default() };
        c.frame(vec3(lo.x - 0.7, lo.y - 0.3, lo.z), vec3(hi.x + 2.4, hi.y + 0.3, hi.z), aspect);
        c.dist *= k;
        c
    };
    let run = |r: &mut Renderer, name: &str, c: Camera, sel: Option<usize>, set: &dyn Fn(&mut ViewSettings)| {
        if !want(name) {
            return;
        }
        let mut v = base.clone();
        set(&mut v);
        let fr = Frame { world: &f.world, selected: sel, arrows: &arrows, ..still(c, &v) };
        let ms = median_ms(&gpu, r, &fr);
        println!("{name:14} {ms:6.2} ms");
        gpu.save(r, name);
    };
    let off = |v: &mut ViewSettings| {
        v.smoke.on = false;
        v.vortices.on = false;
        v.arrows.show = false;
    };
    run(&mut r, "w_default", cam(-0.62, 0.36, 1.0), None, &|_| {});
    run(&mut r, "w_behind", cam(2.35, 0.30, 0.9), None, &|_| {});
    run(&mut r, "w_below", cam(-0.8, -0.5, 1.0), None, &|_| {});
    run(&mut r, "w_top", cam(0.0, 1.55, 1.0), None, &|_| {});
    run(&mut r, "w_side", cam(0.0, 0.0, 0.6), None, &|_| {});
    run(&mut r, "w_tip", Camera { target: vec3(1.4, 0.0, 2.2), yaw: 0.5, pitch: 0.25, dist: 2.6, fov_deg: 35.0, roll: 0.0 }, None, &|_| {});
    run(&mut r, "w_body", cam(-0.62, 0.36, 0.6), Some(0), &off);
    run(&mut r, "w_cp", cam(-0.62, 0.5, 0.6), None, &|v| {
        off(v);
        v.arrows.show = true;
        v.body.color = BodyColor::Cp;
    });
    run(&mut r, "w_stream", cam(-0.62, 0.36, 1.0), None, &|v| {
        v.smoke.on = false;
        v.streamlines.on = true;
        v.vortices.on = false;
        v.rake.count = 96;
    });
    run(&mut r, "w_slices", cam(-0.62, 0.36, 1.0), None, &|v| {
        off(v);
        v.slices.x.on = true;
        v.slices.z.on = true;
    });
    run(&mut r, "w_slice_cp", cam(-0.4, 0.25, 0.7), None, &|v| {
        off(v);
        v.slices.z.on = true;
        v.slices.z.field = Field::Cp;
        v.smoke.on = true;
    });
    run(&mut r, "w_fog", cam(2.35, 0.30, 0.9), None, &|v| {
        v.smoke.on = false;
        v.vortices.mode = VortexMode::Vapour;
    });
    run(&mut r, "w_all", cam(-0.62, 0.36, 1.0), Some(0), &|v| {
        v.streamlines.on = true;
        v.slices.x.on = true;
        v.slices.y.on = true;
        v.slices.z.on = true;
    });
    run(&mut r, "w_speed", cam(-0.62, 0.36, 1.0), None, &|v| v.smoke.tint = SmokeTint::Speed);
    run(&mut r, "w_swirl", cam(2.35, 0.30, 0.9), None, &|v| {
        v.smoke.tint = SmokeTint::Swirl;
        v.vortices.on = false;
    });
    run(&mut r, "w_inlet", cam(-0.62, 0.36, 1.0), None, &|v| {
        v.smoke.inlet = true;
        v.smoke.tint = SmokeTint::Speed;
        v.vortices.on = false;
    });

    if want("check") {
        // Properties of the smoke that a single picture cannot show.
        let mut v = base.clone();
        v.vortices.on = false;
        v.studio.grid = false;
        let shot = |r: &mut Renderer, c: Camera, cells: f32, frames: u32| {
            for _ in 0..frames {
                gpu.frame(r, &Frame { world: &f.world, flow_cells: cells, ..still(c, &v) });
            }
            gpu.pixels(r).2
        };
        let diff = |a: &[u8], b: &[u8]| {
            a.iter().zip(b).map(|(a, b)| a.abs_diff(*b) as f64).sum::<f64>() / a.len() as f64
        };
        let c = cam(-0.62, 0.36, 1.0);
        let a = shot(&mut r, c, 1.0, 40);
        let b = shot(&mut r, c, 0.0, 5);
        println!("paused:            mean difference {:.4} of 255", diff(&a, &b));
        r.reset_smoke();
        let a = shot(&mut r, c, 1.5, 120);
        r.reset_smoke();
        let b = shot(&mut r, c, 0.5, 360);
        println!("30 vs 90 fps:      mean difference {:.4} of 255", diff(&a, &b));
        // Seen along the wind, the two halves of a symmetric flow must mirror.
        // An unlit slice, because the light comes from one side.
        v.smoke.on = false;
        v.slices.x = Slice { on: true, pos: 1.5, field: Field::Speed, opacity: 1.0 };
        v.slices.fade_neutral = 0.0;
        v.body.show = false;
        v.studio.rake = false;
        let c = Camera { target: vec3(1.2, 0.0, 0.0), yaw: PI * 0.5, pitch: 0.0, dist: 9.0, fov_deg: 35.0, roll: 0.0 };
        gpu.frame(&mut r, &Frame { world: &f.world, flow_cells: 0.0, ..still(c, &v) });
        let (w, _, a) = gpu.pixels(&r);
        let b: Vec<u8> = a.chunks(w as usize * 4).flat_map(|l| l.chunks(4).rev().flatten().copied()).collect();
        println!("mirrored halves:   mean difference {:.4} of 255", diff(&a, &b));
    }

    for ground in [false, true] {
        if !want("sphere") {
            break;
        }
        let f = sphere(&gpu, ground);
        r.set_parts(&f.parts);
        r.bind_fields(&Fields { domain: f.domain, macro_view: &f.macro_view, derived_view: &f.derived_view, geo: &f.geo, shear: None });
        let (lo, hi) = r.bounds(&f.world, &[]).unwrap();
        let mut v = ViewSettings::default();
        v.fit(&f.domain, lo, hi);
        let mut c = Camera { yaw: -0.5, pitch: 0.2, ..Default::default() };
        c.frame(vec3(-1.3, -0.6, -0.6), vec3(3.0, 0.6, 0.6), aspect);
        for _ in 0..30 {
            gpu.frame(&mut r, &still(c, &v));
        }
        gpu.save(&r, if ground { "sphere_ground" } else { "sphere" });
    }
}
