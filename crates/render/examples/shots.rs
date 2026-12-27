//! Solver and renderer together, headless: runs a preset and writes PNGs.
//!
//!     SHOTS=out cargo run --release -p k3d-render --example shots -- preset=wing alpha=10 cells=4 only=default,behind
//!
//! `full=1` simulates both halves, `thr` is the Q threshold, `zoom` < 1 moves closer.
//! `laminar=1` gives the walls a laminar layer, `yaw`, `pitch`, `back` and `pal` are for the friction shots.
//! `t` is the settling time in reference lengths of flow, `cells` in millions.

mod common;

use common::*;
use glam::{Vec3, vec3};
use k3d_geom::scene::{BakeCache, DomainParams};
use k3d_geom::{presets, types::Part};
use k3d_render::*;
use k3d_sim::{SimParams, Solver};
use std::collections::HashMap;

fn main() {
    let args: HashMap<String, String> =
        std::env::args().skip(1).filter_map(|a| a.split_once('=').map(|(k, v)| (k.into(), v.into()))).collect();
    let num = |k: &str, d: f32| args.get(k).and_then(|v| v.parse().ok()).unwrap_or(d);
    let preset = args.get("preset").cloned().unwrap_or("wing".into());
    let only: Vec<&str> = args.get("only").map(|s| s.split(',').collect()).unwrap_or_default();
    let (alpha, beta) = (num("alpha", 10.0), num("beta", 0.0));

    let gpu = Gpu::new(|a, l| l.or_better_values_from(&Solver::required_limits(a)));
    let scene = presets::get(&preset).expect("unknown preset");
    let domain = scene.auto_domain(&DomainParams {
        alpha: (alpha, alpha),
        beta,
        budget_cells: (num("cells", 4.0) * 1e6) as u64,
        margin: num("margin", 1.0),
        symmetric: scene.is_symmetric(beta) && num("full", 0.0) == 0.0,
        ground: scene.ground,
        clearance: None,
    });
    let parts: Vec<Part> = scene.build(domain.dx, &mut BakeCache::default());
    let world = scene.transforms(0.0, alpha, beta, scene.pivot());
    let visible = vec![true; parts.len()];
    let p = SimParams { u: 0.08, re: num("re", 2e5), cs: 0.12, turbulence: 0.01 * num("turb", 0.0), laminar: num("laminar", 0.0) > 0.0, shear: num("shear", 1.0) > 0.0, ..Default::default() };
    let mut sim = Solver::new(&gpu.dev, &gpu.queue, domain, p);
    sim.set_parts(&parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
    sim.set_moment_ref(scene.pivot());
    sim.set_transforms(&world, &visible, true);
    sim.reset();
    let steps = (num("t", 14.0) * domain.ref_len / domain.dx / p.u) as u32;
    let clock = std::time::Instant::now();
    let mut loads = None;
    for _ in 0..steps.div_ceil(40) {
        loads = Some(sim.run(40));
    }
    let loads = loads.unwrap();
    println!("{} | {preset} {:?} dx {:.4} symmetric {} | {steps} steps in {:.1} s", gpu.name, domain.n, domain.dx, domain.symmetric, clock.elapsed().as_secs_f32());

    let mut r = Renderer::new(&gpu.dev, &gpu.queue);
    let (w, h) = (num("w", 1600.0) as u32, num("h", 900.0) as u32);
    r.resize(w, h);
    let t0 = std::time::Instant::now();
    r.set_parts(&parts);
    println!("set_parts {:.1} ms", t0.elapsed().as_secs_f32() * 1e3);
    r.bind_fields(&Fields { domain, macro_view: sim.macro_view(), derived_view: sim.derived_view(), geo: sim.geo_buffer(), shear: Some(sim.shear_buffer()) });
    let (lo, hi) = r.bounds(&world, &visible).unwrap();
    let mut base = ViewSettings::default();
    base.fit(&domain, lo, hi);
    base.vortices.threshold = num("thr", base.vortices.threshold);
    let force: Vec3 = loads.parts.iter().map(|p| p.force).sum();
    let area = scene.reference().area;
    let own = |f: &dyn Fn(&k3d_sim::PartLoad) -> Vec3| loads.parts.iter().map(f).sum::<Vec3>().x / area;
    println!("CL {:.3} CD {:.3} (pressure {:.4}, friction by the wall law {:.4})", force.y / area, force.x / area, own(&|p| p.pressure), own(&|p| p.friction));
    let (c, l) = (scene.pivot(), domain.ref_len);
    let arrows = [
        Arrow { from: c, to: c + vec3(0.0, force.y / area * 1.6 * l, 0.0), color: [0.35, 0.92, 0.62] },
        Arrow { from: c, to: c + vec3(force.x / area * 6.0 * l, 0.0, 0.0), color: [1.0, 0.42, 0.36] },
    ];
    let aspect = w as f32 / h as f32;
    // The real thing: `chord` in metres and `wind` in m/s.
    let kind = match args.get("kind").map(String::as_str) {
        Some("cloud") => DropKind::Cloud,
        Some("sand") => DropKind::Sand,
        Some("snow") => DropKind::Snow,
        _ => DropKind::Rain,
    };
    let drops = DropMotion::of(kind, num("size", 1.0), num("chord", 0.15) / l, num("wind", 10.0));
    let cam = |yaw: f32, pitch: f32, k: f32| {
        let mut c = Camera { yaw, pitch, ..Default::default() };
        c.frame(vec3(lo.x - 0.6 * l, lo.y - 0.2 * l, lo.z), vec3(hi.x + 2.0 * l, hi.y + 0.2 * l, hi.z), aspect);
        c.dist *= k * num("zoom", 1.0);
        c
    };
    if only.contains(&"times") {
        let all_off = |v: &mut ViewSettings| {
            (v.studio, v.body.show) = (Studio { grid: false, tunnel: false, rake: false }, false);
            (v.smoke.on, v.dye.on, v.vortices.on, v.arrows.show, v.post.bloom) = (false, false, false, false, 0.0);
        };
        type Set<'a> = (&'a str, &'a dyn Fn(&mut ViewSettings));
        let layers: [Set; 23] = [
            ("base (background, final)", &|_| {}),
            ("studio", &|v| v.studio = Studio::default()),
            ("body", &|v| v.body.show = true),
            ("body cp", &|v| (v.body.show, v.body.color) = (true, BodyColor::Cp)),
            ("body friction", &|v| (v.body.show, v.body.color) = (true, BodyColor::Friction)),
            ("body friction, lines", &|v| v.body = Body { show: true, color: BodyColor::Friction, friction_lines: true, ..Default::default() }),
            ("3 slices", &|v| (v.slices.x.on, v.slices.y.on, v.slices.z.on) = (true, true, true)),
            ("smoke 300k", &|v| v.smoke.on = true),
            ("smoke 1M", &|v| (v.smoke.on, v.smoke.particles) = (true, 1_000_000)),
            ("dye 1M", &|v| v.dye.on = true),
            ("dye 3M", &|v| (v.dye.on, v.dye.grains) = (true, 3_000_000)),
            ("dye + vortex surface", &|v| (v.dye.on, v.vortices.on) = (true, true)),
            ("streamlines", &|v| v.streamlines.on = true),
            ("air grid", &|v| v.air_grid.on = true),
            ("air grid, both", &|v| (v.air_grid.on, v.air_grid.sheets) = (true, Sheets::Both)),
            ("air grid, both, fine", &|v| (v.air_grid.on, v.air_grid.sheets, v.air_grid.spacing) = (true, Sheets::Both, 0.08)),
            ("drops", &|v| v.drops.on = true),
            ("drops, catch on the body", &|v| (v.drops.on, v.body.show, v.body.color) = (true, true, BodyColor::Catch)),
            ("vortex surface", &|v| v.vortices.on = true),
            ("vortex fog", &|v| (v.vortices.on, v.vortices.mode) = (true, VortexMode::Vapour)),
            ("arrows", &|v| v.arrows.show = true),
            ("bloom", &|v| v.post.bloom = 0.3),
            ("everything, surface", &|v| {
                *v = base.clone();
                (v.slices.x.on, v.slices.y.on, v.slices.z.on, v.streamlines.on) = (true, true, true, true);
            }),
        ];
        for (name, camera) in [("front", cam(-0.62, 0.36, 1.0)), ("behind", cam(2.35, 0.30, 0.9))] {
            println!("{w}x{h} {name}, ms per frame, median of 15");
            for (label, set) in &layers {
                let mut v = base.clone();
                all_off(&mut v);
                set(&mut v);
                let f = Frame { camera, view: &v, world: &world, visible: &visible, selected: None, flow_cells: 1.6, time: 0.0, arrows: &arrows, friction_range: friction_range(sim.effective_re()), drops, wind: 1.0, spinners: &[] };
                median_ms(&gpu, &mut r, &f);
                println!("  {label:26} {:.2}", median_ms(&gpu, &mut r, &f));
            }
        }
        return;
    }
    let mut run = |name: &str, camera: Camera, selected: Option<usize>, set: &dyn Fn(&mut ViewSettings)| {
        if !only.is_empty() && !only.contains(&name) {
            return;
        }
        let mut v = base.clone();
        set(&mut v);
        let mut ms = vec![];
        for _ in 0..num("frames", 40.0) as u32 {
            sim.run(20);
            let f = Frame { camera, view: &v, world: &world, visible: &visible, selected, flow_cells: 20.0 * p.u, time: 0.0, arrows: &arrows, friction_range: friction_range(sim.effective_re()), drops, wind: 1.0, spinners: &[] };
            ms.push(gpu.frame(&mut r, &f));
        }
        ms.sort_by(f32::total_cmp);
        println!("{name:10} {:5.2} ms, worst {:.1}", ms[ms.len() / 2], ms[ms.len() - 1]);
        gpu.save(&r, &format!("{preset}_{name}"));
        // `seq=N`: that many frames in a row as the window shows them, to look for flicker.
        for k in 0..num("seq", 0.0) as u32 {
            sim.run(5);
            let f = Frame { camera, view: &v, world: &world, visible: &visible, selected, flow_cells: 5.0 * p.u, time: 0.0, arrows: &[], friction_range: friction_range(sim.effective_re()), drops, wind: 1.0, spinners: &[] };
            gpu.frame(&mut r, &f);
            gpu.save(&r, &format!("{preset}_{name}_seq{k}"));
        }
    };
    let off = |v: &mut ViewSettings| {
        v.smoke.on = false;
        v.dye.on = false;
        v.vortices.on = false;
        v.arrows.show = false;
    };
    let front = cam(-0.62, 0.36, 1.0);
    let tip = Camera { target: vec3(hi.x + 0.3 * l, c.y, hi.z * 0.92), yaw: 0.55, pitch: 0.3, dist: 3.4 * l, fov_deg: 35.0, roll: 0.0 };
    run("default", front, None, &|_| {});
    run("behind", cam(2.35, 0.30, 0.9), None, &|_| {});
    run("below", cam(-0.8, -0.5, 1.0), None, &|_| {});
    run("top", cam(0.0, 1.55, 1.0), None, &|_| {});
    run("side", cam(0.0, 0.0, 0.75), None, &|_| {});
    run("tip", tip, None, &|_| {});
    run("tipsmoke", tip, None, &|v| v.vortices.on = false);
    run("smoke", front, None, &|v| v.vortices.on = false);
    run("topsmoke", cam(0.0, 1.5, 0.6), None, &|v| v.vortices.on = false);
    run("topstream", cam(0.0, 1.5, 0.6), None, &|v| {
        off(v);
        v.streamlines.on = true;
    });
    run("topspeed", cam(0.0, 1.5, 0.6), None, &|v| {
        // The layer just above the floor.
        off(v);
        v.slices.y.on = true;
        v.slices.y.pos = domain.bounds().0.y + 2.5 * domain.dx;
        v.slices.y.field = Field::Speed;
        v.slices.fade_neutral = 0.0;
    });
    run("speed", front, None, &|v| {
        v.vortices.on = false;
        v.smoke.tint = SmokeTint::Speed;
    });
    run("swirl", cam(2.35, 0.30, 0.9), None, &|v| {
        v.vortices.on = false;
        v.smoke.tint = SmokeTint::Swirl;
    });
    run("inlet", front, None, &|v| {
        v.vortices.on = false;
        v.smoke.inlet = true;
        v.smoke.tint = SmokeTint::Speed;
    });
    run("vort", front, None, &|v| (v.smoke.on, v.dye.on) = (false, false));
    let dye = |v: &mut ViewSettings| {
        off(v);
        v.dye.on = true;
    };
    run("dye", front, None, &dye);
    run("dyenear", cam(-0.62, 0.36, 0.45), None, &dye);
    run("dyeback", cam(2.35, 0.30, 0.9), None, &dye);
    run("dyeside", front, None, &|v| {
        dye(v);
        v.dye.color = DyeColor::Side;
    });
    run("dyevort", front, None, &|v| {
        dye(v);
        v.vortices.on = true;
    });
    run("fog", cam(2.35, 0.30, 0.9), None, &|v| {
        v.smoke.on = false;
        v.vortices.mode = VortexMode::Vapour;
    });
    // Helicity and Q across the wake, just behind the wing.
    for (name, field) in [("helicity", Field::Helicity), ("qslice", Field::Q), ("spin", Field::StreamVorticity)] {
        run(name, cam(2.35, 0.30, 0.7), None, &|v| {
            off(v);
            v.slices.x = Slice { on: true, pos: hi.x + num("behind", 0.5) * l, field, opacity: 0.95 };
        });
    }
    let (yaw, pitch) = (num("yaw", -0.62), num("pitch", 0.5));
    let falling = |v: &mut ViewSettings, color: BodyColor| {
        off(v);
        v.vortices.on = num("faint", 0.0) > 0.0;
        v.vortices.opacity = num("faint", 0.0);
        v.body.color = color;
        (v.drops.on, v.drops.kind) = (true, kind);
    };
    run("drops", cam(yaw, pitch, 0.75), None, &|v| falling(v, BodyColor::Neutral));
    run("dropsnear", cam(yaw, pitch, 0.4), None, &|v| falling(v, BodyColor::Neutral));
    run("catch", cam(yaw, pitch, 0.6), None, &|v| falling(v, BodyColor::Catch));
    run("body", cam(-0.62, 0.36, 0.6), Some(0), &off);
    run("cp", cam(-0.62, 0.5, 0.6), None, &|v| {
        off(v);
        v.arrows.show = true;
        v.body.color = BodyColor::Cp;
    });
    run("wall", cam(-0.62, 0.5, 0.6), None, &|v| {
        off(v);
        v.body.color = BodyColor::Speed;
    });
    let rub = |v: &mut ViewSettings, color: BodyColor, friction_lines: bool| {
        off(v);
        v.body = Body { show: true, color, friction_lines, ..Default::default() };
        v.palette = [Palette::Classic, Palette::RedBlue, Palette::Uniform][num("pal", 0.0) as usize % 3];
    };
    run("rub", cam(yaw, pitch, 0.6), None, &|v| rub(v, BodyColor::Friction, true));
    run("rubbare", cam(yaw, pitch, 0.6), None, &|v| rub(v, BodyColor::Friction, false));
    run("rubback", cam(num("back", 2.2), 0.4, 0.6), None, &|v| rub(v, BodyColor::Friction, true));
    run("rubbelow", cam(yaw, -pitch, 0.6), None, &|v| rub(v, BodyColor::Friction, true));
    run("oil", cam(yaw, pitch, 0.6), None, &|v| rub(v, BodyColor::Neutral, true));
    run("oilcp", cam(yaw, pitch, 0.6), None, &|v| rub(v, BodyColor::Cp, true));
    run("stream", front, None, &|v| {
        off(v);
        v.streamlines.on = true;
    });
    let air = |v: &mut ViewSettings| {
        off(v);
        v.air_grid.on = true;
        v.air_grid.spacing = num("mesh", v.air_grid.spacing);
        v.palette = [Palette::Classic, Palette::RedBlue, Palette::Uniform][num("pal", 0.0) as usize % 3];
    };
    let flat = |v: &mut ViewSettings| {
        air(v);
        v.air_grid.sheets = Sheets::Level;
        v.air_grid.y += num("rise", 0.0) * l;
    };
    // From far away through a long lens: the tip hides little of the section behind it.
    let long = |yaw: f32, pitch: f32, k: f32| Camera {
        target: vec3(0.5 * (lo.x + hi.x) + 0.45 * l, c.y, base.air_grid.z),
        yaw,
        pitch,
        dist: 24.0 * k * l,
        fov_deg: 8.0,
        roll: 0.0,
    };
    run("airside", long(0.0, 0.0, 1.0), None, &air);
    run("airnear", long(0.0, 0.0, 0.45), None, &air);
    run("airlook", cam(-0.35, 0.22, 0.6), None, &air);
    run("airsmoke", cam(-0.35, 0.22, 0.6), None, &|v| {
        air(v);
        v.vortices.on = true;
        v.vortices.opacity = num("haze", 0.5);
    });
    run("airtop", cam(-0.75, 0.62, 0.8), None, &flat);
    run("airback", cam(2.5, 0.32, 0.8), None, &flat);
    run("airboth", cam(-0.55, 0.36, 0.8), None, &|v| {
        flat(v);
        v.air_grid.sheets = Sheets::Both;
    });
    run("slices", front, None, &|v| {
        off(v);
        v.slices.x.on = true;
        v.slices.z.on = true;
    });
    run("slicecp", cam(-0.35, 0.2, 0.75), None, &|v| {
        off(v);
        v.slices.z.on = true;
        v.slices.z.field = Field::Cp;
        v.smoke.on = true;
    });
    run("speedz", cam(0.0, 0.05, 0.5), None, &|v| {
        off(v);
        v.slices.z.on = true;
    });
    run("all", front, Some(0), &|v| {
        v.streamlines.on = true;
        v.slices.x.on = true;
        v.slices.y.on = true;
        v.slices.z.on = true;
        v.body.color = BodyColor::Cp;
    });
}
