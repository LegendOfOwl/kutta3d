//! Checks of the engine on a real GPU: `cargo test --release -- --ignored --test-threads 1`.

use crate::{
    analysis::{
        rocket::{self, RocketReport},
        wing::{self, Settings},
    },
    flow::{
        builder::Change,
        engine::{Conditions, Deck, Engine, GpuEvent},
        gpu,
        headless::{advance, pixels, wait_for_build},
        pair::Pair,
        tape::Tape,
    },
    project::{
        film,
        setup::{self, Setup},
    },
};
use glam::Vec3;
use k3d_geom::{
    presets,
    scene::{Shape, SurfaceFlow},
};
use k3d_render::ShotError;
use k3d_sim::Solver;
use std::sync::Arc;

fn engine(preset: &str, million_cells: u32) -> Engine {
    let setup = gpu::Cards::new(&k3d_sim::gpu::Wanted::from_env(), false).open().ok().unwrap();
    let scene = Arc::new(presets::get(preset).unwrap());
    let mut engine = Engine::new(&setup.device, &setup.queue, &setup.adapter, scene.clone(), setup::of_preset(preset).setup.as_ref().map(Setup::conditions), None);
    engine.tunnel.million_cells = million_cells;
    engine.render.resize(300, 180);
    wait_for_build(&mut engine).unwrap();
    engine.request(scene, Change::Tunnel);
    wait_for_build(&mut engine).unwrap();
    engine
}

/// Writes the loads of real flows to the folder in `KUTTA3D_RECORD`, one line per 0.1 chord
/// passages, for the tests of the steadiness in metrics.rs.
#[test]
#[ignore = "writes test data"]
fn record_histories() {
    let Ok(folder) = std::env::var("KUTTA3D_RECORD") else { return };
    let run = |e: &mut Engine, passages: f32| {
        for _ in 0..e.steps_for(passages) / 8 {
            advance(e, 8).unwrap();
        }
    };
    let write = |e: &mut Engine, name: &str| {
        let mut text = String::new();
        let (mut dt, mut sum) = (0.0, glam::Vec4::ZERO);
        for (d, v) in e.metrics.recorded.drain(..) {
            dt += d;
            sum += v * d as f32;
            if dt >= 0.1 {
                let v = sum / dt as f32;
                text += &format!("{dt:.4} {:.4} {:.4} {:.4} {:.4}\n", v.x, v.y, v.z, v.w);
                (dt, sum) = (0.0, glam::Vec4::ZERO);
            }
        }
        std::fs::write(format!("{folder}/{name}.txt"), text).unwrap();
    };
    let mut e = engine("wing", 8);
    run(&mut e, 25.0);
    write(&mut e, "wing_6");
    e.alpha = 12.0;
    e.wander = crate::flow::engine::SWEEP_WANDER;
    e.attitude_changed();
    run(&mut e, 11.0);
    e.metrics.recorded.clear();
    e.alpha = 6.0;
    e.wander = 0.0;
    e.attitude_changed();
    run(&mut e, 25.0);
    write(&mut e, "after_sweep");
    e.alpha = 40.0;
    e.attitude_changed();
    run(&mut e, 40.0);
    write(&mut e, "wing_40");
    e.alpha = 16.0;
    e.attitude_changed();
    run(&mut e, 30.0);
    write(&mut e, "wing_16");
    drop(e);
    let mut e = engine("sphere", 8);
    run(&mut e, 40.0);
    write(&mut e, "sphere");
    let mut e = engine("car", 8);
    run(&mut e, 25.0);
    write(&mut e, "car");
}

/// The two below take minutes and check nothing: they print what the README says. Set KUTTA3D_MEASURE.
fn is_measuring() -> bool {
    std::env::var_os("KUTTA3D_MEASURE").is_some()
}

/// Drag of blunt bodies, cells along them and the time of a step, over the free space.
#[test]
#[ignore = "measures"]
fn free_space_of_blunt_bodies() {
    if !is_measuring() {
        return;
    }
    for name in ["sphere", "cylinder", "car"] {
        for margin in [1.0, 1.5, 2.0] {
            let mut e = engine(name, 8);
            e.tunnel.margin = Some(margin);
            e.request(e.scene.clone(), Change::Tunnel);
            wait_for_build(&mut e).unwrap();
            let (mut sum, mut n) = (glam::Vec4::ZERO, 0.0);
            for passages in 0..30 {
                for _ in 0..e.steps_for(1.0) / 8 {
                    advance(&mut e, 8).unwrap();
                }
                if passages >= 10 {
                    (sum, n) = (sum + e.metrics.mean, n + 1.0);
                }
            }
            println!("{name} margin {margin}: cells {:.0}, CL {:.3} CD {:.3} Cm {:.3}, Re {:.0}, step {:?} ms", e.cells_per_chord(), sum.x / n, sum.y / n, sum.z / n, e.effective_re(), e.controller.step_ms());
        }
    }
}

/// The rocket in the flow against its fast analysis: `KUTTA3D_MEASURE` holds a list of
/// million cells, angle, fins (0: as they are) and free space, such as `5 4 0 1;8 4 0 1`.
#[test]
#[ignore = "measures"]
fn a_rocket_against_the_fast_analysis() {
    let Ok(runs) = std::env::var("KUTTA3D_MEASURE") else { return };
    for run in runs.split(';') {
        let v: Vec<f32> = run.split_whitespace().map(|v| v.parse().unwrap()).collect();
        let [cells, alpha, fins, margin] = v[..] else { panic!("four numbers") };
        let mut e = engine("rocket", cells as u32);
        let mut scene = (*e.scene).clone();
        let Shape::Rocket(p) = &mut scene.objects[0].shape else { panic!() };
        if fins < 0.0 {
            p.fins = 0;
        } else if fins > 0.0 {
            p.thickness = 0.001 * fins;
        }
        e.alpha = alpha;
        e.tunnel.margin = Some(margin);
        e.request(Arc::new(scene), Change::Tunnel);
        wait_for_build(&mut e).unwrap();
        let start = std::time::Instant::now();
        let (mut sum, mut parts, mut n) = (glam::Vec4::ZERO, [0.0; 2], 0.0);
        for passage in 0..9 {
            for _ in 0..e.steps_for(1.0) / 8 {
                advance(&mut e, 8).unwrap();
            }
            if passage >= 4 {
                (sum, n) = (sum + e.metrics.mean, n + 1.0);
                let d = e.drag_parts.unwrap();
                parts = [parts[0] + d[0], parts[1] + d[1]];
            }
        }
        let (m, [pressure, friction]) = (sum / n, parts.map(|p| p / n));
        let r = RocketReport::of(&e.scene, e.real[0], e.real[1], alpha, 0.0).unwrap();
        let s = r.state.as_ref().unwrap();
        let (sin, cos) = alpha.to_radians().sin_cos();
        let cn = m.x * cos + m.y * sin;
        let x = 0.5 - m.z / cn;
        let (fast_cn, fast_x) = s.lift.at(f64::from(alpha)).unwrap();
        println!(
            "{run}: {:.1} cells per diameter, Re {:.0} | CN {cn:.3} fast {fast_cn:.3} | centre {:.3} fast {:.3} of the length, {:+.2} cal | CD {:.3} (pressure {pressure:.3}, friction {friction:.3}) fast at 0 deg {:.3} | spread {:.3} | step {:?} ms, {:.0} s",
            0.066 / e.sim.as_ref().unwrap().domain().dx, e.effective_re(), x, fast_x / r.rocket.length, (f64::from(x) * r.rocket.length - fast_x) / r.rocket.diameter, m.y, s.drag.total(), e.metrics.fluctuation().x,
            e.controller.step_ms(), start.elapsed().as_secs_f32(),
        );
    }
}

/// What a plane across the tunnel, `way` from the first disc, carries: momentum above that of the wind with the pressure, in
/// newtons, and near the axis of the disc the speed of the slipstream in m/s, weighted with its momentum.
fn slipstream(e: &Engine, way: Vec3) -> [f32; 2] {
    let sim = e.sim.as_ref().unwrap();
    let (d, field) = (*sim.domain(), sim.read_macro());
    let blow = way.normalize();
    let (a, b) = blow.any_orthonormal_pair();
    let hub = e.rotors.good().next().map(|_| e.thrust_arrows().next().unwrap().0).unwrap();
    let reach = (4.0 * e.chord() / d.dx) as i32;
    let last = Vec3::from(d.n.map(|n| n as f32 - 1.0));
    let wind = Vec3::X * e.pace.wind();
    let (mut force, mut carried, mut speed) = (0.0, 0.0, 0.0);
    for i in -reach..=reach {
        for j in -reach..=reach {
            let c = d.to_cell(hub + way) + a * i as f32 + b * j as f32;
            let c = c.round();
            if c.cmplt(Vec3::ZERO).any() || c.cmpgt(last).any() {
                continue;
            }
            let c = c.as_uvec3();
            let v = field[(c.x + d.n[0] * (c.y + d.n[1] * c.z)) as usize];
            let (u, extra) = (Vec3::new(v[0], v[1], v[2]).dot(blow), (Vec3::new(v[0], v[1], v[2]) - wind).dot(blow));
            force += u * extra + 0.5 * v[3];
            if ((i * i + j * j) as f32).sqrt() * d.dx < 0.7 * e.chord() {
                carried += u * extra;
                speed += u * extra * u;
            }
        }
    }
    let cell = d.dx * e.metres();
    [1.225 * e.unit_speed().powi(2) * force * cell * cell, e.unit_speed() * speed / carried]
}

/// The thrust on screen and the air behind the disc belong together: the momentum of the slipstream is the thrust, and
/// its speed is V + 2 v by momentum theory, also at rest, where the tunnel keeps a light wind.
#[test]
#[ignore = "needs a GPU"]
fn the_slipstream_fits_the_shown_thrust() {
    let mut e = engine("propeller", 3);
    e.turbulence = 0.0;
    for speed in [10.0f32, 14.0, 0.0] {
        e.real[1] = speed;
        advance(&mut e, 8).unwrap();
        for _ in 0..e.steps_for(14.0) / 8 {
            advance(&mut e, 8).unwrap();
        }
        let r = e.rotors.good().next().unwrap().clone();
        let area = std::f32::consts::PI * r.rotor.radius.powi(2) as f32 * (1.0 - r.rotor.root.powi(2) as f32);
        let c = r.thrust() as f32 / (0.5 * 1.225 * e.wind.powi(2) * area);
        let theory = e.wind * (1.0 + 2.0 * k3d_sim::induced(c, 1.0, 0.0));
        // Between a plane before the disc and one behind it.
        let [[front, _], [behind, found]] = [-0.7, 0.7].map(|x| slipstream(&e, Vec3::X * x * e.chord()));
        let thrust = behind - front;
        println!("V {speed}: wind {:.2} m/s, inlet {:.4}, C {c:.2}; thrust {:.3} N shown, {thrust:.3} N in the air; slipstream {theory:.2} m/s by theory, {found:.2} found", e.wind, e.pace.inlet, r.thrust());
        let put = e.last_discs[0].thrust / e.last_discs[0].asked;
        assert!((put - 1.0).abs() < 0.01 && e.last_discs[0].share == 1.0);
        // A small difference of the large fluxes through the tunnel, in 16 bits: only good for a strong slipstream.
        assert!(c < 1.0 || (thrust / r.thrust() as f32 - 1.0).abs() < 0.08);
        assert!((found / theory - 1.0).abs() < 0.10);
        assert_eq!(e.is_hovering(), speed == 0.0);
    }
    // Standing, everything is measured in half the speed of the slipstream, so that it fills the scale and no more.
    let fastest = e.sim.as_ref().unwrap().read_macro().iter().map(|v| Vec3::new(v[0], v[1], v[2]).length()).fold(0.0, f32::max);
    assert!(e.pace.wind() < 0.2 && (1.5..3.0).contains(&fastest), "{fastest}");
    assert_eq!(e.error, None);
}

/// A helicopter hovers in the program: steady, with its air going down, and the forces on the cabin stay sensible numbers.
#[test]
#[ignore = "needs a GPU"]
fn a_helicopter_hovers_and_flies() {
    let mut e = engine("helicopter", 3);
    for (speed, alpha) in [(0.0f32, 0.0f32), (25.0, -5.0)] {
        (e.real[1], e.alpha) = (speed, alpha);
        e.attitude_changed();
        for _ in 0..e.steps_for(8.0) / 8 {
            advance(&mut e, 8).unwrap();
        }
        let r = e.rotors.good().next().unwrap().clone();
        let blow = -glam::Vec3::Y;
        let [_, found] = slipstream(&e, blow * 0.5 * e.chord());
        println!("V {speed}: thrust {:.0} N, wind {:.2} m/s, inlet {:.4}, air below {found:.1} m/s, vh {:.1}, cabin {:?}", r.thrust(), e.wind, e.pace.inlet, r.hover_speed(), e.metrics.mean);
        assert!((r.thrust() / (620.0 * 9.80665) - 1.0).abs() < 0.03);
        if speed == 0.0 {
            assert!((1.2..2.4).contains(&(found / r.hover_speed() as f32)));
            // The air pushes the cabin down.
            assert!(e.metrics.mean.x < 0.0);
        } else {
            assert!(!e.is_hovering() && (r.job.lean + 5f64.to_radians().sin()).abs() < 1e-3);
        }
        assert!(e.metrics.mean.abs().max_element() < 12.0);
    }
}

/// A rotor that comes into a running scene: its shaders are made by the worker, no frame waits for them, and with
/// the rotor gone the flow has no disc.
#[test]
#[ignore = "needs a GPU"]
fn a_rotor_joins_without_a_stop() {
    let mut e = engine("wing", 1);
    advance(&mut e, 8).unwrap();
    assert!(!e.sim.as_ref().unwrap().has_disc_shaders() && e.rotors_ready());
    let plain = e.scene.clone();
    let mut scene = (*plain).clone();
    let mut rotor = presets::get("propeller").unwrap().objects.remove(0);
    rotor.base.pos.x = -1.5;
    scene.objects.push(rotor);
    e.request(Arc::new(scene), Change::Geometry);
    let (start, mut longest) = (std::time::Instant::now(), 0f32);
    while e.sim.as_ref().unwrap().discs().is_empty() {
        let frame = std::time::Instant::now();
        e.update();
        e.tick(4, 16.0, None);
        longest = longest.max(frame.elapsed().as_secs_f32() * 1e3);
        assert!(start.elapsed().as_secs() < 60 && e.error.is_none());
        std::thread::sleep(std::time::Duration::from_millis(4));
    }
    println!("there after {:.2} s, longest frame {longest:.0} ms", start.elapsed().as_secs_f32());
    assert!(longest < 250.0);
    e.update();
    e.request(plain, Change::Geometry);
    wait_for_build(&mut e).unwrap();
    advance(&mut e, 4).unwrap();
    advance(&mut e, 4).unwrap();
    assert!(e.sim.as_ref().unwrap().discs().is_empty() && e.pace.inlet == e.speed && e.rotors.reports.is_empty());
}

/// Attitude, tunnel and free space of a scene file reach the first tunnel, and a blunt body gets
/// more space than a wing unless somebody chose.
#[test]
#[ignore = "needs a GPU"]
fn the_setup_of_a_file_is_there_from_the_start() {
    let mut wing = engine("wing", 1);
    advance(&mut wing, 8).unwrap();
    let sphere = engine("sphere", 1);
    assert_eq!((wing.tunnel.margin_for(&wing.scene), sphere.tunnel.margin_for(&sphere.scene)), (1.0, 2.0));
    let setup = Setup { alpha: 11.0, re: 2e6, margin: Some(1.7), turbulence: 0.0, ..Default::default() };
    let gpu = gpu::Cards::new(&k3d_sim::gpu::Wanted::from_env(), false).open().ok().unwrap();
    let mut e = Engine::new(&gpu.device, &gpu.queue, &gpu.adapter, wing.scene.clone(), Some(setup.conditions()), Some(1));
    wait_for_build(&mut e).unwrap();
    advance(&mut e, 8).unwrap();
    assert_eq!((e.alpha, e.turbulence, e.tunnel.margin_for(&e.scene)), (11.0, 0.0, 1.7));
    assert!(e.sim.as_ref().unwrap().domain().dx > 1.2 * wing.sim.as_ref().unwrap().domain().dx);
    // The grid cannot follow: what is shown is the number that it resolves.
    assert!(e.re_limited() && e.effective_re() < 5e5 && !wing.re_limited() && wing.effective_re() == 1e5);
}

fn wait_for_gpu(engine: &mut Engine) {
    engine.dev.poll(wgpu::PollType::wait_indefinitely()).unwrap();
    engine.update();
    assert_eq!(engine.error, None);
}

/// Extra time per picture with everything of the fast analysis shown. Alternating rounds, and
/// the median of their differences, because other programs may use the card as well.
#[test]
#[ignore = "needs a GPU"]
fn the_fast_analysis_on_the_wing_is_cheap() {
    let mut e = engine("wing", 1);
    e.render.resize(1600, 900);
    e.tick(8, 16.0, None);
    let request = wing::Request {
        scene: e.scene.clone(), playhead: 0.0, alpha: e.alpha, beta: e.beta, settings: Settings::default(),
    };
    e.lattice.report = Some(Arc::new(wing::report_for(request).unwrap()));
    let all = k3d_render::Lattice { loads: true, forces: true, span: true, downwash: true, transition: true, points: true, friction: false };
    for turning in [false, true] {
        let mut round = |on: bool| {
            e.view.lattice = if on { all } else { Default::default() };
            e.tick(0, 16.0, None);
            wait_for_gpu(&mut e);
            let clock = std::time::Instant::now();
            for i in 0..20 {
                e.camera.yaw += 0.01;
                if turning {
                    e.alpha += if i % 2 == 0 { 0.5 } else { -0.5 };
                }
                e.tick(0, 16.0, None);
                e.dev.poll(wgpu::PollType::wait_indefinitely()).unwrap();
            }
            assert_eq!(e.lattice.notes.load_range.is_some(), on);
            clock.elapsed().as_secs_f32() * 1e3 / 20.0
        };
        let mut extra: Vec<f32> = (0..15).map(|_| -round(false) + round(true)).collect();
        extra.sort_by(f32::total_cmp);
        println!("turning {turning}: {:.3} ms extra, quartiles {:.3} {:.3}", extra[7], extra[3], extra[11]);
        assert!(extra[7] < 0.8);
    }
}

#[test]
#[ignore = "needs a GPU"]
fn animation_follows_flow_time() {
    let mut e = engine("flap_demo", 1);
    e.tick(8, 16.0, None);
    let expected = 8.0 * e.speed / e.cells_per_chord() / e.anim_rate;
    assert!((e.playhead - expected).abs() < 1e-6, "{} {expected}", e.playhead);
    wait_for_gpu(&mut e);
}

#[test]
#[ignore = "needs a GPU"]
fn flow_survives_edits_but_not_a_new_tunnel() {
    let mut e = engine("wing", 1);
    e.tick(8, 16.0, None);
    let domain = *e.sim.as_ref().unwrap().domain();
    let before = e.world.clone();
    e.alpha = 11.0;
    e.attitude_changed();
    e.tick(4, 16.0, None);
    assert_ne!(e.world, before);

    let mut edited = (*e.scene).clone();
    let Shape::Wing(wing) = &mut edited.objects[0].shape else { panic!() };
    wing.taper = 0.9;
    let edited = Arc::new(edited);
    e.request(edited.clone(), Change::Geometry);
    wait_for_build(&mut e).unwrap();
    assert!(Arc::ptr_eq(&edited, &e.scene));
    assert_eq!(*e.sim.as_ref().unwrap().domain(), domain);
    assert_eq!(e.sim.as_ref().unwrap().steps_done(), 12);

    e.tunnel.million_cells = 3;
    e.request(edited, Change::Tunnel);
    wait_for_build(&mut e).unwrap();
    assert_ne!(*e.sim.as_ref().unwrap().domain(), domain);
    assert_eq!(e.sim.as_ref().unwrap().steps_done(), 0);
    e.tick(2, 16.0, None);
    wait_for_gpu(&mut e);
}

#[test]
#[ignore = "needs a GPU"]
fn refused_tunnel_keeps_the_running_one() {
    let mut e = engine("sphere", 1);
    e.tick(4, 16.0, None);
    e.tunnel.memory_budget = 1024;
    e.request(e.scene.clone(), Change::Tunnel);
    assert!(wait_for_build(&mut e).is_err());
    assert_eq!(e.sim.as_ref().unwrap().steps_done(), 4);
    e.tick(4, 16.0, None);
    wait_for_gpu(&mut e);
}

#[test]
#[ignore = "needs a GPU"]
fn newest_edit_wins_while_the_worker_is_busy() {
    let mut e = engine("wing", 1);
    for i in 0..40 {
        let mut scene = (*e.scene).clone();
        let Shape::Wing(wing) = &mut scene.objects[0].shape else { panic!() };
        wing.span = 3.0 + i as f32 * 0.04;
        e.request(Arc::new(scene), Change::Geometry);
        e.update();
        e.tick(2, 16.0, None);
    }
    wait_for_build(&mut e).unwrap();
    let Shape::Wing(wing) = &e.scene.objects[0].shape else { panic!() };
    assert!((wing.span - 4.56).abs() < 1e-5, "{}", wing.span);
    assert!((e.reference.unwrap().span - wing.span).abs() < 1e-4);
    wait_for_gpu(&mut e);
}

/// Shown scene of an engine after an edit that was displayed at once and then sent to the worker.
fn edit_at_once(e: &mut Engine, change: impl FnOnce(&mut k3d_geom::scene::Scene)) -> Arc<k3d_geom::scene::Scene> {
    let mut scene = (*e.scene).clone();
    change(&mut scene);
    let scene = Arc::new(scene);
    e.show_edited(scene.clone());
    scene
}

/// The scene's choice reaches the solver, a change restarts the averages, and without the memory
/// for the layer the walls stay turbulent.
#[test]
#[ignore = "needs a GPU"]
fn surface_flow_follows_the_scene() {
    let mut e = engine("sphere", 1);
    advance(&mut e, 8).unwrap();
    assert!(e.laminar && e.sim.as_ref().unwrap().params().laminar);
    e.metrics.polar.insert(0, Default::default());
    edit_at_once(&mut e, |s| s.surface = SurfaceFlow::Turbulent);
    advance(&mut e, 8).unwrap();
    assert!(!e.laminar && !e.sim.as_ref().unwrap().params().laminar && e.metrics.polar.is_empty());
    edit_at_once(&mut e, |s| s.surface = SurfaceFlow::Auto);
    e.re = 1e7;
    advance(&mut e, 8).unwrap();
    let re = e.effective_re();
    assert_eq!(e.laminar, re < k3d_geom::scene::DRAG_CRISIS, "{re}");
    e.re = 1e5;
    e.tunnel.memory_budget = Solver::memory_bytes(e.sim.as_ref().unwrap().domain(), e.tunnel.compact);
    advance(&mut e, 8).unwrap();
    assert!(!e.laminar && e.laminar_too_large());
}

#[test]
#[ignore = "needs a GPU"]
fn late_results_do_not_undo_newer_edits() {
    let mut e = engine("wing", 1);
    let moved = edit_at_once(&mut e, |s| s.objects[0].base.pos.x = 0.1);
    e.request(moved, Change::Geometry);
    // A new colour while the worker is busy with the move. Nothing else is sent.
    let painted = edit_at_once(&mut e, |s| s.objects[0].color = [1.0, 0.0, 0.0]);
    wait_for_build(&mut e).unwrap();
    assert!(Arc::ptr_eq(&e.scene, &painted));
    assert_eq!(e.parts[0].color, [1.0, 0.0, 0.0]);
    assert_eq!(e.scene.objects[0].base.pos.x, 0.1);
}

#[test]
#[ignore = "needs a GPU"]
fn new_tunnel_does_not_swallow_a_loading_scene() {
    let mut e = engine("wing", 1);
    let car = Arc::new(presets::get("car").unwrap());
    e.request(car.clone(), Change::Scene);
    e.tunnel.million_cells = 3;
    e.request(car.clone(), Change::Tunnel);
    let mut loaded = false;
    while e.is_building() {
        loaded |= e.update();
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    assert_eq!(e.error, None);
    assert!(loaded && Arc::ptr_eq(&e.scene, &car));
    // The layers of a blunt body, so the view was fitted too.
    assert_eq!(e.view.body.color, k3d_render::BodyColor::Neutral);

    // A scene that was refused is still loaded by the request after it.
    e.tunnel.memory_budget = 1024;
    let sphere = Arc::new(presets::get("sphere").unwrap());
    e.request(sphere.clone(), Change::Scene);
    assert!(wait_for_build(&mut e).is_err());
    assert!(Arc::ptr_eq(&e.scene, &car));
    // Turning the old model out of its box asks for nothing.
    e.alpha = 80.0;
    e.attitude_changed();
    e.tick(2, 16.0, None);
    std::thread::sleep(std::time::Duration::from_millis(300));
    e.update();
    assert!(!e.is_building());
    e.alpha = 0.0;
    e.tunnel.memory_budget = 4 << 30;
    e.request(sphere.clone(), Change::Geometry);
    wait_for_build(&mut e).unwrap();
    assert!(Arc::ptr_eq(&e.scene, &sphere) && !e.scene.objects.is_empty());
}

#[test]
#[ignore = "needs a GPU"]
fn layers_are_remembered_per_kind_of_model() {
    let mut e = engine("wing", 1);
    e.view.streamlines.on = true;
    e.view.vortices.on = false;
    // The palette is one choice for all models.
    e.view.palette = k3d_render::Palette::RedBlue;
    use k3d_render::BodyColor::{Cp, Neutral};
    for (preset, streamlines, color) in [("car", true, Neutral), ("wing", true, Cp), ("car", false, Neutral)] {
        e.request(Arc::new(presets::get(preset).unwrap()), Change::Scene);
        wait_for_build(&mut e).unwrap();
        assert_eq!((e.view.streamlines.on, e.view.body.color), (streamlines, color), "{preset}");
        assert!(!e.view.vortices.on && e.view.palette == k3d_render::Palette::RedBlue);
        if preset == "car" {
            e.view.streamlines.on = false;
        }
    }
    let [body, wing] = e.looks();
    assert!([&body, &wing].iter().all(|v| v.as_ref().unwrap().palette == k3d_render::Palette::RedBlue));
    assert!(!body.unwrap().streamlines.on && wing.unwrap().streamlines.on);
}

#[test]
#[ignore = "needs a GPU"]
fn paused_flow_draws_only_changes() {
    let mut e = engine("wing", 1);
    for _ in 0..30 {
        e.tick(4, 16.0, None);
        wait_for_gpu(&mut e);
    }
    // The loads of the last frame that ran still arrive.
    e.tick(0, 16.0, None);
    let (steps, step_ms, draws) = (e.controller.steps, e.controller.step_ms(), e.draws);
    for _ in 0..50 {
        e.tick(0, 66.0, None);
        wait_for_gpu(&mut e);
    }
    assert_eq!(e.draws, draws);
    assert_eq!((e.controller.steps, e.controller.step_ms()), (steps, step_ms));
    e.camera.orbit(0.1, 0.0);
    e.tick(0, 66.0, None);
    e.tick(0, 66.0, None);
    e.view.smoke.on ^= true;
    e.tick(0, 66.0, None);
    e.alpha = 9.0;
    e.attitude_changed();
    e.tick(0, 66.0, None);
    e.tick(0, 66.0, None);
    assert_eq!(e.draws, draws + 3);
    wait_for_gpu(&mut e);
}

#[test]
#[ignore = "needs a GPU"]
fn lost_device_stops_the_engine_without_a_panic() {
    let mut e = engine("wing", 1);
    e.tick(4, 16.0, None);
    e.dev.destroy();
    // A real loss is reported at once, this one when the queue is empty.
    let _ = e.dev.poll(wgpu::PollType::wait_indefinitely());
    for _ in 0..20 {
        e.update();
        e.tick(4, 16.0, None);
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
    assert!(e.lost && e.sim.is_none());
    e.request(e.scene.clone(), Change::Tunnel);
    assert!(!e.is_building());
}

#[test]
#[ignore = "needs a GPU"]
fn full_memory_stops_the_flow_until_a_new_tunnel() {
    let mut e = engine("wing", 1);
    e.handle_gpu_event(GpuEvent::OutOfMemory);
    e.tick(4, 16.0, None);
    assert!(e.sim.is_none() && e.error.take().is_some());
    e.request(e.scene.clone(), Change::Geometry);
    wait_for_build(&mut e).unwrap();
    e.tick(4, 16.0, None);
    assert_eq!(e.sim.as_ref().unwrap().steps_done(), 4);
    wait_for_gpu(&mut e);
}

/// Rain and dust: the model catches a share of it, the counts start anew when it turns, and nothing is
/// left behind when the layer is switched off.
#[test]
#[ignore = "needs a GPU"]
fn the_catch_starts_anew_when_the_model_turns() {
    let mut e = engine("wing", 1);
    let patch = serde_json::json!({"drops": {"on": true, "kind": "Cloud"}, "body": {"color": "Catch"}});
    film::patch_view(&mut e.view, &patch).unwrap();
    let run = |e: &mut Engine, passages: f32| {
        for _ in 0..e.steps_for(passages) / 10 {
            e.tick(10, 16.0, None);
            wait_for_gpu(e);
        }
        e.render.caught().unwrap()
    };
    let small = run(&mut e, 5.0);
    let share = small.efficiency().unwrap();
    println!("cloud: {small:?} {share:.3}, Stokes number {:.3}", e.stokes_number());
    assert!((0.05..0.5).contains(&share));
    e.alpha += 3.0;
    e.attitude_changed();
    assert!(run(&mut e, 0.5).wind < 1.0);
    // Rain hardly notices the air.
    e.view.drops.kind = k3d_render::DropKind::Rain;
    let rain = run(&mut e, 2.0);
    println!("rain: {rain:?}");
    assert!(rain.efficiency().unwrap() > 0.95 && !e.catch_too_large());
    e.real = [3.0, 10.0];
    assert!((e.stokes_number() - 201.56 / 20.0).abs() < 0.1);
    e.follow_drop(e.pivot);
    run(&mut e, 6.0);
    // The air beside it may linger in the slow layer on the wing.
    let path = e.render.track().unwrap();
    assert!(path.heavy.last().unwrap().end == 1.0 && path.air.len() > 50);
    e.view.drops.on = false;
    e.tick(4, 16.0, None);
    assert!(e.render.caught().is_none() && e.error.is_none());
}

/// Two flows side by side, both built and at their first step.
fn pair(first: &str, second: &str) -> (Engine, Pair) {
    pair_with(first, presets::get(second).unwrap())
}

fn pair_with(first: &str, second: k3d_geom::scene::Scene) -> (Engine, Pair) {
    let mut a = engine(first, 1);
    let mut b = Pair::new(&mut a, Arc::new(second), 1);
    b.engine.render.resize(300, 180);
    wait_for_both(&mut a, &mut b);
    (a, b)
}

fn wait_for_both(a: &mut Engine, b: &mut Pair) {
    let start = std::time::Instant::now();
    loop {
        a.update();
        if b.follow(a) && !a.is_building() && !b.engine.is_building() {
            break;
        }
        assert!(start.elapsed().as_secs() < 60 && a.error.is_none() && b.engine.error.is_none());
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
}

/// One frame of both, finished.
fn advance_both(a: &mut Engine, b: &mut Pair, steps: u32) {
    if !b.follow(a) {
        wait_for_both(a, b);
    }
    a.tick(steps, 16.0, None);
    b.tick(a, steps, 16.0);
    wait_for_gpu(a);
    assert_eq!(b.engine.error, None);
}

/// The same design on both sides gives the same flow, the same forces and the same picture to the
/// last bit, also after a turn, and the first flow is the one that runs without a second.
#[test]
#[ignore = "needs a GPU"]
fn equal_designs_have_equal_flows() {
    equal_flows("winglet");
    // With a disc in it, whose loads come from a thread of each side.
    equal_flows("propeller_wing");
}

fn equal_flows(preset: &str) {
    let (mut a, mut b) = pair(preset, preset);
    let mut alone = engine(preset, 1);
    assert_eq!(a.sim.as_ref().unwrap().domain(), alone.sim.as_ref().unwrap().domain());
    for e in [&mut a, &mut alone] {
        e.view.smoke.on = true;
        e.view.streamlines.on = true;
        e.camera.orbit(0.2, 0.1);
    }
    for frame in 0..90 {
        if frame == 50 {
            for e in [&mut a, &mut alone] {
                e.alpha = 9.0;
                e.attitude_changed();
            }
        }
        let steps = 4 + frame % 5;
        advance_both(&mut a, &mut b, steps);
        alone.finish_rotors();
        alone.tick(steps, 16.0, None);
        wait_for_gpu(&mut alone);
        if frame % 30 == 29 {
            assert!(pixels(&a).unwrap() == pixels(&b.engine).unwrap(), "pictures differ in frame {frame}");
        }
    }
    // The demo turns the model and changes the wind all the time, without a jump at its start or end.
    for frame in 0..60 {
        for e in [&mut a, &mut alone] {
            if frame < 50 {
                e.driven = true;
                (e.alpha, e.speed) = (e.alpha + 0.1, e.speed + 1e-4);
                e.control_override = Some(frame as f32 * 0.2);
            } else if e.driven {
                (e.driven, e.control_override) = (false, None);
                e.attitude_changed();
            }
        }
        advance_both(&mut a, &mut b, 6);
        alone.finish_rotors();
        alone.tick(6, 16.0, None);
        wait_for_gpu(&mut alone);
    }
    assert!(pixels(&a).unwrap() == pixels(&b.engine).unwrap());
    let samples = |e: &Engine| e.metrics.recorded.iter().map(|(t, v)| (t.to_bits(), v.to_array().map(f32::to_bits))).collect::<Vec<_>>();
    assert!(samples(&a).len() > 80);
    assert_eq!(samples(&a), samples(&b.engine));
    assert_eq!(samples(&a), samples(&alone));
    assert_eq!((b.engine.shift, a.metrics.mean), (glam::Vec3::ZERO, b.engine.metrics.mean));
}

/// The thin fins act on the air, about as much as the fast analysis says, and two equal rockets have equal flows.
#[test]
#[ignore = "needs a GPU"]
fn a_rocket_flies_like_its_analysis() {
    let (mut a, mut b) = pair("rocket", "rocket");
    let steps = a.steps_for(4.0) / 8;
    for _ in 0..steps {
        advance_both(&mut a, &mut b, 8);
    }
    assert_eq!(a.metrics.mean, b.engine.metrics.mean);
    assert!(pixels(&a).unwrap() == pixels(&b.engine).unwrap());
    let (cn, centre) = rocket::flow_values(a.metrics.mean, a.alpha);
    let r = RocketReport::of(&a.scene, a.real[0], a.real[1], a.alpha, 0.0).unwrap();
    let (fast, x) = r.state.as_ref().unwrap().lift.at(r.angle).unwrap();
    let ratio = cn / fast as f32;
    let off = f64::from(centre.unwrap()) * r.rocket.length - x;
    println!("{:.1} cells across: CN {cn:.2} / {fast:.2}, centre off by {:+.2} calibres", a.cells_across(), off / r.rocket.diameter);
    assert!((0.6..1.6).contains(&ratio) && off.abs() < 2.0 * r.rocket.diameter, "{ratio} {off}");
}

/// Breaks that leave the shape as it is leave the simulated flow and its forces as they are, to the last bit.
#[test]
#[ignore = "needs a GPU"]
fn a_wing_with_idle_breaks_has_the_same_flow() {
    for preset in ["winglet", "airliner"] {
        let mut split = presets::get(preset).unwrap();
        for o in &mut split.objects {
            if let Shape::Wing(p) = &mut o.shape {
                while p.add_break().is_some() {}
            }
        }
        let (mut a, mut b) = pair_with(preset, split);
        for frame in 0..60 {
            advance_both(&mut a, &mut b, 4 + frame % 5);
        }
        let samples = |e: &Engine| e.metrics.recorded.iter().map(|(t, v)| (t.to_bits(), v.to_array().map(f32::to_bits))).collect::<Vec<_>>();
        println!("{preset}: {} samples, CL {}", samples(&a).len(), a.metrics.mean.x);
        assert!(samples(&a).len() > 30 && samples(&a) == samples(&b.engine));
        assert!(pixels(&a).unwrap() == pixels(&b.engine).unwrap());
    }
}

/// One box for two designs, noses alike between the cells, conditions from the first; a new design,
/// a reset and the end leave both in step.
#[test]
#[ignore = "needs a GPU"]
fn two_designs_share_box_time_and_air() {
    let (mut a, mut b) = pair("wing", "delta");
    advance_both(&mut a, &mut b, 8);
    let same = |a: &Engine, b: &Pair| {
        let (p, q) = (a.sim.as_ref().unwrap(), b.engine.sim.as_ref().unwrap());
        assert_eq!((p.domain().n, p.domain().dx, p.domain().origin), (q.domain().n, q.domain().dx, q.domain().origin));
        assert_eq!(p.steps_done(), q.steps_done());
        assert!(q.domain().dx * 0.51 >= b.engine.shift.length() / 1.42);
        p.steps_done()
    };
    assert_eq!(same(&a, &b), 8);
    assert_ne!(b.engine.shift, glam::Vec3::ZERO);
    let nose = |e: &Engine| {
        let at = k3d_geom::scene::attitude(e.alpha, e.beta, e.pivot).transform_point3(e.scene.nose().unwrap()) + e.shift;
        a.sim.as_ref().unwrap().domain().to_cell(at)
    };
    let apart = nose(&a) - nose(&b.engine);
    assert!((apart - apart.round()).truncate().abs().max_element() < 0.02, "{apart}");
    a.alpha = 12.0;
    a.attitude_changed();
    (a.re, a.speed) = (3e5, 0.07);
    a.invalidate();
    a.view.slices.z.on = true;
    advance_both(&mut a, &mut b, 8);
    let e = &b.engine;
    assert_eq!((e.alpha, e.re, e.speed, e.view.slices.z.on, e.camera), (12.0, 3e5, 0.07, true, a.camera));
    // Another B keeps the flow, a reset takes both back.
    b.set_design(&mut a, Arc::new(presets::get("winglet").unwrap()));
    wait_for_both(&mut a, &mut b);
    advance_both(&mut a, &mut b, 8);
    assert!(same(&a, &b) >= 24 && b.engine.scene.name == "winglet");
    a.reset();
    advance_both(&mut a, &mut b, 4);
    assert_eq!(same(&a, &b), 4);
    // While another scene is on its way to A, B waits instead of starting anew in every frame.
    a.request(Arc::new(presets::get("delta").unwrap()), Change::Scene);
    assert!(!b.follow(&mut a) && b.engine.sim.as_ref().unwrap().steps_done() == 4);
    wait_for_both(&mut a, &mut b);
    advance_both(&mut a, &mut b, 4);
    assert_eq!(same(&a, &b), 4);
    // The ground belongs to the air: B gets it too, and stands on it at the same height.
    let mut on_belt = (*a.scene).clone();
    on_belt.ground = true;
    a.request(Arc::new(on_belt), Change::Tunnel);
    wait_for_both(&mut a, &mut b);
    advance_both(&mut a, &mut b, 4);
    assert!(b.engine.scene.ground && !b.design().ground);
    let lowest = |e: &Engine| e.bounds().unwrap().0.y;
    assert!((lowest(&a) - lowest(&b.engine)).abs() < 1e-4, "{} {}", lowest(&a), lowest(&b.engine));
    // Afterwards the first flow has its tunnel back.
    b.end(&mut a, (3, 2 << 30));
    a.request(a.scene.clone(), Change::Tunnel);
    wait_for_build(&mut a).unwrap();
    assert!(!a.is_paired() && a.sim.as_ref().unwrap().domain().cells() > 2_000_000);
    advance(&mut a, 4).unwrap();
}

/// Neither a full memory nor a lost card makes the second flow panic.
#[test]
#[ignore = "needs a GPU"]
fn a_lost_card_stops_both_flows() {
    let (mut a, mut b) = pair("wing", "sphere");
    advance_both(&mut a, &mut b, 4);
    a.handle_gpu_event(GpuEvent::OutOfMemory);
    assert!(a.out_of_memory && !b.follow(&mut a));
    a.request(a.scene.clone(), Change::Tunnel);
    a.error = None;
    wait_for_both(&mut a, &mut b);
    advance_both(&mut a, &mut b, 4);
    a.dev.destroy();
    let _ = a.dev.poll(wgpu::PollType::wait_indefinitely());
    for _ in 0..20 {
        a.update();
        b.follow(&mut a);
        a.tick(4, 16.0, None);
        b.tick(&a, 4, 16.0);
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
    assert!(a.lost);
}

fn play_at(e: &mut Engine, at: f32) -> Vec<u8> {
    let Deck::Playing(p) = &mut e.deck else { panic!("no recording") };
    (p.running, p.at) = (false, at);
    advance(e, 7).unwrap();
    pixels(e).unwrap()
}

/// Mean and largest difference of two pictures, of 255.
fn apart(a: &[u8], b: &[u8]) -> (f32, u8) {
    let each = || a.iter().zip(b).map(|(a, b)| a.abs_diff(*b));
    (each().map(f32::from).sum::<f32>() / a.len() as f32, each().max().unwrap_or(0))
}

/// A recording looks like the flow it was taken of, also between its moments, after a file, and with a moving body.
#[test]
#[ignore = "needs a GPU"]
fn a_recording_shows_the_flow() {
    for preset in ["wing", "sphere", "flap_demo"] {
        let mut e = engine(preset, 1);
        let live = e.view.clone();
        let cells = e.sim.as_ref().unwrap().domain().cells();
        e.record(2.0, 3);
        wait_for_build(&mut e).unwrap();
        // The pictures of the flow itself while it is recorded, with the second they belong to.
        let mut seen: Vec<(f32, Vec<u8>)> = vec![];
        for _ in 0..100_000 {
            let before = e.tape_progress().map_or(0.0, |p| p.done);
            advance(&mut e, 1).unwrap();
            let Some(p) = e.tape_progress() else { break };
            if p.done > before && seen.len() < 3 && p.done > 0.5 * (seen.len() + 1) as f32 {
                let Deck::Taking(_) = &e.deck else { break };
                let exact = e.taking_second().unwrap();
                // Meanwhile the volume smoke is not brought to every picture.
                (0..4).for_each(|_| e.submit(0, None, false));
                seen.push((exact, pixels(&e).unwrap()));
            }
        }
        let Deck::Playing(p) = &e.deck else { panic!("{preset}: nothing recorded") };
        let tape = p.tape.clone();
        // Like the live flow it begins with the volume smoke alone; the lines are there all the same.
        assert!(!live.smoke.on && !e.view.smoke.on && e.view.vortices.on, "{preset}");
        e.view.smoke.on = true;
        assert!((tape.seconds() - 2.0).abs() < 0.03 && tape.poses.len() == 61 && tape.loads.len() > 50, "{preset}: {} s, {} loads", tape.seconds(), tape.loads.len());
        assert!(tape.has_cloud() && tape.shots.iter().all(|s| s.cloud.len() > 1000), "{preset}: no volume smoke");
        assert!(tape.shots[0].cells.len() > 1000 && e.sim.as_ref().unwrap().domain().cells() > 2 * cells);
        for (at, picture) in &seen {
            let again = play_at(&mut e, *at);
            let elsewhere = play_at(&mut e, at + 0.3);
            let (near, far) = (apart(picture, &again), apart(picture, &elsewhere));
            println!("{preset} at {at:.3} s: {near:?}, 0.3 s later {far:?}");
            assert!(near.0 < 0.25 * far.0 && near.0 < 0.6, "{preset} at {at}: {near:?} against {far:?}");
        }
        // Into a file and back, on an engine that knows nothing of it.
        let path = std::env::temp_dir().join(format!("kutta3d-check-{}.k3rec", std::process::id()));
        tape.save(&path, &Default::default()).unwrap();
        let (other, _) = Tape::load(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        // JSON may lose the last digit of the clocks.
        assert!(other.about == tape.about && other.poses == tape.poses && other.loads == tape.loads, "{preset}");
        assert!(other.shots.iter().zip(&tape.shots).all(|(a, b)| a.words == b.words && a.cells == b.cells && a.cloud == b.cloud && (a.clock - b.clock).abs() < 1e-12), "{preset}");
        let camera = e.camera;
        let here = play_at(&mut e, 1.013);
        e.go_live();
        wait_for_build(&mut e).unwrap();
        advance(&mut e, 1).unwrap();
        assert!(e.is_live() && e.view == live && e.sim.as_ref().unwrap().domain().cells() == cells, "{preset}");
        let setup = Conditions { alpha: e.alpha, beta: e.beta, re: e.re, speed: e.speed, turbulence: e.turbulence, margin: None, clearance: e.tunnel.clearance, real: e.real, surface: e.surface };
        let mut fresh = engine("cylinder", 1);
        fresh.set_conditions(&setup);
        fresh.load_tape(Arc::new(other));
        wait_for_build(&mut fresh).unwrap();
        fresh.camera = camera;
        advance(&mut fresh, 0).unwrap();
        assert!(!fresh.view.smoke.on && fresh.view.vortices.on, "{preset}");
        fresh.view.smoke.on = true;
        let there = play_at(&mut fresh, 1.013);
        let d = apart(&here, &there);
        println!("{preset} from a file: {d:?}");
        assert!(d.0 < 0.05, "{preset}: {d:?}");
        // Another angle is another flow.
        fresh.alpha += 1.0;
        fresh.attitude_changed();
        advance(&mut fresh, 1).unwrap();
        assert!(fresh.is_live());
    }
}

/// Near hover the wind is much slower than the air that the rotor moves. A recording knows that, whoever opens it.
#[test]
#[ignore = "needs a GPU"]
fn a_recorded_rotor_looks_the_same_from_a_file() {
    let mut e = engine("helicopter", 1);
    assert!(e.pace.wind() == 1.0 || e.pace.wind() < 0.5);
    e.record(2.0, 1);
    for _ in 0..100_000 {
        if advance(&mut e, 1).is_err() || matches!(e.deck, Deck::Playing(_)) {
            break;
        }
    }
    let Deck::Playing(p) = &e.deck else { panic!("nothing recorded") };
    let tape = p.tape.clone();
    let (pace, wind) = (e.pace, e.wind);
    assert!(pace.wind() < 0.5 && tape.has_cloud(), "{pace:?}");
    e.view.smoke.on = true;
    // Half way between two moments.
    let at = 0.5 * (tape.poses[30].at + tape.poses[31].at);
    let here = play_at(&mut e, at);
    let path = std::env::temp_dir().join(format!("kutta3d-rotor-{}.k3rec", std::process::id()));
    tape.save(&path, &Default::default()).unwrap();
    let (tape, _) = Tape::load(&path).unwrap();
    std::fs::remove_file(&path).unwrap();
    // As a film does: an engine that has seen no flow.
    let mut fresh = engine("sphere", 1);
    fresh.load_tape(Arc::new(tape));
    wait_for_build(&mut fresh).unwrap();
    fresh.camera = e.camera;
    advance(&mut fresh, 0).unwrap();
    fresh.view.smoke.on = true;
    let there = play_at(&mut fresh, at);
    println!("midway, from a file: {:?}", apart(&here, &there));
    assert!(apart(&here, &there).0 < 0.02 && (fresh.pace, fresh.wind) == (pace, wind), "{:?} instead of {pace:?}", fresh.pace);
}

/// Real recordings with unusual settings, into a file and back.
#[test]
#[ignore = "needs a GPU"]
fn whatever_is_recorded_can_be_read_again() {
    let path = std::env::temp_dir().join(format!("kutta3d-kinds-{}.k3rec", std::process::id()));
    // Preset, speed of the real thing and of the inlet, seconds, volume smoke, particles of lines of the user's own.
    let kinds = [
        ("wing", 0.0, 0.08, 20.0, true, None),
        ("car", 30.0, 0.12, 0.0, true, Some((1_000_000, true))),
        ("helicopter", 0.0, 0.08, 2.0, true, Some((10_000, false))),
        ("sphere", 300.0, 0.02, 2.0, false, None),
        ("rocket", 0.0, 0.12, 2.0, true, None),
    ];
    for (preset, real, inlet, seconds, cloud, lines) in kinds {
        let mut e = engine(preset, 1);
        (e.real[1], e.speed, e.view.vortices.on) = (real, inlet, cloud);
        if let Some((particles, inlet)) = lines {
            (e.view.smoke.on, e.view.smoke.particles, e.view.smoke.inlet) = (true, particles, inlet);
        }
        advance(&mut e, 1).unwrap();
        e.record(seconds, 1);
        while !matches!(e.deck, Deck::Playing(_)) {
            advance(&mut e, 1).unwrap();
        }
        let Deck::Playing(p) = &e.deck else { unreachable!() };
        let d = p.tape.about.domain;
        println!("{preset}: {:.1} s, symmetric {}, ground {}, {:?}, wind {}", p.tape.seconds(), d.symmetric, d.ground, e.pace, e.wind);
        p.tape.save(&path, &Default::default()).unwrap();
        let (other, _) = Tape::load(&path).unwrap_or_else(|why| panic!("{preset}: {why}"));
        assert!(other.about == p.tape.about && other.shots.len() == p.tape.shots.len() && other.has_cloud() == cloud, "{preset}");
        assert!(p.tape.loads.iter().all(|l| l[0] <= p.tape.seconds()), "{preset}");
        // What went before says nothing about a file that is silent about the wind.
        let mut silent = other;
        silent.about.air = None;
        e.load_tape(Arc::new(silent));
        wait_for_build(&mut e).unwrap();
        advance(&mut e, 0).unwrap();
        assert!(e.pace.wind() == 1.0 && matches!(e.deck, Deck::Playing(_)), "{preset}");
    }
    std::fs::remove_file(&path).unwrap();
}

/// The size told beforehand comes from the smoke of the present flow, even if that stands still.
#[test]
#[ignore = "needs a GPU"]
fn the_size_of_a_recording_is_told_beforehand() {
    let mut e = engine("wing", 1);
    e.alpha = 30.0;
    e.attitude_changed();
    assert!(e.watch_smoke(), "nothing is known yet");
    for _ in 0..300 {
        advance(&mut e, 8).unwrap();
    }
    let guess = e.tape_cost(2.0, 1).bytes;
    let draws = e.draws;
    let looks = (0..100).take_while(|_| {
        let waits = e.watch_smoke();
        e.dev.poll(wgpu::PollType::wait_indefinitely()).unwrap();
        waits
    });
    assert!(looks.count() < 10 && e.draws == draws);
    let told = e.tape_cost(2.0, 1).bytes;
    e.record(2.0, 1);
    while !matches!(e.deck, Deck::Playing(_)) {
        advance(&mut e, 1).unwrap();
    }
    let Deck::Playing(p) = &e.deck else { unreachable!() };
    println!("{told} bytes told, {guess} without a look, {} taken", p.tape.size());
    assert!(told != guess && (told as f32 / p.tape.size() as f32 - 1.0).abs() < 0.1);
}

/// Room and faithfulness of the volume smoke in recordings. `KUTTA3D_MEASURE` holds presets, million cells, angle and distance
/// of the camera (1: as usual), such as `wing 30 16 1;rocket 30 4 0.5`; `KUTTA3D_RECORD` a folder for the pictures.
#[test]
#[ignore = "measures"]
fn how_much_smoke_a_recording_holds() {
    let Ok(runs) = std::env::var("KUTTA3D_MEASURE") else { return };
    let folder = std::env::var("KUTTA3D_RECORD").ok();
    let save = |name: String, picture: &[u8]| {
        if let Some(folder) = &folder {
            image::save_buffer(format!("{folder}/{name}.png"), picture, 1280, 720, image::ColorType::Rgba8).unwrap();
        }
    };
    for run in runs.split(';') {
        let v: Vec<&str> = run.split_whitespace().collect();
        let [preset, cells, alpha, distance] = v[..] else { panic!("four values") };
        let mut e = engine(preset, 1);
        e.alpha = alpha.parse().unwrap();
        e.attitude_changed();
        e.render.resize(1280, 720);
        e.camera.dist *= distance.parse::<f32>().unwrap();
        let clock = std::time::Instant::now();
        e.record(2.0, cells.parse().unwrap());
        wait_for_build(&mut e).unwrap();
        let mut seen = vec![];
        for _ in 0..100_000 {
            advance(&mut e, 1).unwrap();
            let Some(p) = e.tape_progress() else { break };
            if p.done > 0.6 && seen.len() < 4 {
                (0..4).for_each(|_| e.submit(0, None, false));
                seen.push((e.taking_second().unwrap(), pixels(&e).unwrap()));
            }
        }
        e.view.smoke.on = true;
        let Deck::Playing(p) = &e.deck else { panic!("{preset}: nothing recorded") };
        let (tape, took, d) = (p.tape.clone(), clock.elapsed().as_secs_f32(), *e.sim.as_ref().unwrap().domain());
        let newest = &tape.shots[tape.shots.len() - 1].cloud;
        let share = newest[0] as f32 * 64.0 * newest[1].pow(3) as f32 / d.cells() as f32;
        let all: usize = tape.shots.iter().map(|s| 4 * s.cloud.len()).sum();
        println!(
            "{run}: {:.1} M cells, {took:.0} s, {:.2} cells between two moments, scale {}, smoke in {:.1} % of the tunnel, {:.0} MB in 10 s beside {:.0} MB",
            d.cells() as f32 / 1e6, tape.about.pace / crate::flow::tape::RATE, newest[1], 100.0 * share,
            all as f32 / tape.shots.len() as f32 * 301.0 / 1e6, (tape.size() - all as u64) as f32 / tape.shots.len() as f32 * 301.0 / 1e6
        );
        for (i, (at, picture)) in seen.iter().enumerate() {
            let again = play_at(&mut e, *at);
            let later = apart(picture, &play_at(&mut e, at + 0.3));
            println!("  {:.2} of the way between two: {:?}, 0.3 s later {later:?}", (at * crate::flow::tape::RATE).fract(), apart(picture, &again));
            save(format!("{preset}-{i}-live"), picture);
            save(format!("{preset}-{i}-recorded"), &again);
        }
    }
}

/// Whatever ends a recording gives back the flow, its layers and its cells.
#[test]
#[ignore = "needs a GPU"]
fn a_recording_ends_in_the_live_flow() {
    let mut e = engine("wing", 1);
    let (view, box_) = (e.view.clone(), *e.sim.as_ref().unwrap().domain());
    let run = |e: &mut Engine, until: &dyn Fn(&Engine) -> bool| {
        for _ in 0..20_000 {
            if until(e) {
                return;
            }
            wait_for_build(e).unwrap();
            advance(e, 1).unwrap();
        }
        panic!("it takes too long");
    };
    let is_back = |e: &mut Engine, why: &str| {
        wait_for_build(e).unwrap();
        advance(e, 8).unwrap();
        assert!(e.is_live() && e.view == view && *e.sim.as_ref().unwrap().domain() == box_ && e.tunnel.million_cells == 1, "{why}");
        assert!(e.render.next_shot().is_none(), "{why}");
    };
    // Given up while the tunnel is being built, while the flow settles, and while moments are taken.
    e.record(3.0, 3);
    e.go_live();
    is_back(&mut e, "at once");
    e.record(3.0, 3);
    run(&mut e, &|e| e.tape_progress().is_some_and(|p| p.share > 0.1));
    assert!(e.tape_progress().unwrap().warming);
    e.finish_tape();
    assert!(!e.is_live(), "there is nothing to show yet");
    e.go_live();
    is_back(&mut e, "settling");
    // On the grid that is there already, and ended early.
    e.record(3.0, 1);
    assert!(!e.is_building());
    run(&mut e, &|e| e.tape_progress().is_some_and(|p| p.done > 0.5));
    e.finish_tape();
    run(&mut e, &|e| matches!(e.deck, Deck::Playing(_)));
    let Deck::Playing(p) = &e.deck else { unreachable!() };
    assert!((0.5..1.0).contains(&p.tape.seconds()));
    // It runs by the clock, over the end and on from the beginning.
    let length = p.tape.seconds();
    for _ in 0..(length / 0.1) as usize + 2 {
        e.tick(0, 100.0, None);
    }
    let Deck::Playing(p) = &e.deck else { panic!("it ended") };
    assert!(p.at < 0.35 && p.running);
    // Another design in the flow.
    let mut scene = (*e.scene).clone();
    scene.objects[0].base.pos.y += 0.01;
    e.show_edited(Arc::new(scene));
    e.pose_jumped();
    advance(&mut e, 1).unwrap();
    is_back(&mut e, "an edit");
    // A setting changed behind its back: with a word to the user.
    e.record(3.0, 1);
    run(&mut e, &|e| e.tape_progress().is_some_and(|p| p.share > 0.05));
    e.turbulence = 3.0;
    e.tick(1, 16.0, None);
    assert!(e.is_live() && e.error.take().is_some());
    // However long somebody asks for, it is a recording that can be made.
    e.record(f32::INFINITY, 1);
    assert!(matches!(&e.deck, Deck::Taking(t) if t.seconds == 20.0));
    e.go_live();
    wait_for_build(&mut e).unwrap();
    // A moment that never arrives ends it with a word to the user: with what there is, or in the live flow.
    e.record(3.0, 1);
    run(&mut e, &|e| e.tape_progress().is_some_and(|p| p.done > 0.3));
    e.cut_short(ShotError::Lost);
    assert!(e.error.take().is_some());
    assert!(matches!(&e.deck, Deck::Playing(p) if p.tape.shots.len() == p.tape.poses.len() && p.tape.seconds() > 0.1));
    advance(&mut e, 1).unwrap();
    e.go_live();
    wait_for_build(&mut e).unwrap();
    e.record(3.0, 1);
    run(&mut e, &|e| e.tape_progress().is_some_and(|p| p.share > 0.05));
    e.cut_short(ShotError::Memory);
    assert!(e.error.take().is_some() && e.is_live());
    wait_for_build(&mut e).unwrap();
    // Lines that were on in the flow are on in the recording.
    e.view.smoke.on = true;
    e.record(3.0, 1);
    run(&mut e, &|e| e.tape_progress().is_some_and(|p| p.done > 0.3));
    e.finish_tape();
    run(&mut e, &|e| matches!(e.deck, Deck::Playing(_)));
    assert!(e.view.smoke.on && e.view.vortices.on);
    e.go_live();
    wait_for_build(&mut e).unwrap();
    assert!(e.view.smoke.on);
    e.view.smoke.on = false;
    // Without the volume smoke in the flow there is none in the recording, and it cannot be switched on there.
    e.view.vortices.on = false;
    wait_for_build(&mut e).unwrap();
    e.record(3.0, 1);
    run(&mut e, &|e| e.tape_progress().is_some_and(|p| p.done > 0.3));
    e.finish_tape();
    run(&mut e, &|e| matches!(e.deck, Deck::Playing(_)));
    let Deck::Playing(p) = &e.deck else { unreachable!() };
    assert!(!p.tape.has_cloud() && p.tape.shots.iter().all(|s| s.cloud.is_empty()));
    // With nothing else to show it begins with the lines.
    assert!(e.view.smoke.on);
    e.view.vortices.on = true;
    assert!(!e.recorded_view().unwrap().vortices.on);
    advance(&mut e, 1).unwrap();
    e.go_live();
    wait_for_build(&mut e).unwrap();
    assert!(!e.view.vortices.on);
    e.view.vortices.on = true;
    // Another scene, and full memory.
    e.record(3.0, 3);
    wait_for_build(&mut e).unwrap();
    e.request(Arc::new(presets::get("sphere").unwrap()), Change::Scene);
    wait_for_build(&mut e).unwrap();
    assert!(e.is_live() && e.tunnel.million_cells == 1 && e.scene.name == "sphere");
    e.record(3.0, 3);
    wait_for_build(&mut e).unwrap();
    e.handle_gpu_event(GpuEvent::OutOfMemory);
    assert!(e.is_live() && e.tunnel.million_cells == 1 && e.sim.is_none());
}
