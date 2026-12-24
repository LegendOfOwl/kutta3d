//! Checks of the engine on a real GPU: `cargo test --release -- --ignored --test-threads 1`.

use crate::{
    analysis::{self, Settings},
    builder::Change,
    engine::{Engine, GpuEvent},
    gpu,
    headless::{advance, wait_for_build},
};
use k3d_geom::{
    presets,
    scene::{Shape, SurfaceFlow},
};
use k3d_sim::Solver;
use std::sync::Arc;

fn engine(preset: &str, million_cells: u32) -> Engine {
    let setup = gpu::Cards::new(&k3d_sim::gpu::Wanted::from_env(), false).open().ok().unwrap();
    let scene = Arc::new(presets::get(preset).unwrap());
    let mut engine = Engine::new(&setup.device, &setup.queue, &setup.adapter, scene.clone(), None, None);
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
    e.wander = crate::engine::SWEEP_WANDER;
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
    for name in ["sphere", "cylinder", "car", "propeller"] {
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

/// Thrust (below zero) of the propeller over its blade angle.
#[test]
#[ignore = "measures"]
fn thrust_of_the_propeller() {
    if !is_measuring() {
        return;
    }
    for pitch in [22.0, 45.0, 50.0, 55.0, 60.0] {
        for spin in [0.5, -0.5] {
            let mut e = engine("propeller", 5);
            let mut scene = (*e.scene).clone();
            let Shape::Propeller { pitch_deg, .. } = &mut scene.objects[0].shape else { panic!() };
            *pitch_deg = pitch;
            scene.objects[0].spin = spin;
            e.request(Arc::new(scene), Change::Scene);
            wait_for_build(&mut e).unwrap();
            for _ in 0..e.steps_for(30.0) / 8 {
                advance(&mut e, 8).unwrap();
            }
            println!("pitch {pitch} spin {spin}: CD {:.3} Cm {:.3} rate {:.2} limited {} cells {:.0}", e.metrics.mean.y, e.metrics.mean.z, e.anim_rate, e.wall_limited, e.cells_per_chord());
        }
    }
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
    let setup = crate::setup::Setup { alpha: 11.0, re: 2e6, margin: Some(1.7), turbulence: 0.0, ..Default::default() };
    let gpu = gpu::Cards::new(&k3d_sim::gpu::Wanted::from_env(), false).open().ok().unwrap();
    let mut e = Engine::new(&gpu.device, &gpu.queue, &gpu.adapter, wing.scene.clone(), Some(&setup), Some(1));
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
    let request = analysis::Request {
        scene: e.scene.clone(), playhead: 0.0, alpha: e.alpha, beta: e.beta, settings: Settings::default(),
    };
    e.lattice.report = Some(Arc::new(analysis::report_for(request).unwrap()));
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
