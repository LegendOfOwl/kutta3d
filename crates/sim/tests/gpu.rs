//! Solver tests on the real GPU. They share one device and run one at a time.

use glam::{Mat4, Vec3, vec3};
use k3d_geom::types::Domain;
use k3d_sim::{Disc, DiscTable, Loads, Options, SimParams, Solver, gpu, gpu::Gpu, read_shear, read_state, shapes};
use std::sync::{Mutex, MutexGuard, OnceLock};

fn device() -> MutexGuard<'static, Gpu> {
    static GPU: OnceLock<Mutex<Gpu>> = OnceLock::new();
    GPU.get_or_init(|| Mutex::new(gpu::headless().expect("these tests need a GPU"))).lock().unwrap_or_else(|e| e.into_inner())
}

/// `cells` per unit length; the origin sits 1.5 units behind the inlet.
fn domain(n: [u32; 3], cells: f32, symmetric: bool, ground: bool) -> Domain {
    let dx = 1.0 / cells;
    let z = if symmetric { 0.0 } else { -0.5 * n[2] as f32 * dx };
    let lo = vec3(-1.5, -0.5 * n[1] as f32 * dx, z);
    Domain { n, dx, origin: lo + 0.5 * dx, symmetric, ground, ref_len: 1.0 }
}

fn params(re: f32) -> SimParams {
    SimParams { u: 0.08, re, ..Default::default() }
}

#[test]
fn uniform_flow_stays_uniform() {
    let g = device();
    for (symmetric, ground, re) in [(false, true, 2e5), (true, true, 2e5), (false, true, 1e3), (true, false, 1e7)] {
        let mut s = Solver::new(&g.device, &g.queue, domain([160, 64, 64], 32.0, symmetric, ground), params(re));
        for _ in 0..4 {
            assert!(!s.run(500).unstable);
        }
        let dev = read_state(&s).iter().map(|v| (vec3(v[1], v[2], v[3]) - vec3(0.08, 0.0, 0.0)).length()).fold(0.0, f32::max);
        assert!(dev < 1e-4 * 0.08, "ground {ground}, symmetric {symmetric}, Re {re}: max |u - U| / U = {}", dev / 0.08);
    }
}

#[test]
fn sphere_has_drag_only_and_is_the_same_everywhere() {
    let g = device();
    let run = |offset: Vec3| {
        let mut s = Solver::new(&g.device, &g.queue, domain([80, 64, 64], 16.0, false, false), params(100.0));
        s.set_parts(&[shapes::sphere(1.0, 1.0 / 32.0)]);
        s.set_transforms(&[Mat4::from_translation(offset)], &[true], true);
        (0..10).map(|_| s.run(200)).last().unwrap().parts[0].force
    };
    let a = run(Vec3::ZERO);
    assert!(a.y.abs().max(a.z.abs()) < 1e-3 * a.x, "{a}");
    // Positions relative to the grid must not matter: interpolated walls.
    let b = run(vec3(0.4, 0.3, 0.2) / 16.0);
    assert!((a.x - b.x).abs() < 0.02 * a.x, "{a} {b}");
}

/// A flow that is started anew takes nothing over from the one before, not even its vorticity.
#[test]
fn a_restart_is_a_fresh_start() {
    let g = device();
    let mut s = Solver::new(&g.device, &g.queue, domain([96, 48, 48], 12.0, false, false), SimParams { turbulence: 0.01, ..params(1e5) });
    s.set_parts(&[shapes::sphere(1.0, 1.0 / 32.0)]);
    s.set_transforms(&[Mat4::IDENTITY], &[true], true);
    let mut start = || {
        s.reset();
        (0..4).for_each(|_| drop(s.run(12)));
        read_state(&s)
    };
    let first = start();
    assert!(first == start(), "the second start differs");
}

/// Pausing, parts without transforms and hidden parts are ordinary situations.
#[test]
fn refresh_without_steps_and_hidden_parts() {
    let g = device();
    let mut s = Solver::new(&g.device, &g.queue, domain([64, 48, 48], 12.0, false, false), params(100.0));
    let l = s.run(0);
    assert_eq!((l.step, l.parts.len(), l.span.len()), (0, 0, 48));
    s.set_parts(&[shapes::sphere(1.0, 0.05), shapes::sphere(0.5, 0.05)]);
    s.run(100);
    let before = read_state(&s);
    let l = s.run(0);
    assert_eq!(before, read_state(&s), "a refresh must not advance the flow");
    assert_eq!(s.steps_done(), 100);
    assert!(l.parts[0].wet > 0.0 && l.parts[0].force.x > 0.0);
    s.set_transforms(&[Mat4::IDENTITY; 2], &[false, false], false);
    let l = s.run(100);
    assert!(l.parts.iter().all(|p| p.wet == 0.0 && p.force == Vec3::ZERO), "hidden parts carry no load");
    // A part outside the box and a singular transform are ignored, not fatal.
    s.set_transforms(&[Mat4::from_translation(Vec3::splat(99.0)), Mat4::from_scale(Vec3::ZERO)], &[true, true], false);
    assert!(!s.run(50).unstable);
}

/// A plate turning about its span: finite, plausible loads, and no mass drift.
#[test]
fn rotating_plate() {
    let g = device();
    let d = domain([128, 96, 48], 24.0, false, false);
    let mut s = Solver::new(&g.device, &g.queue, d, params(2e4));
    s.set_parts(&[shapes::cuboid(vec3(1.0, 0.12, 1.0), 0.02)]);
    let mass = |s: &Solver| read_state(s).iter().map(|v| v[0] as f64).sum::<f64>() / d.cells() as f64;
    // Tip speed 0.05 cells per step.
    let (batch, rate) = (10, 0.05 / 12.0);
    let mut worst: Option<Loads> = None;
    let mut drift = vec![];
    for k in 0..600 {
        let a = rate * (k * batch) as f32;
        s.set_transforms(&[Mat4::from_rotation_z(-a)], &[true], false);
        let l = s.run(batch);
        assert!(!l.unstable && l.limited == 0, "step {} limited {}", l.step, l.limited);
        if k >= 100 && worst.as_ref().is_none_or(|w| w.parts[0].force.length() < l.parts[0].force.length()) {
            worst = Some(l);
        }
        if k % 100 == 99 {
            drift.push(mass(&s));
        }
    }
    let f = worst.unwrap().parts[0].force;
    println!("largest force {f} on a plate of area 1; mean rho - 1 every 1000 steps: {drift:?}");
    assert!(f.length() < 6.0, "{f}");
    assert!(drift.iter().all(|m| m.abs() < 2e-3) && (drift[5] - drift[2]).abs() < 5e-4, "{drift:?}");
}

/// A plate moving with the stream carries (almost) no load: the wall velocity,
/// its sign and its scale are right.
#[test]
fn plate_drifting_with_the_flow_feels_nothing() {
    let g = device();
    let d = domain([128, 64, 48], 16.0, false, false);
    let load = |speed: f32| {
        let mut s = Solver::new(&g.device, &g.queue, d, params(500.0));
        s.set_parts(&[shapes::cuboid(vec3(0.5, 1.0, 1.0), 0.03)]);
        let (mut sum, batch) = (Vec3::ZERO, 10);
        for k in 0..60 {
            s.set_transforms(&[Mat4::from_translation(vec3(speed * 0.08 * (k * batch) as f32 * d.dx, 0.0, 0.0))], &[true], false);
            let l = s.run(batch);
            if k >= 30 {
                sum += l.parts[0].force / 30.0;
            }
        }
        sum
    };
    let (still, drifting) = (load(0.0), load(1.0));
    println!("still {still}, drifting {drifting}");
    assert!(still.x > 0.8 && drifting.length() < 0.05 * still.x, "still {still}, drifting {drifting}");
}

/// The mirrored half model must report the loads of the full one.
#[test]
fn half_model_equals_full_model() {
    let g = device();
    let run = |symmetric: bool| {
        let d = domain([96, 64, if symmetric { 32 } else { 64 }], 20.0, symmetric, false);
        let mut s = Solver::new(&g.device, &g.queue, d, params(1000.0));
        s.set_moment_ref(vec3(0.1, 0.2, 0.3));
        s.set_parts(&[shapes::wing("2412", 2.0, 0.025)]);
        s.set_transforms(&[Mat4::from_rotation_z(-0.15)], &[true], true);
        (0..10).map(|_| s.run(100)).last().unwrap()
    };
    let (h, f) = (run(true), run(false));
    let (a, b) = (h.parts[0], f.parts[0]);
    assert!((a.force - b.force).length() < 2e-3 * b.force.length(), "{} {}", a.force, b.force);
    assert!((a.moment - b.moment).length() < 5e-3 * b.moment.length(), "{} {}", a.moment, b.moment);
    let sum: f32 = f.span.iter().map(|v| v.y).sum::<f32>() / 20.0;
    assert!((sum - b.force.y).abs() < 1e-3 * b.force.y, "span loads must integrate to the lift");
    assert!((h.span[3].y - f.span[35].y).abs() < 5e-3 * f.span[35].y);
}

/// Working out the friction must not touch the flow, with 16-bit and with 32-bit storage, and a
/// half model reports that of the whole.
#[test]
fn friction_only_reads_the_flow() {
    let g = device();
    let run = |friction: bool, compact: bool, symmetric: bool| {
        let d = domain([96, 64, if symmetric { 32 } else { 64 }], 20.0, symmetric, false);
        let p = SimParams { friction, shear: friction, ..params(1e5) };
        let mut s = Solver::with_options(&g.device, &g.queue, d, p, Options { compact, ..Default::default() });
        s.set_parts(&[shapes::wing("2412", 2.0, 0.025)]);
        for k in 0..30 {
            // Also while the body moves.
            s.set_transforms(&[Mat4::from_rotation_z(-0.1 - 0.001 * k as f32)], &[true], false);
            s.run(10);
        }
        let l = s.run(10);
        (read_state(&s), l.parts[0])
    };
    for compact in [true, false] {
        let ((a, with), (b, without)) = (run(true, compact, true), run(false, compact, true));
        assert!(a == b, "compact {compact}: the flow changed");
        assert_eq!((with.force, with.moment, with.pressure), (without.force, without.moment, without.pressure));
        assert!(without.friction == Vec3::ZERO && with.friction.x > 0.0);
        let (_, whole) = run(true, compact, false);
        assert!((with.friction.x / whole.friction.x - 1.0).abs() < 0.01, "{} {}", with.friction, whole.friction);
        println!("compact {compact}: friction area {:.4} of a wing of area 2", with.friction.x);
        assert!((0.01..0.04).contains(&with.friction.x));
    }
}

/// Friction along a plate against Blasius and Schultz-Grunow, and its sum against the field.
#[test]
fn friction_of_a_plate() {
    let g = device();
    let cells = 48.0f32;
    let d = domain([156, 144, 4], cells, false, false);
    for (re, law, within) in [(1e3f32, 0.664 * (600f32).powf(-0.5), 0.1), (1e6, 0.370 * 6e5f32.log10().powf(-2.584), 0.15)] {
        let p = SimParams { shear: true, ..params(re) };
        let mut s = Solver::with_options(&g.device, &g.queue, d, p, Options { periodic: [false, false, true], ..Default::default() });
        s.set_parts(&[shapes::plate(1.15, 0.05, 0.15, 1.0, 0.25 * d.dx)]);
        s.set_transforms(&[Mat4::from_translation(vec3(0.0, 0.3 * d.dx, 0.0))], &[true], true);
        for _ in 0..180 {
            s.run(20);
        }
        let l = s.run(20);
        let shear = read_shear(&s);
        let mean = |from: f32, to: f32| {
            let inside = |i: usize| (from..to).contains(&(d.origin.x + (i % d.n[0] as usize) as f32 * d.dx));
            let (sum, weight) = shear.iter().enumerate().filter(|(i, _)| inside(*i)).fold((0.0, 0.0), |a, (_, t)| (a.0 + t[3] * t[0], a.1 + t[3]));
            sum / weight
        };
        let cf = mean(0.55, 0.65);
        // Both sides over the whole length; the nose adds a little area.
        let area = 2.0 * 1.15 * 4.0 * d.dx;
        let whole = l.parts[0].friction.x / area;
        println!("Re_x {:.0e}: Cf {cf:.5}, theory {law:.5}; mean {:.5}, from the sum {whole:.5}", 0.6 * re, mean(0.0, 1.15));
        assert!((cf / law - 1.0).abs() < within, "{cf} {law}");
        assert!((whole / mean(0.0, 1.15) - 1.0).abs() < 0.2, "{whole} {}", mean(0.0, 1.15));
    }
}

/// Several batches recorded into one submission keep their own uniforms, and an
/// unread ring never blocks or loses the newest state.
#[test]
fn frame_protocol() {
    let g = device();
    let d = domain([64, 48, 48], 12.0, false, false);
    let make = || {
        let mut s = Solver::new(&g.device, &g.queue, d, params(300.0));
        s.set_parts(&[shapes::sphere(1.0, 0.04)]);
        s
    };
    let at = |k: u32| Mat4::from_translation(vec3(0.0, 0.004 * k as f32, 0.0));
    let (mut a, mut b) = (make(), make());
    let mut enc = g.device.create_command_encoder(&Default::default());
    for k in 0..8 {
        a.set_transforms(&[at(k)], &[true], false);
        a.encode(&mut enc, 5);
        b.set_transforms(&[at(k)], &[true], false);
        b.run(5);
    }
    g.queue.submit([enc.finish()]);
    a.after_submit();
    let _ = g.device.poll(wgpu::PollType::wait_indefinitely());
    // Only the first four batches found a free readback slot.
    assert_eq!(a.poll().unwrap().step, 20);
    assert!(a.poll().is_none());
    assert_eq!(read_state(&a), read_state(&b));
    a.reset();
    assert_eq!(a.run(5).step, 5);
}

/// A blow-up is reported once and the tunnel recovers without help.
#[test]
fn nan_resets_the_flow() {
    let g = device();
    let d = domain([64, 48, 48], 12.0, false, false);
    let mut s = Solver::with_options(&g.device, &g.queue, d, params(300.0), Options::default());
    s.write_state(|c| (if c == [30, 20, 20] { f64::NAN } else { 1.0 }, [0.08, 0.0, 0.0]));
    assert!(s.run(3).unstable);
    let l = s.run(20);
    assert!(!l.unstable && l.step == 20);
    assert!(read_state(&s).iter().flatten().all(|v| v.is_finite()));
}

/// Replacing a tunnel or its bodies again and again must not pile up memory, even
/// while somebody still holds the views of the old one.
#[test]
fn replacing_solvers_frees_their_memory() {
    let g = device();
    let d = domain([128, 96, 96], 16.0, false, false);
    let used = || {
        let _ = g.device.poll(wgpu::PollType::wait_indefinitely());
        g.device.generate_allocator_report().map(|r| r.total_allocated_bytes)
    };
    let make = || {
        let mut s = Solver::new(&g.device, &g.queue, d, params(1000.0));
        s.set_parts(&[shapes::sphere(1.0, 0.02)]);
        s.run(4);
        s
    };
    let Some(before) = used() else { return println!("no allocator report on this backend") };
    let mut s = make();
    let one = used().unwrap() - before;
    assert!(one > Solver::memory_bytes(&d, Solver::compact(g.device.features())) * 9 / 10, "{one}");
    let mut held = vec![];
    for k in 0..20 {
        held.push((s.macro_view().clone(), s.derived_view().clone(), s.geo_buffer().clone()));
        drop(s);
        let left = used().unwrap().saturating_sub(before);
        assert!(left < one / 20, "round {k}: {left} of {one} bytes are still there");
        s = make();
    }
    for _ in 0..20 {
        s.set_parts(&[shapes::sphere(1.0, 0.02)]);
        s.run(1);
    }
    let end = used().unwrap() - before;
    assert!(end < one + one / 20, "{end} after set_parts, {one} at first");
}

#[test]
fn impossible_domains_are_refused_with_a_reason() {
    let g = device();
    let ok = domain([64, 48, 48], 12.0, false, false);
    let l = g.device.limits();
    assert_eq!(Solver::check(&ok, &l, false), Ok(()));
    let small = wgpu::Limits { max_storage_buffer_binding_size: 128 << 20, ..l.clone() };
    let refuse = |d: Domain, l: &wgpu::Limits, word: &str| {
        let e = Solver::check(&d, l, false).unwrap_err();
        assert!(e.contains(word), "{e}");
    };
    refuse(domain([256, 128, 128], 12.0, false, false), &small, "1.8 M");
    refuse(domain([64, 48, 2], 12.0, false, false), &l, "at least 4");
    refuse(domain([99999, 48, 48], 12.0, false, false), &l, "per side");
    refuse(Domain { dx: 0.0, ..ok }, &l, "positive");
    assert!(Solver::try_new(&g.device, &g.queue, Domain { dx: f32::NAN, ..ok }, params(100.0)).is_err());
    assert!(Solver::check_parts(&vec![shapes::sphere(1.0, 0.2); 33], &l).unwrap_err().contains("33"));
}

/// Nonsense from a slider or a degenerate pose must neither panic nor poison the flow.
#[test]
fn bad_input_is_harmless() {
    let g = device();
    let mut s = Solver::new(&g.device, &g.queue, domain([64, 48, 48], 12.0, false, false), SimParams { u: 0.0, re: f32::NAN, cs: -1.0, ..Default::default() });
    assert!(s.params().u > 0.0 && s.params().re > 0.0 && s.params().cs == 0.0);
    assert!(!s.run(10).unstable);
    s.set_params(params(300.0));
    s.reset();
    let flat = std::sync::Arc::new(k3d_geom::types::Sdf { dims: [1, 5, 5], origin: Vec3::ZERO, vox: 0.1, band: 0.5, data: vec![-0.1; 25] });
    s.set_parts(&[shapes::sphere(1.0, 0.05), flat]);
    let far = Mat4::from_translation(vec3(0.5, 0.0, 0.0));
    for (k, m) in [Mat4::IDENTITY, Mat4::from_scale(Vec3::NAN), Mat4::from_scale(Vec3::ZERO), Mat4::ZERO, far, far].into_iter().enumerate() {
        s.set_transforms(&[m, m], &[true, true], false);
        let l = s.run(20);
        assert!(!l.unstable && l.parts.iter().all(|p| p.force.is_finite() && p.moment.is_finite()), "pose {k}");
        // The jump while hidden is no motion: no wall ran at the speed limit.
        assert_eq!(l.parts[0].wet > 0.0, [0, 4, 5].contains(&k), "pose {k}");
        assert_eq!((l.limited, l.parts[1].wet), (0, 0.0), "pose {k}");
    }
}

/// An encoder that is never submitted, or extra calls, do not wedge the readback.
#[test]
fn readback_survives_misuse() {
    let g = device();
    let mut s = Solver::new(&g.device, &g.queue, domain([64, 48, 48], 12.0, false, false), params(300.0));
    s.set_parts(&[shapes::sphere(1.0, 0.05)]);
    for _ in 0..6 {
        let mut enc = g.device.create_command_encoder(&Default::default());
        s.encode(&mut enc, 2);
        drop(enc);
        s.after_submit();
    }
    for _ in 0..10 {
        let mut enc = g.device.create_command_encoder(&Default::default());
        s.encode(&mut enc, 2);
        s.after_submit();
        g.queue.submit([enc.finish()]);
        s.after_submit();
        s.after_submit();
    }
    let _ = g.device.poll(wgpu::PollType::wait_indefinitely());
    assert!(s.poll().is_some() && s.poll().is_none());
    assert_eq!(s.run(2).step, s.steps_done());
}

/// One step at a time gives the loads of longer batches: the solver averages out the
/// oscillation of period two. With the plain eddy viscosity, because the coherent structure
/// model looks at the flow once per batch.
#[test]
fn single_steps_report_the_same_loads() {
    let g = device();
    let d = domain([64, 48, 48], 12.0, false, false);
    let run = |batch: u32| {
        let mut s = Solver::new(&g.device, &g.queue, d, SimParams { coherent: false, ..params(1e5) });
        s.set_parts(&[shapes::cuboid(Vec3::ONE, 0.04)]);
        s.run(400);
        (0..8 / batch).map(|_| s.run(batch)).last().unwrap()
    };
    let (a, b) = (run(1), run(2));
    assert_eq!(a.step, b.step);
    assert!((a.parts[0].force - b.parts[0].force).length() < 1e-4 * b.parts[0].force.length(), "{} {}", a.parts[0].force, b.parts[0].force);
    assert!((a.span[20] - b.span[20]).length() < 1e-4 * b.span[20].length());
}

/// The wall model and the matched slip deliver the friction of the wall law, also on a
/// wall that cuts the grid at a slant. (`validate friction` covers more angles.)
#[test]
fn friction_on_a_tilted_wall_follows_the_law() {
    let g = device();
    let (dx, tilt) = (1.0 / 32.0, 0.25f32.atan());
    let d = Domain { n: [256, 64, 4], dx, origin: Vec3::splat(0.5 * dx), symmetric: false, ground: false, ref_len: 1.0 };
    let mut s = Solver::with_options(&g.device, &g.queue, d, params(1e5), Options { periodic: [true; 3], ..Default::default() });
    let along = vec3(tilt.cos(), tilt.sin(), 0.0);
    s.set_parts(&vec![shapes::cuboid(vec3(13.0, 0.5, 1.0), 0.5 * dx); 3]);
    // The slab and its images in the boxes above and below.
    let pose = |k: f32| Mat4::from_translation(vec3(4.0, 1.0 + 2.0 * k, 0.05)) * Mat4::from_rotation_z(tilt);
    s.set_transforms(&[pose(-1.0), pose(0.0), pose(1.0)], &[true; 3], true);
    s.write_state(|_| (1.0, [0.08 * along.x as f64, 0.08 * along.y as f64, 0.0]));
    s.run(600);
    let f = (0..10).map(|_| s.run(20).parts.iter().map(|p| p.force).sum::<Vec3>()).sum::<Vec3>() / 10.0;
    // Wall law at a typical wall cell: 0.88 U half a cell away, on both sides.
    let (nu, area) = (0.08 * 32.0 / 1e5, 2.0 * 256.0 * 4.0 * dx * dx / tilt.cos());
    let law = (0.88 * 0.08 / 8.3f32).powf(1.75) * (nu / 0.5f32).powf(0.25) / (0.5 * 0.08 * 0.08) * area;
    println!("friction {} law {law}", f.dot(along));
    assert!((f.dot(along) / law - 1.0).abs() < 0.25);
}

/// Each wall link counts for the part it hits: two halves of a cube carry what the
/// whole one does, and like halves carry like loads.
#[test]
fn touching_parts_share_the_load_fairly() {
    let g = device();
    let d = domain([80, 64, 64], 16.0, false, false);
    let run = |parts: &[(Vec3, Vec3)]| {
        let mut s = Solver::new(&g.device, &g.queue, d, params(200.0));
        s.set_moment_ref(vec3(9.0, -20.0, 5.0));
        s.set_parts(&parts.iter().map(|p| shapes::cuboid(p.0, 0.03)).collect::<Vec<_>>());
        s.set_transforms(&parts.iter().map(|p| Mat4::from_translation(p.1)).collect::<Vec<_>>(), &[true; 2], true);
        (0..5).map(|_| s.run(200)).last().unwrap().parts
    };
    let whole = run(&[(Vec3::ONE, Vec3::ZERO)]);
    let half = run(&[(vec3(1.0, 1.0, 0.5), vec3(0.0, 0.0, -0.25)), (vec3(1.0, 1.0, 0.5), vec3(0.0, 0.0, 0.25))]);
    let sum = half[0].force + half[1].force;
    println!("whole {} halves {} {}", whole[0].force, half[0].force, half[1].force);
    assert!((sum - whole[0].force).length() < 0.01 * whole[0].force.length());
    assert!((half[0].force.x - half[1].force.x).abs() < 0.02 * sum.x);
    assert!((half[0].force.z + half[1].force.z).abs() < 0.02 * sum.x);
    // The moment about a far point is that about the centre plus the lever arm.
    let arm = vec3(-9.0, 20.0, -5.0).cross(whole[0].force);
    assert!((whole[0].moment - arm).length() < 1e-3 * arm.length(), "{} {arm}", whole[0].moment);
}

/// The oncoming air carries the turbulence that was asked for, it changes with time, and
/// the same run gives the same flow. Without it the free stream stays perfectly smooth.
#[test]
fn oncoming_turbulence_has_the_requested_strength() {
    let g = device();
    let d = domain([96, 64, 64], 32.0, false, false);
    let fluctuation = |v: &[[f32; 4]]| {
        let sum: f32 = v.iter().map(|c| (c[0] - 1.0).powi(2) + c[1] * c[1] + c[2] * c[2]).sum();
        (sum / (3 * v.len()) as f32).sqrt()
    };
    let run = |turbulence: f32| {
        let mut s = Solver::new(&g.device, &g.queue, d, SimParams { turbulence, ..params(1e5) });
        s.run(400);
        let a = s.read_macro();
        s.run(100);
        (a, s.read_macro())
    };
    let (a, b) = run(0.03);
    for v in [&a, &b] {
        let got = fluctuation(v);
        assert!((0.018..0.04).contains(&got), "{got}");
    }
    let change = a.iter().zip(&b).map(|(p, q)| (p[1] - q[1]).abs()).fold(0.0, f32::max);
    assert!(change > 0.03, "{change}");
    assert_eq!(run(0.03).0, a);
    assert!(fluctuation(&run(0.0).1) < 1e-3);
}

/// Pressure and friction of a plate along the wind and across it.
#[test]
fn the_load_splits_into_pressure_and_friction() {
    let g = device();
    let run = |size: Vec3| {
        let mut s = Solver::new(&g.device, &g.queue, domain([96, 64, 64], 16.0, false, false), params(200.0));
        s.set_parts(&[shapes::cuboid(size, 1.0 / 32.0)]);
        let p = (0..15).map(|_| s.run(100)).last().unwrap().parts[0];
        (p.pressure.x, p.force.x - p.pressure.x)
    };
    let (pressure, friction) = run(vec3(1.0, 0.13, 1.0));
    println!("along: pressure {pressure}, friction {friction}");
    assert!(friction > 1.5 * pressure && pressure > 0.0);
    let (pressure, friction) = run(vec3(0.13, 1.0, 1.0));
    println!("across: pressure {pressure}, friction {friction}");
    // What is viscous here is mostly the normal stress of coarse cells on the front.
    assert!(pressure > 5.0 * friction.abs());
}

/// The choice of the boundary layer decides whether the flow leaves a smooth sphere before
/// or behind its widest part. It can be changed while the flow runs, both ways.
#[test]
fn a_laminar_layer_leaves_the_sphere_early() {
    let g = device();
    let d = domain([112, 80, 40], 16.0, true, false);
    let mut s = Solver::new(&g.device, &g.queue, d, params(1e5));
    s.set_parts(&[shapes::sphere(1.0, 1.0 / 32.0)]);
    let mut run = |laminar| {
        s.set_params(SimParams { laminar, ..params(1e5) });
        s.reset();
        s.run(2000);
        let l: Vec<Loads> = (0..40).map(|_| s.run(50)).collect();
        assert!(l.iter().all(|l| !l.unstable));
        l.iter().map(|l| l.parts[0].force.x).sum::<f32>() / 40.0 / (0.25 * std::f32::consts::PI)
    };
    let cd = [run(false), run(true), run(false)];
    println!("Cd {cd:?}");
    assert!(cd[1] > 0.35 && cd[1] > 2.0 * cd[0]);
    // Not to the last digit: the eddy viscosity still knows the vorticity before the reset.
    assert!((cd[0] - cd[2]).abs() < 0.01 * cd[0]);
}

/// How a wing lies between the cells must not decide its drag once the bodies wander.
#[test]
fn wandering_bodies_forget_their_place_on_the_grid() {
    let g = device();
    let d = domain([144, 128, 4], 24.0, false, false);
    let run = |wander: f32, height: f32| {
        let opt = Options { periodic: [false, false, true], ..Default::default() };
        let mut s = Solver::with_options(&g.device, &g.queue, d, SimParams { wander, ..params(1e5) }, opt);
        s.set_parts(&[shapes::wing("0012", 2.0, 0.5 * d.dx)]);
        s.set_transforms(&[Mat4::from_translation(vec3(0.0, height * d.dx, 0.0))], &[true], true);
        // Six chords of flow to settle, then two periods of six.
        let steps = |chords: f32| (chords * 24.0 / 0.08 / 20.0) as u32;
        (0..steps(6.0)).for_each(|_| drop(s.run(20)));
        let n = steps(12.0);
        (0..n).map(|_| s.run(20).parts[0].force.x).sum::<f32>() / n as f32 / (4.0 * d.dx)
    };
    let spread = |wander| {
        let cd = [0.0, 0.25, 0.5, 0.75].map(|h| run(wander, h));
        println!("wander {wander}: CD {cd:?}");
        cd.iter().fold(f32::MIN, |a, b| a.max(*b)) - cd.iter().fold(f32::MAX, |a, b| a.min(*b))
    };
    let (still, moving) = (spread(0.0), spread(6.0));
    assert!(moving < 0.3 * still, "{still} {moving}");
}

/// Momentum that a disc puts into resting air in a closed box, per step, against its load.
fn push(g: &Gpu, compact: bool, turn: Mat4, disc: Disc) -> (Vec3, Vec3) {
    let d = Domain { n: [64, 64, 64], dx: 1.0 / 32.0, origin: Vec3::splat(-31.5 / 32.0), symmetric: false, ground: false, ref_len: 1.0 };
    let p = SimParams { u: 0.08, re: 1e4, ..Default::default() };
    let mut s = Solver::with_options(&g.device, &g.queue, d, p, Options { periodic: [true; 3], compact, ..Default::default() });
    s.write_state(|_| (1.0, [0.0; 3]));
    let disc = Disc { axis: turn.transform_vector3(disc.axis), aft: turn.transform_vector3(disc.aft), ..disc };
    s.set_discs(&[disc]);
    let l = s.run(20);
    // Per step, over q dA.
    let gained = read_state(&s).iter().fold(Vec3::ZERO, |a, v| a + (1.0 + v[0]) * vec3(v[1], v[2], v[3]));
    (gained / 20.0 / (0.5 * 0.08 * 0.08) * d.dx * d.dx, l.discs[0].force)
}

/// The force is there, is what was asked for, points where it should, and does not depend on
/// how the disc lies in the grid.
#[test]
fn a_disc_puts_its_thrust_into_the_air() {
    let g = device();
    let disc = Disc { hub: 0.1, load: DiscTable::uniform(1.0, 0.3), ..Disc::uniform(vec3(0.011, 0.007, -0.013), 0.4, 1.0) };
    let [asked, torque] = disc.asked();
    assert!((asked - std::f32::consts::PI * (0.16 - 0.01)).abs() < 1e-3 * asked);
    assert!((torque - 0.3 * std::f32::consts::TAU / 3.0 * (0.064 - 0.001)).abs() < 1e-3 * torque);
    for (compact, tilt) in [(true, 0.0f32), (false, 0.0), (true, 0.52), (false, 0.9)] {
        let turn = Mat4::from_euler(glam::EulerRot::ZYX, tilt, 0.6 * tilt, 0.0);
        let (gained, force) = push(&g, compact, turn, disc.clone());
        let axis = turn.transform_vector3(disc.axis);
        println!("compact {compact}, tilt {tilt}: gained {gained}, force on the rotor {force}, asked {asked}");
        assert!((force - asked * axis).length() < 2e-3 * asked, "{force}");
        assert!((gained + asked * axis).length() < 4e-3 * asked, "{gained}");
    }
}

/// Taking the discs away brings back the very steps of a tunnel that never had one, and an
/// empty or impossible disc does nothing.
#[test]
fn without_a_disc_nothing_changes() {
    let g = device();
    let run = |discs: Option<&[Disc]>, compact: bool| {
        let d = domain([96, 48, 48], 16.0, false, false);
        let mut s = Solver::with_options(&g.device, &g.queue, d, params(1e4), Options { compact, ..Default::default() });
        s.set_parts(&[shapes::sphere(1.0, 1.0 / 32.0)]);
        if let Some(discs) = discs {
            s.set_discs(&[Disc::uniform(vec3(2.0, 0.0, 0.0), 0.5, 1.0)]);
            s.set_discs(discs);
        }
        let l = (0..5).map(|_| s.run(40)).last().unwrap();
        (read_state(&s), s.read_macro(), l.parts[0].force, l.discs.len())
    };
    for compact in [true, false] {
        let plain = run(None, compact);
        assert!(plain == run(Some(&[]), compact));
        let broken = Disc { axis: Vec3::ZERO, ..Disc::uniform(Vec3::ZERO, 0.5, 1.0) };
        let zero = run(Some(&[broken, Disc::uniform(vec3(f32::NAN, 0.0, 0.0), 0.5, 1.0)]), compact);
        assert!(plain.0 == zero.0 && plain.1 == zero.1 && plain.2 == zero.2 && zero.3 == 2);
    }
}

/// Swirl turns the way the blades do, the azimuth counts that way, and a disc that is too
/// strong for the lattice is held back and says so.
#[test]
fn discs_turn_the_right_way_and_know_their_limit() {
    let g = device();
    let d = domain([96, 64, 64], 20.0, false, false);
    for clockwise in [false, true] {
        let mut s = Solver::new(&g.device, &g.queue, d, params(1e5));
        // Load on one quarter only, around azimuth 90 degrees; up is azimuth 0.
        let load = DiscTable::from_fn(8, 36, |_, a| if (45.0..=135.0).contains(&a) { [1.0, 1.0] } else { [0.0; 2] });
        s.set_discs(&[Disc { aft: Vec3::Y, clockwise, load, ..Disc::uniform(Vec3::ZERO, 0.6, 1.0) }]);
        let l = s.run(300);
        // Seen from ahead, from -x, counter-clockwise from up is towards -z... as the cross product says.
        let side = vec3(-1.0, 0.0, 0.0).cross(Vec3::Y).z * if clockwise { -1.0 } else { 1.0 };
        let v = s.read_macro();
        let at = |z: f32| {
            let c = d.to_cell(vec3(0.1, 0.0, z)).round().as_uvec3();
            v[(c.x + 96 * (c.y + 64 * c.z)) as usize]
        };
        let (here, there) = (at(0.35 * side), at(-0.35 * side));
        assert!(here[0] > 1.1 && here[0] > there[0] + 0.1, "{here:?} {there:?}");
        // The blades there move away from azimuth 0, that is down.
        assert!(here[1] < -0.05, "{here:?}");
        assert!(l.discs[0].torque > 0.0 && l.discs[0].around > 0.0 && l.discs[0].thrust > 0.0);
    }
    let strong = Disc::uniform(Vec3::ZERO, 0.6, 20.0);
    assert!(strong.check(&d, 0.08).is_err() && strong.check(&d, 0.9 * strong.inlet_speed()).is_ok());
    let mut s = Solver::new(&g.device, &g.queue, d, params(1e5));
    s.set_discs(&[strong]);
    let l = (0..20).map(|_| s.run(50)).last().unwrap();
    let r = &l.discs[0];
    assert!(!l.unstable && l.limited == 0 && r.share < 0.5 && (r.thrust - r.share * r.asked).abs() < 0.01 * r.thrust, "{r:?}");
}

/// The force of a disc is not in the loads of a body, only what its wind does to it.
#[test]
fn a_disc_is_not_a_load_on_bodies() {
    let g = device();
    let d = domain([128, 64, 64], 16.0, false, false);
    let mut s = Solver::new(&g.device, &g.queue, d, params(1e4));
    s.set_parts(&[shapes::sphere(0.5, 0.02)]);
    let mut run = |discs: &[Disc]| {
        s.set_discs(discs);
        s.reset();
        (0..15).map(|_| s.run(100)).last().unwrap().parts[0].force.x
    };
    // Blowing away from the sphere, two diameters behind it, a disc with ten times the drag
    // of the sphere hardly touches it; before it, the slipstream doubles the drag.
    let (alone, behind, ahead) = (run(&[]), run(&[Disc::uniform(vec3(3.0, 0.0, 0.0), 0.7, 1.5)]), run(&[Disc::uniform(vec3(-0.8, 0.0, 0.0), 0.7, 1.5)]));
    println!("drag alone {alone}, disc behind {behind}, disc ahead {ahead}");
    assert!((behind / alone - 1.0).abs() < 0.1 && ahead > 1.4 * alone);
}

/// The grid pulls a round slipstream into a star of four points; `Options::isotropic` does not
/// let it.
#[test]
fn a_round_slipstream_stays_round() {
    let g = device();
    let d = Domain { n: [160, 64, 64], ..domain([160, 64, 64], 24.0, false, false) };
    let uneven = |isotropic: bool| {
        let mut s = Solver::with_options(&g.device, &g.queue, d, params(1e6), Options { isotropic, ..Default::default() });
        s.set_discs(&[Disc::uniform(vec3(-0.5, 0.0, 0.0), 0.5, 2.0)]);
        for _ in 0..60 {
            assert!(!s.run(50).unstable);
        }
        // Speeds on a circle in the edge of the wake, 3 D behind the disc: on the axes of the
        // grid against between them.
        let v = s.read_macro();
        let x = d.to_cell(vec3(2.5, 0.0, 0.0)).x as u32;
        let mut sums = [[0f32; 2]; 2];
        for (i, m) in v.iter().enumerate().filter(|(i, _)| *i as u32 % 160 == x) {
            let (y, z) = ((i / 160 % 64) as f32 - 31.5, (i / 160 / 64) as f32 - 31.5);
            let k = ((y.atan2(z) * 4.0).cos() < 0.0) as usize;
            if (10.0..13.0).contains(&y.hypot(z)) {
                sums[k][0] += m[0];
                sums[k][1] += 1.0;
            }
        }
        sums[0][0] / sums[0][1] - sums[1][0] / sums[1][1]
    };
    let (plain, round) = (uneven(false), uneven(true));
    println!("axes less diagonals, over U: {plain:.3} as it is, {round:.3} isotropic");
    // 0.30 and -0.03 when this was written.
    assert!(plain > 0.15 && round.abs() < 0.2 * plain);
}

/// Another speed to measure in changes the numbers that come out, and nothing in the flow.
#[test]
fn the_measuring_speed_only_scales_the_outputs() {
    let g = device();
    let d = domain([96, 48, 48], 16.0, false, false);
    let run = |unit: f32, laminar: bool| {
        // The eddy model reads Q and the vorticity back from their texture, whose rounding differs.
        let p = SimParams { unit, laminar, friction: true, shear: true, coherent: false, ..params(1e5) };
        let mut s = Solver::with_options(&g.device, &g.queue, d, p, Options::default());
        s.set_parts(&[shapes::sphere(1.0, 0.5 * d.dx)]);
        s.set_discs(&[Disc { hub: 0.1, load: DiscTable::uniform(1.0, 0.2), ..Disc::uniform(vec3(-0.9, 0.0, 0.0), 0.6, 1.0) }]);
        s.run(60);
        let l = s.run(20);
        (read_state(&s), s.read_macro(), k3d_sim::read_shear(&s), l)
    };
    for laminar in [false, true] {
        let (state, field, shear, l) = run(0.0, laminar);
        let (same, _, _, m) = run(0.08, laminar);
        assert!(state == same && l.parts[0].force == m.parts[0].force);
        let (state2, field2, shear2, m) = run(0.16, laminar);
        assert!(state == state2, "the flow is another one, laminar {laminar}");
        let near = |a: f32, b: f32, size: f32| (a - b).abs() <= 2e-3 * size;
        for (a, b) in field.iter().zip(&field2) {
            assert!((0..3).all(|k| near(a[k], 2.0 * b[k], 1.0)) && near(a[3], 4.0 * b[3], 2.0), "{a:?} {b:?}");
        }
        assert!(shear.iter().zip(&shear2).all(|(a, b)| (0..3).all(|k| near(a[k], 4.0 * b[k], 1.0))));
        let (a, b) = (l.parts[0], m.parts[0]);
        assert!(a.force.distance(4.0 * b.force) < 1e-5 && a.friction.distance(4.0 * b.friction) < 1e-4 && a.pressure.distance(4.0 * b.pressure) < 1e-5);
        // Those of the disc stay with the wind.
        assert!((l.discs[0].thrust / m.discs[0].thrust - 1.0).abs() < 1e-6);
    }
}
