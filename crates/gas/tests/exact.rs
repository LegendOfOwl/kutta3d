//! The live flow against exact answers. Need a graphics card: `cargo test --release -p k3d-gas -- --ignored --test-threads 1`.

use k3d_aero::supersonic as exact;
use k3d_gas::{Gas, Grid, Look, Outline, Picture, Shade, Snapshot, Symmetry, depths, entropy};

const HEIGHT: f32 = 1.0;
const NOSE: f32 = 0.2;

fn flow(body: Outline, symmetry: Symmetry, mach: f32, rows: u32, wide: f32, crossings: f32) -> Snapshot {
    settled(&k3d_sim::gpu::headless().unwrap(), body, symmetry, mach, rows, wide, crossings).1
}

fn settled(gpu: &k3d_sim::gpu::Gpu, body: Outline, symmetry: Symmetry, mach: f32, rows: u32, wide: f32, crossings: f32) -> (Gas, Snapshot) {
    let grid = Grid { n: [(wide * rows as f32) as u32, rows], dx: HEIGHT / rows as f32 };
    let mut gas = Gas::new(&gpu.device, &gpu.queue, grid, symmetry, mach);
    gas.set_body(depths(&grid, &[body]));
    let s = gas.settle(crossings);
    assert!(s.is_sound());
    (gas, s)
}

/// A point at `NOSE` and straight sides on.
fn point(angle: f64) -> Outline {
    let k = angle.to_radians().tan() as f32;
    Outline(vec![[NOSE, 0.0], [NOSE + 20.0, 20.0 * k], [NOSE + 20.0, -20.0 * k]])
}

/// Angle of the shock, from where the pressure passes the middle of its jump, and the mean pressure on the skin.
fn measure(s: &Snapshot, angle: f64, shock: f64) -> (f64, f64) {
    let dx = s.grid.dx;
    let end = s.grid.n[0] as f32 * dx;
    let k = angle.to_radians().tan() as f32;
    let (_, jump) = exact::normal_shock(f64::from(s.mach) * shock.to_radians().sin());
    let middle = 0.5 * (1.0 + jump) as f32;
    let (mut points, mut skin) = (vec![], vec![]);
    let mut x = NOSE + 0.5 * (end - NOSE);
    while x < end - 0.05 {
        let mut y = HEIGHT - 2.0 * dx;
        while y > 0.0 && s.at(x, y).is_none_or(|a| a[3] < middle) {
            y -= 0.1 * dx;
        }
        if y < HEIGHT - 4.0 * dx {
            points.push((f64::from(x - NOSE), f64::from(y)));
        }
        let n = 1.0 / (1.0 + k * k).sqrt();
        skin.push(f64::from(s.on_skin(x, k * (x - NOSE), [-k * n, n]).unwrap()));
        x += dx;
    }
    // A line of its own: a weak shock runs a little beside the tip.
    let n = points.len() as f64;
    let (mx, my) = (points.iter().map(|p| p.0).sum::<f64>() / n, points.iter().map(|p| p.1).sum::<f64>() / n);
    let (a, b) = points.iter().fold((0.0, 0.0), |(a, b), p| (a + (p.0 - mx) * (p.1 - my), b + (p.0 - mx).powi(2)));
    ((a / b).atan().to_degrees(), skin.iter().sum::<f64>() / skin.len() as f64)
}

#[test]
#[ignore = "needs a graphics card"]
fn wedges_and_cones() {
    for (mach, angle) in [(1.5, 5.0), (2.0, 10.0), (3.0, 20.0), (5.0, 15.0)] {
        for (symmetry, answer) in [(Symmetry::Mirrored, exact::wedge(mach, angle)), (Symmetry::Round, exact::cone(mach, angle))] {
            let e = answer.unwrap();
            let s = flow(point(angle), symmetry, mach as f32, 384, 1.5, 2.5);
            let (shock, pressure) = measure(&s, angle, e.shock);
            let (a, b) = (exact::pressure_coefficient(pressure, mach), exact::pressure_coefficient(e.pressure, mach));
            println!("Mach {mach}, {angle} deg, {symmetry:?}: shock {shock:.2} / {:.2}, Cp {a:.4} / {b:.4} ({:+.1}%)", e.shock, (a / b - 1.0) * 100.0);
            assert!((shock - e.shock).abs() < 0.5, "{shock} {}", e.shock);
            assert!((a / b - 1.0).abs() < 0.02, "{a} {b}");
        }
    }
}

#[test]
#[ignore = "needs a graphics card"]
fn a_sphere_holds_its_shock_ahead_of_it() {
    let r = 0.25f32;
    let ball = Outline((0..240).map(|i| (i as f32 / 240.0 * std::f32::consts::TAU).sin_cos()).map(|(s, c)| [0.8 + r * c, r * s]).collect());
    for mach in [1.5f64, 2.0, 3.0, 5.0] {
        let s = flow(ball.clone(), Symmetry::Round, mach as f32, 384, 1.5, 4.0);
        let dx = s.grid.dx;
        let middle = 0.5 * (1.0 + exact::normal_shock(mach).1) as f32;
        let mut x = 0.0;
        while s.at(x, 0.5 * dx).is_none_or(|a| a[3] < middle) {
            x += 0.05 * dx;
        }
        let distance = f64::from((0.8 - r - x) / r);
        let front = f64::from(s.on_skin(0.8 - r, 0.0, [-1.0, 0.0]).unwrap());
        println!("Mach {mach}: shock at {distance:.3} / {:.3}, pressure in front {front:.2} / {:.2}", exact::sphere_distance(mach), exact::pitot(mach));
        assert!((distance / exact::sphere_distance(mach) - 1.0).abs() < 0.15);
        assert!((front / exact::pitot(mach) - 1.0).abs() < 0.03);
    }
}

/// What a shock adds, behind shocks from weak to strong; and the picture shows the same number as the exact colour.
#[test]
#[ignore = "needs a graphics card"]
fn entropy_behind_shocks() {
    let gpu = k3d_sim::gpu::headless().unwrap();
    let picture = Picture::new(&gpu.device, [64, 64]);
    let look = |mach: f64, at: [f32; 2]| {
        let pixel = 1e-5;
        Look { shade: Shade::Entropy, corner: at.map(|v| v - 32.0 * pixel), pixel, scale: [1e-4, exact::shock_entropy(mach) as f32] }
    };
    let ball = Outline((0..240).map(|i| (i as f32 / 240.0 * std::f32::consts::TAU).sin_cos()).map(|(s, c)| [0.8 + 0.25 * c, 0.25 * s]).collect());
    // Wedges by their angle, where the exact shock says how strong it is; without one a sphere, on its axis just ahead of it.
    for (mach, angle) in [(1.5, Some(5.0)), (2.0, Some(10.0)), (3.0, Some(20.0)), (5.0, Some(15.0)), (2.0, None), (3.0, None)] {
        let (body, symmetry, at, normal) = match angle {
            Some(a) => {
                let shock = exact::wedge(mach, a).unwrap().shock;
                // Nearer to the shock than to the skin, where a tip that the cells round off leaves too much.
                let slope = 0.15 * a.to_radians().tan() + 0.85 * shock.to_radians().tan();
                (point(a), Symmetry::Mirrored, [NOSE + 0.6, 0.6 * slope as f32], mach * shock.to_radians().sin())
            }
            None => (ball.clone(), Symmetry::Round, [0.55 - 0.05 * exact::sphere_distance(mach) as f32, 0.002], mach),
        };
        let (gas, s) = settled(&gpu, body, symmetry, mach as f32, 384, 1.5, if angle.is_some() { 2.5 } else { 4.0 });
        let (e, m) = (exact::shock_entropy(normal), f64::from(entropy(s.at(at[0], at[1]).unwrap())));
        // Ahead of every shock nothing but rounding.
        let ahead = s.air.iter().step_by(gas.grid.n[0] as usize).map(|a| entropy([a[0], a[1], a[2], a[3] * k3d_gas::GAMMA]).abs()).fold(0.0, f32::max);
        let look = look(mach, at);
        let shown = pixel(&gpu, &gas, &picture, &look);
        let t = ((e / 1e-4).ln() / (f64::from(look.scale[1]) / 1e-4).ln()) as f32;
        let wanted = ramp(t);
        println!("Mach {mach}, {angle:?}: entropy {m:.5} / {e:.5} ({:+.1}%), lost {:.2}% / {:.2}%, ahead {ahead:.1e}, colour {shown:?} / {wanted:?}", 100.0 * (m / e - 1.0), -100.0 * (-m).exp_m1(), -100.0 * (-e).exp_m1());
        assert!((m - e).abs() < 0.03 * e && ahead < 1e-5, "{m} {e} {ahead}");
        assert!(shown.iter().zip(&wanted).all(|(a, b)| a.abs_diff(*b) < 12), "{shown:?} {wanted:?}");
    }
}

/// The colours of `picture.wgsl`.
fn ramp(t: f32) -> [u8; 3] {
    let all: [[f32; 3]; 5] = [[0.09, 0.13, 0.36], [0.13, 0.42, 0.72], [0.32, 0.74, 0.66], [0.93, 0.80, 0.36], [0.86, 0.27, 0.18]];
    let x = t.clamp(0.0, 1.0) * 4.0;
    let i = (x as usize).min(3);
    [0, 1, 2].map(|c| (255.0 * (all[i][c] + (x - i as f32) * (all[i + 1][c] - all[i][c]))).round() as u8)
}

/// In the middle of the picture.
fn pixel(gpu: &k3d_sim::gpu::Gpu, gas: &Gas, picture: &Picture, look: &Look) -> [u8; 3] {
    let mut encoder = gpu.device.create_command_encoder(&Default::default());
    picture.draw(&gpu.device, &gpu.queue, &mut encoder, gas, look);
    let [wide, high] = picture.size();
    let copy = gpu.device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: u64::from(256 * high),
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let layout = wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(256), rows_per_image: None };
    encoder.copy_texture_to_buffer(picture.view.texture().as_image_copy(), wgpu::TexelCopyBufferInfo { buffer: &copy, layout }, picture.view.texture().size());
    gpu.queue.submit([encoder.finish()]);
    copy.slice(..).map_async(wgpu::MapMode::Read, |r| r.unwrap());
    gpu.device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
    let bytes = copy.slice(..).get_mapped_range().unwrap();
    let k = (256 * (high / 2) + 4 * (wide / 2)) as usize;
    [bytes[k], bytes[k + 1], bytes[k + 2]]
}

/// Lift and wave drag of a double wedge from the pressure on its skin.
#[test]
#[ignore = "needs a graphics card"]
fn a_double_wedge_lifts() {
    for (mach, thickness, alpha) in [(2.0, 0.1, 3.0), (2.0, 0.1, 0.0), (3.0, 0.08, 4.0), (1.6, 0.06, 2.0)] {
        let chord = 0.8f32;
        let (sin, cos) = (alpha as f32).to_radians().sin_cos();
        let turned = |x: f32, y: f32| [0.35 + chord * (x * cos + y * sin), 0.5 + chord * (y * cos - x * sin)];
        let half = 0.5 * thickness as f32;
        let body = Outline(vec![turned(0.0, 0.0), turned(0.5, -half), turned(1.0, 0.0), turned(0.5, half)]);
        let s = flow(body.clone(), Symmetry::Open, mach as f32, 640, 1.5, 2.5);
        let [drag, lift] = body.push(&s, false, (0.0, 9.0)).map(|v| f64::from(v / chord) / (0.7 * mach * mach));
        let (l, d) = exact::double_wedge(mach, thickness, alpha).unwrap();
        println!("Mach {mach}, thickness {thickness}, {alpha} deg: lift {lift:.4} / {l:.4}, wave drag {drag:.4} / {d:.4}");
        assert!((lift - l).abs() < 0.08 * l.max(0.02) && (drag / d - 1.0).abs() < 0.08);
    }
}
