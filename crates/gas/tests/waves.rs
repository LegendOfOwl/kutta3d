//! Where the tables of `k3d_aero::rocket` for the wave drag of noses and boat tails come from: from this flow, which the
//! exact answer for cones measures. Need a graphics card and half an hour:
//! `cargo test --release -p k3d-gas --test waves -- --ignored --nocapture --test-threads 1`.

use k3d_aero::{rocket::Nose, supersonic as exact};
use k3d_gas::{Gas, Grid, Outline, Symmetry, depths};
use std::f32::consts::PI;

const HIGH: f32 = 1.0;
const WIDE: f32 = 1.6;
const MACHS: [f64; 6] = [1.2, 1.5, 2.0, 3.0, 4.0, 5.0];

/// Drag of the part between two places over an area, from the pressure on it.
fn drag(line: Vec<[f32; 2]>, part: (f32, f32), area: f32, mach: f64, rows: u32) -> f64 {
    let gpu = k3d_sim::gpu::headless().unwrap();
    let lower: Vec<_> = line.iter().rev().filter(|p| p[1] > 0.0).map(|p| [p[0], -p[1]]).collect();
    let body = Outline(line.into_iter().chain(lower).collect());
    let grid = Grid { n: [(WIDE * rows as f32) as u32, rows], dx: HIGH / rows as f32 };
    let mut gas = Gas::new(&gpu.device, &gpu.queue, grid, Symmetry::Round, mach as f32);
    gas.set_body(depths(&grid, std::slice::from_ref(&body)));
    let s = gas.settle(if mach < 1.3 { 1.5 } else { 2.5 });
    assert!(s.is_sound());
    f64::from(body.push(&s, true, part)[0] / area) / (0.7 * mach * mach)
}

fn nose(shape: Nose, slender: f32, mach: f64, rows: u32) -> f64 {
    // As thick as it can be with its length in the picture, but thin enough for its shock to pass the upper edge.
    let radius = (0.45 / slender).min(0.075);
    let (front, length) = (if slender < 3.0 { 0.45 } else { 0.25 }, 2.0 * radius * slender);
    let line = (0..=200).map(|i| (i as f32 / 200.0).powi(2)).map(|t| [front + t * length, radius * shape.radius(f64::from(t), f64::from(slender)) as f32]);
    drag(line.chain([[front + length + 4.0, radius]]).collect(), (0.0, front + length), PI * radius * radius, mach, rows)
}

/// A cone behind an endless tube, down to a share of its diameter, and a rod behind it. Over the area of the tube.
fn tail(angle: f32, share: f32, mach: f64, rows: u32) -> f64 {
    let (radius, start) = (0.15, 0.3);
    let end = start + radius * (1.0 - share) / angle.to_radians().tan();
    let line = vec![[-4.0, 0.0], [-4.0, radius], [start, radius], [end, share * radius], [end + 4.0, share * radius], [end + 4.0, 0.0]];
    drag(line, (start, end), PI * radius * radius, mach, rows)
}

fn rows(mach: f64) -> u32 {
    if mach < 1.3 { 512 } else { 768 }
}

#[test]
#[ignore = "needs a graphics card"]
fn cones_measure_the_method() {
    for slender in [1.5f32, 3.0, 6.0, 10.0] {
        for mach in [1.5, 2.0, 3.0, 5.0] {
            let e = exact::pressure_coefficient(exact::cone(mach, (0.5 / f64::from(slender)).atan().to_degrees()).unwrap().pressure, mach);
            let [coarse, fine] = [384, 768].map(|r| nose(Nose::Cone, slender, mach, r));
            println!("cone {slender} Mach {mach}: exact {e:.4}, 384 rows {coarse:.4} ({:+.1}%), 768 rows {fine:.4} ({:+.1}%)", 100.0 * (coarse / e - 1.0), 100.0 * (fine / e - 1.0));
            assert!((fine / e - 1.0).abs() < 0.03 && (fine - e).abs() < (coarse - e).abs());
        }
    }
}

#[test]
#[ignore = "needs a graphics card"]
fn the_one_cone_without_an_answer() {
    println!("cone 1 Mach 1.2, its shock stands off: {:.4}", nose(Nose::Cone, 1.0, 1.2, rows(1.2)));
}

#[test]
#[ignore = "needs a graphics card"]
fn noses() {
    for shape in [Nose::Ogive, Nose::Ellipse] {
        for slender in [1.0f32, 1.5, 2.0, 3.0, 4.5, 7.0, 10.0] {
            let line: Vec<String> = MACHS.iter().map(|m| format!("{:.4}", nose(shape, slender, *m, rows(*m)))).collect();
            println!("{shape:?} {slender}: [{}]", line.join(", "));
        }
    }
}

#[test]
#[ignore = "needs a graphics card"]
fn tails() {
    for angle in [3.0f32, 6.0, 10.0, 15.0] {
        for share in [0.8f32, 0.6, 0.4] {
            let line: Vec<String> = MACHS.iter().map(|m| format!("{:.4}", tail(angle, share, *m, rows(*m)))).collect();
            println!("tail {angle} {share}: [{}]", line.join(", "));
        }
    }
}
