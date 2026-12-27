//! The turbulent solver in three directions against exact answers. Need a graphics card:
//! `cargo test --release -p k3d-gas --test les -- --ignored --test-threads 1 --nocapture`.

mod flow;

use flow::Flow;
use k3d_aero::supersonic as exact;
use k3d_gas::les::{Axis, Order, Scheme, Space, Wind, calm, primitive};

const G: f64 = 1.4;

fn nothing(_: [f64; 3]) -> f64 {
    1e3
}

fn cube(n: usize, size: f64) -> Space {
    Space { axes: [0, 1, 2].map(|_| Axis::even(-0.5 * size, 0.5 * size, n)) }
}

const SCHEMES: [(&str, Scheme); 4] = {
    let best = Scheme { order: Order::Fifth, low: true, stages: 2, strong: 1.8, sensor: k3d_gas::les::Sensor::Squeeze, jump: 1.3, cfl: 0.8, means: true };
    [
        ("limited", Scheme { order: Order::Limited, low: false, ..best }),
        ("third", Scheme { order: Order::Third, ..best }),
        ("fifth", best),
        ("fifth, 3 stages", Scheme { stages: 3, ..best }),
    ]
};

#[test]
#[ignore = "needs a graphics card"]
fn an_even_wind_stays_even_on_uneven_cells() {
    let velocity = [2.0, 0.5, -0.3];
    for (name, scheme) in SCHEMES {
        let axes = [0, 1, 2].map(|a| Axis::stretched(0.02, [-0.2, 0.2 + 0.1 * a as f64], [-1.0, 1.0], 1.07));
        let mut f = Flow::new(Space { axes }, scheme, Wind { velocity, ..Wind::along_x(2.0) }, &nothing, &|_| calm(velocity));
        let helped = f.run(4.0);
        let worst = f.state.chunks_exact(5).map(primitive).flat_map(|a| (0..5).map(move |q| (f64::from(a[q]) - calm(velocity)[q]).abs())).fold(0.0, f64::max);
        println!("{name}: {:?} cells, {} steps, worst error {worst:.1e}, helped {helped:?}", f.les.space.n(), f.les.steps);
        assert!(worst < 2e-5 && helped == [0, 0]);
    }
}

/// The means of the vortex of `konsey/opus/s2d.py`, its axis along z: carried 180 cells in a box without ends.
#[test]
#[ignore = "needs a graphics card"]
fn a_vortex_keeps_its_strength() {
    for (radius, wanted) in [(2.0, 0.0), (3.0, 0.9), (5.0, 0.97)] {
        for (name, scheme) in SCHEMES {
            let n = 96;
            let space = Space { axes: [Axis::even(-48.0, 48.0, n), Axis::even(-48.0, 48.0, n), Axis::even(0.0, 8.0, 8)] };
            let b = 0.3 * 0.5f64.exp();
            let wind = [0.5, 0.25, 0.0];
            let start = |x: [f64; 3]| {
                let g = (-0.5 * (x[0] * x[0] + x[1] * x[1]) / (radius * radius)).exp();
                let t = 1.0 - 0.2 * b * b * g * g;
                [t.powf(2.5), wind[0] - b * x[1] / radius * g, wind[1] + b * x[0] / radius * g, 0.0, t.powf(3.5) / G]
            };
            let mut f = Flow::new(space, scheme, Wind { velocity: wind, layer: None, wrap: true, viscosity: 0.0 }, &nothing, &start);
            let whole = |f: &Flow| f.state.chunks_exact(5).map(|u| f64::from(u[0])).sum::<f64>();
            let energy = |f: &Flow| {
                f.state.chunks_exact(5).map(primitive).map(|a| f64::from(a[0]) * ((f64::from(a[1]) - wind[0]).powi(2) + (f64::from(a[2]) - wind[1]).powi(2))).sum::<f64>()
            };
            let (e, m) = (energy(&f), whole(&f));
            f.run(180.0 / wind[0].hypot(wind[1]));
            let (left, mass) = (energy(&f) / e, whole(&f) / m - 1.0);
            println!("radius {radius}, {name}: energy left {left:.3}, mass {mass:+.1e}, {} steps", f.les.steps);
            assert!(mass.abs() < 1e-5);
            assert!(!name.starts_with("fifth") || left > wanted, "{left}");
        }
    }
}

/// Exact solution of the shock tube at x / t: Toro, Riemann Solvers and Numerical Methods, chapter 4, for a shock to the right and a fan to the left.
fn tube([rl, pl]: [f64; 2], [rr, pr]: [f64; 2], s: f64) -> [f64; 3] {
    let (cl, cr) = ((G * pl / rl).sqrt(), (G * pr / rr).sqrt());
    let fan = |p: f64| 2.0 * cl / (G - 1.0) * (1.0 - (p / pl).powf((G - 1.0) / (2.0 * G)));
    let shock = |p: f64| (p - pr) * (2.0 / ((G + 1.0) * rr) / (p + (G - 1.0) / (G + 1.0) * pr)).sqrt();
    let (mut a, mut b) = (pr, pl);
    for _ in 0..80 {
        let p = 0.5 * (a + b);
        if shock(p) < fan(p) { a = p } else { b = p }
    }
    let (p, u) = (a, fan(a));
    let front = cr * ((G + 1.0) / (2.0 * G) * p / pr + (G - 1.0) / (2.0 * G)).sqrt();
    let k = (G - 1.0) / (G + 1.0);
    let after = cl * (p / pl).powf((G - 1.0) / (2.0 * G));
    if s > front {
        [rr, 0.0, pr]
    } else if s > u {
        [rr * (p / pr + k) / (k * p / pr + 1.0), u, p]
    } else if s > u - after {
        [rl * (p / pl).powf(1.0 / G), u, p]
    } else if s > -cl {
        let c = 2.0 / (G + 1.0) * cl - k * s;
        [rl * (c / cl).powf(2.0 / (G - 1.0)), s + c, pl * (c / cl).powf(2.0 * G / (G - 1.0))]
    } else {
        [rl, 0.0, pl]
    }
}

/// A shock, a contact and a fan that run through the cells at an angle.
#[test]
#[ignore = "needs a graphics card"]
fn a_tilted_shock_tube() {
    let way = [3.0, 2.0, 1.0].map(|v: f64| v / 14f64.sqrt());
    // On the left the air of the wind, so that no wave enters from there; those from the right have not come far enough.
    for (left, right) in [([1.0, 1.0 / G], [0.125, 0.1 / G]), ([1.0, 1.0 / G], [0.1, 0.01 / G])] {
        for (name, scheme) in SCHEMES {
            let start = |x: [f64; 3]| {
                let [r, p] = if (0..3).map(|a| x[a] * way[a]).sum::<f64>() < 0.0 { left } else { right };
                [r, 0.0, 0.0, 0.0, p]
            };
            let calm = Wind { velocity: [0.0; 3], layer: None, wrap: false, viscosity: 0.0 };
            let mut f = Flow::new(cube(160, 160.0), scheme, calm, &nothing, &start);
            // Until the shock has gone 36 cells.
            let mut front = 0.0;
            while tube(left, right, front)[0] != right[0] || front == 0.0 {
                front += 0.001;
            }
            let time = 36.0 / front;
            let helped = f.run(time);
            let (mut sum, mut count) = ([0.0; 3], 0);
            let look = |s: f64| {
                let got = f.at(way.map(|w| w * s));
                [got[0], (0..3).map(|a| got[a + 1] * way[a]).sum(), got[4]]
            };
            let speed = tube(left, right, 0.999 * front)[1];
            let mut s = -40.0;
            while s < 45.0 {
                let (got, want) = (look(s), tube(left, right, s / time));
                (0..3).for_each(|q| sum[q] += (got[q] - want[q]).abs() / [left[0], speed, left[1]][q]);
                count += 1;
                s += 0.5;
            }
            // In the middle between contact and shock.
            let (got, want) = (look(0.5 * (speed + front) * time), tube(left, right, 0.5 * (speed + front)));
            let worst = [0, 1, 2].map(|q| 100.0 * (got[q] / want[q] - 1.0));
            let mean = sum.map(|v| v / f64::from(count));
            println!("pressure ratio {:.0}, {name}: mean error of density, speed, pressure {mean:.4?}, behind the shock {worst:.2?} %, helped {helped:?}", left[1] / right[1]);
            assert!(worst.iter().all(|w| w.abs() < 3.0));
        }
    }
}

/// Distance to a sharp cone from the origin along x.
fn cone(half: f64) -> impl Fn([f64; 3]) -> f64 + Sync {
    let (s, c) = half.to_radians().sin_cos();
    move |x| {
        let r = x[1].hypot(x[2]);
        if x[0] * c + r * s < 0.0 { x[0].hypot(r) } else { r * c - x[0] * s }
    }
}

/// Pressure on the skin, angle of the shock, the ripple around the axis, and what goes in against what comes out.
#[test]
#[ignore = "needs a graphics card"]
fn cones() {
    for (mach, angle) in [(2.0, 15.0), (3.0, 10.0), (5.0, 15.0)] {
        let e = exact::cone(mach, angle).unwrap();
        for (name, scheme) in SCHEMES.into_iter().take(3) {
            let (dx, side) = (1.0 / 100.0, (e.shock.to_radians().tan() + 0.12).min(1.0));
            let across = Axis::even(-side, side, (2.0 * side / dx).round() as usize);
            let space = Space { axes: [Axis::even(-0.1, 1.2, 130), across.clone(), across] };
            let mut f = Flow::new(space, scheme, Wind::along_x(mach), &cone(angle), &|_| calm([mach, 0.0, 0.0]));
            let helped = f.run(4.0 * 1.3 / (mach - 1.0));
            let (sin, cos) = angle.to_radians().sin_cos();
            let (mut skin, mut fronts) = (vec![], vec![]);
            for i in 0..16 {
                let turn = std::f64::consts::TAU * (f64::from(i) + 0.3) / 16.0;
                let x = 0.95;
                let out = 2.0 * dx;
                let r = x * sin / cos;
                skin.push(f.at([x - out * sin, (r + out * cos) * turn.cos(), (r + out * cos) * turn.sin()])[4] * G);
                let p = |r: f64| f.at([x, r * turn.cos(), r * turn.sin()])[4] * G;
                // The pressure at the shock itself is not that on the skin.
                let jump = exact::normal_shock(mach * e.shock.to_radians().sin()).1;
                let mut r = side - 2.0 * dx;
                while p(r) < 0.5 * (1.0 + jump) && r > 0.0 {
                    r -= 0.05 * dx;
                }
                fronts.push((r / x).atan().to_degrees());
            }
            let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
            let cp: Vec<f64> = skin.iter().map(|p| exact::pressure_coefficient(*p, mach)).collect();
            let want = exact::pressure_coefficient(e.pressure, mach);
            let ripple = (cp.iter().map(|c| (c - mean(&cp)).powi(2)).sum::<f64>() / 16.0).sqrt() / want;
            let front = std::f64::consts::PI * (1.2 * sin / cos).powi(2) * mach;
            let [walls, edges, rest] = f.budget(20).map(|v| 100.0 * v / front);
            println!(
                "Mach {mach}, {angle} deg, {name}: Cp {:.4} / {want:.4} ({:+.1}%), around the axis {:.1}%, shock {:.2} / {:.2}, of the mass on its front {walls:+.2}% through the walls, {edges:+.2}% through the edges, {rest:+.4}% unknown, helped {helped:?}",
                mean(&cp), 100.0 * (mean(&cp) / want - 1.0), 100.0 * ripple, mean(&fronts), e.shock
            );
            assert!((mean(&cp) / want - 1.0).abs() < 0.02 && (mean(&fronts) - e.shock).abs() < 0.4);
            // The steps of a slanted skin take a little in, less with more cells; nothing else may be missing.
            assert!(walls.abs() < 5.0 && rest.abs() < 0.01, "{walls} {rest}");
        }
    }
}

#[test]
#[ignore = "needs a graphics card"]
fn spheres_hold_their_shock_ahead() {
    for (mach, fine) in [(2.0f64, 1), (2.0, 2), (3.0, 1), (5.0, 1)] {
        for (name, scheme) in SCHEMES.into_iter().filter(|s| s.0 == "fifth" || fine == 1).take(3) {
            let dx = 1.0 / (30.0 * fine as f64);
            let across = Axis::even(-2.2, 2.2, 132 * fine);
            // Behind the widest place the flow is faster than sound everywhere, so the end may cut the sphere there.
            let space = Space { axes: [Axis::even(-1.8, 0.2, 60 * fine), across.clone(), across] };
            let ball = |x: [f64; 3]| (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]).sqrt() - 1.0;
            let mut f = Flow::new(space, scheme, Wind::along_x(mach), &ball, &|x| calm([mach * (ball(x)).clamp(0.0, 1.0), 0.0, 0.0]));
            let helped = f.run(12.0);
            let front = f.at([-1.0 - 0.5 * dx, 0.0, 0.0])[4] * G;
            let middle = 0.5 * (1.0 + exact::normal_shock(mach).1);
            let p = |x: f64| f.at([x, 0.0, 0.0])[4] * G;
            let places: Vec<f64> = (0..).map(|k| -1.75 + 0.05 * dx * f64::from(k)).take_while(|x| *x < -1.0 - dx).collect();
            let half = places.iter().find(|x| p(**x) > middle).unwrap();
            let rise = |x: f64| p(x + 0.5 * dx) - p(x - 0.5 * dx);
            let steep = places.iter().copied().max_by(|a, b| rise(*a).total_cmp(&rise(*b))).unwrap();
            println!(
                "Mach {mach}, {} cells per radius, {name}: shock at {:.3}, steepest {:.3} / {:.3}, pressure in front {front:.2} / {:.2} ({:+.1}%), helped {helped:?}",
                30 * fine, -1.0 - half, -1.0 - steep, exact::sphere_distance(mach), exact::pitot(mach), 100.0 * (front / exact::pitot(mach) - 1.0)
            );
            assert!((front / exact::pitot(mach) - 1.0).abs() < 0.03);
            let [walls, edges, rest] = f.budget(20).map(|v| 100.0 * v / (std::f64::consts::PI * mach));
            println!("  of the mass on its front {walls:+.2}% through the walls, {edges:+.2}% through the edges, {rest:+.4}% unknown");
            assert!(walls.abs() < 2.0 && rest.abs() < 0.01, "{walls} {rest}");
        }
    }
}
