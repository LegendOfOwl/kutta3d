//! Checks the solver against known flows and prints expected, measured and
//! deviation. Pick cases by name; without arguments all of them run.
//!
//!     cargo run --release -p k3d-sim --example validate -- sphere wing
//!
//! No constant in the solver is fitted to these numbers. The laminar cases switch the
//! eddy viscosity off (cs = 0) and say so; everything else runs the tunnel's defaults.
//! References are for free air; the note gives the confinement.

use glam::{Mat4, Vec3, vec3};
use k3d_geom::types::{Domain, Sdf};
use k3d_sim::{Options, SimParams, Solver, gpu, gpu::Gpu, half, read_geo, read_shear, read_state, shapes};
use std::f32::consts::PI;
use std::sync::Arc;

#[path = "validate/disc.rs"]
mod disc;

const CASES: &[(&str, fn(&Gpu))] = &[
    ("taylor", taylor),
    ("sphere", sphere),
    ("sphere300", sphere300),
    ("bluff", bluff),
    ("position", position),
    ("cylinder", cylinder),
    ("friction", friction),
    ("plate", plate),
    ("foil", foil),
    ("wing24", |g| slope(g, 24.0, 5.0, 1.5, &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0])),
    ("wing32", |g| slope(g, 32.0, 5.0, 1.5, &[1.0, 2.0, 4.0, 6.0, 8.0])),
    ("wing44", |g| slope(g, 44.0, 5.0, 1.5, &[3.0, 6.0])),
    ("wander", wander),
    ("wingwide", |g| slope(g, 24.0, 10.0, 4.0, &[1.0, 2.0, 4.0, 6.0, 8.0])),
    ("stall", stall),
    ("camber", camber),
    ("mirror", mirror),
    ("robust", robust),
    ("robust2", robust2),
    ("mlups", mlups),
    ("disc", disc::momentum),
    ("discgrid", disc::grid),
    ("discwalls", disc::walls),
    ("discmach", disc::mach),
    ("discswirl", disc::swirl),
    ("disctilt", disc::tilt),
    ("dischover", disc::hover),
    ("disclevel", disc::level),
    ("discwing", disc::wing),
    ("disccouple", disc::couple),
];

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if let Some(a) = args.iter().find(|a| !CASES.iter().any(|c| c.0 == **a)) {
        let names: Vec<&str> = CASES.iter().map(|c| c.0).collect();
        eprintln!("unknown case '{a}'; available: {}", names.join(" "));
        std::process::exit(2);
    }
    let g = gpu::headless().expect("GPU");
    println!("{}\n{:<44} {:>9} {:>9} {:>8}  conditions", g.adapter.get_info().name, "case", "expected", "measured", "dev");
    for (name, run) in CASES {
        if args.is_empty() || args.iter().any(|a| a == name) {
            let t = std::time::Instant::now();
            run(&g);
            println!("  [{name}: {:.1} s]", t.elapsed().as_secs_f32());
        }
    }
}

fn row(what: &str, expected: f32, measured: f32, note: &str) {
    if expected == 0.0 {
        return println!("{what:<44} {expected:>9.4} {measured:>9.4} {:>8}  {note}", "");
    }
    println!("{what:<44} {expected:>9.4} {measured:>9.4} {:>+7.1}%  {note}", 100.0 * (measured / expected - 1.0));
}

/// A box in units of the reference length: upstream, downstream, height, span
/// (of the simulated part), with `cells` per unit.
fn tunnel(cells: f32, up: f32, down: f32, height: f32, span: f32, symmetric: bool) -> Domain {
    let n = [up + down, height, span].map(|v| ((v * cells / 4.0).round() as u32).max(1) * 4);
    let dx = 1.0 / cells;
    let z = if symmetric { 0.0 } else { -0.5 * n[2] as f32 * dx };
    let lo = vec3(-up, -0.5 * n[1] as f32 * dx, z);
    Domain { n, dx, origin: lo + 0.5 * dx, symmetric, ground: false, ref_len: 1.0 }
}

/// Run for `t` convective times and average the total force over the last
/// `tail` of it. Returns force and moment.
fn average(s: &mut Solver, t: f32, tail: f32) -> (Vec3, Vec3) {
    let (f, m, _, _) = split(s, t, tail);
    (f, m)
}

/// The same with the part of the force that the pressure makes and the friction by the wall law.
/// What the pressure leaves of the force is viscous stress, real or numerical.
fn split(s: &mut Solver, t: f32, tail: f32) -> (Vec3, Vec3, Vec3, Vec3) {
    let steps = (t / (s.params().u * s.domain().dx)) as u32;
    let (mut f, mut m, mut q, mut r, mut n) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, 0.0);
    for k in 0..steps / 20 {
        let l = s.run(20);
        assert!(!l.unstable, "flow blew up at step {}", 20 * k);
        if (k * 20) as f32 >= steps as f32 * (1.0 - tail) {
            f += l.parts.iter().map(|p| p.force).sum::<Vec3>();
            m += l.parts.iter().map(|p| p.moment).sum::<Vec3>();
            q += l.parts.iter().map(|p| p.pressure).sum::<Vec3>();
            r += l.parts.iter().map(|p| p.friction).sum::<Vec3>();
            n += 1.0;
        }
    }
    (f / n, m / n, q / n, r / n)
}

/// Drag taken the second way, pressure on the wall plus friction by the wall law, next to the
/// momentum exchange that `Loads` reports.
fn second(pressure: f32, friction: f32) -> String {
    format!("pressure {pressure:.4} + wall-law friction {friction:.4} = {:.4}", pressure + friction)
}

/// Decay of a periodic vortex array, in each of the three coordinate planes.
fn taylor(g: &Gpu) {
    let nu = 0.005f64;
    for (a, b, name) in [(0, 1, "xy"), (1, 2, "yz"), (2, 0, "zx")] {
        let mut n = [4u32; 3];
        (n[a], n[b]) = (64, 64);
        let d = Domain { n, dx: 1.0 / 64.0, origin: Vec3::ZERO, symmetric: false, ground: false, ref_len: 1.0 };
        let p = SimParams { u: 0.04, re: (0.04 * 64.0 / nu) as f32, cs: 0.0, wall_model: true, ..Default::default() };
        let mut s = Solver::with_options(&g.device, &g.queue, d, p, Options { periodic: [true; 3], ..Default::default() });
        let k = std::f64::consts::TAU / 64.0;
        s.write_state(|c| {
            let (x, y) = (c[a] as f64 * k, c[b] as f64 * k);
            let mut u = [0.0; 3];
            (u[a], u[b]) = (-0.04 * x.cos() * y.sin(), 0.04 * x.sin() * y.cos());
            (1.0 - 3.0 * 0.04 * 0.04 / 4.0 * ((2.0 * x).cos() + (2.0 * y).cos()), u)
        });
        let energy = |s: &Solver| s.read_macro().iter().map(|v| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) as f64).sum::<f64>();
        s.run(200);
        let e0 = energy(&s);
        s.run(2000);
        let measured = (e0 / energy(&s)).ln() / (4.0 * k * k * 2000.0);
        row(&format!("Taylor-Green viscosity, {name} plane"), nu as f32, measured as f32, "64 cells per wave, periodic, tau 0.515, cs 0");
    }
}

fn sphere_cd(g: &Gpu, cells: f32, side: f32, re: f32, t: f32, cs: f32) -> (f32, String) {
    let d = tunnel(cells, 5.0, 10.0, side, 0.5 * side, true);
    let mut s = Solver::new(&g.device, &g.queue, d, SimParams { u: 0.08, re, cs, wall_model: true, friction: true, ..Default::default() });
    s.set_parts(&[shapes::sphere(1.0, 0.5 * d.dx)]);
    let (f, _, q, r) = split(&mut s, t, 0.3);
    let area = 0.25 * PI;
    (f.x / area, second(q.x / area, r.x / area))
}

fn sphere(g: &Gpu) {
    for (cells, side, cs) in [(12.0, 10.0, 0.0), (16.0, 10.0, 0.0), (20.0, 10.0, 0.0), (16.0, 6.0, 0.0), (16.0, 10.0, 0.12)] {
        let (cd, other) = sphere_cd(g, cells, side, 100.0, 24.0, cs);
        let note = format!("D = {cells} cells, side {side} D, blockage {:.1} %, cs {cs}; {other}", 25.0 * PI / (side * side));
        row("sphere Cd, Re 100", 1.09, cd, &note);
    }
}

fn sphere300(g: &Gpu) {
    for (cells, cs) in [(16.0, 0.0), (20.0, 0.0), (16.0, 0.12)] {
        let (cd, other) = sphere_cd(g, cells, 10.0, 300.0, 60.0, cs);
        row("sphere Cd, Re 300", 0.66, cd, &format!("D = {cells} cells, side 10 D, blockage 0.8 %, cs {cs}; {other}"));
    }
}

/// Round bodies at high Re: where the flow leaves them depends on boundary layers that the
/// grid does not see. A smooth sphere below its drag crisis (Re 3e5) has a laminar layer, above
/// it or with a trip a turbulent one: the solver must be told. The cube, whose edges fix the
/// separation, is the easy one. References from memory.
fn bluff(g: &Gpu) {
    for (name, re, laminar, cells, expected) in [
        ("sphere", 1e4f32, true, 24.0, 0.40),
        ("sphere", 1e5, true, 24.0, 0.47),
        ("sphere", 1e5, true, 32.0, 0.47),
        ("sphere", 1e6, false, 24.0, 0.15),
        ("sphere", 1e6, false, 32.0, 0.15),
        ("cube", 1e5, false, 24.0, 1.05),
        ("cube", 1e5, true, 24.0, 1.05),
    ] {
        let d = tunnel(cells, 3.0, 6.0, 6.0, 3.0, true);
        let mut s = Solver::new(&g.device, &g.queue, d, SimParams { u: 0.08, re, laminar, friction: true, ..Default::default() });
        let (body, area) = if name == "cube" { (shapes::cuboid(Vec3::ONE, 0.5 * d.dx), 1.0) } else { (shapes::sphere(1.0, 0.5 * d.dx), 0.25 * PI) };
        s.set_parts(&[body]);
        let (f, _, q, r) = split(&mut s, 40.0, 0.5);
        let layer = if laminar { "laminar" } else { "turbulent" };
        let note = format!("{layer} layer, D = {cells} cells, side 6 D, cs 0.12; {}", second(q.x / area, r.x / area));
        row(&format!("{name} Cd, Re {re:.0e}"), expected, f.x / area, &note);
    }
}

/// How far chance decides about the laminar sphere: at six places within a cell, with the
/// equilibrium that prefers no direction of the grid (the default) and with the plain one.
fn position(g: &Gpu) {
    for cells in [24.0f32, 32.0] {
        for isotropic in [false, true] {
            let d = tunnel(cells, 3.0, 6.0, 6.0, 3.0, true);
            let p = SimParams { u: 0.08, re: 1e5, laminar: true, ..Default::default() };
            let mut s = Solver::with_options(&g.device, &g.queue, d, p, Options { isotropic, ..Default::default() });
            s.set_parts(&[shapes::sphere(1.0, 0.5 * d.dx)]);
            let cd: Vec<f32> = (0..6).map(|k| {
                let at = vec3((k as f32 * 0.618).fract(), k as f32 / 6.0, 0.0) * d.dx;
                s.set_transforms(&[Mat4::from_translation(at)], &[true], true);
                s.reset();
                average(&mut s, 40.0, 0.5).0.x / (0.25 * PI)
            }).collect();
            let m = mean(cd.iter().copied());
            let scatter = mean(cd.iter().map(|c| (c - m).powi(2))).sqrt();
            let list: Vec<String> = cd.iter().map(|c| format!("{c:.3}")).collect();
            row(&format!("sphere Cd, Re 1e5, laminar, D = {cells} cells"), 0.47, m, &format!("isotropic {isotropic}, mean of 6 places in a cell, scatter {scatter:.3}: {}", list.join(" ")));
        }
    }
}

fn cylinder(g: &Gpu) {
    let (cells, height) = (20.0, 20.0);
    let d = tunnel(cells, 8.0, 20.0, height, 0.2, false);
    let p = SimParams { u: 0.08, re: 200.0, cs: 0.0, wall_model: true, friction: true, ..Default::default() };
    let mut s = Solver::with_options(&g.device, &g.queue, d, p, Options { periodic: [false, false, true], ..Default::default() });
    s.set_parts(&[shapes::cylinder(1.0, 1.0, 0.5 * d.dx)]);
    let area = 0.2;
    let (dt, batch) = (p.u * d.dx, 20);
    let (mut cd, mut pressure, mut rub, mut lift) = (0.0, 0.0, 0.0, vec![]);
    let (total, tail) = (110.0, 50.0);
    for k in 0..(total / (dt * batch as f32)) as u32 {
        let t = (k * batch) as f32 * dt;
        // A short sideways shake starts the shedding, which symmetry would delay.
        let y = if t < 3.0 { 0.1 * (PI * t / 1.5).sin() } else { 0.0 };
        s.set_transforms(&[Mat4::from_translation(vec3(0.0, y, 0.0))], &[true], false);
        let l = s.run(batch);
        assert!(!l.unstable);
        if t > total - tail {
            cd += l.parts[0].force.x / area;
            pressure += l.parts[0].pressure.x / area;
            rub += l.parts[0].friction.x / area;
            lift.push(l.parts[0].force.y / area);
        }
    }
    // Upward zero crossings, interpolated, give the mean period.
    let cross: Vec<f32> = (1..lift.len())
        .filter(|i| lift[i - 1] < 0.0 && lift[*i] >= 0.0)
        .map(|i| i as f32 - lift[i] / (lift[i] - lift[i - 1]))
        .collect();
    let period = (cross[cross.len() - 1] - cross[0]) / (cross.len() - 1) as f32 * batch as f32 * dt;
    let rms = (lift.iter().map(|v| v * v).sum::<f32>() / lift.len() as f32).sqrt();
    let note = format!("D = 20 cells, height 20 D, blockage 5 % (references: unbounded), 2D, cs 0, {} periods, Cl rms {rms:.2}", cross.len() - 1);
    row("cylinder Strouhal number, Re 200", 0.197, 1.0 / period, &note);
    row("cylinder Cd, Re 200 (2D computations)", 1.34, cd / lift.len() as f32, &second(pressure / lift.len() as f32, rub / lift.len() as f32));
}

/// Friction along a plate in the wind against boundary-layer theory: Blasius for a laminar
/// layer, Schultz-Grunow (1940) for a turbulent one from the nose on. At Re 1000 the grid
/// resolves the layer; at the others the wall law stands for it. The plate is 5 % thick and
/// ends at x = 1.15.
fn plate(g: &Gpu) {
    let blasius = |re: f32| 0.664 / re.sqrt();
    let grunow = |re: f32| 0.370 * re.log10().powf(-2.584);
    for (re, laminar) in [(1e3f32, false), (1e5, true), (1e6, false)] {
        for cells in [48.0f32, 96.0] {
            let d = tunnel(cells, 0.75, 2.0, 3.0, 4.0 / cells, false);
            let p = SimParams { u: 0.08, re, laminar, shear: true, ..Default::default() };
            let mut s = Solver::with_options(&g.device, &g.queue, d, p, Options { periodic: [false, false, true], ..Default::default() });
            s.set_parts(&[shapes::plate(1.15, 0.05, 0.15, 1.0, 0.25 * d.dx)]);
            // The law is evaluated at the height of the first cell, so that height matters.
            let stations = [0.3f32, 0.6, 0.9];
            let cf: Vec<[f32; 3]> = [0.05, 0.3, 0.55, 0.8].iter().map(|offset| {
                s.set_transforms(&[Mat4::from_translation(vec3(0.0, offset * d.dx, 0.0))], &[true], true);
                s.reset();
                split(&mut s, 12.0, 0.2);
                let shear = read_shear(&s);
                // Mean over both sides and a tenth of the length.
                stations.map(|x| {
                    let near = |i: usize| (d.to_world(vec3((i % d.n[0] as usize) as f32, 0.0, 0.0)).x - x).abs() < 0.05;
                    let (sum, weight) = shear.iter().enumerate().filter(|(i, _)| near(*i)).fold((0.0, 0.0), |s, (_, t)| (s.0 + t[3] * t[0], s.1 + t[3]));
                    1e3 * sum / weight
                })
            }).collect();
            let (name, law) = if re > 1e5 { ("turbulent", grunow as fn(f32) -> f32) } else { ("laminar", blasius as fn(f32) -> f32) };
            for (k, x) in stations.into_iter().enumerate() {
                let v = |i: usize| cf[i][k];
                let note = format!("{cells} cells to x = 1, mean of four sub-cell heights: {:.2} {:.2} {:.2} {:.2}", v(0), v(1), v(2), v(3));
                row(&format!("plate 1000 Cf, {name}, Re_x {:.1e}", re * x), 1e3 * law(re * x), mean(cf.iter().map(|c| c[k])), &note);
            }
        }
    }
}

/// Friction that a slab tilted against the grid takes from a flow along it, in a box that
/// repeats itself, against the wall law evaluated in the cells next to it.
fn friction(g: &Gpu) {
    let (dx, re) = (1.0 / 32.0, 1e5);
    for run in [0u32, 8, 4, 2, 1] {
        let n = if run == 0 { [16, 64, 4] } else { [64 * run, 64, 4] };
        let tilt = if run == 0 { 0.0 } else { (1.0 / run as f32).atan() };
        let d = Domain { n, dx, origin: Vec3::splat(0.5 * dx), symmetric: false, ground: false, ref_len: 1.0 };
        let p = SimParams { u: 0.08, re, ..Default::default() };
        let along = vec3(tilt.cos(), tilt.sin(), 0.0);
        let ratios = [0.05f32, 0.3, 0.55, 0.8].map(|offset| {
            let mut s = Solver::with_options(&g.device, &g.queue, d, p, Options { periodic: [true; 3], ..Default::default() });
            let slab = shapes::cuboid(vec3(1.5 * n[0] as f32 * dx + 1.0, 0.5, 1.0), 0.5 * dx);
            s.set_parts(&vec![slab; 3]);
            let pose = |k: f32| {
                let c = vec3(0.5 * n[0] as f32, (0.5 + k) * n[1] as f32 + offset, 1.5);
                Mat4::from_translation(d.to_world(c)) * Mat4::from_rotation_z(tilt)
            };
            s.set_transforms(&[pose(-1.0), pose(0.0), pose(1.0)], &[true; 3], true);
            s.write_state(|_| (1.0, [p.u as f64 * along.x as f64, p.u as f64 * along.y as f64, 0.0]));
            s.run(600);
            let f = (0..10).map(|_| s.run(20).parts.iter().map(|p| p.force).sum::<Vec3>()).sum::<Vec3>() / 10.0;
            let (geo, m) = (read_geo(&s), read_state(&s));
            let at = |x: u32, y: u32| (x + n[0] * (y % n[1])) as usize;
            let phi = |x, y| half(geo[at(x, y)] as u16);
            let nu = p.u / dx / re;
            // One wall cell above and one below the slab in every column.
            let law: f32 = (0..n[0] * n[1])
                .map(|k| (k % n[0], k / n[0]))
                .filter(|(x, y)| phi(*x, *y) >= 0.0 && (phi(*x, y + 1) < 0.0 || phi(*x, y + n[1] - 1) < 0.0))
                .map(|(x, y)| {
                    let v = m[at(x, y)];
                    (vec3(v[1], v[2], v[3]).dot(along).max(0.0) / 8.3).powf(1.75) * (nu / phi(x, y).max(0.05)).powf(0.25)
                })
                .sum();
            f.dot(along) * 0.5 * p.u * p.u / (4.0 * dx * dx) / (law / tilt.cos())
        });
        let note = format!("at four sub-cell heights: {:.2} {:.2} {:.2} {:.2}", ratios[0], ratios[1], ratios[2], ratios[3]);
        row(&format!("wall friction / wall law, tilt {:.0} deg", tilt.to_degrees()), 1.0, mean(ratios.into_iter()), &note);
    }
}

const AR: f32 = 6.0;

/// Lifting-line theory for an untwisted rectangular wing (Glauert's series, solved
/// numerically): lift slope per rad and the induced drag factor 1/e. An elliptic wing
/// would have 2 pi AR / (AR + 2) and 1, which is 4 % too much lift here.
fn lifting_line() -> (f32, f32) {
    const M: usize = 20;
    let mu = 2.0 * std::f64::consts::PI / (4.0 * AR as f64);
    // Odd terms only, collocated over half the span; Gaussian elimination.
    let mut a = [[0f64; M + 1]; M];
    for (i, r) in a.iter_mut().enumerate() {
        let t = (i + 1) as f64 / M as f64 * std::f64::consts::FRAC_PI_2;
        for (k, v) in r[..M].iter_mut().enumerate() {
            let n = (2 * k + 1) as f64;
            *v = (n * t).sin() * (mu * n + t.sin());
        }
        r[M] = mu * t.sin();
    }
    for c in 0..M {
        let best = (c..M).max_by(|i, j| a[*i][c].abs().total_cmp(&a[*j][c].abs())).unwrap();
        a.swap(c, best);
        let pivot = a[c];
        for (_, r) in a.iter_mut().enumerate().filter(|r| r.0 != c) {
            let k = r[c] / pivot[c];
            r.iter_mut().zip(pivot).for_each(|(x, y)| *x -= k * y);
        }
    }
    let x: Vec<f64> = (0..M).map(|i| a[i][M] / a[i][i]).collect();
    let induced: f64 = x.iter().enumerate().map(|(k, v)| (2 * k + 1) as f64 * (v / x[0]).powi(2)).sum();
    ((std::f64::consts::PI * AR as f64 * x[0]) as f32, induced as f32)
}

/// Plausible profile drag of a 12 % section at Re 1e5: from laminar-bucket values to a
/// turbulent layer over the whole chord.
const PROFILE_CD: [f32; 2] = [0.013, 0.019];

/// CL, CD, the pressure's share of CD and the friction by the wall law of a rectangular wing of unit chord and aspect ratio 6.
fn wing_loads(s: &mut Solver, alpha: f32, t: f32) -> [f32; 4] {
    s.set_transforms(&[Mat4::from_rotation_z(-alpha.to_radians())], &[true], true);
    s.reset();
    let (f, _, q, r) = split(s, t, 0.4);
    let (f, q, r) = (f / AR, q.x / AR, r.x / AR);
    let i = lifting_line().1 * f.y * f.y / (PI * AR);
    let [lo, hi] = PROFILE_CD.map(|p| p + i);
    println!("    alpha {alpha:>5.1}: CL {:>7.3}, CD {:>7.4} ({}), expected CD at this CL {lo:.3}..{hi:.3} (induced {i:.3})", f.y, f.x, second(q, r));
    [f.y, f.x, q, r]
}

fn mean(v: impl Iterator<Item = f32> + Clone) -> f32 {
    v.clone().sum::<f32>() / v.count() as f32
}

/// Section behaviour, and how much the position of the trailing edge between the cells
/// matters: a slice of a wing at six heights within one cell. The plate is thinner than
/// a cell; its blunt edge is where the lift once was arbitrary.
fn foil(g: &Gpu) {
    let cells = 32.0;
    let d = tunnel(cells, 3.0, 5.0, 8.0, 4.0 / cells, false);
    let opt = Options { periodic: [false, false, true], ..Default::default() };
    let mut s = Solver::with_options(&g.device, &g.queue, d, SimParams { u: 0.08, re: 1e5, friction: true, ..Default::default() }, opt);
    for (name, body) in [("0012", shapes::wing("0012", 2.0, 0.5 * d.dx)), ("plate 2 %", shapes::cuboid(vec3(1.0, 0.02, 2.0), 0.25 * d.dx))] {
        s.set_parts(&[body]);
        for alpha in [0f32, 4.0, 8.0] {
            let r: Vec<[Vec3; 3]> = (0..6)
                .map(|k| {
                    let y = (k as f32 + 0.13) / 6.0 * d.dx;
                    s.set_transforms(&[Mat4::from_translation(vec3(0.6 * y, y, 0.0)) * Mat4::from_rotation_z(-alpha.to_radians())], &[true], true);
                    s.reset();
                    let (f, _, q, r) = split(&mut s, 20.0, 0.4);
                    [f, q, r].map(|v| v / (4.0 * d.dx))
                })
                .collect();
            let (cl, cd) = (mean(r.iter().map(|f| f[0].y)), mean(r.iter().map(|f| f[0].x)));
            let rms = |v: f32, k: usize| mean(r.iter().map(move |f| (f[0][k] - v).powi(2))).sqrt();
            let note = format!("chord {cells} cells, 2D, cs 0.12, mean of 6 sub-cell positions, scatter {:.3}", rms(cl, 1));
            row(&format!("{name} section CL at {alpha} deg (2 pi alpha)"), 2.0 * PI * alpha.to_radians(), cl, &note);
            let other = second(mean(r.iter().map(|f| f[1].x)), mean(r.iter().map(|f| f[2].x)));
            println!("    CD {cd:.4} (scatter {:.4}), the second way {other}; an attached 12 % section has {:.3}..{:.3}", rms(cd, 0), PROFILE_CD[0], PROFILE_CD[1]);
        }
    }
}

/// Lift-curve slope through the origin and the mean drag, against lifting-line theory.
fn slope(g: &Gpu, cells: f32, height: f32, side: f32, angles: &[f32]) {
    let (a, induced) = lifting_line();
    let d = tunnel(cells, 2.0, 4.0, height, 0.5 * AR + side, true);
    let mut s = Solver::new(&g.device, &g.queue, d, SimParams { u: 0.08, re: 1e5, friction: true, ..Default::default() });
    s.set_parts(&[shapes::wing("0012", AR, 0.5 * d.dx)]);
    let r: Vec<(f32, f32, f32, f32, f32)> = angles
        .iter()
        .map(|v| {
            let [cl, cd, pressure, rub] = wing_loads(&mut s, *v, 10.0);
            (v.to_radians(), cl, cd, pressure, rub)
        })
        .collect();
    let fit = r.iter().map(|c| c.0 * c.1).sum::<f32>() / r.iter().map(|c| c.0 * c.0).sum::<f32>();
    let rms = mean(r.iter().map(|c| (c.1 - fit * c.0).powi(2))).sqrt();
    // Classical upwash of a closed tunnel, delta S CL / C with delta ~ 0.13.
    let width = 2.0 * (0.5 * AR + side);
    let k = 0.13 * AR / (height * width) * a;
    let walls = 100.0 * k / (1.0 - k);
    let note = format!("NACA 0012, Re 1e5, chord {cells} cells, cs 0.12, section {height} x {width} c (walls should add {walls:.0} %), scatter {rms:.3}");
    row("wing AR 6, CL slope per rad (lifting line)", a, fit, &note);
    let excess = r.iter().map(|c| c.2 - induced * c.1 * c.1 / (PI * AR));
    let e = mean(excess.clone());
    let scatter = mean(excess.map(|v| (v - e).powi(2))).sqrt();
    let other = second(e - mean(r.iter().map(|c| c.2 - c.3)), mean(r.iter().map(|c| c.4)));
    println!("    CD minus induced drag: mean {e:.4}, scatter {scatter:.4}; the second way {other}; expected {:.3}..{:.3}", PROFILE_CD[0], PROFILE_CD[1]);
}

/// The same wing at five heights within one cell, held still and wandering over a cell: only
/// the mean over positions is worth comparing.
fn wander(g: &Gpu) {
    let cells = 44.0;
    let d = tunnel(cells, 2.0, 4.0, 4.0, 0.5 * AR + 1.0, true);
    for (wander, heights, time, tail) in [(0.0, vec![0.0f32, 0.2, 0.4, 0.6, 0.8], 8.0f32, 0.25f32), (8.0, vec![0.0, 0.5], 14.0, 8.0 / 14.0)] {
        let mut s = Solver::new(&g.device, &g.queue, d, SimParams { u: 0.08, re: 1e5, wander, ..Default::default() });
        s.set_parts(&[shapes::wing("0012", AR, 0.5 * d.dx)]);
        let r: Vec<Vec3> = heights
            .iter()
            .map(|h| {
                s.set_transforms(&[wing_at(4.0, h * d.dx)], &[true], true);
                s.reset();
                average(&mut s, time, tail).0 / AR
            })
            .collect();
        let own: Vec<f32> = r.iter().map(|f| f.x - lifting_line().1 * f.y * f.y / (PI * AR)).collect();
        let list: Vec<String> = own.iter().zip(&r).map(|(c, f)| format!("{c:.4} (CL {:.3})", f.y)).collect();
        println!("    CD minus induced drag, 4 deg, {cells} cells, wander {wander}: mean {:.4}; at heights {heights:?} cells: {}", mean(own.iter().copied()), list.join(" "));
    }
}

/// Beyond the linear range. A real 0012 wing at Re 1e5 stalls near 11 deg at CL 0.8-0.9;
/// with turbulent layers (Re above 1e6) near 16 deg at CL 1.2-1.3 (from memory).
fn stall(g: &Gpu) {
    let d = tunnel(32.0, 2.0, 4.0, 5.0, 4.5, true);
    let mut s = Solver::new(&g.device, &g.queue, d, SimParams { u: 0.08, re: 1e5, friction: true, ..Default::default() });
    s.set_parts(&[shapes::wing("0012", AR, 0.5 * d.dx)]);
    println!("NACA 0012 wing, chord 32 cells, cs 0.12: stall expected at 11..16 deg, CL 0.8..1.3");
    for a in [10.0, 13.0, 16.0, 19.0, 23.0] {
        wing_loads(&mut s, a, 12.0);
    }
}

fn camber(g: &Gpu) {
    let d = tunnel(32.0, 2.0, 4.0, 5.0, 4.5, true);
    let mut s = Solver::new(&g.device, &g.queue, d, SimParams { u: 0.08, re: 1e5, friction: true, ..Default::default() });
    s.set_parts(&[shapes::wing("2412", AR, 0.5 * d.dx)]);
    let cl = [-4.0f32, -2.0, 0.0, 2.0, 4.0].map(|a| (a, wing_loads(&mut s, a, 10.0)[0]));
    // Least squares; the angles are centred on zero.
    let mid = mean(cl.iter().map(|c| c.1));
    let k = cl.iter().map(|c| c.0 * c.1).sum::<f32>() / cl.iter().map(|c| c.0 * c.0).sum::<f32>();
    row("wing NACA 2412, zero-lift angle, deg", -2.07, -mid / k, "chord 32 cells, cs 0.12, line through -4..4 deg");
}

fn mirror(g: &Gpu) {
    let p = SimParams { u: 0.08, re: 1000.0, cs: 0.12, wall_model: true, ..Default::default() };
    let r = [true, false].map(|sym| {
        let d = tunnel(20.0, 2.0, 4.0, 4.0, if sym { 4.4 } else { 8.8 }, sym);
        let mut s = Solver::new(&g.device, &g.queue, d, p);
        s.set_moment_ref(vec3(0.1, 0.2, 0.3));
        s.set_parts(&[shapes::wing("2412", AR, 0.5 * d.dx)]);
        s.set_transforms(&[Mat4::from_rotation_z(-6f32.to_radians())], &[true], true);
        average(&mut s, 12.0, 0.3)
    });
    let ((hf, hm), (ff, fm)) = (r[0], r[1]);
    let note = "expected = full domain, chord 20 cells, Re 1000, cs 0.12";
    row("half domain: lift", ff.y, hf.y, note);
    row("half domain: drag", ff.x, hf.x, note);
    row("half domain: pitching moment", fm.z, hm.z, note);
    row("half domain: rolling moment about offset ref", fm.x, hm.x, note);
}

struct Rough {
    name: &'static str,
    body: Arc<Sdf>,
    pose: Mat4,
    u: f32,
    wall_model: bool,
    ground: bool,
}

/// Long runs far above what the grid resolves, so that the viscosity floor is what gets
/// tested. The mean side force must stay near zero where the body is symmetric in z: a
/// spurious wall mode once showed up only there.
fn endure(g: &Gpu, steps: u32, cases: Vec<Rough>) {
    for c in cases {
        let mut d = tunnel(32.0, 1.5, 3.5, 4.0, 4.0, false);
        if c.ground {
            d.ground = true;
            d.origin.y = 0.5 * d.dx;
        }
        let mut s = Solver::new(&g.device, &g.queue, d, SimParams { u: c.u, re: 1e7, cs: 0.12, wall_model: c.wall_model, ..Default::default() });
        s.set_parts(&[c.body]);
        s.set_transforms(&[c.pose], &[true], true);
        let (mut limited, mut bad, mut top, mut sum) = (0u64, 0, 0f32, Vec3::ZERO);
        let n = steps / 100;
        for k in 0..n {
            let l = s.run(100);
            limited += l.limited as u64;
            bad += l.unstable as u32;
            top = top.max(l.parts[0].force.length());
            if k >= n / 2 {
                sum += l.parts[0].force / (n - n / 2) as f32;
            }
        }
        let speed = s.read_macro().iter().map(|v| Vec3::new(v[0], v[1], v[2]).length()).fold(0.0, f32::max);
        println!(
            "{steps} steps, {:<34} {} resets {bad}, limited {limited}, max |u|/U {speed:.2}, max |F| {top:.2}, mean F ({:.3} {:.3} {:.3}), Re_eff {:.0}",
            c.name,
            if bad == 0 { "finite  " } else { "UNSTABLE" },
            sum.x, sum.y, sum.z,
            s.effective_re()
        );
    }
}

fn wing_at(deg: f32, y: f32) -> Mat4 {
    Mat4::from_translation(vec3(0.0, y, 0.0)) * Mat4::from_rotation_z(-deg.to_radians())
}

fn robust(g: &Gpu) {
    let cube = Mat4::from_euler(glam::EulerRot::XYZ, 0.3, 0.5, 0.2);
    let r = |name, body, pose| Rough { name, body, pose, u: 0.08, wall_model: true, ground: false };
    let wing = shapes::wing("2412", 2.0, 0.015);
    endure(g, 20000, vec![r("cube", shapes::cuboid(Vec3::ONE, 0.02), cube), r("sphere", shapes::sphere(1.0, 0.02), Mat4::IDENTITY), r("wing at 40 deg", wing, wing_at(40.0, 0.0))]);
}

fn robust2(g: &Gpu) {
    let r = |name, body, pose, u, wall_model, ground| Rough { name, body, pose, u, wall_model, ground };
    let cube = shapes::cuboid(Vec3::ONE, 0.02);
    let plate = shapes::cuboid(vec3(1.0, 0.02, 2.0), 0.01);
    let wing = shapes::wing("2412", 2.0, 0.015);
    let above = |y| Mat4::from_translation(vec3(0.0, y, 0.0));
    endure(
        g,
        8000,
        vec![
            r("cube 2 cells above the belt", cube.clone(), above(0.5 + 2.0 / 32.0), 0.08, true, true),
            r("wing at 8 deg near the belt, u 0.12", wing.clone(), wing_at(8.0, 0.25), 0.12, true, true),
            r("wing at 40 deg, u 0.12", wing.clone(), wing_at(40.0, 0.0), 0.12, true, false),
            r("wing at 8 deg, no wall model", wing, wing_at(8.0, 0.0), 0.08, false, false),
            r("cube, no wall model, u 0.12", cube, Mat4::from_rotation_y(0.5), 0.12, false, false),
            r("box with 45 deg walls, u 0.12", shapes::cuboid(vec3(1.0, 0.4, 1.0), 0.02), wing_at(45.0, 0.013), 0.12, true, false),
            r("thin plate at 15 deg, u 0.12", plate, wing_at(15.0, 0.0), 0.12, true, false),
        ],
    );
}

/// Speed with a sphere at three sizes, and what moving a wing costs per batch.
fn mlups(g: &Gpu) {
    for n in [[192u32, 128, 128], [256, 192, 128], [320, 192, 200]] {
        let c = n[1] as f32 / 5.0;
        let d = tunnel(c, 1.6, n[0] as f32 / c - 1.6, 5.0, n[2] as f32 / c, false);
        let mut s = Solver::new(&g.device, &g.queue, d, SimParams::default());
        s.set_parts(&[shapes::sphere(1.0, 0.02)]);
        // Let the wake develop first: uniform data compresses in GPU memory and flatters.
        for _ in 0..20 {
            s.run(50);
        }
        let mut ms: Vec<f32> = (0..7).filter_map(|_| s.run(50).gpu_ms).collect();
        ms.sort_by(f32::total_cmp);
        let Some(mid) = ms.get(ms.len() / 2) else { return println!("no timestamp queries on this GPU") };
        let one: f32 = (0..5).filter_map(|_| s.run(1).gpu_ms).fold(f32::MAX, f32::min);
        println!(
            "{:>5.1} M cells: {:.0} MLUPS; one step with all outputs {one:.2} ms; {:.0} MB",
            d.cells() as f32 / 1e6,
            d.cells() as f32 * 50.0 / mid / 1e3,
            Solver::memory_bytes(&d, Solver::compact(g.device.features())) as f32 / 1e6
        );
    }
    let d = tunnel(36.0, 2.0, 4.0, 5.0, 4.5, true);
    let mut s = Solver::new(&g.device, &g.queue, d, SimParams::default());
    s.set_parts(&[shapes::wing("2412", AR, 0.5 * d.dx)]);
    s.run(600);
    let mut time = |step: f32, n: u32| {
        let v = (0..9).filter_map(|k| {
            s.set_transforms(&[wing_at(4.0 + step * k as f32, 0.0)], &[true], false);
            s.run(n).gpu_ms
        });
        v.fold(f32::MAX, f32::min)
    };
    let (long, still, moving) = (time(0.0, 50), time(0.0, 1), time(0.02, 1));
    println!("{:>5.1} M cells with a wing: {:.0} MLUPS; one step {still:.2} ms, {moving:.2} ms while it moves", d.cells() as f32 / 1e6, d.cells() as f32 * 50.0 / long / 1e3);
}
