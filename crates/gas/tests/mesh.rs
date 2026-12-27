//! Bodies of triangles against the same bodies as distances, and what the air pushes on them. Need a graphics card.

#[allow(dead_code)]
mod flow;
#[path = "../examples/body/loads.rs"]
#[allow(dead_code)]
mod loads;
#[path = "../examples/body/shape.rs"]
#[allow(dead_code)]
mod shape;

use flow::Flow;
use glam::{Mat4, vec3};
use k3d_aero::supersonic as exact;
use k3d_gas::les::{Axis, Body, Fit, Scheme, Space, Wind, calm};
use k3d_geom::{mesh::cuboid, rocket::RocketParams};
use std::f64::consts::PI;

/// Pressure drag of a cone and pressure on its skin, as a distance and as triangles, against the exact value.
#[test]
#[ignore = "needs a graphics card"]
fn cones_of_triangles() {
    for (mach, angle) in [(2.0, 15.0), (5.0, 15.0)] {
        let e = exact::cone(mach, angle).unwrap();
        let want = exact::pressure_coefficient(e.pressure, mach);
        let (s, c) = angle.to_radians().sin_cos();
        let far = move |x: [f64; 3]| {
            let r = x[1].hypot(x[2]);
            if x[0] * c + r * s < 0.0 { x[0].hypot(r) } else { r * c - x[0] * s }
        };
        let triangles = shape::cone(angle as f32, 2.0);
        let side = (e.shock.to_radians().tan() + 0.12).min(1.0);
        let mut seen = vec![];
        for body in [&far as &dyn Body, &triangles] {
            let across = |shift: f64| Axis::even(-side + shift, side + shift, (200.0 * side).round() as usize);
            let space = Space { axes: [Axis::even(-0.1, 1.2, 130), across(0.0019), across(-0.0031)] };
            let mut f = Flow::new(space, Scheme::default(), Wind::along_x(mach), body, &|_| calm([mach, 0.0, 0.0]));
            f.run(4.0 * 1.3 / (mach - 1.0));
            let until = f.les.time + 0.05;
            f.les.clear_sums();
            while f.les.time < until * (1.0 - 1e-9) {
                f.les.advance(until, 2, &[]);
            }
            let front = PI * (1.2 * angle.to_radians().tan()).powi(2);
            let push = loads::loads(&f.les, mach, front).iter().fold([0.0; 3], |a, p| [0, 1, 2].map(|k| a[k] + p[k]));
            println!("Mach {mach}: drag {:.4} / {want:.4} ({:+.1}%), across {:+.5} {:+.5}, walls {:?}", push[0], 100.0 * (push[0] / want - 1.0), push[1], push[2], f.les.walls());
            assert!((push[0] / want - 1.0).abs() < 0.05 && push[1].abs() < 0.02 * want && push[2].abs() < 0.02 * want);
            seen.push(push[0]);
        }
        assert!((seen[1] / seen[0] - 1.0).abs() < 0.005, "{seen:?}");
    }
}

/// Cells that only one of two bodies fills, walls that only one has, and the largest angle between their normals, in degrees.
fn compare(a: &dyn Body, b: &dyn Body, space: &Space) -> (usize, usize, f64) {
    let (a, b) = (a.find(space), b.find(space));
    let other = a.inside.iter().zip(&b.inside).filter(|(a, b)| a != b).count();
    let (mut lost, mut least) = (0, 1.0f64);
    for i in (0..space.cells()).filter(|i| !a.inside[*i] && !b.inside[*i]) {
        for axis in 0..3 {
            if a.ahead[i][axis] != b.ahead[i][axis] {
                lost += 1;
            } else if a.ahead[i][axis] {
                let (p, q) = ((a.skin)(i, 2 * axis + 1), (b.skin)(i, 2 * axis + 1));
                least = least.min((0..3).map(|k| p.normal[k] * q.normal[k]).sum());
            }
        }
    }
    (other, lost, least.min(1.0).acos().to_degrees())
}

/// A blunt cylinder, and a plate at 5 degrees whose skin runs a hair behind some centres: those cells are body, but the skin that they
/// touch must still give the normal.
#[test]
fn triangles_cut_the_same_cells() {
    let far = |x: [f64; 3]| {
        let (a, b) = (x[1].hypot(x[2]) - 1.0, x[0]);
        if a > 0.0 && b > 0.0 { a.hypot(b) } else { a.max(b) }
    };
    let across = |shift: f64| Axis::even(-1.5 + shift, 1.5 + shift, 90);
    let space = Space { axes: [Axis::even(-1.0, 1.0, 60), across(0.19 / 30.0), across(-0.31 / 30.0)] };
    let (cells, walls, angle) = compare(&far, &shape::cylinder(-3.0, 1.0), &space);
    println!("cylinder: {cells} cells and {walls} walls differ, normals by up to {angle:.2} degrees");
    assert!(cells <= 4 && walls <= 8 && angle < 2.0);

    let thick = 3.0 / 40.0;
    let (s, c) = 5f64.to_radians().sin_cos();
    let far = |x: [f64; 3]| {
        let (a, b) = (x[0] - 0.5, x[1]);
        let (u, v) = ((a * c - b * s).abs() - 0.5, (a * s + b * c).abs() - 0.5 * thick);
        u.max(0.0).hypot(v.max(0.0)) + u.max(v).min(0.0)
    };
    let place = Mat4::from_translation(vec3(0.5, 0.0, 0.0)) * Mat4::from_rotation_z(-5f32.to_radians());
    let sheet = shape::body(&cuboid(vec3(1.0, thick as f32, 4.0)).transformed(place), usize::MAX);
    let space = Space { axes: [Axis::even(-0.3, 1.3, 64), Axis::even(-0.7, 0.7, 56), Axis::even(-0.9, 0.9, 2)] };
    let (cells, walls, angle) = compare(&far, &sheet, &space);
    println!("plate: {cells} cells and {walls} walls differ, normals by up to {angle:.2} degrees");
    assert!(cells == 0 && walls == 0 && angle < 0.1);
}

/// Cells for long bodies with fins: smooth, narrow at the blunt end, its plane between two cells; a budget is kept or refused.
#[test]
fn cells_fit_a_rocket() {
    for (name, body, end) in [("RM-10", shape::rm10(true), 0.8133 * 15.0), ("rocket", shape::rocket(&RocketParams::default()), 0.5 * 0.9 / 0.066)] {
        for mach in [1.6, 2.5] {
            let fit = Fit { across: 1.0, cells: 40.0, mach, wake: 2.5, shift: [0.19, -0.31] };
            let space = fit.space(&body);
            let widths = |a: usize| (0..space.axes[a].cells()).map(|i| space.axes[a].width(i)).collect::<Vec<_>>();
            println!("{name}, Mach {mach}: {:?} = {:.1} M cells", space.n(), space.cells() as f64 / 1e6);
            for a in 0..3 {
                let w = widths(a);
                println!("  axis {a}: from {:.2} to {:.2}, widths over the narrowest {:?}", space.axes[a].0[0], space.axes[a].0[w.len()], w.iter().step_by(w.len() / 16).map(|v| (v * 400.0).round() / 10.0).collect::<Vec<_>>());
                assert!(w.windows(2).all(|p| (p[0] / p[1]).max(p[1] / p[0]) < 1.10));
                assert!(w.iter().all(|v| *v > 0.024));
            }
            let x = &space.axes[0];
            let near = x.0.iter().map(|f| (f - end).abs()).fold(f64::MAX, f64::min);
            assert!(near < 1e-3 && (x.width(x.find(end + 0.5)) - 0.025).abs() < 1e-3, "{near}");
            let (less, space) = Fit { cells: 200.0, ..fit }.within(&body, 5_000_000).unwrap();
            println!("  5 M cells: {:.1} per diameter", less.cells);
            assert!(space.cells() <= 5_000_000 && less.cells > 20.0);
            assert!(fit.within(&body, 200_000).is_err());
        }
    }
}

#[test]
fn friction_of_a_plate() {
    // Of the books, for the plate at rest; and with speed as in the tables of van Driest's transformation, a fifth less at Mach 2.
    assert!((loads::van_driest(1e7, 0.01) - 0.00293).abs() < 2e-5);
    let fall = loads::van_driest(1e7, 2.0) / loads::van_driest(1e7, 0.01);
    assert!((0.76..0.82).contains(&fall), "{fall}");
}
