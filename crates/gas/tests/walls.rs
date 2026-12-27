//! A body thinner than a cell still turns the flow away. Need a graphics card.

mod flow;
#[path = "../examples/body/shape.rs"]
#[allow(dead_code)]
mod shape;

use flow::Flow;
use glam::{Mat4, vec3};
use k3d_aero::supersonic as exact;
use k3d_gas::les::{Axis, Body, Mesh, Scheme, Space, Wind, calm};
use k3d_geom::mesh::cuboid;

/// A plate of one unit along x, endless along z, turned nose up around its middle.
fn plate(thick: f64, alpha: f64, up: f64) -> impl Fn([f64; 3]) -> f64 + Sync {
    let (s, c) = alpha.to_radians().sin_cos();
    move |x| {
        let (a, b) = (x[0] - 0.5, x[1] - up);
        let (u, v) = ((a * c - b * s).abs() - 0.5, (a * s + b * c).abs() - 0.5 * thick);
        u.max(0.0).hypot(v.max(0.0)) + u.max(v).min(0.0)
    }
}

/// The same of triangles.
fn sheet(thick: f64, alpha: f64, up: f64) -> Mesh {
    let place = Mat4::from_translation(vec3(0.5, up as f32, 0.0)) * Mat4::from_rotation_z(-alpha.to_radians() as f32);
    shape::body(&cuboid(vec3(1.0, thick as f32, 4.0)).transformed(place), usize::MAX)
}

/// Pressures on both sides of the middle of plates, thinner and thicker than a cell, wherever they lie between the centres.
#[test]
#[ignore = "needs a graphics card"]
fn thin_plates_hold() {
    let (mach, dx) = (2.0, 1.0 / 40.0);
    for alpha in [0.0, 5.0] {
        let under = if alpha > 0.0 { exact::pressure_coefficient(exact::wedge(mach, alpha).unwrap().pressure, mach) } else { 0.0 };
        let above = exact::pressure_coefficient(exact::stagnation(mach) / exact::stagnation(exact::expanded(mach, alpha)), mach);
        println!("{alpha} deg, exact Cp under {under:+.4}, above {above:+.4}");
        for thick in [0.5, 1.0, 1.5, 3.0, 6.0] {
            for up in [0.0, 0.25, 0.5, 0.75] {
                let (far, triangles) = (plate(thick * dx, alpha, up * dx), sheet(thick * dx, alpha, up * dx));
                for (name, body) in [("distance", &far as &dyn Body), ("triangles", &triangles)] {
                    let axes = [Axis::even(-0.3, 1.3, 64), Axis::even(-0.7, 0.7, 56), Axis::even(-0.9, 0.9, 72)];
                    let mut f = Flow::new(Space { axes }, Scheme::default(), Wind::along_x(mach), body, &|_| calm([mach, 0.0, 0.0]));
                    let helped = f.run(4.0);
                    let (s, c) = alpha.to_radians().sin_cos();
                    let cp = |side: f64| {
                        let all: Vec<f64> = (0..11)
                            .map(|k| (0.05 * f64::from(k) - 0.15, side * (0.5 * thick + 2.0) * dx))
                            .map(|(a, b)| exact::pressure_coefficient(f.at([0.5 + a * c + b * s, up * dx - a * s + b * c, 0.0])[4] * 1.4, mach))
                            .collect();
                        all.iter().sum::<f64>() / 11.0
                    };
                    let (low, high) = (cp(-1.0), cp(1.0));
                    let count = f.les.walls();
                    let [walls, _, rest] = f.budget(10).map(|v| 100.0 * v / (1.8 * mach));
                    println!("  {thick} cells thick, at {up}, {name}: Cp under {low:+.4}, above {high:+.4}, through the walls {walls:+.3}% of the wind on its area, unknown {rest:+.4}%, walls {count:?}, helped {helped:?}");
                    // The steps of a slanted plate leave a part of one at either end open.
                    assert!(walls.abs() < if alpha > 0.0 { 100.0 * dx } else { 0.1 }, "{walls}");
                    assert!(thick > 3.0 || ((low - under).abs() < 0.013 && (high - above).abs() < 0.013), "{low} {high}");
                }
            }
        }
    }
}
