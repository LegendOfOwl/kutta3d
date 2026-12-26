//! The streamlined bodies of a scene beside its wings, as the fast analysis counts them: fuselages, booms, pods.

use glam::{Mat4, Vec3};
use k3d_aero::body::{Body, Slice};
use k3d_geom::scene::{Object, Scene, Shape, fuselage_line};

/// Bodies turned further away from the direction of flight are blunt, degrees.
const LARGEST_TURN: f32 = 20.0;
/// A nose or tail that is shorter than this, in diameters, loses the flow.
const SHORTEST_NOSE: f32 = 0.25;
const SHORTEST_TAIL: f32 = 1.0;

/// Length along x and the two diameters across it, for shapes that the flow follows to their end.
fn streamlined(shape: &Shape) -> Option<[f32; 3]> {
    let size = match shape {
        Shape::Fuselage { length, diameter, nose, tail } => {
            let slender = length * nose >= SHORTEST_NOSE * diameter && length * tail >= SHORTEST_TAIL * diameter;
            slender.then_some([*length, *diameter, *diameter])?
        }
        Shape::Ellipsoid { size } => size.to_array(),
        _ => return None,
    };
    let (thin, thick) = (size[1].min(size[2]), size[1].max(size[2]));
    let long = size[0] >= Body::SHORTEST as f32 * thick && thin > 0.5 * thick;
    long.then_some(size)
}

/// Whether the drag of this object is counted: wings by the lattice, the others here.
pub(crate) fn is_counted(o: &Object, playhead: f32) -> bool {
    let turned = || (o.pose_at(playhead).0.matrix().transform_vector3(Vec3::X).normalize_or_zero().x).abs() < LARGEST_TURN.to_radians().cos();
    matches!(o.shape, Shape::Wing(_)) || (streamlined(&o.shape).is_some() && !turned())
}

/// Whether a point of the scene lies inside.
fn holds(shape: &Shape, into: Mat4, p: Vec3) -> bool {
    let p = into.transform_point3(p);
    match shape {
        Shape::Fuselage { length, diameter, nose, tail } => fuselage_line(*length, *diameter, *nose, *tail, p.x)
            .is_some_and(|(middle, radius)| (p.y - middle).hypot(p.z) < radius),
        Shape::Ellipsoid { size } => (p / (*size * 0.5)).length() < 1.0,
        _ => false,
    }
}

/// Cuts along a body.
const SLICES: usize = 32;

/// The middle of a cut across a shape at its length `x`, and its area.
fn cut(shape: &Shape, x: f32) -> Option<(Vec3, f32)> {
    match shape {
        Shape::Fuselage { length, diameter, nose, tail } => {
            fuselage_line(*length, *diameter, *nose, *tail, x).map(|(middle, radius)| (Vec3::new(x, middle, 0.0), std::f32::consts::PI * radius * radius))
        }
        Shape::Ellipsoid { size } => {
            let left = (1.0 - (2.0 * x / size.x).powi(2)).max(0.0);
            Some((Vec3::X * x, 0.25 * std::f32::consts::PI * size.y * size.z * left))
        }
        _ => None,
    }
}

/// `scale` is in metres per scene unit. The wings are mirrored in z = 0; `middle` is brought there. Skin that lies inside another body touches no air.
pub(super) fn bodies(scene: &Scene, playhead: f32, scale: f64, middle: f64) -> Vec<Body> {
    let counted = scene.objects.iter().filter(|o| o.visible && !matches!(o.shape, Shape::Wing(_)) && is_counted(o, playhead));
    let all: Vec<(&Object, Mat4)> = counted.map(|o| (o, o.pose_at(playhead).0.matrix())).collect();
    let mut out = vec![];
    for (i, (o, m)) in all.iter().enumerate() {
        let Some([length, height, width]) = streamlined(&o.shape) else { continue };
        let axis = m.transform_vector3(Vec3::X);
        let grown = axis.length();
        let axis = axis.normalize_or_zero();
        let sideways = axis.any_orthonormal_vector();
        let others: Vec<(&Shape, Mat4)> = all.iter().enumerate().filter(|(k, _)| *k != i).map(|(_, (o, m))| (&o.shape, m.inverse())).collect();
        let (mut wetted, mut side) = (0.0, 0.0);
        for piece in o.build_meshes() {
            for t in &piece.mesh.tri {
                let [a, b, c] = piece.mesh.corners(t).map(|p| m.transform_point3(p));
                let middle = (a + b + c) / 3.0;
                if others.iter().any(|(shape, into)| holds(shape, *into, middle)) {
                    continue;
                }
                let area = 0.5 * (b - a).cross(c - a);
                wetted += f64::from(area.length());
                // Of a closed skin half faces to either side.
                side += 0.5 * f64::from(area.dot(sideways).abs());
            }
        }
        let size = f64::from(grown) * scale;
        let slices = (0..=SLICES)
            .map(|i| length * (i as f32 / SLICES as f32 - 0.5))
            .filter_map(|x| cut(&o.shape, x))
            .map(|(p, area)| {
                let p = m.transform_point3(p);
                // What lies inside another body has no air around it.
                let hidden = others.iter().any(|(shape, into)| holds(shape, *into, p));
                let [x, y, z] = p.to_array().map(|v| f64::from(v) * scale);
                Slice { at: [x, y, z - middle], area: if hidden { 0.0 } else { f64::from(area) * size * size } }
            })
            .collect();
        out.push(Body {
            name: o.name.clone(),
            axis: axis.to_array().map(f64::from),
            length: f64::from(length) * size,
            diameter: f64::from((height * width).sqrt()) * size,
            wetted: wetted * scale * scale,
            side: side * scale * scale,
            slices,
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::presets;

    fn alone(shape: Shape) -> Scene {
        let mut scene = presets::get("wing").unwrap();
        scene.objects = vec![Object::new("body", shape)];
        scene
    }

    #[test]
    fn a_long_ellipsoid_has_the_skin_that_the_textbook_gives() {
        let (a, b) = (3.0f64, 0.5f64);
        let found = bodies(&alone(Shape::Ellipsoid { size: Vec3::new(6.0, 1.0, 1.0) }), 0.0, 0.1, 0.0);
        let e = (1.0 - (b / a).powi(2)).sqrt();
        let skin = 2.0 * std::f64::consts::PI * b * b * (1.0 + a / (b * e) * e.asin());
        let body = &found[0];
        assert!((body.wetted / (0.01 * skin) - 1.0).abs() < 0.005, "{body:?}");
        assert!((body.side / (0.01 * std::f64::consts::PI * a * b) - 1.0).abs() < 0.005, "{body:?}");
        assert!((body.length - 0.6).abs() < 1e-6 && (body.diameter - 0.1).abs() < 1e-6);
    }

    #[test]
    fn only_what_the_flow_follows_is_counted() {
        let fuselage = |nose, tail| Shape::Fuselage { length: 4.0, diameter: 0.5, nose, tail };
        for (shape, counted) in [
            (fuselage(0.2, 0.3), true),
            (fuselage(0.02, 0.3), false),
            (fuselage(0.2, 0.05), false),
            (Shape::Ellipsoid { size: Vec3::splat(1.0) }, false),
            (Shape::Ellipsoid { size: Vec3::new(4.0, 1.0, 0.2) }, false),
            (Shape::Box { size: Vec3::new(4.0, 0.5, 0.5) }, false),
            (Shape::Cylinder { d: 0.5, len: 4.0 }, false),
        ] {
            assert_eq!(bodies(&alone(shape.clone()), 0.0, 1.0, 0.0).len(), usize::from(counted), "{shape:?}");
        }
        let mut across = alone(fuselage(0.2, 0.3));
        across.objects[0].base.rot.y = 90.0;
        assert!(bodies(&across, 0.0, 1.0, 0.0).is_empty());
    }

    /// Two halves of one body in one another are one body: what is inside touches no air.
    #[test]
    fn hidden_skin_does_not_count() {
        let mut scene = alone(Shape::Fuselage { length: 4.0, diameter: 0.5, nose: 0.2, tail: 0.3 });
        let whole = bodies(&scene, 0.0, 1.0, 0.0)[0].wetted;
        scene.objects.push(Object::new("inside", Shape::Fuselage { length: 2.0, diameter: 0.3, nose: 0.2, tail: 0.3 }));
        let both = bodies(&scene, 0.0, 1.0, 0.0);
        assert_eq!((both.len(), both[1].wetted), (2, 0.0));
        assert_eq!(both[0].wetted, whole);
        // The boom of the glider begins inside its fuselage.
        let glider = bodies(&presets::get("sailplane").unwrap(), 0.0, 1.0, 0.0);
        let boom = glider.iter().find(|b| b.name == "tail boom").unwrap();
        let mut bare = presets::get("sailplane").unwrap();
        bare.objects.retain(|o| o.name != "fuselage");
        let free = bodies(&bare, 0.0, 1.0, 0.0).remove(0);
        assert!((0.6..0.9).contains(&(boom.wetted / free.wetted)), "{} {}", boom.wetted, free.wetted);
    }
}
