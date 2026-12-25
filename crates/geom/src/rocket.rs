//! A finned rocket as the scene describes it. Its outline is that of `k3d_aero::rocket::Rocket`, so what
//! is drawn is what is calculated.

use crate::mesh::{self, TriMesh};
use glam::{Mat4, Vec2, Vec3, vec3};
use k3d_aero::rocket::{Fins, Nose, Problem, Rocket, Tail};
use serde::{Deserialize, Serialize};
use std::f32::consts::{PI, TAU};

/// Grains of a painted surface, metres ("paint in aircraft-mass production" in the table of Barrowman's thesis).
pub const ROUGHNESS: f64 = 2e-5;

/// Lengths are in scene units like those of a wing; the size of the real thing follows from the scale of
/// the scene. The body lies along x with its nose towards -x, into the wind; the origin is the middle of its axis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RocketParams {
    pub nose: Nose,
    pub nose_length: f32,
    pub diameter: f32,
    /// From the tip of the nose to the base.
    pub length: f32,
    /// A cone that narrows the body to its end; 0: none.
    pub tail_length: f32,
    pub tail_diameter: f32,
    /// Three to six; 0: none.
    pub fins: u32,
    pub root: f32,
    pub tip: f32,
    /// From the body to the tip of one fin.
    pub span: f32,
    /// Of the front edge.
    pub sweep_deg: f32,
    pub thickness: f32,
    /// From the back of the fins at the body to the base.
    pub gap: f32,
    /// Turns the fins about the axis. 0: one stands upright.
    pub roll_deg: f32,
    /// Kilograms, with the motor as it is after the burn.
    pub mass: f32,
    /// Centre of gravity, from the tip of the nose.
    pub cg: f32,
}

/// For the message about a file.
pub(crate) fn explain(p: Problem) -> &'static str {
    match p {
        Problem::Size => "a dimension is not a positive number",
        Problem::TooShort => "nose and tail cone are longer than the rocket",
        Problem::FinPlace => "the fins do not sit on the body",
        Problem::FinCount => "it needs three to six fins",
        Problem::TooFast(_) => "too fast",
        Problem::NoSpeed => "no speed",
    }
}

impl Default for RocketParams {
    /// 1 m long to the unit: a rocket of the middle size with a tube of 66 mm.
    fn default() -> Self {
        RocketParams {
            nose: Nose::Ogive,
            nose_length: 0.22,
            diameter: 0.066,
            length: 0.9,
            tail_length: 0.0,
            tail_diameter: 0.05,
            fins: 4,
            root: 0.12,
            tip: 0.06,
            span: 0.07,
            sweep_deg: 35.0,
            thickness: 0.003,
            gap: 0.005,
            roll_deg: 0.0,
            mass: 0.9,
            cg: 0.58,
        }
    }
}

impl RocketParams {
    /// For the analysis, with the metres of a scene unit. The dimensions as they are, possible or not.
    pub fn rocket(&self, metres: f64) -> Rocket {
        let m = |v: f32| f64::from(v) * metres;
        Rocket {
            nose: self.nose,
            nose_length: m(self.nose_length),
            diameter: m(self.diameter),
            length: m(self.length),
            tail: (self.tail_length != 0.0).then(|| Tail { length: m(self.tail_length), diameter: m(self.tail_diameter) }),
            fins: (self.fins != 0).then(|| Fins {
                count: self.fins,
                root: m(self.root),
                tip: m(self.tip),
                span: m(self.span),
                sweep: m(self.span * self.sweep_deg.to_radians().tan()),
                thickness: m(self.thickness),
                blunt: true,
                front: m(self.length - self.gap - self.root),
            }),
            roughness: ROUGHNESS,
        }
    }

    /// What is impossible about it, if anything. It is drawn all the same, with the nearest possible dimensions.
    pub fn check(&self) -> Result<(), Problem> {
        self.rocket(1.0).check()
    }

    /// Dimensions that can be drawn, whatever a file says.
    fn sane(&self) -> RocketParams {
        let or = RocketParams::default();
        let fit = |v: f32, low: f32, high: f32, or: f32| if v.is_finite() { v.clamp(low, high) } else { or.clamp(low, high) };
        let length = fit(self.length, 1e-3, 1e4, or.length);
        let diameter = fit(self.diameter, 0.005 * length, 2.0 * length, 0.07 * length);
        let nose_length = fit(self.nose_length, 0.01 * length, 0.95 * length, 0.25 * length);
        let tail_length = fit(self.tail_length, 0.0, length - nose_length, 0.0);
        let root = fit(self.root, 0.01 * length, length - nose_length, 0.1 * length);
        let thickness = fit(self.thickness, 0.002 * diameter, 0.3 * diameter, 0.05 * diameter);
        RocketParams {
            nose: self.nose,
            nose_length,
            diameter,
            length,
            tail_length: if tail_length < 1e-4 * length { 0.0 } else { tail_length },
            tail_diameter: fit(self.tail_diameter, 0.1 * diameter, diameter, 0.8 * diameter),
            fins: if self.fins == 0 { 0 } else { self.fins.clamp(3, 6) },
            root,
            tip: fit(self.tip, 0.05 * root, 5.0 * length, 0.5 * root),
            span: fit(self.span, 0.05 * diameter, 5.0 * length, diameter),
            sweep_deg: fit(self.sweep_deg, -80.0, 80.0, 0.0),
            thickness,
            gap: fit(self.gap, 0.0, length - nose_length - root, 0.0),
            roll_deg: fit(self.roll_deg, -3600.0, 3600.0, 0.0),
            mass: self.mass,
            cg: self.cg,
        }
    }

    /// Only what changes the shape.
    pub(crate) fn drawn(&self) -> RocketParams {
        RocketParams { mass: 0.0, cg: 0.0, ..self.clone() }
    }

    pub fn has_same_shape(&self, other: &RocketParams) -> bool {
        self.drawn() == other.drawn()
    }

    /// As drawn, in the frame of the object.
    pub fn frontal_area(&self) -> f32 {
        0.25 * PI * self.sane().diameter.powi(2)
    }

    pub fn full_length(&self) -> f32 {
        self.sane().length
    }

    pub fn body_diameter(&self) -> f32 {
        self.sane().diameter
    }

    /// A point on the axis at a distance from the tip of the nose, in the frame of the object.
    pub fn on_axis(&self, from_tip: f32) -> Vec3 {
        Vec3::X * (from_tip - 0.5 * self.full_length())
    }

    /// Whether mirroring z leaves the fins as they are.
    pub(crate) fn is_mirrored(&self) -> bool {
        let steps = 2.0 * self.sane().roll_deg * self.fins as f32 / 360.0;
        self.fins == 0 || (steps - steps.round()).abs() < 1e-4
    }

    pub fn mesh(&self) -> TriMesh {
        self.mesh_with(0.0)
    }

    /// For the walls of the flow: fins at least so thick, or they would slip through between the cells.
    pub(crate) fn mesh_with(&self, least_thickness: f32) -> TriMesh {
        let p = self.sane();
        let shape = p.rocket(1.0);
        // Stations along the axis; dense at the tip, two where the outline has an edge.
        const NOSE: usize = 48;
        const TAIL: usize = 4;
        let mut at: Vec<(f32, f32)> = (0..=NOSE)
            .map(|i| p.nose_length * (i as f32 / NOSE as f32).powi(2))
            .map(|x| (x, shape.radius(f64::from(x)) as f32))
            .collect();
        at[0].1 = 0.0;
        let r = 0.5 * p.diameter;
        at[NOSE].1 = r;
        let end = p.length - p.tail_length;
        at.extend((1..=8).map(|i| (p.nose_length + (end - p.nose_length) * i as f32 / 8.0, r)));
        if p.tail_length > 0.0 {
            at.extend((1..=TAIL).map(|i| i as f32 / TAIL as f32).map(|t| (end + p.tail_length * t, r + (0.5 * p.tail_diameter - r) * t)));
        }
        at.push((p.length, 0.0));
        let n = at.len() - 1;
        let mut m = mesh::revolve(n, 72, Vec2::ONE, |t| {
            let (x, r) = at[((t * n as f32).round() as usize).min(n)];
            (x - 0.5 * p.length, r)
        });
        if p.fins > 0 {
            let fin = p.fin(p.thickness.max(least_thickness.min(0.5 * p.diameter)));
            for i in 0..p.fins {
                m.append(&fin.clone().transformed(Mat4::from_rotation_x(p.roll_deg.to_radians() + TAU * i as f32 / p.fins as f32)));
            }
        }
        m
    }

    /// One upright fin: a plate with a round front and a square back, closed, with its root inside the body.
    fn fin(&self, thickness: f32) -> TriMesh {
        let r = 0.5 * self.diameter;
        let narrow = if self.tail_length > 0.0 { 0.5 * self.tail_diameter } else { r };
        let front = 0.5 * self.length - self.gap - self.root;
        let sweep = self.span * self.sweep_deg.to_radians().tan();
        // Height over the axis, front, chord. Below the skin the root goes straight inwards.
        let stations = [(0.5 * narrow, front, self.root), (r, front, self.root), (r + self.span, front + sweep, self.tip)];
        const ROUND: usize = 10;
        let half = 0.5 * thickness;
        let outline = |front: f32, chord: f32| -> Vec<Vec2> {
            let nose = half.min(0.4 * chord);
            // From the lower side round the front to the upper one is clockwise, so go the other way.
            let mut o: Vec<Vec2> = (0..=ROUND)
                .map(|i| PI * (0.5 + i as f32 / ROUND as f32))
                .map(|a| Vec2::new(front + nose + nose * a.cos(), half * a.sin()))
                .collect();
            o.extend([Vec2::new(front + chord, -half), Vec2::new(front + chord, half)]);
            o
        };
        let sections = stations.map(|(z, front, chord)| (z, outline(front, chord)));
        let rings: Vec<Vec<Vec3>> = sections.iter().map(|(z, o)| o.iter().map(|q| q.extend(*z)).collect()).collect();
        // The loft grows along z; stand it up.
        mesh::loft(&rings, [&sections[0].1, &sections[2].1]).transformed(Mat4::from_cols(
            vec3(1.0, 0.0, 0.0).extend(0.0),
            vec3(0.0, 0.0, -1.0).extend(0.0),
            vec3(0.0, 1.0, 0.0).extend(0.0),
            glam::Vec4::W,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        presets,
        scene::{DomainParams, Scene, Shape},
        sdf,
    };

    /// Numbers between two limits, the same in every run.
    struct Dice(u64);

    impl Dice {
        fn roll(&mut self, low: f32, high: f32) -> f32 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            low + (high - low) * ((self.0 >> 40) as f32 / (1u64 << 24) as f32)
        }
    }

    fn any(d: &mut Dice) -> RocketParams {
        let length = d.roll(0.3, 6.0);
        let diameter = length / d.roll(5.0, 30.0);
        let nose_length = d.roll(1.0, 4.0) * diameter;
        let tail = d.roll(0.0, 1.0) > 0.5;
        let root = d.roll(0.6, 2.5) * diameter;
        RocketParams {
            nose: [Nose::Cone, Nose::Ogive, Nose::Ellipse][d.roll(0.0, 2.99) as usize],
            nose_length,
            diameter,
            length,
            tail_length: if tail { d.roll(0.3, 0.9) * diameter } else { 0.0 },
            tail_diameter: d.roll(0.5, 0.98) * diameter,
            fins: d.roll(3.0, 6.99) as u32,
            root,
            tip: d.roll(0.1, 1.2) * root,
            span: d.roll(0.4, 2.0) * diameter,
            sweep_deg: d.roll(-20.0, 65.0),
            thickness: d.roll(0.01, 0.12) * diameter,
            gap: d.roll(0.0, 0.1) * (length - nose_length - root).max(0.0),
            roll_deg: d.roll(-90.0, 90.0),
            ..Default::default()
        }
    }

    #[test]
    fn every_rocket_is_closed_and_has_its_size() {
        let mut d = Dice(7);
        for i in 0..300 {
            let p = any(&mut d);
            if i % 3 > 0 {
                assert!(p.check().is_ok() || p.length < p.nose_length + p.root, "{p:?}");
            }
            for m in [p.mesh(), p.mesh_with(0.2 * p.diameter)] {
                assert!(m.open_edge_fraction() == 0.0 && m.volume() > 0.0 && m.pos.iter().all(|q| q.is_finite()), "{p:?}");
            }
            let (lo, hi) = p.mesh().bounds();
            let s = p.sane();
            assert!((lo.x + 0.5 * s.length).abs() < 1e-3 * s.length && hi.x >= 0.5 * s.length - 1e-4);
            let reach = p.mesh().pos.iter().map(|q| q.y.hypot(q.z)).fold(0.0, f32::max);
            assert!((reach - (0.5 * s.diameter + s.span)).abs() < 0.02 * s.diameter + 0.01 * s.span, "{reach} {s:?}");
        }
    }

    #[test]
    fn the_drawn_body_is_the_calculated_one() {
        for nose in [Nose::Cone, Nose::Ogive, Nose::Ellipse] {
            let p = RocketParams { nose, fins: 0, tail_length: 0.05, ..Default::default() };
            let (m, r) = (p.mesh(), p.rocket(1.0));
            for q in &m.pos {
                let x = f64::from(q.x) + 0.45;
                let radius = f64::from(q.y.hypot(q.z));
                assert!(radius < 1e-6 || (radius - r.radius(x)).abs() < 2e-6, "{nose:?} {x} {radius} {}", r.radius(x));
            }
            assert!((p.frontal_area() as f64 - r.area()).abs() < 1e-7);
        }
    }

    #[test]
    fn what_cannot_be_is_told_and_still_drawn() {
        let ok = RocketParams::default();
        assert_eq!(ok.check(), Ok(()));
        for (p, problem) in [
            (RocketParams { nose_length: 0.95, ..ok.clone() }, Problem::TooShort),
            (RocketParams { tail_length: 0.7, ..ok.clone() }, Problem::TooShort),
            (RocketParams { root: 0.8, ..ok.clone() }, Problem::FinPlace),
            (RocketParams { gap: -0.1, ..ok.clone() }, Problem::FinPlace),
            (RocketParams { fins: 9, ..ok.clone() }, Problem::FinCount),
            (RocketParams { diameter: f32::NAN, ..ok.clone() }, Problem::Size),
            (RocketParams { length: -1.0, ..ok.clone() }, Problem::Size),
            (RocketParams { span: f32::INFINITY, ..ok.clone() }, Problem::Size),
        ] {
            assert_eq!(p.check(), Err(problem), "{p:?}");
            let m = p.mesh();
            assert!(m.open_edge_fraction() == 0.0 && m.pos.iter().all(|q| q.is_finite()));
        }
    }

    #[test]
    fn thin_fins_do_not_vanish_between_the_samples() {
        let p = RocketParams::default();
        // Cells of a sixth of a diameter are much thicker than a fin.
        let vox = p.diameter / 6.0;
        let s = sdf::bake(&p.mesh_with(1.5 * vox), 0.5 * vox, None);
        let at = |q: Vec3| {
            let c = ((q - s.origin) / s.vox).round().as_uvec3();
            s.data[(c.x + s.dims[0] * (c.y + s.dims[1] * c.z)) as usize]
        };
        // The middle of the upper fin is solid, the air beside it is not.
        let middle = vec3(0.45 - 0.05, 0.5 * p.diameter + 0.5 * p.span, 0.0);
        assert!(at(middle) < 0.0 && at(middle + Vec3::Z * 1.5 * vox) > 0.0);
        assert!(at(Vec3::ZERO) < 0.0);
    }

    #[test]
    fn the_scene_knows_its_rocket() {
        let scene = presets::get("rocket").unwrap();
        let r = scene.reference();
        // Fins do not count for the area, and the length is the measure.
        assert!((r.area - 0.25 * PI * 0.066 * 0.066).abs() < 1e-7 && (r.chord - 0.9).abs() < 1e-6 && !r.is_wing);
        assert!(scene.is_led_by_rocket() && scene.pivot() == Vec3::ZERO && scene.is_symmetric(0.0) && !scene.is_symmetric(1.0));
        // Three fins reach further down than up; the pivot stays on the axis.
        let mut three = scene.clone();
        let Shape::Rocket(p) = &mut three.objects[0].shape else { panic!() };
        (p.fins, p.roll_deg) = (3, 20.0);
        assert!(three.pivot() == Vec3::ZERO && !three.is_symmetric(0.0));
        // At least ten cells across the body on the 5 million grid of half a tunnel.
        let d = scene.auto_domain(&DomainParams { alpha: (0.0, 10.0), budget_cells: 5_000_000, symmetric: true, ..Default::default() });
        assert!(0.066 / d.dx > 10.0 && (d.ref_len - 0.9).abs() < 1e-6, "{}", 0.066 / d.dx);
        // Weight and centre of gravity change no mesh.
        let mut heavy = scene.clone();
        let Shape::Rocket(p) = &mut heavy.objects[0].shape else { panic!() };
        (p.mass, p.cg) = (3.0, 0.5);
        assert_eq!(heavy.objects[0].geometry_key(), scene.objects[0].geometry_key());
        // Beside a wing it is a body like others.
        let mut both = presets::get("wing").unwrap();
        both.objects.extend(scene.objects.clone());
        assert!(!both.is_led_by_rocket() && both.reference().is_wing && both.lead_length().is_none());
    }

    #[test]
    fn files_keep_it_and_refuse_an_impossible_one() {
        let scene = presets::get("rocket").unwrap();
        assert_eq!(Scene::from_json(&scene.to_json()).unwrap(), scene);
        // Fields may be missing.
        let few = r#"{"objects": [{"name": "r", "shape": {"Rocket": {"fins": 3, "nose": "Cone"}}}]}"#;
        let Shape::Rocket(p) = &Scene::from_json(few).unwrap().objects[0].shape else { panic!() };
        assert_eq!(*p, RocketParams { fins: 3, nose: Nose::Cone, ..Default::default() });
        let bad = r#"{"objects": [{"shape": {"Rocket": {"nose_length": 5.0}}}]}"#;
        assert!(Scene::from_json(bad).unwrap_err().contains("longer than the rocket"));
    }

    #[test]
    fn mirror_symmetry() {
        let with = |fins, roll_deg| RocketParams { fins, roll_deg, ..Default::default() }.is_mirrored();
        assert!(with(3, 0.0) && with(4, 0.0) && with(5, 0.0) && with(6, 0.0) && with(4, 45.0) && with(3, 60.0) && with(6, 30.0) && with(3, 180.0));
        assert!(!with(4, 22.5) && !with(3, 45.0) && !with(4, 1.0));
    }
}
