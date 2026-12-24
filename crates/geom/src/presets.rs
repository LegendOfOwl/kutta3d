//! Ready-made scenes.

use crate::profile::{self, Node, Profile};
use crate::scene::{Key, Object, Pose, Scene, Shape};
use crate::wing::{Control, WingParams};
use glam::{Vec3, vec3};

pub const NAMES: [&str; 10] =
    ["wing", "delta", "winglet", "airliner", "car", "sphere", "cylinder", "propeller", "neko", "flap_demo"];

pub fn get(name: &str) -> Option<Scene> {
    let (objects, loop_len, ground) = match name {
        "wing" => (vec![wing("wing", WingParams::default(), Vec3::ZERO)], 0.0, false),
        "delta" => (vec![delta()], 0.0, false),
        "winglet" => (
            vec![wing(
                "wing",
                WingParams {
                    span: 6.4,
                    taper: 0.45,
                    sweep_deg: 22.0,
                    dihedral_deg: 4.0,
                    twist_deg: -2.0,
                    winglet: 0.45,
                    controls: vec![],
                    ..Default::default()
                },
                Vec3::ZERO,
            )],
            0.0,
            false,
        ),
        "airliner" => (airliner(), 0.0, false),
        "car" => (car(), 0.0, true),
        "sphere" => (vec![Object::new("sphere", Shape::Ellipsoid { size: Vec3::ONE })], 0.0, false),
        "cylinder" => (vec![Object::new("cylinder", Shape::Cylinder { d: 0.5, len: 3.0 })], 0.0, false),
        "propeller" => {
            let mut o = Object::new(
                "propeller",
                Shape::Propeller { diameter: 2.0, blades: 3, chord: 0.22, pitch_deg: 22.0, hub: 0.32 },
            );
            // The solver allows a tip speed of about 1.35 times the wind. At that pace no blade
            // angle gives thrust (measured from 22 to 60 degrees): the wind turns the rotor.
            o.spin = 0.5;
            (vec![o], 2.0, false)
        }
        "neko" => (vec![neko()], 0.0, false),
        "flap_demo" => (vec![flap_demo()], 6.0, false),
        _ => return None,
    };
    Some(Scene { name: name.into(), objects, loop_len, ground, ..Default::default() })
}

fn wing(name: &str, p: WingParams, pos: Vec3) -> Object {
    let n = p.controls.len();
    let mut o = Object::new(name, Shape::Wing(p));
    o.base = Pose::at(pos);
    o.ctl = vec![0.0; n];
    o
}

fn naca(code: &str) -> Profile {
    Profile::Naca(code.into())
}

fn delta() -> Object {
    wing(
        "delta",
        WingParams {
            root: naca("0008"),
            span: 1.7,
            chord: 1.5,
            taper: 0.08,
            sweep_deg: 55.0,
            controls: vec![Control::new("elevon", 0.78, 0.1, 0.85, false)],
            ..Default::default()
        },
        Vec3::ZERO,
    )
}

fn airliner() -> Vec<Object> {
    let white = [0.86, 0.88, 0.92];
    let body = |name: &str, length, diameter, nose, tail, pos| {
        let mut o = Object::new(name, Shape::Fuselage { length, diameter, nose, tail });
        o.base = Pose::at(pos);
        o.color = white;
        o
    };
    let main = wing(
        "wing",
        WingParams {
            tip: Some(naca("2410")),
            span: 5.4,
            chord: 1.0,
            taper: 0.3,
            sweep_deg: 27.0,
            twist_deg: -3.0,
            dihedral_deg: 6.0,
            winglet: 0.22,
            controls: vec![Control::new("flap", 0.72, 0.12, 0.55, false), Control::new("aileron", 0.75, 0.62, 0.93, true)],
            ..Default::default()
        },
        vec3(0.0, -0.13, 0.0),
    );
    let tailplane = wing(
        "tailplane",
        WingParams {
            root: naca("0010"),
            span: 2.0,
            chord: 0.52,
            taper: 0.38,
            sweep_deg: 32.0,
            dihedral_deg: 5.0,
            controls: vec![Control::new("elevator", 0.7, 0.14, 0.92, false)],
            ..Default::default()
        },
        vec3(2.45, 0.11, 0.0),
    );
    let mut fin = wing(
        "fin",
        WingParams {
            root: naca("0010"),
            span: 0.92,
            chord: 0.8,
            taper: 0.38,
            sweep_deg: 40.0,
            controls: vec![Control::new("rudder", 0.7, 0.14, 0.9, false)],
            both_sides: false,
            ..Default::default()
        },
        vec3(2.15, 0.22, 0.0),
    );
    // Stand the one-sided wing upright.
    fin.base.rot.x = -90.0;
    let mut out = vec![body("fuselage", 5.6, 0.54, 0.16, 0.34, vec3(0.3, 0.0, 0.0)), main, tailplane, fin];
    for (name, z) in [("engine R", 0.92), ("engine L", -0.92)] {
        out.push(body(name, 0.66, 0.27, 0.22, 0.5, vec3(0.3, -0.2, z)));
    }
    out
}

fn car() -> Vec<Object> {
    let outline = [
        (-0.500, 0.085),
        (-0.497, 0.150),
        (-0.455, 0.195),
        (-0.340, 0.225),
        (-0.205, 0.245),
        (-0.060, 0.345),
        (0.060, 0.365),
        (0.180, 0.345),
        (0.340, 0.265),
        (0.475, 0.245),
        (0.500, 0.200),
        (0.495, 0.100),
        (0.455, 0.060),
        (0.200, 0.052),
        (-0.200, 0.052),
        (-0.455, 0.058),
    ];
    let mut nodes: Vec<Node> = outline.iter().map(|p| Node::corner(p.0, p.1)).collect();
    profile::auto_smooth(&mut nodes, 100.0);
    let mut body =
        Object::new("body", Shape::Prism { profile: Profile::Custom(nodes), chord: 1.0, width: 0.44, round: 0.4 });
    body.color = [0.75, 0.12, 0.10];
    let mut out = vec![body];
    for (name, x, z) in
        [("wheel FR", -0.31, 0.19), ("wheel FL", -0.31, -0.19), ("wheel RR", 0.31, 0.19), ("wheel RL", 0.31, -0.19)]
    {
        let mut w = Object::new(name, Shape::Cylinder { d: 0.17, len: 0.085 });
        w.base = Pose::at(vec3(x, 0.07, z));
        w.color = [0.08, 0.08, 0.09];
        out.push(w);
    }
    out
}

/// The cat of the 2D original (cmd/kutta/neko.go), nose upstream.
fn neko() -> Object {
    #[rustfmt::skip]
    let pts: [(f32, f32); 25] = [
        (118., 100.), (124., 110.), (130., 114.), (133., 126.), (138., 116.), (142., 128.), (147., 116.),
        (160., 124.), (200., 126.), (224., 122.), (232., 120.), (240., 132.), (236., 108.), (231., 100.),
        (228., 98.), (226., 72.), (219., 72.), (217., 96.), (200., 92.), (152., 92.), (150., 72.), (143., 72.),
        (141., 95.), (132., 94.), (126., 92.),
    ];
    let nodes = pts.iter().map(|p| Node::corner((p.0 - 179.0) / 122.0, (p.1 - 100.0) / 122.0)).collect();
    let mut o = Object::new("neko", Shape::Prism { profile: Profile::Custom(nodes), chord: 1.0, width: 0.3, round: 0.45 });
    o.color = [0.95, 0.62, 0.25];
    o
}

fn flap_demo() -> Object {
    let mut o = wing(
        "wing",
        WingParams {
            span: 3.0,
            taper: 1.0,
            sweep_deg: 0.0,
            controls: vec![Control::new("flap", 0.7, 0.0, 0.85, false)],
            ..Default::default()
        },
        Vec3::ZERO,
    );
    for (t, deg) in [(0.0, 0.0), (1.0, 0.0), (2.5, 35.0), (4.0, 35.0), (5.5, 0.0)] {
        o.set_key(Key { t, pose: o.base, ctl: vec![deg], smooth: true });
    }
    o
}
