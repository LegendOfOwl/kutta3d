//! Objects of a scene: what the menu adds, and changes that touch more than one field.

use crate::analysis::{rotor, wing::Settings};
use glam::Vec3;
use k3d_geom::{
    presets,
    scene::{Object, Scene, Shape},
    wing::Control,
};

/// What the menu "add object" offers.
pub const NEW: [&str; 7] = ["wing", "sphere", "box", "cylinder", "fuselage", "propeller", "windmill"];

/// One of them, in a size that suits the scene it comes into.
pub fn new_objects(name: &str, scene: &Scene, real: &Settings) -> Vec<Object> {
    let mut objects = match name {
        "box" => vec![Object::new(name, Shape::Box { size: Vec3::new(1.0, 0.4, 1.0) })],
        "fuselage" => {
            let shape = Shape::Fuselage { length: 4.0, diameter: 0.5, nose: 0.25, tail: 0.35 };
            vec![Object::new(name, shape)]
        }
        _ => presets::get(name).map(|s| s.objects).unwrap_or_default(),
    };
    fit_rotor(scene, real, &mut objects);
    objects
}

/// A propeller that comes into a scene gets a size and a rotation that suit it, and a place in front of the wing.
fn fit_rotor(scene: &Scene, real: &Settings, objects: &mut [Object]) {
    let metres = rotor::metres(real.chord_m, scene.reference().chord);
    for o in objects {
        let suits = |d: f32| if scene.has_wing() { 1.4 * scene.reference().chord / d } else { 1.0 };
        let diameter = match &mut o.shape {
            Shape::Rotor(p) => {
                let k = suits(p.diameter);
                (p.diameter, p.chord, p.pitch) = (p.diameter * k, p.chord * k, p.pitch * k);
                p.rpm = rotor::sensible_rpm(p, metres, real.speed);
                p.diameter
            }
            Shape::Windmill { diameter, chord, hub, .. } => {
                let k = suits(*diameter);
                (*diameter, *chord, *hub) = (*diameter * k, *chord * k, *hub * k);
                *diameter
            }
            _ => continue,
        };
        if let Some((lo, hi)) = scene.bounds() {
            o.base.pos = Vec3::new(lo.x - 0.25 * diameter, 0.5 * (lo.y + hi.y), 0.5 * (lo.z + hi.z));
        }
    }
}

/// Replace the control list; deflections stay with their surface.
pub fn set_controls(object: &mut Object, controls: Vec<Control>, removed: Option<usize>) {
    let count = controls.len();
    let fix = |angles: &mut Vec<f32>| {
        if let Some(i) = removed.filter(|i| *i < angles.len()) {
            angles.remove(i);
        }
        angles.resize(count, 0.0);
    };
    fix(&mut object.ctl);
    object.keys.iter_mut().for_each(|k| fix(&mut k.ctl));
    if let Shape::Wing(wing) = &mut object.shape {
        wing.controls = controls;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::scene::Key;

    #[test]
    fn everything_in_the_menu_exists() {
        for name in NEW {
            assert!(!new_objects(name, &presets::get("wing").unwrap(), &Settings::default()).is_empty(), "{name}");
        }
    }

    #[test]
    fn propellers_come_before_the_wing_in_its_size() {
        let scene = presets::get("wing").unwrap();
        let (front, _) = scene.bounds().unwrap();
        for name in ["propeller", "windmill"] {
            let o = &new_objects(name, &scene, &Settings::default())[0];
            let (lo, hi) = Scene { objects: vec![o.clone()], ..Default::default() }.bounds().unwrap();
            assert!(o.base.pos.x < front.x && (hi.y - lo.y) < 1.5 * scene.reference().chord, "{name}: {lo} {hi}");
        }
    }

    #[test]
    fn deflections_follow_their_control() {
        let mut o = presets::get("wing").unwrap().objects.remove(0);
        o.ctl = vec![10.0, 20.0];
        o.set_key(Key { ctl: vec![1.0, 2.0], ..Default::default() });
        let Shape::Wing(wing) = &o.shape else { panic!() };
        let mut controls = wing.controls.clone();
        controls.remove(0);
        controls.push(Control::default());
        set_controls(&mut o, controls, Some(0));
        assert_eq!(o.ctl, [20.0, 0.0]);
        assert_eq!(o.keys[0].ctl, [2.0, 0.0]);
    }
}
