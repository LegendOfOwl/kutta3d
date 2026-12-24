//! Propellers and helicopter rotors as the scene describes them, and the blades to look at. The shape
//! of a blade is that of `k3d_aero::rotor::Rotor`, so what is drawn is what is calculated.
//!
//! A rotor is no wall for the flow: it acts as a disc that pushes the air (`k3d_sim::Disc`).

use crate::finite_or;
use crate::mesh::{self, TriMesh};
use crate::profile::Profile;
use glam::{Mat4, Vec2, Vec3, vec3};
use k3d_aero::rotor::{Rotor, Simple};
use serde::{Deserialize, Serialize};
use std::f32::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum RotorKind {
    /// Pulls towards -x of its object, into the wind.
    #[default]
    Propeller,
    /// Pulls up, towards +y.
    Helicopter,
}

/// Lengths are in scene units like those of a wing; the size of the real thing follows from the scale
/// of the scene. The blades turn right-handed about the axis along which they pull.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(from = "Stored")]
pub struct RotorParams {
    pub kind: RotorKind,
    pub diameter: f32,
    pub blades: u32,
    /// At 75 % of the radius.
    pub chord: f32,
    /// Of a propeller: way per turn without slip.
    pub pitch: f32,
    /// Of a helicopter rotor: from the axis to the tip, degrees, usually negative.
    pub twist_deg: f32,
    /// Turns per minute; 0: not chosen yet, see `is_unset`.
    pub rpm: f32,
    /// Tip chord over the chord at half the radius (propeller) or over that at the axis (helicopter).
    pub taper: f32,
    pub section: Profile,
    /// Where the lifting part of the blade begins, share of the radius.
    pub root: f32,
    /// The helicopter that hangs on the rotor, kilograms.
    pub mass: f32,
    /// Drag of everything but the rotor over the dynamic pressure, m2. None: a guess from the mass.
    pub drag_area: Option<f32>,
    /// Power for the tail rotor and the gears as a share of the main rotor's.
    pub extra: f32,
    /// Power of the engine, kW, if known.
    pub power: Option<f32>,
}

impl Default for RotorParams {
    fn default() -> Self {
        RotorParams {
            kind: RotorKind::Propeller,
            diameter: 1.0,
            blades: 2,
            chord: 0.09,
            pitch: 0.5,
            twist_deg: -8.0,
            rpm: 0.0,
            taper: 0.5,
            section: Profile::Naca("4412".into()),
            root: 0.15,
            mass: 600.0,
            drag_area: None,
            extra: 0.1,
            power: None,
        }
    }
}

/// What a file may hold: any of the fields, and those of the wind-driven propeller of versions 0.1 to 0.3.
#[derive(Deserialize, Default)]
#[serde(default)]
struct Stored {
    kind: RotorKind,
    diameter: Option<f32>,
    blades: Option<u32>,
    chord: Option<f32>,
    pitch: Option<f32>,
    twist_deg: Option<f32>,
    rpm: Option<f32>,
    taper: Option<f32>,
    section: Option<Profile>,
    root: Option<f32>,
    mass: Option<f32>,
    drag_area: Option<f32>,
    extra: Option<f32>,
    power: Option<f32>,
    /// Old: blade angle at 75 % of the radius, and the diameter of the hub.
    pitch_deg: Option<f32>,
    hub: Option<f32>,
}

impl From<Stored> for RotorParams {
    fn from(s: Stored) -> Self {
        let d = RotorParams::default();
        let diameter = s.diameter.unwrap_or(d.diameter);
        let mut out = RotorParams {
            kind: s.kind,
            diameter,
            blades: s.blades.unwrap_or(d.blades),
            chord: s.chord.unwrap_or(d.chord),
            pitch: s.pitch.unwrap_or(d.pitch),
            twist_deg: s.twist_deg.unwrap_or(d.twist_deg),
            rpm: s.rpm.unwrap_or(d.rpm),
            taper: s.taper.unwrap_or(d.taper),
            section: s.section.unwrap_or(d.section),
            root: s.root.unwrap_or(d.root),
            mass: s.mass.unwrap_or(d.mass),
            drag_area: s.drag_area,
            extra: s.extra.unwrap_or(d.extra),
            power: s.power,
        };
        if let Some(angle) = s.pitch_deg {
            // The old blade: its chord at 75 % of the radius was 0.81 of the given one, and it narrowed to the tip.
            out.pitch = 0.75 * PI * diameter * finite_or(angle, 0.0).clamp(0.0, 80.0).to_radians().tan();
            out.chord *= 0.81;
            out.taper = 0.4;
            out.root = (s.hub.unwrap_or(0.15 * diameter) / diameter.max(1e-6)).clamp(0.1, 0.3);
        }
        out
    }
}

impl RotorParams {
    /// Read from an old file, or new: whoever knows the real size and speed has to choose the rotation.
    pub fn is_unset(&self) -> bool {
        self.rpm <= 0.0
    }

    /// Within what blade elements can work with, whatever a file says.
    fn sane(&self) -> RotorParams {
        let or = RotorParams::default();
        let fit = |v: f32, low: f32, high: f32, or: f32| if v.is_finite() { v.clamp(low, high) } else { or };
        let diameter = fit(self.diameter, 1e-3, 1e4, or.diameter);
        RotorParams {
            diameter,
            blades: self.blades.clamp(1, 12),
            chord: fit(self.chord, 0.003 * diameter, 0.5 * diameter, 0.09 * diameter),
            pitch: fit(self.pitch, -5.0 * diameter, 20.0 * diameter, 0.5 * diameter),
            twist_deg: fit(self.twist_deg, -40.0, 40.0, or.twist_deg),
            taper: fit(self.taper, 0.1, 1.5, 1.0),
            root: fit(self.root, 0.05, 0.5, or.root),
            ..self.clone()
        }
    }

    /// For blade elements, with the metres of a scene unit.
    pub fn blade(&self, metres: f64) -> Rotor {
        let p = self.sane();
        let (diameter, chord) = (f64::from(p.diameter) * metres, f64::from(p.chord) * metres);
        let taper = f64::from(p.taper);
        let mut r = match p.kind {
            RotorKind::Propeller => Rotor::propeller(&Simple { diameter, blades: p.blades, pitch: f64::from(p.pitch) * metres, chord, taper }),
            RotorKind::Helicopter => {
                let mut r = Rotor::helicopter(diameter, p.blades, chord, f64::from(p.twist_deg));
                let shape = |x: f64| 1.0 + (taper - 1.0) * x;
                r.stations.iter_mut().for_each(|s| s.chord *= shape(s.r) / shape(0.75));
                r
            }
        };
        r.root = f64::from(p.root);
        r
    }

    /// The way the rotor pulls, in the frame of its object.
    pub fn axis(&self) -> Vec3 {
        match self.kind {
            RotorKind::Propeller => Vec3::NEG_X,
            RotorKind::Helicopter => Vec3::Y,
        }
    }

    /// Along the first blade as it is drawn.
    pub fn first_blade(&self) -> Vec3 {
        match self.kind {
            RotorKind::Propeller => Vec3::Y,
            RotorKind::Helicopter => Vec3::X,
        }
    }

    pub fn radius(&self) -> f32 {
        0.5 * self.sane().diameter
    }

    /// Whether the blades look the same.
    pub fn has_same_blades(&self, other: &RotorParams) -> bool {
        self.drawn() == other.drawn()
    }

    /// Only what changes the picture of the blades.
    pub(crate) fn drawn(&self) -> RotorParams {
        let d = RotorParams::default();
        RotorParams { rpm: 0.0, mass: d.mass, drag_area: None, extra: d.extra, power: None, ..self.clone() }
    }

    /// Points around the disc, for the space that it needs.
    pub(crate) fn rim(&self) -> impl Iterator<Item = Vec3> + use<> {
        let (a, e, r) = (self.axis(), self.first_blade(), self.radius());
        let f = a.cross(e);
        (0..48).map(move |i| {
            let (s, c) = (TAU * i as f32 / 48.0).sin_cos();
            (e * c + f * s) * r
        })
    }

    pub fn mesh(&self) -> TriMesh {
        let p = self.sane();
        let rotor = p.blade(1.0);
        let radius = 0.5 * p.diameter;
        let (axis, along) = (p.axis(), p.first_blade());
        // The way this blade moves, where its leading edge points at zero pitch.
        let ahead = axis.cross(along);
        let outline: Vec<Vec2> = p.section.outline().into_iter().filter(|p| p.is_finite()).collect();
        let outline = if outline.len() < 3 { Profile::Naca("0012".into()).outline() } else { outline };
        // The frame of a section is left-handed, seen from the tip: go round it the other way.
        let outline: Vec<Vec2> = outline.into_iter().rev().collect();
        const RINGS: usize = 26;
        let ring = |k: usize| -> Vec<Vec3> {
            // The last two close the tip.
            let x = p.root + (1.0 - p.root) * (k.min(RINGS) as f32 / RINGS as f32);
            let (chord, twist) = rotor.at(f64::from(x));
            let (sin, cos) = (twist as f32).to_radians().sin_cos();
            let back = -(ahead * cos + axis * sin);
            let up = axis * cos - ahead * sin;
            let c = chord as f32;
            outline.iter().map(|q| along * (x * radius) + back * ((q.x - 0.3) * c) + up * (q.y * c)).collect()
        };
        let rings: Vec<Vec<Vec3>> = (0..=RINGS).map(ring).collect();
        let mut blade = mesh::loft(&rings, [&outline, &outline]);
        // From the hub to where the blade begins.
        let c = rotor.at(f64::from(p.root)).0 as f32;
        let hub = match p.kind {
            RotorKind::Propeller => (0.85 * p.root).min(0.14) * radius,
            RotorKind::Helicopter => 0.035 * radius,
        };
        let turn = Mat4::from_cols(axis.extend(0.0), along.extend(0.0), axis.cross(along).extend(0.0), glam::Vec4::W);
        let arm = |t: f32| {
            let r = (0.18 * c).min(0.06 * radius);
            (0.5 * hub + t * (p.root * radius - 0.5 * hub + 0.1 * c), if t <= 0.0 || t >= 1.0 { 0.0 } else { r })
        };
        blade.append(&mesh::revolve(6, 16, Vec2::ONE, arm).transformed(turn * Mat4::from_rotation_z(0.5 * PI)));
        let mut m = match p.kind {
            // A pointed spinner ahead of the disc, a flat back.
            RotorKind::Propeller => {
                let len = 3.0 * hub;
                mesh::revolve(32, 40, Vec2::ONE, |t| {
                    let rad = if t <= 0.0 || t >= 1.0 { 0.0 } else if t < 0.6 { (1.0 - (1.0 - t / 0.6).powi(2)).sqrt() } else { (1.0 - ((t - 0.6) / 0.4).powi(8)).sqrt() };
                    ((t - 0.6) * len, rad * hub)
                })
            }
            // A round hub on a short mast.
            RotorKind::Helicopter => {
                let mut m = mesh::ellipsoid(vec3(2.4 * hub, 1.4 * hub, 2.4 * hub));
                m.append(&mesh::cylinder(0.9 * hub, 4.0 * hub).transformed(Mat4::from_translation(vec3(0.0, -2.0 * hub, 0.0)) * Mat4::from_rotation_x(0.5 * PI)));
                m
            }
        };
        for i in 0..p.blades {
            m.append(&blade.clone().transformed(Mat4::from_axis_angle(axis, TAU * i as f32 / p.blades as f32)));
        }
        m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_drawn_blade_is_the_calculated_one() {
        let naca = |code: &str| Profile::Naca(code.into());
        for p in [
            RotorParams { diameter: 2.0, blades: 1, chord: 0.2, pitch: 1.4, section: naca("0012"), ..Default::default() },
            RotorParams { kind: RotorKind::Helicopter, diameter: 8.0, blades: 1, chord: 0.3, twist_deg: -10.0, taper: 0.7, section: naca("0012"), ..Default::default() },
        ] {
            let (m, rotor) = (p.mesh(), p.blade(1.0));
            assert!(m.volume() > 0.0 && m.open_edge_fraction() < 1e-3);
            let ahead = p.axis().cross(p.first_blade());
            for ring in [6, 14, 23] {
                // Leading and trailing edge of one ring of the loft.
                let x = p.root + (1.0 - p.root) * ring as f32 / 26.0;
                let r = x * p.radius();
                let near: Vec<Vec3> = m.pos.iter().copied().filter(|q| (q.dot(p.first_blade()) - r).abs() < 1e-3 * p.radius()).collect();
                let front = near.iter().copied().max_by(|a, b| a.dot(ahead).total_cmp(&b.dot(ahead))).unwrap();
                let back = near.iter().copied().min_by(|a, b| a.dot(ahead).total_cmp(&b.dot(ahead))).unwrap();
                let d = (front - back).reject_from(p.first_blade());
                let (chord, twist) = rotor.at(f64::from(x));
                let angle = d.dot(p.axis()).atan2(d.dot(ahead)).to_degrees();
                assert!((d.length() / chord as f32 - 1.0).abs() < 0.03, "{x}: {} {chord}", d.length());
                assert!((angle - twist as f32).abs() < 0.8, "{x}: {angle} {twist}");
            }
        }
    }

    #[test]
    fn the_old_propeller_becomes_a_new_one() {
        let old = r#"{"diameter": 2.0, "blades": 3, "chord": 0.22, "pitch_deg": 22.0, "hub": 0.32}"#;
        let p: RotorParams = serde_json::from_str(old).unwrap();
        assert_eq!((p.kind, p.diameter, p.blades), (RotorKind::Propeller, 2.0, 3));
        assert!(p.is_unset() && (p.root - 0.16).abs() < 1e-6 && (p.chord - 0.178).abs() < 1e-3);
        // The blade angle at 75 % of the radius is the old one.
        assert!((p.blade(1.0).at(0.75).1 - 22.0).abs() < 0.2);
        let back: RotorParams = serde_json::from_str(&serde_json::to_string(&p).unwrap()).unwrap();
        assert_eq!(back, p);
    }
}
