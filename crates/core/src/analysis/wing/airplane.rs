//! From the wings of a scene to the surfaces of an `Airplane`.

use super::{
    Settings,
    polars::{around, outline},
};
use glam::{Mat4, Vec3};
use k3d_aero::{
    foil::Foil,
    wing::{Airplane, ControlRange, Kind, Mass, Station, Surface},
};
use k3d_geom::{
    profile::Profile,
    scene::{Object, Scene, Shape},
    wing::{WingParams, stations},
};

/// Slope of the mean line at stations along the chord.
fn camber(foil: &Foil) -> Vec<[f64; 2]> {
    let n = foil.nodes();
    let nose = (0..n.len()).min_by(|a, b| n[*a][0].total_cmp(&n[*b][0])).unwrap_or(0);
    let height = |side: &mut dyn Iterator<Item = &[f64; 2]>, x: f64| {
        let mut last: Option<[f64; 2]> = None;
        for p in side {
            if let Some(a) = last
                && p[0] >= x
            {
                return a[1] + (p[1] - a[1]) * (x - a[0]) / (p[0] - a[0]).max(1e-9);
            }
            last = Some(*p);
        }
        last.map_or(0.0, |p| p[1])
    };
    let mean = |x: f64| 0.5 * (height(&mut n[..=nose].iter().rev(), x) + height(&mut n[nose..].iter(), x));
    (0..=20)
        .map(|i| {
            let x = 0.01 + 0.98 * f64::from(i) / 20.0;
            let (a, b) = ((x - 0.01).max(0.002), (x + 0.01).min(0.998));
            [x, (mean(b) - mean(a)) / (b - a)]
        })
        .collect()
}

pub(super) struct Lifting<'a> {
    pub(super) object: usize,
    pub(super) params: &'a WingParams,
    /// As `k3d_geom::wing::sections` gives them.
    pub(super) sections: Vec<(f64, Profile)>,
    pub(super) surface: Surface,
    pub(super) area: f64,
}

/// Lifting surfaces of the scene in metres, x downstream, before turning to the wind.
pub(super) fn surfaces(scene: &Scene, playhead: f32, scale: f64) -> Vec<Lifting<'_>> {
    let wing = |o: &Object| matches!(o.shape, Shape::Wing(_)) && o.visible;
    let wings = scene.objects.iter().enumerate().filter(|(_, o)| wing(o));
    let mut out: Vec<Lifting> = wings.filter_map(|(i, o)| lifting(i, o, playhead, scale)).collect();
    let largest = (0..out.len()).filter(|i| out[*i].surface.kind != Kind::Fin).max_by(|a, b| out[*a].area.total_cmp(&out[*b].area));
    if let Some(main) = largest {
        let x = out[main].surface.stations[0].le[0];
        for (i, s) in out.iter_mut().enumerate().filter(|(_, s)| s.surface.kind != Kind::Fin) {
            s.surface.kind = if i == main {
                Kind::Main
            } else if s.surface.stations[0].le[0] > x {
                Kind::Tail
            } else {
                Kind::Second
            };
        }
        // The lifting line and the root bending moment look at the first surface.
        out.swap(0, main);
    }
    for (i, s) in out.iter_mut().enumerate() {
        s.surface.section = i;
    }
    out
}

fn lifting(object: usize, o: &Object, playhead: f32, scale: f64) -> Option<Lifting<'_>> {
    let Shape::Wing(params) = &o.shape else { return None };
    let (pose, deflections) = o.pose_at(playhead);
    let m: Mat4 = pose.matrix();
    let way = stations(params);
    let sections: Vec<(f64, Profile)> = k3d_geom::wing::sections(params).into_iter().map(|(at, p)| (f64::from(at), p)).collect();
    let lines: Vec<_> = sections.iter().map(|(at, p)| (*at, Foil::new(&outline(p)).map(|f| camber(&f)).unwrap_or_default())).collect();
    // The mean line of a blended section; all tables have the same places along the chord.
    let mean_line = |eta: f64| -> Vec<[f64; 2]> {
        let (a, b, t) = around(&lines, eta);
        if a.len() != b.len() {
            return if t < 0.5 { a.clone() } else { b.clone() };
        }
        a.iter().zip(b).map(|(p, q)| [p[0], p[1] * (1.0 - t) + q[1] * t]).collect()
    };
    let out: Vec<Station> = way
        .list
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let (sin, cos) = s.twist_deg.to_radians().sin_cos();
            // From the quarter point to the leading edge.
            let forward = Vec3::new(-cos, sin, 0.0) * 0.25 * s.chord;
            let (le, q) = (m.transform_point3(s.quarter + forward), m.transform_point3(s.quarter));
            let chord = (q - le) * 4.0;
            Station {
                le: le.to_array().map(|v| f64::from(v) * scale),
                chord: f64::from(chord.length()) * scale,
                twist_deg: f64::from((-chord.y).atan2(chord.x).to_degrees()),
                eta: f64::from(s.eta),
                camber: mean_line(f64::from(s.eta)),
                kink: i > 0 && i + 1 < way.wing,
                ..Default::default()
            }
        })
        .collect();
    let control = params
        .controls
        .iter()
        .enumerate()
        .map(|(i, c)| ControlRange {
            s0: f64::from(way.share(c.s0)),
            s1: f64::from(way.share(c.s1)),
            hinge: f64::from(c.hinge),
            deflection: f64::from(deflections.get(i).copied().unwrap_or(0.0)),
            anti: c.anti,
        })
        .collect();
    let along = m.transform_vector3(Vec3::Z).normalize_or_zero();
    let upright = !params.both_sides && along.y.abs() > 0.7;
    let area = out.windows(2).map(|w| {
        let d: f64 = (1..3).map(|a| (w[1].le[a] - w[0].le[a]).powi(2)).sum::<f64>().sqrt();
        0.5 * (w[0].chord + w[1].chord) * d
    }).sum::<f64>() * if params.both_sides { 2.0 } else { 1.0 };
    let surface = Surface {
        name: o.name.clone(),
        kind: if upright { Kind::Fin } else { Kind::Main },
        stations: out,
        symmetric: params.both_sides,
        section: 0,
        control,
    };
    Some(Lifting { object, params, sections, surface, area })
}

/// Inertias from the usual radii of gyration of light airplanes: a first guess.
pub(super) fn mass(s: &Settings, plane: &Airplane, lead: f64) -> Mass {
    let r = &plane.reference;
    let xs = || plane.surfaces.iter().flat_map(|s| s.stations.iter().flat_map(|t| [t.le[0], t.le[0] + t.chord]));
    let length = (xs().fold(f64::MIN, f64::max) - xs().fold(f64::MAX, f64::min)).max(r.chord);
    let m = f64::from(s.mass);
    let square = |k: f64, l: f64| m * (k * 0.5 * l).powi(2);
    let cg = [lead + f64::from(s.cg) * 0.01 * r.chord, r.point[1], 0.0];
    Mass { mass: m, cg, ixx: square(0.25, r.span), iyy: square(0.38, length), izz: square(0.39, 0.5 * (r.span + length)), ixz: 0.0 }
}
