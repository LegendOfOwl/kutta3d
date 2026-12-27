//! From the scene to the body, its cells and the boxes of the recording. Lengths of the solver are diameters of the body.

use crate::{
    analysis::rocket,
    text::{Lang, Message},
};
use glam::{Mat4, Vec3, Vec3Swizzles};
use k3d_gas::les::{Even, Fit, Mesh, Space};
use k3d_geom::{
    rocket::RocketParams,
    scene::{BakeCache, Object, Scene, Shape},
    types::{Domain, Part},
};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// Where the solver was compared with measurements.
pub const MACHS: std::ops::RangeInclusive<f64> = 1.5..=5.0;
/// Beyond this the wake of the nose leaves the cells that are made for it. Degrees.
pub const ANGLES: std::ops::RangeInclusive<f32> = -10.0..=10.0;

/// How fine the picture is.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
pub enum Level {
    Draft,
    Normal,
    Fine,
}

impl Level {
    pub const ALL: [Level; 3] = [Level::Draft, Level::Normal, Level::Fine];

    pub fn name(self, l: Lang) -> &'static str {
        match self {
            Level::Draft => l.t("Taslak", "Draft"),
            Level::Normal => l.t("Normal", "Normal"),
            Level::Fine => l.t("İnce", "Fine"),
        }
    }

    /// Cells of the solver at most, and the narrowest ones per diameter.
    fn cells(self) -> (usize, f64) {
        match self {
            Level::Draft => (8_000_000, 32.0),
            Level::Normal => (20_000_000, 48.0),
            Level::Fine => (40_000_000, 64.0),
        }
    }

    /// Of the box of the recording, and of the wider one of the shocks.
    fn even_cells(self) -> [f64; 2] {
        match self {
            Level::Draft => [10e6, 4e6],
            Level::Normal => [20e6, 8e6],
            Level::Fine => [30e6, 12e6],
        }
    }
}

/// What is asked for.
#[derive(Clone, Debug, PartialEq)]
pub struct Case {
    pub scene: Arc<Scene>,
    pub mach: f64,
    /// Degrees.
    pub alpha: f32,
}

impl Case {
    /// The rocket that the wind meets.
    fn rocket(&self) -> Option<(usize, &RocketParams)> {
        let solid = |o: &Object| o.visible && o.shape.is_solid();
        self.scene.objects.iter().enumerate().find_map(|(i, o)| if let (true, Shape::Rocket(r)) = (solid(o), &o.shape) { Some((i, r)) } else { None })
    }

    /// Degrees between the axis of the rocket and the wind: it may be turned in the scene as well.
    pub fn tilt(&self) -> f32 {
        let Some((object, _)) = self.rocket() else { return self.alpha.abs() };
        let world = self.scene.transforms(0.0, self.alpha, 0.0, self.scene.pivot());
        let pieces = self.scene.objects.iter().enumerate().flat_map(|(i, o)| o.build_meshes().into_iter().map(move |_| i));
        let axis = pieces.zip(world).find(|(i, _)| *i == object).map_or(Vec3::X, |(_, m)| m.x_axis.truncate());
        axis.yz().length().atan2(axis.x).to_degrees()
    }
}

/// What the triangles of the body belong to, as `Mesh` counts them.
pub(super) const BODY: u8 = 0;
pub(super) const FINS: u8 = 1;
pub(super) const BASE: u8 = 2;

/// Narrow cells behind the body, diameters.
const WAKE: f64 = 4.0;
/// Of the box around the body, diameters: ahead, to the sides, and beyond the narrow cells.
const AHEAD: f64 = 0.4;
const BESIDE: f64 = 0.45;
const BEHIND: f64 = 1.0;
/// The shocks reach farther to the sides. Beyond this their cells are too wide to be a pleasure.
const SHOCKS_BESIDE: f64 = 3.5;

/// The body in the wind.
pub(super) struct Placed {
    pub body: Mesh,
    /// Of the parts of the scene.
    pub world: Vec<Mat4>,
    /// A diameter in the scene.
    pub across: f64,
    /// Bounds in diameters.
    lo: [f64; 3],
    hi: [f64; 3],
}

impl Placed {
    pub fn new(case: &Case) -> Result<Placed, Message> {
        let scene = &case.scene;
        if !MACHS.contains(&case.mach) || !ANGLES.contains(&case.alpha) {
            return Err(Message::new("Bu akış Mach 1,5 ile 5 ve ±10° arasında hesaplanır.", "This flow is calculated from Mach 1.5 to 5 and within ±10°."));
        }
        // Nothing else has been tried.
        let bodies: Vec<_> = scene.objects.iter().filter(|o| o.visible && o.shape.is_solid()).collect();
        let [one] = bodies[..] else {
            return Err(Message::new("Sahnede tek bir roket olmalı; başka cisimler bu akışta denenmedi.", "The scene has to be one rocket alone; other bodies were not tried in this flow."));
        };
        let Shape::Rocket(params) = &one.shape else {
            return Err(Message::new("Şimdilik yalnız roketler: öteki cisimler bu akışta denenmedi.", "Rockets only so far: other bodies were not tried in this flow."));
        };
        if let Err(problem) = params.check() {
            let text = |l| rocket::problem_text(problem, l);
            return Err(Message::new(text(Lang::Turkish), text(Lang::English)));
        }
        if case.tilt() > ANGLES.end() + 0.05 {
            return Err(Message::new("Roket sahnede döndürülmüş: rüzgârla açısı 10°'yi geçiyor.", "The rocket is turned in the scene: it stands at more than 10° to the wind."));
        }
        let across = f64::from(params.body_diameter() * one.pose_at(0.0).0.scale);
        let world = scene.transforms(0.0, case.alpha, 0.0, scene.pivot());
        let body = triangles(scene, &world, across)?;
        let edge = |f: fn(f64, f64) -> f64, from: f64| [0, 1, 2].map(|a| body.triangles().iter().flatten().fold(from, |e, p| f(e, p[a])));
        Ok(Placed { lo: edge(f64::min, f64::MAX), hi: edge(f64::max, f64::MIN), body, world, across })
    }

    pub fn long(&self) -> f64 {
        self.hi[0] - self.lo[0]
    }

    /// Diameters that the wind goes before the flow has settled: once along the body and through the first of its wake.
    pub fn settling(&self) -> f64 {
        self.long() + 14.0
    }
}

/// The cells of the solver and those of both boxes.
pub(super) struct Cells {
    pub space: Space,
    /// Narrowest cells per diameter.
    pub fineness: f64,
    pub domain: Domain,
    /// Box of the shocks.
    pub wide: Domain,
}

impl Cells {
    pub fn new(case: &Case, placed: &Placed, level: Level) -> Result<Cells, Message> {
        let (budget, cells) = level.cells();
        let wanted = Fit { across: 1.0, cells, mach: case.mach, wake: WAKE, shift: [0.19, -0.31] };
        let too_long = |e| Message::with_detail("Bu roket için bu düzeyde hücre yetmiyor", "This level has too few cells for this rocket", e);
        let (fit, space) = wanted.within(&placed.body, budget).map_err(too_long)?;
        // Even boxes, no finer than the cells of the solver.
        let (lo, hi) = (placed.lo, placed.hi);
        // Of the solver there is nothing beyond its last cells.
        let last = space.n().map(|n| n - 3);
        let (first, last) = (space.centre([2; 3]), space.centre(last));
        let even = |beside: f64, cells: f64| {
            let from = [lo[0] - AHEAD, (lo[1] - beside).max(first[1]), (lo[2] - beside).max(first[2])];
            let to = [hi[0] + WAKE + BEHIND, (hi[1] + beside).min(last[1]), (hi[2] + beside).min(last[2])];
            let volume: f64 = (0..3).map(|a| to[a] - from[a]).product();
            let dx = (volume / cells).cbrt().max(1.0 / fit.cells);
            let n = [0, 1, 2].map(|a| (((to[a] - from[a]) / dx / 4.0).ceil() as u32 * 4).min(1024));
            let origin = [0, 1, 2].map(|a| (0.5 * (from[a] + to[a]) - 0.5 * f64::from(n[a] - 1) * dx) * placed.across);
            let origin = Vec3::from_array(origin.map(|v| v as f32));
            Domain { n, dx: (dx * placed.across) as f32, origin, symmetric: false, ground: false, ref_len: case.scene.reference().chord }
        };
        let [cells, few] = level.even_cells();
        Ok(Cells { space, fineness: fit.cells, domain: even(BESIDE, cells), wide: even(SHOCKS_BESIDE, few) })
    }
}

/// All that a run needs to begin.
pub struct Plan {
    pub case: Case,
    pub level: Level,
    /// Of the recording.
    pub seconds: f32,
    pub(super) placed: Placed,
    pub(super) cells: Cells,
    pub(super) parts: Vec<Part>,
}

impl Plan {
    /// Takes a second or two.
    pub fn new(case: Case, level: Level, seconds: f32) -> Result<Plan, Message> {
        let placed = Placed::new(&case)?;
        let cells = Cells::new(&case, &placed, level)?;
        let parts = case.scene.build(cells.domain.dx, &mut BakeCache::default());
        Ok(Plan { case, level, seconds, placed, cells, parts })
    }

    pub fn fineness(&self) -> f64 {
        self.cells.fineness
    }

    /// Cells across the thickness of a fin.
    pub fn fin_cells(&self) -> Option<f64> {
        let (_, r) = self.case.rocket().filter(|(_, r)| r.fins > 0)?;
        Some(self.fineness() * f64::from(r.thickness / r.body_diameter()))
    }

    /// Of the solver, of the box of the recording and of that of the shocks.
    pub fn cells(&self) -> [u64; 3] {
        [self.cells.space.cells() as u64, self.cells.domain.cells(), self.cells.wide.cells()]
    }

    /// Cells of the scene in the lengths of the solver.
    pub(super) fn even(&self, d: &Domain) -> Even {
        let scale = |v: f32| f64::from(v) / self.placed.across;
        Even { n: d.n, origin: d.origin.to_array().map(scale), dx: scale(d.dx) }
    }
}

/// The visible bodies in diameters, the wind along x, with their parts.
fn triangles(scene: &Scene, world: &[Mat4], across: f64) -> Result<Mesh, Message> {
    let (mut all, mut parts) = (vec![], vec![]);
    let mut closed = true;
    let pieces = scene.objects.iter().flat_map(|o| o.build_meshes().into_iter().map(move |p| (o, p)));
    for ((object, piece), place) in pieces.zip(world).filter(|((o, _), _)| o.visible && o.shape.is_solid()) {
        // The triangles of the fins follow those of the body.
        let fins = match &object.shape {
            Shape::Rocket(r) => RocketParams { fins: 0, ..r.clone() }.mesh().tri.len(),
            _ => usize::MAX,
        };
        closed &= piece.mesh.open_edge_fraction() < 0.02;
        for (i, t) in piece.mesh.tri.iter().enumerate() {
            let [a, b, c] = piece.mesh.corners(t);
            // Seen in its own frame, so that an angle to the wind changes nothing.
            let looks_back = (b - a).cross(c - a).normalize_or_zero().x > 0.99;
            parts.push(if i >= fins { FINS } else if looks_back { BASE } else { BODY });
            all.push([a, b, c].map(|p| place.transform_point3(p).to_array().map(|v| f64::from(v) / across)));
        }
    }
    Mesh::new(all, parts, closed).map_err(|e| Message::with_detail("Bu cisim hesaplanamıyor", "This body cannot be calculated", e))
}
