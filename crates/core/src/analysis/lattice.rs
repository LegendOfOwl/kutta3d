//! The fast analysis drawn on the wing: panel loads, forces, span loads, downwash, transition.
//!
//! The lattice gives only numbers per panel and strip. Where they go is taken from the lofted
//! wing itself and from the matrices the model is drawn with, so the graphics sit on the wing at
//! every attitude, also while the analysis is still busy with the last change.

use crate::{
    analysis::{
        origin::Origin,
        rotor::{BladePoint, RotorReport},
        wing::{
            Report,
            friction::{FRICTION_POINTS, friction_x},
        },
    },
    colours::{self, Rgb},
};
use glam::{Mat4, Vec3};
use k3d_geom::{
    scene::{Scene, Shape, attitude},
    types::Part,
    wing::Skin,
};
use k3d_render::{Field, InkVertex, Lattice, Overlay, Palette, SheetVertex, Stroke, field_color, friction_color, friction_range};
use std::{
    sync::Arc,
    time::{Duration, Instant},
};

/// Ends of the load scale: the one of the pressure legend and its doubles.
const LOAD_RANGES: [f32; 4] = [1.5, 3.0, 6.0, 12.0];
/// Chords per unit of force coefficient.
const FORCE_LENGTH: f32 = 1.5;
/// Drag is far smaller than lift; its arrow would not be seen at the same scale.
pub const DRAG_STRETCH: f32 = 10.0;
/// Chords per unit of span load.
const LIFT_HEIGHT: f32 = 0.7;
/// A shorter delay is not worth a flicker.
const PATIENCE: Duration = Duration::from_millis(350);

/// How far the numbers can be believed for what is on screen.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Trust {
    #[default]
    Good,
    /// The analysis of the last change is not ready.
    Late,
    /// The model moves; the numbers are for its position at rest.
    Moving,
    Stalled,
}

impl Trust {
    fn strength(self) -> f32 {
        match self {
            Trust::Good => 1.0,
            Trust::Late | Trust::Moving => 0.55,
            Trust::Stalled => 0.45,
        }
    }
}

/// The scene as it is drawn in this frame.
pub(crate) struct Seen<'a> {
    pub(crate) scene: &'a Arc<Scene>,
    pub(crate) parts: &'a [Part],
    pub(crate) world: &'a [Mat4],
    pub(crate) visible: &'a [bool],
    pub(crate) layers: Lattice,
    pub(crate) palette: Palette,
    pub(crate) alpha: f32,
    pub(crate) beta: f32,
    pub(crate) playhead: f32,
    pub(crate) pivot: Vec3,
    pub(crate) chord: f32,
    /// A control surface is held at another angle than in the scene.
    pub(crate) overridden: bool,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Point {
    Pressure,
    Neutral,
    Gravity,
}

/// What the viewport writes next to the graphics.
#[derive(Clone, Default)]
pub struct Notes {
    pub trust: Trust,
    /// Reynolds number of all these values.
    pub re: f32,
    /// A wing that is not symmetric about the plane of the main wing.
    pub tilted: bool,
    pub load_range: Option<f32>,
    /// End of the scale of skin friction.
    pub friction_range: Option<f32>,
    /// Every part is glass or covered, so its own colours cannot be seen.
    pub all_glass: bool,
    /// Largest load, cl c / mean chord, and likewise of the two drags.
    pub span_peaks: Option<[f32; 3]>,
    /// Largest downwash angle, degrees.
    pub downwash: Option<f32>,
    pub transition: bool,
    /// Tips of the lift and drag arrows with their coefficients.
    pub forces: Option<[(Vec3, f32); 2]>,
    pub points: Vec<(Point, Vec3)>,
}

#[derive(PartialEq)]
struct Built {
    layers: Lattice,
    palette: Palette,
    trust: Trust,
    world: Vec<Mat4>,
    visible: Vec<bool>,
    beside: Origin<Report>,
}

/// Wing of every surface, where the scene still has the wings the report is about.
struct Fit {
    scene: Arc<Scene>,
    report: Arc<Report>,
    skins: Option<Vec<Skin>>,
    same_scene: bool,
}

#[derive(Default)]
pub struct LatticeView {
    pub(crate) report: Option<Arc<Report>>,
    /// Of the design that this one is compared with: colours and heights have one scale for both.
    pub beside: Option<Arc<Report>>,
    /// Reynolds number of the real airplane as it is set now.
    pub(crate) re: f32,
    pub notes: Notes,
    /// Counts changes of the graphics.
    pub(crate) version: u64,
    fit: Option<Fit>,
    built: Option<Built>,
    late_since: Option<Instant>,
}

impl LatticeView {
    /// New graphics for the renderer if anything changed. `Some(None)` takes them away.
    pub(crate) fn follow(&mut self, seen: &Seen) -> Option<Option<Overlay>> {
        let report = self.report.clone().filter(|r| seen.layers.any() && r.now.is_some());
        let Some(report) = report else {
            (self.fit, self.late_since) = (None, None);
            return self.clear();
        };
        let known = self.fit.as_ref().is_some_and(|f| Arc::ptr_eq(&f.scene, seen.scene) && Arc::ptr_eq(&f.report, &report));
        if !known {
            self.fit = Some(Fit::new(seen.scene, &report));
        }
        let trust = self.judge(seen, &report);
        let Some(Fit { skins: Some(skins), same_scene, .. }) = &self.fit else { return self.clear() };
        let now = Built { layers: seen.layers, palette: seen.palette, trust, world: seen.world.to_vec(), visible: seen.visible.to_vec(), beside: Origin::of(self.beside.as_ref()) };
        if known && self.built.as_ref() == Some(&now) {
            return None;
        }
        let Some((overlay, notes)) = draw(&report, self.beside.as_deref(), skins, seen, trust, *same_scene) else { return self.clear() };
        self.notes = notes;
        self.built = Some(now);
        self.version += 1;
        Some(Some(overlay))
    }

    fn clear(&mut self) -> Option<Option<Overlay>> {
        self.built.take()?;
        self.notes = Notes::default();
        self.version += 1;
        Some(None)
    }

    fn judge(&mut self, seen: &Seen, r: &Report) -> Trust {
        let q = &r.request;
        let same_scene = self.fit.as_ref().is_some_and(|f| f.same_scene);
        if same_scene && (q.alpha, q.beta, q.settings.re()) == (seen.alpha, seen.beta, self.re) {
            self.late_since = None;
        } else if self.late_since.get_or_insert_with(Instant::now).elapsed() > PATIENCE {
            return Trust::Late;
        }
        let at_rest = |i: &usize| {
            let o = &seen.scene.objects[*i];
            o.keys.is_empty() || o.pose_at(q.playhead) == o.pose_at(seen.playhead)
        };
        if seen.overridden || same_scene && !r.objects.iter().all(at_rest) {
            return Trust::Moving;
        }
        if r.is_stalled() { Trust::Stalled } else { Trust::Good }
    }
}

impl Fit {
    fn new(scene: &Arc<Scene>, report: &Arc<Report>) -> Self {
        let same_scene = Arc::ptr_eq(scene, &report.request.scene) || *scene == report.request.scene;
        let skins = report.objects.iter().zip(&report.plane.surfaces).map(|(object, surface)| {
            let o = scene.objects.get(*object).filter(|o| o.visible)?;
            let Shape::Wing(p) = &o.shape else { return None };
            (p.both_sides == surface.symmetric).then(|| Skin::new(p))
        });
        Fit { scene: scene.clone(), report: report.clone(), skins: skins.collect(), same_scene }
    }
}

/// One strip of the lattice on the wing on screen.
struct Strip<'a> {
    skin: &'a Skin,
    /// Pieces of the wing in the world.
    world: &'a [Mat4],
    left: bool,
    /// Its edges and middle as shares of the way from root to tip.
    edge: [f32; 2],
    mid: f32,
}

impl Strip<'_> {
    fn at(&self, share: f32, x: f32, side: f32) -> Vec3 {
        let piece = self.skin.piece(self.left, self.mid, x - 1e-4);
        self.world.get(piece).unwrap_or(&self.world[0]).transform_point3(self.skin.point(self.left, share, x, side))
    }

    /// Direction of lift: across the span and the wind.
    fn up(&self) -> Vec3 {
        (self.at(self.edge[1], 0.25, 0.0) - self.at(self.edge[0], 0.25, 0.0)).cross(Vec3::X).normalize_or_zero()
    }
}

fn strips<'a>(r: &Report, skins: &'a [Skin], seen: &Seen<'a>) -> Option<Vec<Strip<'a>>> {
    let now = r.now.as_ref()?;
    now.strips
        .iter()
        .zip(&r.edges)
        .map(|(s, edge)| {
            let object = *r.objects.get(s.surface)?;
            let first = seen.parts.iter().position(|p| p.object == object)?;
            let world = seen.world.get(first..)?;
            let own = seen.parts[first..].iter().take_while(|p| p.object == object).count().min(world.len());
            let mid = 0.5 * (edge[0] + edge[1]);
            (own > 0).then(|| Strip { skin: &skins[s.surface], world: &world[..own], left: s.port, edge: *edge, mid })
        })
        .collect()
}

fn ink(c: Rgb, alpha: f32) -> [f32; 4] {
    let [r, g, b] = c.map(|v| f32::from(v) / 255.0);
    [r, g, b, alpha]
}

/// Strips of every surface.
fn surfaces(r: &Report) -> Vec<std::ops::Range<usize>> {
    let count = r.now.as_ref().map_or(0, |n| n.strips.len());
    (0..r.objects.len())
        .filter_map(|i| {
            let own = |k: &usize| r.now.as_ref().is_some_and(|n| n.strips[*k].surface == i);
            let first = (0..count).find(own)?;
            Some(first..first + (first..count).take_while(own).count())
        })
        .collect()
}

/// None when the parts on screen are not those of the report.
fn draw(r: &Report, beside: Option<&Report>, skins: &[Skin], seen: &Seen, trust: Trust, same_scene: bool) -> Option<(Overlay, Notes)> {
    let mut out = Overlay::default();
    let mut notes = Notes { trust, re: r.request.settings.re(), tilted: r.tilted, ..Default::default() };
    let strips = strips(r, skins, seen)?;
    let on = seen.layers;
    let strength = trust.strength();
    if on.friction {
        // Of a new report, or none until it comes.
        let range = friction_range(r.request.settings.re());
        if friction(r, &strips, seen, range, strength, &mut out) {
            notes.friction_range = Some(range);
            notes.all_glass = seen.parts.iter().zip(seen.visible).all(|(p, visible)| r.objects.contains(&p.object) || !visible);
        }
    }
    // The friction covers the wing, so the loads inside it would not be seen.
    if on.loads && !on.friction {
        out.glass = seen.parts.iter().map(|p| r.objects.contains(&p.object)).collect();
        notes.all_glass = out.glass.iter().zip(seen.visible).all(|(glass, visible)| *glass || !visible);
        notes.load_range = Some(sheet(r, beside, &strips, seen.palette, strength, &mut out));
    }
    let surfaces = surfaces(r);
    if on.span {
        notes.span_peaks = Some(span_loads(r, beside, &strips, &surfaces, seen.chord, strength, &mut out));
    }
    if on.downwash {
        notes.downwash = Some(downwash(r, &strips, &surfaces, seen.chord, strength, &mut out));
    }
    if on.transition || notes.friction_range.is_some() {
        notes.transition = true;
        transition(r, &strips, &surfaces, seen.chord, strength, &mut out);
    }
    // These depend on the whole airplane, not on places along the wing: wait for the new ones.
    if same_scene {
        let turn = attitude(seen.alpha, seen.beta, seen.pivot);
        let place = |p: [f64; 3]| turn.transform_point3(r.to_scene(p));
        let now = r.now.as_ref()?;
        let center = now.center_of_pressure(&r.plane).map(place);
        if let Some(center) = center.filter(|_| on.forces) {
            let c = now.coef;
            let length = FORCE_LENGTH * seen.chord;
            let (lift, drag) = (Vec3::Y * c.cl as f32 * length, Vec3::X * c.cd as f32 * length * DRAG_STRETCH);
            for (by, color) in [(lift, colours::LATTICE_LIFT), (drag, colours::LATTICE_INDUCED)] {
                out.strokes.push(Stroke { from: center, to: center + by, color: ink(color, 0.95 * strength), width: 2.2, head: true });
            }
            notes.forces = Some([(center + lift, c.cl as f32), (center + drag, c.cd as f32)]);
        }
        if on.points {
            let reference = r.plane.reference;
            let along = |percent: f32| {
                let x = reference.point[0] + (f64::from(percent) * 0.01 - 0.25) * reference.chord;
                place([x, reference.point[1], 0.0])
            };
            notes.points.extend(center.map(|c| (Point::Pressure, c)));
            notes.points.extend(r.neutral.map(|(percent, _)| (Point::Neutral, along(percent))));
            if r.request.settings.stability {
                notes.points.push((Point::Gravity, along(r.request.settings.cg)));
            }
        }
    }
    Some((out, notes))
}

/// How far the friction hovers over the wing, chords; the transition line has to clear it.
const SHEET_LIFT: f32 = 0.005;

/// Coloured panels on the mean surface. The colours are those of the pressure legend for the
/// upper minus the lower side, so suction that lifts has the colour of suction in both. Returns the scale's end.
fn sheet(r: &Report, beside: Option<&Report>, strips: &[Strip], palette: Palette, strength: f32, out: &mut Overlay) -> f32 {
    let Some(now) = &r.now else { return LOAD_RANGES[0] };
    let high = |r: &Report| {
        let mut sizes: Vec<f32> = r.now.iter().flat_map(|n| &n.panels).map(|p| p.dcp.abs() as f32).collect();
        sizes.sort_by(f32::total_cmp);
        sizes.get(sizes.len() * 9 / 10).copied().unwrap_or(0.0)
    };
    let high = high(r).max(beside.map_or(0.0, high));
    let range = LOAD_RANGES.into_iter().find(|r| *r >= high).unwrap_or(LOAD_RANGES[3]);
    out.sheet.reserve(now.panels.len() * 6);
    for (strip, panels) in strips.iter().zip(now.panels.chunks(r.rows)) {
        for (i, panel) in panels.iter().enumerate() {
            let x = [i, i + 1].map(|k| k as f32 / r.rows as f32);
            let c = field_color(palette, Field::Cp, -panel.dcp as f32 * 1.5 / range, 1.0).map(|c| f32::from(c) / 255.0);
            let grey = 0.36 * (c[0] + c[1] + c[2]) / 3.0;
            let color = c.map(|c| grey + (c - grey) * strength);
            // Lines only between panels: along the rim they would break up into dots.
            let rim = |on: bool, v: usize| if on { 0.5 } else { v as f32 };
            let corner = |s: usize, t: usize| SheetVertex {
                pos: strip.at(strip.edge[s], x[t], 0.0),
                uv: [rim(strip.edge[s] > 0.999, s), rim([0.0, 1.0].contains(&x[t]), t)],
                color,
            };
            let (a, b, c, d) = (corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1));
            out.sheet.extend([a, b, c, a, c, d]);
        }
    }
    range
}

/// Friction of the sections on both sides of the wing, just off its surface. Along the wind it
/// takes the upper half of a scale around zero, against it the lower one.
fn friction(r: &Report, strips: &[Strip], seen: &Seen, range: f32, strength: f32, out: &mut Overlay) -> bool {
    let (Some(values), Some(now)) = (&r.friction, &r.now) else { return false };
    let half = |k: usize| (now.strips[k].surface, now.strips[k].port);
    // At an edge between two strips the mean of both, so that the colours run on.
    let beyond = |k: usize, edge: f32| {
        [k.checked_sub(1), Some(k + 1)].into_iter().flatten().find(|n| {
            *n < strips.len() && half(*n) == half(k) && strips[*n].edge.iter().any(|e| (e - edge).abs() < 1e-5)
        })
    };
    for (k, strip) in strips.iter().enumerate() {
        let Some(own) = &values[k] else { continue };
        let ends = strip.edge.map(|e| beyond(k, e).and_then(|n| values[n].as_ref()).unwrap_or(own));
        for (i, side) in [(0, 1.0), (1, -1.0)] {
            let corner = |s: usize, t: usize| {
                let x = friction_x(t);
                let cf = 0.5 * (own[i][t] + ends[s][i][t]);
                let c = friction_color(seen.palette, cf, range).map(|c| f32::from(c) / 255.0);
                let grey = 0.36 * (c[0] + c[1] + c[2]) / 3.0;
                let skin = strip.at(strip.edge[s], x, side);
                // Away from the inside, around the nose too.
                let off = (skin - strip.at(strip.edge[s], x.max(0.08), 0.0)).normalize_or_zero() * SHEET_LIFT * seen.chord;
                SheetVertex { pos: skin + off, uv: [0.5; 2], color: c.map(|c| grey + (c - grey) * strength) }
            };
            for t in 1..FRICTION_POINTS {
                let (a, b, c, d) = (corner(0, t - 1), corner(1, t - 1), corner(1, t), corner(0, t));
                out.sheet.extend([a, b, c, a, c, d]);
            }
        }
    }
    true
}

/// A curve over a base line with a faint fill between them.
fn ribbon(base: &[Vec3], curve: &[Vec3], color: Rgb, strength: f32, out: &mut Overlay) {
    let (low, high) = (ink(color, 0.03 * strength), ink(color, 0.17 * strength));
    for (b, c) in base.windows(2).zip(curve.windows(2)) {
        let v = |pos: Vec3, color: [f32; 4]| InkVertex { pos, color };
        out.fill.extend([v(b[0], low), v(b[1], low), v(c[1], high), v(b[0], low), v(c[1], high), v(c[0], high)]);
        out.strokes.push(Stroke { from: c[0], to: c[1], color: ink(color, 0.95 * strength), width: 1.6, head: false });
    }
}

/// Height of the largest load over a blade, in radii.
const BLADE_LOAD_HEIGHT: f32 = 0.22;

/// The thrust along every blade as a strip that stands on it, red where the section is stalled.
/// `world` is the rotor without the turning of its blades.
pub(crate) fn blade_loads(r: &RotorReport, world: Mat4, radius: f32, turned: f32, out: &mut Overlay) {
    let p = &r.job.params;
    let (axis, first) = (world.transform_vector3(p.axis()).normalize_or_zero(), world.transform_vector3(p.first_blade()).normalize_or_zero());
    let aft = Vec3::X.reject_from(axis).try_normalize().unwrap_or(first);
    let blades = r.rotor.blades;
    let lines: Vec<(Vec3, Vec<BladePoint>)> = (0..blades)
        .map(|i| {
            let along = Mat4::from_axis_angle(axis, turned + std::f32::consts::TAU * i as f32 / blades as f32).transform_vector3(first);
            let azimuth = along.dot(axis.cross(aft)).atan2(along.dot(aft)).to_degrees();
            (along, r.along_blade(f64::from(azimuth)))
        })
        .collect();
    let most = lines.iter().flat_map(|l| &l.1).map(|p| p.thrust.abs()).fold(1e-9, f64::max);
    let hub = world.w_axis.truncate();
    for (along, points) in lines {
        let at = |p: &BladePoint| {
            let foot = hub + along * (p.r as f32 * radius);
            (foot, foot + axis * (p.thrust / most) as f32 * BLADE_LOAD_HEIGHT * radius)
        };
        for w in points.windows(2) {
            let color = if w[0].stalled || w[1].stalled { colours::STALLED } else { colours::LATTICE_LIFT };
            ribbon(&[at(&w[0]).0, at(&w[1]).0], &[at(&w[0]).1, at(&w[1]).1], color, 1.0, out);
        }
    }
}

/// Indices of points about `gap` apart, always with room to the ends.
fn spaced(points: &[Vec3], gap: f32) -> Vec<usize> {
    let mut out: Vec<usize> = vec![];
    let mut last: Option<Vec3> = None;
    for (i, p) in points.iter().enumerate() {
        if last.is_none_or(|q| q.distance(*p) >= gap) {
            out.push(i);
            last = Some(*p);
        }
    }
    out
}

/// The largest of a few round factors that keeps `peak` below `limit`.
fn stretch(peak: f32, limit: f32) -> f32 {
    [100.0, 50.0, 20.0, 10.0, 5.0, 2.0].into_iter().find(|k| k * peak <= limit).unwrap_or(1.0)
}

/// Lift, induced and profile drag of every strip, times its chord over the mean chord.
fn loads(r: &Report, surfaces: &[std::ops::Range<usize>]) -> Vec<[f32; 3]> {
    let Some(now) = &r.now else { return vec![] };
    let mut loads: Vec<[f32; 3]> = now
        .strips
        .iter()
        .enumerate()
        .map(|(k, s)| {
            // From the circulation, which is what the induced drag of the airplane is made of. The
            // `cl` of the last, very narrow strip also holds the pull on the edge of the tip.
            let load = 2.0 * now.panels[(k + 1) * r.rows - 1].circulation / (now.flight.speed * r.plane.reference.chord);
            let profile = s.cd * s.chord / r.plane.reference.chord;
            [load, load * s.alpha_i.to_radians().tan(), profile].map(|v| v as f32)
        })
        .collect();
    // For the same reason that strip is given the profile drag of a section it does not have.
    for range in surfaces.iter().filter(|s| s.len() > 3) {
        for (end, next) in [(range.start, range.start + 1), (range.end - 1, range.end - 2)] {
            if r.edges[end].iter().any(|e| *e > 0.999) {
                loads[end][2] = loads[next][2];
            }
        }
    }
    loads
}

/// Lift above the wing, induced and on top of it profile drag behind it. Returns the peaks.
fn span_loads(r: &Report, beside: Option<&Report>, strips: &[Strip], surfaces: &[std::ops::Range<usize>], chord: f32, strength: f32, out: &mut Overlay) -> [f32; 3] {
    let loads = loads(r, surfaces);
    let peak = |i: usize| loads.iter().map(|l| l[i]).fold(0.0f32, |a, b| if b.abs() > a.abs() { b } else { a });
    let whole = |loads: &[[f32; 3]]| loads.iter().map(|l| l[1].abs() + l[2]).fold(0.0, f32::max);
    let whole = whole(&loads).max(beside.map_or(0.0, |b| whole(&self::loads(b, &self::surfaces(b)))));
    let (up, back) = (LIFT_HEIGHT * chord, stretch(whole, 1.2) * chord);
    for range in surfaces {
        let (first, last) = (range.start, range.end - 1);
        // (strip, place, share of the load): nothing is carried at a free end.
        let mut stops = vec![(first, strips[first].edge[0], f32::from(strips[first].edge[0] < 0.5))];
        stops.extend(range.clone().map(|k| (k, strips[k].mid, 1.0)));
        stops.push((last, strips[last].edge[1], 0.0));
        let along = |x: f32| -> Vec<Vec3> { stops.iter().map(|(k, share, _)| strips[*k].at(*share, x, 0.0)).collect() };
        let (quarter, rear) = (along(0.25), along(1.0));
        let raised: Vec<Vec3> =
            stops.iter().zip(&quarter).map(|((k, _, f), p)| *p + strips[*k].up() * loads[*k][0] * f * up).collect();
        let shifted = |n: usize| -> Vec<Vec3> {
            let sum = |k: usize| loads[k][1..=n].iter().sum::<f32>();
            stops.iter().zip(&rear).map(|((k, _, f), p)| *p + Vec3::X * sum(*k) * f * back).collect()
        };
        let (induced, both) = (shifted(1), shifted(2));
        ribbon(&quarter, &raised, colours::LATTICE_LIFT, strength, out);
        ribbon(&rear, &induced, colours::LATTICE_INDUCED, strength, out);
        ribbon(&induced, &both, colours::LATTICE_PROFILE, strength, out);
        for (base, curve, color) in [
            (&quarter, &raised, colours::LATTICE_LIFT),
            (&rear, &induced, colours::LATTICE_INDUCED),
            (&induced, &both, colours::LATTICE_PROFILE),
        ] {
            for i in spaced(base, 0.16 * chord) {
                let color = ink(color, 0.30 * strength);
                out.strokes.push(Stroke { from: base[i], to: curve[i], color, width: 1.0, head: false });
            }
        }
    }
    [peak(0), peak(1), peak(2)]
}

/// Arrows in the wake, clear of the wing in front of them, along the velocity that the wake induces. Returns the largest angle.
fn downwash(r: &Report, strips: &[Strip], surfaces: &[std::ops::Range<usize>], chord: f32, strength: f32, out: &mut Overlay) -> f32 {
    let Some(now) = &r.now else { return 0.0 };
    let slope = |k: usize| now.strips[k].alpha_i.to_radians().tan() as f32;
    let largest = (0..strips.len()).max_by(|a, b| slope(*a).abs().total_cmp(&slope(*b).abs()));
    let length = largest.map_or(1.0, |k| stretch(slope(k).abs(), 0.45)) * chord;
    for range in surfaces {
        let from: Vec<Vec3> =
            range.clone().map(|k| strips[k].at(strips[k].mid, 1.0, 0.0) + Vec3::X * 0.9 * chord).collect();
        let to: Vec<Vec3> =
            range.clone().zip(&from).map(|(k, p)| *p - strips[k].up() * slope(k) * length).collect();
        for i in spaced(&from, 0.14 * chord) {
            let color = ink(colours::LATTICE_DOWNWASH, 0.9 * strength);
            out.strokes.push(Stroke { from: from[i], to: to[i], color, width: 1.3, head: true });
        }
        for w in from.windows(2).chain(to.windows(2)) {
            let color = ink(colours::LATTICE_DOWNWASH, 0.35 * strength);
            out.strokes.push(Stroke { from: w[0], to: w[1], color, width: 1.0, head: false });
        }
    }
    largest.map_or(0.0, |k| now.strips[k].alpha_i as f32)
}

/// Where the boundary layer turns turbulent: a full line on top, a broken one below.
fn transition(r: &Report, strips: &[Strip], surfaces: &[std::ops::Range<usize>], chord: f32, strength: f32, out: &mut Overlay) {
    let Some(now) = &r.now else { return };
    let color = ink(colours::LATTICE_TRANSITION, 0.95 * strength);
    for range in surfaces {
        for (i, side) in [(0, 1.0), (1, -1.0)] {
            // At the trailing edge there is none: the flow stays laminar.
            let turns = |k: usize| now.strips[k].xtr[i] < 0.995;
            let line: Vec<Option<Vec3>> = range
                .clone()
                .map(|k| {
                    let (s, x) = (&strips[k], now.strips[k].xtr[i].clamp(0.0, 1.0) as f32);
                    let skin = s.at(s.mid, x, side);
                    turns(k).then(|| skin + (skin - s.at(s.mid, x, 0.0)).normalize_or_zero() * (SHEET_LIFT + 0.002) * chord)
                })
                .collect();
            for w in line.windows(2) {
                let (Some(a), Some(b)) = (w[0], w[1]) else { continue };
                let dashes = if side > 0.0 { 1 } else { ((a.distance(b) / (0.05 * chord)).round() as usize).max(1) };
                for d in 0..dashes {
                    let part = |t: f32| a.lerp(b, (d as f32 + t) / dashes as f32);
                    let end = if side > 0.0 { 1.0 } else { 0.55 };
                    out.strokes.push(Stroke { from: part(0.0), to: part(end), color, width: 1.6, head: false });
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::wing::{Request, Settings, report_for};
    use k3d_geom::{presets, profile::Profile, scene::Pose, types::Sdf, wing::Break};

    struct Model {
        scene: Arc<Scene>,
        parts: Vec<Part>,
        alpha: f32,
        beta: f32,
        palette: Palette,
    }

    impl Model {
        fn new(scene: Scene, alpha: f32, beta: f32) -> Self {
            let blank = Arc::new(Sdf { dims: [1; 3], origin: Vec3::ZERO, vox: 1.0, band: 1.0, data: vec![1.0] });
            let pieces = scene.objects.iter().enumerate().flat_map(|(i, o)| o.build_meshes().into_iter().map(move |p| (i, p)));
            let parts = pieces
                .map(|(object, p)| Part { name: p.name, object, mesh: Arc::new(p.mesh), sdf: blank.clone(), color: [1.0; 3], own_colors: false })
                .collect();
            Model { scene: Arc::new(scene), parts, alpha, beta, palette: Palette::Classic }
        }

        fn report(&self) -> Arc<Report> {
            let q = Request {
                scene: self.scene.clone(), playhead: 0.0, alpha: self.alpha, beta: self.beta, settings: Settings::at_re(1e6),
            };
            Arc::new(report_for(q).unwrap())
        }

        fn world(&self) -> Vec<Mat4> {
            self.scene.transforms(0.0, self.alpha, self.beta, self.scene.pivot())
        }

        fn follow(&self, view: &mut LatticeView, layers: Lattice) -> Option<Option<Overlay>> {
            view.re = Settings::at_re(1e6).re();
            view.follow(&Seen {
                scene: &self.scene,
                parts: &self.parts,
                world: &self.world(),
                visible: &vec![true; self.parts.len()],
                layers,
                palette: self.palette,
                alpha: self.alpha,
                beta: self.beta,
                playhead: 0.0,
                pivot: self.scene.pivot(),
                chord: self.scene.reference().chord,
                overridden: false,
            })
        }

        /// Distance from the drawn surface of one object.
        fn distance(&self, object: usize, p: Vec3) -> f32 {
            let world = self.world();
            let own = self.parts.iter().zip(&world).filter(|(part, _)| part.object == object);
            own.flat_map(|(part, m)| part.mesh.tri.iter().map(|t| part.mesh.corners(t).map(|c| m.transform_point3(c))))
                .map(|t| to_triangle(p, t))
                .fold(f32::MAX, f32::min)
        }
    }

    fn to_triangle(p: Vec3, [a, b, c]: [Vec3; 3]) -> f32 {
        let edge = |a: Vec3, b: Vec3| {
            let d = b - a;
            p.distance(a + d * ((p - a).dot(d) / d.length_squared().max(1e-20)).clamp(0.0, 1.0))
        };
        let n = (b - a).cross(c - a).normalize_or_zero();
        let inside = [(a, b), (b, c), (c, a)].iter().all(|(a, b)| (*b - *a).cross(p - *a).dot(n) >= 0.0);
        let rim = edge(a, b).min(edge(b, c)).min(edge(c, a));
        if inside && n != Vec3::ZERO { rim.min((p - a).dot(n).abs()) } else { rim }
    }

    /// Everything at once: sweep, taper, twist, dihedral, winglet, a deflected flap, a moved,
    /// tilted and scaled object.
    fn bent(winglet: f32) -> Scene {
        let mut scene = presets::get("wing").unwrap();
        let o = &mut scene.objects[0];
        let Shape::Wing(p) = &mut o.shape else { panic!() };
        (p.sweep_deg, p.taper, p.twist_deg, p.dihedral_deg, p.winglet) = (30.0, 0.5, -4.0, 6.0, winglet);
        p.tip = Some(Profile::Naca("0010".into()));
        o.ctl = vec![12.0, 8.0];
        o.base = Pose { pos: Vec3::new(0.3, 0.2, 0.4), rot: Vec3::new(0.0, 0.0, -3.0), scale: 1.2 };
        scene
    }

    const LOADS: Lattice =
        Lattice { loads: true, forces: false, span: false, downwash: false, transition: false, points: false, friction: false };

    #[test]
    fn panels_lie_in_the_wing_at_every_attitude() {
        for (winglet, alpha, beta, cranked) in [(0.0, 0.0, 0.0, false), (0.0, 12.0, 6.0, false), (0.5, 7.0, -8.0, false), (0.3, 6.0, 5.0, true)] {
            let mut scene = bent(winglet);
            if let (true, Shape::Wing(p)) = (cranked, &mut scene.objects[0].shape) {
                let first = Break { at: 0.3, chord: 0.75, sweep_deg: 10.0, dihedral_deg: 15.0, twist_deg: 1.0, section: Some(Profile::Naca("4412".into())) };
                p.breaks = vec![first, Break { at: 0.75, chord: 0.7, sweep_deg: 40.0, ..Default::default() }];
            }
            let model = Model::new(scene, alpha, beta);
            let r = model.report();
            let mut view = LatticeView { report: Some(r.clone()), ..Default::default() };
            let sheet = model.follow(&mut view, LOADS).unwrap().unwrap().sheet;
            let panels = &r.now.as_ref().unwrap().panels;
            assert_eq!(sheet.len(), panels.len() * 6);
            let turn = attitude(alpha, beta, model.scene.pivot());
            let mut worst = [0.0f32; 3];
            for (i, (drawn, panel)) in sheet.chunks(6).zip(panels).enumerate() {
                let (row, strip) = (i % r.rows, i / r.rows);
                // Leading port, leading starboard, trailing starboard, trailing port.
                let corners = [0, 1, 2, 5].map(|k| drawn[k].pos);
                for (k, at) in corners.iter().enumerate() {
                    let nose = row == 0 && k < 2;
                    let tail = row + 1 == r.rows && k >= 2;
                    let off = model.distance(0, *at);
                    let which = usize::from(!(nose || tail));
                    worst[which] = worst[which].max(off);
                    // The lattice itself is flat and leaves the flaps where they were.
                    let lattice = turn.transform_point3(r.to_scene(panel.corners[k]));
                    if nose || tail && model.scene.objects[0].ctl.iter().all(|c| *c == 0.0) {
                        let gap = at.distance(lattice);
                        assert!(gap < 0.045, "strip {strip} corner {k}: {gap} from the lattice");
                        worst[2] = worst[2].max(gap);
                    }
                }
            }
            println!("winglet {winglet} alpha {alpha} beta {beta} cranked {cranked}: rim {:.4}, inside {:.4}, lattice {:.4}", worst[0], worst[1], worst[2]);
            // The rim is on the surface, the rest no deeper than half the thickest section.
            // Twist that changes quickly bends the lines that the loft draws straight from ring to ring.
            assert!(worst[0] < if cranked { 0.008 } else { 0.006 } && worst[1] < 0.075, "{worst:?}");
        }
    }

    #[test]
    fn the_sheet_has_the_colours_of_the_palette() {
        let mut model = Model::new(presets::get("wing").unwrap(), 5.0, 0.0);
        let mut view = LatticeView { report: Some(model.report()), ..Default::default() };
        let mut sheets = Palette::ALL.map(|palette| {
            model.palette = palette;
            let sheet = model.follow(&mut view, LOADS).expect("a new palette is a new picture").unwrap().sheet;
            let range = view.notes.load_range.unwrap();
            let panels = &view.report.as_ref().unwrap().now.as_ref().unwrap().panels;
            for (drawn, panel) in sheet.chunks(6).zip(panels) {
                let legend = field_color(palette, Field::Cp, -panel.dcp as f32 * 1.5 / range, 1.0);
                assert!((0..3).all(|c| (drawn[0].color[c] - f32::from(legend[c]) / 255.0).abs() < 1e-5));
            }
            sheet.iter().map(|v| v.color.map(f32::to_bits)).collect::<Vec<_>>()
        });
        sheets.sort();
        assert!(sheets[0] != sheets[1] && sheets[1] != sheets[2]);
    }

    #[test]
    fn friction_lies_on_the_surface() {
        let model = Model::new(bent(0.5), 5.0, 0.0);
        let q = Request {
            scene: model.scene.clone(), playhead: 0.0, alpha: 5.0, beta: 0.0, settings: Settings { friction: true, ..Settings::at_re(1e6) },
        };
        let on = Lattice { friction: true, loads: true, ..Default::default() };
        // A report without friction, then one with it.
        let mut view = LatticeView { report: Some(model.report()), ..Default::default() };
        let o = model.follow(&mut view, on).unwrap().unwrap();
        assert!(o.sheet.is_empty() && o.glass.is_empty() && view.notes.friction_range.is_none());
        view.report = Some(Arc::new(report_for(q).unwrap()));
        let o = model.follow(&mut view, on).unwrap().unwrap();
        assert!(view.notes.friction_range.is_some() && view.notes.transition && view.notes.load_range.is_none());
        assert!(o.sheet.len() > 20_000, "{}", o.sheet.len());
        let worst = o.sheet.iter().step_by(97).map(|v| model.distance(0, v.pos)).fold(0.0, f32::max);
        println!("{} corners, {worst:.4} from the surface at most", o.sheet.len());
        assert!(worst < 0.012, "{worst}");
    }

    #[test]
    fn a_late_analysis_does_not_leave_the_wing() {
        let mut model = Model::new(bent(0.0), 3.0, 0.0);
        let mut view = LatticeView { report: Some(model.report()), ..Default::default() };
        assert!(model.follow(&mut view, Lattice::default()).is_none(), "nothing is drawn while all is off");
        let all = Lattice { loads: true, forces: true, span: true, downwash: true, transition: true, points: true, friction: false };
        let clock = Instant::now();
        model.follow(&mut view, all).unwrap().unwrap();
        println!("{:.3} ms", clock.elapsed().as_secs_f32() * 1e3);
        let clock = Instant::now();
        view.built = None;
        model.follow(&mut view, all).unwrap().unwrap();
        println!("again {:.3} ms", clock.elapsed().as_secs_f32() * 1e3);
        assert!(model.follow(&mut view, all).is_none(), "unchanged");
        assert!(view.notes.forces.is_some() && view.notes.points.len() == 2);

        // Turned, still with the old report: the same places as with the new one.
        model.alpha = 9.0;
        let late = model.follow(&mut view, all).unwrap().unwrap();
        let mut fresh = LatticeView { report: Some(model.report()), ..Default::default() };
        let new = model.follow(&mut fresh, all).unwrap().unwrap();
        assert!(late.sheet.iter().zip(&new.sheet).all(|(a, b)| a.pos == b.pos));
        view.late_since = Instant::now().checked_sub(PATIENCE * 2);
        model.follow(&mut view, all).unwrap().unwrap();
        assert_eq!(view.notes.trust, Trust::Late);

        // Another shape: on the new wing, without what belongs to the old airplane as a whole.
        let mut scene = bent(0.0);
        let Shape::Wing(p) = &mut scene.objects[0].shape else { panic!() };
        p.sweep_deg = 5.0;
        let other = Model::new(scene, 9.0, 0.0);
        let sheet = other.follow(&mut view, all).unwrap().unwrap().sheet;
        assert!(view.notes.forces.is_none() && view.notes.points.is_empty());
        assert!(sheet.iter().step_by(7).all(|v| other.distance(0, v.pos) < 0.075));

        // No wing any more.
        let car = Model::new(presets::get("car").unwrap(), 0.0, 0.0);
        assert!(car.follow(&mut view, all).unwrap().is_none());
        assert!(car.follow(&mut view, all).is_none() && view.notes.span_peaks.is_none());
    }

    #[test]
    fn the_curves_add_up_to_the_coefficients() {
        let r = Model::new(presets::get("winglet").unwrap(), 5.0, 0.0).report();
        let now = r.now.as_ref().unwrap();
        let q = now.flight.speed * r.plane.reference.area;
        let (mut lift, mut induced) = (0.0, 0.0);
        for (k, s) in now.strips.iter().enumerate() {
            let load = 2.0 * now.panels[(k + 1) * r.rows - 1].circulation * s.width / q;
            lift += load * s.normal[1];
            induced += load * s.alpha_i.to_radians().tan();
        }
        println!("{lift} {} / {induced} {}", now.coef.cl, now.coef.cdi);
        assert!((lift / now.coef.cl - 1.0).abs() < 0.03 && (induced / now.coef.cdi - 1.0).abs() < 1e-6);
    }

    #[test]
    fn wind_and_force_have_the_directions_of_the_scene() {
        let mut scene = presets::get("airliner").unwrap();
        scene.objects.retain(|o| matches!(o.shape, Shape::Wing(_)));
        let model = Model::new(scene, 4.0, 10.0);
        let r = model.report();
        let now = r.now.as_ref().unwrap();
        let turn = attitude(4.0, 10.0, Vec3::ZERO);
        let (sa, ca) = now.flight.alpha.to_radians().sin_cos();
        let (sb, cb) = now.flight.beta.to_radians().sin_cos();
        let wind = turn.transform_vector3(Vec3::from([ca * cb, sa * cb, -sb].map(|v| v as f32)));
        assert!(wind.distance(Vec3::X) < 1e-5, "{wind}");
        // The nose points toward +z, so the wind presses the fin toward +z as well.
        let force = turn.transform_vector3(Vec3::from(now.force.map(|v| v as f32)));
        assert!(force.y > 0.0 && force.z > 0.0, "{force}");
        let x = now.derived(&r.plane).x_cp.unwrap();
        let cp = now.center_of_pressure(&r.plane).unwrap();
        assert!((cp[0] - x).abs() < 0.03 * r.plane.reference.chord, "{cp:?} {x}");
    }
}
