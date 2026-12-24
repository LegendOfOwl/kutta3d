//! Classical analysis of the wings in the scene: section polars from a coupled panel and
//! boundary-layer method, the airplane from a vortex lattice, the wing alone from a nonlinear
//! lifting line. Takes about a second, so it runs on its own thread and follows every edit.

use k3d_aero::{
    foil::{self, Conditions, Foil, Point, Polar, Solution},
    wing::{self, Airplane, ControlRange, Flight, Kind, LineResult, Mass, Options, Reference, Sections, Stability, Station, Surface, Trim, VlmResult},
};
use k3d_geom::{
    profile::{self, Profile},
    scene::{Object, Scene, Shape},
    wing::{WingParams, stations},
};
use crate::i18n::Lang;
use glam::{Mat4, Vec3};
use std::sync::{Arc, mpsc};

/// Angles of the wing polar.
pub const ALPHAS: std::ops::RangeInclusive<i32> = -6..=18;
/// Reynolds numbers of the section polars, as shares of the range that the wing covers.
const RE_POINTS: usize = 5;
/// Air at sea level.
pub const AIR_DENSITY: f32 = 1.225;
pub const AIR_VISCOSITY: f32 = 1.5e-5;

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Settings {
    pub ncrit: f32,
    /// Forced transition, x/c on both sides; 1 = free.
    pub trip: f32,
    /// Mean chord and speed of the real airplane. They give its Reynolds number, at which
    /// everything here is calculated; the tunnel of the flow simulation has its own.
    pub chord_m: f32,
    pub speed: f32,
    pub stability: bool,
    pub mass: f32,
    /// Centre of gravity behind the leading edge of the mean chord, per cent of it.
    pub cg: f32,
    /// Also solve the sections of the wing for the friction on both sides.
    pub friction: bool,
}

impl Default for Settings {
    fn default() -> Self {
        // A model airplane at the Reynolds number at which the tunnel starts.
        Settings { ncrit: 9.0, trip: 1.0, chord_m: 0.15, speed: 10.0, stability: false, mass: 0.3, cg: 25.0, friction: false }
    }
}

impl Settings {
    /// Reynolds number of the real airplane on its mean chord.
    pub fn re(&self) -> f32 {
        self.speed * self.chord_m / AIR_VISCOSITY
    }

    #[cfg(test)]
    pub fn at_re(re: f32) -> Self {
        Settings { chord_m: 1.0, speed: re * AIR_VISCOSITY, ..Default::default() }
    }
}

/// Kept curves beside the present ones; more could not be told apart.
pub const MOST_KEPT: usize = 4;

/// Whether two Reynolds numbers are the same for a reader.
pub fn same_re(a: f32, b: f32) -> bool {
    (a / b.max(1e-3) - 1.0).abs() < 0.005
}

#[derive(Clone, PartialEq)]
pub struct Request {
    pub scene: Arc<Scene>,
    pub playhead: f32,
    pub alpha: f32,
    pub beta: f32,
    pub settings: Settings,
}

/// Why there are no results.
#[derive(Clone, Debug, PartialEq)]
pub enum Problem {
    NoWing,
    /// Name of the section, and the Reynolds numbers tried.
    Section(String, [f64; 2]),
    Other(String),
}

impl From<String> for Problem {
    fn from(e: String) -> Self {
        Problem::Other(e)
    }
}

/// Why there is no balanced level flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TrimProblem {
    NotFound,
    /// The wing would have to fly beyond its first stall, where the method knows nothing.
    Stalled { alpha: f32, cl: f32, elevator: bool },
}

pub struct SectionReport {
    pub name: String,
    pub foil: Foil,
    pub polars: Vec<Polar>,
}

impl SectionReport {
    /// Drawn or imported: its label has a sign that other programs may not know.
    pub fn foil_is_custom(&self) -> bool {
        !self.name.is_ascii()
    }
}

/// Places along the chord at which the friction of a strip is known, close together at both ends.
pub const FRICTION_POINTS: usize = 49;

pub fn friction_x(i: usize) -> f32 {
    0.5 * (1.0 - (std::f32::consts::PI * i as f32 / (FRICTION_POINTS - 1) as f32).cos())
}

/// Cf at `friction_x` on the upper and the lower side, below zero where it points upstream.
pub type Friction = [[f32; FRICTION_POINTS]; 2];

pub struct Report {
    pub request: Request,
    /// The different sections of the main wing, from the root outward.
    pub sections: Vec<SectionReport>,
    /// Root section at the present angle of attack.
    pub detail: Option<Solution>,
    pub plane: Airplane,
    pub polar: Vec<VlmResult>,
    /// Main wing alone, with stall.
    pub line: Vec<LineResult>,
    pub now: Option<VlmResult>,
    /// Friction of every strip of `now`, with `Settings::friction`. None where the section has no
    /// attached solution at the lift asked for.
    pub friction: Option<Vec<Option<Friction>>>,
    /// Neutral point behind the leading edge of the mean chord and static margin, per cent of it.
    pub neutral: Option<(f32, f32)>,
    pub stability: Option<Result<(Trim, Stability), TrimProblem>>,
    /// Angle at which the first part of a surface asks for more lift than its section can give.
    pub first_stall: Option<f32>,
    /// Scene object of every surface.
    pub objects: Vec<usize>,
    /// Panels along the chord, and the edges of every strip as shares of the way from root to tip.
    pub rows: usize,
    pub edges: Vec<[f32; 2]>,
    /// Metres per scene unit, and the plane of symmetry in metres.
    scale: f64,
    middle: f64,
    /// A wing is not symmetric about that plane, but was treated as if it were.
    pub tilted: bool,
    /// The scene has bodies that this method leaves out.
    pub ignores_bodies: bool,
    pub milliseconds: f32,
}

/// Whether more than a sliver of the wing asks for more lift than its section can give. The
/// outermost strips are very narrow and carry the pull on the edge of the tip, so on a swept wing
/// their `cl` passes every limit long before anything stalls.
fn stalls(r: &VlmResult) -> bool {
    let area = |s: &wing::Strip| s.width * s.chord;
    let beyond: f64 = r.strips.iter().filter(|s| s.beyond_clmax).map(area).sum();
    beyond > 0.02 * r.strips.iter().map(area).sum::<f64>()
}

impl Report {
    /// Some strip asks for more lift than its section can give, so the numbers mean little.
    pub fn is_stalled(&self) -> bool {
        self.first_stall.is_some_and(|a| self.request.alpha >= a)
            || self.now.as_ref().is_some_and(stalls)
    }

    /// The polar up to the first stalled strip. Beyond it the lattice knows nothing of the loss of
    /// lift.
    pub fn attached(&self) -> impl Iterator<Item = &VlmResult> {
        self.polar.iter().filter(|p| self.first_stall.is_none_or(|a| p.flight.alpha as f32 <= a))
    }

    /// Sections, span, panels and Reynolds number: enough to tell kept curves apart.
    pub fn title(&self, l: Lang) -> String {
        let name = |s: &SectionReport| if s.foil_is_custom() { l.t("özel kesit", "own section").to_string() } else { s.name.clone() };
        let sections: Vec<String> = match &self.sections[..] {
            [first, .., last] if self.sections.len() > 2 => vec![name(first), "…".into(), name(last)],
            all => all.iter().map(name).collect(),
        };
        let span = l.digits(format!("{:.2} m", self.plane.reference.span));
        let panels = 1 + self.plane.surfaces[0].stations.iter().filter(|s| s.kink).count();
        let panels = if panels > 1 { format!(", {panels} {}", l.t("bölüm", "panels")) } else { String::new() };
        format!("{}, {span}{panels}, Re {}", sections.join(" / "), l.short_re(self.request.settings.re()))
    }

    /// A point of the airplane, before turning to the wind, in the scene.
    pub fn to_scene(&self, p: [f64; 3]) -> Vec3 {
        Vec3::from([p[0], p[1], p[2] + self.middle].map(|v| (v / self.scale) as f32))
    }
}

/// Section polars of one surface at several Reynolds numbers, for each of the sections that are given.
/// Between them the wing blends its outline, and this the polars.
struct Table {
    places: Vec<(f64, Arc<Vec<Polar>>)>,
}

/// The two places around `eta`, and the share of the outer one.
fn around<T>(places: &[(f64, T)], eta: f64) -> (&T, &T, f64) {
    let k = places.partition_point(|p| p.0 < eta).clamp(1, places.len() - 1);
    let (a, b) = (&places[k - 1], &places[k]);
    (&a.1, &b.1, ((eta - a.0) / (b.0 - a.0)).clamp(0.0, 1.0))
}

fn mix(a: &Point, b: &Point, t: f64) -> Point {
    let m = |x: f64, y: f64| x + (y - x) * t;
    Point {
        alpha: m(a.alpha, b.alpha),
        cl: m(a.cl, b.cl),
        cd: m(a.cd, b.cd),
        cdp: m(a.cdp, b.cdp),
        cm: m(a.cm, b.cm),
        xtr: [m(a.xtr[0], b.xtr[0]), m(a.xtr[1], b.xtr[1])],
        cp_min: m(a.cp_min, b.cp_min),
    }
}

/// Between two neighbouring angles of a polar; gaps of a few degrees are bridged.
fn at_angle(polar: &Polar, alpha: f64) -> Option<Point> {
    let p = &polar.points;
    let i = p.partition_point(|q| q.alpha < alpha);
    if i < p.len() && p[i].alpha == alpha {
        return Some(p[i]);
    }
    let (a, b) = (p.get(i.checked_sub(1)?)?, p.get(i)?);
    (b.alpha - a.alpha <= 3.0).then(|| mix(a, b, (alpha - a.alpha) / (b.alpha - a.alpha)))
}

impl Sections for Table {
    fn at(&self, eta: f64, re: f64, alpha: f64) -> Option<Point> {
        let end = |polars: &[Polar]| {
            let i = polars.partition_point(|p| p.conditions.re < re).clamp(1, polars.len().max(2) - 1);
            let (a, b) = (polars.get(i - 1)?, polars.get(i).or(polars.last())?);
            let (ra, rb) = (a.conditions.re.ln(), b.conditions.re.ln());
            let t = if rb > ra { ((re.ln() - ra) / (rb - ra)).clamp(0.0, 1.0) } else { 0.0 };
            match (at_angle(a, alpha), at_angle(b, alpha)) {
                (Some(p), Some(q)) => Some(mix(&p, &q, t)),
                // Beyond the end of one polar the nearer one decides.
                (Some(p), None) if t < 0.5 => Some(p),
                (None, Some(q)) if t >= 0.5 => Some(q),
                _ => None,
            }
        };
        let (inner, outer, share) = around(&self.places, eta);
        match (end(inner), end(outer)) {
            (Some(a), Some(b)) => Some(mix(&a, &b, share)),
            (Some(a), None) if share < 0.5 => Some(a),
            (None, Some(b)) if share >= 0.5 => Some(b),
            _ => None,
        }
    }
}

pub fn outline(profile: &Profile) -> Vec<[f64; 2]> {
    let points = match profile {
        Profile::Naca(_) => profile.outline(),
        // Its trailing edge may be blunt, and its last point far from it.
        Profile::Custom(_) => profile::open_path(profile),
    };
    points.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect()
}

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

struct Lifting<'a> {
    object: usize,
    params: &'a WingParams,
    /// As `k3d_geom::wing::sections` gives them.
    sections: Vec<(f64, Profile)>,
    surface: Surface,
    area: f64,
}

/// Lifting surfaces of the scene in metres, x downstream, before turning to the wind.
fn surfaces(scene: &Scene, playhead: f32, scale: f64) -> Vec<Lifting<'_>> {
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
fn mass(s: &Settings, plane: &Airplane, lead: f64) -> Mass {
    let r = &plane.reference;
    let xs = || plane.surfaces.iter().flat_map(|s| s.stations.iter().flat_map(|t| [t.le[0], t.le[0] + t.chord]));
    let length = (xs().fold(f64::MIN, f64::max) - xs().fold(f64::MAX, f64::min)).max(r.chord);
    let m = f64::from(s.mass);
    let square = |k: f64, l: f64| m * (k * 0.5 * l).powi(2);
    let cg = [lead + f64::from(s.cg) * 0.01 * r.chord, r.point[1], 0.0];
    Mass { mass: m, cg, ixx: square(0.25, r.span), iyy: square(0.38, length), izz: square(0.39, 0.5 * (r.span + length)), ixz: 0.0 }
}

/// Enough for an airplane whose wing has a section at every break, and a few steps of undo.
const MOST_CACHED: usize = 32;

/// Kept between requests: section polars are the slow part and rarely change.
type Cache = Vec<((Profile, [u64; 3]), Arc<Vec<Polar>>)>;

fn cache_key(profile: &Profile, re: [f64; 2], s: &Settings) -> (Profile, [u64; 3]) {
    (profile.clone(), [re[0].to_bits(), re[1].to_bits(), (u64::from(s.ncrit.to_bits()) << 32) | u64::from(s.trip.to_bits())])
}

/// Calculate at the same time what several sections still need. Troubles are left to `section_polars`.
fn prepare_polars<'a>(cache: &mut Cache, wanted: impl Iterator<Item = (&'a Profile, [f64; 2])>, s: &Settings) {
    let mut missing: Vec<((Profile, [u64; 3]), [f64; 2])> = vec![];
    for (profile, re) in wanted {
        let key = cache_key(profile, re, s);
        if !cache.iter().any(|c| c.0 == key) && !missing.iter().any(|m| m.0 == key) {
            missing.push((key, re));
        }
    }
    let done: Vec<_> = std::thread::scope(|scope| {
        let work: Vec<_> = missing.iter().map(|(key, re)| scope.spawn(move || calculate_polars(&key.0, *re, s))).collect();
        work.into_iter().map(|w| w.join()).collect()
    });
    for ((key, _), polars) in missing.into_iter().zip(done) {
        if let Ok(Ok(polars)) = polars {
            cache.push((key, Arc::new(polars)));
        }
    }
}

fn section_polars(cache: &mut Cache, profile: &Profile, re: [f64; 2], s: &Settings) -> Result<Arc<Vec<Polar>>, Problem> {
    let key = cache_key(profile, re, s);
    if let Some(i) = cache.iter().position(|c| c.0 == key) {
        let hit = cache.remove(i);
        let polars = hit.1.clone();
        cache.push(hit);
        return Ok(polars);
    }
    let polars = Arc::new(calculate_polars(profile, re, s)?);
    cache.push((key, polars.clone()));
    if cache.len() > MOST_CACHED {
        cache.remove(0);
    }
    Ok(polars)
}

fn calculate_polars(profile: &Profile, re: [f64; 2], s: &Settings) -> Result<Vec<Polar>, Problem> {
    let foil = Foil::new(&outline(profile)).map_err(|_| Problem::Section(profile.label(), re))?;
    let conditions: Vec<Conditions> = (0..RE_POINTS)
        .map(|i| Conditions {
            re: (re[0].ln() + (re[1] / re[0]).ln() * i as f64 / (RE_POINTS - 1) as f64).exp(),
            ncrit: f64::from(s.ncrit),
            trip: [f64::from(s.trip); 2],
            ..Default::default()
        })
        .collect();
    let alphas: Vec<f64> = (-24..=40).map(|i| f64::from(i) * 0.5).collect();
    let polars = foil::polars(&foil, &conditions, &alphas);
    if polars.iter().all(|p| p.points.is_empty()) { Err(Problem::Section(profile.label(), re)) } else { Ok(polars) }
}

/// Friction on the outline of a section. Each side of the solution starts at the stagnation
/// point; the piece up to the nose lies on the other surface, and there the air runs upstream.
fn section_friction(s: &Solution) -> Friction {
    let nose = |side: &foil::Side| (0..side.x.len()).min_by(|a, b| side.x[*a].total_cmp(&side.x[*b])).unwrap_or(0);
    [0, 1].map(|k| {
        let (own, other) = (&s.sides[k], &s.sides[1 - k]);
        let front = (0..nose(other)).map(|i| (other.x[i], -other.cf[i]));
        let mut curve: Vec<(f64, f64)> = front.chain((nose(own)..own.x.len()).map(|i| (own.x[i], own.cf[i]))).collect();
        curve.sort_by(|a, b| a.0.total_cmp(&b.0));
        std::array::from_fn(|i| {
            let x = f64::from(friction_x(i));
            let j = curve.partition_point(|p| p.0 < x).clamp(1, curve.len().max(2) - 1);
            let (Some(a), Some(b)) = (curve.get(j - 1), curve.get(j)) else { return 0.0 };
            (a.1 + (b.1 - a.1) * ((x - a.0) / (b.0 - a.0).max(1e-9)).clamp(0.0, 1.0)) as f32
        })
    })
}

/// Sections solved per half of a surface; the strips between them are interpolated.
const FRICTION_STATIONS: usize = 9;

/// Friction of every strip from section solutions at its own Reynolds number and lift.
fn friction(parts: &[Lifting], now: &VlmResult, s: &Settings) -> Vec<Option<Friction>> {
    let foils: Vec<Vec<(f64, Option<Foil>)>> =
        parts.iter().map(|p| p.sections.iter().map(|(at, s)| (*at, Foil::new(&outline(s)).ok())).collect()).collect();
    let strips = &now.strips;
    // Runs of strips of one half, and in each the ones to solve.
    let mut runs: Vec<(std::ops::Range<usize>, Vec<usize>)> = vec![];
    for run in (0..strips.len()).collect::<Vec<_>>().chunk_by(|a, b| (strips[*a].surface, strips[*a].port) == (strips[*b].surface, strips[*b].port)) {
        let last = run.len() - 1;
        let mut picked: Vec<usize> = (0..FRICTION_STATIONS).map(|i| run[(i * last + (FRICTION_STATIONS - 1) / 2) / (FRICTION_STATIONS - 1)]).collect();
        picked.dedup();
        runs.push((run[0]..run[last] + 1, picked));
    }
    // Both halves of a wing in straight flight ask for the same.
    let key = |k: usize| (strips[k].surface, (strips[k].cl * 1e6).round() as i64, strips[k].re.round() as i64, (strips[k].eta * 1e6).round() as i64);
    let mut jobs: Vec<usize> = runs.iter().flat_map(|r| r.1.iter().copied()).collect();
    jobs.sort_by_key(|k| key(*k));
    jobs.dedup_by_key(|k| key(*k));
    let solve = |k: usize| -> Option<Friction> {
        let strip = &strips[k];
        let c = Conditions { re: strip.re, ncrit: f64::from(s.ncrit), trip: [f64::from(s.trip); 2], ..Default::default() };
        let at = |f: &Foil| foil::at_cl(f, strip.cl, &c).map(|s| section_friction(&s));
        let (inner, outer, share) = around(&foils[strip.surface], strip.eta);
        let own = &parts[strip.surface].sections;
        let same = own.windows(2).all(|w| w[0].1 == w[1].1);
        // A strip at the root needs no other section, one at the tip only that.
        match share {
            _ if same || share == 0.0 => at(inner.as_ref()?),
            1.0 => at(outer.as_ref()?),
            _ => Some(blend(&at(inner.as_ref()?)?, &at(outer.as_ref()?)?, share as f32)),
        }
    };
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(jobs.len().max(1));
    let solved: Vec<(usize, Option<Friction>)> = std::thread::scope(|scope| {
        let work: Vec<_> = (0..threads)
            .map(|t| {
                let (jobs, solve) = (&jobs, &solve);
                scope.spawn(move || jobs.iter().skip(t).step_by(threads).map(|k| (*k, solve(*k))).collect::<Vec<_>>())
            })
            .collect();
        work.into_iter().flat_map(|w| w.join().unwrap_or_default()).collect()
    });
    let find = |k: usize| solved.iter().find(|j| key(j.0) == key(k)).and_then(|j| j.1);
    let mut out = vec![None; strips.len()];
    for (run, picked) in runs {
        for k in run {
            let i = picked.partition_point(|p| *p <= k).clamp(1, picked.len().max(2) - 1);
            let (a, b) = (picked[i - 1], *picked.get(i).unwrap_or(&picked[i - 1]));
            let t = if b > a { (k - a) as f32 / (b - a) as f32 } else { 0.0 };
            out[k] = match (find(a), find(b)) {
                (Some(a), Some(b)) => Some(blend(&a, &b, t)),
                (Some(a), None) if t < 0.5 => Some(a),
                (None, Some(b)) if t >= 0.5 => Some(b),
                _ => None,
            };
        }
    }
    out
}

fn blend(a: &Friction, b: &Friction, t: f32) -> Friction {
    std::array::from_fn(|side| std::array::from_fn(|i| a[side][i] + (b[side][i] - a[side][i]) * t))
}

/// Round limits, so that a small edit finds the polars of the last one.
fn re_range(low: f64, high: f64) -> [f64; 2] {
    let step = 1.5f64.ln();
    let low = ((low.max(2e4) * 0.8).ln() / step).floor() * step;
    let high = ((high.max(2.5e4) * 1.2).ln() / step).ceil() * step;
    [low.exp(), high.max(low + step).exp()]
}

fn run(q: Request, cache: &mut Cache) -> Result<Report, Problem> {
    let clock = std::time::Instant::now();
    let r = q.scene.reference();
    if !r.is_wing {
        return Err(Problem::NoWing);
    }
    let s = &q.settings;
    let scale = f64::from(s.chord_m) / f64::from(r.chord.max(1e-6));
    let mut parts = surfaces(&q.scene, q.playhead, scale);
    // The lattice mirrors in z = 0, so a wing that was moved sideways is brought there.
    let middle = parts.first().filter(|p| p.surface.symmetric).map_or(0.0, |p| p.surface.stations[0].le[2]);
    parts.iter_mut().flat_map(|p| &mut p.surface.stations).for_each(|s| s.le[2] -= middle);
    let tilted = parts.iter().filter(|p| p.surface.symmetric).any(|p| {
        let rot = q.scene.objects[p.object].pose_at(q.playhead).0.rot;
        p.surface.stations[0].le[2].abs() > 1e-6 * scale || rot.x.abs() > 1e-3 || rot.y.abs() > 1e-3
    });
    let pivot = q.scene.pivot().to_array().map(|v| f64::from(v) * scale);
    let reference = Reference {
        area: f64::from(r.area) * scale * scale,
        chord: f64::from(s.chord_m),
        span: f64::from(r.span) * scale,
        point: [pivot[0], pivot[1], 0.0],
    };
    let mut plane = Airplane { surfaces: parts.iter().map(|p| p.surface.clone()).collect(), reference, mass: None };
    let nu = f64::from(AIR_VISCOSITY);
    // The scene turns the nose toward +z for positive sideslip; there the wind comes from -z.
    let base = Flight { alpha: f64::from(q.alpha), beta: f64::from(-q.beta), speed: f64::from(s.speed), nu, rho: f64::from(AIR_DENSITY), ..Default::default() };

    let mut tables = vec![];
    let mut sections = vec![];
    let range = |p: &Lifting| {
        let chords = || p.surface.stations.iter().map(|t| t.chord * base.speed / nu);
        re_range(chords().fold(f64::MAX, f64::min), chords().fold(0.0, f64::max))
    };
    prepare_polars(cache, parts.iter().flat_map(|p| p.sections.iter().map(move |(_, profile)| (profile, range(p)))), s);
    // The oldest go. One that this airplane still needs is calculated again, which is rare.
    let surplus = cache.len().saturating_sub(MOST_CACHED);
    cache.drain(..surplus);
    for (i, p) in parts.iter().enumerate() {
        let re = range(p);
        let places: Vec<_> = p.sections.iter().map(|(at, profile)| Ok((*at, section_polars(cache, profile, re, s)?))).collect::<Result<_, Problem>>()?;
        if i == 0 {
            for (k, ((_, profile), (_, polars))) in p.sections.iter().zip(&places).enumerate() {
                if !p.sections[..k].iter().any(|(_, earlier)| earlier == profile) {
                    sections.push(SectionReport { name: profile.label(), foil: Foil::new(&outline(profile))?, polars: polars.to_vec() });
                }
            }
        }
        tables.push(Table { places });
    }
    let sources: Vec<&dyn Sections> = tables.iter().map(|t| t as &dyn Sections).collect();
    let options = Options { wake_follows_flow: false, ..Default::default() };
    let alphas: Vec<f64> = ALPHAS.map(f64::from).collect();
    let straight = Flight { beta: 0.0, ..base };
    let polar = wing::polar(&plane, &sources, &straight, &wing::Analysis::FixedSpeed { alphas: alphas.clone() }, &options)?;
    let now = wing::vortex_lattice(&plane, &sources, &base, &options).ok();
    let lattice = wing::Lattice::new(&plane, &options)?;
    let (rows, edges) = (lattice.rows(), lattice.strip_edges().iter().map(|e| e.map(|v| v as f32)).collect());
    drop(lattice);
    let main = &plane.surfaces[0];
    let line = if main.symmetric && main.stations[0].le[2].abs() < 1e-6 {
        // Without its winglet, which a lifting line cannot carry.
        let mut alone = plane.clone();
        alone.surfaces.truncate(1);
        alone.surfaces[0].stations.truncate(stations(parts[0].params).wing);
        alphas.iter().filter_map(|&alpha| wing::lifting_line(&alone, sources[0], &Flight { alpha, ..straight }).ok()).collect()
    } else {
        vec![]
    };
    let first_stall = polar
        .iter()
        .filter(|p| p.flight.alpha >= 0.0)
        .find(|p| stalls(p))
        .map(|p| p.flight.alpha as f32);
    // The mean chord starts a quarter ahead of the pivot.
    let lead = reference.point[0] - 0.25 * reference.chord;
    let percent = |x: f64| ((x - lead) / reference.chord * 100.0) as f32;
    let neutral = wing::neutral_point(&plane, &straight, &options).ok().map(|(x, _)| (percent(x), percent(x) - s.cg));
    let stability = s.stability.then(|| {
        plane.mass = Some(mass(s, &plane, lead));
        balance(&plane, &sources, &straight, &options, first_stall)
    });
    let conditions = Conditions { re: f64::from(s.re()), ncrit: f64::from(s.ncrit), trip: [f64::from(s.trip); 2], ..Default::default() };
    let detail = sections.first().and_then(|r| foil::solve(&r.foil, f64::from(q.alpha), &conditions));
    let friction = now.as_ref().filter(|_| s.friction).map(|now| friction(&parts, now, s));
    let ignores_bodies = q.scene.objects.iter().any(|o| o.visible && !matches!(o.shape, Shape::Wing(_)));
    let objects = parts.iter().map(|p| p.object).collect();
    let milliseconds = clock.elapsed().as_secs_f32() * 1e3;
    Ok(Report {
        request: q, sections, detail, plane, polar, line, now, friction, neutral, stability, first_stall, objects, rows, edges, scale, middle,
        tilted, ignores_bodies, milliseconds,
    })
}

#[cfg(test)]
pub fn report_for(q: Request) -> Result<Report, Problem> {
    static POLARS: std::sync::Mutex<Cache> = std::sync::Mutex::new(Cache::new());
    run(q, &mut POLARS.lock().unwrap_or_else(|e| e.into_inner()))
}

/// Level flight, with the elevator if there is one, and the modes about it.
fn balance(plane: &Airplane, sections: &[&dyn Sections], base: &Flight, o: &Options, first_stall: Option<f32>) -> Result<(Trim, Stability), TrimProblem> {
    let elevator = plane
        .surfaces
        .iter()
        .enumerate()
        .filter(|(_, s)| s.kind == Kind::Tail)
        .find_map(|(i, s)| s.control.iter().position(|c| !c.anti).map(|k| (i, k)));
    let start = Flight { alpha: 3.0, ..*base };
    let trim = wing::trim(plane, sections, &start, elevator, o).map_err(|_| TrimProblem::NotFound)?;
    let alpha = trim.flight.alpha as f32;
    if first_stall.is_some_and(|a| alpha >= a) || stalls(&trim.result) {
        return Err(TrimProblem::Stalled { alpha, cl: trim.result.coef.cl as f32, elevator: elevator.is_some() });
    }
    let mut trimmed = plane.clone();
    if let (Some((i, k)), Some(d)) = (elevator, trim.deflection) {
        trimmed.surfaces[i].control[k].deflection = d;
    }
    let stability = wing::stability(&trimmed, sections, &trim.flight, o).map_err(|_| TrimProblem::NotFound)?;
    Ok((trim, stability))
}

/// Owns the worker thread and the newest results.
pub struct Analysis {
    requests: mpsc::Sender<Request>,
    results: mpsc::Receiver<Result<Report, Problem>>,
    asked: Option<Request>,
    busy: bool,
    pub settings: Settings,
    pub report: Option<Arc<Report>>,
    /// Curves to compare with, oldest first.
    pub kept: Vec<Arc<Report>>,
    /// Of the design B, while two are compared.
    pub beside: Option<Arc<Report>>,
    pub error: Option<Problem>,
}

impl Analysis {
    pub fn spawn() -> Self {
        let (requests, inbox) = mpsc::channel::<Request>();
        let (outbox, results) = mpsc::channel();
        std::thread::spawn(move || {
            let mut cache = Cache::new();
            while let Ok(mut request) = inbox.recv() {
                // Only the newest counts.
                while let Ok(newer) = inbox.try_recv() {
                    request = newer;
                }
                let work = std::panic::AssertUnwindSafe(|| run(request, &mut cache));
                let result = std::panic::catch_unwind(work).unwrap_or_else(|_| Err(Problem::Other("the analysis failed".into())));
                if outbox.send(result).is_err() {
                    break;
                }
            }
        });
        Analysis { requests, results, asked: None, busy: false, settings: Settings::default(), report: None, kept: vec![], beside: None, error: None }
    }

    /// Keep the curves shown now. The same ones only once.
    pub fn keep(&mut self) {
        let Some(report) = self.report.clone() else { return };
        if self.kept.iter().any(|k| Arc::ptr_eq(k, &report)) {
            return;
        }
        self.kept.push(report);
        if self.kept.len() > MOST_KEPT {
            self.kept.remove(0);
        }
    }

    /// Ask for what the scene is now, unless that was the last question. Returns whether new
    /// results came in.
    pub fn follow(&mut self, scene: &Arc<Scene>, playhead: f32, [alpha, beta]: [f32; 2]) -> bool {
        let mut news = false;
        while let Ok(result) = self.results.try_recv() {
            (self.busy, news) = (false, true);
            match result {
                Ok(report) => (self.report, self.error) = (Some(Arc::new(report)), None),
                Err(e) => (self.report, self.error) = (None, Some(e)),
            }
        }
        // One question at a time: during a drag the answers keep coming instead of piling up.
        if !self.busy {
            let request = Request { scene: scene.clone(), playhead, alpha, beta, settings: self.settings };
            let same = self.asked.as_ref().is_some_and(|a| {
                (a.playhead, a.alpha, a.beta, a.settings) == (playhead, alpha, beta, self.settings)
                    && (Arc::ptr_eq(&a.scene, scene) || a.scene == *scene)
            });
            if !same {
                self.asked = Some(request.clone());
                self.busy = self.requests.send(request).is_ok();
            }
        }
        news
    }

    pub fn is_busy(&self) -> bool {
        self.busy
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::presets;

    fn report(preset: &str, alpha: f32, settings: Settings) -> Result<Report, Problem> {
        let scene = Arc::new(presets::get(preset).unwrap());
        run(Request { scene, playhead: 0.0, alpha, beta: 0.0, settings }, &mut Cache::new())
    }

    /// Chord and speed decide alone: any pair with the same product gives the same coefficients,
    /// and the section report is at that very number.
    #[test]
    fn the_real_airplane_has_one_reynolds_number() {
        let at = |chord_m: f32, speed: f32| report("wing", 4.0, Settings { chord_m, speed, ..Default::default() }).unwrap();
        let (a, b, other) = (at(1.0, 15.0), at(0.5, 30.0), at(0.15, 10.0));
        assert!(same_re(a.request.settings.re(), 1e6) && same_re(b.request.settings.re(), 1e6));
        assert!(same_re(Settings::default().re(), 1e5) && !same_re(1e5, 1.01e5));
        let c = |r: &Report| r.now.as_ref().unwrap().coef;
        assert!((c(&a).cl - c(&b).cl).abs() < 1e-5 && (c(&a).cd - c(&b).cd).abs() < 1e-6, "{:?} {:?}", c(&a), c(&b));
        // The strips use the viscosity of air, nothing calculated backwards.
        let strips = &a.now.as_ref().unwrap().strips;
        let area = |f: &dyn Fn(&wing::Strip) -> f64| strips.iter().map(|s| f(s) * s.width * s.chord).sum::<f64>();
        let mean = area(&|s| s.re) / area(&|_| 1.0);
        assert!((mean / 1e6 - 1.0).abs() < 0.05, "{mean}");
        // The large number of the panel is `now`; the window plots `polar`. One condition, one value.
        let plotted = a.polar.iter().find(|p| p.flight.alpha == 4.0).unwrap().coef;
        assert!((plotted.cl - c(&a).cl).abs() < 1e-9 && (plotted.cd - c(&a).cd).abs() < 1e-9);
        // Thinner layers at the higher number: less drag.
        assert!(c(&other).cd > 1.15 * c(&a).cd, "{:?}", c(&other));
    }

    #[test]
    fn the_ends_of_the_sliders_answer() {
        for (chord_m, speed) in [(0.05, 2.0), (0.05, 6.0), (10.0, 150.0)] {
            let settings = Settings { chord_m, speed, ..Default::default() };
            let r = report("wing", 3.0, settings).unwrap();
            let c = r.now.unwrap().coef;
            println!("Re {}: {c:?}", settings.re());
            assert!((0.2..0.6).contains(&c.cl) && c.cd > 0.0);
        }
    }

    /// A tailless wing balances only at an angle that it cannot fly.
    #[test]
    fn no_balance_beyond_the_stall() {
        let settings = Settings { stability: true, chord_m: 1.0, speed: 20.0, mass: 20.0, ..Default::default() };
        let r = report("wing", 4.0, settings).unwrap();
        let Some(Err(TrimProblem::Stalled { alpha, cl, elevator: false })) = r.stability else { panic!() };
        assert!(alpha > r.first_stall.unwrap() && cl > 1.5, "{alpha} {cl}");
        // With an elevator the weight decides: the same airplane light and far too heavy.
        let at = |mass| report("airliner", 3.0, Settings { mass, speed: 25.0, ..settings }).unwrap().stability.unwrap();
        assert!(at(60.0).is_ok());
        assert!(matches!(at(400.0), Err(TrimProblem::Stalled { elevator: true, .. } | TrimProblem::NotFound)));
    }

    #[test]
    fn the_default_wing_has_sensible_numbers() {
        let r = report("wing", 4.0, Settings::at_re(1e6)).unwrap();
        let c = r.now.as_ref().unwrap().coef;
        println!("{c:?} {:?} {} ms", r.neutral, r.milliseconds);
        // Lifting-line theory gives about 0.45 for a 2412 wing of aspect ratio 6 at 4 degrees.
        assert!((0.35..0.55).contains(&c.cl) && (0.012..0.03).contains(&c.cd), "{c:?}");
        assert!(r.line.len() > 15 && r.polar.len() == ALPHAS.count() && r.sections.len() == 1);
        assert!((15.0..35.0).contains(&r.neutral.unwrap().0), "{:?}", r.neutral);
        assert!(!r.ignores_bodies);
    }

    #[test]
    fn the_friction_on_the_wing_adds_up_to_its_drag() {
        let settings = Settings { friction: true, ..Settings::at_re(1e6) };
        for (preset, alpha) in [("wing", 4.0), ("winglet", 2.0), ("airliner", 3.0)] {
            let r = report(preset, alpha, settings).unwrap();
            let now = r.now.as_ref().unwrap();
            let strips = r.friction.as_ref().unwrap();
            assert_eq!(strips.len(), now.strips.len());
            let known = strips.iter().filter(|s| s.is_some()).count();
            // Along the chord, not along the surface: a few per cent less than the friction drag.
            let own = |s: &Friction| -> f32 {
                s.iter().map(|side| (1..FRICTION_POINTS).map(|i| 0.5 * (side[i] + side[i - 1]) * (friction_x(i) - friction_x(i - 1))).sum::<f32>()).sum()
            };
            let (mut sum, mut area) = (0.0, 0.0);
            for (f, s) in strips.iter().zip(&now.strips) {
                if let Some(f) = f {
                    sum += f64::from(own(f)) * s.width * s.chord;
                    area += s.width * s.chord;
                }
            }
            let whole: f64 = now.strips.iter().map(|s| s.width * s.chord).sum();
            let (mine, polars) = (sum / area, (now.coef.cdv - now.coef.cdp) * r.plane.reference.area / whole);
            println!("{preset}: {known} of {} strips, friction {mine:.5}, from the polars {polars:.5}, {} ms", strips.len(), r.milliseconds);
            assert!(known * 10 >= strips.len() * 9);
            assert!((mine / polars - 1.0).abs() < 0.12, "{mine} {polars}");
        }
        // What it costs once the section polars are known.
        let scene = Arc::new(presets::get("airliner").unwrap());
        let time = |friction: bool, alpha: f32| {
            let settings = Settings { friction, ..Settings::at_re(1e6) };
            let r = report_for(Request { scene: scene.clone(), playhead: 0.0, alpha, beta: 0.0, settings }).unwrap();
            assert_eq!(r.friction.is_some(), friction);
            r.milliseconds
        };
        time(false, 2.0);
        println!("airliner: {} ms without, {} ms with the friction", time(false, 3.0), time(true, 3.0));
    }

    #[test]
    fn the_airliner_is_an_airplane() {
        let settings = Settings { stability: true, mass: 60.0, speed: 25.0, chord_m: 1.0, ..Default::default() };
        let r = report("airliner", 3.0, settings).unwrap();
        let kinds: Vec<Kind> = r.plane.surfaces.iter().map(|s| s.kind).collect();
        assert_eq!(kinds, [Kind::Main, Kind::Tail, Kind::Fin]);
        // The tail moves the neutral point well behind the quarter chord of the wing.
        assert!(r.neutral.unwrap().0 > 40.0, "{:?}", r.neutral);
        assert!(r.ignores_bodies && r.sections.len() == 3);
        let (trim, stability) = r.stability.unwrap().unwrap();
        println!("{:?} {:?}", trim.flight, stability.modes);
        assert!(stability.modes.len() >= 4);
    }

    /// The ready-made glider at its real size: close to the efficiency of an ellipse, and it glides far.
    #[test]
    fn the_sailplane_soars() {
        let extras = crate::setup::of_preset("sailplane");
        let mut settings = Settings::default();
        extras.setup.unwrap().put_into_analysis(&mut settings);
        settings.stability = true;
        let r = report("sailplane", 3.0, settings).unwrap();
        let (c, a) = (r.now.as_ref().unwrap().coef, r.plane.reference);
        let e = c.cl * c.cl / (std::f64::consts::PI * a.span * a.span / a.area * c.cdi);
        let best = r.attached().map(|p| p.coef.cl / p.coef.cd).fold(0.0, f64::max);
        println!("{c:?}, span {:.2} m, area {:.2} m2, e {e:.3}, best L/D of the wings {best:.1}, first stall {:?}, neutral {:?}, {} ms", a.span, a.area, r.first_stall, r.neutral, r.milliseconds);
        assert!((a.span - 15.0).abs() < 0.1 && (0.93..1.1).contains(&e) && best > 30.0 && r.neutral.unwrap().1 > 5.0);
        assert!(r.stability.unwrap().is_ok());
    }

    #[test]
    fn a_flap_adds_lift_and_a_car_is_refused() {
        let mut scene = presets::get("wing").unwrap();
        let lift = |scene: &Scene| {
            let q = Request { scene: Arc::new(scene.clone()), playhead: 0.0, alpha: 2.0, beta: 0.0, settings: Settings::at_re(1e6) };
            run(q, &mut Cache::new()).unwrap().now.unwrap().coef.cl
        };
        let plain = lift(&scene);
        scene.objects[0].ctl[0] = 10.0;
        assert!(lift(&scene) > plain + 0.1);
        assert!(report("car", 0.0, Settings::default()).is_err());
    }

    #[test]
    fn the_edge_of_a_swept_tip_is_not_a_stall() {
        let mut scene = presets::get("wing").unwrap();
        let Shape::Wing(p) = &mut scene.objects[0].shape else { panic!() };
        p.sweep_deg = 30.0;
        let q = Request { scene: Arc::new(scene), playhead: 0.0, alpha: 11.0, beta: 0.0, settings: Settings::default() };
        let r = report_for(q).unwrap();
        assert!(r.now.as_ref().unwrap().strips.iter().any(|s| s.beyond_clmax) && !r.is_stalled());
        assert!((13.0..=15.0).contains(&r.first_stall.unwrap()), "{:?}", r.first_stall);
    }

    /// Breaks that leave the shape as it is change no number, wherever they are; one that only just bends the wing
    /// gives the lattice another edge, which changes little.
    #[test]
    fn a_new_break_changes_no_number() {
        let get = |scene: &Scene| {
            let q = Request { scene: Arc::new(scene.clone()), playhead: 0.0, alpha: 4.0, beta: 0.0, settings: Settings { friction: true, ..Settings::at_re(1e6) } };
            report_for(q).unwrap()
        };
        for preset in ["wing", "winglet", "airliner"] {
            let mut scene = presets::get(preset).unwrap();
            let i = scene.objects.iter().position(|o| matches!(o.shape, Shape::Wing(_))).unwrap();
            let plain = get(&scene);
            let with = |scene: &mut Scene, change: &dyn Fn(&mut WingParams)| {
                let Shape::Wing(p) = &mut scene.objects[i].shape else { panic!() };
                change(p);
            };
            let numbers = |r: &Report| {
                let (c, line) = (r.now.as_ref().unwrap().coef, &r.line[8]);
                [c.cl, c.cd, c.cdi, c.cm, line.cl, line.cd, line.cm, f64::from(r.neutral.unwrap().0) * 0.01, r.plane.reference.area]
            };
            let worst = |r: &Report| numbers(r).iter().zip(numbers(&plain)).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            with(&mut scene, &|p| while p.add_break().is_some() {});
            let split = get(&scene);
            println!("{preset}: {} strips, worst change {:.1e}", split.edges.len(), worst(&split));
            assert!(worst(&split) < 1e-6 && split.edges.len() == plain.edges.len() && split.sections.len() == plain.sections.len());
            with(&mut scene, &|p| p.breaks.iter_mut().for_each(|b| b.chord += 1e-4));
            let bent = get(&scene);
            println!("{preset}: {} strips with edges at every break, {:?} against {:?}", bent.edges.len(), numbers(&bent), numbers(&plain));
            let (a, b) = (numbers(&bent), numbers(&plain));
            assert!((a[0] / b[0] - 1.0).abs() < 0.004 && (a[1] / b[1] - 1.0).abs() < 0.01 && (a[3] - b[3]).abs() < 0.004);
        }
    }

    /// Each station flies with its own section: a cambered middle panel lifts there and nowhere else.
    #[test]
    fn sections_belong_to_their_stations() {
        let mut scene = presets::get("wing").unwrap();
        let Shape::Wing(p) = &mut scene.objects[0].shape else { panic!() };
        (p.root, p.taper, p.sweep_deg) = (Profile::Naca("0012".into()), 1.0, 0.0);
        let plain = p.clone();
        p.breaks = [(0.4, "0012"), (0.5, "4412"), (0.6, "0012")]
            .map(|(at, code)| k3d_geom::wing::Break { at, section: Some(Profile::Naca(code.into())), ..Default::default() })
            .to_vec();
        let q = |scene: &Scene| report_for(Request { scene: Arc::new(scene.clone()), playhead: 0.0, alpha: 0.0, beta: 0.0, settings: Settings::at_re(1e6) }).unwrap();
        let r = q(&scene);
        assert_eq!(r.sections.iter().map(|s| s.name.as_str()).collect::<Vec<_>>(), ["NACA 0012", "NACA 4412"]);
        let strips = &r.now.as_ref().unwrap().strips;
        let most = strips.iter().max_by(|a, b| a.cl.total_cmp(&b.cl)).unwrap();
        println!("most lift {:.3} at {:.2} of the half span", most.cl, most.eta);
        assert!((most.eta - 0.5).abs() < 0.06 && most.cl > 0.05);
        let line = &r.line[6].stations;
        let at = line.iter().max_by(|a, b| a.cl.total_cmp(&b.cl)).unwrap();
        assert!((at.z.abs() / (0.5 * r.plane.reference.span) - 0.5).abs() < 0.06, "{}", at.z);
        scene.objects[0].shape = Shape::Wing(plain);
        assert!(q(&scene).now.unwrap().coef.cl.abs() < 1e-3);
    }

    #[test]
    fn a_wing_moved_sideways_flies_the_same() {
        let mut scene = presets::get("wing").unwrap();
        let get = |scene: &Scene| {
            let q = Request { scene: Arc::new(scene.clone()), playhead: 0.0, alpha: 5.0, beta: 0.0, settings: Settings::at_re(1e6) };
            run(q, &mut Cache::new()).unwrap()
        };
        let centred = get(&scene);
        scene.objects[0].base.pos.z = 0.7;
        let moved = get(&scene);
        let (a, b) = (centred.now.as_ref().unwrap().coef, moved.now.as_ref().unwrap().coef);
        assert!((a.cl - b.cl).abs() < 1e-6 && (a.cdi - b.cdi).abs() < 1e-6 && !moved.tilted, "{a:?} {b:?}");
        assert!((moved.to_scene([0.0; 3]).z - 0.7).abs() < 1e-5 && !moved.line.is_empty());
        scene.objects[0].base.rot.x = 20.0;
        assert!(get(&scene).tilted);
    }
}
