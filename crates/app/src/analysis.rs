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
use glam::{Mat4, Vec3};
use std::sync::{Arc, mpsc};

/// Angles of the wing polar.
pub const ALPHAS: std::ops::RangeInclusive<i32> = -6..=18;
/// Reynolds numbers of the section polars, as shares of the range that the wing covers.
const RE_POINTS: usize = 5;

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Settings {
    pub ncrit: f32,
    /// Forced transition, x/c on both sides; 1 = free.
    pub trip: f32,
    /// Mean chord and speed of the real airplane.
    pub chord_m: f32,
    pub speed: f32,
    pub stability: bool,
    pub mass: f32,
    /// Centre of gravity behind the leading edge of the mean chord, per cent of it.
    pub cg: f32,
}

impl Default for Settings {
    fn default() -> Self {
        Settings { ncrit: 9.0, trip: 1.0, chord_m: 1.0, speed: 20.0, stability: false, mass: 20.0, cg: 25.0 }
    }
}

#[derive(Clone, PartialEq)]
pub struct Request {
    pub scene: Arc<Scene>,
    pub playhead: f32,
    pub alpha: f32,
    pub beta: f32,
    /// On the mean chord.
    pub re: f32,
    pub settings: Settings,
}

pub struct SectionReport {
    pub name: String,
    pub foil: Foil,
    pub polars: Vec<Polar>,
}

pub struct Report {
    pub request: Request,
    /// Root and, where it differs, tip of the main wing.
    pub sections: Vec<SectionReport>,
    /// Root section at the present angle of attack.
    pub detail: Option<Solution>,
    pub plane: Airplane,
    pub polar: Vec<VlmResult>,
    /// Main wing alone, with stall.
    pub line: Vec<LineResult>,
    pub now: Option<VlmResult>,
    /// Neutral point behind the leading edge of the mean chord and static margin, per cent of it.
    pub neutral: Option<(f32, f32)>,
    pub stability: Option<Result<(Trim, Stability), String>>,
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

    /// A point of the airplane, before turning to the wind, in the scene.
    pub fn to_scene(&self, p: [f64; 3]) -> Vec3 {
        Vec3::from([p[0], p[1], p[2] + self.middle].map(|v| (v / self.scale) as f32))
    }
}

/// Section polars of one surface at several Reynolds numbers, root and tip.
struct Table {
    ends: [Arc<Vec<Polar>>; 2],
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
        match (end(&self.ends[0]), end(&self.ends[1])) {
            (Some(a), Some(b)) => Some(mix(&a, &b, eta.clamp(0.0, 1.0))),
            (Some(a), None) if eta < 0.5 => Some(a),
            (None, Some(b)) if eta >= 0.5 => Some(b),
            _ => None,
        }
    }
}

fn outline(profile: &Profile) -> Vec<[f64; 2]> {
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
    let (list, wing_share) = stations(params);
    let ends = [&params.root, params.tip.as_ref().unwrap_or(&params.root)];
    let lines: Vec<_> = ends.iter().map(|p| Foil::new(&outline(p)).map(|f| camber(&f)).unwrap_or_default()).collect();
    let out: Vec<Station> = list
        .iter()
        .map(|s| {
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
                camber: lines[usize::from(s.eta >= 0.5)].clone(),
                ..Default::default()
            }
        })
        .collect();
    let control = params
        .controls
        .iter()
        .enumerate()
        .map(|(i, c)| ControlRange {
            s0: f64::from(c.s0 * wing_share),
            s1: f64::from(c.s1 * wing_share),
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
    Some(Lifting { object, params, surface, area })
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

/// Kept between requests: section polars are the slow part and rarely change.
type Cache = Vec<((Profile, [u64; 3]), Arc<Vec<Polar>>)>;

fn section_polars(cache: &mut Cache, profile: &Profile, re: [f64; 2], s: &Settings) -> Result<Arc<Vec<Polar>>, String> {
    let key = (profile.clone(), [re[0].to_bits(), re[1].to_bits(), (u64::from(s.ncrit.to_bits()) << 32) | u64::from(s.trip.to_bits())]);
    if let Some(i) = cache.iter().position(|c| c.0 == key) {
        let hit = cache.remove(i);
        let polars = hit.1.clone();
        cache.push(hit);
        return Ok(polars);
    }
    let foil = Foil::new(&outline(profile))?;
    let conditions: Vec<Conditions> = (0..RE_POINTS)
        .map(|i| Conditions {
            re: (re[0].ln() + (re[1] / re[0]).ln() * i as f64 / (RE_POINTS - 1) as f64).exp(),
            ncrit: f64::from(s.ncrit),
            trip: [f64::from(s.trip); 2],
            ..Default::default()
        })
        .collect();
    let alphas: Vec<f64> = (-24..=40).map(|i| f64::from(i) * 0.5).collect();
    let polars = Arc::new(foil::polars(&foil, &conditions, &alphas));
    if polars.iter().all(|p| p.points.is_empty()) {
        return Err(format!("no solution for section {}", profile.label()));
    }
    cache.push((key, polars.clone()));
    // Enough for an airplane and a few steps of undo.
    if cache.len() > 24 {
        cache.remove(0);
    }
    Ok(polars)
}

/// Round limits, so that a small edit finds the polars of the last one.
fn re_range(low: f64, high: f64) -> [f64; 2] {
    let step = 1.5f64.ln();
    let low = ((low.max(2e4) * 0.8).ln() / step).floor() * step;
    let high = ((high.max(2.5e4) * 1.2).ln() / step).ceil() * step;
    [low.exp(), high.max(low + step).exp()]
}

fn run(q: Request, cache: &mut Cache) -> Result<Report, String> {
    let clock = std::time::Instant::now();
    let r = q.scene.reference();
    if !r.is_wing {
        return Err("no wing".into());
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
    let nu = f64::from(s.speed) * f64::from(s.chord_m) / f64::from(q.re.max(1.0));
    // The scene turns the nose toward +z for positive sideslip; there the wind comes from -z.
    let base = Flight { alpha: f64::from(q.alpha), beta: f64::from(-q.beta), speed: f64::from(s.speed), nu, ..Default::default() };

    let mut tables = vec![];
    let mut sections = vec![];
    for (i, p) in parts.iter().enumerate() {
        let chords = || p.surface.stations.iter().map(|t| t.chord * base.speed / nu);
        let re = re_range(chords().fold(f64::MAX, f64::min), chords().fold(0.0, f64::max));
        let ends = [&p.params.root, p.params.tip.as_ref().unwrap_or(&p.params.root)];
        let polars = [section_polars(cache, ends[0], re, s)?, section_polars(cache, ends[1], re, s)?];
        if i == 0 {
            let different = usize::from(ends[0] != ends[1]) + 1;
            for (profile, polars) in ends.iter().zip(&polars).take(different) {
                sections.push(SectionReport { name: profile.label(), foil: Foil::new(&outline(profile))?, polars: polars.to_vec() });
            }
        }
        tables.push(Table { ends: polars });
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
        alone.surfaces[0].stations.truncate(2);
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
        balance(&plane, &sources, &straight, &options)
    });
    let conditions = Conditions { re: f64::from(q.re), ncrit: f64::from(s.ncrit), trip: [f64::from(s.trip); 2], ..Default::default() };
    let detail = sections.first().and_then(|r| foil::solve(&r.foil, f64::from(q.alpha), &conditions));
    let ignores_bodies = q.scene.objects.iter().any(|o| o.visible && !matches!(o.shape, Shape::Wing(_)));
    let objects = parts.iter().map(|p| p.object).collect();
    let milliseconds = clock.elapsed().as_secs_f32() * 1e3;
    Ok(Report {
        request: q, sections, detail, plane, polar, line, now, neutral, stability, first_stall, objects, rows, edges, scale, middle,
        tilted, ignores_bodies, milliseconds,
    })
}

#[cfg(test)]
pub fn report_for(q: Request) -> Result<Report, String> {
    static POLARS: std::sync::Mutex<Cache> = std::sync::Mutex::new(Cache::new());
    run(q, &mut POLARS.lock().unwrap_or_else(|e| e.into_inner()))
}

/// Level flight, with the elevator if there is one, and the modes about it.
fn balance(plane: &Airplane, sections: &[&dyn Sections], base: &Flight, o: &Options) -> Result<(Trim, Stability), String> {
    let elevator = plane
        .surfaces
        .iter()
        .enumerate()
        .filter(|(_, s)| s.kind == Kind::Tail)
        .find_map(|(i, s)| s.control.iter().position(|c| !c.anti).map(|k| (i, k)));
    let start = Flight { alpha: 3.0, ..*base };
    let trim = wing::trim(plane, sections, &start, elevator, o)?;
    let mut trimmed = plane.clone();
    if let (Some((i, k)), Some(d)) = (elevator, trim.deflection) {
        trimmed.surfaces[i].control[k].deflection = d;
    }
    let stability = wing::stability(&trimmed, sections, &trim.flight, o)?;
    Ok((trim, stability))
}

/// Owns the worker thread and the newest results.
pub struct Analysis {
    requests: mpsc::Sender<Request>,
    results: mpsc::Receiver<Result<Report, String>>,
    asked: Option<Request>,
    busy: bool,
    pub settings: Settings,
    pub report: Option<Arc<Report>>,
    pub error: Option<String>,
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
                let result = std::panic::catch_unwind(work).unwrap_or_else(|_| Err("the analysis failed".into()));
                if outbox.send(result).is_err() {
                    break;
                }
            }
        });
        Analysis { requests, results, asked: None, busy: false, settings: Settings::default(), report: None, error: None }
    }

    /// Ask for what the scene is now, unless that was the last question. Returns whether new
    /// results came in.
    pub fn follow(&mut self, scene: &Arc<Scene>, playhead: f32, [alpha, beta, re]: [f32; 3]) -> bool {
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
            let request = Request { scene: scene.clone(), playhead, alpha, beta, re, settings: self.settings };
            let same = self.asked.as_ref().is_some_and(|a| {
                (a.playhead, a.alpha, a.beta, a.re, a.settings) == (playhead, alpha, beta, re, self.settings)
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

    fn report(preset: &str, alpha: f32, settings: Settings) -> Result<Report, String> {
        let scene = Arc::new(presets::get(preset).unwrap());
        run(Request { scene, playhead: 0.0, alpha, beta: 0.0, re: 1e6, settings }, &mut Cache::new())
    }

    #[test]
    fn the_default_wing_has_sensible_numbers() {
        let r = report("wing", 4.0, Settings::default()).unwrap();
        let c = r.now.as_ref().unwrap().coef;
        println!("{c:?} {:?} {} ms", r.neutral, r.milliseconds);
        // Lifting-line theory gives about 0.45 for a 2412 wing of aspect ratio 6 at 4 degrees.
        assert!((0.35..0.55).contains(&c.cl) && (0.012..0.03).contains(&c.cd), "{c:?}");
        assert!(r.line.len() > 15 && r.polar.len() == ALPHAS.count() && r.sections.len() == 1);
        assert!((15.0..35.0).contains(&r.neutral.unwrap().0), "{:?}", r.neutral);
        assert!(!r.ignores_bodies);
    }

    #[test]
    fn the_airliner_is_an_airplane() {
        let settings = Settings { stability: true, mass: 60.0, speed: 25.0, ..Default::default() };
        let r = report("airliner", 3.0, settings).unwrap();
        let kinds: Vec<Kind> = r.plane.surfaces.iter().map(|s| s.kind).collect();
        assert_eq!(kinds, [Kind::Main, Kind::Tail, Kind::Fin]);
        // The tail moves the neutral point well behind the quarter chord of the wing.
        assert!(r.neutral.unwrap().0 > 40.0, "{:?}", r.neutral);
        assert!(r.ignores_bodies && r.sections.len() == 2);
        let (trim, stability) = r.stability.unwrap().unwrap();
        println!("{:?} {:?}", trim.flight, stability.modes);
        assert!(stability.modes.len() >= 4);
    }

    #[test]
    fn a_flap_adds_lift_and_a_car_is_refused() {
        let mut scene = presets::get("wing").unwrap();
        let lift = |scene: &Scene| {
            let q = Request { scene: Arc::new(scene.clone()), playhead: 0.0, alpha: 2.0, beta: 0.0, re: 1e6, settings: Settings::default() };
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
        let q = Request { scene: Arc::new(scene), playhead: 0.0, alpha: 11.0, beta: 0.0, re: 1e5, settings: Settings::default() };
        let r = report_for(q).unwrap();
        assert!(r.now.as_ref().unwrap().strips.iter().any(|s| s.beyond_clmax) && !r.is_stalled());
        assert!((13.0..=15.0).contains(&r.first_stall.unwrap()), "{:?}", r.first_stall);
    }

    #[test]
    fn a_wing_moved_sideways_flies_the_same() {
        let mut scene = presets::get("wing").unwrap();
        let get = |scene: &Scene| {
            let q = Request { scene: Arc::new(scene.clone()), playhead: 0.0, alpha: 5.0, beta: 0.0, re: 1e6, settings: Settings::default() };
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
