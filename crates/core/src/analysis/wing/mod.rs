//! Classical analysis of the wings in the scene: section polars from a coupled panel and
//! boundary-layer method, the airplane from a vortex lattice, the wing alone from a nonlinear
//! lifting line. Takes about a second, so it runs on its own thread and follows every edit.
//!
//! `airplane` turns the wings of the scene into surfaces, `bodies` finds the fuselages beside them, `polars` holds their section polars, `friction` the
//! friction on their skin. `sweep` flies the same airplane with one measure of its wing changed,
//! `flight` at every speed that its mass allows.

mod airplane;
pub(crate) mod bodies;
pub mod flight;
pub(crate) mod friction;
pub(crate) mod polars;
pub mod sweep;

use crate::text::Lang;
use airplane::{Lifting, mass, surfaces};
use friction::{Friction, friction};
use glam::Vec3;
use k3d_aero::{
    foil::{self, Conditions, Foil, Polar, Solution},
    wing::{self, Airplane, Flight, Kind, LineResult, Options, Reference, Sections, Stability, Trim, VlmResult},
};
use k3d_geom::{
    scene::Scene,
    wing::stations,
};
use polars::{Cache, Table, outline, prepare_polars, re_range, section_polars};
use std::sync::{Arc, mpsc};

/// Angles of the wing polar.
pub(crate) const ALPHAS: std::ops::RangeInclusive<i32> = -6..=18;
/// Air at sea level.
pub const AIR_DENSITY: f32 = 1.225;
pub(crate) const AIR_VISCOSITY: f32 = 1.5e-5;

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
    /// Only for what `flight` says; nothing else depends on it.
    pub power: flight::Power,
}

impl Default for Settings {
    fn default() -> Self {
        // A model airplane at the Reynolds number at which the tunnel starts.
        Settings { ncrit: 9.0, trip: 1.0, chord_m: 0.15, speed: 10.0, stability: false, mass: 0.3, cg: 25.0, friction: false, power: flight::Power::default() }
    }
}

impl Settings {
    /// Reynolds number of the real airplane on its mean chord.
    pub fn re(&self) -> f32 {
        self.speed * self.chord_m / AIR_VISCOSITY
    }

    #[cfg(test)]
    pub(crate) fn at_re(re: f32) -> Self {
        Settings { chord_m: 1.0, speed: re * AIR_VISCOSITY, ..Default::default() }
    }
}

/// Kept curves beside the present ones; more could not be told apart.
pub const MOST_KEPT: usize = 4;

/// Whether two Reynolds numbers are the same for a reader.
pub fn same_re(a: f32, b: f32) -> bool {
    (a / b.max(1e-3) - 1.0).abs() < 0.005
}

/// Below this Reynolds number the calculated drag was clearly lower than in the wind tunnel, see the README.
const LOW_RE: f32 = 2e5;

/// What to know about the drag at this Reynolds number, and why.
pub fn drag_caveat(re: f32, l: Lang) -> Option<(&'static str, &'static str)> {
    (re < LOW_RE).then(|| {
        (
            l.t("Bu Re'de gerçek sürükleme daha yüksek olabilir.", "At this Re the real drag can be higher."),
            l.t(
                "Re 100 000'de ölçülen bir kesitte (E387) hesaplanan sürükleme ölçülenden ortalama %20, en çok %40 düşük çıktı. Re 200 000'den sonra fark tipik olarak %4-11.",
                "For a section measured at Re 100 000 (E387) the calculated drag was 20% too low on average, 40% at worst. From Re 200 000 on the difference is typically 4-11%.",
            ),
        )
    })
}

#[derive(Clone, PartialEq)]
pub struct Request {
    pub(crate) scene: Arc<Scene>,
    pub(crate) playhead: f32,
    pub alpha: f32,
    pub(crate) beta: f32,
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
    pub(crate) fn foil_is_custom(&self) -> bool {
        !self.name.is_ascii()
    }
}

pub struct Report {
    pub request: Request,
    /// The different sections of the main wing, from the root outward.
    pub sections: Vec<SectionReport>,
    /// Root section at the present angle of attack.
    pub detail: Option<Solution>,
    pub plane: Airplane,
    pub(crate) polar: Vec<VlmResult>,
    /// Main wing alone, with stall.
    pub line: Vec<LineResult>,
    pub now: Option<VlmResult>,
    /// Friction of every strip of `now`, with `Settings::friction`. None where the section has no
    /// attached solution at the lift asked for.
    pub(crate) friction: Option<Vec<Option<Friction>>>,
    /// Neutral point behind the leading edge of the mean chord and static margin, per cent of it.
    pub neutral: Option<(f32, f32)>,
    pub stability: Option<Result<(Trim, Stability), TrimProblem>>,
    /// Angle at which the first part of a surface asks for more lift than its section can give.
    pub first_stall: Option<f32>,
    /// Scene object of every surface.
    pub(crate) objects: Vec<usize>,
    /// Panels along the chord, and the edges of every strip as shares of the way from root to tip.
    pub(crate) rows: usize,
    pub(crate) edges: Vec<[f32; 2]>,
    /// Metres per scene unit, and the plane of symmetry in metres.
    scale: f64,
    middle: f64,
    /// A wing is not symmetric about that plane, but was treated as if it were.
    pub(crate) tilted: bool,
    /// The scene has bodies whose drag this method leaves out: blunt ones, imported models.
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
    pub(crate) fn is_stalled(&self) -> bool {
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
    pub(crate) fn to_scene(&self, p: [f64; 3]) -> Vec3 {
        Vec3::from([p[0], p[1], p[2] + self.middle].map(|v| (v / self.scale) as f32))
    }
}

/// The wings of a scene at their real size, with the polars of their sections.
struct Model<'a> {
    parts: Vec<Lifting<'a>>,
    plane: Airplane,
    tables: Vec<Table>,
    /// The different sections of the main wing, from the root outward.
    sections: Vec<SectionReport>,
    /// The plane of symmetry in metres; the lattice has it at zero.
    middle: f64,
    tilted: bool,
}

impl Model<'_> {
    fn sources(&self) -> Vec<&dyn Sections> {
        self.tables.iter().map(|t| t as &dyn Sections).collect()
    }
}

/// `scale` is in metres per scene unit; the sections are calculated for the Reynolds numbers of `speeds`, slowest and fastest.
fn model<'a>(scene: &'a Scene, playhead: f32, scale: f64, s: &Settings, speeds: [f64; 2], cache: &mut Cache) -> Result<Model<'a>, Problem> {
    let r = scene.reference();
    if !r.is_wing {
        return Err(Problem::NoWing);
    }
    let mut parts = surfaces(scene, playhead, scale);
    // The lattice mirrors in z = 0, so a wing that was moved sideways is brought there.
    let middle = parts.first().filter(|p| p.surface.symmetric).map_or(0.0, |p| p.surface.stations[0].le[2]);
    parts.iter_mut().flat_map(|p| &mut p.surface.stations).for_each(|s| s.le[2] -= middle);
    let tilted = parts.iter().filter(|p| p.surface.symmetric).any(|p| {
        let rot = scene.objects[p.object].pose_at(playhead).0.rot;
        p.surface.stations[0].le[2].abs() > 1e-6 * scale || rot.x.abs() > 1e-3 || rot.y.abs() > 1e-3
    });
    let pivot = scene.pivot().to_array().map(|v| f64::from(v) * scale);
    let reference = Reference {
        area: f64::from(r.area) * scale * scale,
        chord: f64::from(r.chord) * scale,
        span: f64::from(r.span) * scale,
        point: [pivot[0], pivot[1], 0.0],
    };
    let plane = Airplane { surfaces: parts.iter().map(|p| p.surface.clone()).collect(), reference, mass: None, bodies: bodies::bodies(scene, playhead, scale, middle) };

    let mut tables = vec![];
    let mut sections = vec![];
    let range = |p: &Lifting| {
        let chords = |speed: f64| p.surface.stations.iter().map(move |t| t.chord * speed / f64::from(AIR_VISCOSITY));
        re_range(chords(speeds[0]).fold(f64::MAX, f64::min), chords(speeds[1]).fold(0.0, f64::max))
    };
    prepare_polars(cache, parts.iter().flat_map(|p| p.sections.iter().map(move |(_, profile)| (profile, range(p)))), s);
    cache.trim();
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
    Ok(Model { parts, plane, tables, sections, middle, tilted })
}

/// Metres per scene unit.
fn scale_of(scene: &Scene, s: &Settings) -> f64 {
    f64::from(s.chord_m) / f64::from(scene.reference().chord.max(1e-6))
}

fn run(q: Request, cache: &mut Cache) -> Result<Report, Problem> {
    let clock = std::time::Instant::now();
    let s = &q.settings;
    let scale = scale_of(&q.scene, s);
    let model = model(&q.scene, q.playhead, scale, s, [f64::from(s.speed); 2], cache)?;
    let sources = model.sources();
    let mut plane = model.plane.clone();
    let reference = plane.reference;
    // The scene turns the nose toward +z for positive sideslip; there the wind comes from -z.
    let base = Flight {
        alpha: f64::from(q.alpha),
        beta: f64::from(-q.beta),
        speed: f64::from(s.speed),
        nu: f64::from(AIR_VISCOSITY),
        rho: f64::from(AIR_DENSITY),
        ..Default::default()
    };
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
        alone.surfaces[0].stations.truncate(stations(model.parts[0].params).wing);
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
    let detail = model.sections.first().and_then(|r| foil::solve(&r.foil, f64::from(q.alpha), &conditions));
    let friction = now.as_ref().filter(|_| s.friction).map(|now| friction(&model.parts, now, s));
    let ignores_bodies = q.scene.objects.iter().any(|o| o.visible && !bodies::is_counted(o, q.playhead));
    let objects = model.parts.iter().map(|p| p.object).collect();
    drop(sources);
    let Model { sections, middle, tilted, .. } = model;
    let milliseconds = clock.elapsed().as_secs_f32() * 1e3;
    Ok(Report {
        request: q, sections, detail, plane, polar, line, now, friction, neutral, stability, first_stall, objects, rows, edges, scale, middle,
        tilted, ignores_bodies, milliseconds,
    })
}

#[cfg(test)]
pub(crate) fn report_for(q: Request) -> Result<Report, Problem> {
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
    pub(crate) fn follow(&mut self, scene: &Arc<Scene>, playhead: f32, [alpha, beta]: [f32; 2]) -> bool {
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
            let settings = Settings { power: Default::default(), ..self.settings };
            let request = Request { scene: scene.clone(), playhead, alpha, beta, settings };
            let same = self.asked.as_ref().is_some_and(|a| {
                (a.playhead, a.alpha, a.beta, a.settings) == (playhead, alpha, beta, settings)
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
    use super::friction::{FRICTION_POINTS, friction_x};
    use k3d_geom::{presets, profile::Profile, scene::Shape, wing::WingParams};

    fn report(preset: &str, alpha: f32, settings: Settings) -> Result<Report, Problem> {
        let scene = Arc::new(presets::get(preset).unwrap());
        run(Request { scene, playhead: 0.0, alpha, beta: 0.0, settings }, &mut Cache::new())
    }

    #[test]
    fn low_reynolds_numbers_come_with_a_caveat() {
        for l in [Lang::Turkish, Lang::English] {
            assert!(drag_caveat(Settings::default().re(), l).is_some());
            assert!(drag_caveat(2e5, l).is_none() && drag_caveat(1e6, l).is_none());
        }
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
        assert!(!r.ignores_bodies && r.sections.len() == 3 && r.plane.bodies.len() == 3);
        let (trim, stability) = r.stability.unwrap().unwrap();
        println!("{:?} {:?}", trim.flight, stability.modes);
        assert!(stability.modes.len() >= 4);
    }

    /// A body ahead of the wing lifts the nose more the further it is raised: less stability in pitch, and against a wind from the
    /// side less than the fin alone gives.
    #[test]
    fn fuselages_take_stability() {
        for (name, least, most) in [("sailplane", 2.0, 15.0), ("airliner", 5.0, 40.0)] {
            let settings = Settings { stability: true, mass: if name == "airliner" { 60.0 } else { 350.0 }, speed: 25.0, chord_m: if name == "airliner" { 1.0 } else { 0.704 }, ..Default::default() };
            let r = report(name, 3.0, settings).unwrap();
            let mut bare = r.plane.clone();
            bare.bodies.clear();
            let f = Flight { alpha: 3.0, speed: 25.0, ..Default::default() };
            let chord = r.plane.reference.chord;
            let [with, without] = [&r.plane, &bare].map(|p| 100.0 * wing::neutral_point(p, &f, &Options::default()).unwrap().0 / chord);
            let yaw = |p: &Airplane| {
                let of = |beta: f64| wing::vortex_lattice(p, &[], &Flight { beta, ..f }, &Options::default()).unwrap().coef.cn;
                (of(1.0) - of(-1.0)) / 2f64.to_radians()
            };
            println!("{name}: neutral {:?}; moved forward by {:.1} per cent of the chord; Cn beta {:.4} with, {:.4} without", r.neutral, without - with, yaw(&r.plane), yaw(&bare));
            assert!((least..most).contains(&(without - with)));
            assert!(yaw(&r.plane) < yaw(&bare) && yaw(&r.plane) > 0.0);
        }
    }

    /// The ready-made glider at its real size: close to the efficiency of an ellipse, and it glides far.
    #[test]
    fn the_sailplane_soars() {
        let extras = crate::project::setup::of_preset("sailplane");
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
