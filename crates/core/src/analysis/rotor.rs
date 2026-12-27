//! The rotors of a scene: blade elements on a thread of their own, and what the flow gets of them.
//!
//! One way only: the calculated thrust and swirl act on the air as a disc (`k3d_sim::Disc`); what the
//! flow does to the inflow of the rotor is not given back to the blades. Everything about the rotor itself
//! on screen is therefore from here, never from the simulation, which would only repeat what it was told.

use crate::{analysis::wing, text::Lang};
use k3d_aero::{
    foil::{self, Conditions, Foil, Polar},
    rotor::*,
};
use k3d_geom::{
    profile::Profile,
    rotor::{RotorKind, RotorParams},
    scene::{Object, Scene, Shape},
};
use k3d_sim::{DiscTable, MAX_DISCS, WAKE_MAX};
use serde::{Deserialize, Serialize};
use std::{
    f64::consts::{PI, TAU},
    sync::{Arc, mpsc},
};

/// In hover the tunnel keeps a wind of this share of the induced speed: the solver needs one, and it
/// changes the speed through the disc by 5 % along the axis and by 0.3 % across it.
pub(crate) const CALM: f64 = 0.1;
/// Fastest forward flight that is looked at, over the tip speed.
const FASTEST: f64 = 0.36;
/// Slower than this over the tip speed a helicopter counts as hovering.
const HOVERING: f64 = 0.01;
/// Mean load up to which a braking disc has a steady wake; beyond, only this much acts on the air.
const MOST_BRAKE: f64 = 0.8;
/// Chord over radius above which blade elements give too much thrust (Caradonna and Tung: 1/6, 30 to 45 %).
pub(crate) const WIDE_BLADE: f64 = 0.125;
/// Below this the section solver is a guess.
const LOW_RE: f64 = 5e4;
/// Sine of the angle between the axis and the wind up to which a propeller is calculated as if it had none: 20 degrees.
const STRAIGHT: f64 = 0.94;
const GRAVITY: f64 = 9.80665;
const RINGS: usize = 32;
const SECTORS: usize = 36;

/// One rotor as it flies now.
#[derive(Clone, PartialEq, Debug)]
pub struct Job {
    /// In `Scene::objects`.
    pub object: usize,
    pub params: RotorParams,
    /// Metres per unit in the frame of the object.
    pub(crate) metres: f64,
    /// Of the real thing, m/s.
    pub speed: f64,
    /// Sine of the angle of the disc to the wind, nose up; -1 for a propeller that points into the wind.
    pub lean: f64,
    pub(crate) ncrit: f32,
    pub(crate) trip: f32,
}

#[derive(Clone, PartialEq, Debug)]
pub enum Problem {
    /// Name of the section, and the Reynolds numbers tried.
    Section(String, [f64; 2]),
    /// The blades stall before they carry the weight.
    TooHeavy,
    Other(String),
}

/// The rotor at the speed and attitude of the scene.
#[derive(Clone, Debug)]
pub enum Now {
    /// A propeller, or a helicopter rotor in hover.
    Axial(AxialResult),
    Forward(ForwardResult),
}

/// A place along the blade with its load.
#[derive(Clone, Copy, Debug)]
pub struct BladePoint {
    /// Share of the radius.
    pub r: f64,
    /// Thrust of one blade per metre.
    pub thrust: f64,
    pub stalled: bool,
}

pub struct Flight {
    pub performance: Performance,
    /// Level flight at the speed of the scene, if the rotor can do it.
    pub level: Option<Cruise>,
    pub ceiling: Option<f64>,
    /// As used, m2.
    pub(crate) drag_area: f64,
}

pub struct RotorReport {
    pub job: Job,
    pub rotor: Rotor,
    pub now: Now,
    /// Of a propeller: over the advance ratio at this rotation, up to where the thrust ends.
    pub curve: Vec<AxialResult>,
    pub flight: Option<Flight>,
    blow: Blow,
    pub milliseconds: f32,
}

impl RotorReport {
    pub(crate) fn is_propeller(&self) -> bool {
        self.job.params.kind == RotorKind::Propeller
    }

    /// Newtons along the axis.
    pub fn thrust(&self) -> f64 {
        match &self.now {
            Now::Axial(a) => a.thrust,
            Now::Forward(f) => f.thrust,
        }
    }

    /// Of the shaft, watts, without tail rotor and gears.
    pub fn power(&self) -> f64 {
        match &self.now {
            Now::Axial(a) => a.power,
            Now::Forward(f) => f.power,
        }
    }

    pub fn collective(&self) -> f64 {
        match &self.now {
            Now::Axial(a) => a.operating.collective,
            Now::Forward(f) => f.controls.collective,
        }
    }

    /// Highest Mach number at a tip.
    pub fn tip_mach(&self) -> f64 {
        match &self.now {
            Now::Axial(a) => a.tip_mach,
            Now::Forward(f) => f.advancing_mach,
        }
    }

    /// The air compresses at the tips so much that the numbers are too good.
    pub(crate) fn is_compressed(&self) -> bool {
        let excess = match &self.now {
            Now::Axial(a) => a.mach_excess,
            Now::Forward(f) => f.mach_excess,
        };
        excess > 0.0
    }

    /// Induced speed of hover at this thrust, m/s.
    pub fn hover_speed(&self) -> f64 {
        (self.thrust().abs() / (2.0 * Air::default().rho * self.rotor.disc_area())).sqrt()
    }

    /// Wind that the tunnel needs at least, m/s.
    pub(crate) fn least_wind(&self) -> f64 {
        CALM * self.hover_speed()
    }

    /// Advance ratio at the speed of the scene along the axis.
    pub fn advance_ratio(&self) -> f64 {
        self.climb() / (self.job.params.rpm as f64 / 60.0 * 2.0 * self.rotor.radius)
    }

    /// Speed of the flight along the axis.
    fn climb(&self) -> f64 {
        -self.job.lean * self.job.speed
    }

    /// Chord over radius, at 75 % of the radius.
    pub(crate) fn width(&self) -> f64 {
        self.rotor.at(0.75).0 / self.rotor.radius
    }

    /// The load along one blade at an azimuth, degrees from the tail in the direction of rotation.
    pub fn along_blade(&self, azimuth: f64) -> Vec<BladePoint> {
        let blades = f64::from(self.rotor.blades);
        match &self.now {
            Now::Axial(a) => a.rings.iter().map(|r| BladePoint { r: r.r, thrust: r.thrust / blades, stalled: r.stalled }).collect(),
            Now::Forward(f) => {
                let count = f.disc.iter().take_while(|c| c.azimuth == f.disc[0].azimuth).count().max(1);
                let turns = f.disc.len() / count;
                let k = (azimuth.rem_euclid(360.0) / 360.0 * turns as f64) as usize % turns.max(1);
                f.disc[k * count..(k + 1) * count].iter().map(|c| BladePoint { r: c.r, thrust: c.thrust, stalled: c.stalled }).collect()
            }
        }
    }

    /// Radius and force per area over the dynamic pressure of a wind, for `k3d_sim::Disc`.
    pub(crate) fn table(&self, wind: f64) -> DiscTable {
        let q = 0.5 * Air::default().rho * wind * wind;
        let brake = -self.thrust() / (q * self.rotor.disc_area());
        let k = if brake > MOST_BRAKE { MOST_BRAKE / brake } else { 1.0 } / q;
        let Blow { sectors, values } = &self.blow;
        DiscTable::from_fn(RINGS, *sectors, |x, azimuth| {
            let ring = ((x * RINGS as f32) as usize).min(RINGS - 1);
            let sector = (azimuth / 360.0 * *sectors as f32).round() as usize % sectors;
            values[ring * sectors + sector].map(|v| (v * k) as f32)
        })
    }

    /// The simulation gets less than the calculated brake force.
    pub fn is_brake_limited(&self, wind: f64) -> bool {
        -self.thrust() > MOST_BRAKE * 0.5 * Air::default().rho * wind * wind * self.rotor.disc_area()
    }

    /// Which design this is, among kept curves.
    pub fn title(&self, l: Lang) -> String {
        let p = &self.job.params;
        let m = self.job.metres;
        let unit = l.t("pal", "blades");
        l.digits(match p.kind {
            RotorKind::Propeller => format!("{:.3} × {:.3} m, {} {unit}, {:.0} {}", f64::from(p.diameter) * m, f64::from(p.pitch) * m, p.blades, p.rpm, rpm_name(l)),
            RotorKind::Helicopter => format!("{:.2} m, {} {unit}, {:.0} kg", f64::from(p.diameter) * m, p.blades, p.mass),
        })
    }
}

pub(crate) fn rpm_name(l: Lang) -> &'static str {
    l.t("dev/dk", "rpm")
}

/// Force per area on the air, pascals: `[against the axis, with the rotation]`, on `RINGS` rings of equal width from the
/// root of the blades to their tips and one or `SECTORS` azimuths.
struct Blow {
    sectors: usize,
    values: Vec<[f64; 2]>,
}

fn between(rows: &[[f64; 3]], r: f64) -> [f64; 2] {
    let i = rows.partition_point(|v| v[0] < r).clamp(1, rows.len() - 1);
    let (a, b) = (rows[i - 1], rows[i]);
    let t = ((r - a[0]) / (b[0] - a[0]).max(1e-12)).clamp(0.0, 1.0);
    [a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

impl Blow {
    fn of(rotor: &Rotor, now: &Now) -> Blow {
        let (radius, root, blades) = (rotor.radius, rotor.root, f64::from(rotor.blades));
        let at = |i: usize| root + (1.0 - root) * (i as f64 + 0.5) / RINGS as f64;
        // Rows of radius share, thrust and tangential force per metre of radius, all blades together.
        let (rows, want): (Vec<Vec<[f64; 3]>>, _) = match now {
            Now::Axial(a) => (vec![a.rings.iter().map(|r| [r.r, r.thrust, r.torque / (r.r * radius)]).collect()], [a.thrust, a.torque]),
            Now::Forward(f) => {
                let count = f.disc.iter().take_while(|c| c.azimuth == f.disc[0].azimuth).count();
                let turns: Vec<&[Cell]> = f.disc.chunks(count).collect();
                let row = |k: usize| turns[k % turns.len()].iter();
                // The azimuths of the table lie between those of the blade elements.
                let middle = |k: usize| {
                    row(k + turns.len() - 1).zip(row(k)).map(|(a, b)| [a.r, 0.5 * blades * (a.thrust + b.thrust), 0.5 * blades * (a.drag + b.drag)]).collect()
                };
                ((0..turns.len()).map(middle).collect(), [f.thrust, f.torque])
            }
        };
        let sectors = rows.len();
        let mut values: Vec<[f64; 2]> =
            (0..RINGS * sectors).map(|k| between(&rows[k % sectors], at(k / sectors)).map(|v| v / (TAU * at(k / sectors) * radius))).collect();
        // The same thrust and torque as the blade elements, whatever the interpolation lost.
        let ring = TAU * radius * radius * (1.0 - root) / (RINGS * sectors) as f64;
        let mut sum = [0.0; 2];
        for (k, v) in values.iter().enumerate() {
            let r = at(k / sectors);
            sum = [sum[0] + v[0] * r * ring, sum[1] + v[1] * r * ring * r * radius];
        }
        for c in 0..2 {
            let k = want[c] / sum[c];
            if (0.5..2.0).contains(&k) {
                values.iter_mut().for_each(|v| v[c] *= k);
            }
        }
        Blow { sectors, values }
    }
}

/// Polars of sections, one for every Reynolds number of a fixed series, so that a small change of the
/// rotor finds those of the last one.
type Cache = Vec<((Profile, [u64; 2]), Arc<Polar>)>;
const RE_STEP: f64 = 1.8;

fn sections(cache: &mut Cache, rotor: &Rotor, job: &Job, re: [f64; 2]) -> Result<Vec<Section>, Problem> {
    let profile = &job.params.section;
    let step = |re: f64| (re.clamp(1e4, 5e7) / 1e4).ln() / RE_STEP.ln();
    let (low, high) = (step(re[0]).floor() as i32, step(re[1]).ceil() as i32);
    let air = (u64::from(job.ncrit.to_bits()) << 32) | u64::from(job.trip.to_bits());
    let key = |k: i32| (profile.clone(), [k as u64, air]);
    let fail = || Problem::Section(profile.label(), re);
    let foil = Foil::new(&wing::polars::outline(profile)).map_err(|_| fail())?;
    let missing: Vec<i32> = (low..=high).filter(|k| !cache.iter().any(|c| c.0 == key(*k))).collect();
    if !missing.is_empty() {
        let conditions: Vec<Conditions> = missing
            .iter()
            .map(|k| Conditions { re: 1e4 * RE_STEP.powi(*k), ncrit: f64::from(job.ncrit), trip: [f64::from(job.trip); 2], ..Default::default() })
            .collect();
        for (k, polar) in missing.iter().zip(foil::polars(&foil, &conditions, &Section::angles())) {
            cache.push((key(*k), Arc::new(polar)));
        }
    }
    let polars: Vec<Polar> = (low..=high).filter_map(|k| cache.iter().find(|c| c.0 == key(k)).map(|c| (*c.1).clone())).collect();
    // Enough for four rotors and some steps of undo.
    if cache.len() > 160 {
        cache.drain(..cache.len() - 160);
    }
    Section::from_polars(&profile.label(), foil.facts().thickness, &polars, rotor.aspect()).map(|s| vec![s]).map_err(|_| fail())
}

/// Drag area of a helicopter of this mass, m2: the usual rule, area with the mass to the power 2/3. 0.45 m2 for 620 kg.
pub fn usual_drag_area(mass: f64) -> f64 {
    0.0062 * mass.powf(2.0 / 3.0)
}

fn run(job: Job, cache: &mut Cache) -> Result<RotorReport, Problem> {
    let clock = std::time::Instant::now();
    let air = Air::default();
    let rotor = job.params.blade(job.metres);
    let rpm = f64::from(job.params.rpm).clamp(1.0, 1e6);
    let turns = rpm / 60.0 * 2.0 * rotor.radius;
    let tip = turns * PI;
    let climb = -job.lean * job.speed;
    let o = AxialOptions::default();
    let report = |now: Now, curve, flight, rotor: Rotor| {
        let blow = Blow::of(&rotor, &now);
        RotorReport { job: job.clone(), rotor, now, curve, flight, blow, milliseconds: clock.elapsed().as_secs_f32() * 1e3 }
    };
    match job.params.kind {
        RotorKind::Propeller => {
            // Without slip the advance ratio is pitch over diameter; the thrust ends a little beyond.
            let far = (1.5 * f64::from(job.params.pitch / job.params.diameter) + 0.4).clamp(0.5, 6.0);
            let sections = sections(cache, &rotor, &job, rotor.reynolds(rpm, (far * turns).max(climb.abs()), &air))?;
            let now = axial(&rotor, &sections, &air, &Axial { speed: climb, rpm, collective: 0.0 }, &o).map_err(Problem::Other)?;
            let sweep_to = |end: f64| {
                let points: Vec<Axial> = (0..=60).map(|i| Axial { speed: end * turns * f64::from(i) / 60.0, rpm, collective: 0.0 }).collect();
                sweep(&rotor, &sections, &air, &points, &o).map_err(Problem::Other)
            };
            let mut curve = sweep_to(far)?;
            if let Some(end) = curve.iter().position(|p| p.ct <= 0.0).filter(|i| *i > 3) {
                let (a, b) = (&curve[end - 1], &curve[end]);
                curve = sweep_to(a.j + (b.j - a.j) * a.ct / (a.ct - b.ct))?;
            }
            Ok(report(Now::Axial(now), curve, None, rotor))
        }
        RotorKind::Helicopter => {
            let top = (FASTEST * tip).max(1.05 * job.speed);
            let sections = sections(cache, &rotor, &job, rotor.reynolds(rpm, top, &air))?;
            let mass = f64::from(job.params.mass).clamp(1e-3, 1e6);
            let drag_area = job.params.drag_area.map_or_else(|| usual_drag_area(mass), f64::from);
            let craft = Helicopter {
                rotor,
                rpm,
                mass,
                drag_area,
                extra: f64::from(job.params.extra),
                power: job.params.power.filter(|p| *p > 0.0).map(|p| 1e3 * f64::from(p)),
                engine: Engine::Constant,
            };
            let performance = craft.performance(&sections, &air, FASTEST * tip).map_err(Problem::Other)?;
            if performance.hover.is_none() {
                return Err(Problem::TooHeavy);
            }
            let level = craft.cruise(&sections, &air, job.speed).ok();
            let ceiling = craft.power.and_then(|_| craft.hover_ceiling(&sections));
            let now = if job.speed < HOVERING * tip {
                Now::Axial(axial_trim(&craft.rotor, &sections, &air, 0.0, rpm, craft.weight(), &o).map_err(|_| Problem::TooHeavy)?)
            } else {
                // Carries the weight with the disc as it stands in the scene. The losses of the inflow are those of the same rotor in hover.
                let still = axial_trim(&craft.rotor, &sections, &air, 0.0, rpm, craft.weight(), &o).map_err(|_| Problem::TooHeavy)?;
                let ideal = still.thrust * (still.thrust / (2.0 * air.rho * craft.rotor.disc_area())).sqrt();
                let options = ForwardOptions { induced: (still.split.induced / ideal).clamp(1.0, 2.0), map: true, azimuths: SECTORS, ..Default::default() };
                let upright = (1.0 - job.lean * job.lean).sqrt().max(0.5);
                let at = k3d_aero::rotor::Forward { speed: job.speed, alpha: job.lean.clamp(-1.0, 1.0).asin().to_degrees(), rpm, aim: Aim::Thrust(craft.weight() / upright) };
                Now::Forward(forward(&craft.rotor, &sections, &air, &at, &options).map_err(|_| Problem::TooHeavy)?)
            };
            Ok(report(now, vec![], Some(Flight { performance, level, ceiling, drag_area }), craft.rotor))
        }
    }
}

type Answer = Vec<(usize, Result<Arc<RotorReport>, Problem>)>;

/// The worker thread, which starts with the first rotor, and the newest results.
#[derive(Default)]
pub struct Rotors {
    worker: Option<(mpsc::Sender<Vec<Job>>, mpsc::Receiver<(Vec<Job>, Answer)>)>,
    /// What the worker is busy with.
    asked: Option<Vec<Job>>,
    /// What `reports` are the answer to.
    done: Vec<Job>,
    /// By object.
    pub reports: Answer,
    /// Curves to compare with, oldest first.
    pub kept: Vec<Arc<RotorReport>>,
}

fn work(jobs: Vec<Job>, cache: &mut Cache) -> (Vec<Job>, Answer) {
    let one = |job: &Job, cache: &mut Cache| {
        let work = std::panic::AssertUnwindSafe(|| run(job.clone(), cache));
        std::panic::catch_unwind(work).unwrap_or_else(|_| Err(Problem::Other("the rotor analysis failed".into())))
    };
    let answers = jobs.iter().map(|job| (job.object, one(job, cache).map(Arc::new))).collect();
    (jobs, answers)
}

impl Rotors {
    fn worker(&mut self) -> &(mpsc::Sender<Vec<Job>>, mpsc::Receiver<(Vec<Job>, Answer)>) {
        self.worker.get_or_insert_with(|| {
            let (requests, inbox) = mpsc::channel::<Vec<Job>>();
            let (outbox, results) = mpsc::channel();
            std::thread::spawn(move || {
                let mut cache = Cache::new();
                while let Ok(jobs) = inbox.recv() {
                    if outbox.send(work(jobs, &mut cache)).is_err() {
                        break;
                    }
                }
            });
            (requests, results)
        })
    }

    /// Ask for the rotors as they are now, one question at a time. If there is news, returns whether it is about more
    /// than another attitude.
    pub(crate) fn follow(&mut self, jobs: Vec<Job>) -> Option<bool> {
        let mut news = None;
        if self.asked.is_some()
            && let Some(answer) = self.worker.as_ref().and_then(|w| w.1.try_recv().ok())
        {
            let others = !self.is_about(&answer.0);
            self.take(answer);
            news = Some(others);
        }
        if jobs.is_empty() {
            news = news.or((!self.reports.is_empty()).then_some(true));
            self.reports.clear();
            self.done.clear();
        } else if self.asked.is_none() && jobs != self.done {
            self.asked = self.worker().0.send(jobs.clone()).ok().map(|()| jobs);
        }
        news
    }

    fn take(&mut self, (jobs, reports): (Vec<Job>, Answer)) {
        self.asked = None;
        self.done = jobs;
        self.reports = reports;
    }

    /// Wait for the answer to `jobs`; for pictures without a window.
    pub(crate) fn finish(&mut self, jobs: Vec<Job>) {
        while !self.is_current(&jobs) {
            self.follow(jobs.clone());
            match self.worker.as_ref().filter(|_| self.asked.is_some()).map(|w| w.1.recv()) {
                Some(Ok(answer)) => self.take(answer),
                // Taken just now, or nobody is there to answer.
                None => continue,
                Some(Err(_)) => return,
            };
        }
    }

    pub(crate) fn is_current(&self, jobs: &[Job]) -> bool {
        self.done == jobs
    }

    /// The answers are about these rotors, whatever their attitude.
    pub(crate) fn is_about(&self, jobs: &[Job]) -> bool {
        self.done.len() == jobs.len() && self.done.iter().zip(jobs).all(|(a, b)| (a.object, &a.params, a.metres, a.speed) == (b.object, &b.params, b.metres, b.speed))
    }

    pub fn is_busy(&self) -> bool {
        self.asked.is_some()
    }

    pub fn good(&self) -> impl Iterator<Item = &Arc<RotorReport>> {
        self.reports.iter().filter_map(|(_, r)| r.as_ref().ok())
    }

    pub fn of(&self, object: usize) -> Option<&Result<Arc<RotorReport>, Problem>> {
        self.reports.iter().find(|r| r.0 == object).map(|r| &r.1)
    }

    /// Keep the curve of a rotor. The same one only once.
    pub fn keep(&mut self, report: &Arc<RotorReport>) {
        if self.kept.iter().any(|k| Arc::ptr_eq(k, report)) {
            return;
        }
        self.kept.push(report.clone());
        if self.kept.len() > wing::MOST_KEPT {
            self.kept.remove(0);
        }
    }
}

/// Slowest wind of the tunnel, cells per step. Hover needs 0.007; only blades that stir the air far more than they push it,
/// such as with supersonic tips, would ask for less. Then the solver holds a part of the load back.
const SLOWEST: f32 = 0.002;

/// How the tunnel runs with rotors in it.
#[derive(Clone, Copy, PartialEq, Debug, Serialize, Deserialize)]
pub struct Pace {
    /// Inlet speed, cells per step.
    pub inlet: f32,
    /// Speed over which all fields and coefficients are taken, cells per step.
    pub unit: f32,
}

impl Pace {
    /// `wake`: fastest slipstream over the wind. The grid allows `WAKE_MAX`, so a strong rotor needs a slow
    /// wind; the picture and the numbers are then measured in half the speed of the slipstream. In steps of
    /// 5 %, so that a small change of the load leaves the flow alone.
    pub(crate) fn new(chosen: f32, wake: f32) -> Pace {
        let step = 1.05f32.ln();
        let wake = ((wake.max(1.0).ln() / step - 1e-3).ceil() * step).exp();
        let inlet = chosen.min((WAKE_MAX / wake).max(SLOWEST));
        Pace { inlet, unit: inlet * (0.5 * wake).max(1.0) }
    }

    /// Not all of the load fits on the grid.
    pub(crate) fn is_short_of(&self, wake: f32) -> bool {
        self.inlet * wake > 1.01 * WAKE_MAX
    }

    /// The wind in the unit of the fields, 1 without strong rotors.
    pub fn wind(&self) -> f32 {
        self.inlet / self.unit
    }
}

/// What stands in the picture about how rotors act on the flow. `wind` is that of the tunnel in m/s.
pub fn flow_notes(l: Lang, pace: &Pace, wind: f32, hovering: bool) -> Vec<String> {
    let mut lines = vec![l.t("Akış: itici disk, kuvvet hızlı hesaptan", "Flow: actuator disc, force from the fast analysis").to_string()];
    if hovering {
        lines.push(match l {
            Lang::Turkish => format!("Durgun hava yerine {wind:.1} m/s hafif rüzgâr (çözücü istiyor, etkisi %5'in altında)"),
            Lang::English => format!("A light wind of {wind:.1} m/s stands for still air (the solver needs it, effect below 5%)"),
        });
    }
    if pace.wind() < 0.999 {
        let unit = wind / pace.wind();
        lines.push(match l {
            Lang::Turkish => format!("Renkler V₀ = {unit:.1} m/s ile: rotorun ürettiği akımın hızı"),
            Lang::English => format!("Colours over V₀ = {unit:.1} m/s: the speed of the air that the rotor moves"),
        });
    }
    lines.into_iter().map(|t| l.digits(t)).collect()
}

pub fn problem_text(problem: &Problem, l: Lang) -> String {
    match problem {
        Problem::Section(name, re) => {
            let [a, b] = re.map(|r| l.short_re(r as f32));
            match l {
                Lang::Turkish => format!("{name} kesiti için Re {a} ile {b} arasında çözüm bulunamadı. Kesiti, veteri ya da devri değiştirin."),
                Lang::English => format!("No solution was found for the section {name} between Re {a} and {b}. Change the section, the chord or the rotation."),
            }
        }
        Problem::TooHeavy => l.t(
            "Rotor bu ağırlığı taşıyamıyor: pallar daha önce kopuyor. Devri, çapı ya da veteri artırın veya kütleyi azaltın.",
            "The rotor cannot carry this weight: the blades stall before. Raise rotation, diameter or chord, or reduce the mass.",
        ).into(),
        Problem::Other(_) => l.t("Bu rotor için çözüm bulunamadı. Ölçüleri olağandışı olabilir.", "No solution was found for this rotor. Its dimensions may be unusual.").into(),
    }
}

/// What the reader has to know before trusting the numbers.
pub fn warnings(r: &RotorReport, l: Lang) -> Vec<String> {
    let mut out = vec![];
    let mut say = |tr: String, en: String| out.push(l.digits(l.t(&tr, &en).to_string()));
    if r.is_compressed() {
        let m = r.tip_mach();
        say(format!("Uçta Mach {m:.2}: hava sıkışıyor, gerçek güç daha yüksek."), format!("Mach {m:.2} at the tip: the air compresses, the real power is higher."));
    }
    match &r.now {
        Now::Axial(a) => {
            if a.stalled_share() > 0.1 {
                let [tr, en] = [Lang::Turkish, Lang::English].map(|l| l.percent(100.0 * a.stalled_share() as f32, 0));
                say(format!("Palın {tr} kadarında akış kopmuş (grafikte kırmızı)."), format!("The flow has separated on {en} of the blade (red in the plot)."));
            }
            match a.state {
                State::VortexRing => say("Rotor kendi izinin içine iniyor (girdap halkası): sayılar yalnız fikir verir.".into(), "The rotor sinks into its own wake (vortex ring): the numbers are only a guide.".into()),
                State::Windmill => say("Rüzgâr pervaneyi döndürüyor: güç vermiyor, alıyor.".into(), "The wind drives the propeller: it takes power from the air.".into()),
                State::Brake => say("Bu devirde pervane çekmiyor, frenliyor. Devri artırın.".into(), "At this rotation the propeller brakes instead of pulling. Raise the rotation.".into()),
                State::Propeller => {}
            }
        }
        Now::Forward(f) => {
            if f.stall_warning() {
                say("Geri giden palda kopma: bu hız rotorun sınırına yakın.".into(), "Stall on the retreating blade: this speed is near the limit of the rotor.".into());
            }
        }
    }
    if r.is_propeller() && r.job.speed > 0.0 && r.job.lean.abs() < STRAIGHT {
        let angle = 90.0 - r.job.lean.abs().asin().to_degrees();
        say(format!("Pervane rüzgâra {angle:.0}° eğik: yandan gelen hava hesapta yok."), format!("The propeller stands {angle:.0}° to the wind: the air from the side is left out."));
    }
    let width = r.width();
    if width > WIDE_BLADE {
        say(
            format!("Pal kısa ve geniş (veter/yarıçap {width:.2}): itki %45'e kadar fazla çıkabilir."),
            format!("The blade is short and wide (chord over radius {width:.2}): the thrust can be up to 45% too high."),
        );
    }
    let re = f64::from(r.job.params.rpm) * std::f64::consts::PI / 30.0 * 0.75 * r.rotor.radius * r.rotor.at(0.75).0 / 1.46e-5;
    if re < LOW_RE {
        let k = re / 1e3;
        say(format!("Pal çok küçük ya da yavaş (Re {k:.0} bin): kesit hesabı burada güvenilmez."), format!("The blade is very small or slow (Re {k:.0}k): the section solver is unreliable here."));
    }
    out
}

/// Metres per scene unit, from the real size of the mean chord, or of the rotor where one leads.
pub fn metres(real: f32, reference: f32) -> f32 {
    real / reference.max(1e-5)
}

/// Rotation at which a propeller flies well at this speed: at 70 % of the advance ratio without slip.
pub(crate) fn sensible_rpm(p: &RotorParams, metres: f32, speed: f32) -> f32 {
    let d = (p.diameter * metres).max(1e-4);
    let tip_speed = |v: f32| 60.0 * v / (std::f32::consts::PI * d);
    let rpm = match p.kind {
        RotorKind::Propeller if speed > 0.5 && p.pitch > 0.05 * p.diameter => 60.0 * speed / (0.7 * p.pitch * metres),
        RotorKind::Propeller => tip_speed(110.0),
        RotorKind::Helicopter => tip_speed(if d < 3.0 { 110.0 } else { 200.0 }),
    };
    // A round number, below a tip Mach number of 0.7.
    let rpm = rpm.min(tip_speed(240.0)).max(10.0);
    let digit = 10f32.powf(rpm.log10().floor() - 1.0);
    (rpm / digit).round() * digit
}

/// The other kind with the same diameter and sensible proportions.
pub fn converted(p: &RotorParams, kind: RotorKind, metres: f32, speed: f32) -> RotorParams {
    let naca = |code: &str| Profile::Naca(code.into());
    let mut out = RotorParams { kind, ..p.clone() };
    match kind {
        RotorKind::Propeller => (out.chord, out.pitch, out.taper, out.section) = (0.06 * p.diameter, 0.6 * p.diameter, 0.5, naca("4412")),
        RotorKind::Helicopter => (out.chord, out.twist_deg, out.taper, out.section) = (0.035 * p.diameter, -8.0, 1.0, naca("0015")),
    }
    out.rpm = sensible_rpm(&out, metres, speed);
    if kind == RotorKind::Helicopter {
        // Blades that work at a lift coefficient of about 0.5.
        let r = out.blade(f64::from(metres));
        let tip = f64::from(out.rpm) * PI / 30.0 * r.radius;
        let thrust = 0.075 * r.solidity() * 1.225 * r.disc_area() * tip * tip;
        out.mass = ((thrust / GRAVITY) as f32).clamp(0.05, 5e4);
    }
    out
}

/// Give rotors from an old file, whose propeller had no real rotation, one that suits their size and speed. Its
/// animation goes: the blades turn by themselves now.
pub(crate) fn adopt(scene: &mut Scene, real: f32, speed: f32) {
    let metres = metres(real, scene.reference().chord);
    let mut changed = false;
    for o in &mut scene.objects {
        let scale = o.base.scale;
        if let Shape::Rotor(p) = &mut o.shape
            && p.is_unset()
        {
            p.rpm = sensible_rpm(p, metres * scale, speed);
            (o.spin, changed) = (0.0, true);
        }
    }
    let moves = |o: &Object| o.spin != 0.0 || !o.keys.is_empty();
    if changed && !scene.objects.iter().any(moves) {
        scene.loop_len = 0.0;
    }
}

/// Discs that the solver takes at the same time.
pub const MOST: usize = MAX_DISCS;

#[cfg(test)]
pub(crate) fn report_for(job: Job) -> Result<RotorReport, Problem> {
    static POLARS: std::sync::Mutex<Cache> = std::sync::Mutex::new(Cache::new());
    run(job, &mut POLARS.lock().unwrap_or_else(|e| e.into_inner()))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use k3d_geom::presets;
    use k3d_sim::Disc;

    /// Propeller or rotor alone, its diameter in metres.
    pub(crate) fn job(params: RotorParams, diameter: f64, speed: f64) -> Job {
        let lean = if params.kind == RotorKind::Propeller { -1.0 } else { 0.0 };
        Job { object: 0, metres: diameter / f64::from(params.diameter), params, speed, lean, ncrit: 9.0, trip: 1.0 }
    }

    pub(crate) fn preset(name: &str) -> RotorParams {
        let s = presets::get(name).unwrap();
        s.main_rotor().unwrap().0.clone()
    }

    #[test]
    fn the_propeller_of_the_preset_flies() {
        let r = report_for(job(preset("propeller"), 0.254, 10.0)).unwrap();
        let Now::Axial(a) = &r.now else { panic!() };
        println!("{} N, {} W, J {}, eta {:?}, {} ms", a.thrust, a.power, a.j, a.efficiency, r.milliseconds);
        assert!((0.5..6.0).contains(&a.thrust) && (0.5..0.85).contains(&a.efficiency.unwrap()));
        assert!((r.advance_ratio() - a.j).abs() < 1e-9 && r.curve.len() == 61);
        assert!(r.curve[0].j == 0.0 && r.curve[0].figure_of_merit.is_some() && r.curve[60].ct.abs() < 0.01);
    }

    /// The propeller of NACA Report 640 (10 ft, 15 degrees at 75 %, 1200 rpm) as the scene describes it gives the curve that
    /// `rotor_compare propeller` of k3d-aero prints beside the measured one; here made by hand in the same way.
    #[test]
    fn the_curve_is_that_of_the_example() {
        let (diameter, radius) = (3.048f64, 1.524f64);
        let pitch = TAU * 0.75 * radius * 15f64.to_radians().tan();
        let p = RotorParams {
            // In scene units of any size.
            diameter: 2.0,
            blades: 2,
            chord: (0.123 * radius / 1.524) as f32,
            pitch: (pitch / 1.524) as f32,
            taper: 0.4,
            section: Profile::Naca("3409".into()),
            rpm: 1200.0,
            ..Default::default()
        };
        let r = report_for(job(p, diameter, 24.4)).unwrap();
        let air = Air::default();
        let rotor = Rotor::propeller(&Simple { diameter, blades: 2, pitch, chord: 0.123 * radius, taper: 0.4 });
        let sections = rotor.sections(&[("3409".into(), Foil::naca("3409").unwrap())], rotor.reynolds(1200.0, 0.8 * 20.0 * diameter, &air), &Conditions::default()).unwrap();
        let mut most = 0.0f64;
        for q in r.curve.iter().filter(|q| q.efficiency.is_some() && q.j < 0.68) {
            let own = axial(&rotor, &sections, &air, &Axial { speed: q.operating.speed, rpm: 1200.0, collective: 0.0 }, &AxialOptions::default()).unwrap();
            most = most.max((own.efficiency.unwrap() - q.efficiency.unwrap()).abs()).max((own.ct - q.ct).abs()).max((own.cp - q.cp).abs());
        }
        println!("largest difference {most:.4}; at J {:.3} efficiency {:?}", r.advance_ratio(), r.curve.iter().filter_map(|q| q.efficiency).fold(0.0, f64::max));
        assert!(most < 0.004, "{most}");
    }

    /// Thrust and torque of the disc that the solver gets are those of the blade elements, in axial and
    /// in forward flight, whatever the wind that they are referred to.
    #[test]
    fn the_disc_carries_what_the_blades_do() {
        let helicopter = preset("helicopter");
        for (job, wind) in [
            (job(preset("propeller"), 0.254, 10.0), 10.0),
            (job(preset("propeller"), 0.254, 0.0), 0.9),
            (job(helicopter.clone(), 7.7, 0.0), 0.7),
            (job(helicopter.clone(), 7.7, 30.0), 30.0),
            (Job { lean: -0.1, ..job(helicopter, 7.7, 45.0) }, 45.0),
        ] {
            let r = report_for(job).unwrap();
            let (thrust, torque) = match &r.now {
                Now::Axial(a) => (a.thrust, a.torque),
                Now::Forward(f) => (f.thrust, f.torque),
            };
            let radius = r.rotor.radius as f32;
            let disc = Disc { hub: r.rotor.root as f32 * radius, load: r.table(wind), ..Disc::uniform(glam::Vec3::ZERO, radius, 0.0) };
            let q = 0.5 * 1.225 * wind * wind;
            let [a, b] = disc.asked().map(|v| f64::from(v) * q);
            println!("{thrust:.3} {a:.3} N, {torque:.4} {b:.4} N m, {} ms", r.milliseconds);
            assert!((a / thrust - 1.0).abs() < 0.01 && (b / torque - 1.0).abs() < 0.02);
        }
        // More lift on the advancing side? No: trimmed, the disc carries evenly from side to side, front to back.
        let r = report_for(super::tests::job(preset("helicopter"), 7.7, 30.0)).unwrap();
        let half = |from: f64| -> f64 {
            let Now::Forward(f) = &r.now else { panic!() };
            f.disc.iter().filter(|c| (c.azimuth - from).rem_euclid(360.0) < 180.0).map(|c| c.thrust * c.r).sum()
        };
        assert!((half(0.0) / half(180.0) - 1.0).abs() < 0.2, "{} {}", half(0.0), half(180.0));
    }

    #[test]
    fn a_strong_rotor_slows_the_wind_and_keeps_the_scale() {
        let p = Pace::new(0.08, 1.4);
        assert!(p.inlet == 0.08 && p.unit == 0.08 && p.wind() == 1.0);
        // Hover: the slipstream is twenty times as fast as the breeze that is left.
        let p = Pace::new(0.08, 20.0);
        assert!((0.0075..=0.008).contains(&p.inlet) && (p.unit - 0.08).abs() < 1e-3, "{p:?}");
        // Little changes of the load do not touch the flow, and the limit holds everywhere.
        assert_eq!(Pace::new(0.08, 20.1), Pace::new(0.08, 20.2));
        for i in 0..200 {
            let wake = 1.0 + 0.1 * i as f32;
            assert!(Pace::new(0.12, wake).inlet * wake <= WAKE_MAX * 1.0001);
        }
        let p = Pace::new(0.08, 500.0);
        assert!(p.inlet == SLOWEST && p.is_short_of(500.0) && !Pace::new(0.08, 20.0).is_short_of(20.0));
    }

    #[test]
    fn hover_is_named_and_measured_in_its_own_speed() {
        let notes = |wake: f32, wind: f32, hovering: bool| [Lang::Turkish, Lang::English].map(|l| flow_notes(l, &Pace::new(0.08, wake), wind, hovering));
        // Cruise: the wind measures everything, and there is nothing more to say.
        assert!(notes(1.5, 10.0, false).iter().all(|n| n.len() == 1));
        let [tr, en] = notes(20.0, 0.73, true);
        assert_eq!((tr.len(), en.len()), (3, 3));
        assert!(tr[1].contains("Durgun hava yerine 0,7 m/s") && en[1].contains("light wind of 0.7 m/s stands for still air"));
        // Half the speed of the slipstream, about 0.73 * 20 / 2.
        assert!(tr[2].contains("V₀ = 7,") && en[2].contains("V₀ = 7."), "{} {}", tr[2], en[2]);
        // Fast in the wake of a light aircraft, but no hover.
        assert_eq!(notes(3.5, 5.0, false)[0].len(), 2);
        // The wind that is left is a tenth of the induced speed.
        let r = report_for(job(preset("helicopter"), 7.7, 0.0)).unwrap();
        assert!((r.least_wind() / r.hover_speed() - CALM).abs() < 1e-12 && (0.5..1.0).contains(&r.least_wind()));
    }

    #[test]
    fn an_old_scene_gets_a_sensible_rotation() {
        let old = r#"{"objects":[{"name":"propeller","shape":{"Propeller":{"diameter":2.0,"blades":3,"chord":0.22,"pitch_deg":22.0,"hub":0.32}},"spin":0.5}],"loop_len":2.0}"#;
        let mut s = Scene::from_json(old).unwrap();
        adopt(&mut s, 0.25, 10.0);
        let Shape::Rotor(p) = &s.objects[0].shape else { panic!() };
        assert!((1000.0..20000.0).contains(&p.rpm) && s.objects[0].spin == 0.0 && s.loop_len == 0.0, "{}", p.rpm);
        let r = report_for(job(p.clone(), 0.25, 10.0)).unwrap();
        assert!(r.thrust() > 0.0, "it pulls now");
        // One that was saved with its rotation keeps it.
        let before = s.clone();
        adopt(&mut s, 0.5, 30.0);
        assert_eq!(s, before);
    }

    #[test]
    fn the_other_kind_works_as_well() {
        let speed = 10.0;
        let h = converted(&preset("propeller"), RotorKind::Helicopter, 0.127, speed);
        let r = report_for(job(h.clone(), 0.254, 3.0)).unwrap();
        assert!(r.flight.is_some() && (r.thrust() / GRAVITY / f64::from(h.mass) - 1.0).abs() < 0.01);
        let p = converted(&preset("helicopter"), RotorKind::Propeller, 1.0, 40.0);
        assert!(report_for(job(p, 7.7, 40.0)).unwrap().thrust() > 0.0);
        // Too heavy: a reason instead of numbers.
        assert_eq!(report_for(job(RotorParams { mass: 9000.0, ..preset("helicopter") }, 7.7, 0.0)).err(), Some(Problem::TooHeavy));
    }
}
