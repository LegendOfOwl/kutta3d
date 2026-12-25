//! What one measure of the main wing does to the airplane: the same scene with that measure changed step by step,
//! everything else as it is. Lengths keep the scale of the present design, so a longer span is a longer span in
//! metres.
//!
//! Every design is compared twice: at its own best glide, and carrying one load at the speed of the settings, by
//! default the load that the present design carries at its best glide. The second tells the price: bending at the
//! root, speed of the stall.

use super::{AIR_DENSITY, AIR_VISCOSITY, Problem, Settings, model, polars::Cache, scale_of, stalls};
use k3d_aero::{
    performance::smooth,
    wing::{self, Flight, Options, VlmResult},
};
use k3d_geom::{
    scene::{Scene, Shape},
    wing::WingParams,
};
use std::sync::{Arc, mpsc};

/// The most designs along the range, besides the present one.
const MOST: f32 = 13.0;

/// What is changed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Measure {
    Span,
    Taper,
    Twist,
    Sweep,
}

impl Measure {
    pub const ALL: [Measure; 4] = [Measure::Span, Measure::Taper, Measure::Twist, Measure::Sweep];

    /// With breaks every station has a chord of its own, so there is no one taper.
    pub fn suits(self, p: &WingParams) -> bool {
        self != Measure::Taper || p.breaks.is_empty()
    }

    pub fn of(self, p: &WingParams) -> f32 {
        match self {
            Measure::Span => p.span,
            Measure::Taper => p.taper,
            Measure::Twist => p.twist_deg,
            Measure::Sweep => p.sweep_deg,
        }
    }

    /// The wing with another value. With `same_area` its chords make up for a change of the area.
    pub fn put(self, p: &WingParams, value: f32, same_area: bool) -> WingParams {
        let mut new = p.clone();
        match self {
            Measure::Span => {
                new.span = value;
                if same_area {
                    new.chord *= p.span / value;
                }
            }
            Measure::Taper => {
                new.taper = value;
                if same_area {
                    new.chord *= (1.0 + p.taper) / (1.0 + value);
                }
            }
            // The breaks turn and move along, so that the wing keeps its character.
            Measure::Twist => {
                new.twist_deg = value;
                new.breaks.iter_mut().for_each(|b| b.twist_deg += (value - p.twist_deg) * b.at);
            }
            Measure::Sweep => {
                new.sweep_deg = value;
                new.breaks.iter_mut().for_each(|b| b.sweep_deg += value - p.sweep_deg);
            }
        }
        new
    }

    /// Whether the area of the wing would change with it.
    pub fn changes_area(self) -> bool {
        matches!(self, Measure::Span | Measure::Taper)
    }

    /// Round values around the present one, within what the fields of the wing allow.
    pub fn values(self, p: &WingParams, same_area: bool) -> Vec<f32> {
        let now = self.of(p);
        let (low, high) = match self {
            Measure::Span => {
                let (mut low, mut high) = ((0.6 * now).max(0.5), (1.6 * now).min(16.0));
                if same_area {
                    // The chord stays within its field as well.
                    (low, high) = (low.max(now * p.chord / 4.0), high.min(now * p.chord / 0.2));
                }
                (low, high)
            }
            Measure::Taper => (0.2, 1.0),
            Measure::Twist => (-8.0, 4.0),
            Measure::Sweep => (-10.0, 40.0),
        };
        let raw = (high - low) / MOST;
        let decade = 10f32.powf(raw.log10().floor());
        let step = [1.0, 2.0, 5.0, 10.0].into_iter().map(|m| m * decade).find(|s| *s >= raw).unwrap_or(raw);
        let (first, last) = ((low / step - 1e-3).ceil() as i32, (high / step + 1e-3).floor() as i32);
        // Without the last digits of the product, which would stand in the fields.
        (first..=last).map(|i| (i as f32 * step * 1e4).round() * 1e-4).map(|v| format!("{v:.4}").parse().unwrap_or(v)).collect()
    }
}

/// One design.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    pub value: f32,
    /// The best glide: lift to drag, and where it is flown.
    pub best: f32,
    pub alpha: f32,
    pub cl: f32,
    /// With the load of the present design. None where it would have to fly beyond its first stall.
    pub loaded: Option<Loaded>,
    /// Slowest speed at which the design carries that load, m/s. None if nothing stalled up to the last angle.
    pub slowest: Option<f32>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Loaded {
    pub lift_to_drag: f32,
    /// Of one half at the root, N m.
    pub bending: f32,
}

#[derive(Clone, PartialEq)]
pub struct Request {
    pub scene: Arc<Scene>,
    pub playhead: f32,
    pub settings: Settings,
    pub measure: Measure,
    pub same_area: bool,
    /// Newtons to carry. None: what the present design carries at its best glide.
    pub load: Option<f32>,
}

impl Request {
    /// The object and the wing that is changed: the one that the other analysis calls the main wing.
    pub fn wing(&self) -> Option<(usize, &WingParams)> {
        let parts = super::surfaces(&self.scene, self.playhead, 1.0);
        let i = parts.first().filter(|_| self.scene.reference().is_wing)?.object;
        let Shape::Wing(p) = &self.scene.objects[i].shape else { return None };
        Some((i, p))
    }
}

#[derive(Clone, Debug)]
pub struct Outcome {
    /// Newtons that every design carries.
    pub load: f32,
    /// The present design.
    pub now: Point,
    /// In order of their values, `now` among them. While it is worked on, those that are done.
    pub points: Vec<Point>,
    pub done: bool,
}

/// The attached part of the polar of one design, and the lift coefficient at which it ends in a stall.
struct Flown {
    polar: Vec<VlmResult>,
    top: Option<f64>,
    area: f64,
}

fn fly(scene: &Scene, playhead: f32, scale: f64, s: &Settings, cache: &mut Cache) -> Result<Flown, Problem> {
    let model = model(scene, playhead, scale, s, [f64::from(s.speed); 2], cache)?;
    let sources = model.sources();
    let options = Options { wake_follows_flow: false, ..Default::default() };
    let base = Flight { speed: f64::from(s.speed), nu: f64::from(AIR_VISCOSITY), rho: f64::from(AIR_DENSITY), ..Default::default() };
    let at = |alphas: Vec<f64>| wing::polar(&model.plane, &sources, &base, &wing::Analysis::FixedSpeed { alphas }, &options);
    let mut polar = at(super::ALPHAS.map(f64::from).collect())?;
    let mut top = None;
    if let Some(i) = polar.iter().position(|p| p.flight.alpha >= 0.0 && stalls(p)) {
        let first = polar[i].flight.alpha;
        polar.truncate(i);
        // Whole degrees would make steps in the slowest speed. Of the finer ones only the last goes into the polar:
        // so close together the small bends of the section tables would count for more than the curve.
        let finer = at((1..10).map(|k| first - 1.0 + 0.1 * f64::from(k)).collect())?;
        polar.extend(finer.into_iter().take_while(|p| !stalls(p)).last());
        top = polar.last().map(|p| p.coef.cl);
    }
    Ok(Flown { polar, top, area: model.plane.reference.area })
}

impl Flown {
    /// Something of the polar at a lift coefficient. Straight lines between whole degrees would make steps in the curves.
    fn at(&self, cl: f64, f: impl Fn(&VlmResult) -> f64) -> Option<f64> {
        smooth(&self.polar.iter().map(|p| (p.coef.cl, f(p))).collect::<Vec<_>>(), cl)
    }

    /// Lift to drag, angle and lift coefficient of the best glide, between the calculated angles.
    fn best(&self) -> Option<[f64; 3]> {
        const FINER: usize = 40;
        let ratio = |cl: f64| self.at(cl, |p| p.coef.cd).map(|cd| [cl / cd, cl]);
        let between = self.polar.windows(2).flat_map(|w| {
            let (a, b) = (w[0].coef.cl, w[1].coef.cl);
            (0..=FINER).map(move |i| a + (b - a) * i as f64 / FINER as f64)
        });
        let [best, cl] = between.filter(|cl| *cl > 0.0).filter_map(ratio).max_by(|a, b| a[0].total_cmp(&b[0]))?;
        Some([best, self.at(cl, |p| p.flight.alpha)?, cl])
    }

    fn point(&self, value: f32, load: f64, speed: f64) -> Option<Point> {
        let [best, alpha, cl] = self.best()?;
        let wanted = load / (0.5 * f64::from(AIR_DENSITY) * speed * speed * self.area);
        let loaded = self.at(wanted, |p| p.coef.cd).zip(self.at(wanted, |p| p.root_bending));
        let loaded = loaded.map(|(cd, bending)| Loaded { lift_to_drag: (wanted / cd) as f32, bending: bending as f32 });
        let slowest = self.top.filter(|t| *t > 0.0).map(|t| (2.0 * load / (f64::from(AIR_DENSITY) * self.area * t)).sqrt() as f32);
        Some(Point { value, best: best as f32, alpha: alpha as f32, cl: cl as f32, loaded, slowest })
    }
}

/// Calls `tell` after every design; it answers whether to go on.
fn run(q: &Request, cache: &mut Cache, mut tell: impl FnMut(&Outcome) -> bool) -> Result<(), Problem> {
    let (object, wing) = q.wing().ok_or(Problem::NoWing)?;
    let s = &q.settings;
    let (scale, speed) = (scale_of(&q.scene, s), f64::from(s.speed));
    let present = fly(&q.scene, q.playhead, scale, s, cache)?;
    let glide = present.best().filter(|b| b[0] > 0.0).ok_or_else(|| Problem::Other("no lift".into()))?;
    let load = q.load.map_or(glide[2] * 0.5 * f64::from(AIR_DENSITY) * speed * speed * present.area, f64::from);
    let value = q.measure.of(wing);
    let now = present.point(value, load, speed).ok_or_else(|| Problem::Other("no polar".into()))?;
    let mut out = Outcome { load: load as f32, now, points: vec![now], done: false };
    for v in q.measure.values(wing, q.same_area).into_iter().filter(|v| (v - value).abs() > 1e-3) {
        if !tell(&out) {
            return Ok(());
        }
        let mut scene = (*q.scene).clone();
        scene.objects[object].shape = Shape::Wing(q.measure.put(wing, v, q.same_area));
        // A design without an answer leaves a gap, not an end.
        if let Some(p) = fly(&scene, q.playhead, scale, s, cache).ok().and_then(|f| f.point(v, load, speed)) {
            let at = out.points.partition_point(|p| p.value < v);
            out.points.insert(at, p);
        }
    }
    out.done = true;
    tell(&out);
    Ok(())
}

/// Owns the worker thread, which has polars of its own, and the newest results.
pub struct Sweeper {
    requests: mpsc::Sender<Request>,
    results: mpsc::Receiver<(Request, Result<Outcome, Problem>)>,
    asked: Option<Request>,
    pub outcome: Option<Result<Outcome, Problem>>,
}

impl Sweeper {
    pub fn spawn() -> Self {
        let (requests, inbox) = mpsc::channel::<Request>();
        let (outbox, results) = mpsc::channel();
        std::thread::spawn(move || {
            let mut cache = Cache::new();
            let mut next = None;
            while let Some(mut request) = next.take().or_else(|| inbox.recv().ok()) {
                while let Ok(newer) = inbox.try_recv() {
                    request = newer;
                }
                let work = std::panic::AssertUnwindSafe(|| {
                    run(&request, &mut cache, |o| {
                        // Something newer makes the rest worthless.
                        next = inbox.try_recv().ok();
                        next.is_none() && outbox.send((request.clone(), Ok(o.clone()))).is_ok()
                    })
                });
                let result = std::panic::catch_unwind(work).unwrap_or_else(|_| Err(Problem::Other("the sweep failed".into())));
                if let Err(e) = result
                    && outbox.send((request, Err(e))).is_err()
                {
                    break;
                }
            }
        });
        Sweeper { requests, results, asked: None, outcome: None }
    }

    /// Ask, unless that was the last question. Returns whether new results came in.
    pub fn follow(&mut self, request: Request) -> bool {
        let mut news = false;
        if self.asked.as_ref() != Some(&request) {
            self.asked = Some(request.clone());
            self.outcome = None;
            news = self.requests.send(request).is_ok();
        }
        self.collect() || news
    }

    /// Take in what has come. Also while nobody looks, or the question would stay open. Returns whether there was something.
    pub fn collect(&mut self) -> bool {
        let mut news = false;
        while let Ok((of, result)) = self.results.try_recv() {
            // Late answers to an earlier question.
            if self.asked.as_ref() == Some(&of) {
                self.outcome = Some(result);
                news = true;
            }
        }
        news
    }

    /// What the outcome is about.
    pub fn question(&self) -> Option<&Request> {
        self.asked.as_ref()
    }

    pub fn is_busy(&self) -> bool {
        self.asked.is_some() && !matches!(&self.outcome, Some(Err(_)) | Some(Ok(Outcome { done: true, .. })))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::{presets, profile::Profile, wing::planform};

    fn sweep(scene: Scene, settings: Settings, measure: Measure, same_area: bool) -> Outcome {
        let mut last = None;
        let q = Request { scene: Arc::new(scene), playhead: 0.0, settings, measure, same_area, load: None };
        let clock = std::time::Instant::now();
        run(&q, &mut Cache::new(), |o| {
            last = Some(o.clone());
            true
        })
        .unwrap();
        let o = last.unwrap();
        println!("{measure:?}, same area {same_area}, load {:.2} N, {} ms", o.load, clock.elapsed().as_millis());
        for p in &o.points {
            println!("  {:6.2}  L/D {:6.2} at {:4.1} deg, CL {:.3}  loaded {:?}  slowest {:?}", p.value, p.best, p.alpha, p.cl, p.loaded.map(|l| (l.lift_to_drag, l.bending)), p.slowest);
        }
        assert!(o.done && o.points.windows(2).all(|w| w[0].value < w[1].value) && o.points.contains(&o.now));
        o
    }

    fn wing_of(scene: &mut Scene) -> &mut WingParams {
        scene.objects.iter_mut().find_map(|o| if let Shape::Wing(p) = &mut o.shape { Some(p) } else { None }).unwrap()
    }

    fn plain_wing() -> Scene {
        let mut scene = presets::get("wing").unwrap();
        let p = wing_of(&mut scene);
        (p.root, p.sweep_deg, p.twist_deg, p.dihedral_deg) = (Profile::Naca("2412".into()), 0.0, 0.0, 0.0);
        scene
    }

    #[test]
    fn a_change_keeps_the_area_if_asked_and_the_rest_always() {
        for preset in ["wing", "airliner", "sailplane"] {
            let p = wing_of(&mut presets::get(preset).unwrap()).clone();
            for m in Measure::ALL.into_iter().filter(|m| m.suits(&p)) {
                let values = m.values(&p, true);
                println!("{preset} {m:?} {values:?}");
                assert!((6..=14).contains(&values.len()) && values.windows(2).all(|w| w[0] < w[1]));
                assert_eq!(m.put(&p, m.of(&p), true), p, "{preset} {m:?}");
                for value in [values[0], values[values.len() - 1]] {
                    let new = m.put(&p, value, true);
                    assert_eq!(m.of(&new), value);
                    let (a, b) = (planform(&p).area, planform(&new).area);
                    assert!((b / a - 1.0).abs() < 1e-4, "{preset} {m:?} {value}: {a} {b}");
                    assert!((0.199..4.001).contains(&new.chord), "{preset} {m:?} {value}: chord {}", new.chord);
                }
            }
        }
        let p = wing_of(&mut plain_wing()).clone();
        assert_eq!(Measure::Span.put(&p, 9.0, false).chord, p.chord);
        assert!(!Measure::Taper.suits(wing_of(&mut presets::get("sailplane").unwrap())));
    }

    /// A design of the sweep is the airplane one gets by typing the value in, in metres too.
    #[test]
    fn a_design_flies_like_the_wing_drawn_by_hand() {
        let (scene, s) = (presets::get("airliner").unwrap(), Settings::at_re(1e6));
        let o = sweep(scene.clone(), s, Measure::Span, false);
        let last = *o.points.last().unwrap();
        let mut long = scene.clone();
        wing_of(&mut long).span = last.value;
        let chord_m = s.chord_m * long.reference().chord / scene.reference().chord;
        let q = super::super::Request { scene: Arc::new(long), playhead: 0.0, alpha: last.alpha, beta: 0.0, settings: Settings { chord_m, ..s } };
        let now = super::super::report_for(q).unwrap().now.unwrap();
        println!("by hand {:?}", now.coef);
        assert!((now.coef.cl / f64::from(last.cl) - 1.0).abs() < 0.003, "{} {}", now.coef.cl, last.cl);
        assert!((now.coef.cl / now.coef.cd / f64::from(last.best) - 1.0).abs() < 0.005);
    }

    /// What everybody knows of long wings: with the same area and load the induced drag falls with the aspect ratio,
    /// the moment at the root grows with the span.
    #[test]
    fn a_longer_wing_follows_the_theory() {
        let (scene, s) = (plain_wing(), Settings::at_re(1e6));
        let o = sweep(scene.clone(), s, Measure::Span, true);
        let (first, last) = (o.points[0], *o.points.last().unwrap());
        // The load is that of the present best glide, so there both lines meet.
        assert!((o.now.loaded.unwrap().lift_to_drag / o.now.best - 1.0).abs() < 1e-3, "{:?}", o.now);
        assert!(o.points.windows(2).all(|w| w[1].best > w[0].best), "best glide grows with the span");
        let (moment, span) = (last.loaded.unwrap().bending / first.loaded.unwrap().bending, last.value / first.value);
        assert!((moment / span - 1.0).abs() < 0.08, "moment {moment}, span {span}");
        // The centre of an elliptic load is at 4 / (3 pi) of the half span.
        let half = 0.5 * o.now.value * (scale_of(&scene, &s) as f32);
        let arm = o.now.loaded.unwrap().bending / (0.5 * o.load * half);
        assert!((arm / 0.4244 - 1.0).abs() < 0.06, "arm {arm}");
        let efficiency = |value: f32| {
            let mut long = scene.clone();
            let p = wing_of(&mut long);
            *p = Measure::Span.put(p, value, true);
            let f = fly(&long, 0.0, scale_of(&scene, &s), &s, &mut Cache::new()).unwrap();
            0.25 / (std::f64::consts::PI * f64::from(long.reference().aspect) * f.at(0.5, |p| p.coef.cdi).unwrap())
        };
        let e = [first.value, last.value].map(efficiency);
        println!("span efficiency {e:?}, arm {arm}");
        assert!(e.iter().all(|e| (0.93..1.02).contains(e)));
    }

    /// Sweeping the wing of the airliner is a gentle change: no design may jump out of the line of its neighbours.
    #[test]
    fn the_curves_have_no_steps() {
        let o = sweep(presets::get("airliner").unwrap(), Settings::default(), Measure::Sweep, true);
        for f in [|p: &Point| p.best, |p: &Point| p.loaded.unwrap().lift_to_drag, |p: &Point| p.loaded.unwrap().bending] {
            for w in o.points.windows(3) {
                let straight = f(&w[0]) + (f(&w[2]) - f(&w[0])) * (w[1].value - w[0].value) / (w[2].value - w[0].value);
                assert!((f(&w[1]) / straight - 1.0).abs() < 0.004, "{} {straight} at {}", f(&w[1]), w[1].value);
            }
        }
    }

    /// After a design was taken the others are still compared with the load of the first, or every answer would ask for
    /// a longer wing.
    #[test]
    fn a_given_load_is_kept() {
        let ask = |load| {
            let mut last = None;
            let q = Request { scene: Arc::new(plain_wing()), playhead: 0.0, settings: Settings::at_re(1e6), measure: Measure::Sweep, same_area: true, load };
            // The present design alone.
            run(&q, &mut Cache::new(), |o| {
                last = Some(o.clone());
                false
            })
            .unwrap();
            last.unwrap()
        };
        let own = ask(None);
        let half = ask(Some(0.5 * own.load));
        assert!((half.load / own.load - 0.5).abs() < 1e-6 && half.now.best == own.now.best);
        let ratio = half.now.loaded.unwrap().bending / own.now.loaded.unwrap().bending;
        assert!((ratio - 0.5).abs() < 0.02, "{ratio}");
        assert!((half.now.slowest.unwrap() / own.now.slowest.unwrap() - 0.5f32.sqrt()).abs() < 1e-4);
    }

    /// Without twist a taper of about 0.4 loads the wing most like an ellipse (Prandtl, Glauert), and the top is flat.
    #[test]
    fn the_best_taper_lies_between_the_ends() {
        let o = sweep(plain_wing(), Settings::at_re(1e6), Measure::Taper, true);
        let top = o.points.iter().max_by(|a, b| a.best.total_cmp(&b.best)).unwrap();
        assert!((0.25..0.75).contains(&top.value), "{top:?}");
        assert!(o.points.iter().all(|p| p.best > 0.95 * top.best));
        // A sharper taper brings the load inboard.
        assert!(o.points.windows(2).all(|w| w[0].loaded.unwrap().bending < w[1].loaded.unwrap().bending));
    }

    #[test]
    fn the_worker_answers_the_newest_question_only() {
        let ask = |measure| Request { scene: Arc::new(plain_wing()), playhead: 0.0, settings: Settings::at_re(1e6), measure, same_area: true, load: None };
        let mut s = Sweeper::spawn();
        s.follow(ask(Measure::Span));
        std::thread::sleep(std::time::Duration::from_millis(300));
        let clock = std::time::Instant::now();
        while s.follow(ask(Measure::Twist)) || s.is_busy() {
            assert!(clock.elapsed().as_secs() < 100);
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let o = s.outcome.unwrap().unwrap();
        assert!(o.done && o.points.len() == 13 && o.points[0].value == -8.0);
        let car = Request { scene: Arc::new(presets::get("car").unwrap()), ..ask(Measure::Span) };
        assert!(run(&car, &mut Cache::new(), |_| true).is_err());
    }
}
