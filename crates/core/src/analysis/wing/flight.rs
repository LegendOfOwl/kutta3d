//! The airplane of the scene in level flight with its mass, at every speed from the stall on: each at the angle that
//! carries the weight and at the Reynolds number of that speed. What follows from it with a motor and a battery is
//! arithmetic, see `k3d_aero::performance`, and needs no thread.
//!
//! Without the drag of balancing the airplane with its elevator, a few per cent.

use super::{AIR_DENSITY, AIR_VISCOSITY, Problem, Settings, model, polars::Cache, scale_of, stalls};
use k3d_aero::{
    performance::{Drive, Level},
    wing::{self, Flight, GRAVITY, Options},
};
use k3d_geom::scene::Scene;
use serde::{Deserialize, Serialize};
use std::sync::{Arc, mpsc};

/// The fastest speed over that of the stall, roughly.
const FASTEST: f64 = 6.0;
/// To guess the speed of the stall before anything is calculated.
const USUAL_TOP: f64 = 1.4;

/// An electric drive.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Power {
    pub on: bool,
    pub battery_wh: f32,
    /// Per cent of the battery that is flown.
    pub usable: f32,
    /// Per cent of the electric power that motor, controller and blades leave. What the propeller loses by pushing the air
    /// back is calculated.
    pub efficiency: f32,
    /// Electric, at full throttle.
    pub watts: f32,
    /// Diameter of the propeller, metres.
    pub propeller: f32,
    /// Watts drawn by everything else, all the time.
    pub electronics: f32,
}

impl Default for Power {
    fn default() -> Self {
        // For the 300 g of the airplane at the start: three cells of 1000 mAh, a small motor, 8 inches.
        Power { on: true, battery_wh: 11.0, usable: 80.0, efficiency: 60.0, watts: 35.0, propeller: 0.2, electronics: 1.5 }
    }
}

impl Power {
    pub fn drive(&self) -> Drive {
        Drive {
            energy: f64::from(self.battery_wh) * 3600.0 * f64::from(self.usable) * 0.01,
            power: f64::from(self.watts),
            efficiency: f64::from(self.efficiency) * 0.01,
            disc: std::f64::consts::FRAC_PI_4 * f64::from(self.propeller).powi(2),
            always: f64::from(self.electronics),
        }
    }

    pub(crate) fn within_limits(mut self) -> Self {
        let fresh = Power::default();
        let fit = |v: &mut f32, low: f32, high: f32, or: f32| *v = if v.is_finite() { v.clamp(low, high) } else { or };
        fit(&mut self.battery_wh, 0.1, 1e6, fresh.battery_wh);
        fit(&mut self.usable, 5.0, 100.0, fresh.usable);
        fit(&mut self.efficiency, 5.0, 95.0, fresh.efficiency);
        fit(&mut self.watts, 1.0, 1e7, fresh.watts);
        fit(&mut self.propeller, 0.02, 10.0, fresh.propeller);
        fit(&mut self.electronics, 0.0, 1e5, fresh.electronics);
        self
    }
}

#[derive(Clone, PartialEq)]
pub struct Request {
    pub scene: Arc<Scene>,
    pub playhead: f32,
    pub settings: Settings,
}

#[derive(Clone, Debug)]
pub struct Outcome {
    pub level: Level,
    /// The slowest speed is that of the first stall; false: nothing stalled up to the largest angle.
    pub stalled: bool,
}

fn run(q: &Request, cache: &mut Cache) -> Result<Outcome, Problem> {
    let s = &q.settings;
    let scale = scale_of(&q.scene, s);
    let area = f64::from(q.scene.reference().area) * scale * scale;
    let (mass, rho) = (f64::from(s.mass), f64::from(AIR_DENSITY));
    let slow = (2.0 * mass * GRAVITY / (rho * area.max(1e-9) * USUAL_TOP)).sqrt();
    let model = model(&q.scene, q.playhead, scale, s, [slow, FASTEST * slow], cache)?;
    let sources = model.sources();
    let options = Options { wake_follows_flow: false, ..Default::default() };
    let base = Flight { speed: slow, nu: f64::from(AIR_VISCOSITY), rho, ..Default::default() };
    let at = |alphas: Vec<f64>| wing::polar(&model.plane, &sources, &base, &wing::Analysis::FixedLift { mass, alphas }, &options);
    let (first, last) = (*super::ALPHAS.start(), *super::ALPHAS.end());
    let mut polar = at((4 * first..=16).map(|i| 0.25 * f64::from(i)).chain((9..=2 * last).map(|i| 0.5 * f64::from(i))).collect())?;
    let stall = polar.iter().position(|p| p.flight.alpha >= 0.0 && stalls(p));
    if let Some(i) = stall {
        let first = polar[i].flight.alpha;
        polar.truncate(i);
        let step = if first > 4.0 { 0.5 } else { 0.25 };
        let finer = at((1..5).map(|k| first - step + 0.2 * step * f64::from(k)).collect())?;
        polar.extend(finer.into_iter().take_while(|p| !stalls(p)).last());
    }
    polar.retain(|p| p.flight.speed <= FASTEST * slow);
    let pairs = polar.iter().map(|p| (p.coef.cl, p.coef.cd)).collect();
    let level = Level::new(mass * GRAVITY, area, rho, pairs).ok_or_else(|| Problem::Other("no level flight".into()))?;
    Ok(Outcome { level, stalled: stall.is_some() })
}

/// Owns the worker thread and the newest results.
pub struct Flyer {
    requests: mpsc::Sender<Request>,
    results: mpsc::Receiver<(Request, Result<Outcome, Problem>)>,
    asked: Option<Request>,
    answered: bool,
    /// Of the last question that was answered, so that nothing flickers while a slider moves.
    pub outcome: Option<Result<Outcome, Problem>>,
}

impl Flyer {
    pub fn spawn() -> Self {
        let (requests, inbox) = mpsc::channel::<Request>();
        let (outbox, results) = mpsc::channel();
        std::thread::spawn(move || {
            let mut cache = Cache::fine();
            while let Ok(mut request) = inbox.recv() {
                while let Ok(newer) = inbox.try_recv() {
                    request = newer;
                }
                let work = std::panic::AssertUnwindSafe(|| run(&request, &mut cache));
                let result = std::panic::catch_unwind(work).unwrap_or_else(|_| Err(Problem::Other("the calculation failed".into())));
                if outbox.send((request, result)).is_err() {
                    break;
                }
            }
        });
        Flyer { requests, results, asked: None, answered: true, outcome: None }
    }

    /// Take in what has come. Also while nobody looks, or the question would stay open.
    pub fn collect(&mut self) {
        while let Ok((of, result)) = self.results.try_recv() {
            self.answered = self.asked.as_ref() == Some(&of);
            self.outcome = Some(result);
        }
    }

    /// Ask, unless that was the last question.
    pub fn follow(&mut self, request: Request) {
        self.collect();
        if self.asked.as_ref() != Some(&request) {
            // The numbers of one airplane never stand beside another.
            if self.asked.as_ref().is_some_and(|a| a.scene.name != request.scene.name) {
                self.outcome = None;
            }
            self.asked = Some(request.clone());
            self.answered = self.requests.send(request).is_err();
        }
    }

    pub fn is_busy(&self) -> bool {
        !self.answered
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::presets;

    fn fly(preset: &str, mass: Option<f32>) -> Outcome {
        let mut settings = Settings::default();
        if let Some(setup) = crate::project::setup::of_preset(preset).setup {
            setup.put_into_analysis(&mut settings);
        }
        settings.mass = mass.unwrap_or(settings.mass);
        let clock = std::time::Instant::now();
        let o = run(&Request { scene: Arc::new(presets::get(preset).unwrap()), playhead: 0.0, settings }, &mut Cache::fine()).unwrap();
        let (l, p) = (&o.level, settings.power.drive());
        println!("{preset} {:.2} kg, {:.3} m2, speeds {:?}, stalled {}, {} ms", settings.mass, l.area, l.speeds(), o.stalled, clock.elapsed().as_millis());
        println!("  glide {:?}, least sink {:?}", l.glide(), l.least_sink());
        println!("  {:?}", l.powered(&p));
        for v in l.along(12) {
            println!("  {v:6.2} m/s  CL {:.3}  drag {:.4} N  sink {:.3}", l.lift_coefficient(v), l.drag(v).unwrap(), l.sink(v).unwrap());
        }
        o
    }

    /// The point at one speed is that of the other analysis at that speed.
    #[test]
    fn a_speed_flies_like_the_wing_at_that_speed() {
        let o = fly("wing", None);
        let speed = o.level.glide().speed;
        let settings = Settings { speed: speed as f32, ..Default::default() };
        let q = super::super::Request { scene: Arc::new(presets::get("wing").unwrap()), playhead: 0.0, alpha: 0.0, beta: 0.0, settings };
        let r = super::super::report_for(q).unwrap();
        let cl = o.level.lift_coefficient(speed);
        let pairs: Vec<(f64, f64)> = r.attached().map(|p| (p.coef.cl, p.coef.cd)).collect();
        let drag = o.level.weight * k3d_aero::performance::smooth(&pairs, cl).unwrap() / cl;
        println!("{} {drag}", o.level.drag(speed).unwrap());
        assert!((o.level.drag(speed).unwrap() / drag - 1.0).abs() < 0.03);
    }

    /// A glider of 15 m and 350 kg: about 40 to 1, and down with two thirds of a metre per second.
    #[test]
    fn the_glider_flies_like_a_glider() {
        let o = fly("sailplane", None);
        let (g, s, [slow, fast]) = (o.level.glide(), o.level.least_sink(), o.level.speeds());
        assert!((36.0..46.0).contains(&g.value) && (22.0..34.0).contains(&g.speed), "{g:?}");
        assert!((0.45..0.75).contains(&s.value) && s.speed < g.speed && s.speed > slow, "{s:?}");
        assert!(o.stalled && (15.0..22.0).contains(&slow) && fast > 2.5 * slow);
        // Ballast moves the best glide to a higher speed and leaves it nearly as flat.
        let heavy = fly("sailplane", Some(500.0)).level.glide();
        assert!((heavy.speed / g.speed / (500.0f64 / 350.0).sqrt() - 1.0).abs() < 0.08, "{heavy:?}");
        assert!((1.0..1.08).contains(&(heavy.value / g.value)));
    }
}
