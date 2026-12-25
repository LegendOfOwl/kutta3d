//! Averages the forces over flow time and picks the number of solver steps per frame.
//!
//! Time is counted in chord passages (distance flown by the free stream / chord),
//! so the numbers do not depend on frame rate or grid.

use glam::Vec4;
use std::collections::{BTreeMap, VecDeque};

/// Time constant of the running average.
const AVERAGE: f64 = 2.0;
/// Time constant while the flow still reacts to a change: the readout follows quickly.
const FOLLOW: f64 = 0.3;
const HISTORY_SPACING: f64 = 0.05;
const HISTORY_LEN: usize = 600;

/// How long the flow needs after an event: samples before `skip` are kept out of the average,
/// and from `settle` on the average is trusted.
#[derive(Clone, Copy)]
struct Transient {
    skip: f64,
    settle: f64,
}
/// A new angle or shape in a developed flow.
const AFTER_CHANGE: Transient = Transient { skip: 1.0, settle: 3.0 };
/// Uniform flow at the start: the starting vortex has to leave first.
const AFTER_RESET: Transient = Transient { skip: 2.0, settle: 5.0 };

/// Newest stretch of flow time, chord passages, in which drift and scatter are measured.
const STRETCH: f64 = 6.0;
/// Changes of CL and CD from the first to the second half of a full stretch that count as none:
/// absolute, and as a share of the coefficient. The larger one holds.
const DRIFT: ([f32; 2], f32) = ([0.015, 0.008], 0.02);
/// Halves of a swaying flow differ by chance: only a change of more than this many standard
/// deviations is a drift.
const CHANCE: f32 = 0.9;
/// Standard deviations from which the flow is called unsteady, likewise.
const SCATTER: ([f32; 2], f32) = ([0.03, 0.02], 0.06);
/// Once a verdict is out it takes this much more to change it.
const STAY: f32 = 1.6;
/// A flow that sways this long, chord passages after the change, is judged by its average.
const LONG: f64 = 10.0;
/// After this long nothing counts as a drift any more.
const PATIENCE: f64 = 30.0;

/// What the averages are worth.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Steadiness {
    /// Still on its way after a change.
    #[default]
    Settling,
    Steady,
    /// It will not come to rest; the average over a long time is all there is.
    Fluctuating,
}

/// From the share of near-wall cells with reversed flow.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum FlowState {
    #[default]
    Attached,
    Separating,
    Stalled,
}

impl FlowState {
    /// Limits from the 2D original. Back again only well below them, or a flow at the limit would
    /// have two names in turn.
    fn follow(self, reversed: f32) -> Self {
        let limit = |state: FlowState, on: f32, off: f32| if self as u8 >= state as u8 { off } else { on };
        if reversed >= limit(FlowState::Stalled, 0.28, 0.20) {
            FlowState::Stalled
        } else if reversed >= limit(FlowState::Separating, 0.08, 0.05) {
            FlowState::Separating
        } else {
            FlowState::Attached
        }
    }
}

/// Coefficients in the order CL, CD, Cm (nose up), share of near-wall cells with reversed flow.
pub(crate) type Coefficients = Vec4;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PolarPoint {
    pub cl: f32,
    pub cd: f32,
    pub cm: f32,
    /// Averaged over a whole period of wandering bodies.
    pub(crate) whole: bool,
}

pub struct Metrics {
    pub mean: Coefficients,
    variance: Vec4,
    /// Flow time since the last reset.
    pub time: f64,
    changed_at: f64,
    transient: Transient,
    /// Flow time over which the bodies wander to and fro; 0 = they stand still. The mean is then
    /// taken over exactly the last period.
    period: f64,
    /// (dt, value) of the samples in that mean, oldest first.
    window: VecDeque<(f64, Vec4)>,
    /// The same of the newest `STRETCH`, for drift and scatter.
    stretch: VecDeque<(f64, Vec4)>,
    steadiness: Steadiness,
    pub flow: FlowState,
    has_data: bool,
    moving: bool,
    /// (time, CL, CD) of the running average.
    pub history: VecDeque<[f32; 3]>,
    /// Settled values per whole degree of angle of attack.
    pub polar: BTreeMap<i32, PolarPoint>,
    /// Every sample, for the tests that replay them.
    #[cfg(test)]
    pub(crate) recorded: Vec<(f64, Vec4)>,
}

impl Default for Metrics {
    fn default() -> Self {
        Metrics {
            mean: Vec4::ZERO,
            variance: Vec4::ZERO,
            time: 0.0,
            changed_at: 0.0,
            transient: AFTER_RESET,
            period: 0.0,
            window: VecDeque::new(),
            stretch: VecDeque::new(),
            steadiness: Steadiness::Settling,
            flow: FlowState::Attached,
            has_data: false,
            moving: false,
            history: VecDeque::new(),
            polar: BTreeMap::new(),
            #[cfg(test)]
            recorded: vec![],
        }
    }
}

impl Metrics {
    /// The flow restarted. The polar survives, because its points were settled.
    pub(crate) fn restart(&mut self) {
        let period = self.period;
        *self = Metrics { polar: std::mem::take(&mut self.polar), period, ..Default::default() };
    }

    pub(crate) fn period(&self) -> f64 {
        self.period
    }

    /// Takes effect at the next `invalidate` or `restart`.
    pub(crate) fn set_period(&mut self, period: f64) {
        self.period = period;
    }

    /// Age from which the average is trusted: it has to hold at least one whole period.
    fn settle(&self) -> f64 {
        self.transient.settle.max(self.transient.skip + self.period)
    }

    /// Angle, shape or speed changed: start averaging again. A change during the
    /// start-up transient does not shorten that transient.
    pub(crate) fn invalidate(&mut self) {
        let start_up_left = self.transient.settle - self.age();
        self.transient = if start_up_left > AFTER_CHANGE.settle {
            Transient { skip: start_up_left - (AFTER_CHANGE.settle - AFTER_CHANGE.skip), settle: start_up_left }
        } else {
            AFTER_CHANGE
        };
        self.changed_at = self.time;
        self.has_data = false;
        self.stretch.clear();
        self.steadiness = Steadiness::Settling;
    }

    /// Tell whether the model is moving by itself; a moving model never settles.
    pub(crate) fn set_moving(&mut self, moving: bool) {
        if self.moving && !moving {
            self.invalidate();
        }
        self.moving = moving;
    }

    fn age(&self) -> f64 {
        self.time - self.changed_at
    }

    pub fn is_moving(&self) -> bool {
        self.moving
    }

    /// The averages say something: the flow is steady, or it has been watched for long enough.
    pub fn settled(&self) -> bool {
        self.steadiness() != Steadiness::Settling
    }

    pub fn steadiness(&self) -> Steadiness {
        if self.has_data && !self.moving { self.steadiness } else { Steadiness::Settling }
    }

    /// 0..1, how much of the settling time has passed. Never full while the flow still drifts.
    pub fn settling_progress(&self) -> f32 {
        (self.age() / self.settle()).clamp(0.0, 0.95) as f32
    }

    /// Neither the time since a change nor the size of the fluctuation alone says whether an
    /// average is good: a stalled wing sways for ever, and its lift may still be falling.
    fn judge(&self) -> Steadiness {
        if !self.has_data || self.moving || self.age() < self.settle() {
            return Steadiness::Settling;
        }
        // Averaged over one whole period of wandering bodies, the sway is no drift.
        if self.period > 0.0 {
            return Steadiness::Steady;
        }
        let length: f64 = self.stretch.iter().map(|s| s.0).sum();
        let (mut sums, mut times, mut passed) = ([Vec4::ZERO; 2], [0.0f64; 2], 0.0);
        for (dt, v) in &self.stretch {
            let half = usize::from(passed + 0.5 * dt > 0.5 * length);
            (sums[half], times[half], passed) = (sums[half] + *v * *dt as f32, times[half] + dt, passed + dt);
        }
        if times.contains(&0.0) {
            return Steadiness::Settling;
        }
        let means = [0, 1].map(|i| sums[i] / times[i] as f32);
        let mut variance = Vec4::ZERO;
        passed = 0.0;
        for (dt, v) in &self.stretch {
            let half = usize::from(passed + 0.5 * dt > 0.5 * length);
            variance += (*v - means[half]) * (*v - means[half]) * (dt / length) as f32;
            passed += dt;
        }
        let whole = 0.5 * (means[0] + means[1]);
        let (change, sway) = ((means[1] - means[0]).abs(), variance.powf(0.5));
        // About the mean of the whole stretch, with the change from one half to the other in it.
        let scatter = (variance + 0.25 * change * change).powf(0.5);
        // The larger one of CL and CD, in units of what is allowed.
        let worst = |v: &dyn Fn(usize) -> f32, (least, share): ([f32; 2], f32)| {
            (0..2).map(|i| v(i) / least[i].max(share * whole[i].abs())).fold(0.0, f32::max)
        };
        // A shorter stretch shows less of the same drift.
        let grown = (STRETCH / length) as f32;
        let drift = worst(&|i| if change[i] > CHANCE * sway[i] { change[i] * grown } else { 0.0 }, DRIFT);
        let scatter = worst(&|i| scatter[i], SCATTER);
        match self.steadiness {
            Steadiness::Settling if drift > 1.0 && self.age() < PATIENCE => Steadiness::Settling,
            Steadiness::Settling if scatter < 1.0 => Steadiness::Steady,
            Steadiness::Settling if self.age() < LONG => Steadiness::Settling,
            // Nothing was touched since: what moves now, moves by itself.
            Steadiness::Steady if scatter < STAY => Steadiness::Steady,
            Steadiness::Fluctuating if scatter < 1.0 / STAY => Steadiness::Steady,
            _ => Steadiness::Fluctuating,
        }
    }

    /// Standard deviation of the samples around the running average.
    pub fn fluctuation(&self) -> Vec4 {
        self.variance.max(Vec4::ZERO).powf(0.5)
    }

    /// Add one sample that covers `dt` of flow time. Returns its weight in the average.
    pub(crate) fn sample(&mut self, value: Coefficients, dt: f64, alpha_deg: f32) -> f32 {
        if !value.is_finite() || dt <= 0.0 {
            return 0.0;
        }
        self.time += dt;
        #[cfg(test)]
        self.recorded.push((dt, value));
        let mut weight = self.weight(dt);
        let first_averaged = self.age() >= self.transient.skip && self.age() - dt < self.transient.skip;
        if !self.has_data || first_averaged {
            self.mean = value;
            self.variance = Vec4::ZERO;
            self.has_data = true;
            self.window.clear();
            self.window.push_back((dt, value));
            weight = 1.0;
        } else if self.period > 0.0 && !self.moving && self.age() >= self.transient.skip {
            weight = self.average_period(value, dt);
        } else {
            let delta = value - self.mean;
            self.mean += weight * delta;
            self.variance = (1.0 - weight) * (self.variance + weight * delta * delta);
        }
        self.flow = self.flow.follow(self.mean.w);
        if self.age() >= self.transient.skip {
            self.stretch.push_back((dt, value));
            // Early on not back to the time right after the change.
            while self.stretch.iter().map(|s| s.0).sum::<f64>() > STRETCH.min(0.5 * self.age()) {
                self.stretch.pop_front();
            }
            self.steadiness = self.judge();
        }
        self.record_history();
        if self.settled() && (alpha_deg - alpha_deg.round()).abs() < 0.05 {
            let (m, whole) = (self.mean, self.period > 0.0);
            // A point read with the model at rest depends on where it lies between the cells and
            // would put a kink into a curve that was swept.
            if whole || !self.polar.values().any(|p| p.whole) {
                self.polar.insert(alpha_deg.round() as i32, PolarPoint { cl: m.x, cd: m.y, cm: m.z, whole });
            }
        }
        weight
    }

    /// Mean and variance over the last whole period, or over what there is of it.
    fn average_period(&mut self, value: Vec4, dt: f64) -> f32 {
        self.window.push_back((dt, value));
        let mut length: f64 = self.window.iter().map(|s| s.0).sum();
        while let Some(oldest) = self.window.front_mut()
            && length > self.period
        {
            // Of the oldest sample only what still lies within the period counts.
            let cut = oldest.0.min(length - self.period);
            oldest.0 -= cut;
            length -= cut;
            if oldest.0 <= 1e-9 {
                self.window.pop_front();
            } else {
                break;
            }
        }
        let mean = |f: &dyn Fn(Vec4) -> Vec4| self.window.iter().map(|(dt, v)| f(*v) * (dt / length) as f32).sum::<Vec4>();
        let m = mean(&|v| v);
        self.variance = mean(&|v| (v - m) * (v - m));
        self.mean = m;
        (dt / length) as f32
    }

    /// Exponential average whose memory grows from nothing to `AVERAGE`, so that early samples
    /// do not dominate it.
    fn weight(&self, dt: f64) -> f32 {
        let blend = |tau: f64| -(-dt / tau).exp_m1();
        let averaged = self.age() - self.transient.skip;
        if averaged <= 0.0 {
            blend(FOLLOW) as f32
        } else if self.moving {
            blend(AVERAGE) as f32
        } else {
            blend(AVERAGE).max(dt / (averaged + dt)) as f32
        }
    }

    fn record_history(&mut self) {
        // The impulsive start has forces far above anything later and would flatten the plot.
        if self.time < 0.5 {
            return;
        }
        let due = self.history.back().is_none_or(|p| self.time - f64::from(p[0]) >= HISTORY_SPACING);
        if due {
            self.history.push_back([self.time as f32, self.mean.x, self.mean.y]);
            if self.history.len() > HISTORY_LEN {
                self.history.pop_front();
            }
        }
    }
}

pub const MIN_STEPS: u32 = 2;
pub const MAX_STEPS: u32 = 32;

/// Chooses the steps per frame so that solver and picture fit in a 60 Hz frame.
pub struct StepController {
    pub steps: u32,
    /// Smoothed GPU time of one step, ms. Zero until measured.
    step_ms: f32,
    /// Frames in a row that asked for more (positive) or fewer (negative) steps.
    streak: i32,
    /// More steps than this made the frames slow. Tried again after `RETRY` frames.
    ceiling: u32,
    since_slow: u32,
}

impl Default for StepController {
    fn default() -> Self {
        StepController { steps: 4, step_ms: 0.0, streak: 0, ceiling: MAX_STEPS, since_slow: 0 }
    }
}

impl StepController {
    /// Solver share of a 16.7 ms frame; the picture and the interface need the rest.
    const SOLVER_LIMIT_MS: f32 = 12.5;
    const SOLVER_GOAL_MS: f32 = 11.5;
    const SLOW_FRAME_MS: f32 = 20.0;
    /// Consecutive requests before the step count changes.
    const PATIENCE: i32 = 8;
    const RETRY: u32 = 1200;

    /// GPU time of one step in ms, or None while unknown.
    pub fn step_ms(&self) -> Option<f32> {
        (self.step_ms > 0.0).then_some(self.step_ms)
    }

    /// `gpu_ms` is None on cards without timestamps. Then only the frame time counts: how much of
    /// it is the solver cannot be told, because the frame also waits for the screen.
    pub(crate) fn observe(&mut self, gpu_ms: Option<f32>, frame_ms: f32, batch: u32) {
        if batch == 0 {
            return;
        }
        if let Some(ms) = gpu_ms {
            let cost = ms.max(0.01) / batch as f32;
            self.step_ms = if self.step_ms == 0.0 { cost } else { self.step_ms * 0.9 + cost * 0.1 };
        }
        self.since_slow = self.since_slow.saturating_add(1);
        if self.since_slow > Self::RETRY {
            self.ceiling = MAX_STEPS;
        }
        let now = self.step_ms * self.steps as f32;
        let too_much = now > Self::SOLVER_LIMIT_MS;
        // A slow frame with next to no solver time in it is not the solver's fault.
        let slow = frame_ms > Self::SLOW_FRAME_MS && (gpu_ms.is_none() || now > 4.0);
        let room = now + self.step_ms < Self::SOLVER_GOAL_MS && self.steps < self.ceiling;
        let wish = if too_much || slow {
            -1
        } else if frame_ms < 18.0 && room {
            1
        } else {
            0
        };
        self.streak = if self.streak.signum() == wish { self.streak + wish } else { wish };
        if self.streak.abs() < Self::PATIENCE {
            return;
        }
        self.streak = 0;
        // Large strides while far away, but never past the goal, or the count would swing forever.
        let stride = (self.steps / 5).max(1);
        let steps_in = |ms: f32| if self.step_ms > 0.0 { (ms / self.step_ms) as u32 } else { u32::MAX };
        let wanted = if wish > 0 {
            (self.steps + stride).min(steps_in(Self::SOLVER_GOAL_MS)).min(self.ceiling)
        } else if too_much {
            (self.steps - stride.min(self.steps)).max(steps_in(Self::SOLVER_LIMIT_MS))
        } else {
            self.ceiling = (self.steps - 1).max(MIN_STEPS);
            self.since_slow = 0;
            self.ceiling
        };
        self.steps = wanted.clamp(MIN_STEPS, MAX_STEPS);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(m: &mut Metrics, value: f32, dt: f64, passages: f64, alpha: f32) {
        for _ in 0..(passages / dt).round() as usize {
            m.sample(Vec4::splat(value), dt, alpha);
        }
    }

    #[test]
    fn average_does_not_depend_on_the_sampling_rate() {
        let run = |dt| {
            let mut m = Metrics::default();
            feed(&mut m, 0.0, dt, 6.0, 6.0);
            feed(&mut m, 1.0, dt, 2.0, 6.0);
            m.mean.x
        };
        assert!((run(0.01) - run(0.04)).abs() < 0.02, "{} {}", run(0.01), run(0.04));
        // The last two of six passages count as much as an exponential average says.
        assert!((run(0.01) - 0.632).abs() < 0.03, "{}", run(0.01));
    }

    #[test]
    fn start_up_spike_is_forgotten() {
        let mut m = Metrics::default();
        feed(&mut m, 30.0, 0.05, 1.5, 6.0);
        feed(&mut m, 0.5, 0.05, 3.0, 6.0);
        assert!(!m.settled());
        feed(&mut m, 0.5, 0.05, 0.6, 6.0);
        assert!(m.settled());
        assert!((m.mean.x - 0.5).abs() < 1e-3, "{}", m.mean.x);
        assert!(m.fluctuation().x < 1e-2);
    }

    #[test]
    fn polar_records_only_settled_whole_degrees() {
        let mut m = Metrics::default();
        feed(&mut m, 0.4, 0.05, 6.0, 5.0);
        assert!(m.polar.contains_key(&5));
        m.invalidate();
        feed(&mut m, 0.6, 0.05, 2.9, 7.0);
        assert!(!m.settled() && !m.polar.contains_key(&7));
        feed(&mut m, 0.6, 0.05, 0.3, 7.4);
        assert!(m.settled() && !m.polar.contains_key(&7));
        feed(&mut m, 0.6, 0.05, 0.1, 7.0);
        assert!((m.polar[&7].cl - 0.6).abs() < 1e-3);
    }

    #[test]
    fn change_during_start_up_does_not_shorten_it() {
        let mut m = Metrics::default();
        feed(&mut m, 1.0, 0.05, 1.0, 6.0);
        m.invalidate();
        feed(&mut m, 1.0, 0.05, 3.5, 6.0);
        assert!(!m.settled());
        feed(&mut m, 1.0, 0.05, 0.6, 6.0);
        assert!(m.settled());
    }

    /// Loads of a body that wanders to and fro: neither the mean nor its trust may depend on the
    /// phase or on the frame rate.
    #[test]
    fn wandering_bodies_are_averaged_over_whole_periods() {
        for (phase, dt) in [(0.0, 0.013), (0.3, 0.013), (0.7, 0.05)] {
            let mut m = Metrics::default();
            m.set_period(8.0);
            m.restart();
            let mut t = 0.0;
            let mut run = |m: &mut Metrics, passages: f64| {
                for _ in 0..(passages / dt).round() as usize {
                    t += dt;
                    let swing = ((t / 8.0 + phase) * std::f64::consts::TAU).sin() as f32;
                    m.sample(Vec4::splat(0.04 + 0.03 * swing), dt, 5.0);
                }
            };
            run(&mut m, 9.8);
            assert!(!m.settled() && m.polar.is_empty());
            run(&mut m, 0.3);
            assert!(m.settled() && (m.polar[&5].cd - 0.04).abs() < 3e-4, "{}", m.mean.y);
            assert!((m.fluctuation().y - 0.03 / 2f32.sqrt()).abs() < 1e-3);
            for _ in 0..7 {
                run(&mut m, 1.0);
                assert!((m.mean.y - 0.04).abs() < 3e-4, "{}", m.mean.y);
            }
            // A new angle takes a whole period again.
            m.invalidate();
            run(&mut m, 8.9);
            assert!(!m.settled());
            run(&mut m, 0.2);
            assert!(m.settled());
        }
    }

    #[test]
    fn a_swept_curve_is_not_mixed_with_readings_at_rest() {
        let mut m = Metrics::default();
        feed(&mut m, 0.9, 0.05, 6.0, 4.0);
        m.set_period(8.0);
        m.polar.clear();
        m.invalidate();
        feed(&mut m, 0.5, 0.05, 10.0, 5.0);
        m.set_period(0.0);
        m.invalidate();
        feed(&mut m, 0.7, 0.05, 6.0, 5.0);
        assert!(m.settled() && (m.polar[&5].cl - 0.5).abs() < 1e-3 && m.polar.len() == 1);
    }

    #[test]
    fn moving_model_never_settles() {
        let mut m = Metrics::default();
        m.set_moving(true);
        feed(&mut m, 0.4, 0.05, 20.0, 5.0);
        assert!(!m.settled() && m.polar.is_empty());
        // The impulsive start must not linger in the readout.
        let mut started = Metrics::default();
        started.set_moving(true);
        feed(&mut started, 30.0, 0.05, 1.5, 5.0);
        feed(&mut started, 0.4, 0.05, 1.0, 5.0);
        assert!((started.mean.x - 0.4).abs() < 1e-3, "{}", started.mean.x);
        m.set_moving(false);
        feed(&mut m, 0.4, 0.05, 3.1, 5.0);
        assert!(m.settled());
    }

    /// Loads of real flows, recorded by `record_histories` in engine/checks.rs: (time, verdict,
    /// CL) after every sample, and the final CL averaged over the last 6 passages.
    fn replay(text: &str, after_reset: bool) -> (Vec<(f64, Steadiness, f32)>, f32, Metrics) {
        let mut m = Metrics::default();
        if !after_reset {
            m.time = 50.0;
            m.invalidate();
        }
        let start = m.time;
        let mut raw = vec![];
        let mut verdicts = vec![];
        for line in text.lines() {
            let v: Vec<f64> = line.split(' ').map(|v| v.parse().unwrap()).collect();
            m.sample(Vec4::new(v[1] as f32, v[2] as f32, v[3] as f32, v[4] as f32), v[0], 6.0);
            raw.push((v[0], v[1] as f32));
            verdicts.push((m.time - start, m.steadiness(), m.mean.x));
        }
        let (mut time, mut sum) = (0.0, 0.0);
        for (dt, cl) in raw.iter().rev() {
            if time > 6.0 {
                break;
            }
            (time, sum) = (time + dt, sum + f64::from(*cl) * dt);
        }
        (verdicts, (sum / time) as f32, m)
    }

    #[test]
    fn verdicts_on_recorded_flows() {
        use Steadiness::*;
        let flows = [
            ("wing at 6 degrees", include_str!("../../tests/data/flow/wing_6.txt"), true, Steady, 8.0, 0.02),
            ("after a sweep that was stopped", include_str!("../../tests/data/flow/after_sweep.txt"), false, Steady, 8.0, 0.03),
            ("wing at 40 degrees", include_str!("../../tests/data/flow/wing_40.txt"), false, Steady, 30.0, 0.06),
            ("wing at 16 degrees", include_str!("../../tests/data/flow/wing_16.txt"), false, Steady, 20.0, 0.04),
            ("sphere", include_str!("../../tests/data/flow/sphere.txt"), true, Fluctuating, 20.0, f32::MAX),
            ("car", include_str!("../../tests/data/flow/car.txt"), true, Steady, 20.0, f32::MAX),
        ];
        let mut wrong = vec![];
        for (name, text, after_reset, wanted, latest, tolerance) in flows {
            let (verdicts, last, m) = replay(text, after_reset);
            let first = verdicts.iter().find(|v| v.1 != Settling).copied();
            let mut changes: Vec<String> = vec![];
            for w in verdicts.windows(2).filter(|w| w[0].1 != w[1].1) {
                changes.push(format!("{:.1} {:?} CL {:.3}", w[1].0, w[1].1, w[1].2));
            }
            println!("{name}: final CL {last:.3}, flow {:?}: {changes:?}", m.flow);
            let good = first.is_some_and(|(t, _, cl)| t <= latest && ((cl - last) / last).abs() <= tolerance)
                && verdicts.last().unwrap().1 == wanted
                && changes.len() <= 2;
            if !good {
                wrong.push(name);
            }
        }
        assert!(wrong.is_empty(), "{wrong:?}");
    }

    #[test]
    fn the_flow_state_does_not_flicker_at_its_limit() {
        let mut state = FlowState::Attached;
        let mut changes = 0;
        for i in 0..200 {
            let next = state.follow(0.28 + if i % 2 == 0 { 0.03 } else { -0.03 });
            changes += usize::from(next != state);
            state = next;
        }
        assert_eq!((state, changes), (FlowState::Stalled, 1));
        // The wing at 40 degrees, whose readout used to change its word again and again.
        let (_, _, m) = replay(include_str!("../../tests/data/flow/wing_40.txt"), false);
        assert_eq!(m.flow, FlowState::Stalled);
        assert_eq!(FlowState::Stalled.follow(0.1), FlowState::Separating);
        assert_eq!(FlowState::Separating.follow(0.0), FlowState::Attached);
    }

    /// Step counts of a GPU with a fixed cost per step, after the start.
    fn settled_steps(cost: f32, picture_ms: f32, timestamps: bool, vsync: bool) -> Vec<u32> {
        let mut c = StepController::default();
        let mut late = vec![];
        for i in 0..2000 {
            let solver = cost * c.steps as f32;
            let work = solver + picture_ms;
            let frame = if vsync { (work / 16.67).ceil() * 16.67 } else { work.max(8.0) };
            c.observe(timestamps.then_some(solver), frame, c.steps);
            if i > 1000 {
                late.push(c.steps);
            }
        }
        late
    }

    #[test]
    fn controller_converges_without_oscillation() {
        for i in 0..200 {
            let cost = 0.2 + i as f32 * 0.025;
            let late = settled_steps(cost, 3.0, true, true);
            assert!(late.iter().all(|s| *s == late[0]), "cost {cost}: {late:?}");
            assert!(cost * late[0] as f32 <= 12.5 || late[0] == MIN_STEPS);
            assert!(cost * (late[0] + 2) as f32 > 11.0 || late[0] == MAX_STEPS, "cost {cost}: {}", late[0]);
        }
    }

    #[test]
    fn controller_works_without_timestamps() {
        // A fast GPU behind a 60 Hz screen: the wait for the screen is not solver time.
        assert_eq!(settled_steps(0.1, 3.0, false, true)[0], MAX_STEPS);
        // A slower one: as many steps as fit, with rare retries.
        let late = settled_steps(1.0, 3.0, false, true);
        let fitting = late.iter().filter(|s| (12..=13).contains(*s)).count();
        assert!(fitting * 100 > late.len() * 97, "{late:?}");
    }

    #[test]
    fn slow_picture_does_not_make_the_controller_swing() {
        let late = settled_steps(1.0, 8.0, true, true);
        let changes = late.windows(2).filter(|w| w[0] != w[1]).count();
        assert!(changes <= 3, "{late:?}");
    }
}
