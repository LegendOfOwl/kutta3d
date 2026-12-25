//! What an airplane can do with its weight, its drag and its power: glide, climb, endurance, range.
//!
//! Straight flight in air at rest, the lift equal to the weight: good for gentle slopes, and on the careful side for
//! steep ones, where the wing carries less. The propeller is an ideal disc, which loses what it leaves in the air behind
//! it (momentum theory of Rankine and Froude), times an efficiency for everything else. SI units.

/// Value at `x` of the parabola through three points.
fn parabola(p: [(f64, f64); 3], x: f64) -> f64 {
    let (left, right) = ((p[1].1 - p[0].1) / (p[1].0 - p[0].0), (p[2].1 - p[1].1) / (p[2].0 - p[1].0));
    p[0].1 + (x - p[0].0) * (left + (x - p[1].0) * (right - left) / (p[2].0 - p[0].0))
}

/// Between two points the parabolas around both, one passing into the other: no step where the nearer one changes.
/// `points` ascend in x. None outside of them, and for fewer than three.
pub fn smooth(points: &[(f64, f64)], x: f64) -> Option<f64> {
    let p = points;
    if p.len() < 3 || !(p[0].0..=p[p.len() - 1].0).contains(&x) || p.windows(2).any(|w| w[1].0 <= w[0].0) {
        return None;
    }
    let k = p.partition_point(|p| p.0 < x).clamp(1, p.len() - 1);
    let around = |i: usize| {
        let i = i.clamp(1, p.len() - 2);
        parabola([p[i - 1], p[i], p[i + 1]], x)
    };
    let t = (x - p[k - 1].0) / (p[k].0 - p[k - 1].0);
    Some(around(k - 1) * (1.0 - t) + around(k) * t)
}

/// Level flight at one weight.
#[derive(Clone, Debug, PartialEq)]
pub struct Level {
    /// Newtons.
    pub weight: f64,
    pub area: f64,
    pub rho: f64,
    /// Lift and drag coefficients, every pair at the speed at which it carries the weight; lift ascending.
    polar: Vec<(f64, f64)>,
}

/// A speed and what is reached there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Best {
    pub speed: f64,
    pub value: f64,
}

/// An electric drive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drive {
    /// Joules that may be taken from the battery.
    pub energy: f64,
    /// Watts from the battery at full throttle.
    pub power: f64,
    /// Of motor, controller and blades: the share of the electric power that is left for the ideal disc.
    pub efficiency: f64,
    /// Swept by the propeller.
    pub disc: f64,
    /// Watts that receiver, servos and camera draw all the time.
    pub always: f64,
}

impl Drive {
    /// Speed that a thrust adds to the air in the disc.
    fn added(&self, thrust: f64, speed: f64, rho: f64) -> f64 {
        ((0.25 * speed * speed) + thrust / (2.0 * rho * self.disc)).max(0.0).sqrt() - 0.5 * speed
    }

    /// Watts from the battery for a thrust.
    pub fn needs(&self, thrust: f64, speed: f64, rho: f64) -> f64 {
        thrust * (speed + self.added(thrust, speed, rho)) / self.efficiency
    }

    /// At full throttle.
    pub fn thrust(&self, speed: f64, rho: f64) -> f64 {
        // More than without the loss or at rest it cannot be.
        let useful = self.power * self.efficiency;
        let (mut low, mut high) = (0.0, (2.0 * rho * self.disc * useful * useful).cbrt());
        for _ in 0..60 {
            let middle = 0.5 * (low + high);
            if self.needs(middle, speed, rho) > self.power { high = middle } else { low = middle }
        }
        low
    }
}

/// With a drive.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Powered {
    /// Seconds.
    pub endurance: Best,
    /// Metres.
    pub range: Best,
    /// Metres per second upward, on slopes up to `STEEPEST`. Negative: the power does not suffice for level flight.
    pub climb: Best,
    /// None: faster than the fastest speed that was calculated.
    pub fastest: Option<f64>,
}

/// Sine of the steepest climb that is given; beyond it the propeller carries the airplane, not the wing.
pub const STEEPEST: f64 = 0.5;

/// Steps along the speeds when the best one is looked for.
const STEPS: usize = 1500;

impl Level {
    /// `polar` holds pairs of lift and drag coefficient in any order, up to the stall.
    pub fn new(weight: f64, area: f64, rho: f64, mut polar: Vec<(f64, f64)>) -> Option<Level> {
        polar.retain(|p| p.0 > 0.0 && p.1 > 0.0 && p.1.is_finite());
        polar.sort_by(|a, b| a.0.total_cmp(&b.0));
        polar.dedup_by(|a, b| a.0 - b.0 < 1e-9);
        (polar.len() >= 3 && weight > 0.0 && area > 0.0 && rho > 0.0).then_some(Level { weight, area, rho, polar })
    }

    fn speed_at(&self, cl: f64) -> f64 {
        (2.0 * self.weight / (self.rho * self.area * cl)).sqrt()
    }

    pub fn lift_coefficient(&self, speed: f64) -> f64 {
        2.0 * self.weight / (self.rho * self.area * speed * speed)
    }

    /// From the stall to the fastest one that was calculated.
    pub fn speeds(&self) -> [f64; 2] {
        [self.speed_at(self.polar[self.polar.len() - 1].0), self.speed_at(self.polar[0].0)]
    }

    /// Newtons.
    pub fn drag(&self, speed: f64) -> Option<f64> {
        // At the ends rounding must not lead out of the polar.
        let [low, high] = [self.polar[0].0, self.polar[self.polar.len() - 1].0];
        let cl = self.lift_coefficient(speed);
        let cl = if (cl / low - 1.0).abs() < 1e-9 { low } else if (cl / high - 1.0).abs() < 1e-9 { high } else { cl };
        smooth(&self.polar, cl).map(|cd| self.weight * cd / cl)
    }

    /// Metres per second downward without a motor.
    pub fn sink(&self, speed: f64) -> Option<f64> {
        self.drag(speed).map(|d| d * speed / self.weight)
    }

    /// Evenly spaced speeds, both ends included.
    pub fn along(&self, steps: usize) -> impl Iterator<Item = f64> {
        let [a, b] = self.speeds();
        (0..=steps).map(move |i| a + (b - a) * i as f64 / steps as f64)
    }

    fn best(&self, f: impl Fn(f64, f64) -> f64) -> Best {
        let all = self.along(STEPS).filter_map(|v| Some(Best { speed: v, value: f(v, self.drag(v)?) }));
        all.max_by(|a, b| a.value.total_cmp(&b.value)).unwrap_or(Best { speed: self.speeds()[0], value: f64::NAN })
    }

    /// Metres forward for one of height.
    pub fn glide(&self) -> Best {
        self.best(|_, d| self.weight / d)
    }

    pub fn least_sink(&self) -> Best {
        let b = self.best(|v, d| -d * v / self.weight);
        Best { value: -b.value, ..b }
    }

    /// Watts from the battery in level flight.
    pub fn needs(&self, speed: f64, drive: &Drive) -> Option<f64> {
        self.drag(speed).map(|d| drive.needs(d, speed, self.rho))
    }

    /// Metres per second upward at full throttle. None where that is steeper than `STEEPEST`.
    pub fn climb(&self, speed: f64, drive: &Drive) -> Option<f64> {
        let sine = (drive.thrust(speed, self.rho) - self.drag(speed)?) / self.weight;
        (sine <= STEEPEST).then_some(sine * speed)
    }

    pub fn powered(&self, drive: &Drive) -> Powered {
        let spare = |v: f64| self.needs(v, drive).map(|p| drive.power - p);
        let all: Vec<f64> = self.along(STEPS).collect();
        let last = all.iter().rposition(|v| spare(*v).is_some_and(|s| s >= 0.0));
        let fastest = match last {
            Some(i) if i + 1 == all.len() => None,
            Some(i) => {
                let (a, b) = (spare(all[i]).unwrap_or(0.0), spare(all[i + 1]).unwrap_or(-1.0));
                Some(all[i] + (all[i + 1] - all[i]) * a / (a - b).max(1e-12))
            }
            // No speed at all; the climb says it.
            None => Some(0.0),
        };
        let time = |v: f64, d: f64| drive.energy / (drive.needs(d, v, self.rho) + drive.always);
        Powered {
            endurance: self.best(time),
            range: self.best(|v, d| time(v, d) * v),
            climb: self.best(|v, _| self.climb(v, drive).unwrap_or(f64::MIN)),
            fastest,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A parabolic polar has answers on paper.
    fn paper() -> (Level, f64, f64) {
        let (cd0, k) = (0.02, 0.05);
        let polar = (2..=30).map(|i| f64::from(i) * 0.05).map(|cl| (cl, cd0 + k * cl * cl)).collect();
        (Level::new(20.0, 0.5, 1.225, polar).unwrap(), cd0, k)
    }

    #[test]
    fn a_parabolic_polar_gives_the_answers_of_the_textbook() {
        let (l, cd0, k) = paper();
        let speed = |cl: f64| (2.0 * 20.0 / (1.225 * 0.5 * cl)).sqrt();
        let near = |a: f64, b: f64, by: f64| assert!((a / b - 1.0).abs() < by, "{a} {b}");
        let g = l.glide();
        near(g.value, 0.5 / (cd0 * k).sqrt(), 1e-5);
        near(g.speed, speed((cd0 / k).sqrt()), 3e-3);
        // Least power where the induced drag is three times the rest.
        let cl = (3.0 * cd0 / k).sqrt();
        let s = l.least_sink();
        near(s.speed, speed(cl), 3e-3);
        near(s.value, speed(cl) * 4.0 * cd0 / cl, 1e-5);
        // A very large disc loses nothing.
        let d = Drive { energy: 36_000.0, power: 40.0, efficiency: 0.5, disc: 1e9, always: 0.0 };
        let p = l.powered(&d);
        near(p.endurance.value, 0.5 * d.energy / (20.0 * s.value), 1e-6);
        near(p.range.value, 0.5 * d.energy * g.value / 20.0, 1e-6);
        near(p.climb.value, 0.5 * d.power / 20.0 - s.value, 1e-6);
        assert_eq!((p.endurance.speed, p.range.speed, p.climb.speed), (s.speed, g.speed, s.speed));
        // What is always drawn shortens the flight and makes it pay to fly faster.
        let q = l.powered(&Drive { always: 10.0, ..d });
        assert!(q.range.value < p.range.value && q.range.speed > p.range.speed && q.endurance.speed == p.endurance.speed);
        near(q.endurance.value, d.energy / (d.energy / p.endurance.value + 10.0), 1e-9);
        let top = p.fastest.unwrap();
        near(l.drag(top).unwrap() * top, 0.5 * d.power, 1e-5);
        assert!(top > g.speed && l.climb(top + 0.3, &d).unwrap() < 0.0);
    }

    #[test]
    fn a_small_disc_loses_more() {
        let d = Drive { energy: 1.0, power: 100.0, efficiency: 0.8, disc: 0.05, always: 0.0 };
        // At rest: thrust cubed is 2 rho A P squared.
        let still = (2.0 * 1.225 * 0.05 * 80.0f64 * 80.0).cbrt();
        assert!((d.thrust(0.0, 1.225) / still - 1.0).abs() < 1e-9);
        let mut last = still;
        for v in [2.0, 5.0, 10.0, 20.0, 40.0] {
            let t = d.thrust(v, 1.225);
            // Froude: 2 / (1 + sqrt(1 + loading)).
            let froude = 2.0 / (1.0 + (1.0 + t / (0.5 * 1.225 * v * v * 0.05)).sqrt());
            assert!((t * v / (80.0 * froude) - 1.0).abs() < 1e-9 && t < last, "{v}");
            last = t;
        }
        let large = Drive { disc: 0.2, ..d };
        assert!(large.thrust(5.0, 1.225) > d.thrust(5.0, 1.225) && large.needs(3.0, 10.0, 1.225) < d.needs(3.0, 10.0, 1.225));
    }

    #[test]
    fn too_little_and_too_much_power() {
        let (l, ..) = paper();
        let weak = l.powered(&Drive { energy: 1e3, power: 1.0, efficiency: 0.5, disc: 0.05, always: 0.0 });
        assert!(weak.climb.value < 0.0 && weak.fastest == Some(0.0));
        assert_eq!(l.powered(&Drive { energy: 1e3, power: 1e5, efficiency: 0.5, disc: 0.05, always: 0.0 }).fastest, None);
        assert!(Level::new(20.0, 0.5, 1.2, vec![(0.1, 0.02), (0.2, 0.02)]).is_none());
        let [a, b] = l.speeds();
        assert!(l.drag(a).is_some() && l.drag(b).is_some() && l.drag(0.9 * a).is_none() && l.drag(1.1 * b).is_none());
    }

    #[test]
    fn between_points_there_are_no_steps() {
        let p: Vec<(f64, f64)> = [0.0, 1.0, 2.5, 3.0, 4.0].map(|x: f64| (x, x.sin())).to_vec();
        assert!(p.iter().all(|q| (smooth(&p, q.0).unwrap() - q.1).abs() < 1e-12));
        let fine: Vec<f64> = (0..=4000).map(|i| smooth(&p, f64::from(i) * 1e-3).unwrap()).collect();
        assert!(fine.windows(2).all(|w| (w[1] - w[0]).abs() < 3e-3));
        // A parabola comes back exactly.
        let q: Vec<(f64, f64)> = [0.0, 1.0, 2.5, 3.0, 4.0].map(|x: f64| (x, x * x - x)).to_vec();
        assert!((smooth(&q, 1.7).unwrap() - 1.19).abs() < 1e-12);
    }
}
