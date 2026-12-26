//! The flight of a rocket to its highest point: a mass that thrust, drag and weight act on, in air at rest. It leaves a rail
//! and then flies where its nose points, as a stable rocket without wind does.
//!
//! * The standard atmosphere up to 84.9 km: U.S. Standard Atmosphere, 1976, NASA TM-X-74335,
//!   <https://ntrs.nasa.gov/citations/19770009539>.
//! * Motor files: the RASP format, as <https://www.thrustcurve.org> hands them out.

use super::*;

/// Radius of the Earth for the pull of gravity with height, metres.
const EARTH: f64 = 6_356_766.0;
const PULL: f64 = 9.80665;
/// Seconds after which nobody looks any more.
const LONGEST: f64 = 3600.0;
/// Largest number of points of a flight that are kept.
const KEPT: usize = 600;

/// The air at a height over the sea.
pub fn atmosphere(height: f64) -> Air {
    // Height of the lower edge in metres, temperature there, its change per metre.
    const LAYERS: [(f64, f64, f64); 7] = [
        (0.0, 288.15, -6.5e-3),
        (11_000.0, 216.65, 0.0),
        (20_000.0, 216.65, 1.0e-3),
        (32_000.0, 228.65, 2.8e-3),
        (47_000.0, 270.65, 0.0),
        (51_000.0, 270.65, -2.8e-3),
        (71_000.0, 214.65, -2.0e-3),
    ];
    const GAS: f64 = 287.053;
    // Above the last layer the temperature stays.
    const TOP: f64 = 84_852.0;
    let h = (height * EARTH / (EARTH + height)).max(-1000.0);
    let (mut pressure, mut warm) = (101_325.0, 288.15);
    let through = |p: f64, t: f64, slope: f64, by: f64| {
        if slope == 0.0 { p * (-PULL * by / (GAS * t)).exp() } else { p * (1.0 + slope * by / t).powf(-PULL / (GAS * slope)) }
    };
    for (i, (low, t, slope)) in LAYERS.into_iter().enumerate() {
        let high = LAYERS.get(i + 1).map_or(TOP, |l| l.0);
        let by = h.min(high) - low;
        if i > 0 && by <= 0.0 {
            break;
        }
        (pressure, warm) = (through(pressure, t, slope, by), t + slope * by);
    }
    if h > TOP {
        pressure = through(pressure, warm, 0.0, h - TOP);
    }
    let rho = pressure / (GAS * warm);
    let mu = 1.458e-6 * warm.powf(1.5) / (warm + 110.4);
    Air { rho, nu: mu / rho, sound: (1.4 * GAS * warm).sqrt() }
}

/// A solid motor that sits at the rear end of the rocket.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Motor {
    /// Seconds after the ignition and newtons, straight in between. It starts at 0 and ends without thrust.
    pub curve: Vec<[f64; 2]>,
    /// Kilograms that burn, evenly with the impulse.
    pub propellant: f64,
    /// Metres. The propellant lies around its middle.
    pub length: f64,
    pub diameter: f64,
}

impl Motor {
    /// With the same thrust from the first to the last moment.
    pub fn steady(impulse: f64, thrust: f64, propellant: f64, length: f64, diameter: f64) -> Motor {
        let burn = impulse / thrust;
        Motor { curve: vec![[0.0, thrust], [burn, thrust], [burn, 0.0]], propellant, length, diameter }
    }

    pub fn is_sound(&self) -> bool {
        let c = &self.curve;
        let sizes = [self.propellant, self.length, self.diameter];
        c.len() >= 2
            && c[0][0] >= 0.0
            && c.iter().flatten().chain(&sizes).all(|v| v.is_finite() && *v >= 0.0)
            && c.windows(2).all(|w| w[1][0] >= w[0][0])
            && self.impulse() > 0.0
    }

    /// Newton seconds.
    pub fn impulse(&self) -> f64 {
        self.curve.windows(2).map(|w| 0.5 * (w[0][1] + w[1][1]) * (w[1][0] - w[0][0])).sum()
    }

    /// Seconds.
    pub fn burn(&self) -> f64 {
        self.curve.last().map_or(0.0, |p| p[0])
    }

    pub fn mean_thrust(&self) -> f64 {
        self.impulse() / self.burn().max(1e-9)
    }

    /// Thrust, and the newton seconds given until then.
    fn at(&self, time: f64) -> (f64, f64) {
        let mut given = 0.0;
        for w in self.curve.windows(2) {
            let ([a, f], [b, g]) = (w[0], w[1]);
            if time < b {
                if time < a {
                    return (0.0, given);
                }
                let now = f + (g - f) * (time - a) / (b - a);
                return (now, given + 0.5 * (f + now) * (time - a));
            }
            given += 0.5 * (f + g) * (b - a);
        }
        (0.0, given)
    }

    /// Letter of the class by total impulse: A ends at 2.5 newton seconds, every further one at twice as many.
    pub fn class(&self) -> String {
        let steps = (self.impulse() / 2.5).log2().ceil().max(0.0) as u32;
        match steps {
            s @ 0..26 => char::from(b'A' + s as u8).to_string(),
            s => format!("A{}", char::from(b'A' + ((s - 26) % 26) as u8)),
        }
    }

    /// The first motor of a file in the RASP format (`.eng`), with its name.
    pub fn read(text: &str) -> Option<(String, Motor)> {
        let mut lines = text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with(';'));
        // Name, diameter and length in millimetres, delays, kilograms of propellant and of all, maker.
        let head: Vec<&str> = lines.next()?.split_whitespace().collect();
        let number = |i: usize| head.get(i).and_then(|v| v.parse::<f64>().ok());
        let mut curve = vec![[0.0, 0.0]];
        for line in lines {
            let mut pair = line.split_whitespace().map(|v| v.parse::<f64>().ok());
            let (Some(Some(t)), Some(Some(f))) = (pair.next(), pair.next()) else { break };
            curve.push([t, f]);
            if f <= 0.0 && t > 0.0 {
                break;
            }
        }
        let motor = Motor { curve, propellant: number(4)?, length: 1e-3 * number(2)?, diameter: 1e-3 * number(1)? };
        motor.is_sound().then(|| (head[0].to_string(), motor))
    }
}

/// How it starts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Launch {
    /// Kilograms without the propellant.
    pub mass: f64,
    /// Centre of gravity without the propellant, from the tip of the nose.
    pub gravity: f64,
    /// Of the rail: metres, and degrees from the vertical.
    pub rail: f64,
    pub tilt: f64,
    /// Of the place over the sea, metres.
    pub site: f64,
}

/// One moment.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Moment {
    pub time: f64,
    /// Over the place of the start, and along the ground.
    pub height: f64,
    pub range: f64,
    pub speed: f64,
    pub mach: f64,
    /// Along the path, metres per second squared; what a sensor on board shows is this and the weight.
    pub acceleration: f64,
    pub thrust: f64,
    pub drag: f64,
    /// Drag coefficient.
    pub cd: f64,
    pub mass: f64,
    /// Calibres from the centre of gravity back to the centre of pressure, at zero angle.
    pub margin: f64,
}

impl Moment {
    /// On the way from one to the next, a share of 0 to 1.
    pub fn between(a: &Moment, b: &Moment, share: f64) -> Moment {
        let of = |f: fn(&Moment) -> f64| f(a) + (f(b) - f(a)) * share.clamp(0.0, 1.0);
        Moment {
            time: of(|m| m.time),
            height: of(|m| m.height),
            range: of(|m| m.range),
            speed: of(|m| m.speed),
            mach: of(|m| m.mach),
            acceleration: of(|m| m.acceleration),
            thrust: of(|m| m.thrust),
            drag: of(|m| m.drag),
            cd: of(|m| m.cd),
            mass: of(|m| m.mass),
            margin: of(|m| m.margin),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Flight {
    /// From the ignition to the highest point.
    pub path: Vec<Moment>,
    /// At the end of the rail.
    pub departure: Moment,
    pub burnout: Moment,
    pub fastest: Moment,
    pub top: Moment,
    pub hardest: f64,
    /// After it left the rail.
    pub least_margin: Moment,
    /// It went faster than `MAX_MACH`, where the drag is that of `MAX_MACH`.
    pub beyond: bool,
}

/// Why there is no flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Grounded {
    Rocket(Problem),
    /// The thrust never lifts the weight.
    TooHeavy,
    /// The motor is longer or thicker than the rocket, or no motor.
    Motor,
}

/// Fly a mass with a drag coefficient over an area, `cd(mach, height over the sea, burning)`.
pub fn fly(launch: &Launch, motor: &Motor, area: f64, cd: impl Fn(f64, &Air, bool) -> f64, margin: impl Fn(f64, f64) -> f64) -> Result<Flight, Grounded> {
    if !motor.is_sound() || !(launch.mass > 0.0) {
        return Err(Grounded::Motor);
    }
    let (impulse, burn) = (motor.impulse(), motor.burn());
    let strongest = motor.curve.iter().map(|p| p[1]).fold(0.0, f64::max);
    if strongest <= 0.99 * PULL * launch.mass * launch.tilt.to_radians().cos() {
        return Err(Grounded::TooHeavy);
    }
    let (sin, cos) = launch.tilt.to_radians().sin_cos();
    // Without one the ground holds it.
    let rail = launch.rail.max(0.01);
    // Place and speed: along the ground, upward.
    type State = [f64; 4];
    let look = |time: f64, s: &State| -> (Moment, State) {
        let (height, speed) = (s[1], s[2].hypot(s[3]));
        let air = atmosphere(launch.site + height);
        let (thrust, given) = motor.at(time);
        let left = motor.propellant * (1.0 - given / impulse).max(0.0);
        let mass = launch.mass + left;
        let mach = speed / air.sound;
        let c = if speed > 0.0 { cd(mach, &air, thrust > 0.0) } else { 0.0 };
        let drag = 0.5 * air.rho * speed * speed * area * c;
        let g = PULL * (EARTH / (EARTH + launch.site + height)).powi(2);
        let on_rail = s[0].hypot(s[1]) < rail;
        let ahead = if on_rail || speed < 1e-6 { [sin, cos] } else { [s[2] / speed, s[3] / speed] };
        let mut push = (thrust - drag) / mass;
        let mut change = [s[2], s[3], push * ahead[0], push * ahead[1] - g];
        if on_rail {
            // The rail takes what acts across it, and holds the rocket as long as it is too heavy.
            push = (push - g * cos).max(if speed > 0.0 { f64::MIN } else { 0.0 });
            (change[2], change[3]) = (push * sin, push * cos);
        } else {
            push -= g * ahead[1];
        }
        let m = Moment { time, height, range: s[0], speed, mach, acceleration: push, thrust, drag, cd: c, mass, margin: margin(mach, left) };
        (m, change)
    };
    let mut state: State = [0.0; 4];
    let (mut time, mut path) = (0.0, vec![look(0.0, &state).0]);
    let (mut departure, mut burnout) = (None, None);
    loop {
        let last = path[path.len() - 1];
        // Waiting for more thrust than weight.
        if time > burn && last.speed == 0.0 && last.height <= 0.0 {
            return Err(Grounded::TooHeavy);
        }
        // Meet the end of the burn exactly.
        let fine = (0.005 * burn).clamp(5e-4, 0.02);
        let step = match time {
            t if t < burn => if t < 10.0 { fine } else { 0.1 }.min(burn - t).max(1e-9),
            t if t < burn + 1.0 => 0.02,
            _ => 0.1,
        };
        // Runge and Kutta, fourth order.
        let to = |k: &State, by: f64| -> State { std::array::from_fn(|i| state[i] + by * k[i]) };
        let a = look(time, &state).1;
        let b = look(time + 0.5 * step, &to(&a, 0.5 * step)).1;
        let c = look(time + 0.5 * step, &to(&b, 0.5 * step)).1;
        // A hair before the end: there the thrust may fall at once.
        let d = look(time + step * (1.0 - 1e-9), &to(&c, step)).1;
        let next: State = std::array::from_fn(|i| state[i] + step / 6.0 * (a[i] + 2.0 * b[i] + 2.0 * c[i] + d[i]));
        if next[3] <= 0.0 && last.speed > 0.0 {
            // The highest point lies within this step.
            let share = (state[3] / (state[3] - next[3])).clamp(0.0, 1.0);
            let mut end = to(&a, share * step);
            end[1] = state[1] + 0.5 * state[3] * share * step;
            end[3] = 0.0;
            path.push(look(time + share * step, &end).0);
            break;
        }
        (state, time) = (next, time + step);
        let now = look(time, &state).0;
        if departure.is_none() && now.range.hypot(now.height) >= rail && now.speed > 0.0 {
            let [before, after] = [&last, &now].map(|m| m.range.hypot(m.height));
            departure = Some(Moment::between(&last, &now, (rail - before) / (after - before).max(1e-12)));
        }
        if burnout.is_none() && time >= burn - 1e-7 {
            burnout = Some(now);
        }
        path.push(now);
        if !now.speed.is_finite() || time > LONGEST {
            break;
        }
    }
    let top = path[path.len() - 1];
    let departure = departure.unwrap_or(top);
    let fastest = path.iter().copied().max_by(|a, b| a.speed.total_cmp(&b.speed)).unwrap_or(top);
    let flying = path.iter().copied().filter(|m| m.time >= departure.time && m.mach > 0.1);
    let least_margin = flying.min_by(|a, b| a.margin.total_cmp(&b.margin)).unwrap_or(departure);
    let hardest = path.iter().map(|m| m.acceleration).fold(0.0, f64::max);
    let beyond = fastest.mach > MAX_MACH;
    // Evenly in time for the curves.
    let every = path.len().div_ceil(KEPT);
    let end = path.len() - 1;
    let path = path.into_iter().enumerate().filter(|(i, _)| i % every == 0 || *i == end).map(|(_, m)| m).collect();
    Ok(Flight { path, departure, burnout: burnout.unwrap_or(top), fastest, top, hardest, least_margin, beyond })
}

impl Flight {
    /// At a time after the ignition.
    pub fn at(&self, time: f64) -> Moment {
        let p = &self.path;
        let i = p.partition_point(|m| m.time < time).clamp(1, p.len() - 1);
        let (a, b) = (&p[i - 1], &p[i]);
        Moment::between(a, b, (time - a.time) / (b.time - a.time).max(1e-12))
    }
}

impl Rocket {
    /// With the drag of this shape at every speed and height. While the motor burns, its jet fills its part of the base.
    pub fn launch(&self, launch: &Launch, motor: &Motor) -> Result<Flight, Grounded> {
        self.check().map_err(Grounded::Rocket)?;
        let base = self.base_diameter();
        if !(motor.length > 0.0 && motor.length <= self.length && motor.diameter > 0.0 && motor.diameter <= self.diameter) {
            return Err(Grounded::Motor);
        }
        let filled = (motor.diameter / base).min(1.0).powi(2);
        let skins = self.skins();
        let cd = |mach: f64, air: &Air, burning: bool| {
            let d = self.drag_with(&skins, mach.clamp(1e-3, MAX_MACH) * air.sound, air);
            d.total() - if burning { filled * d.base } else { 0.0 }
        };
        // The centre of pressure depends on the Mach number alone.
        const STEPS: usize = 100;
        let centres: Vec<f64> = (0..=STEPS).map(|i| self.lift(MAX_MACH * i as f64 / STEPS as f64).centre).collect();
        let middle = self.length - 0.5 * motor.length;
        let margin = |mach: f64, left: f64| {
            let x = (mach / MAX_MACH).clamp(0.0, 1.0) * STEPS as f64;
            let i = (x as usize).min(STEPS - 1);
            let centre = centres[i] + (x - i as f64) * (centres[i + 1] - centres[i]);
            let gravity = (launch.mass * launch.gravity + left * middle) / (launch.mass + left);
            (centre - gravity) / self.diameter
        };
        fly(launch, motor, self.area(), cd, margin)
    }
}
