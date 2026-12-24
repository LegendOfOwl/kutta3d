//! The whole helicopter in the simplest useful form: weight, drag area, one main rotor.

use super::{Aim, Air, AxialOptions, Forward, ForwardOptions, ForwardResult, Rotor, Section, axial_trim, forward};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

const GRAVITY: f64 = 9.80665;

/// How the power on hand changes with height.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Engine {
    /// Electric, or an engine held below what it could give.
    #[default]
    Constant,
    /// Piston engine without supercharger: 1.132 rho/rho0 - 0.132 (Gagg and Farrar, 1934).
    Piston,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Helicopter {
    pub rotor: Rotor,
    pub rpm: f64,
    /// Kilograms.
    pub mass: f64,
    /// Drag of everything but the rotor over the dynamic pressure, square metres.
    pub drag_area: f64,
    /// Power for tail rotor, gears and the rest, as a share of the main rotor's. An assumption,
    /// not a result; textbooks put the tail rotor alone at 5 to 15 % in hover.
    pub extra: f64,
    /// Shaft power at sea level, watts, if known.
    #[serde(default)]
    pub power: Option<f64>,
    #[serde(default)]
    pub engine: Engine,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Hover {
    /// Newtons per square metre of disc.
    pub disc_loading: f64,
    pub collective: f64,
    /// Main rotor.
    pub rotor_power: f64,
    /// With the extra share.
    pub power: f64,
    pub figure_of_merit: f64,
    /// Induced speed.
    pub downwash: f64,
    /// Power on hand less the power needed.
    pub margin: Option<f64>,
    /// Induced power near the ground over that far from it.
    pub ground: f64,
    pub tip_mach: f64,
    /// Share of the blade that is stalled.
    pub stalled: f64,
}

/// Level flight at one speed.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Cruise {
    pub speed: f64,
    pub induced: f64,
    pub profile: f64,
    pub parasite: f64,
    pub extra: f64,
    pub power: f64,
    /// Angle of the disc, nose up, degrees.
    pub alpha: f64,
    pub rotor: ForwardResult,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Performance {
    /// None if the rotor cannot carry the weight.
    pub hover: Option<Hover>,
    /// Speeds the rotor can be trimmed at. The point at rest uses even inflow and may differ
    /// from `hover`, which resolves it along the blade, by two or three per cent.
    pub curve: Vec<Cruise>,
    /// Least power, and speed for it.
    pub endurance: Option<(f64, f64)>,
    /// Least energy per way: speed and power. Fuel is taken to follow the power.
    pub range: Option<(f64, f64)>,
    /// Where the needed power reaches that on hand.
    pub fastest: Option<f64>,
    /// Lowest speed with a warning of retreating blade stall.
    pub stall: Option<f64>,
}

/// Induced speed near the ground over that far from it, at the same thrust, with the rotor
/// `height` above the ground (Cheeseman and Bennett, ARC R&M 3021, 1955). The theory holds
/// from half a radius upwards; below, its value there is kept.
pub fn ground_effect(height: f64, radius: f64) -> f64 {
    let x = radius / (4.0 * height.max(0.5 * radius));
    1.0 - x * x
}

/// Lowest point of values over speeds, with a parabola through the three points around it.
fn lowest(points: &[(f64, f64)]) -> Option<f64> {
    let i = (0..points.len()).min_by(|&a, &b| points[a].1.total_cmp(&points[b].1))?;
    if i == 0 || i + 1 == points.len() {
        return None;
    }
    let [(x0, y0), (x1, y1), (x2, y2)] = [points[i - 1], points[i], points[i + 1]];
    let (a, b) = ((x1 - x0) * (y1 - y2), (x1 - x2) * (y1 - y0));
    let d = 2.0 * (a - b);
    Some(if d.abs() < 1e-300 { x1 } else { x1 - ((x1 - x0) * a - (x1 - x2) * b) / d })
}

fn between(points: &[(f64, f64)], x: f64) -> f64 {
    let i = points.partition_point(|p| p.0 < x).clamp(1, points.len() - 1);
    let (a, b) = (points[i - 1], points[i]);
    a.1 + (b.1 - a.1) * (x - a.0) / (b.0 - a.0)
}

impl Helicopter {
    pub fn weight(&self) -> f64 {
        self.mass * GRAVITY
    }

    fn check(&self) -> Result<(), String> {
        let ok = [self.rpm, self.mass].iter().all(|x| x.is_finite() && *x > 0.0)
            && [self.drag_area, self.extra].iter().all(|x| x.is_finite() && *x >= 0.0)
            && self.power.is_none_or(|p| p.is_finite() && p > 0.0);
        if ok { Ok(()) } else { Err("invalid mass, rotation, drag area or power".into()) }
    }

    /// Power on hand at a height.
    pub fn available(&self, air: &Air) -> Option<f64> {
        let share = match self.engine {
            Engine::Constant => 1.0,
            Engine::Piston => (1.132 * air.rho / 1.225 - 0.132).max(0.0),
        };
        self.power.map(|p| p * share)
    }

    /// Hover, with the rotor `height` above the ground or far from it. The rotor carries the
    /// weight only; the push of its wake on the fuselage (a few per cent) is left out.
    pub fn hover(&self, sections: &[Section], air: &Air, height: Option<f64>) -> Result<Hover, String> {
        self.check()?;
        let ground = height.map_or(1.0, |h| ground_effect(h, self.rotor.radius));
        let o = AxialOptions { induced: ground, ..Default::default() };
        let r = axial_trim(&self.rotor, sections, air, 0.0, self.rpm, self.weight(), &o)?;
        let power = r.power * (1.0 + self.extra);
        Ok(Hover {
            disc_loading: self.weight() / self.rotor.disc_area(),
            collective: r.operating.collective,
            rotor_power: r.power,
            power,
            figure_of_merit: r.figure_of_merit.unwrap_or(0.0),
            downwash: r.induced,
            margin: self.available(air).map(|p| p - power),
            ground,
            tip_mach: r.tip_mach,
            stalled: r.stalled_share(),
        })
    }

    /// Induced power of the blade element solution in hover over the ideal one.
    fn induced(&self, sections: &[Section], air: &Air) -> Result<f64, String> {
        let r = axial_trim(&self.rotor, sections, air, 0.0, self.rpm, self.weight(), &AxialOptions::default())?;
        let ideal = r.thrust * (r.thrust / (2.0 * air.rho * self.rotor.disc_area())).sqrt();
        Ok((r.split.induced / ideal).clamp(1.0, 2.0))
    }

    /// Level flight. `induced` is the factor on ideal induced power.
    fn at(&self, sections: &[Section], air: &Air, speed: f64, induced: f64) -> Result<Cruise, String> {
        let weight = self.weight();
        let drag = 0.5 * air.rho * speed * speed * self.drag_area;
        let o = ForwardOptions { induced, ..Default::default() };
        // The disc tilts until its thrust and its own rearward force balance weight and drag:
        // T = W cos a - D sin a, H = -W sin a - D cos a.
        let mut alpha = -(drag / weight).atan();
        let mut last = None;
        for _ in 0..12 {
            let thrust = weight * alpha.cos() - drag * alpha.sin();
            let r = forward(&self.rotor, sections, air, &Forward { speed, alpha: alpha.to_degrees(), rpm: self.rpm, aim: Aim::Thrust(thrust) }, &o)?;
            let next = -(r.rear + drag * alpha.cos()).atan2((weight * weight - (r.rear + drag * alpha.cos()).powi(2)).max(1e-9).sqrt());
            let done = (next - alpha).abs() < 1e-6;
            alpha = next;
            last = Some(r);
            if done {
                break;
            }
        }
        let r = last.ok_or("no trim")?;
        let extra = self.extra * r.power;
        Ok(Cruise {
            speed,
            induced: r.split.induced,
            profile: r.split.profile,
            parasite: r.split.parasite,
            extra,
            power: r.power + extra,
            alpha: alpha.to_degrees(),
            rotor: r,
        })
    }

    pub fn cruise(&self, sections: &[Section], air: &Air, speed: f64) -> Result<Cruise, String> {
        self.check()?;
        self.at(sections, air, speed, self.induced(sections, air)?)
    }

    /// Hover and level flight up to `top` metres per second.
    pub fn performance(&self, sections: &[Section], air: &Air, top: f64) -> Result<Performance, String> {
        self.check()?;
        self.rotor.check_with(sections, air)?;
        let Ok(hover) = self.hover(sections, air, None) else { return Ok(Performance::default()) };
        let induced = self.induced(sections, air)?;
        const STEPS: usize = 24;
        let curve: Vec<Cruise> = (0..=STEPS)
            .into_par_iter()
            .map(|i| self.at(sections, air, top * i as f64 / STEPS as f64, induced).ok())
            .collect::<Vec<_>>()
            .into_iter()
            .map_while(|c| c)
            .collect();
        let power: Vec<(f64, f64)> = curve.iter().map(|c| (c.speed, c.power)).collect();
        let way: Vec<(f64, f64)> = power.iter().skip(1).map(|p| (p.0, p.1 / p.0)).collect();
        let named = |x: Option<f64>| x.map(|v| (v, between(&power, v)));
        let fastest = self.available(air).and_then(|p| {
            power.windows(2).rev().find(|w| w[0].1 <= p && w[1].1 > p).map(|w| w[0].0 + (w[1].0 - w[0].0) * (p - w[0].1) / (w[1].1 - w[0].1))
        });
        Ok(Performance {
            endurance: named(lowest(&power)),
            range: named(lowest(&way)),
            fastest,
            stall: curve.iter().find(|c| c.rotor.stall_warning()).map(|c| c.speed),
            hover: Some(hover),
            curve,
        })
    }

    /// Height in the standard atmosphere at which hovering far from the ground takes all the
    /// power on hand, or the blades stall. It is as good as the assumed `engine` and `extra`:
    /// a figure for comparing designs. None without a power, or if it cannot hover at sea level.
    /// Not found below 9000 m gives 9000.
    pub fn hover_ceiling(&self, sections: &[Section]) -> Option<f64> {
        let hovers = |h: f64| self.hover(sections, &Air::standard(h), None).ok().and_then(|r| r.margin).is_some_and(|m| m >= 0.0);
        if !hovers(0.0) {
            return None;
        }
        let (mut low, mut high) = (0.0, 9000.0);
        if hovers(high) {
            return Some(high);
        }
        for _ in 0..14 {
            let middle = 0.5 * (low + high);
            if hovers(middle) { low = middle } else { high = middle }
        }
        Some(low)
    }
}
