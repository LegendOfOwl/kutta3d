//! What the air pushes on the parts of the body, from the walls of the solver. Without friction: the solver has none.

use super::setup::{ANGLES, BASE, Case, FINS, Level, MACHS, Plan};
use crate::analysis::rocket::RocketReport;
use k3d_aero::{
    rocket::{Drag, MAX_MACH},
    rotor::Air,
};
use k3d_gas::les::Les;
use serde::{Deserialize, Serialize};

/// Mean over blocks of time and the spread between them.
#[derive(Clone, Copy, Default, PartialEq, Debug, Serialize, Deserialize)]
pub struct Share {
    pub mean: f64,
    pub spread: f64,
}

/// Coefficients along the wind over the frontal area of the body.
#[derive(Clone, Copy, Default, PartialEq, Debug, Serialize, Deserialize)]
pub struct Loads {
    pub body: Share,
    pub fins: Share,
    /// Not to be shown: finer cells do not make it reliable (DESIGN.md, k3d-gas).
    pub base: Share,
}

/// The drag of the rocket of a case as the fast analysis has it, without an angle, for a rocket that is really this long in metres.
pub fn known_drag(case: &Case, length: f32) -> Option<Drag> {
    let air = Air::default();
    // Its own limit is the fastest wind that is offered here.
    let speed = case.mach.min(0.9999 * MAX_MACH) * air.sound;
    Some(RocketReport::of(&case.scene, length, speed as f32, 0.0, 0.0)?.rocket.at(speed, &air).ok()?.drag)
}

/// What a recording of such a flow holds besides its moments.
#[derive(Clone, Copy, PartialEq, Debug, Serialize, Deserialize)]
pub struct Fast {
    pub mach: f64,
    /// Degrees.
    pub alpha: f32,
    /// Between the rocket and the wind, however it came to it.
    #[serde(default)]
    pub tilt: f32,
    pub level: Level,
    /// Narrowest cells per diameter.
    pub fineness: f64,
    /// Cells across the thickness of a fin. None: no fins.
    #[serde(default)]
    pub fin_cells: Option<f64>,
    /// None if it was too short for any.
    pub loads: Option<Loads>,
}

impl Fast {
    pub(crate) fn is_sane(&self) -> bool {
        let shares = self.loads.iter().flat_map(|l| [l.body, l.fins, l.base]).all(|s| s.mean.is_finite() && s.spread.is_finite());
        MACHS.contains(&self.mach) && ANGLES.contains(&self.alpha) && self.fineness > 0.0 && self.fineness.is_finite() && self.tilt.is_finite() && self.fin_cells.is_none_or(f64::is_finite) && shares
    }

    pub fn is_straight(&self) -> bool {
        self.tilt.max(self.alpha.abs()) < 0.05
    }

    /// The parts were compared with known bodies without an angle only.
    pub fn trusted(&self) -> Option<Loads> {
        self.loads.filter(|_| self.is_straight())
    }

    /// Percent by which the drag of the fins may be off. Their blunt edges are few cells thick: against the fast analysis at Mach 2 and 3 it was
    /// 24 and 43% low with 1.2 cells across them, which is no number to show, 16% high and 17% low with 1.8, 5% high and 8% low with 2.4.
    pub fn doubt_of_fins(&self) -> Option<u32> {
        match self.fin_cells? {
            n if n < 1.7 => None,
            n if n < 2.3 => Some(20),
            _ => Some(10),
        }
    }

    pub fn has_no_fins(&self) -> bool {
        self.fin_cells.is_none()
    }
}

/// Gathers them while the recording is made.
#[derive(Default)]
pub(super) struct Gather(Vec<[f64; 3]>);

impl Gather {
    /// The means since the last call.
    pub fn block(&mut self, les: &mut Les, plan: &Plan) -> Result<(), String> {
        let area = std::f64::consts::FRAC_PI_4;
        let mut all = [0.0; 3];
        for (wall, push) in les.wall_list().iter().zip(les.pushes()?) {
            all[usize::from(wall.part).min(2)] += f64::from(push[0]) / (0.5 * plan.case.mach.powi(2) * area);
        }
        self.0.push(all);
        les.clear_sums();
        Ok(())
    }

    pub fn result(&self) -> Option<Loads> {
        let n = self.0.len() as f64;
        let share = |part: usize| {
            let mean = self.0.iter().map(|b| b[part]).sum::<f64>() / n;
            let spread = (self.0.iter().map(|b| (b[part] - mean).powi(2)).sum::<f64>() / (n - 1.0).max(1.0)).sqrt();
            Share { mean, spread }
        };
        (!self.0.is_empty()).then(|| Loads { body: share(0), fins: share(usize::from(FINS)), base: share(usize::from(BASE)) })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_are_shown_where_they_were_checked() {
        let share = Share { mean: 0.1, spread: 0.0 };
        let fast = |tilt: f32, fin_cells| Fast { mach: 2.0, alpha: 0.0, tilt, level: Level::Fine, fineness: 53.0, fin_cells, loads: Some(Loads { body: share, fins: share, base: share }) };
        assert!(fast(0.0, None).trusted().is_some() && fast(5.0, None).trusted().is_none());
        // The fins of the ready-made rocket at the three levels, and thinner ones at the finest.
        assert_eq!([1.2, 1.8, 2.4, 1.0].map(|n| fast(0.0, Some(n)).doubt_of_fins()), [None, Some(20), Some(10), None]);
        assert!(fast(0.0, None).has_no_fins() && fast(0.0, None).doubt_of_fins().is_none());
    }
}
