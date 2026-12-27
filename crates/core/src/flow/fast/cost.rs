//! What a recording will take, told before it is made. Working out the cells takes a moment, so it is done on a thread.

use super::{
    run::{MOST, PACE},
    setup::{Case, Cells, Level, Placed},
};
use crate::{flow::tape::RATE, text::Message};
use std::sync::mpsc;

/// Cells of this solver that a card does in the time of one of the tunnel, measured on a GeForce RTX 4080 Laptop.
const AGAINST_TUNNEL: f64 = 0.27;
/// Everything besides the steps costs this share on top of them while the flow settles, and while moments are taken.
const PICTURES: [f64; 2] = [1.11, 1.2];
/// Seconds that are lost at the beginning, whatever comes.
const START: f64 = 3.0;
/// Bytes on the card per cell of the solver, of the box of the recording and of that of the shocks.
const PER_CELL: [u64; 3] = [58, 30, 24];

/// Seconds that a single step may take: the window stands still meanwhile, and Windows resets a card that takes much longer.
pub(super) const LONGEST_STEP: f64 = 0.12;

pub(super) fn too_slow() -> Message {
    Message::new("Bu ekran kartı bu hesap için fazla yavaş: pencere donardı.", "This graphics card is too slow for this calculation: the window would freeze.")
}

/// Of a level.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cost {
    /// Of the solver, and the narrowest of them per diameter.
    pub cells: u64,
    pub fineness: f64,
    /// Steps of the solver while the flow settles, and in a second of the recording.
    steps: [f64; 2],
    /// Bytes of a moment.
    moment: [u64; 3],
    /// Bytes on the card.
    pub memory: u64,
}

impl Cost {
    fn new(case: &Case, placed: &Placed, level: Level) -> Result<Cost, Message> {
        let c = Cells::new(case, placed, level)?;
        let all = [c.space.cells() as u64, c.domain.cells(), c.wide.cells()];
        // Steps of a diameter of wind, and bytes of a moment: from runs at Mach 1.5 to 5 with 27 to 53 cells per diameter.
        let steps = c.fineness * (1.82 + 3.81 / case.mach);
        // Skin grows with the cells to the power of 2/3, wakes and shocks with a little more.
        let millions = |i: usize, power: f64| (all[i] as f64 / 1e6).powf(power);
        let moment = [0.18 + 0.084 * millions(1, 2.0 / 3.0), 0.036 * millions(1, 0.8), 0.24 * millions(2, 0.8)];
        Ok(Cost {
            cells: all[0],
            fineness: c.fineness,
            steps: [placed.settling() * steps, PACE * steps],
            moment: moment.map(|megabytes| (1e6 * megabytes) as u64),
            memory: all.iter().zip(PER_CELL).map(|(n, b)| n * b).sum(),
        })
    }

    /// Of a recording of so many seconds. `speed`: cells that the solver does in a second.
    pub fn wait(&self, seconds: f32, speed: f64) -> f32 {
        let steps = self.steps[0] * PICTURES[0] + self.steps[1] * f64::from(seconds) * PICTURES[1];
        (START + steps * self.cells as f64 / speed) as f32
    }

    /// Why a card that can spare so many bytes and does so many cells in a second cannot do it.
    pub fn obstacle(&self, budget: u64, speed: Option<f64>) -> Option<Message> {
        let (need, have) = (self.memory >> 20, budget >> 20);
        if need > have {
            return Some(Message::new(
                format!("Bu düzey {need} MB ekran kartı belleği ister; ayrılabilen {have} MB."),
                format!("This level needs {need} MB of graphics memory; {have} MB can be used."),
            ));
        }
        speed.filter(|s| self.cells as f64 / s > LONGEST_STEP).map(|_| too_slow())
    }

    pub fn bytes(&self, seconds: f32) -> u64 {
        let moments = (seconds * RATE) as u64 + 1;
        moments * self.moment[0] + self.moment[1..].iter().map(|m| (m * moments).min(MOST)).sum::<u64>()
    }
}

/// Speed of the solver on a card where a step of the tunnel with so many cells takes so many milliseconds.
pub fn speed_beside_tunnel(cells: u64, step_ms: f32) -> f64 {
    AGAINST_TUNNEL * cells as f64 / (1e-3 * f64::from(step_ms))
}

type Answer = [Result<Cost, Message>; 3];

/// Asks for the costs of all levels and keeps the newest answer.
#[derive(Default)]
pub(super) struct Asked {
    known: Option<(Case, Answer)>,
    under_way: Option<(Case, mpsc::Receiver<Answer>)>,
}

impl Asked {
    /// Of `Level::ALL`. While somebody moves a slider those of before.
    pub fn follow(&mut self, case: &Case) -> Option<&Answer> {
        if let Some((asked, answer)) = &self.under_way
            && let Ok(answer) = answer.try_recv()
        {
            self.known = Some((asked.clone(), answer));
            self.under_way = None;
        }
        if self.under_way.is_none() && self.known.as_ref().is_none_or(|k| k.0 != *case) {
            let (tell, answer) = mpsc::channel();
            self.under_way = Some((case.clone(), answer));
            let case = case.clone();
            std::thread::spawn(move || {
                let placed = Placed::new(&case);
                let _ = tell.send(Level::ALL.map(|level| Cost::new(&case, placed.as_ref().map_err(Message::clone)?, level)));
            });
        }
        self.known.as_ref().map(|k| &k.1)
    }

    /// Whether what `follow` gives is of this case and not of one before.
    pub fn knows(&self, case: &Case) -> bool {
        self.known.as_ref().is_some_and(|k| k.0 == *case)
    }

    pub fn is_busy(&self) -> bool {
        self.under_way.is_some()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::presets;
    use std::sync::Arc;

    fn case(preset: &str) -> Case {
        Case { scene: Arc::new(presets::get(preset).unwrap()), mach: 2.0, alpha: 0.0 }
    }

    /// Against runs on a GeForce RTX 4080 Laptop: 40 s and 425 MB, 138 s and 820 MB for ten seconds; 260 s and 193 MB for two.
    #[test]
    fn tells_what_was_measured() {
        let case = case("rocket");
        let placed = Placed::new(&case).unwrap();
        for (level, seconds, wait, megabytes) in [(Level::Draft, 10.0, 39.7, 425.0), (Level::Normal, 10.0, 138.0, 820.0), (Level::Fine, 2.0, 260.0, 193.0)] {
            let cost = Cost::new(&case, &placed, level).unwrap();
            let told = [cost.wait(seconds, 1.13e9), cost.bytes(seconds) as f32 / 1e6];
            println!("{level:?}: {told:?}, {} cells", cost.cells);
            assert!((told[0] / wait - 1.0).abs() < 0.2 && (told[1] / megabytes - 1.0).abs() < 0.2, "{level:?}: {told:?}");
        }
    }

    #[test]
    fn says_why_not() {
        let rocket = case("rocket");
        assert!(Placed::new(&Case { mach: 1.2, ..rocket.clone() }).is_err());
        assert!(Placed::new(&Case { alpha: 20.0, ..rocket.clone() }).is_err());
        assert!(["wing", "sphere", "car"].iter().all(|name| Placed::new(&case(name)).is_err()));
        let mut two = (*rocket.scene).clone();
        two.objects.push(two.objects[0].clone());
        assert!(Placed::new(&Case { scene: Arc::new(two), ..rocket.clone() }).is_err());
        // Turned in the scene instead of with the slider, which is the same to the wind.
        let turned = |degrees: f32| {
            let mut scene = (*rocket.scene).clone();
            scene.objects[0].base.rot.z = degrees;
            Case { scene: Arc::new(scene), ..rocket.clone() }
        };
        assert_eq!(rocket.tilt(), 0.0);
        assert!((turned(4.0).tilt() - 4.0).abs() < 0.01 && Placed::new(&turned(4.0)).is_ok());
        assert!(Placed::new(&turned(30.0)).is_err() && Placed::new(&turned(180.0)).is_err());
        assert!((Case { alpha: -7.0, ..rocket.clone() }.tilt() - 7.0).abs() < 0.01);
        let cost = Cost::new(&rocket, &Placed::new(&rocket).unwrap(), Level::Draft).unwrap();
        assert!(cost.obstacle(1 << 29, None).is_some() && cost.obstacle(1 << 32, Some(3e7)).is_some());
        assert_eq!(cost.obstacle(1 << 32, Some(1e9)), None);
    }
}
