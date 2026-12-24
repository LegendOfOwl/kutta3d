//! The first start on a graphics card: its type and memory only allow a guess at the resolution,
//! so measure how fast it really is and correct the guess. Never runs again once there is a
//! result, and never against a choice of the user.

use crate::{
    builder::{CELL_CHOICES, Tunnel},
    metrics::MIN_STEPS,
};

/// Slower frames than this ask for fewer cells, which should then bring at least `GOAL_MS`.
const SLOW_MS: f32 = 40.0;
const GOAL_MS: f32 = 33.0;
/// More cells only if this many steps of them take no longer than `ROOM_MS`: far enough from slow
/// that the next measurement does not take them back.
const STEPS_WITH_ROOM: f32 = 4.0;
const ROOM_MS: f32 = 9.0;
/// The most that is chosen without asking.
const MOST: u32 = 8;
/// A measurement: the first frames after a new grid do not count.
const SETTLE_MS: f32 = 1200.0;
const SKIPPED_FRAMES: u32 = 3;
const MEASURE_MS: f32 = 1500.0;
const MIN_FRAMES: usize = 4;
/// Watched for this long, because the smoke grows and the card warms up.
const WATCH_MS: f32 = 20_000.0;
/// Share of the pixels per side for a card that takes longer than `PICTURE_MS` for the picture
/// alone, and what is left of that time then. It also gets `Renderer::economy`.
const COARSE: f32 = 0.6;
const PICTURE_MS: f32 = 18.0;
const LEFT: f32 = 0.4;

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Choice {
    pub million_cells: u32,
    /// Pixels of the picture per pixel of the screen, along each side.
    pub sharpness: f32,
}

pub struct Tuner {
    pub choice: Choice,
    waited: f32,
    skipped: u32,
    /// (frame, solver) in ms. The solver is unknown on cards without timestamps.
    frames: Vec<(f32, Option<f32>)>,
    /// Since the beginning.
    watched: f32,
    /// More cells are only considered in the first judgement, or it could go up and down.
    judged: bool,
}

#[derive(PartialEq, Debug)]
pub enum Verdict {
    Measuring,
    Change(Choice),
    Done(Choice),
}

impl Tuner {
    pub fn new(million_cells: u32) -> Self {
        let choice = Choice { million_cells, sharpness: 1.0 };
        Tuner { choice, waited: 0.0, skipped: 0, frames: vec![], watched: 0.0, judged: false }
    }

    /// Call for every frame that advanced the flow by `steps`.
    pub fn observe(&mut self, frame_ms: f32, step_ms: Option<f32>, steps: u32, tunnel: &Tunnel) -> Verdict {
        self.waited += frame_ms;
        self.watched += frame_ms;
        self.skipped += 1;
        if self.waited < SETTLE_MS || self.skipped <= SKIPPED_FRAMES {
            return Verdict::Measuring;
        }
        self.frames.push((frame_ms, step_ms.map(|ms| ms * steps as f32)));
        let measured: f32 = self.frames.iter().map(|f| f.0).sum();
        if measured < MEASURE_MS || self.frames.len() < MIN_FRAMES {
            return Verdict::Measuring;
        }
        // The median, because a disk or another program can hold up single frames.
        self.frames.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (frame, solver) = self.frames[self.frames.len() / 2];
        let next = self.judge(frame, solver, steps, tunnel);
        self.restart();
        self.judged = true;
        if next == self.choice {
            return if self.watched < WATCH_MS { Verdict::Measuring } else { Verdict::Done(next) };
        }
        self.choice = next;
        Verdict::Change(next)
    }

    /// Something other than the card held the picture up: begin the measurement again.
    pub fn restart(&mut self) {
        (self.waited, self.skipped, self.frames) = (0.0, 0, vec![]);
    }

    fn judge(&self, frame: f32, solver: Option<f32>, steps: u32, tunnel: &Tunnel) -> Choice {
        let now = self.choice;
        let cells = now.million_cells as f32;
        // Without timestamps the picture is taken for a third of the frame.
        let solver = solver.unwrap_or(frame * 0.67).min(frame);
        let mut choices = CELL_CHOICES.into_iter().filter(|n| tunnel.affords(*n));
        if frame > SLOW_MS {
            let picture = frame - solver;
            let lighter = picture > PICTURE_MS && now.sharpness == 1.0;
            let (sharpness, picture) = if lighter { (COARSE, picture * LEFT) } else { (now.sharpness, picture) };
            let few_steps = solver / steps.max(1) as f32 * MIN_STEPS as f32;
            let predicted = |n: u32| picture + few_steps * n as f32 / cells;
            let fewer = choices.clone().rev().find(|n| {
                (*n < now.million_cells || lighter && *n == now.million_cells) && predicted(*n) <= GOAL_MS
            });
            let fewest = choices.next().unwrap_or(now.million_cells).min(now.million_cells);
            let million_cells = fewer.unwrap_or(fewest);
            return Choice { million_cells, sharpness };
        }
        let step = solver / steps.max(1) as f32;
        let fits = |n: &u32| (cells as u32..=MOST).contains(n) && step * STEPS_WITH_ROOM * *n as f32 / cells <= ROOM_MS;
        let more = choices.rev().find(fits).filter(|_| !self.judged && frame <= GOAL_MS);
        Choice { million_cells: more.unwrap_or(now.million_cells), ..now }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TUNNEL: Tunnel = Tunnel {
        million_cells: 1,
        margin: None,
        symmetry: true,
        clearance: 0.02,
        memory_budget: 2 << 30,
        max_cells: u64::MAX,
        compact: true,
    };

    /// Runs a card with a cost per step and million cells and a cost of the picture, as the window
    /// would. Returns the result and the number of changes on the way.
    fn run(start: u32, step: f32, picture: f32, timestamps: bool) -> (Choice, u32) {
        let mut tuner = Tuner::new(start);
        let mut changes = 0;
        for _ in 0..100_000 {
            let Choice { million_cells, sharpness } = tuner.choice;
            let step_ms = step * million_cells as f32;
            // What `StepController` settles on.
            let steps = ((12.5 / step_ms) as u32).clamp(MIN_STEPS, 32);
            let frame = (step_ms * steps as f32 + picture * sharpness * sharpness).max(16.7);
            match tuner.observe(frame, timestamps.then_some(step_ms), steps, &TUNNEL) {
                Verdict::Measuring => {}
                Verdict::Change(_) => changes += 1,
                Verdict::Done(choice) => return (choice, changes),
            }
        }
        panic!("never done")
    }

    #[test]
    fn a_fast_card_keeps_its_resolution() {
        assert_eq!(run(8, 0.3, 5.0, true), (Choice { million_cells: 8, sharpness: 1.0 }, 0));
        assert_eq!(run(8, 0.3, 5.0, false), (Choice { million_cells: 8, sharpness: 1.0 }, 0));
    }

    #[test]
    fn a_card_that_slows_down_later_is_noticed() {
        let mut tuner = Tuner::new(1);
        let (mut watched, mut verdict) = (0.0, Verdict::Measuring);
        while verdict == Verdict::Measuring {
            let frame = if watched < 8000.0 { 20.0 } else { 120.0 };
            watched += frame;
            verdict = tuner.observe(frame, Some(8.0), MIN_STEPS, &TUNNEL);
        }
        assert_eq!(verdict, Verdict::Change(Choice { million_cells: 1, sharpness: COARSE }));
    }

    #[test]
    fn a_wrong_guess_is_corrected() {
        // A discrete card with much memory and little speed.
        let (slow, _) = run(8, 6.0, 8.0, true);
        assert!(slow.million_cells == 1 && slow.sharpness == 1.0, "{slow:?}");
        // A fast one that shares the memory of the computer.
        assert_eq!(run(1, 0.35, 6.0, true).0.million_cells, 5);
        // One that is slow at everything.
        assert_eq!(run(1, 15.0, 60.0, true), (Choice { million_cells: 1, sharpness: COARSE }, 1));
    }

    #[test]
    fn it_ends_soon_and_does_not_swing() {
        for timestamps in [true, false] {
            for start in [1, 3, 5, 8] {
                for step in 1..60 {
                    for picture in [2.0, 10.0, 30.0, 90.0] {
                        let (choice, changes) = run(start, step as f32 * 0.25, picture, timestamps);
                        assert!(changes <= 3, "{start} {step} {picture}: {choice:?} after {changes}");
                    }
                }
            }
        }
    }
}
