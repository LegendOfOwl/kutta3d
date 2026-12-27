//! The recorder lets the flow settle, then takes a moment at even intervals, however long the steps take.

use super::{Before, Deck, State};
use crate::{
    flow::{
        builder::Change,
        engine::{Engine, frame::moves_by_itself},
        tape::{About, Air, PARTICLES, Pose, RATE, Tape, length},
    },
    text::Message,
};
use glam::Mat4;
use k3d_geom::types::Domain;
use k3d_render::{BodyColor, Rake, Shot, ShotError, Smoke, SmokeTint, ViewSettings, VortexMode, Vortices, smoke_life};
use std::{collections::VecDeque, sync::Arc, time::Instant};

/// Most steps between two pictures while recording, so that the smoke moves by one cell at a time.
const STEPS_AT_ONCE: u32 = 12;
/// Most milliseconds of the solver at once: the window has to answer, and the driver gives up on long work.
const LONGEST_MS: f32 = 100.0;
/// Chord passages before a recording at least.
const LEAST_WARMUP: f32 = 5.0;
/// Smoke lines, and the least gap between those around a body in reference lengths.
const LINES: u32 = 480;
const LEAST_GAP: f32 = 0.035;
/// The most bytes that the volume smoke may take in a whole recording at full resolution.
pub(super) const MOST_CLOUD: u64 = 1_000_000_000;

/// A recording being made.
pub struct Taking {
    pub seconds: f32,
    pub(super) million_cells: u32,
    pub(super) before: Before,
    /// The volume smoke, if it is recorded too.
    pub(super) vortices: Option<Vortices>,
    pub(super) state: State,
    /// Not before the tunnel is there.
    pub(super) run: Option<Run>,
}

pub(super) struct Run {
    pub(super) tape: Tape,
    /// Steps of the solver at the beginning, at the first moment, and from one second to the next.
    began: u64,
    first: u64,
    per_second: f64,
    /// Moments taken, and how many there will be.
    taken: u32,
    total: u32,
    /// Of those that have not arrived.
    under_way: VecDeque<Pose>,
    walls: Vec<Mat4>,
    clock: Instant,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Progress {
    /// The flow has not settled yet.
    pub warming: bool,
    /// 0..1, of the warm-up and then of the recording.
    pub share: f32,
    /// Seconds recorded.
    pub done: f32,
    /// Seconds until the end, once that can be told.
    pub left: Option<f32>,
}

/// Smoke lines for a recording. Those that somebody has placed stay as they are. `length`: the reference length.
pub(crate) fn recorded_lines(v: &ViewSettings, is_wing: bool, length: f32) -> (Smoke, Rake) {
    if v.smoke.on {
        return (v.smoke.clone(), v.rake.clone());
    }
    let smoke = Smoke { on: true, inlet: false, particles: PARTICLES, tint: SmokeTint::Speed, strength: 0.9, radius: 0.005 };
    let (rows, count) = if is_wing {
        (2 * v.rake.rows, LINES)
    } else {
        // Closer together they would hide a slender body.
        let [across, up] = [v.rake.width, v.rake.height].map(|l| (l / (LEAST_GAP * length)).max(2.0));
        let count = ((across * up) as u32).min(LINES);
        ((count as f32 * up / across).sqrt().round() as u32, count)
    };
    (smoke, Rake { rows: rows.clamp(1, 64), count, ..v.rake.clone() })
}

impl Run {
    fn step_of(&self, moment: u32) -> u64 {
        self.first + (f64::from(moment) * self.per_second / f64::from(RATE)).round() as u64
    }
}

impl Engine {
    /// Whether a recording would hold the volume smoke: where it is shown now.
    pub fn records_cloud(&self) -> bool {
        let v = &self.view.vortices;
        v.on && v.mode == VortexMode::Smoke && v.opacity > 0.0
    }

    /// Record so many seconds of the flow as it is set up now, on a grid of its own.
    pub fn record(&mut self, seconds: f32, million_cells: u32) {
        if !self.is_live() || self.lost || self.sim.is_none() || self.reference.is_none() {
            return;
        }
        let seconds = length(seconds);
        let before = self.before();
        let vortices = self.records_cloud().then(|| before.vortices.clone());
        if self.tunnel.million_cells != million_cells {
            self.tunnel.million_cells = million_cells;
            self.request_again(Change::Tunnel);
        }
        (self.view.smoke, self.view.rake) = self.recorded_lines();
        self.view.body.color = BodyColor::Cp;
        self.deck = Deck::Taking(Box::new(Taking { seconds, million_cells, before, vortices, state: self.state(), run: None }));
    }

    /// End a recording early and show what there is of it. Needs two moments.
    pub fn finish_tape(&mut self) {
        if let Deck::Taking(t) = &mut self.deck
            && let Some(run) = t.run.as_mut().filter(|r| r.taken > 1)
        {
            run.total = run.taken;
        }
    }

    pub fn tape_progress(&self) -> Option<Progress> {
        let Deck::Taking(t) = &self.deck else { return None };
        let nothing = Progress { warming: true, share: 0.0, done: 0.0, left: None };
        let Some((run, sim)) = t.run.as_ref().zip(self.sim.as_ref()) else { return Some(nothing) };
        let now = sim.steps_done();
        let last = run.step_of(run.total - 1);
        let gone = now.saturating_sub(run.began);
        let elapsed = run.clock.elapsed().as_secs_f32();
        let left = (elapsed > 2.0 && gone > 0).then(|| last.saturating_sub(now) as f32 * elapsed / gone as f32);
        let part = |from: u64, to: u64| (now.saturating_sub(from) as f32 / to.saturating_sub(from).max(1) as f32).min(1.0);
        let warming = now < run.first;
        let share = if warming { part(run.began, run.first) } else { part(run.first, last) };
        Some(Progress { warming, share, done: share * t.seconds * !warming as u32 as f32, left })
    }

    /// Second of the recording on the picture that is on screen.
    #[cfg(test)]
    pub(in crate::flow::engine) fn taking_second(&self) -> Option<f32> {
        let Deck::Taking(t) = &self.deck else { return None };
        let run = t.run.as_ref()?;
        Some((self.sim.as_ref()?.steps_done().saturating_sub(run.first) as f64 / run.per_second) as f32)
    }

    /// Steps of the solver for a second of a recording on the grid in use. The scene plays its animation at the pace of its
    /// own; without one the air passes the chord once.
    pub(super) fn steps_per_second(&self) -> f64 {
        let passages = if self.playing && self.scene.loop_len > 0.0 && moves_by_itself(&self.scene) { self.anim_rate } else { 1.0 };
        // A moment is never shorter than a step.
        f64::from(passages * self.cells_per_chord() / self.pace.unit).max(f64::from(RATE))
    }

    /// Steps until the flow has settled and all smoke is younger than the flow.
    pub(super) fn warmup(&self, d: &Domain) -> u64 {
        let wind = self.pace.wind().max(0.3);
        let life = smoke_life(d) / (self.pace.unit * wind);
        (life as u64).max(self.steps_for(LEAST_WARMUP)) + 1
    }

    pub(super) fn recorded_lines(&self) -> (Smoke, Rake) {
        recorded_lines(&self.view, self.reference.is_some_and(|r| r.is_wing), self.chord())
    }

    /// Steps for this picture, and whether a moment is due after them. None: there is nothing to record any more.
    pub(in crate::flow::engine) fn taking_steps(&mut self) -> Option<(u32, bool)> {
        if self.leave_if_changed() {
            return None;
        }
        self.collect_shots();
        if !matches!(&self.deck, Deck::Taking(_)) {
            return None;
        }
        if self.is_building() || self.waits_for_rotors() {
            return Some((0, false));
        }
        let ready = matches!(&self.deck, Deck::Taking(t) if t.run.is_some());
        if !ready {
            self.start_run();
        }
        let done = self.sim.as_ref()?.steps_done();
        let most = self.controller.step_ms().map_or(STEPS_AT_ONCE, |ms| (LONGEST_MS / ms) as u32).clamp(1, STEPS_AT_ONCE);
        let Deck::Taking(t) = &self.deck else { return None };
        let run = t.run.as_ref()?;
        if run.taken >= run.total {
            // The last ones are still on their way.
            return Some((0, false));
        }
        let left = run.step_of(run.taken).saturating_sub(done).max(1);
        let due = left <= u64::from(most);
        if due && !self.render.takes_shots() {
            return Some((0, false));
        }
        // Even batches: one of two steps after two of twelve would show in the forces.
        let batches = left.div_ceil(u64::from(most)).max(1);
        Some((left.div_ceil(batches) as u32, due))
    }

    fn start_run(&mut self) {
        let Some(sim) = &self.sim else { return };
        let (domain, began) = (*sim.domain(), sim.steps_done());
        let first = began + self.warmup(&domain);
        let per_second = self.steps_per_second();
        // The skin of the bodies, a few cells thick on both sides of thin ones.
        let skin: f32 = self.parts.iter().zip(&self.world).map(|(p, m)| p.mesh.area() * m.x_axis.truncate().length_squared()).sum();
        let room = (skin / domain.dx.powi(2) * 5.0) as u64 + 4096;
        let room = room.min(domain.cells() / 8) as u32;
        let lift_leads = self.reference.is_some_and(|r| r.is_wing);
        let (smoke, rake) = (self.view.smoke.clone(), self.view.rake.clone());
        let Deck::Taking(t) = &self.deck else { return };
        let vortices = t.vortices.clone();
        let total = (t.seconds * RATE).round() as u32 + 1;
        self.render.reset_smoke();
        self.render.start_tape(&smoke, &rake, room, [vortices.as_ref().map(|_| MOST_CLOUD / u64::from(total)), None]);
        let scene = self.scene.clone();
        let pace = (per_second * f64::from(self.pace.unit)) as f32;
        let air = Some(Air { pace: self.pace, wind: self.wind });
        let Deck::Taking(t) = &mut self.deck else { return };
        // It begins with what the live flow showed. The lines are there in any case.
        let smoke = Smoke { on: t.before.smoke.on || vortices.is_none(), ..smoke };
        let about = About { scene, domain, million_cells: t.million_cells, smoke, rake, vortices, pace, air, shocks: None, fast: None, lift_leads };
        t.run = Some(Run { tape: Tape::new(about), began, first, per_second, taken: 0, total, under_way: VecDeque::new(), walls: vec![], clock: Instant::now() });
    }

    /// After the picture of the moment has been encoded into the same commands.
    pub(in crate::flow::engine) fn take_shot(&mut self, encoder: &mut wgpu::CommandEncoder, steps_done: u64) {
        let walls: Vec<Mat4> = (0..self.world.len()).filter(|i| self.is_wall(*i)).map(|i| self.world[i]).collect();
        let turns = self.blade_turns.iter().map(|t| t[0]).collect();
        let Deck::Taking(t) = &mut self.deck else { return };
        let Some(run) = &mut t.run else { return };
        let moved = run.walls != walls;
        run.walls = walls;
        let at = (steps_done.saturating_sub(run.first) as f64 / run.per_second) as f32;
        run.under_way.push_back(Pose { at, playhead: self.playhead, turns });
        run.taken += 1;
        self.render.take_shot(encoder, moved);
    }

    /// Forces of the batch that ended with this step.
    pub(in crate::flow::engine) fn note_loads(&mut self, step: u64, cl: f32, cd: f32) {
        if let Deck::Taking(t) = &mut self.deck
            && let Some(run) = &mut t.run
            && cl.is_finite()
            && cd.is_finite()
            && step >= run.first
            && step <= run.step_of(run.total - 1)
        {
            run.tape.loads.push([((step - run.first) as f64 / run.per_second) as f32, cl, cd]);
        }
    }

    /// The flow began anew under a recording, so this one does too.
    pub(in crate::flow::engine) fn restart_tape(&mut self) {
        if let Deck::Taking(t) = &mut self.deck {
            t.run = None;
        }
    }

    fn collect_shots(&mut self) {
        while let Some(shot) = self.render.next_shot() {
            if let Err(why) = self.keep_shot(shot) {
                return self.cut_short(why);
            }
        }
        if let Deck::Taking(t) = &self.deck
            && let Some(run) = &t.run
            && run.tape.shots.len() as u32 >= run.total
        {
            self.end_recording();
        }
    }

    fn keep_shot(&mut self, shot: Result<Shot, ShotError>) -> Result<(), ShotError> {
        if let Deck::Taking(t) = &mut self.deck
            && let Some(run) = &mut t.run
            && let Some(pose) = run.under_way.pop_front()
        {
            run.tape.push(pose, shot?);
        }
        Ok(())
    }

    /// A moment is missing. What came before it is whole.
    pub(in crate::flow::engine) fn cut_short(&mut self, why: ShotError) {
        self.error = Some(match why {
            ShotError::Memory => Message::new("Bilgisayarın belleği doldu, kayıt burada bitti.", "The memory of the computer is full; the recording ends here."),
            ShotError::Lost => Message::new("Ekran kartı bir anı vermedi, kayıt burada bitti.", "The graphics card did not hand over a moment; the recording ends here."),
        });
        self.end_recording();
    }

    fn end_recording(&mut self) {
        let Deck::Taking(t) = std::mem::take(&mut self.deck) else { return };
        let Taking { before, vortices, state, million_cells, run, seconds } = *t;
        let Some(run) = run.filter(|r| r.tape.shots.len() > 1) else {
            // Nothing to show.
            self.deck = Deck::Taking(Box::new(Taking { before, vortices, state, million_cells, run: None, seconds }));
            return self.go_live();
        };
        let mut tape = run.tape;
        tape.finish_loads();
        (self.view.smoke.on, self.view.vortices.on) = (tape.about.smoke.on, tape.has_cloud());
        self.start_playing(Arc::new(tape), before);
        if let Deck::Playing(p) = &mut self.deck {
            p.state = Some(state);
        }
    }
}
