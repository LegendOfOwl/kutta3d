//! The recorder and the player: both stand between the solver and the picture. The recorder lets the flow settle, then
//! takes a moment at even intervals, however long the steps take; the player shows such moments with the solver at rest.

use super::{Conditions, Engine, frame::moves_by_itself};
use crate::{
    flow::{
        builder::Change,
        tape::{About, PARTICLES, Pose, RATE, Tape},
    },
    text::Message,
};
use glam::Mat4;
use k3d_geom::{scene::Scene, types::Domain};
use k3d_render::{BodyColor, Play, Rake, Smoke, SmokeTint, ViewSettings, smoke_life, smoke_particles};
use std::{
    collections::VecDeque,
    f32::consts::TAU,
    sync::Arc,
    time::Instant,
};

/// Most steps between two pictures while recording, so that the smoke moves by one cell at a time.
const STEPS_AT_ONCE: u32 = 12;
/// Most milliseconds of the solver at once: the window has to answer, and the driver gives up on long work.
const LONGEST_MS: f32 = 100.0;
/// Chord passages before a recording at least.
const LEAST_WARMUP: f32 = 5.0;
/// Smoke lines, and the least gap between those around a body in reference lengths.
const LINES: u32 = 480;
const LEAST_GAP: f32 = 0.035;
/// Pictures cost this share on top of the steps, measured with 30 million cells.
const PICTURES: f32 = 1.15;

/// What the live flow was like, to return to.
struct Before {
    million_cells: u32,
    domain: Option<Domain>,
    smoke: Smoke,
    rake: Rake,
    body: BodyColor,
}

/// The state that a recording belongs to. Another one ends it.
struct State {
    scene: Arc<Scene>,
    conditions: Conditions,
    control: Option<f32>,
}

impl PartialEq for State {
    fn eq(&self, o: &State) -> bool {
        // Almost always the very same scene, and looking through a large model takes time.
        (&self.conditions, self.control) == (&o.conditions, o.control) && (Arc::ptr_eq(&self.scene, &o.scene) || self.scene == o.scene)
    }
}

/// A recording being made.
pub struct Taking {
    pub seconds: f32,
    million_cells: u32,
    before: Before,
    state: State,
    /// Not before the tunnel is there.
    run: Option<Run>,
}

struct Run {
    tape: Tape,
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

/// A recording on screen.
pub struct Playing {
    pub tape: Arc<Tape>,
    pub at: f32,
    pub running: bool,
    /// Seconds of the recording in one of the clock.
    pub speed: f32,
    before: Before,
    /// Known once the scene is there.
    state: Option<State>,
    /// Where the walls stand in the cells.
    walls: Option<Vec<Mat4>>,
}

/// Where the picture comes from.
#[derive(Default)]
pub enum Deck {
    #[default]
    Live,
    Taking(Box<Taking>),
    Playing(Box<Playing>),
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

/// What a recording will take, before it is made.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cost {
    /// None while the speed of the card is unknown.
    pub seconds: Option<f32>,
    pub bytes: u64,
}

/// Smoke lines for a recording. Those that somebody has placed stay as they are. `length`: the reference length.
fn recorded_lines(v: &ViewSettings, is_wing: bool, length: f32) -> (Smoke, Rake) {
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

impl Engine {
    pub fn is_live(&self) -> bool {
        matches!(self.deck, Deck::Live)
    }

    /// Steps of the solver for a second of a recording on the grid in use. The scene plays its animation at the pace of its
    /// own; without one the air passes the chord once.
    fn steps_per_second(&self) -> f64 {
        let passages = if self.playing && self.scene.loop_len > 0.0 && moves_by_itself(&self.scene) { self.anim_rate } else { 1.0 };
        // A moment is never shorter than a step.
        f64::from(passages * self.cells_per_chord() / self.pace.unit).max(f64::from(RATE))
    }

    /// Steps until the flow has settled and all smoke is younger than the flow.
    fn warmup(&self, d: &Domain) -> u64 {
        let wind = self.pace.wind().max(0.3);
        let life = smoke_life(d) / (self.pace.unit * wind);
        (life as u64).max(self.steps_for(LEAST_WARMUP)) + 1
    }

    pub fn tape_cost(&self, seconds: f32, million_cells: u32) -> Cost {
        let particles = self.sim.as_ref().map_or(PARTICLES, |sim| {
            // The longer the tunnel in cells, the more nodes a line has.
            let mut d = *sim.domain();
            d.n[0] = (d.n[0] as f32 * (million_cells as f32 * 1e6 / d.cells() as f32).cbrt()) as u32;
            let (smoke, rake) = self.recorded_lines();
            smoke_particles(&smoke, &rake, &d)
        });
        let bytes = u64::from(particles) * 6 * u64::from((seconds * RATE) as u32 + 1);
        let known = self.controller.step_ms().zip(self.sim.as_ref()).map(|(ms, sim)| {
            let d = sim.domain();
            let more = million_cells as f32 * 1e6 / d.cells() as f32;
            let steps = (self.warmup(d) as f64 + self.steps_per_second() * f64::from(seconds)) as f32 * more.cbrt();
            steps * ms * more * PICTURES * 1e-3
        });
        Cost { seconds: known, bytes }
    }

    fn recorded_lines(&self) -> (Smoke, Rake) {
        recorded_lines(&self.view, self.reference.is_some_and(|r| r.is_wing), self.chord())
    }

    fn state(&self) -> State {
        // The size of the real thing moves nothing in the tunnel but a rotor.
        let real = if self.rotors.reports.is_empty() { [0.0; 2] } else { self.real };
        let conditions = Conditions {
            alpha: self.alpha,
            beta: self.beta,
            re: self.re,
            speed: self.speed,
            turbulence: self.turbulence,
            margin: self.tunnel.margin,
            clearance: self.tunnel.clearance,
            real,
            surface: [0.0; 2],
        };
        State { scene: self.scene.clone(), conditions, control: self.control_override }
    }

    fn before(&self) -> Before {
        let v = &self.view;
        Before { million_cells: self.tunnel.million_cells, domain: self.sim.as_ref().map(|s| *s.domain()), smoke: v.smoke.clone(), rake: v.rake.clone(), body: v.body.color }
    }

    /// Record so many seconds of the flow as it is set up now, on a grid of its own.
    pub fn record(&mut self, seconds: f32, million_cells: u32) {
        if !self.is_live() || self.lost || self.sim.is_none() || self.reference.is_none() {
            return;
        }
        let before = self.before();
        if self.tunnel.million_cells != million_cells {
            self.tunnel.million_cells = million_cells;
            self.request_again(Change::Tunnel);
        }
        (self.view.smoke, self.view.rake) = self.recorded_lines();
        self.view.body.color = BodyColor::Cp;
        self.deck = Deck::Taking(Box::new(Taking { seconds, million_cells, before, state: self.state(), run: None }));
    }

    /// Ask for the scene of a recording with the very box it was made in, and show it when it is there.
    pub fn load_tape(&mut self, tape: Arc<Tape>) {
        self.drop_deck();
        let mut before = self.before();
        before.domain = None;
        self.tunnel.million_cells = tape.about.million_cells;
        self.given_box = Some(tape.about.domain);
        self.request(tape.about.scene.clone(), Change::Scene);
        self.start_playing(tape, before);
    }

    fn start_playing(&mut self, tape: Arc<Tape>, before: Before) {
        self.render.end_tape();
        self.picture = None;
        self.deck = Deck::Playing(Box::new(Playing { tape, at: 0.0, running: true, speed: 1.0, before, state: None, walls: None }));
    }

    /// Back to the flow, without the recording.
    pub fn go_live(&mut self) {
        if self.drop_deck() {
            self.request_again(Change::Tunnel);
        }
    }

    /// Returns whether the live flow needs another tunnel.
    pub(super) fn drop_deck(&mut self) -> bool {
        let (before, cells) = match std::mem::take(&mut self.deck) {
            Deck::Live => return false,
            Deck::Taking(t) => (t.before, t.million_cells),
            Deck::Playing(p) => (p.before, p.tape.about.million_cells),
        };
        self.render.play(None);
        self.render.end_tape();
        self.render.reset_smoke();
        self.given_box = None;
        // Somebody may have chosen other cells just now.
        if self.tunnel.million_cells == cells {
            self.tunnel.million_cells = before.million_cells;
        }
        let v = &mut self.view;
        (v.smoke, v.rake, v.body.color) = (before.smoke, before.rake, before.body);
        self.blade_turns.clear();
        self.teleport = true;
        self.picture = None;
        self.invalidate();
        // The other tunnel may still be on its way.
        self.is_building() || self.sim.as_ref().map(|s| *s.domain()) != before.domain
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
    pub(super) fn taking_second(&self) -> Option<f32> {
        let Deck::Taking(t) = &self.deck else { return None };
        let run = t.run.as_ref()?;
        Some((self.sim.as_ref()?.steps_done().saturating_sub(run.first) as f64 / run.per_second) as f32)
    }

    /// The layers on screen: a recording holds the smoke lines and the pressure on the walls and nothing else.
    pub(super) fn recorded_view(&self) -> Option<ViewSettings> {
        let about = match &self.deck {
            Deck::Live => return None,
            Deck::Taking(t) => t.run.as_ref().map(|r| &r.tape.about),
            Deck::Playing(p) => Some(&p.tape.about),
        };
        let mut v = self.view.clone();
        for on in [&mut v.vortices.on, &mut v.dye.on, &mut v.streamlines.on, &mut v.slices.x.on, &mut v.slices.y.on, &mut v.slices.z.on, &mut v.drops.on, &mut v.air_grid.on] {
            *on = false;
        }
        (v.arrows.show, v.studio.rake, v.body.friction_lines) = (false, false, false);
        if v.body.color != BodyColor::Neutral {
            v.body.color = BodyColor::Cp;
        }
        if let Some(a) = about {
            v.rake = a.rake.clone();
            (v.smoke.particles, v.smoke.inlet) = (a.smoke.particles, a.smoke.inlet);
        }
        if matches!(self.deck, Deck::Taking(_)) {
            // They have to be there, whatever is switched off meanwhile.
            v.smoke.on = true;
            v.smoke.strength = v.smoke.strength.max(0.05);
        }
        Some(v)
    }

    /// The recording is over because something else changed. Returns whether it is.
    fn leave_if_changed(&mut self) -> bool {
        let now = self.state();
        let same = match &self.deck {
            Deck::Live => true,
            Deck::Taking(t) => t.state == now,
            Deck::Playing(p) => p.state.as_ref().is_none_or(|s| *s == now),
        };
        if !same {
            if matches!(self.deck, Deck::Taking(_)) {
                self.error = Some(Message::new("Bir ayar değişti, kayıt bırakıldı.", "A setting was changed, so the recording was given up."));
            }
            self.go_live();
        }
        !same
    }

    /// Steps for this picture, and whether a moment is due after them. None: there is nothing to record any more.
    pub(super) fn taking_steps(&mut self) -> Option<(u32, bool)> {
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
        self.render.reset_smoke();
        self.render.start_tape(&smoke, &rake, room);
        let scene = self.scene.clone();
        let pace = (per_second * f64::from(self.pace.unit)) as f32;
        let Deck::Taking(t) = &mut self.deck else { return };
        let about = About { scene, domain, million_cells: t.million_cells, smoke, rake, pace, lift_leads };
        let total = (t.seconds * RATE).round() as u32 + 1;
        t.run = Some(Run { tape: Tape::new(about), began, first, per_second, taken: 0, total, under_way: VecDeque::new(), walls: vec![], clock: Instant::now() });
    }

    /// After the picture of the moment has been encoded into the same commands.
    pub(super) fn take_shot(&mut self, encoder: &mut wgpu::CommandEncoder, steps_done: u64) {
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
    pub(super) fn note_loads(&mut self, step: u64, cl: f32, cd: f32) {
        if let Deck::Taking(t) = &mut self.deck
            && let Some(run) = &mut t.run
            && step >= run.first
            && step <= run.step_of(run.total - 1)
        {
            run.tape.loads.push([((step - run.first) as f64 / run.per_second) as f32, cl, cd]);
        }
    }

    /// The flow began anew under a recording, so this one does too.
    pub(super) fn restart_tape(&mut self) {
        if let Deck::Taking(t) = &mut self.deck {
            t.run = None;
        }
    }

    fn collect_shots(&mut self) {
        let mut full = false;
        while let Some(shot) = self.render.next_shot() {
            let Deck::Taking(t) = &mut self.deck else { return };
            let Some(run) = &mut t.run else { return };
            match (shot, run.under_way.pop_front()) {
                (Ok(shot), Some(pose)) if !full => run.tape.push(pose, shot),
                _ => full = true,
            }
        }
        let Deck::Taking(t) = &mut self.deck else { return };
        let Some(run) = &mut t.run else { return };
        if full {
            run.total = run.tape.shots.len() as u32;
            self.error = Some(Message::new("Bilgisayarın belleği doldu, kayıt burada bitti.", "The memory of the computer is full; the recording ends here."));
        }
        if run.tape.shots.len() as u32 >= run.total {
            self.end_recording();
        }
    }

    fn end_recording(&mut self) {
        let Deck::Taking(t) = std::mem::take(&mut self.deck) else { return };
        let Taking { before, state, million_cells, run, seconds } = *t;
        let Some(run) = run.filter(|r| r.tape.shots.len() > 1) else {
            // Nothing to show.
            self.deck = Deck::Taking(Box::new(Taking { before, state, million_cells, run: None, seconds }));
            return self.go_live();
        };
        let mut tape = run.tape;
        tape.smooth_loads();
        self.start_playing(Arc::new(tape), before);
        if let Deck::Playing(p) = &mut self.deck {
            p.state = Some(state);
        }
    }

    /// One picture of the recording.
    pub(super) fn play(&mut self, frame_ms: f32, selected: Option<usize>) {
        if self.leave_if_changed() || self.is_building() {
            return;
        }
        // Whatever the solver still reports is of no interest.
        if let Some(sim) = &mut self.sim {
            sim.poll();
        }
        self.take_gpu_events();
        let now = self.state();
        let domain = self.sim.as_ref().map(|s| *s.domain());
        let Deck::Playing(p) = &mut self.deck else { return };
        if domain != Some(p.tape.about.domain) {
            self.error = Some(Message::new("Kayıt bu sahneye uymuyor.", "The recording does not fit this scene."));
            return self.go_live();
        }
        if p.state.is_none() {
            // From a file: the layers that suit its scene have been chosen just now.
            let (v, a) = (&mut self.view, &p.tape.about);
            p.before.body = std::mem::replace(&mut v.body.color, BodyColor::Cp);
            p.before.smoke = std::mem::replace(&mut v.smoke, a.smoke.clone());
            p.before.rake = std::mem::replace(&mut v.rake, a.rake.clone());
            p.state = Some(now);
        }
        let length = p.tape.seconds();
        if p.running {
            p.at += 1e-3 * frame_ms.clamp(0.0, 100.0) * p.speed;
            if p.at > length {
                p.at = (p.at - length).min(length);
            }
        }
        p.at = p.at.clamp(0.0, length);
        let tape = p.tape.clone();
        let b = tape.between(p.at);
        let (one, two) = (&tape.poses[b.first], &tape.poses[b.first + 1]);
        let length = self.scene.loop_len;
        self.playhead = match two.playhead - one.playhead {
            by if length > 0.0 && by != 0.0 => (one.playhead + b.mix * by.rem_euclid(length)).rem_euclid(length),
            _ => one.playhead,
        };
        self.blade_turns = one.turns.iter().zip(&two.turns).map(|(a, c)| [a + b.mix * (c - a).rem_euclid(TAU), 0.0]).collect();
        self.place_model();
        self.place_lattice();
        self.render.play(Some(Play {
            first: tape.shots[b.first].clone(),
            second: tape.shots[b.first + 1].clone(),
            mix: b.mix,
            span: b.span * tape.about.pace,
        }));
        let walls: Vec<Mat4> = (0..self.world.len()).filter(|i| self.is_wall(*i)).map(|i| self.world[i]).collect();
        let Deck::Playing(p) = &mut self.deck else { return };
        let moved = p.walls.as_ref() != Some(&walls);
        p.walls = Some(walls);
        let picture = self.describe_picture(selected);
        if moved || self.picture != picture {
            self.picture = picture;
            // The cells at the walls follow a moving body; one at rest needs no solver at all.
            self.submit(0, selected, moved);
        }
    }
}

impl Run {
    fn step_of(&self, moment: u32) -> u64 {
        self.first + (f64::from(moment) * self.per_second / f64::from(RATE)).round() as u64
    }
}
