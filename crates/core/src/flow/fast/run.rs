//! The solver in short portions, so that whoever waits for it stays awake: the flow settles, then moments are taken until the recording is full.

use super::{
    cost::{LONGEST_STEP, too_slow},
    result::{Fast, Gather},
    setup::Plan,
    stage::Stage,
};
use crate::{
    flow::{
        engine::recorded_lines,
        tape::{About, Pose, RATE, Tape},
    },
    text::Message,
};
use k3d_gas::les::{Helped, Les, Sampler, Scheme, Shocks, Wind, calm};
use k3d_render::{BodyColor, Camera, Renderer, Smoke, ViewSettings, VortexMode};
use std::{collections::VecDeque, time::Instant};

/// Diameters that the wind moves in a second of the recording.
pub(super) const PACE: f64 = 2.0;
/// Submissions of the solver aim at so many seconds. Single ones take half as long again, and none should take much more than
/// a tenth: the window has to answer.
const LONGEST: f64 = 0.07;
/// The wind moves by so many cells of the box at most between two looks at the flow, or the lines of smoke would jump.
const LOOK: f64 = 1.0;
/// Of these looks every so many bring smoke and shocks to the screen too, which takes longer.
const SHOWN: u32 = 4;
/// Points on the smoke lines, the lines, and their radius over the diameter.
const PARTICLES: u32 = 100_000;
const LINES: u32 = 80;
const THIN: f64 = 0.012;
/// The most bytes for the smoke and for the shocks at full resolution.
pub(super) const MOST: u64 = 500_000_000;
/// Means of the forces are taken over blocks of so many moments, and every so many steps.
const BLOCK: u32 = 30;
const EVERY: u32 = 4;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Phase {
    /// The share that is done.
    Settling(f32),
    Taking(f32),
    Done,
}

pub struct Run {
    plan: Plan,
    les: Les,
    sampler: Sampler,
    shocks: Shocks,
    stage: Stage,
    pub view: ViewSettings,
    pub camera: Camera,
    tape: Tape,
    under_way: VecDeque<Pose>,
    taken: u32,
    total: u32,
    /// Cells of the box that the wind moved since the last look, and looks since the last one with smoke and shocks.
    since: f64,
    looks: u32,
    gather: Gather,
    /// Seconds of work, without the time in which nobody looked and it rested.
    spent: f64,
    last: Instant,
    /// Seconds in the solver, the longest wait for a submission, and what it had to help.
    solving: f64,
    longest: f64,
    /// Submissions in a row that took far too long.
    slow: u32,
    helped: Helped,
}

/// Layers that suit such a flow. Slender bodies change the pressure less than the usual colours tell.
pub(super) fn suitable_view() -> ViewSettings {
    let mut view = ViewSettings::default();
    (view.dye.on, view.studio.tunnel, view.studio.rake, view.arrows.show) = (false, false, false, false);
    (view.body.color, view.body.pressure) = (BodyColor::Cp, 0.5);
    (view.vortices.on, view.vortices.mode, view.vortices.opacity) = (true, VortexMode::Smoke, 0.4);
    view.shocks.on = true;
    view
}

fn silent(why: String) -> Message {
    Message::with_detail("Ekran kartı cevap vermedi, kayıt bırakıldı", "The graphics card did not answer, so the recording was given up", why)
}

impl Run {
    /// Takes seconds, but no thread in particular. `render`: a new one, perhaps the twin of another.
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, render: Renderer, plan: Plan) -> Result<Run, Message> {
        let mach = plan.case.mach;
        let scheme = Scheme { means: false, ..Scheme::default() };
        let too_large = |e| Message::with_detail("Ekran kartı bu kadar hücreyi tutamıyor", "The graphics card cannot hold so many cells", e);
        let mut les = Les::new(device, queue, plan.cells.space.clone(), scheme, Wind::along_x(mach), &plan.placed.body, &|_| calm([mach, 0.0, 0.0])).map_err(too_large)?;
        let (domain, wide, across) = (plan.cells.domain, plan.cells.wide, plan.placed.across);
        let mut stage = Stage::new((device, queue, render), domain, &plan.case.scene, plan.parts.clone(), plan.placed.world.clone());
        let sampler = Sampler::new(&les, &plan.even(&domain), mach, f64::from(domain.ref_len) / across, &stage.geo);
        let shocks = Shocks::new(&les, &plan.even(&wide), mach);
        stage.bind(&sampler.field, &sampler.rotation);
        stage.render.bind_shocks(wide, Some(&shocks.strength));
        let mut view = suitable_view();
        let (lo, hi) = stage.bounds();
        view.fit(&domain, lo, hi);
        (view.smoke, view.rake) = recorded_lines(&view, false, domain.ref_len);
        (view.smoke.particles, view.rake.count, view.rake.rows) = (PARTICLES, LINES, 8);
        view.smoke.radius = (THIN * across / f64::from(domain.ref_len)) as f32;
        // The lines would hide what is worth seeing; they are there for who wants them.
        view.smoke.on = false;
        let total = (plan.seconds * RATE).round().max(1.0) as u32 + 1;
        let about = About {
            scene: plan.case.scene.clone(),
            domain,
            million_cells: (plan.cells()[0] / 1_000_000) as u32,
            smoke: view.smoke.clone(),
            rake: view.rake.clone(),
            vortices: Some(view.vortices.clone()),
            pace: (PACE * across / f64::from(domain.dx)) as f32,
            air: None,
            shocks: Some(wide),
            fast: Some(Fast { mach, alpha: plan.case.alpha, tilt: plan.case.tilt(), level: plan.level, fineness: plan.fineness(), fin_cells: plan.fin_cells(), loads: None }),
            lift_leads: false,
        };
        let camera = stage.look_from(-0.75, 0.30);
        // Nobody knows yet how fast the card is.
        les.batch = Some(1);
        Ok(Run {
            tape: Tape::new(about),
            les,
            sampler,
            shocks,
            stage,
            view,
            camera,
            under_way: VecDeque::new(),
            taken: 0,
            total,
            since: 0.0,
            looks: 0,
            gather: Gather::default(),
            spent: 0.0,
            last: Instant::now(),
            solving: 0.0,
            longest: 0.0,
            slow: 0,
            helped: Helped::default(),
            plan,
        })
    }

    /// Diameters that the wind has gone.
    fn gone(&self) -> f64 {
        self.les.time * self.plan.case.mach
    }

    /// When a moment is due, in the same.
    fn due(&self, moment: u32) -> f64 {
        self.plan.placed.settling() + PACE * f64::from(moment) / f64::from(RATE)
    }

    pub fn phase(&self) -> Phase {
        if self.tape.shots.len() as u32 >= self.total {
            return Phase::Done;
        }
        let settling = self.plan.placed.settling();
        let (gone, all) = (self.gone(), self.due(self.total - 1) - settling);
        if gone < settling { Phase::Settling((gone / settling) as f32) } else { Phase::Taking((((gone - settling) / all) as f32).min(1.0)) }
    }

    /// Seconds until the end, once that can be told.
    pub fn left(&self) -> Option<f32> {
        let (gone, end) = (self.gone(), self.due(self.total - 1));
        (self.spent > 3.0 && gone > 0.0).then(|| ((end - gone).max(0.0) * self.spent / gone) as f32)
    }

    /// Seconds of the recording so far.
    pub fn recorded(&self) -> f32 {
        self.tape.poses.last().map_or(0.0, |p| p.at)
    }

    /// Asked for.
    pub fn seconds(&self) -> f32 {
        (self.total - 1) as f32 / RATE
    }

    /// Cells that the solver does in a second on this card, once it has worked for a while.
    pub fn speed(&self) -> Option<f64> {
        (self.solving > 2.0).then(|| self.les.steps as f64 * self.les.space.cells() as f64 / self.solving)
    }

    /// Steps of the solver, seconds of the longest submission, and how often it had to help, for whoever checks it.
    pub fn work(&self) -> (u64, f64, Helped) {
        (self.les.steps, self.longest, self.helped)
    }

    /// Bytes on the card of the solver alone.
    pub fn memory(&self) -> u64 {
        self.les.memory()
    }

    pub(super) fn picture(&mut self) -> (&mut Renderer, &mut Camera, &mut ViewSettings) {
        (&mut self.stage.render, &mut self.camera, &mut self.view)
    }

    pub(super) fn whole_view(&self) -> Camera {
        self.stage.look_from(self.camera.yaw, self.camera.pitch)
    }

    /// Make do with what there is. Needs two moments.
    pub fn finish_early(&mut self) {
        if self.taken > 1 {
            self.total = self.taken;
        }
    }

    /// Work for a moment of about a tenth of a second.
    pub fn portion(&mut self) -> Result<Phase, Message> {
        self.spent += self.last.elapsed().as_secs_f64().min(0.5);
        self.last = Instant::now();
        self.collect()?;
        let waits = self.taken >= self.total || !self.stage.render.takes_shots() && self.taken > 0;
        if waits {
            let _ = self.stage.device.poll(wgpu::PollType::wait_indefinitely());
            self.collect()?;
            return Ok(self.phase());
        }
        // Or the time of the last picture would count as that of the solver.
        let clock = Instant::now();
        let _ = self.stage.device.poll(wgpu::PollType::wait_indefinitely());
        self.longest = self.longest.max(clock.elapsed().as_secs_f64());
        let before = self.gone();
        let taking = self.taken > 0;
        // The end is far away: shorter steps to meet a time would only cost time.
        let broken = |e| Message::with_detail("Akış bozuldu, kayıt bırakıldı", "The flow broke, so the recording was given up", e);
        let batch = self.les.try_advance(f64::MAX, if taking { EVERY } else { 0 }, &[]).map_err(broken)?;
        self.solving += batch.seconds;
        self.longest = self.longest.max(batch.seconds);
        // The first one waits for the shaders, and now and then the system holds one up.
        self.slow = if batch.seconds > 1.5 * LONGEST_STEP * f64::from(batch.steps) { self.slow + 1 } else { 0 };
        if self.slow > 3 {
            return Err(too_slow());
        }
        (self.helped.faces, self.helped.cells) = (self.helped.faces + batch.helped.faces, self.helped.cells + batch.helped.cells);
        let moved = (self.gone() - before) * self.plan.placed.across / f64::from(self.stage.domain.dx);
        self.since += moved;
        let steps = f64::from(batch.steps);
        self.les.batch = Some((LONGEST * steps / batch.seconds).min(LOOK * steps / moved).max(1.0) as u32);
        let due = self.gone() >= self.due(self.taken);
        if due || self.since >= LOOK {
            self.look(due)?;
        }
        Ok(self.phase())
    }

    /// Bring the lines and the picture to the present flow, and keep the moment if it is `due`.
    fn look(&mut self, due: bool) -> Result<(), Message> {
        if due && self.taken == 0 {
            // The cells next to the skin on both sides of thin fins.
            let room = (self.stage.area() / self.stage.domain.dx.powi(2) * 5.0) as u32 + 4096;
            let most = MOST / u64::from(self.total);
            let about = &self.tape.about;
            self.stage.render.start_tape(&about.smoke, &about.rake, room, [Some(most); 2]);
        }
        let shown = due || self.looks >= SHOWN;
        self.looks = if shown { 1 } else { self.looks + 1 };
        self.stage.render.smoke_rests = if shown { 0 } else { u32::MAX };
        let mut encoder = self.stage.device.create_command_encoder(&Default::default());
        self.sampler.take(&mut encoder, shown);
        if shown {
            self.shocks.take(&mut encoder);
        }
        let cells = std::mem::take(&mut self.since) as f32;
        self.stage.draw(&mut encoder, &self.complete_view(), self.camera, cells);
        if due {
            self.stage.render.take_shot(&mut encoder, false);
            let at = ((self.gone() - self.plan.placed.settling()) / PACE).max(0.0) as f32;
            self.under_way.push_back(Pose { at, playhead: 0.0, turns: vec![] });
            self.taken += 1;
            if self.taken.is_multiple_of(BLOCK) {
                self.gather.block(&mut self.les, &self.plan).map_err(silent)?;
            }
        }
        self.stage.queue.submit([encoder.finish()]);
        Ok(())
    }

    /// What is recorded has to be there, whatever is switched off meanwhile; the lines then are too faint to be seen.
    fn complete_view(&self) -> ViewSettings {
        let (mut view, about) = (self.view.clone(), &self.tape.about);
        let strength = if view.smoke.on { view.smoke.strength.max(0.05) } else { 1e-4 };
        view.smoke = Smoke { on: true, strength, ..about.smoke.clone() };
        view.rake = about.rake.clone();
        (view.vortices.on, view.vortices.mode) = (true, VortexMode::Smoke);
        if !self.view.vortices.on {
            view.vortices.opacity = 0.01;
        }
        view
    }

    fn collect(&mut self) -> Result<(), Message> {
        while let Some(shot) = self.stage.render.next_shot() {
            let (Ok(shot), Some(pose)) = (shot, self.under_way.pop_front()) else {
                return Err(Message::new("Bir an saklanamadı, kayıt bırakıldı.", "A moment could not be kept, so the recording was given up."));
            };
            self.tape.push(pose, shot);
        }
        Ok(())
    }

    /// The recording, when all is done.
    pub fn into_tape(self) -> Tape {
        self.finish().0
    }

    /// The same, and the stage that it was made on, now without a solver.
    pub(super) fn finish(mut self) -> (Tape, Stage) {
        if let Some(fast) = &mut self.tape.about.fast {
            fast.loads = self.gather.result();
        }
        self.stage.render.end_tape();
        self.stage.render.smoke_rests = 0;
        self.stage.render.bind_shocks(self.plan.cells.wide, None);
        (self.tape, self.stage)
    }
}
