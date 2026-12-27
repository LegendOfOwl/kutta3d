//! What is going on with recordings of fast flow: nothing, one being prepared, made or played. The window shows it and passes on what the user wants.

use super::{
    cost::{Asked, Cost, speed_beside_tunnel},
    run::{Phase, Run},
    setup::{Case, Level, Plan},
    show::Show,
};
use crate::{flow::tape::Tape, text::Message};
use k3d_render::{Camera, Renderer, ViewSettings};
use std::sync::{Arc, Mutex, PoisonError, mpsc};

/// Of a recording, unless somebody asks for another length.
pub const SECONDS: f32 = 10.0;

pub struct Playing {
    pub show: Show,
    pub at: f32,
    pub running: bool,
    /// Seconds of the recording in one of the clock.
    pub speed: f32,
}

/// What a thread comes back with.
enum Ready {
    Run(Box<Run>),
    Show(Box<Show>),
}

#[derive(Default)]
pub enum State {
    #[default]
    Empty,
    /// A thread works out cells or walls; `true`: for a recording to be made.
    Preparing(Waiting, bool),
    Taking(Box<Run>),
    Playing(Box<Playing>),
}

/// `wanted` ends with it, which the thread sees.
pub struct Waiting {
    answer: mpsc::Receiver<Result<Ready, Message>>,
    _wanted: Arc<()>,
}

/// The graphics card, and a renderer whose shaders are compiled already.
pub struct Card<'a> {
    pub device: &'a wgpu::Device,
    pub queue: &'a wgpu::Queue,
    pub render: &'a Renderer,
}

#[derive(Default)]
pub struct Desk {
    pub state: State,
    /// To come back to when the present recording is given up.
    before: Option<Arc<Tape>>,
    asked: Asked,
    /// Whoever prepares something holds it, so that never two of them fill the card.
    turn: Arc<Mutex<()>>,
    /// Cells a second, measured by the last run.
    speed: Option<f64>,
    /// Another renderer draws since this changed.
    pub stage: u32,
    pub error: Option<Message>,
}

impl Desk {
    /// Of `Level::ALL`, once they are known, and whether they are of this very case: those of one before stay until then.
    pub fn costs(&mut self, case: &Case) -> (Option<[Result<Cost, Message>; 3]>, bool) {
        (self.asked.follow(case).cloned(), self.asked.knows(case))
    }

    /// Cells that the solver does in a second here, from an earlier run or from the tunnel with its cells and milliseconds per step.
    pub fn speed(&self, tunnel: Option<(u64, f32)>) -> Option<f64> {
        self.speed.or_else(|| tunnel.map(|(cells, ms)| speed_beside_tunnel(cells, ms)))
    }

    pub fn is_empty(&self) -> bool {
        matches!(self.state, State::Empty)
    }

    /// Something goes on that ends by itself.
    pub fn is_busy(&self) -> bool {
        matches!(self.state, State::Preparing(..) | State::Taking(_)) || self.asked.is_busy()
    }

    pub fn is_making(&self) -> bool {
        matches!(self.state, State::Preparing(_, true) | State::Taking(_))
    }

    pub fn tape(&self) -> Option<&Arc<Tape>> {
        if let State::Playing(p) = &self.state { Some(&p.show.tape) } else { None }
    }

    /// Make a recording. The one that plays comes back if this one is given up.
    pub fn make(&mut self, card: Card, case: Case, level: Level, seconds: f32) {
        self.before = self.tape().cloned();
        let (device, queue, render) = (card.device.clone(), card.queue.clone(), card.render.twin());
        self.prepare(true, move || Ok(Ready::Run(Box::new(Run::new(&device, &queue, render, Plan::new(case, level, seconds)?)?))));
    }

    /// Play a recording.
    pub fn open(&mut self, card: Card, tape: Arc<Tape>) {
        self.before = None;
        self.play(card, tape);
    }

    fn play(&mut self, card: Card, tape: Arc<Tape>) {
        let (device, queue, render) = (card.device.clone(), card.queue.clone(), card.render.twin());
        let other = || Message::new("Bu kayıt başka bir akışın.", "This recording is of another flow.");
        self.prepare(false, move || Show::new(&device, &queue, render, tape).map(|s| Ready::Show(Box::new(s))).ok_or_else(other));
    }

    fn prepare(&mut self, making: bool, work: impl FnOnce() -> Result<Ready, Message> + Send + 'static) {
        let (tell, answer) = mpsc::channel();
        // What was there leaves the card before the new one needs its place.
        let wanted = Arc::new(());
        let (still, turn) = (Arc::downgrade(&wanted), self.turn.clone());
        self.state = State::Preparing(Waiting { answer, _wanted: wanted }, making);
        std::thread::spawn(move || {
            let _turn = turn.lock().unwrap_or_else(PoisonError::into_inner);
            if still.strong_count() > 0 {
                // What nobody waits for any more leaves the card here, before the next one has its turn.
                let _ = tell.send(work());
            }
        });
    }

    /// Stop whatever is being made and bring back what was there.
    pub fn give_up(&mut self, card: Card) {
        self.state = State::Empty;
        if let Some(tape) = self.before.take() {
            self.play(card, tape);
        }
    }

    pub fn close(&mut self) {
        (self.state, self.before) = (State::Empty, None);
    }

    /// Work for one picture. Returns whether the next one is wanted soon.
    pub fn tick(&mut self, card: Card, seconds: f32) -> bool {
        match &mut self.state {
            State::Empty => self.asked.is_busy(),
            State::Preparing(waiting, _) => {
                match waiting.answer.try_recv() {
                    Err(mpsc::TryRecvError::Empty) => return true,
                    Err(mpsc::TryRecvError::Disconnected) => self.fail(card, Message::new("Kayıt hazırlanamadı.", "The recording could not be prepared.")),
                    Ok(Err(e)) => self.fail(card, e),
                    Ok(Ok(Ready::Run(run))) => self.show_on_new_stage(State::Taking(run)),
                    Ok(Ok(Ready::Show(show))) => self.show_on_new_stage(State::Playing(Box::new(Playing { show: *show, at: 0.0, running: true, speed: 1.0 }))),
                }
                true
            }
            State::Taking(run) => {
                match run.portion() {
                    Ok(Phase::Done) => self.finish(),
                    Ok(_) => {}
                    Err(e) => self.fail(card, e),
                }
                true
            }
            State::Playing(p) => {
                let length = p.show.tape.seconds();
                if p.running {
                    p.at += seconds.clamp(0.0, 0.1) * p.speed;
                    if p.at > length {
                        p.at = (p.at - length).min(length);
                    }
                }
                p.at = p.at.clamp(0.0, length);
                p.show.draw(p.at) || p.running
            }
        }
    }

    fn show_on_new_stage(&mut self, state: State) {
        self.state = state;
        self.stage += 1;
    }

    fn fail(&mut self, card: Card, why: Message) {
        self.error = Some(why);
        self.give_up(card);
    }

    fn finish(&mut self) {
        let State::Taking(run) = std::mem::take(&mut self.state) else { return };
        self.speed = run.speed();
        self.before = None;
        let (camera, view) = (run.camera, run.view.clone());
        let (tape, stage) = run.finish();
        let mut show = Show::on(stage, Arc::new(tape));
        // As one was looking at it.
        (show.camera, show.view) = (camera, ViewSettings { smoke: k3d_render::Smoke { on: view.smoke.on, ..show.view.smoke.clone() }, ..view });
        self.state = State::Playing(Box::new(Playing { show, at: 0.0, running: true, speed: 1.0 }));
    }

    /// Everything in view, from where one looks now.
    pub fn whole_view(&self) -> Option<Camera> {
        match &self.state {
            State::Taking(run) => Some(run.whole_view()),
            State::Playing(p) => Some(p.show.look_from(p.show.camera.yaw, p.show.camera.pitch)),
            _ => None,
        }
    }

    /// Where the picture is drawn, how one looks at it and what is shown, if there is any.
    pub fn picture(&mut self) -> Option<(&mut Renderer, &mut Camera, &mut ViewSettings)> {
        match &mut self.state {
            State::Taking(run) => Some(run.picture()),
            State::Playing(p) => Some(p.show.parts()),
            _ => None,
        }
    }
}
