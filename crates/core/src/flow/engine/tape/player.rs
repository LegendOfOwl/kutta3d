//! The player shows the moments of a recording and what lies between them.

use super::{Before, Deck, State};
use crate::{
    analysis::rotor::Pace,
    flow::{builder::Change, engine::Engine, tape::Tape},
    text::Message,
};
use glam::Mat4;
use k3d_render::{BodyColor, Play};
use std::{f32::consts::TAU, sync::Arc};

/// A recording on screen.
pub struct Playing {
    pub tape: Arc<Tape>,
    pub at: f32,
    pub running: bool,
    /// Seconds of the recording in one of the clock.
    pub speed: f32,
    pub(super) before: Before,
    /// Known once the scene is there.
    pub(super) state: Option<State>,
    /// Where the walls stand in the cells.
    walls: Option<Vec<Mat4>>,
}

impl Engine {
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

    pub(super) fn start_playing(&mut self, tape: Arc<Tape>, before: Before) {
        self.render.end_tape();
        self.picture = None;
        self.deck = Deck::Playing(Box::new(Playing { tape, at: 0.0, running: true, speed: 1.0, before, state: None, walls: None }));
    }

    /// One picture of the recording.
    pub(in crate::flow::engine) fn play(&mut self, frame_ms: f32, selected: Option<usize>) {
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
            p.before.vortices = std::mem::replace(&mut v.vortices, a.vortices.clone().unwrap_or_default());
            // Not that of a recording before this one. The live flow chooses its own again.
            (self.pace, self.wind) = a.air.map_or((Pace::new(self.speed, 1.0), self.real[1]), |air| (air.pace, air.wind));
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
