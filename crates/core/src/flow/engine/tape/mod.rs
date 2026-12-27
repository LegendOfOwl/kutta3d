//! Recording the flow and playing it: both stand between the solver and the picture. `recorder` lets the flow settle and takes
//! moments, `player` shows them with the solver at rest, `estimate` tells beforehand what a recording takes. Here is what
//! both share: which of them is at work, the layers on screen, and the way back to the live flow.

mod estimate;
mod player;
mod recorder;

pub use estimate::Cost;
pub(super) use estimate::Watch;
pub use player::Playing;
pub use recorder::{Progress, Taking};
pub(crate) use recorder::recorded_lines;

use super::{Conditions, Engine};
use crate::{flow::builder::Change, text::Message};
use k3d_geom::{scene::Scene, types::Domain};
use k3d_render::{BodyColor, Rake, Smoke, ViewSettings, VortexMode, Vortices};
use std::sync::Arc;

/// Where the picture comes from.
#[derive(Default)]
pub enum Deck {
    #[default]
    Live,
    Taking(Box<Taking>),
    Playing(Box<Playing>),
}

/// What the live flow was like, to return to.
struct Before {
    million_cells: u32,
    domain: Option<Domain>,
    smoke: Smoke,
    rake: Rake,
    vortices: Vortices,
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

impl Engine {
    pub fn is_live(&self) -> bool {
        matches!(self.deck, Deck::Live)
    }

    /// Whether the recording that is made or played holds the volume smoke.
    pub fn recorded_cloud(&self) -> bool {
        match &self.deck {
            Deck::Live => false,
            Deck::Taking(t) => t.vortices.is_some(),
            Deck::Playing(p) => p.tape.has_cloud(),
        }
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
        Before { million_cells: self.tunnel.million_cells, domain: self.sim.as_ref().map(|s| *s.domain()), smoke: v.smoke.clone(), rake: v.rake.clone(), vortices: v.vortices.clone(), body: v.body.color }
    }

    /// Back to the flow, without the recording.
    pub fn go_live(&mut self) {
        if self.drop_deck() {
            self.request_again(Change::Tunnel);
        }
    }

    /// Returns whether the live flow needs another tunnel.
    pub(in crate::flow::engine) fn drop_deck(&mut self) -> bool {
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
        (v.smoke, v.rake, v.vortices, v.body.color) = (before.smoke, before.rake, before.vortices, before.body);
        self.blade_turns.clear();
        self.teleport = true;
        self.picture = None;
        self.invalidate();
        // The other tunnel may still be on its way.
        self.is_building() || self.sim.as_ref().map(|s| *s.domain()) != before.domain
    }

    /// The layers on screen: a recording holds the smoke and the pressure on the walls and nothing else.
    pub(in crate::flow::engine) fn recorded_view(&self) -> Option<ViewSettings> {
        let about = match &self.deck {
            Deck::Live => return None,
            Deck::Taking(t) => t.run.as_ref().map(|r| &r.tape.about),
            Deck::Playing(p) => Some(&p.tape.about),
        };
        let has_cloud = self.recorded_cloud();
        let mut v = self.view.clone();
        v.vortices.on &= has_cloud;
        v.vortices.mode = VortexMode::Smoke;
        for on in [&mut v.dye.on, &mut v.streamlines.on, &mut v.slices.x.on, &mut v.slices.y.on, &mut v.slices.z.on, &mut v.drops.on, &mut v.air_grid.on] {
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
            v.vortices.on = has_cloud;
            v.vortices.opacity = v.vortices.opacity.max(0.05);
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
}
