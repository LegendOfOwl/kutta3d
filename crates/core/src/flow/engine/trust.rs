//! What the grid resolves, and how far the numbers of the flow can be trusted.

use super::Engine;
use crate::{flow::builder::Tunnel, text::Lang};
use k3d_render::BodyColor;
use k3d_sim::Solver;

/// Below this many cells per chord even lift is only indicative (from the solver's validation).
const RELIABLE_CELLS_PER_CHORD: f32 = 32.0;
/// The same along other bodies: the sphere was checked with 24 and 32.
const RELIABLE_CELLS_PER_LENGTH: f32 = 24.0;
/// Cells across the body of a rocket from which the simulated force and its centre are a fair guide.
pub const RELIABLE_CELLS_PER_DIAMETER: f32 = 8.0;
/// Beyond this angle a wing nears stall, which the solver shows only as a rough picture.
const ATTACHED_ALPHA: f32 = 10.0;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum LiftTrust {
    /// Changes with angle are good, absolute values within about 10 %.
    Trend,
    /// Near stall, moving, or not a wing: never checked against known values.
    Qualitative,
    /// Too few cells per chord.
    Coarse,
}

impl Engine {
    pub fn cells_per_chord(&self) -> f32 {
        self.sim.as_ref().map_or(0.0, |s| self.chord() / s.domain().dx)
    }

    /// The number that says how fine the grid is for this model: along the chord or the length, for a rocket
    /// across its body.
    pub fn cells_across(&self) -> f32 {
        let slender = self.reference.filter(|_| self.scene.is_led_by_rocket()).map_or(1.0, |r| r.span / r.chord);
        self.cells_per_chord() * slender
    }

    /// What `cells_across` counts along.
    pub fn cells_name(&self, l: Lang) -> &'static str {
        let (tr, en, _) = self.cells_wanted();
        l.t(tr, en)
    }

    /// Value of `cells_across` from which the numbers mean something.
    pub fn cells_needed(&self) -> f32 {
        self.cells_wanted().2
    }

    /// Their name in both languages and how many it takes.
    fn cells_wanted(&self) -> (&'static str, &'static str, f32) {
        if self.scene.is_led_by_rocket() {
            ("hücre/çap", "cells/diameter", RELIABLE_CELLS_PER_DIAMETER)
        } else if self.reference.is_some_and(|r| r.is_wing) {
            ("hücre/veter", "cells/chord", RELIABLE_CELLS_PER_CHORD)
        } else {
            ("hücre/boy", "cells/length", RELIABLE_CELLS_PER_LENGTH)
        }
    }

    /// How far the lift readout can be trusted, from the cases the solver was checked with:
    /// attached wings with enough cells per chord.
    pub fn lift_trust(&self) -> LiftTrust {
        if self.cells_across() < self.cells_needed() {
            return LiftTrust::Coarse;
        }
        let is_wing = self.reference.is_some_and(|r| r.is_wing);
        if is_wing && self.alpha.abs() <= ATTACHED_ALPHA && !self.metrics.is_moving() {
            LiftTrust::Trend
        } else {
            LiftTrust::Qualitative
        }
    }

    /// The grid is too coarse for the lift, but that of a recording would do.
    pub fn recording_would_resolve(&self) -> bool {
        let finest = self.tape_grids().last().copied().unwrap_or_default();
        self.lift_trust() == LiftTrust::Coarse && would_resolve(self.cells_across(), self.cells_needed(), self.tunnel.million_cells, finest)
    }

    /// Reynolds number of the flow in the tunnel, after the solver's viscosity limit: the one
    /// asked for, or the highest that the grid resolves.
    pub fn effective_re(&self) -> f32 {
        let solved = self.sim.as_ref().map_or(self.re, |s| solved_re(s) * self.chord() / s.domain().ref_len);
        if solved < self.re * 0.98 { solved } else { self.re }
    }

    /// The grid cannot resolve the Reynolds number asked for.
    pub fn re_limited(&self) -> bool {
        self.effective_re() < self.re
    }

    /// The scene asks for a laminar layer, but the graphics memory set aside does not hold it.
    pub fn laminar_too_large(&self) -> bool {
        self.sim.as_ref().is_some_and(|s| self.scene.is_laminar(self.effective_re()) && !laminar_fits(s, &self.tunnel))
    }

    /// The same for the friction on the surface.
    pub fn shear_too_large(&self) -> bool {
        self.view.body.needs_shear() && self.sim.as_ref().is_some_and(|s| !shear_fits(s, &self.tunnel, self.laminar))
    }

    /// And for what the surface catches.
    pub fn catch_too_large(&self) -> bool {
        self.view.drops.on && self.view.body.color == BodyColor::Catch && !self.render.allow_catch
    }
}

/// Cells across the body grow with the third root of their number.
fn would_resolve(across: f32, needed: f32, million_now: u32, million_then: u32) -> bool {
    across > 0.0 && million_then > million_now && across * (million_then as f32 / million_now.max(1) as f32).cbrt() >= needed
}

/// Reynolds number that is simulated, with the measuring speed.
pub(super) fn solved_re(sim: &Solver) -> f32 {
    sim.effective_re() * sim.params().measure() / sim.params().u
}

pub(super) fn laminar_fits(sim: &Solver, tunnel: &Tunnel) -> bool {
    fits(sim, tunnel, Solver::LAMINAR_BYTES)
}

/// What is painted comes after what the flow needs.
pub(super) fn shear_fits(sim: &Solver, tunnel: &Tunnel, laminar: bool) -> bool {
    fits(sim, tunnel, Solver::SHEAR_BYTES + if laminar { Solver::LAMINAR_BYTES } else { 0 })
}

/// Eight bytes per cell as well, beside the friction that the lines on the surface may ask for.
pub(super) fn catch_fits(sim: &Solver, tunnel: &Tunnel, laminar: bool) -> bool {
    fits(sim, tunnel, 8 + if sim.params().shear { Solver::SHEAR_BYTES } else { 0 } + if laminar { Solver::LAMINAR_BYTES } else { 0 })
}

fn fits(sim: &Solver, tunnel: &Tunnel, extra_per_cell: u64) -> bool {
    let d = sim.domain();
    Solver::memory_bytes(d, tunnel.compact) + d.cells() * extra_per_cell <= tunnel.memory_budget
}

#[cfg(test)]
mod tests {
    use super::would_resolve;

    #[test]
    fn a_recording_is_recommended_only_where_it_helps() {
        assert!(would_resolve(20.0, 32.0, 1, 8) && would_resolve(25.0, 32.0, 3, 30));
        assert!(!would_resolve(20.0, 32.0, 8, 8) && !would_resolve(5.0, 32.0, 1, 30) && !would_resolve(0.0, 32.0, 1, 30));
    }
}
