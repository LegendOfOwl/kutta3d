//! Turbulent flow faster than sound in three directions: worked out first, then played like any recording. The engine of the
//! tunnel has no part in it.
//!
//! * `setup`: from the scene, Mach number and level to the body, its cells and the boxes in which it is recorded.
//! * `cost`: what that will take, beforehand.
//! * `stage`: body and flow in those boxes as the renderer wants them, with or without a solver behind it.
//! * `run`: the solver in short portions until the recording is full.
//! * `result`: what the air pushes on the parts of the body, and what a file says about such a recording.
//! * `show`: such a recording without its solver.
//! * `desk`: which of all that goes on, for a window.

#[cfg(test)]
mod checks;
mod cost;
mod desk;
mod result;
mod run;
mod setup;
mod show;
mod stage;

pub use cost::Cost;
pub use desk::{Card, Desk, Playing, SECONDS, State};
pub use result::{Fast, Loads, Share, known_drag};
pub use run::{Phase, Run};
pub use setup::{ANGLES, Case, Level, MACHS, Plan};
pub use show::Show;
