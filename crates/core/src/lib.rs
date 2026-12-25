//! Kutta 3D without its window: everything that calculates, reads or writes. The program in `crates/app` only
//! shows it and passes on what the user does; nothing here knows egui.
//!
//! - [`analysis`]: the fast analysis, on the processor: wings, rotors, rockets.
//! - [`flow`]: the simulated flow, on the graphics card: solver and renderer behind one engine.
//! - [`project`]: what the user works on: scene, files, undo, films, settings.
//! - [`text`]: Turkish and English, and numbers as each writes them. [`colours`]: those in picture and window.
//!
//! `project` may use `flow`, `flow` may use `analysis`; never the other way round, except in tests.

pub mod analysis;
pub mod colours;
pub mod flow;
pub mod project;
pub mod text;
