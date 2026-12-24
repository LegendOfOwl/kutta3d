//! GPU lattice-Boltzmann wind tunnel (D3Q19, recursive-regularized BGK with a
//! Smagorinsky eddy viscosity, interpolated bounce-back walls).
//!
//! Per frame: `set_transforms`, `encode(steps)`, submit, `poll`.

mod codegen;
mod disc;
pub mod gpu;
pub mod lattice;
#[doc(hidden)]
pub mod shapes;
mod solver;

pub use disc::{BANDS, Disc, DiscBand, DiscLoad, DiscTable, MAX_DISCS, WAKE_MAX, induced};
#[doc(hidden)]
pub use solver::{half, read_geo, read_layer, read_shear, read_state};
pub use solver::{Loads, Options, PartLoad, SimParams, Solver, TAU_MIN};
