//! The fast analysis of the scene: from its objects to the methods of `k3d-aero`, on threads of their own where
//! they take long, and back to reports. One file per subject (`wing`, `rotor`, `rocket`), each with the words
//! that say what its numbers are worth.
//!
//! `lattice` draws the report of a wing into the picture, `readout` decides when its drag may stand large,
//! `compare` tells two designs apart. The methods themselves are in `crates/aero`; what the flow simulation
//! measures is in `flow`.

pub mod compare;
pub mod lattice;
pub(crate) mod origin;
pub mod readout;
pub mod rocket;
pub mod rotor;
pub mod supersonic;
pub mod wing;
