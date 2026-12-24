//! Fast classical aerodynamics next to the flow simulation: section polars from a panel
//! method coupled with integral boundary layers, and wings by lifting-line and vortex-lattice
//! methods on top of them. CPU only, double precision, no dependency on the rest.
//!
//! Written from the published theory; nothing is taken from XFOIL's or XFLR5's sources.

pub mod foil;
pub mod rotor;
pub mod wing;
