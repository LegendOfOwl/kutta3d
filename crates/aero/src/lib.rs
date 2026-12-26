//! Fast classical aerodynamics next to the flow simulation: section polars from a panel
//! method coupled with integral boundary layers, and wings by lifting-line and vortex-lattice
//! methods on top of them, rotors by blade elements, streamlined bodies by their skin, finned rockets by the method of Barrowman. CPU only, double precision, no dependency on the rest.
//!
//! Written from the published theory; nothing is taken from XFOIL's or XFLR5's sources.

pub mod body;
pub mod foil;
pub mod performance;
pub mod rocket;
pub mod rotor;
pub mod supersonic;
pub mod wing;
