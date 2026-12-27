//! The simulated flow. `engine` holds solver, renderer and scene and advances them frame by frame; `pair` runs two
//! of them side by side; `headless` runs one without a window.
//!
//! Around it: `gpu` finds a graphics card, `builder` turns scenes into tunnels on a thread, `metrics` averages the
//! forces, `tape` holds a recording, `tuning` finds the resolution that suits the card, `span`, `rocket` and `picking` read things off the
//! engine. `fast` is the other solver, for turbulent flow faster than sound: it fills a recording and knows nothing of the engine. The solver of the tunnel itself is in `crates/sim`, the drawing in `crates/render`.

pub mod builder;
pub mod engine;
pub mod fast;
pub mod gpu;
pub mod headless;
pub mod metrics;
pub mod pair;
pub mod picking;
pub mod rocket;
pub mod span;
pub mod tape;
pub mod tuning;
