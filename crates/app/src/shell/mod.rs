//! The window and what every subject needs: the state of the program and its frame (`app`), what one can ask of it
//! (`actions`, `import`, `compare`), input (`input`, `script`, `remote`), the picture with its handles
//! (`viewport`, `gizmo`), the timeline, and the widgets, colours and plots of all panels (`theme`, `plots`).
//!
//! The panels around the picture are in `panels`. Nothing is calculated here that would make sense without a
//! window; that belongs to `crates/core`.

pub mod actions;
pub mod app;
pub mod compare;
pub mod gizmo;
pub mod import;
mod input;
pub mod plots;
pub mod remote;
pub mod script;
pub mod theme;
pub mod timeline;
pub mod viewport;
