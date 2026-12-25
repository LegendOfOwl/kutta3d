//! Colours that go into the 3D picture or a film and stand in the window as well.

pub type Rgb = [u8; 3];

/// Lines between things, also between the two pictures of a comparison.
pub const RULE: Rgb = [48, 60, 71];
/// The fast analysis on the wing; the first three as in its plots.
pub const LATTICE_LIFT: Rgb = [92, 188, 236];
pub const LATTICE_INDUCED: Rgb = [226, 160, 84];
pub const LATTICE_PROFILE: Rgb = [136, 204, 136];
pub const LATTICE_DOWNWASH: Rgb = [206, 216, 228];
pub const LATTICE_TRANSITION: Rgb = [198, 156, 240];
/// Blade sections beyond their stall.
pub const STALLED: Rgb = [232, 96, 84];
