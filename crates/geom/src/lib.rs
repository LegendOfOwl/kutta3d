//! Geometry and scene model. No GPU or window dependency; tested headlessly.
pub mod afoil;
pub mod exchange;
mod formats;
pub mod mesh;
pub mod presets;
pub mod profile;
pub mod rocket;
pub mod rotor;
pub mod scene;
pub mod sdf;
pub mod step;
pub mod svg;
pub mod types;
pub mod wing;

fn finite_or(value: f32, fallback: f32) -> f32 {
    if value.is_finite() { value } else { fallback }
}
