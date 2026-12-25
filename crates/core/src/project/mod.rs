//! What the user works on and what is kept of it: the conditions that belong to a scene (`setup`), undo
//! (`history`), changes of sections, objects and animation keys (`section`, `reshape`, `objects`, `keys`), files in
//! and out (`files`, `import`, `export`), the camera path and films along it, and the settings of the program.
//!
//! The objects of a scene and the file formats are in `crates/geom`. Which panel shows or changes something, and
//! every question to the user, belongs to `crates/app`.

pub mod camera_path;
pub mod export;
pub mod files;
pub mod film;
pub mod history;
pub mod import;
pub mod keys;
pub mod objects;
pub mod reshape;
pub mod section;
pub mod settings;
pub mod setup;
