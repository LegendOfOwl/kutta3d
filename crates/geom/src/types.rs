//! The contract shared by the solver, the renderer and the app.
//!
//! World frame: x downstream, y up, z along the span. One world unit is
//! normally the root chord. The free stream always blows along +x; angle of
//! attack turns the model, never the wind.

use crate::mesh::TriMesh;
use glam::Vec3;
use std::sync::Arc;

pub const MAX_PARTS: usize = 32;

/// The simulated box and its lattice.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Domain {
    /// Cells along x, y, z. Each is a multiple of 4.
    pub n: [u32; 3],
    /// Cell size in world units.
    pub dx: f32,
    /// World position of the centre of cell (0, 0, 0). With `symmetric` its z
    /// is dx/2, so the mirror plane z = 0 is a cell face.
    pub origin: Vec3,
    /// Only z > 0 is simulated; the plane z = 0 mirrors the flow.
    pub symmetric: bool,
    /// The floor (y = low face) is a solid belt moving with the free stream.
    pub ground: bool,
    /// Reference length in world units (chord); defines Reynolds number.
    pub ref_len: f32,
}

impl Domain {
    pub fn cells(&self) -> u64 {
        self.n.iter().map(|v| *v as u64).product()
    }

    /// World position to continuous cell coordinates (cell centres at integers).
    pub fn to_cell(&self, p: Vec3) -> Vec3 {
        (p - self.origin) / self.dx
    }

    pub fn to_world(&self, c: Vec3) -> Vec3 {
        self.origin + c * self.dx
    }

    /// Low and high faces of the *simulated* box in world space.
    pub fn bounds(&self) -> (Vec3, Vec3) {
        let lo = self.origin - 0.5 * self.dx;
        (lo, lo + Vec3::new(self.n[0] as f32, self.n[1] as f32, self.n[2] as f32) * self.dx)
    }
}

/// Signed distance samples of one rigid part in its own frame, negative inside,
/// in part-local length units, clamped to +-`band`. Index: x + nx*(y + ny*z).
#[derive(Clone, Debug)]
pub struct Sdf {
    pub dims: [u32; 3],
    /// Local position of sample (0, 0, 0).
    pub origin: Vec3,
    pub vox: f32,
    pub band: f32,
    pub data: Vec<f32>,
}

/// One rigid piece of the scene: a wing without its flaps, a flap, a fuselage.
#[derive(Clone, Debug)]
pub struct Part {
    pub name: String,
    /// Index of the owning object in `Scene::objects`.
    pub object: usize,
    pub mesh: Arc<TriMesh>,
    pub sdf: Arc<Sdf>,
    pub color: [f32; 3],
    /// Draw the materials of the mesh instead of `color`, if it has any.
    pub own_colors: bool,
}
