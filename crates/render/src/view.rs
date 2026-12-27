//! What to show and how. Everything here is a uniform: changing it never
//! rebuilds a pipeline, so sliders are free.

use crate::{drops::DropKind, palette::Palette};
use glam::{Vec3, vec3};
use k3d_geom::types::Domain;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct ViewSettings {
    /// Colours of every flow quantity, wherever it is painted.
    pub palette: Palette,
    pub studio: Studio,
    pub body: Body,
    pub slices: Slices,
    pub rake: Rake,
    pub smoke: Smoke,
    pub dye: Dye,
    pub streamlines: Streamlines,
    pub air_grid: AirGrid,
    pub drops: Drops,
    pub vortices: Vortices,
    pub shocks: Shocks,
    /// Force arrows given in `Frame::arrows`.
    pub arrows: Arrows,
    pub lattice: Lattice,
    pub post: Post,
}

/// Results of the fast analysis drawn on the wing, see `Overlay`. What they contain is
/// built by the caller; the renderer only draws it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct Lattice {
    /// Pressure difference of every panel, on the mean surface.
    pub loads: bool,
    /// Total lift and drag at the centre of pressure.
    pub forces: bool,
    /// Lift, induced and profile drag along the span.
    pub span: bool,
    pub downwash: bool,
    /// Transition on the upper and lower surface.
    pub transition: bool,
    /// Centre of pressure, neutral point, centre of gravity.
    pub points: bool,
    /// Skin friction of the sections on both sides.
    pub friction: bool,
}

impl Lattice {
    pub fn any(self) -> bool {
        self != Lattice::default()
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Studio {
    pub grid: bool,
    /// Outline of the tunnel box.
    pub tunnel: bool,
    /// Thin wires where the smoke and the streamlines start.
    pub rake: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum BodyColor {
    Neutral,
    Cp,
    /// Speed just outside the wall, about two cells off.
    Speed,
    /// Skin friction by the wall law, see `Fields::shear`.
    Friction,
    /// Local catch efficiency of the particles with weight; only while `Drops` are on.
    Catch,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Body {
    pub show: bool,
    pub color: BodyColor,
    /// Short lines along the wall shear, as oil shows them.
    pub friction_lines: bool,
    /// Pressure coefficient at the ends of its colours. Slender bodies faster than sound need less than the usual 1.5.
    pub pressure: f32,
}

impl Body {
    /// Whether the solver has to deliver the wall shear.
    pub fn needs_shear(&self) -> bool {
        self.show && (self.friction_lines || self.color == BodyColor::Friction)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Field {
    Speed,
    Cp,
    /// Vorticity magnitude.
    Vorticity,
    /// Vorticity about the wind axis: shows tip vortices on an x plane.
    StreamVorticity,
    /// Vorticity about the span axis: shows shear layers on a z plane.
    SpanVorticity,
    /// How much the air turns about its own way, u.w / (|u| |w|), with the velocity in the tunnel:
    /// 1 a right-handed screw, -1 a left-handed one. It fades to zero below `HELICITY_FLOOR`.
    Helicity,
    /// Q-criterion times (ref_len / U)^2: above zero rotation outweighs strain. The scale ends at
    /// the Q of a solid rotation with the vorticity `vorticity_range`.
    Q,
}

/// Helicity is an angle and says nothing where there is next to no vorticity: the turbulence of
/// the oncoming air (1 %) has 0.2 to 0.3 U / ref_len of it. Shown from here on, in full at twice this.
pub const HELICITY_FLOOR: f32 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Slice {
    pub on: bool,
    /// World coordinate of the plane along its axis.
    pub pos: f32,
    pub field: Field,
    /// 0..1.
    pub opacity: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Slices {
    pub x: Slice,
    pub y: Slice,
    pub z: Slice,
    /// Strength of the thin iso-lines, 0..1.
    pub contours: f32,
    /// Vorticity (times ref_len / U) at the end of the colour scale, 1..50.
    pub vorticity_range: f32,
    /// 0 paints the whole plane; 1 lets the undisturbed stream (speed U,
    /// Cp 0, vorticity 0) turn transparent so only the disturbance shows.
    pub fade_neutral: f32,
}

/// Where smoke filaments and streamlines start: `rows` horizontal rows of
/// points in a plane across the wind, in world units.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Rake {
    /// Clamped to the tunnel.
    pub pos: Vec3,
    pub height: f32,
    pub width: f32,
    /// 1..64.
    pub rows: u32,
    /// Filaments in total, 1..2048.
    pub count: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SmokeTint {
    White,
    Speed,
    /// White, tinted by the sense of rotation about the wind axis.
    Swirl,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Smoke {
    pub on: bool,
    /// Fill the whole inlet instead of the rake.
    pub inlet: bool,
    /// 10_000..1_000_000. More particles give denser, softer filaments.
    pub particles: u32,
    pub tint: SmokeTint,
    /// 0..2.
    pub strength: f32,
    /// Filament radius at the rake, in reference lengths, 0.001..0.1.
    pub radius: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DyeColor {
    /// White, tinted by the sense of rotation about the wind axis.
    Swirl,
    Speed,
    /// Orange from surfaces that face up, blue from those that face down.
    Side,
}

/// Fine passive grains that seep from the whole surface of the bodies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Dye {
    pub on: bool,
    /// 50_000..3_000_000. More grains draw finer threads, not denser dye.
    pub grains: u32,
    pub color: DyeColor,
    /// 0..2.
    pub strength: f32,
    /// How far downstream it lasts, as a share of the tunnel behind the body,
    /// 0.1..1.5.
    pub length: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Streamlines {
    // Of the flow averaged over a short time, see `MEAN_TIME`.
    pub on: bool,
    /// Ribbon radius in reference lengths, 0.001..0.05.
    pub radius: f32,
    /// Light pulses that travel with the local speed, 0..1.
    pub pulse: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Sheets {
    /// Along the wind and upright, shows a section.
    Upright,
    /// Along the wind and level, meets the tip vortices.
    Level,
    Both,
}

/// A square mesh of lines in the oncoming air that the flow carries away and bends.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct AirGrid {
    pub on: bool,
    pub sheets: Sheets,
    /// Mesh width in reference lengths, 0.08..1.
    pub spacing: f32,
    /// Span position of the upright sheet, world units.
    pub z: f32,
    /// Height at which the level sheet is released, world units.
    pub y: f32,
    /// Opacity of the lines, 0..1.
    pub strength: f32,
}

/// Particles with weight, which do not follow the air exactly. How they move follows from the size
/// and speed of the real thing, see `DropMotion`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Drops {
    pub on: bool,
    pub kind: DropKind,
    /// Diameter over the typical one of the kind, 0.25..4.
    pub size: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum VortexMode {
    /// Smoke that seeps from the surfaces and is carried by the flow, lit and shadowed.
    /// It shows where the air has been; the eddies show in how it rolls up.
    Smoke,
    /// Isosurface of the Q-criterion.
    Surface,
    /// Vapour that condenses where the air spins, lit and shadowed. Dense wakes
    /// stay readable, because every eddy has its own thickness.
    #[serde(alias = "Fog")]
    Vapour,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Vortices {
    pub on: bool,
    pub mode: VortexMode,
    /// Q (times (ref_len / U)^2) of the surface, 0.05..500, logarithmic.
    pub threshold: f32,
    /// 0..1.
    pub opacity: f32,
    /// Opacity of the weak eddies around the strong ones in surface mode, 0..1.
    pub weak: f32,
    /// Vorticity (times ref_len / U) where the fog starts, 0..20.
    pub fog_floor: f32,
    /// How much the sense of rotation colours the vapour, 0..1.
    pub tint: f32,
}

/// Where the air is squeezed at once, as veils of light. Only in flows faster than sound, see `Renderer::bind_shocks`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Shocks {
    pub on: bool,
    /// 0..2.
    pub strength: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Arrows {
    pub show: bool,
    /// Thickness factor, 0.3..3.
    pub size: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Post {
    /// 0.2..4; 1 shows colour maps exactly as in `field_color`.
    pub exposure: f32,
    /// 0..1.
    pub bloom: f32,
    /// 0..1.
    pub vignette: f32,
}

impl Default for Studio {
    fn default() -> Self {
        Studio { grid: true, tunnel: true, rake: true }
    }
}
impl Default for Body {
    fn default() -> Self {
        Body { show: true, color: BodyColor::Neutral, friction_lines: false, pressure: 1.5 }
    }
}
impl Default for Slice {
    fn default() -> Self {
        Slice { on: false, pos: 0.0, field: Field::Speed, opacity: 0.9 }
    }
}
impl Default for Slices {
    fn default() -> Self {
        Slices {
            x: Slice { pos: 1.5, field: Field::StreamVorticity, ..Default::default() },
            y: Slice { field: Field::Cp, ..Default::default() },
            z: Slice::default(),
            contours: 0.25,
            vorticity_range: 8.0,
            fade_neutral: 0.93,
        }
    }
}
impl Default for Rake {
    fn default() -> Self {
        Rake { pos: vec3(-1.0, 0.0, 0.0), height: 0.5, width: 6.6, rows: 3, count: 160 }
    }
}
impl Default for Smoke {
    fn default() -> Self {
        Smoke { on: false, inlet: false, particles: 300_000, tint: SmokeTint::White, strength: 0.85, radius: 0.005 }
    }
}
impl Default for Dye {
    fn default() -> Self {
        Dye { on: true, grains: 1_000_000, color: DyeColor::Swirl, strength: 0.6, length: 0.4 }
    }
}
impl Default for Streamlines {
    fn default() -> Self {
        Streamlines { on: false, radius: 0.006, pulse: 0.6 }
    }
}
impl Default for AirGrid {
    fn default() -> Self {
        AirGrid { on: false, sheets: Sheets::Upright, spacing: 0.2, z: 0.0, y: 0.0, strength: 0.8 }
    }
}
impl Default for Drops {
    fn default() -> Self {
        Drops { on: false, kind: DropKind::Rain, size: 1.0 }
    }
}
impl Default for Vortices {
    fn default() -> Self {
        Vortices { on: true, mode: VortexMode::Smoke, threshold: 8.0, opacity: 0.5, weak: 0.4, fog_floor: 1.5, tint: 0.55 }
    }
}
impl Default for Shocks {
    fn default() -> Self {
        Shocks { on: false, strength: 1.0 }
    }
}
impl Default for Arrows {
    fn default() -> Self {
        Arrows { show: true, size: 1.0 }
    }
}
impl Default for Post {
    fn default() -> Self {
        Post { exposure: 1.0, bloom: 0.3, vignette: 0.35 }
    }
}

impl ViewSettings {
    /// Place the rake and the slices for a model with world bounds `lo..hi`
    /// (`Renderer::bounds`). Call after loading a scene; keeps all toggles.
    pub fn fit(&mut self, d: &Domain, lo: Vec3, hi: Vec3) {
        let (dl, dh) = world_box(d);
        let (c, s) = ((lo + hi) * 0.5, hi - lo);
        let l = d.ref_len;
        self.rake.height = (s.y * 1.5).max(0.3 * l).min((dh.y - dl.y) * 0.9);
        self.rake.width = (s.z * 1.12 + 0.1 * l).min((dh.z - dl.z) * 0.96);
        // Flat, wide models want few rows of many wires; compact ones a grid.
        self.rake.rows = ((self.rake.height / self.rake.width * 160.0).sqrt().round() as u32).clamp(3, 14);
        self.rake.pos = vec3((lo.x - 0.8 * l).max(dl.x + 2.0 * d.dx), c.y, c.z);
        // On a wing a section well inside the tip; on a compact body its middle.
        self.air_grid.z = c.z + if s.z > 2.0 * s.x { 0.2 * s.z } else { 0.0 };
        self.air_grid.y = c.y;
        self.slices.x.pos = (hi.x + 1.0 * l).min(dh.x - l * 0.1);
        self.slices.y.pos = c.y;
        self.slices.z.pos = c.z;
    }
}

/// The visible box: the simulated one, mirrored if only half was simulated.
pub fn world_box(d: &Domain) -> (Vec3, Vec3) {
    let (mut lo, hi) = d.bounds();
    if d.symmetric {
        lo.z = -hi.z;
    }
    (lo, hi)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fit_stays_inside_the_tunnel() {
        let d = Domain { n: [200, 80, 60], dx: 0.03, origin: vec3(-1.5, -1.2, 0.015), symmetric: true, ground: false, ref_len: 1.0 };
        let mut v = ViewSettings::default();
        v.fit(&d, vec3(-0.3, -0.1, -3.0), vec3(0.8, 0.1, 3.0));
        let (lo, hi) = world_box(&d);
        assert!(v.rake.pos.x > lo.x && v.rake.width < hi.z - lo.z && v.slices.x.pos < hi.x);
        assert_eq!(lo.z, -hi.z);
    }
}
