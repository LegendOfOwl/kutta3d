//! What a caller chooses: how to calculate, and the wind with the wall layer and the eddies that it brings.

use super::{G, Space, body::Body};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Order {
    /// Always the limiter of van Albada, as in the flat solver.
    Limited,
    Third,
    Fifth,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Sensor {
    /// Compression against rotation (Ducros) and jumps of pressure or density.
    Squeeze,
    /// Jumps of the pressure alone.
    Pressure,
    /// Compression times the curvature of the pressure, and jumps of the density.
    Bend,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Scheme {
    pub order: Order,
    /// Thornber's correction for slow eddies.
    pub low: bool,
    /// Two stages (Heun) or three (Shu and Osher).
    pub stages: usize,
    /// Neighbours whose pressures differ by more than this factor get the flux HLL.
    pub strong: f32,
    pub sensor: Sensor,
    /// The ratio between neighbours from which the limiter works.
    pub jump: f32,
    /// Sum over the axes of the share of a cell that a signal crosses in a step.
    pub cfl: f64,
    /// Memory for means of the flow around an axis, almost as much as all the rest.
    pub means: bool,
}

impl Default for Scheme {
    fn default() -> Self {
        Scheme { order: Order::Fifth, low: true, stages: 2, strong: 1.8, sensor: Sensor::Squeeze, jump: 1.3, cfl: 0.8, means: true }
    }
}

/// The wall layer that comes in with the body, by the distance from its skin at the inlet: 1/7 power, constant pressure, no heat to the wall.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Layer {
    pub thick: f64,
    /// RMS of each part of the velocity of the eddies in it, over the wind.
    pub noise: f32,
    pub seed: u64,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Wind {
    /// Over the speed of sound of the air ahead.
    pub velocity: [f64; 3],
    pub layer: Option<Layer>,
    /// The far ends of every axis touch; there is no wind from outside.
    pub wrap: bool,
    /// Of the air ahead, for the friction of a turbulent layer on the walls, over density and speed of sound times length. 0: none.
    pub viscosity: f64,
}

impl Wind {
    pub fn along_x(mach: f64) -> Wind {
        Wind { velocity: [mach, 0.0, 0.0], layer: None, wrap: false, viscosity: 0.0 }
    }
}

/// Density, velocity and pressure over density and speed of sound of the air ahead.
pub type Air = [f64; 5];

pub const fn calm(velocity: [f64; 3]) -> Air {
    [1.0, velocity[0], velocity[1], velocity[2], 1.0 / G]
}

pub(super) fn conserved([r, u, v, w, p]: Air) -> [f32; 5] {
    [r, r * u, r * v, r * w, p / (G - 1.0) + 0.5 * r * (u * u + v * v + w * w)].map(|v| v as f32)
}

pub fn primitive(u: &[f32]) -> [f32; 5] {
    let (r, v) = (u[0], [u[1] / u[0], u[2] / u[0], u[3] / u[0]]);
    [r, v[0], v[1], v[2], (crate::GAMMA - 1.0) * (u[4] - 0.5 * r * (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]))]
}

/// Per cell across the inlet: density, speed over that of the wind, strength of the eddies.
pub(super) fn oncoming(space: &Space, wind: &Wind, body: &dyn Body) -> Result<Vec<[f32; 4]>, String> {
    let [_, ny, nz] = space.n();
    let mach2 = wind.velocity.iter().map(|v| v * v).sum::<f64>();
    (0..ny * nz)
        .map(|i| {
            let Some(layer) = wind.layer else { return Ok([1.0, 1.0, 0.0, 0.0]) };
            let at = [space.axes[0].0[0], space.axes[1].centre(i % ny), space.axes[2].centre(i / ny)];
            let d = body.height(at).ok_or("a wall layer needs a body that knows its distance")? / layer.thick;
            let u = d.clamp(1e-3, 1.0).powf(1.0 / 7.0);
            // The wall keeps 0.89 of the heat of the wind.
            let hot = 1.0 + 0.89 * 0.2 * mach2 * (1.0 - u * u);
            let eddies = if d < 0.0 { 0.0 } else { ((1.2 - d) / 0.6).clamp(0.0, 1.0) };
            Ok([1.0 / hot, u, eddies, 0.0].map(|v| v as f32))
        })
        .collect()
}

/// Eddies from one and a half to six times the thickness of the layer, carried along with most of the wind.
pub(super) fn waves(wind: &Wind) -> Vec<[f32; 4]> {
    const COUNT: usize = 48;
    let Some(layer) = wind.layer else { return vec![[0.0; 4]; 2] };
    let mut state = layer.seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    let mut random = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 11) as f64 / (1u64 << 53) as f64
    };
    (0..20).for_each(|_| _ = random());
    let ball = |a: f64, b: f64| {
        let (z, t) = (2.0 * a - 1.0, std::f64::consts::TAU * b);
        [(1.0 - z * z).sqrt() * t.cos(), (1.0 - z * z).sqrt() * t.sin(), z]
    };
    (0..COUNT)
        .flat_map(|_| {
            let k = std::f64::consts::TAU / (layer.thick * 1.5 * 4f64.powf(random()));
            let way = ball(random(), random());
            let other = ball(random(), random());
            let across = [way[1] * other[2] - way[2] * other[1], way[2] * other[0] - way[0] * other[2], way[0] * other[1] - way[1] * other[0]];
            let size = (6.0 / COUNT as f64).sqrt() / across.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-9);
            let speed: f64 = 0.8 * k * (0..3).map(|a| way[a] * wind.velocity[a]).sum::<f64>();
            [
                [k * way[0], k * way[1], k * way[2], std::f64::consts::TAU * random()].map(|v| v as f32),
                [size * across[0], size * across[1], size * across[2], speed].map(|v| v as f32),
            ]
        })
        .collect()
}
