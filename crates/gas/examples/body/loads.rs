//! What the air pushes on the parts of a body, with the spread over blocks of time.

use crate::shape::PARTS;
use k3d_gas::les::Les;

/// Coefficients along x, y, z on one area, for every part.
pub type Loads = [[f64; 3]; PARTS.len()];

/// From the means since the last `clear_sums`. `area`: what the coefficients are on.
pub fn loads(les: &Les, mach: f64, area: f64) -> Loads {
    let mut all = [[0.0; 3]; PARTS.len()];
    for (wall, push) in les.wall_list().iter().zip(les.pushes().unwrap()) {
        let part = usize::from(wall.part).min(PARTS.len() - 1);
        (0..3).for_each(|a| all[part][a] += f64::from(push[a]) / (0.5 * mach * mach * area));
    }
    all
}

pub fn mean(blocks: &[Loads], of: impl Fn(&Loads) -> f64) -> [f64; 2] {
    let n = blocks.len() as f64;
    let m = blocks.iter().map(&of).sum::<f64>() / n;
    [m, (blocks.iter().map(|b| (of(b) - m).powi(2)).sum::<f64>() / (n - 1.0).max(1.0)).sqrt()]
}

/// Mean friction of a turbulent layer on a plate without heat flow: van Driest's second transformation (1956) of the law of Karman and
/// Schoenherr, viscosity with the power 0.76 of the temperature.
#[allow(dead_code)]
pub fn van_driest(re: f64, mach: f64) -> f64 {
    let m = 0.2 * 0.89 * mach * mach;
    let hot = 1.0 + m;
    // Without heat flow one of the two angles is 0 and the other this one.
    let lifted = m / (m / hot).sqrt().asin().powi(2);
    let still = re / hot.powf(0.76) / lifted;
    let (mut low, mut high) = (1e-5f64, 0.02f64);
    while high / low > 1.0 + 1e-9 {
        let c = (low * high).sqrt();
        if 0.242 / c.sqrt() > (still * c).log10() { low = c } else { high = c }
    }
    low / lifted
}
