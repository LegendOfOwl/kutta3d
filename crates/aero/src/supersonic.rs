//! Exact and well-known answers for simple bodies faster than sound, in air without friction (ratio of the specific
//! heats 1.4). They stand beside the live flow as its measure.
//!
//! * Shocks and expansions: NACA Report 1135, Equations, Tables, and Charts for Compressible Flow, 1953,
//!   <https://ntrs.nasa.gov/citations/19930091059>.
//! * Cones: the equation of Taylor and Maccoll, 1933, integrated from the shock to the skin.
//! * Distance of the shock from a sphere: the fit of Billig, Journal of Spacecraft and Rockets 4, 1967, page 822.
//!
//! Angles in degrees; pressures over that of the air ahead.

const G: f64 = 1.4;

/// Behind a shock that stands across the flow: Mach number and pressure.
pub fn normal_shock(mach: f64) -> (f64, f64) {
    let m = mach * mach;
    (((1.0 + 0.5 * (G - 1.0) * m) / (G * m - 0.5 * (G - 1.0))).sqrt(), 1.0 + 2.0 * G / (G + 1.0) * (m - 1.0))
}

/// Pressure of the air at rest over that of the same air at this Mach number.
pub fn stagnation(mach: f64) -> f64 {
    (1.0 + 0.5 * (G - 1.0) * mach * mach).powf(G / (G - 1.0))
}

/// Pressure on the foremost point of a blunt body (Rayleigh).
pub fn pitot(mach: f64) -> f64 {
    if mach <= 1.0 {
        return stagnation(mach);
    }
    let (behind, pressure) = normal_shock(mach);
    pressure * stagnation(behind)
}

/// Entropy that a shock across the flow adds, over the gas constant: the logarithm of what is lost of the total pressure.
pub fn shock_entropy(mach: f64) -> f64 {
    if mach <= 1.0 { 0.0 } else { (stagnation(mach) / pitot(mach)).ln() }
}

pub fn pressure_coefficient(pressure: f64, mach: f64) -> f64 {
    (pressure - 1.0) / (0.5 * G * mach * mach)
}

/// The smallest angle of a disturbance to the flow.
pub fn mach_angle(mach: f64) -> f64 {
    (1.0 / mach).asin().to_degrees()
}

/// How far a shock at this angle turns the flow, radians both.
fn turning(mach: f64, shock: f64) -> f64 {
    let n = (mach * shock.sin()).powi(2);
    (2.0 / shock.tan() * (n - 1.0) / (mach * mach * (G + (2.0 * shock).cos()) + 2.0)).atan()
}

/// An attached shock and what it leaves on the skin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Attached {
    pub shock: f64,
    /// On the skin.
    pub pressure: f64,
    pub mach: f64,
}

/// The largest value of `f` between two angles, which has one top there.
fn top(f: impl Fn(f64) -> f64, mut low: f64, mut high: f64) -> (f64, f64) {
    for _ in 0..80 {
        let (a, b) = (low + (high - low) / 3.0, high - (high - low) / 3.0);
        if f(a) < f(b) { low = a } else { high = b }
    }
    let x = 0.5 * (low + high);
    (x, f(x))
}

/// Where `f` grows through `wanted`.
fn cross(f: impl Fn(f64) -> f64, wanted: f64, mut low: f64, mut high: f64) -> f64 {
    for _ in 0..60 {
        let middle = 0.5 * (low + high);
        if f(middle) < wanted { low = middle } else { high = middle }
    }
    0.5 * (low + high)
}

/// Along the skin of a wedge with this half angle. None: the shock stands off ahead of it.
pub fn wedge(mach: f64, half_angle: f64) -> Option<Attached> {
    if mach <= 1.0 || !(half_angle > 0.0) {
        return None;
    }
    let (least, wanted) = ((1.0 / mach).asin(), half_angle.to_radians());
    let (steepest, most) = top(|b| turning(mach, b), least, std::f64::consts::FRAC_PI_2);
    if wanted > most {
        return None;
    }
    // The weaker of the two shocks is the one that is seen.
    let b = cross(|b| turning(mach, b), wanted, least, steepest);
    let (behind, pressure) = normal_shock(mach * b.sin());
    Some(Attached { shock: b.to_degrees(), pressure, mach: behind / (b - wanted).sin() })
}

/// The largest half angle whose shock still touches the point.
pub fn steepest_wedge(mach: f64) -> f64 {
    if mach <= 1.0 { 0.0 } else { top(|b| turning(mach, b), (1.0 / mach).asin(), std::f64::consts::FRAC_PI_2).1.to_degrees() }
}

/// From a conical shock at an angle, radians, inward to the skin that belongs to it: its angle, pressure and Mach number.
fn cone_behind(mach: f64, shock: f64) -> (f64, f64, f64) {
    let turned = turning(mach, shock);
    let (normal, behind_shock) = normal_shock(mach * shock.sin());
    let after = normal / (shock - turned).sin();
    // Speed over the greatest that the air can reach.
    let speed = (2.0 / ((G - 1.0) * after * after) + 1.0).powf(-0.5);
    let mut y = [speed * (shock - turned).cos(), -speed * (shock - turned).sin()];
    let slope = |t: f64, y: [f64; 2]| {
        let [r, q] = y;
        let k = 0.5 * (G - 1.0) * (1.0 - r * r - q * q);
        [q, (q * q * r - k * (2.0 * r + q / t.tan())) / (k - q * q)]
    };
    let (mut t, h) = (shock, -shock / 1500.0);
    let (mut skin, mut last) = (0.0, y[0]);
    while t > -2.0 * h {
        let step = |y: [f64; 2], k: [f64; 2], by: f64| [y[0] + by * k[0], y[1] + by * k[1]];
        let a = slope(t, y);
        let b = slope(t + 0.5 * h, step(y, a, 0.5 * h));
        let c = slope(t + 0.5 * h, step(y, b, 0.5 * h));
        let d = slope(t + h, step(y, c, h));
        let new = [0, 1].map(|i| y[i] + h / 6.0 * (a[i] + 2.0 * b[i] + 2.0 * c[i] + d[i]));
        if new[1] >= 0.0 {
            // On the skin nothing flows across the rays.
            let share = y[1] / (y[1] - new[1]);
            (skin, last) = (t + share * h, y[0] + share * (new[0] - y[0]));
            break;
        }
        (y, t) = (new, t + h);
    }
    let on_skin = (2.0 / (G - 1.0) * last * last / (1.0 - last * last)).sqrt();
    (skin, behind_shock * stagnation(after) / stagnation(on_skin), on_skin)
}

/// Along the skin of a round cone with this half angle. None: the shock stands off ahead of it.
pub fn cone(mach: f64, half_angle: f64) -> Option<Attached> {
    if mach <= 1.0 || !(half_angle > 0.0) {
        return None;
    }
    let (least, wanted) = ((1.0 / mach).asin() * 1.0001, half_angle.to_radians());
    let skin = |b: f64| cone_behind(mach, b).0;
    let (steepest, most) = top(skin, least, std::f64::consts::FRAC_PI_2 * 0.999);
    if wanted > most {
        return None;
    }
    let b = cross(skin, wanted, least, steepest);
    let (_, pressure, on_skin) = cone_behind(mach, b);
    Some(Attached { shock: b.to_degrees(), pressure, mach: on_skin })
}

/// The largest half angle of a cone whose shock still touches the point.
pub fn steepest_cone(mach: f64) -> f64 {
    if mach <= 1.0 { 0.0 } else { top(|b| cone_behind(mach, b).0, (1.0 / mach).asin() * 1.0001, std::f64::consts::FRAC_PI_2 * 0.999).1.to_degrees() }
}

/// Distance between a sphere and the shock ahead of it, over the radius. For Mach 1.5 and more.
pub fn sphere_distance(mach: f64) -> f64 {
    0.143 * (3.24 / (mach * mach)).exp()
}

/// Turning by which air at Mach 1 reaches this Mach number (Prandtl and Meyer), degrees.
pub fn expansion(mach: f64) -> f64 {
    let (k, m) = (((G + 1.0) / (G - 1.0)).sqrt(), (mach * mach - 1.0).max(0.0).sqrt());
    (k * (m / k).atan() - m.atan()).to_degrees()
}

/// Mach number after the flow has turned away from itself by an angle.
pub fn expanded(mach: f64, by: f64) -> f64 {
    cross(expansion, expansion(mach) + by, mach, 60.0)
}

/// Lift and wave drag of a double wedge, as thick as `thickness` of its chord in the middle, at an angle of attack; over the
/// chord. None: a shock stands off.
pub fn double_wedge(mach: f64, thickness: f64, alpha: f64) -> Option<(f64, f64)> {
    let half = thickness.atan().to_degrees();
    // The pressure behind a corner that turns the flow into itself (more than 0) or away from itself.
    let turn = |mach: f64, by: f64| {
        if by.abs() < 1e-9 {
            return Some((mach, 1.0));
        }
        if by > 0.0 {
            return wedge(mach, by).map(|a| (a.mach, a.pressure));
        }
        let after = expanded(mach, -by);
        Some((after, stagnation(mach) / stagnation(after)))
    };
    let (mut along, mut across) = (0.0, 0.0);
    for (side, front) in [(1.0, half - alpha), (-1.0, half + alpha)] {
        let (m, p) = turn(mach, front)?;
        let (_, q) = turn(m, -2.0 * half)?;
        let q = p * q;
        // Every face is half the chord long, seen from above; its height is half the thickness.
        across -= side * 0.5 * (p + q);
        along += 0.5 * thickness * (p - q);
    }
    let scale = 1.0 / (0.5 * G * mach * mach);
    let (sin, cos) = alpha.to_radians().sin_cos();
    Some(((across * cos - along * sin) * scale, (across * sin + along * cos) * scale))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64, by: f64) {
        assert!((a - b).abs() < by, "{a} {b}");
    }

    /// Tables and charts of NACA Report 1135.
    #[test]
    fn shocks_as_in_the_tables() {
        let (m, p) = normal_shock(2.0);
        near(m, 0.5774, 1e-4);
        near(p, 4.5, 1e-9);
        near(pitot(2.0), 5.640, 1e-3);
        near((-shock_entropy(2.0)).exp(), 0.7209, 1e-4);
        near((-shock_entropy(5.0)).exp(), 0.06172, 1e-5);
        near(mach_angle(2.0), 30.0, 1e-9);
        near(expansion(2.0), 26.38, 5e-3);
        near(expanded(2.0, 10.0), 2.385, 1e-3);
        let w = wedge(2.0, 10.0).unwrap();
        near(w.shock, 39.31, 0.01);
        near(w.pressure, 1.707, 1e-3);
        near(w.mach, 1.641, 1e-3);
        near(steepest_wedge(2.0), 22.97, 0.01);
        assert!(wedge(2.0, 23.5).is_none() && wedge(0.9, 5.0).is_none());
    }

    #[test]
    fn a_cone_disturbs_the_air_less_than_a_wedge() {
        // Between the shock and the skin the pressure goes on growing; at small angles the shock becomes a Mach wave.
        let c = cone(2.0, 10.0).unwrap();
        near(c.shock, 31.21, 0.02);
        near(c.pressure, 1.2925, 2e-3);
        let (_, p) = normal_shock(2.0 * c.shock.to_radians().sin());
        assert!(c.pressure > p);
        near(cone(2.0, 1.0).unwrap().shock, 30.0, 0.02);
        for (mach, angle) in [(1.5, 10.0), (3.0, 20.0), (5.0, 30.0)] {
            let (c, w) = (cone(mach, angle).unwrap(), wedge(mach, angle).unwrap_or(Attached { shock: 90.0, pressure: f64::MAX, mach: 0.0 }));
            assert!(c.shock < w.shock && c.pressure < w.pressure && c.mach > w.mach);
        }
        // A cone keeps its shock where a wedge has long lost it.
        near(steepest_cone(2.0), 40.7, 0.2);
        assert!(cone(2.0, 30.0).is_some() && cone(2.0, 45.0).is_none());
    }

    /// For thin sections at small angles the theory of Ackeret holds.
    #[test]
    fn a_thin_double_wedge_agrees_with_ackeret() {
        let (mach, thick, alpha) = (2.0f64, 0.04f64, 2.0f64);
        let (lift, drag) = double_wedge(mach, thick, alpha).unwrap();
        let (a, k) = (alpha.to_radians(), 4.0 / (mach * mach - 1.0).sqrt());
        near(lift / (k * a), 1.0, 0.02);
        near(drag / (k * (a * a + thick * thick)), 1.0, 0.03);
        let (none, still) = double_wedge(mach, thick, 0.0).unwrap();
        assert!(none.abs() < 1e-12 && still > 0.0);
        assert!(double_wedge(1.2, 0.2, 5.0).is_none());
    }
}
