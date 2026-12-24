//! Section coefficients for any angle: the solved polars where the flow is attached, the
//! equations of Viterna and Corrigan beyond stall, corrections for Mach number and rotation.

use crate::foil::{Conditions, Foil, Point, Polar, polars};

/// Steps per degree of the tables.
const FINE: f64 = 4.0;
const COUNT: usize = 360 * FINE as usize + 1;
/// Prandtl-Glauert is not used beyond this Mach number; the factor stays at its value here.
pub const MACH_LIMIT: f64 = 0.7;
/// Degrees beyond stall over which the correction for Mach number fades out.
const FADE: f64 = 20.0;
/// Reversed flow (sharp edge first) carries about this share of the forward lift, the usual
/// choice in tables extended with Viterna's equations.
const REVERSED: f64 = 0.7;
/// A dip in lift smaller than this is not taken for stall.
const DIP: f64 = 0.05;

/// One Reynolds number.
#[derive(Clone, Debug)]
struct Level {
    ln_re: f64,
    /// (cl, cd) from -180 to 180 degrees.
    table: Vec<[f64; 2]>,
    /// Angles of lowest and highest lift.
    stall: [f64; 2],
    zero: f64,
}

/// A section, ready for blade elements. Making one costs a few polars; `coefficients` is a
/// table lookup.
#[derive(Clone, Debug)]
pub struct Section {
    pub name: String,
    /// t/c, for the drag rise and the warning about it.
    pub thickness: f64,
    levels: Vec<Level>,
}

/// What a blade element needs to know of its section.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coefficients {
    pub cl: f64,
    pub cd: f64,
    pub stalled: bool,
}

/// Corrections of the section data.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Corrections {
    /// Prandtl-Glauert on the attached part of the lift curve, up to `MACH_LIMIT`. The highest
    /// lift coefficient stays that of low speed.
    pub prandtl_glauert: bool,
    /// Drag rise from Korn's equation and Lock's fourth power law.
    pub drag_rise: bool,
    /// Stall delay by rotation after Snel. Off by default: published models of this effect
    /// differ among each other by more than they improve, and all of them were fitted to wind
    /// turbines with thick sections.
    pub stall_delay: bool,
}

impl Default for Corrections {
    fn default() -> Self {
        Corrections { prandtl_glauert: true, drag_rise: true, stall_delay: false }
    }
}

/// Viterna and Corrigan, "Fixed pitch rotor performance of large horizontal axis wind
/// turbines" (NASA, 1981): flat plate behaviour at 90 degrees, joined to the stall point.
struct Viterna {
    top: f64,
    a2: f64,
    b2: f64,
}

impl Viterna {
    /// `aspect`: blade length over chord. Angle in radians.
    fn new(alpha: f64, cl: f64, cd: f64, aspect: f64) -> Self {
        let top = (1.11 + 0.018 * aspect).min(2.01);
        let (s, c) = alpha.sin_cos();
        Viterna { top, a2: (cl - top * s * c) * s / (c * c), b2: (cd - top * s * s) / c }
    }

    fn at(&self, alpha: f64) -> [f64; 2] {
        let (s, c) = alpha.sin_cos();
        [self.top * s * c + self.a2 * c * c / s.max(1e-3), self.top * s * s + self.b2 * c]
    }
}

/// The attached part of a polar: from the lowest to the highest lift around zero lift.
fn attached(polar: &Polar) -> Option<&[Point]> {
    let p = &polar.points;
    let middle = (0..p.len()).min_by(|&i, &j| p[i].cl.abs().total_cmp(&p[j].cl.abs()))?;
    let walk = |sign: f64| {
        let (mut best, mut i) = (middle, middle);
        loop {
            let next = if sign > 0.0 { i + 1 } else { i.wrapping_sub(1) };
            let Some(q) = p.get(next) else { break };
            if (q.alpha - p[i].alpha).abs() > 2.01 || sign * q.cl < sign * p[best].cl - DIP {
                break;
            }
            if sign * q.cl > sign * p[best].cl {
                best = next;
            }
            i = next;
        }
        best
    };
    let (low, top) = (walk(-1.0), walk(1.0));
    (p[top].alpha > 2.0 && p[low].alpha < -1.0 && p[top].alpha - p[low].alpha > 6.0).then(|| &p[low..=top])
}

impl Level {
    fn new(polar: &Polar, aspect: f64) -> Option<Level> {
        let p = attached(polar)?;
        let (low, top) = (p[0], p[p.len() - 1]);
        // At low Reynolds numbers the curve may cross zero more than once around a bubble that
        // opens and closes; the middle of the crossings then stands for it.
        let crossings: Vec<f64> = p
            .windows(2)
            .filter(|w| (w[0].cl <= 0.0) != (w[1].cl <= 0.0))
            .map(|w| w[0].alpha + (w[1].alpha - w[0].alpha) * w[0].cl / (w[0].cl - w[1].cl))
            .collect();
        if crossings.is_empty() {
            return None;
        }
        let zero = crossings.iter().sum::<f64>() / crossings.len() as f64;
        let least = p.iter().map(|p| p.cd).fold(f64::MAX, f64::min);
        let up = Viterna::new(top.alpha.max(4.0).to_radians(), top.cl, top.cd, aspect);
        let down = Viterna::new((-low.alpha).max(4.0).to_radians(), -low.cl, low.cd, aspect);
        let mut k = 0;
        let table = (0..COUNT)
            .map(|i| {
                let a = i as f64 / FINE - 180.0;
                if a >= low.alpha && a <= top.alpha {
                    while k + 2 < p.len() && p[k + 1].alpha < a {
                        k += 1;
                    }
                    let (u, v) = (&p[k], &p[k + 1]);
                    let t = ((a - u.alpha) / (v.alpha - u.alpha)).clamp(0.0, 1.0);
                    return [u.cl + (v.cl - u.cl) * t, u.cd + (v.cd - u.cd) * t];
                }
                let (side, stall, sign) = if a > 0.0 { (&up, top.alpha, 1.0) } else { (&down, -low.alpha, -1.0) };
                let (b, stall) = (a.abs(), stall.max(4.0));
                let [cl, cd] = if b <= 90.0 {
                    side.at(b.max(stall).to_radians())
                } else if b <= 180.0 - stall {
                    let [cl, cd] = side.at((180.0 - b).to_radians());
                    [-REVERSED * cl, cd]
                } else {
                    // The attached range of the reversed section: a straight line to zero lift.
                    let t = (180.0 - b) / stall;
                    let [cl, cd] = side.at(stall.to_radians());
                    [-REVERSED * cl * t, least + (cd - least) * t]
                };
                [sign * cl, cd.max(least)]
            })
            .collect();
        Some(Level { ln_re: polar.conditions.re.ln(), table, stall: [low.alpha, top.alpha], zero })
    }

    fn at(&self, alpha: f64) -> [f64; 2] {
        let x = ((alpha + 180.0) * FINE).clamp(0.0, (COUNT - 1) as f64 - 1e-9);
        let i = x as usize;
        let t = x - i as f64;
        let (a, b) = (self.table[i], self.table[i + 1]);
        [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
    }
}

impl Section {
    /// The angles, in degrees, that polars for a section should cover.
    pub fn angles() -> Vec<f64> {
        (-40..=48).map(|i| i as f64 * 0.5).collect()
    }

    /// Reynolds numbers about a factor 1.8 apart that cover a range.
    pub fn reynolds(low: f64, high: f64) -> Vec<f64> {
        let (low, high) = (low.clamp(1e4, 5e7), high.clamp(1e4, 5e7));
        let n = ((high / low).max(1.0).ln() / 1.8f64.ln()).ceil() as usize;
        (0..=n).map(|i| low * (high / low).powf(i as f64 / n.max(1) as f64)).collect()
    }

    /// Solves the polars in parallel, for the transition settings of `base` and no Mach
    /// number (see `Corrections`). `aspect` is blade length over chord; it only matters deep in
    /// stall. Fails if no Reynolds number of the range gives a usable polar.
    pub fn solve(name: &str, foil: &Foil, re: [f64; 2], base: &Conditions, aspect: f64) -> Result<Section, String> {
        let conditions: Vec<Conditions> =
            Section::reynolds(re[0], re[1]).into_iter().map(|re| Conditions { re, mach: 0.0, ..*base }).collect();
        Section::from_polars(name, foil.facts().thickness, &polars(foil, &conditions, &Section::angles()), aspect)
    }

    /// From polars at several Reynolds numbers. Those without a clear attached range are
    /// left out; `levels` tells which ones are used.
    pub fn from_polars(name: &str, thickness: f64, polars: &[Polar], aspect: f64) -> Result<Section, String> {
        let mut levels: Vec<Level> = polars.iter().filter_map(|p| Level::new(p, aspect)).collect();
        levels.sort_by(|a, b| a.ln_re.total_cmp(&b.ln_re));
        levels.dedup_by(|a, b| a.ln_re == b.ln_re);
        if levels.is_empty() {
            return Err(format!("no usable polar for section {name}"));
        }
        Ok(Section { name: name.into(), thickness, levels })
    }

    /// Thin aerofoil theory with constant drag that never stalls, for checks against theory.
    pub fn ideal(slope: f64, cd: f64) -> Section {
        let table = (0..COUNT)
            .map(|i| {
                let a = (i as f64 / FINE - 180.0).to_radians();
                [slope * a.sin(), cd]
            })
            .collect();
        Section { name: "ideal".into(), thickness: 0.0, levels: vec![Level { ln_re: 0.0, table, stall: [-180.0, 180.0], zero: 0.0 }] }
    }

    /// Reynolds number, angle of zero lift, angles of lowest and highest lift of each polar in use.
    pub fn levels(&self) -> Vec<(f64, f64, [f64; 2])> {
        self.levels.iter().map(|l| (l.ln_re.exp(), l.zero, l.stall)).collect()
    }

    /// Mach number of drag divergence by Korn's equation, 0.87 for conventional sections
    /// (Mason, Configuration Aerodynamics).
    pub fn divergence(&self, cl: f64) -> f64 {
        0.87 - self.thickness - 0.1 * cl.abs()
    }

    /// `alpha` in degrees, -180 to 180. `chord_radius` is c/r, for the stall delay. Beyond the
    /// Reynolds numbers of the polars the nearest one is used.
    pub fn coefficients(&self, alpha: f64, re: f64, mach: f64, chord_radius: f64, on: &Corrections) -> Coefficients {
        let l = &self.levels;
        let x = re.max(1.0).ln();
        let hi = l.partition_point(|l| l.ln_re < x).min(l.len() - 1);
        let lo = hi.saturating_sub(1);
        let t = if hi == lo { 0.0 } else { ((x - l[lo].ln_re) / (l[hi].ln_re - l[lo].ln_re)).clamp(0.0, 1.0) };
        let mix = |a: f64, b: f64| a + (b - a) * t;
        let (zero, low, top) = (mix(l[lo].zero, l[hi].zero), mix(l[lo].stall[0], l[hi].stall[0]), mix(l[lo].stall[1], l[hi].stall[1]));
        let mut a = alpha;
        if on.prandtl_glauert && mach > 0.0 {
            // The lift curve gets steeper by stretching the angle, so that its maximum stays.
            let m = mach.min(MACH_LIMIT);
            let steeper = 1.0 / (1.0 - m * m).sqrt() - 1.0;
            let beyond = (alpha - top).max(low - alpha).max(0.0);
            a += steeper * (alpha.clamp(low, top) - zero) * (1.0 - beyond / FADE).max(0.0);
        }
        let (p, q) = (l[lo].at(a), l[hi].at(a));
        let (mut cl, mut cd) = (mix(p[0], q[0]), mix(p[1], q[1]));
        if on.stall_delay && alpha > zero {
            // Snel, Houwink and Bosschers (ECN-C--93-052): part of the way to potential flow.
            let fade = ((60.0 - alpha) / 30.0).clamp(0.0, 1.0);
            let potential = std::f64::consts::TAU * (alpha - zero).to_radians().sin();
            cl += (3.0 * chord_radius * chord_radius).min(1.0) * (potential - cl).max(0.0) * fade;
        }
        if on.drag_rise && mach > 0.4 && self.thickness > 0.0 {
            // Lock's law; the critical Mach number is where dcd/dM reaches 0.1 at divergence.
            let critical = self.divergence(cl) - (0.1f64 / 80.0).cbrt();
            cd += 20.0 * (mach - critical).clamp(0.0, 0.3).powi(4);
        }
        Coefficients { cl, cd, stalled: a > top || a < low }
    }
}
