//! The colours of flow quantities. Every palette is defined here once: the shaders get it as
//! uniforms (`ramp` and `tint` in `common.wgsl`), legends and plots through `field_color`.

use crate::view::Field;
use glam::Vec4;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Palette {
    /// That of the 2D original.
    #[default]
    Classic,
    /// Blue, white, red, as CFD pictures usually are.
    RedBlue,
    /// Even steps for the eye, and safe for colour-blind people.
    Uniform,
}

/// Colours of one palette. Ramps are sRGB hex, evenly spaced and interpolated in sRGB.
struct Colors {
    /// Speed from 0 to twice the wind.
    speed: &'static [u32],
    /// Pressure from suction to stagnation; the middle is zero.
    pressure: &'static [u32],
    /// Vorticity about an axis; the middle is zero. Dark there, because still air covers most of
    /// a plane and would be a grey veil otherwise.
    swirl: &'static [u32],
    /// Vorticity without a sign, from zero.
    amount: &'static [u32],
    /// Skin friction: from the middle up along the wind, down where it runs against it. The
    /// middle is grey and not dark, or a wing with a laminar layer would vanish.
    friction: &'static [u32],
    /// Streamlines at wind speed, slower and faster. These and the next are linear light.
    stream: [[f32; 3]; 3],
    /// How much sooner than in the classic palette streamlines take on colour.
    stream_gain: f32,
    /// The two senses of rotation on dye, smoke lines and vortex surfaces: positive, negative.
    tint: [[f32; 3]; 2],
    /// The same on smoke and vapour, which stay paler.
    mist: [[f32; 3]; 2],
}

const CLASSIC: Colors = Colors {
    speed: &[0x051040, 0x1070c0, 0x20c0a0, 0xd0e030, 0xff3020],
    pressure: &[0x206cff, 0xeceef2, 0xff442a],
    swirl: &[0x3090ff, 0x0a0e18, 0xff6030],
    amount: &[0x0a0e18, 0xff6030],
    friction: &[0x3090ff, 0x366aa8, 0x3c4552, 0xf0683a, 0xffd890],
    stream: [[0.62, 0.72, 0.84], [0.05, 0.22, 0.95], [1.0, 0.42, 0.08]],
    stream_gain: 1.0,
    tint: [[1.0, 0.181, 0.042], [0.048, 0.323, 1.0]],
    mist: [[1.0, 0.50, 0.26], [0.26, 0.56, 1.0]],
};

const RED_BLUE: Colors = Colors {
    speed: &[0x1230b4, 0x3f74f2, 0xf5f5f7, 0xf2533f, 0xa00812],
    pressure: &[0x1230b4, 0x3f74f2, 0xf5f5f7, 0xf2533f, 0xa00812],
    swirl: &[0x3a6cff, 0x0a0e18, 0xff3524],
    amount: &[0x0a0e18, 0xff3524],
    friction: &[0x3a6cff, 0x3b58a8, 0x3c4552, 0xe84434, 0xffc0a8],
    stream: [[0.66, 0.68, 0.74], [0.03, 0.10, 0.95], [1.0, 0.05, 0.03]],
    stream_gain: 2.0,
    tint: [[1.0, 0.035, 0.025], [0.03, 0.12, 1.0]],
    mist: [[1.0, 0.20, 0.16], [0.16, 0.32, 1.0]],
};

/// The ramp of speed holds nine points of viridis (matplotlib, CC0).
const VIRIDIS: &[u32] = &[0x440154, 0x472d7b, 0x3b528b, 0x2c728e, 0x21918c, 0x28ae80, 0x5ec962, 0xaddc30, 0xfde725];
const BLUE_ORANGE: &[u32] = &[0x2467b8, 0x86b0e0, 0xf1f0ee, 0xe0a058, 0x9e5200];

const UNIFORM: Colors = Colors {
    speed: VIRIDIS,
    pressure: BLUE_ORANGE,
    swirl: &[0x5c9ee8, 0x0a0e18, 0xd08833],
    amount: VIRIDIS,
    friction: &[0x5c9ee8, 0x4c729d, 0x3c4552, 0xb8803a, 0xf8d890],
    stream: [[0.70, 0.74, 0.80], [0.03, 0.20, 0.80], [0.95, 0.36, 0.02]],
    stream_gain: 1.4,
    tint: [[0.95, 0.30, 0.015], [0.025, 0.24, 0.90]],
    mist: [[1.0, 0.52, 0.16], [0.20, 0.50, 1.0]],
};

/// Points of a ramp in the shaders.
const POINTS: usize = 9;
const RAMPS: usize = 5;
/// `ramps` and `tints` of the shader globals.
pub(crate) type Uniforms = [Vec4; POINTS * RAMPS + 7];

fn along(ramp: &[u32], t: f32) -> [f32; 3] {
    let x = t.clamp(0.0, 1.0) * (ramp.len() - 1) as f32;
    let i = (x as usize).min(ramp.len() - 2);
    let channel = |k: usize, shift: u32| ((ramp[k] >> shift) & 255) as f32;
    [16, 8, 0].map(|s| channel(i, s) + (channel(i + 1, s) - channel(i, s)) * (x - i as f32))
}

impl Palette {
    pub const ALL: [Palette; 3] = [Palette::Classic, Palette::RedBlue, Palette::Uniform];

    fn colors(self) -> &'static Colors {
        match self {
            Palette::Classic => &CLASSIC,
            Palette::RedBlue => &RED_BLUE,
            Palette::Uniform => &UNIFORM,
        }
    }

    pub(crate) fn uniforms(self) -> Uniforms {
        let c = self.colors();
        let ramps = [c.speed, c.pressure, c.swirl, c.amount, c.friction].into_iter().flat_map(|ramp| {
            (0..POINTS).map(|i| along(ramp, i as f32 / (POINTS - 1) as f32).map(|v| v / 255.0))
        });
        let mut all = ramps.chain(c.stream).chain(c.tint).chain(c.mist);
        let mut out: Uniforms = std::array::from_fn(|_| all.next().map_or(Vec4::ZERO, |[r, g, b]| Vec4::new(r, g, b, 1.0)));
        out[POINTS * RAMPS].w = c.stream_gain;
        out
    }
}

/// Colour of a field value (speed in U, Cp, vorticity times ref_len / U), for
/// legends and plots; identical to what the slices show at full opacity.
pub fn field_color(palette: Palette, f: Field, v: f32, vorticity_range: f32) -> [u8; 3] {
    let c = palette.colors();
    let range = vorticity_range.max(1e-3);
    let rgb = match f {
        Field::Speed => along(c.speed, v * 0.5),
        Field::Cp => along(c.pressure, v / 3.0 + 0.5),
        Field::Vorticity => along(c.amount, v / range),
        Field::StreamVorticity | Field::SpanVorticity => along(c.swirl, v / range * 0.5 + 0.5),
        Field::Helicity => along(c.swirl, v * 0.5 + 0.5),
        Field::Q => along(c.swirl, v / (0.25 * range * range) * 0.5 + 0.5),
    };
    rgb.map(|c| c.round() as u8)
}

/// Colour of a friction coefficient, below zero where it points against the wind, on a scale that
/// ends at `end`. What the bodies show with `BodyColor::Friction`.
pub fn friction_color(palette: Palette, cf: f32, end: f32) -> [u8; 3] {
    along(palette.colors().friction, cf / end.max(1e-9) * 0.5 + 0.5).map(|c| c.round() as u8)
}

/// Colour of a local catch efficiency, 0..1: the friction scale from its middle up.
pub fn catch_color(palette: Palette, beta: f32) -> [u8; 3] {
    along(palette.colors().friction, 0.5 + 0.5 * beta.clamp(0.0, 1.0)).map(|c| c.round() as u8)
}

/// Value range shown by `field_color`.
pub fn field_range(f: Field, vorticity_range: f32) -> [f32; 2] {
    match f {
        Field::Speed => [0.0, 2.0],
        Field::Cp => [-1.5, 1.5],
        Field::Vorticity => [0.0, vorticity_range],
        Field::StreamVorticity | Field::SpanVorticity => [-vorticity_range, vorticity_range],
        Field::Helicity => [-1.0, 1.0],
        // A solid rotation has the vorticity w and Q = w^2 / 4.
        Field::Q => [-0.25, 0.25].map(|k| k * vorticity_range * vorticity_range),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIGNED: [Field; 5] = [Field::Cp, Field::StreamVorticity, Field::SpanVorticity, Field::Helicity, Field::Q];

    /// Lightness and the two colour axes of OKLab.
    fn oklab(c: [u8; 3]) -> [f32; 3] {
        lab(c.map(|v| (f32::from(v) / 255.0 + 0.055) / 1.055).map(|v| if v < 0.0901 { (v * 1.055 - 0.055) / 12.92 } else { v.powf(2.4) }))
    }

    fn lab([r, g, b]: [f32; 3]) -> [f32; 3] {
        let l = (0.412_221_46 * r + 0.536_332_55 * g + 0.051_445_995 * b).cbrt();
        let m = (0.211_903_5 * r + 0.680_699_5 * g + 0.107_396_96 * b).cbrt();
        let s = (0.088_302_46 * r + 0.281_718_85 * g + 0.629_978_7 * b).cbrt();
        [
            0.210_454_26 * l + 0.793_617_8 * m - 0.004_072_047 * s,
            1.977_998_5 * l - 2.428_592_2 * m + 0.450_593_7 * s,
            0.025_904_037 * l + 0.782_771_77 * m - 0.808_675_77 * s,
        ]
    }

    fn apart(a: [f32; 3], b: [f32; 3]) -> f32 {
        a.iter().zip(b).map(|(a, b)| (a - b).powi(2)).sum::<f32>().sqrt()
    }

    #[test]
    fn the_classic_colours_are_those_of_the_original() {
        let color = |f, v| field_color(Palette::Classic, f, v, 8.0);
        assert_eq!(color(Field::Speed, 0.0), [0x05, 0x10, 0x40]);
        assert_eq!(color(Field::Speed, 1.0), [0x20, 0xc0, 0xa0]);
        assert_eq!(color(Field::Speed, 9.0), [0xff, 0x30, 0x20]);
        assert_eq!(color(Field::Cp, -1.5), [0x20, 0x6c, 0xff]);
        assert_eq!(color(Field::SpanVorticity, 8.0), [0xff, 0x60, 0x30]);
        assert_eq!(color(Field::Vorticity, 0.0), color(Field::SpanVorticity, 0.0));
    }

    #[test]
    fn shaders_and_legends_show_the_same() {
        for palette in Palette::ALL {
            let u = palette.uniforms();
            for (k, f, low, high) in [
                (0, Field::Speed, 0.0, 2.0),
                (1, Field::Cp, -1.5, 1.5),
                (2, Field::SpanVorticity, -8.0, 8.0),
                (3, Field::Vorticity, 0.0, 8.0),
                (2, Field::Helicity, -1.0, 1.0),
                (2, Field::Q, -16.0, 16.0),
            ] {
                assert_eq!(field_range(f, 8.0), [low, high]);
                for i in 0..=200 {
                    // As `ramp` in common.wgsl.
                    let t = i as f32 / 200.0;
                    let x = t * 8.0;
                    let j = (x as usize).min(7);
                    let shown = u[k * POINTS + j].lerp(u[k * POINTS + j + 1], x - j as f32) * 255.0;
                    let legend = field_color(palette, f, low + (high - low) * t, 8.0);
                    for c in 0..3 {
                        assert!((shown[c] - f32::from(legend[c])).abs() < 0.51, "{palette:?} {f:?} {t}");
                    }
                }
            }
        }
    }

    #[test]
    fn friction_rises_from_grey_and_turns_blue_against_the_wind() {
        for palette in Palette::ALL {
            let at = |v: f32| oklab(friction_color(palette, v, 0.01));
            let u = palette.uniforms();
            for i in 0..=8 {
                let shown = u[4 * POINTS + i] * 255.0;
                let legend = friction_color(palette, (i as f32 / 4.0 - 1.0) * 0.01, 0.01);
                assert!((0..3).all(|c| (shown[c] - f32::from(legend[c])).abs() < 0.51), "{palette:?} {i}");
            }
            let light: Vec<f32> = (0..=8).map(|i| at(i as f32 * 0.00125)[0]).collect();
            println!("{palette:?} {light:.2?}");
            assert!(light.windows(2).all(|w| w[1] > w[0] + 0.03), "{palette:?} {light:?}");
            for i in 1..=8 {
                assert!(at(i as f32 * -0.00125)[2] < -0.02 && at(i as f32 * 0.00125)[2] > 0.0, "{palette:?} {i}");
            }
        }
    }

    #[test]
    fn signed_values_are_centred_on_zero() {
        for palette in Palette::ALL {
            for f in SIGNED {
                let end = field_range(f, 8.0)[1];
                let at = |v: f32| oklab(field_color(palette, f, v * end, 8.0));
                let grey = at(0.0);
                assert!(grey[1].hypot(grey[2]) < 0.03, "{palette:?} {f:?}: zero has a colour");
                for i in 1..=10 {
                    let v = i as f32 / 10.0;
                    let (low, high) = (at(-v), at(v));
                    assert!(low[2] < grey[2] - 0.005 && high[2] > grey[2] + 0.005, "{palette:?} {f:?} {v}: blue below, warm above");
                }
            }
        }
    }

    #[test]
    fn the_uniform_palette_has_even_steps() {
        let steps = |f: Field, from: f32, to: f32| -> Vec<f32> {
            let at = |i: i32| oklab(field_color(Palette::Uniform, f, from + (to - from) * i as f32 / 8.0, 8.0));
            (0..8).map(|i| at(i + 1)[0] - at(i)[0]).collect()
        };
        for (f, from, to) in [(Field::Speed, 0.0, 2.0), (Field::Vorticity, 0.0, 8.0), (Field::Cp, -1.5, 0.0), (Field::Cp, 1.5, 0.0), (Field::SpanVorticity, 0.0, 8.0), (Field::SpanVorticity, 0.0, -8.0)] {
            let s = steps(f, from, to);
            let (least, most) = s.iter().fold((f32::MAX, f32::MIN), |(a, b), v| (a.min(*v), b.max(*v)));
            assert!(least > 0.03 && most < 2.2 * least, "{f:?} from {from}: {s:?}");
        }
        // Both signs are equally strong.
        for i in 1..=8 {
            for (f, end) in [(Field::Cp, 1.5), (Field::SpanVorticity, 8.0)] {
                let l = |v: f32| oklab(field_color(Palette::Uniform, f, v, 8.0))[0];
                let v = end * i as f32 / 8.0;
                assert!((l(v) - l(-v)).abs() < 0.035, "{f:?} {v}: {} {}", l(v), l(-v));
            }
        }
    }

    #[test]
    fn colour_blind_people_can_tell_the_signs() {
        // Machado, Oliveira and Fernandes 2009, complete loss of the red and of the green cones.
        let red = [[0.152286, 1.052583, -0.204868], [0.114503, 0.786281, 0.099216], [-0.003882, -0.048116, 1.051998]];
        let green = [[0.367322, 0.860646, -0.227968], [0.280085, 0.672501, 0.047413], [-0.011820, 0.042940, 0.968881]];
        for m in [red, green] {
            let seen = |c: [f32; 3]| lab(m.map(|r| (r[0] * c[0] + r[1] * c[1] + r[2] * c[2]).clamp(0.0, 1.0)));
            let linear = |c: [u8; 3]| c.map(|v| ((f32::from(v) / 255.0 + 0.055) / 1.055).powf(2.4));
            for v in [0.3, 0.75, 1.5] {
                let [a, b] = [v, -v].map(|v| seen(linear(field_color(Palette::Uniform, Field::Cp, v, 8.0))));
                assert!(apart(a, b) > 0.02 + 0.1 * v, "{v}: {}", apart(a, b));
            }
            let c = Palette::Uniform.colors();
            assert!(apart(seen(c.tint[0]), seen(c.tint[1])) > 0.2);
            assert!(apart(seen(c.stream[1]), seen(c.stream[2])) > 0.2);
        }
    }
}
