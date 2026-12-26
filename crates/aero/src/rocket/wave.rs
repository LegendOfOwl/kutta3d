//! Pressure drag of noses and boat tails faster than sound, over the frontal area of the body. Tables, because an answer has to
//! come in microseconds. They were taken from the live flow of `k3d_gas` (`crates/gas/tests/waves.rs`), which gives
//! cones their exact drag within 2 per cent; the cones here are the exact answer itself wherever the shock touches the tip.

use super::Nose;
use crate::performance::smooth;

const MACHS: [f64; 6] = [1.2, 1.5, 2.0, 3.0, 4.0, 5.0];
/// Length over diameter.
const LONG: [f64; 7] = [1.0, 1.5, 2.0, 3.0, 4.5, 7.0, 10.0];

const CONE: [[f64; 6]; 7] = [
    [0.6103, 0.6381, 0.5245, 0.4658, 0.4458, 0.4363],
    [0.4687, 0.3376, 0.2843, 0.2468, 0.2320, 0.2245],
    [0.2736, 0.2153, 0.1814, 0.1546, 0.1430, 0.1368],
    [0.1387, 0.1132, 0.0955, 0.0798, 0.0723, 0.0679],
    [0.0705, 0.0588, 0.0500, 0.0415, 0.0370, 0.0342],
    [0.0334, 0.0283, 0.0244, 0.0204, 0.0181, 0.0166],
    [0.0181, 0.0156, 0.0135, 0.0114, 0.0102, 0.0093],
];
const OGIVE: [[f64; 6]; 7] = [
    [0.4023, 0.4874, 0.5195, 0.5096, 0.4930, 0.4825],
    [0.2846, 0.3201, 0.3117, 0.2875, 0.2722, 0.2623],
    [0.2044, 0.2110, 0.1985, 0.1813, 0.1706, 0.1632],
    [0.1101, 0.1064, 0.0996, 0.0911, 0.0857, 0.0818],
    [0.0531, 0.0512, 0.0484, 0.0447, 0.0421, 0.0402],
    [0.0229, 0.0223, 0.0215, 0.0201, 0.0191, 0.0183],
    [0.0113, 0.0113, 0.0110, 0.0104, 0.0100, 0.0096],
];
const ELLIPSE: [[f64; 6]; 7] = [
    [0.3659, 0.4595, 0.5130, 0.5314, 0.5316, 0.5300],
    [0.2607, 0.3223, 0.3527, 0.3582, 0.3555, 0.3527],
    [0.1952, 0.2401, 0.2594, 0.2609, 0.2578, 0.2551],
    [0.1237, 0.1491, 0.1588, 0.1578, 0.1543, 0.1514],
    [0.0739, 0.0862, 0.0912, 0.0897, 0.0864, 0.0837],
    [0.0391, 0.0458, 0.0477, 0.0450, 0.0423, 0.0405],
    [0.0229, 0.0264, 0.0261, 0.0242, 0.0228, 0.0218],
];

/// Angles of the tail cone from the axis, degrees; diameter of the base over that of the body.
const STEEP: [f64; 4] = [3.0, 6.0, 10.0, 15.0];
const NARROW: [f64; 3] = [0.8, 0.6, 0.4];
const TAIL: [[[f64; 6]; 3]; 4] = [
    [
        [0.0217, 0.0169, 0.0129, 0.0089, 0.0068, 0.0054],
        [0.0235, 0.0195, 0.0161, 0.0122, 0.0098, 0.0082],
        [0.0250, 0.0195, 0.0162, 0.0125, 0.0102, 0.0086],
    ],
    [
        [0.0588, 0.0423, 0.0298, 0.0187, 0.0133, 0.0101],
        [0.0712, 0.0558, 0.0425, 0.0289, 0.0215, 0.0168],
        [0.0687, 0.0563, 0.0449, 0.0324, 0.0251, 0.0201],
    ],
    [
        [0.1080, 0.0747, 0.0499, 0.0291, 0.0195, 0.0140],
        [0.1447, 0.1099, 0.0779, 0.0482, 0.0335, 0.0246],
        [0.1461, 0.1181, 0.0881, 0.0576, 0.0413, 0.0310],
    ],
    [
        [0.1601, 0.1091, 0.0700, 0.0381, 0.0241, 0.0165],
        [0.2328, 0.1732, 0.1161, 0.0662, 0.0431, 0.0300],
        [0.2474, 0.1979, 0.1385, 0.0826, 0.0551, 0.0390],
    ],
];

/// At a Mach number between those of a row, along the logarithm.
fn at_mach(row: &[f64; 6], mach: f64) -> f64 {
    let points: [(f64, f64); 6] = std::array::from_fn(|i| (MACHS[i].ln(), row[i]));
    smooth(&points, mach.ln().clamp(points[0].0, points[5].0)).unwrap_or(row[0])
}

/// The place of `x` in an ascending or descending list: the point before it and the share of the way to the next.
fn place(list: &[f64], x: f64) -> (usize, f64) {
    let up = list[1] > list[0];
    let i = list.iter().take_while(|v| if up { **v < x } else { **v > x }).count().clamp(1, list.len() - 1) - 1;
    (i, ((x - list[i]) / (list[i + 1] - list[i])).clamp(0.0, 1.0))
}

/// Of a nose this many diameters long. Below Mach 1.2 the value there.
pub(super) fn nose(shape: Nose, slender: f64, mach: f64) -> f64 {
    let table = match shape {
        Nose::Cone => &CONE,
        Nose::Ogive => &OGIVE,
        Nose::Ellipse => &ELLIPSE,
    };
    // Nearly a power of the length, so straight in the logarithms.
    let (i, t) = place(&LONG.map(f64::ln), slender.ln());
    let [a, b] = [i, i + 1].map(|i| at_mach(&table[i], mach).ln());
    (a + t * (b - a)).exp()
}

/// Of a cone that narrows the body to its base, as long as the flow follows it: steeper ones count as the steepest here.
/// Below Mach 1.2 the value there.
pub(super) fn tail(angle: f64, narrow: f64, mach: f64) -> f64 {
    let at = |i: usize| {
        // Nothing narrows, nothing pushes.
        let curve = [0.0, 1.0, 2.0, 3.0].map(|k| if k == 0.0 { 0.0 } else { at_mach(&TAIL[i][k as usize - 1], mach) });
        let (j, t) = place(&[1.0, NARROW[0], NARROW[1], NARROW[2]], narrow);
        curve[j] + t * (curve[j + 1] - curve[j])
    };
    if angle < STEEP[0] {
        return at(0) * (angle / STEEP[0]).max(0.0);
    }
    let (i, t) = place(&STEEP, angle);
    at(i) + t * (at(i + 1) - at(i))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::supersonic::{cone, pressure_coefficient};

    #[test]
    fn cones_are_exact_where_the_shock_touches() {
        let mut held = 0;
        for (long, row) in LONG.into_iter().zip(CONE) {
            for (mach, value) in MACHS.into_iter().zip(row) {
                if let Some(c) = cone(mach, (0.5 / long).atan().to_degrees()) {
                    assert!((pressure_coefficient(c.pressure, mach) - value).abs() < 1e-4, "{long} {mach}");
                    held += 1;
                }
            }
        }
        assert_eq!(held, 41);
        // Between the points as well.
        for (long, mach) in [(2.5, 1.35), (3.7, 1.7), (5.5, 2.4), (8.0, 4.5)] {
            let exact = pressure_coefficient(cone(mach, (0.5f64 / long).atan().to_degrees()).unwrap().pressure, mach);
            let here = nose(Nose::Cone, long, mach);
            assert!((here / exact - 1.0).abs() < 0.03, "{long} {mach}: {here} {exact}");
        }
    }

    #[test]
    fn longer_noses_and_gentler_tails_drag_less() {
        for shape in [Nose::Cone, Nose::Ogive, Nose::Ellipse] {
            for mach in [0.9, 1.2, 1.7, 2.5, 5.0, 9.0] {
                let all: Vec<f64> = (0..60).map(|i| nose(shape, 0.5 + 0.2 * f64::from(i), mach)).collect();
                assert!(all.windows(2).all(|w| w[1] <= w[0] && w[1] > 0.0), "{shape:?} {mach}");
            }
        }
        for mach in [1.2, 2.0, 4.0] {
            assert!(tail(0.0, 0.5, mach) == 0.0 && tail(8.0, 1.0, mach) == 0.0);
            assert!((1..15).all(|a| tail(f64::from(a), 0.7, mach) < tail(f64::from(a + 1), 0.7, mach)));
            assert!(tail(8.0, 0.5, mach) > tail(8.0, 0.8, mach));
        }
    }
}
