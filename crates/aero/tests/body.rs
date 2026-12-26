//! Bodies against measurements in the variable-density wind tunnel of the NACA; the reports are named in `body.rs`.

use k3d_aero::{
    body::{Body, Slice},
    wing::{Airplane, Coefficients, Flight, Options, Reference, Station, Surface, vortex_lattice},
};
use std::f64::consts::PI;

/// A body of revolution from its outline (x, radius), nose first, along x.
fn turned(outline: &[(f64, f64)]) -> Body {
    let sum = |f: &dyn Fn((f64, f64), (f64, f64)) -> f64| outline.windows(2).map(|w| f(w[0], w[1])).sum::<f64>();
    Body {
        name: String::new(),
        axis: [1.0, 0.0, 0.0],
        length: outline[outline.len() - 1].0 - outline[0].0,
        diameter: 2.0 * outline.iter().map(|p| p.1).fold(0.0, f64::max),
        wetted: sum(&|a, b| PI * (a.1 + b.1) * (b.0 - a.0).hypot(b.1 - a.1)),
        side: sum(&|a, b| (a.1 + b.1) * (b.0 - a.0)),
        slices: vec![],
    }
}

fn frontal(b: &Body) -> f64 {
    0.25 * PI * b.diameter * b.diameter
}

/// TN 614, table II: a pointed and a blunt one of the six forms, in per cent of the length, and their drag over the
/// frontal area, read from figure 5.
#[test]
fn the_drag_of_the_naca_fuselage_forms() {
    let fine = [
        (-0.18, 0.0), (1.25, 2.075), (2.5, 3.135), (5.0, 4.7), (10.0, 6.725), (20.0, 8.88), (30.0, 9.8), (38.83, 10.0), (50.0, 9.7), (60.0, 8.875),
        (70.0, 7.35), (80.0, 5.145), (85.0, 3.93), (90.0, 2.655), (95.0, 1.34), (97.5, 0.675), (100.0, 0.0),
    ];
    let blunt = [
        (-1.89, 0.0), (0.0, 3.825), (1.25, 4.865), (2.5, 5.67), (5.0, 6.865), (10.0, 8.375), (20.0, 9.62), (30.0, 9.925), (42.0, 10.0), (50.0, 9.97),
        (60.0, 9.76), (70.0, 9.17), (80.0, 7.985), (85.0, 7.07), (90.0, 5.8), (95.0, 3.895), (97.5, 2.455), (100.0, 0.0),
    ];
    let re = [1.35e6, 2.85e6, 5.4e6, 10.7e6, 19.5e6, 26e6];
    for (name, outline, measured) in [
        ("111", &fine[..], [0.0567, 0.0575, 0.0558, 0.0523, 0.0480, 0.0458]),
        ("332", &blunt[..], [0.0770, 0.0732, 0.0692, 0.0648, 0.0602, 0.0578]),
    ] {
        let b = turned(outline);
        for (re, m) in re.into_iter().zip(measured) {
            let c = b.drag_area([1.0, 0.0, 0.0], re, b.length) / frontal(&b);
            println!("{name}, Re {:5.2} M: {c:.4}, measured {m:.4}, {:+.0}%", re * 1e-6, (c / m - 1.0) * 100.0);
            // Below three million a part of the layer was laminar, on the pointed form most.
            let (low, high) = if re < 3e6 { (0.95, 1.28) } else { (0.90, 1.05) };
            assert!((low..high).contains(&(c / m)), "{name} {re}: {c} {m}");
        }
    }
}

/// TR 540, table II: the round fuselage alone, over the area of the wing, 150 square inches. The wing of 5 inches
/// chord was at Re 3.1 million.
#[test]
fn the_round_fuselage_at_an_angle() {
    let outline = [
        (-0.156, 0.0), (0.0, 0.772), (0.25, 1.242), (0.5, 1.572), (1.0, 2.044), (2.0, 2.65), (4.0, 3.238), (6.0, 3.41), (8.0, 3.44), (10.0, 3.406),
        (12.0, 3.268), (14.0, 2.99), (16.0, 2.516), (17.0, 2.17), (18.0, 1.698), (19.0, 1.0), (19.5, 0.548), (20.0, 0.0),
    ]
    .map(|(x, d)| (x, 0.5 * d));
    let b = turned(&outline);
    for (angle, measured) in [(0.0f64, 0.0041), (4.0, 0.0042), (8.0, 0.0049), (12.0, 0.0062), (16.0, 0.0085)] {
        let (sin, cos) = angle.to_radians().sin_cos();
        let c = b.drag_area([cos, sin, 0.0], 3.1e6, 5.0) / 150.0;
        println!("{angle:4.0} deg: {c:.4}, measured {measured:.4}");
        assert!((c - measured).abs() < 0.15 * measured, "{angle}: {c}");
    }
}

/// Diameters of the round fuselage of TR 540, inches, table and figure 2.
const ROUND: [(f64, f64); 18] = [
    (-0.156, 0.0), (0.0, 0.772), (0.25, 1.242), (0.5, 1.572), (1.0, 2.044), (2.0, 2.65), (4.0, 3.238), (6.0, 3.41), (8.0, 3.44), (10.0, 3.406),
    (12.0, 3.268), (14.0, 2.99), (16.0, 2.516), (17.0, 2.17), (18.0, 1.698), (19.0, 1.0), (19.5, 0.548), (20.0, 0.0),
];

/// With slices, its quarter point at x = 0.
fn fuselage(above: f64) -> Body {
    let mut b = turned(&ROUND.map(|(x, d)| (x, 0.5 * d)));
    let width = |x: f64| {
        let i = ROUND.partition_point(|p| p.0 < x).clamp(1, ROUND.len() - 1);
        let ((a, u), (b, v)) = (ROUND[i - 1], ROUND[i]);
        u + (v - u) * (x - a) / (b - a)
    };
    b.slices = (0..=40).map(|i| -0.156 + 20.156 * f64::from(i) / 40.0).map(|x| Slice { at: [x - 5.0, above, 0.0], area: 0.25 * PI * width(x).powi(2) }).collect();
    b
}

fn plane(wing: bool, at: f64, above: f64) -> Airplane {
    // The rectangular wing of 5 by 30 inches, with its quarter point this far ahead of that of the fuselage.
    let far = |z: f64, eta: f64| Station::new([-at - 1.25, 0.0, z], 5.0, 0.0, eta);
    let tiny = |z: f64, eta: f64| Station::new([500.0, 500.0, z], 1e-3, 0.0, eta);
    let stations = if wing { vec![far(0.0, 0.0), far(15.0, 1.0)] } else { vec![tiny(0.0, 0.0), tiny(1e-3, 1.0)] };
    Airplane {
        surfaces: vec![Surface { stations, symmetric: true, ..Default::default() }],
        reference: Reference { area: 150.0, chord: 5.0, span: 30.0, point: [if wing { -at } else { 0.0 }, 0.0, 0.0] },
        mass: None,
        bodies: vec![fuselage(above)],
    }
}

fn coefficients(p: &Airplane, alpha: f64) -> Coefficients {
    vortex_lattice(p, &[], &Flight::at(alpha), &Options::default()).unwrap().coef
}

/// TR 540, table II.
#[test]
fn the_moment_of_the_round_fuselage() {
    for (angle, lift, moment) in [(4.0, 0.001, 0.016), (8.0, 0.005, 0.028), (12.0, 0.011, 0.035), (16.0, 0.019, 0.038)] {
        let c = coefficients(&plane(false, 0.0, 0.0), angle);
        println!("{angle:4.0} deg: CL {:.4}, measured {lift:.3}; Cm {:.4}, measured {moment:.3}", c.cl, c.cm);
        assert!((c.cl - lift).abs() < 0.002);
        // Behind the thickest place the real flow lets go of the body and pulls less: the calculated moment is the larger one.
        let limit = if angle <= 8.0 { 1.35 } else { 1.75 };
        assert!((1.0..limit).contains(&(c.cm / moment)));
    }
}

/// TR 540, table V: how far the aerodynamic centre lies ahead of the quarter chord, for the wing alone and through the fuselage
/// at five places.
#[test]
fn a_fuselage_moves_the_neutral_point_forward() {
    let centre = |p: &Airplane| {
        let [a, b] = [0.0, 4.0].map(|alpha| coefficients(p, alpha));
        ((b.cm - a.cm) / (b.cl - a.cl), (b.cl - a.cl) / 4.0)
    };
    let mut bare = plane(true, 0.0, 0.0);
    bare.bodies.clear();
    let alone = centre(&bare).0;
    for (at, measured) in [(0.64, 0.012), (0.25, 0.025), (0.0, 0.040), (-0.25, 0.054), (-0.75, 0.067)] {
        let (n, slope) = centre(&plane(true, 5.0 * at, 0.0));
        println!("wing {at:+.2} chords ahead: shift {:.3}, measured {:.3}; slope {slope:.4}", n - alone, measured - 0.010);
        // Too much where the wing sits at the nose, which is the careful side.
        assert!((-0.002..0.025).contains(&(n - alone - (measured - 0.010))));
    }
}
