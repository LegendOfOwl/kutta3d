//! Theory, limits, and measurements of a finned rocket below and above the speed of sound.

use k3d_aero::{rocket::*, rotor::Air};
use std::f64::consts::PI;

fn plain(nose: Nose) -> Rocket {
    Rocket { nose, nose_length: 0.25, diameter: 0.05, length: 1.0, tail: None, fins: None, roughness: 2e-5 }
}

fn fins(count: u32) -> Fins {
    Fins { count, root: 0.10, tip: 0.05, span: 0.06, sweep: 0.05, thickness: 0.003, edges: Edges::Sheet, front: 0.9 }
}

fn finned(count: u32) -> Rocket {
    Rocket { fins: Some(fins(count)), ..plain(Nose::Ogive) }
}

fn slow(r: &Rocket) -> State {
    r.at(50.0, &Air::default()).unwrap()
}

fn close(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance
}

#[test]
fn a_nose_alone() {
    // [1]: slope 2; centre at 2/3 of a cone, 0.466 of an ogive. Half an ellipsoid has 2/3 of the volume of its cylinder: 1/3.
    for (nose, x) in [(Nose::Cone, 2.0 / 3.0), (Nose::Ogive, 0.466), (Nose::Ellipse, 1.0 / 3.0)] {
        let s = slow(&plain(nose));
        assert!(close(s.lift.slope, 2.0, 1e-12) && close(s.lift.centre / 0.25, x, 2e-3), "{nose:?} {}", s.lift.centre / 0.25);
    }
    // The table for ogives that the same report prints: centre over the diameter for a fineness of 1, 2 and 10.
    for (f, x) in [(1.0, 0.430), (2.0, 0.914), (10.0, 4.663)] {
        let r = Rocket { nose_length: f * 0.05, ..plain(Nose::Ogive) };
        assert!(close(slow(&r).lift.centre / 0.05, x, 2e-3), "{f}: {}", slow(&r).lift.centre / 0.05);
    }
}

#[test]
fn a_tail_cone_pulls_forward() {
    let d = 0.05;
    let r = Rocket { tail: Some(Tail { length: 0.08, diameter: 0.03 }), ..plain(Nose::Cone) };
    let tail = *slow(&r).lift.shares().find(|s| s.part == Part::Tail).unwrap();
    assert!(close(tail.slope, 2.0 * (0.36 - 1.0), 1e-12));
    // The centre from the volume, [1] equation 29, against its closed form.
    let volume = PI * 0.08 / 12.0 * (d * d + d * 0.03 + 0.03 * 0.03);
    let [front, back] = [d, 0.03].map(|d| PI * d * d / 4.0);
    assert!(close(tail.x, 0.92 + (0.08 * back - volume) / (back - front), 1e-9));
    // One that does not narrow is none.
    let r = Rocket { tail: Some(Tail { length: 0.08, diameter: d }), ..finned(4) };
    assert!(close(slow(&r).lift.centre, slow(&finned(4)).lift.centre, 1e-12));
    assert!(close(slow(&r).drag.total(), slow(&finned(4)).drag.total(), 1e-9));
}

#[test]
fn fins_reach_the_limits_of_theory() {
    let area = 0.25 * PI * 0.05 * 0.05;
    // Four fins as [1] writes them, equation 58.
    let f = fins(4);
    let middle = f.span.hypot(f.sweep + 0.5 * (f.tip - f.root));
    let expected = 16.0 * (f.span / 0.05_f64).powi(2) / (1.0 + (1.0 + (2.0 * middle / (f.root + f.tip)).powi(2)).sqrt());
    assert!(close(f.slope(area, 0.0), expected, 1e-9 * expected));
    // Very long ones: 2 pi per area. Very short ones: pi / 2 times the aspect ratio. Two of four work.
    let long = Fins { root: 0.01, tip: 0.01, sweep: 0.0, span: 100.0, ..f };
    assert!(close(long.slope(area, 0.0) / (2.0 * long.area() / area), 2.0 * PI, 0.01));
    let short = Fins { root: 1.0, tip: 1.0, sweep: 0.0, span: 1e-3, ..f };
    let aspect = 2.0 * 1e-6 / short.area();
    assert!(close(short.slope(area, 0.0) / (2.0 * short.area() / area) / aspect, 0.5 * PI, 1e-3));
    // Prandtl's rule for the long ones, none for the short ones.
    assert!(close(long.slope(area, 0.6) / long.slope(area, 0.0), 1.25, 2e-3) && close(short.slope(area, 0.6) / short.slope(area, 0.0), 1.0, 1e-4));
    // Without a body there is nothing to add; the gain never exceeds two.
    assert!(close(f.interference(1e-9), 1.0, 1e-6) && f.interference(1e3) < 2.0);
    // A rectangle carries at its quarter chord, a triangle with a straight back at 2/3 of its sweep... of the mean chord.
    assert!(close(Fins { sweep: 0.0, root: 0.1, tip: 0.1, ..f }.centre(0.3), 0.025, 1e-12));
    let delta = Fins { root: 0.1, tip: 0.0, sweep: 0.1, ..f };
    assert!(close(delta.centre(0.3), 0.1 / 3.0 + 0.25 * (2.0 / 3.0 * 0.1), 1e-12));
}

/// Linear theory has exact answers for both, over the area and per radian: a rectangle whose tips do not reach each other,
/// 4 / beta (1 - 1 / (2 beta A)), carrying at (x - 2/3) / (2x - 1) of its chord; and a triangle with slower-than-sound edges,
/// 2 pi m / E(sqrt(1 - m2)) / beta, m = beta A / 4, carrying at two thirds of its root.
#[test]
fn fins_faster_than_sound() {
    let area = 0.25 * PI * 0.05 * 0.05;
    let per_area = |f: &Fins, mach: f64| f.slope(area, mach) * area / (2.0 * f.area());
    // Complete elliptic integral of the second kind.
    let elliptic = |k: f64| (0..2000).map(|i| (1.0 - (k * ((i as f64 + 0.5) * PI / 4000.0).sin()).powi(2)).sqrt()).sum::<f64>() * PI / 4000.0;
    for mach in [1.2, 1.5, 2.0, 3.0, 5.0] {
        let beta = (mach * mach - 1.0_f64).sqrt();
        for span in [0.05, 0.1, 0.2] {
            let f = Fins { root: 0.1, tip: 0.1, sweep: 0.0, span, ..fins(4) };
            let x = beta * 2.0 * span / 0.1;
            if x > 1.0 {
                let exact = 4.0 / beta * (1.0 - 0.5 / x);
                assert!(close(per_area(&f, mach) / exact, 1.0, 1e-9), "rectangle {mach} {span}: {} {exact}", per_area(&f, mach));
                assert!(close(f.centre(mach) / 0.1, (x - 2.0 / 3.0) / (2.0 * x - 1.0), 1e-9));
            }
            let f = Fins { root: 0.1, tip: 0.0, sweep: 0.1, span, ..fins(4) };
            let m = beta * span / 0.1;
            if m < 1.0 {
                let exact = 2.0 * PI * m / elliptic((1.0 - m * m).sqrt()) / beta;
                assert!(close(per_area(&f, mach) / exact, 1.0, 1e-3), "triangle {mach} {span}: {} {exact}", per_area(&f, mach));
                assert!(mach < (1.0 + 0.25 * (0.1 / span).powi(2)).sqrt() || close(f.centre(mach), 0.2 / 3.0, 1e-9));
            }
        }
    }
    // Lift and its place pass the speed of sound without a step.
    let f = fins(4);
    for (a, b) in [(0.799999, 0.800001), (0.999999, 1.000001)] {
        assert!(close(f.slope(area, a) / f.slope(area, b), 1.0, 3e-3) && close(f.centre(a), f.centre(b), 1e-6));
    }
}

/// Every part of the drag is continuous over the Mach number and finite, for all noses and edges.
#[test]
fn the_drag_has_no_steps() {
    let air = Air::default();
    for nose in [Nose::Cone, Nose::Ogive, Nose::Ellipse] {
        for edges in [Edges::Sheet, Edges::Sharp, Edges::Wedge] {
            for sweep in [0.0, 0.05, 0.2] {
                let r = Rocket { nose, tail: Some(Tail { length: 0.05, diameter: 0.035 }), fins: Some(Fins { edges, sweep, front: 0.85, ..fins(4) }), ..plain(nose) };
                let all: Vec<Drag> = (1..5000).map(|i| r.at(f64::from(i) * 1e-3 * air.sound, &air).unwrap().drag).collect();
                for (i, w) in all.windows(2).enumerate() {
                    let parts = |d: &Drag| [d.body_friction, d.fin_friction, d.nose, d.tail, d.fins, d.base];
                    let ok = i < 20 || parts(&w[0]).iter().zip(parts(&w[1])).all(|(a, b)| (a - b).abs() < 0.012 && b >= -1e-9 && b.is_finite());
                    assert!(ok, "{nose:?} {edges:?} {sweep} near Mach {}: {:?} {:?}", 1e-3 * i as f64, w[0], w[1]);
                }
            }
        }
    }
}

#[test]
fn size_and_sign_do_not_matter() {
    let a = finned(4);
    let k = 7.0;
    let f = a.fins.unwrap();
    let b = Rocket {
        nose_length: k * a.nose_length,
        diameter: k * a.diameter,
        length: k * a.length,
        roughness: k * a.roughness,
        fins: Some(Fins { root: k * f.root, tip: k * f.tip, span: k * f.span, sweep: k * f.sweep, thickness: k * f.thickness, front: k * f.front, ..f }),
        ..a
    };
    let air = Air::default();
    // The same Reynolds and Mach number.
    let thick = Air { nu: k * air.nu, ..air };
    let (s, t) = (a.at(60.0, &air).unwrap(), b.at(60.0, &thick).unwrap());
    assert!(close(s.lift.slope, t.lift.slope, 1e-9) && close(k * s.lift.centre, t.lift.centre, 1e-9) && close(s.drag.total(), t.drag.total(), 1e-9));
    let (up, down) = (s.lift.at(7.0).unwrap(), s.lift.at(-7.0).unwrap());
    assert!(up.0 > 0.0 && up.0 == -down.0 && up.1 == down.1);
    // The limit at zero angle is met without a step.
    assert!(close(s.lift.at(1e-4).unwrap().1, s.lift.centre, 1e-5) && s.lift.at(0.0) == Some((0.0, s.lift.centre)));
}

#[test]
fn the_body_lifts_at_larger_angles() {
    let r = finned(4);
    let lift = slow(&r).lift;
    let (cn, x) = lift.at(10.0).unwrap();
    assert!(cn > 1.05 * lift.slope * 10f64.to_radians());
    // It acts ahead of the fins, so the margin shrinks.
    assert!(x < lift.centre - 0.2 * r.diameter);
    let margins: Vec<f64> = (0..=10).map(|a| lift.margin(0.7, r.diameter, f64::from(a)).unwrap()).collect();
    assert!(margins.windows(2).all(|m| m[1] < m[0]));
    assert!(lift.at(10.1).is_none() && lift.at(f64::NAN).is_none());
}

#[test]
fn more_fins_carry_more() {
    let slope = |n| slow(&finned(n)).lift.slope;
    let set = |n| slow(&finned(n)).lift.shares().find(|s| s.part == Part::Fins).unwrap().slope;
    assert!((3..6).all(|n| slope(n) < slope(n + 1)));
    assert!(close(set(4) / set(3), 4.0 / 3.0, 1e-9));
    assert!(set(6) < 2.0 * set(3) && set(6) > 1.5 * set(3));
}

#[test]
fn drag_adds_up_and_answers() {
    let s = slow(&finned(4)).drag;
    assert!([s.body_friction, s.fin_friction, s.nose, s.fins, s.base].iter().all(|c| *c > 0.0));
    assert!(close(s.total(), s.friction() + s.nose + s.fins + s.base, 1e-15));
    // Friction of a plate: Schoenherr's 0.00441 at a million, 0.00293 at ten millions ([2], figure 4-1 and equation 4-4 within 2 %).
    for re in [1e6_f64, 1e7] {
        let c = friction(re, 0.0, 0.0);
        assert!(((re * c).log10() * c.sqrt() / 0.242 - 1.0).abs() < 0.02, "{re} {c}");
    }
    let r = finned(4);
    let drag = |r: &Rocket| slow(r).drag;
    assert!(drag(&Rocket { roughness: 2e-4, ..r }).friction() > s.friction());
    assert!(drag(&Rocket { tail: Some(Tail { length: 0.08, diameter: 0.035 }), ..r }).base < 0.5 * s.base);
    let sharp = Rocket { fins: Some(Fins { edges: Edges::Sharp, ..fins(4) }), ..r };
    assert!(drag(&sharp).fins < 0.3 * s.fins);
    assert!(drag(&plain(Nose::Ogive)).fins == 0.0 && drag(&plain(Nose::Ogive)).fin_friction == 0.0);
    // Smooth in the speed, finite up to the end, and nothing beyond.
    let air = Air::default();
    let curve: Vec<Drag> = (1..=80).map(|i| r.at(0.01 * f64::from(i) * air.sound * 0.9999, &air).unwrap().drag).collect();
    assert!(curve.windows(2).all(|c| (c[1].total() / c[0].total() - 1.0).abs() < 0.2) && curve.iter().all(|c| c.total().is_finite()));
    assert!(curve[79].nose > curve[40].nose && curve[79].base > curve[40].base);
}

#[test]
fn it_says_where_it_ends() {
    let (air, r) = (Air::default(), finned(4));
    assert!(matches!(r.at(5.1 * air.sound, &air), Err(Problem::TooFast(m)) if close(m, 5.1, 1e-9)));
    assert!([0.0, -3.0, f64::NAN].iter().all(|v| matches!(r.at(*v, &air), Err(Problem::NoSpeed))));
    let f = fins(4);
    let with = |f: Fins| Rocket { fins: Some(f), ..r }.check();
    assert_eq!(with(Fins { front: 0.95, ..f }), Err(Problem::FinPlace));
    assert_eq!(with(Fins { front: 0.2, ..f }), Err(Problem::FinPlace));
    assert_eq!(with(Fins { count: 2, ..f }), Err(Problem::FinCount));
    assert_eq!(with(Fins { span: 0.0, ..f }), Err(Problem::Size));
    assert_eq!(Rocket { nose_length: 1.1, ..r }.check(), Err(Problem::TooShort));
    assert_eq!(Rocket { diameter: f64::INFINITY, ..r }.check(), Err(Problem::Size));
    assert_eq!(Rocket { tail: Some(Tail { length: 0.05, diameter: 0.06 }), ..r }.check(), Err(Problem::Size));
}

#[test]
fn verdicts() {
    let of = [-0.5, 0.0, 0.5, 1.0, 1.9, 2.5, f64::NAN].map(|c| Verdict::of(c, 0.3));
    use Verdict::*;
    assert_eq!(of, [Unstable, Unstable, Marginal, Stable, Stable, Overstable, Unstable]);
    // Near Mach 0.8 a calibre may be none in truth.
    assert_eq!([0.6, 0.7, 0.8].map(|m| Verdict::of(1.2, m)), [Stable, Marginal, Marginal]);
    assert_eq!(Verdict::of(1.9, 0.8), Stable);
}

// ---- measurements ----

/// The half-scale Arcas of NASA TN D-4013, figure 1: diameter 5.72 cm, fins with a double wedge. Its nose is
/// drawn as an ogive of 4.71 diameters and its tail cone as 15 degrees down to 0.65 diameters.
fn arcas(length: f64, with_fins: bool) -> Rocket {
    let d = 0.0572;
    let cone = 0.5 * (1.0 - 0.65) / 15f64.to_radians().tan();
    let f = Fins { count: 4, root: 1.46 * d, tip: 0.93 * d, span: 0.955 * d, sweep: 0.53 * d, thickness: 0.07 * d, edges: Edges::Sharp, front: (length - 0.16 - 1.46) * d };
    Rocket {
        nose: Nose::Ogive,
        nose_length: 4.71 * d,
        diameter: d,
        length: length * d,
        tail: Some(Tail { length: cone * d, diameter: 0.65 * d }),
        fins: with_fins.then_some(f),
        // A polished model with the layer tripped behind the nose.
        roughness: 5e-7,
    }
}

const SHORT: f64 = 18.20;
const LONG: f64 = 23.77;

/// Reynolds number 9.8 million per metre in all runs.
fn tunnel(r: &Rocket, mach: f64) -> State {
    let air = Air::default();
    let speed = mach * air.sound;
    r.at(speed, &Air { nu: speed / 9.8e6, ..air }).unwrap()
}

#[test]
fn the_arcas_in_the_tunnel() {
    let d = 0.0572;
    println!("centre of pressure, per cent of the length, figures 11 and 12 (angles within 2 degrees)");
    for (length, mach, measured) in [(SHORT, 0.6, 74.7), (SHORT, 0.8, 71.0), (LONG, 0.6, 76.7), (LONG, 0.8, 75.6)] {
        let x = 100.0 * tunnel(&arcas(length, true), mach).lift.centre / (length * d);
        println!("  length {length} d, Mach {mach}: measured {measured}, here {x:.1}, off by {:+.2} calibres", 0.01 * (x - measured) * length);
        // The short one is nearly neutral about its reference within 2 degrees in the tunnel, which no linear theory gives.
        assert!((x - measured).abs() * 0.01 * length < if length == SHORT { 1.2 } else { 0.6 });
    }
    println!("normal force and centre of pressure at Mach 0.6, fins at 0 degrees, read from figures 7 and 9");
    for (length, reference, points) in [(SHORT, 12.75, [(4.05, 0.92, -1.15), (8.1, 2.20, -3.5)]), (LONG, 16.63, [(4.05, 0.87, -1.4), (8.2, 2.20, -4.3)])] {
        let lift = tunnel(&arcas(length, true), 0.6).lift;
        for (angle, cn, cm) in points {
            let (force, x) = lift.at(angle).unwrap();
            let centre = reference - cm / cn;
            println!("  length {length} d, {angle} degrees: CN measured {cn}, here {force:.2}; centre measured {centre:.2} d, here {:.2} d", x / d);
            // On the careful side: the fins gain more with the angle than theory says, so the real centre lies further back.
            assert!((0.75..1.0).contains(&(force / cn)) && (-1.8..0.0).contains(&(x / d - centre)));
        }
    }
    println!("the body alone at Mach 0.6");
    for (length, points) in [(SHORT, [(4.0, 0.15), (8.1, 0.48)]), (LONG, [(4.05, 0.20), (8.2, 0.53)])] {
        for (angle, cn) in points {
            let force = tunnel(&arcas(length, false), 0.6).lift.at(angle).unwrap().0;
            println!("  length {length} d, {angle} degrees: CN measured {cn}, here {force:.2}");
            assert!((force - cn).abs() < 0.15);
        }
    }
    println!("axial force at zero angle without the base, figures 11 and 12");
    for (length, mach, with_fins, measured) in [
        (SHORT, 0.6, false, 0.222),
        (SHORT, 0.6, true, 0.298),
        (SHORT, 0.8, true, 0.332),
        (LONG, 0.6, false, 0.248),
        (LONG, 0.6, true, 0.347),
        (LONG, 0.8, true, 0.372),
    ] {
        let drag = tunnel(&arcas(length, with_fins), mach).drag;
        let c = drag.total() - drag.base;
        println!("  length {length} d, Mach {mach}, fins {with_fins}: measured {measured}, here {c:.3}; base here {:.3}", drag.base);
        assert!((c / measured - 1.0).abs() < 0.35);
    }
}

/// Faster than sound, with figure 4 (chamber pressure), 5, 6 and 7 of NASA TN D-4014. The base of the model carried a sting, so its
/// drag there is taken from the pressure in the chamber (3.175 of 3.734 cm wide) and left out on both sides.
#[test]
fn the_arcas_faster_than_sound() {
    let chamber = (3.734f64 / 3.175).powi(2);
    println!("axial force at zero angle without the base");
    let all = [
        (SHORT, false, [0.347, 0.333, 0.289, 0.240, 0.180, 0.152], [0.006, 0.013, 0.030, 0.028, 0.019, 0.012]),
        (SHORT, true, [0.535, 0.470, 0.382, 0.305, 0.230, 0.200], [0.032, 0.032, 0.036, 0.031, 0.021, 0.014]),
        (LONG, false, [f64::NAN, 0.365, 0.322, 0.262, 0.203, 0.175], [f64::NAN, 0.030, 0.022, 0.021, 0.015, 0.009]),
        (LONG, true, [f64::NAN, 0.505, 0.410, 0.335, 0.258, 0.225], [f64::NAN, 0.039, 0.029, 0.025, 0.019, 0.011]),
    ];
    for (length, with_fins, whole, behind) in all {
        for (i, mach) in [1.5, 1.8, 2.3, 2.96, 3.96, 4.63].into_iter().enumerate().filter(|(i, _)| whole[*i].is_finite()) {
            let measured = whole[i] - behind[i] * chamber;
            let d = tunnel(&arcas(length, with_fins), mach).drag;
            let c = d.total() - d.base;
            println!("  length {length} d, Mach {mach}, fins {with_fins}: measured {measured:.3}, here {c:.3} ({:+.0}%): friction {:.3} {:.3}, nose {:.3}, tail {:.3}, fins {:.3}; base {:.3} / {:.3}", 100.0 * (c / measured - 1.0), d.body_friction, d.fin_friction, d.nose, d.tail, d.fins, d.base, behind[i] * chamber);
            assert!((c / measured - 1.0).abs() < 0.15);
        }
    }
    println!("around the speed of sound, NASA TN D-4013, figures 11 and 12");
    for (length, with_fins, points) in [
        (SHORT, false, [(0.9, 0.262), (0.95, 0.297), (1.0, 0.42), (1.05, 0.435), (1.1, 0.435), (1.2, 0.435)]),
        (SHORT, true, [(0.9, 0.42), (0.95, 0.57), (1.0, 0.688), (1.05, 0.687), (1.1, 0.665), (1.2, 0.595)]),
        (LONG, false, [(0.9, 0.267), (0.95, 0.30), (1.0, 0.37), (1.05, 0.395), (1.1, 0.407), (1.2, 0.42)]),
        (LONG, true, [(0.9, 0.45), (0.95, 0.60), (1.0, 0.725), (1.05, 0.727), (1.1, 0.697), (1.2, 0.622)]),
    ] {
        for (mach, measured) in points {
            let d = tunnel(&arcas(length, with_fins), mach).drag;
            let c = d.total() - d.base;
            println!("  length {length} d, Mach {mach}, fins {with_fins}: measured {measured:.3}, here {c:.3} ({:+.0}%): nose {:.3}, tail {:.3}, fins {:.3}", 100.0 * (c / measured - 1.0), d.nose, d.tail, d.fins);
            assert!((c / measured - 1.0).abs() < if with_fins { 0.24 } else { 0.27 });
        }
    }
    println!("centre of pressure, per cent of the length");
    for (length, points) in [
        (SHORT, vec![(0.9, 71.5), (1.0, 83.5), (1.1, 87.0), (1.2, 85.0), (1.5, 78.3), (2.0, 74.5), (3.0, 66.5), (4.0, 60.5), (4.63, 56.5)]),
        (LONG, vec![(0.9, 76.0), (1.0, 71.5), (1.1, 74.0), (1.2, 82.0), (1.8, 77.3), (2.0, 75.0), (3.0, 66.0), (4.0, 59.5), (4.63, 55.5)]),
    ] {
        for (mach, measured) in points {
            let lift = tunnel(&arcas(length, true), mach).lift;
            let x = 100.0 * lift.centre / (length * 0.0572);
            println!("  length {length} d, Mach {mach}: measured {measured}, here {x:.1}, off by {:+.2} calibres; slope {:.2}", 0.01 * (x - measured) * length, lift.slope);
            // From Mach 1.2 on it lies ahead of the measured one, which is the careful side.
            assert!((-2.0..if mach < 1.2 { 1.9 } else { 0.0 }).contains(&(0.01 * (x - measured) * length)));
        }
    }
}

/// The Basic Finner of table IX and figure 2 of DREV TM-9703: 30 mm across, a cone of 10 degrees, four square fins that are
/// wedges of 8 per cent. In free flight, with its base. The surface is taken as machined steel.
#[test]
#[expect(clippy::approx_constant, reason = "one of the shots flew at Mach 2.718")]
fn the_basic_finner_in_free_flight() {
    let d = 0.03;
    let f = Fins { count: 4, root: d, tip: d, span: d, sweep: 0.0, thickness: 0.08 * d, edges: Edges::Wedge, front: 9.0 * d };
    let r = Rocket { nose: Nose::Cone, nose_length: 2.84 * d, diameter: d, length: 10.0 * d, tail: None, fins: Some(f), roughness: 1.6e-6 };
    let air = Air::default();
    // Mach number, drag, slope of the normal force and of the moment about 5.5 calibres.
    for (mach, cx, cn, cm) in [
        (1.077, 0.863, 18.47, -52.648),
        (1.293, 0.731, 18.27, -50.968),
        (1.832, 0.585, 11.78, -27.976),
        (2.375, 0.484, 10.52, -18.904),
        (2.718, 0.435, 9.01, -15.199),
        (3.147, 0.373, 8.69, -12.456),
        (3.734, 0.309, 8.32, -9.533),
        (4.300, 0.271, 7.74, -7.853),
    ] {
        let s = r.at(mach * air.sound, &air).unwrap();
        let (c, x, centre) = (s.drag.total(), s.lift.centre / d, 5.5 - cm / cn);
        println!("Mach {mach}: CD measured {cx}, here {c:.3} ({:+.0}%); slope {cn}, here {:.2}; centre {centre:.2} d, here {x:.2} d", 100.0 * (c / cx - 1.0), s.lift.slope);
        assert!((-0.16..0.03).contains(&(c / cx - 1.0)) && (-0.25..0.0).contains(&(x - centre)) && (0.75..1.0).contains(&(s.lift.slope / cn)));
    }
}
