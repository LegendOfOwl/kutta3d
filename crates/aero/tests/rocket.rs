//! Theory, limits, and measurements of a finned rocket below the speed of sound.

use k3d_aero::{rocket::*, rotor::Air};
use std::f64::consts::PI;

fn plain(nose: Nose) -> Rocket {
    Rocket { nose, nose_length: 0.25, diameter: 0.05, length: 1.0, tail: None, fins: None, roughness: 2e-5 }
}

fn fins(count: u32) -> Fins {
    Fins { count, root: 0.10, tip: 0.05, span: 0.06, sweep: 0.05, thickness: 0.003, blunt: true, front: 0.9 }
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
    assert!(close(Fins { sweep: 0.0, root: 0.1, tip: 0.1, ..f }.centre(), 0.025, 1e-12));
    let delta = Fins { root: 0.1, tip: 0.0, sweep: 0.1, ..f };
    assert!(close(delta.centre(), 0.1 / 3.0 + 0.25 * (2.0 / 3.0 * 0.1), 1e-12));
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
    let sharp = Rocket { fins: Some(Fins { blunt: false, ..fins(4) }), ..r };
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
    assert!(matches!(r.at(0.81 * air.sound, &air), Err(Problem::TooFast(m)) if close(m, 0.81, 1e-9)));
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
    let f = Fins { count: 4, root: 1.46 * d, tip: 0.93 * d, span: 0.955 * d, sweep: 0.53 * d, thickness: 0.07 * d, blunt: false, front: (length - 0.16 - 1.46) * d };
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
