//! Sections against exact solutions, textbook values and a few XFLR5 6.61 results.

use k3d_aero::foil::*;
use std::f64::consts::PI;

fn close(a: f64, b: f64, tolerance: f64, what: &str) {
    assert!((a - b).abs() <= tolerance, "{what}: {a} instead of {b} (+- {tolerance})");
}

fn naca(code: &str) -> Foil {
    Foil::naca(code).unwrap()
}

fn at(re: f64) -> Conditions {
    Conditions { re, ..Default::default() }
}

#[test]
fn circle_carries_exact_lift_and_pressure() {
    let n = 200;
    let p: Vec<[f64; 2]> = (0..=n).map(|i| {
        let a = 2.0 * PI * i as f64 / n as f64;
        [0.5 + 0.5 * a.cos(), 0.5 * a.sin()]
    }).collect();
    let foil = Foil::new(&p).unwrap();
    for alpha in [0.0f64, 5.0] {
        let s = inviscid(&foil, alpha, 0.0).unwrap();
        let sin = alpha.to_radians().sin();
        close(s.cl, 4.0 * PI * sin, 0.02, "cl");
        for i in 3..s.x.len() - 3 {
            let t = (s.y[i]).atan2(s.x[i] - 0.5);
            let u = 2.0 * (t - alpha.to_radians()).sin() + 2.0 * sin;
            close(s.speed[i], u, 0.02, "speed");
        }
    }
}

#[test]
fn joukowski_section_matches_the_conformal_map() {
    // Circle through (1, 0) around (-e, h), mapped by z + 1/z; the edge is a cusp.
    let (e, h) = (0.08, 0.06);
    let r = f64::hypot(1.0 + e, h);
    let beta = (h / r).asin();
    let n = 240;
    let map = |t: f64| {
        let (x, y) = (-e + r * t.cos(), h + r * t.sin());
        let q = x * x + y * y;
        [x + x / q, y - y / q]
    };
    let p: Vec<[f64; 2]> = (0..=n).map(|i| map(-beta + 2.0 * PI * i as f64 / n as f64)).collect();
    let foil = Foil::new(&p).unwrap();
    let left = (0..5000).map(|i| map(i as f64 * 2.0 * PI / 5000.0)).fold(0.0f64, |a, p| a.max((p[0] - 2.0).hypot(p[1])));
    for alpha in [0.0f64, 6.0] {
        let exact = 8.0 * PI * r / left * (alpha.to_radians() + beta).sin();
        let s = inviscid(&foil, alpha, 0.0).unwrap();
        close(s.cl, exact, 0.01 * exact, "cl");
    }
}

#[test]
fn textbook_inviscid_values() {
    let slope = inviscid(&naca("0012"), 1.0, 0.0).unwrap().cl / 1f64.to_radians();
    close(slope, 6.9, 0.05, "slope of 0012");
    let (a, b) = (inviscid(&naca("2412"), 0.0, 0.0).unwrap().cl, inviscid(&naca("2412"), 4.0, 0.0).unwrap().cl);
    close(-4.0 * a / (b - a), -2.1, 0.06, "zero lift of 2412");
}

#[test]
fn matches_xflr5_where_layers_stay_attached() {
    // alpha, cl, cd, cm, transition above and below.
    let table: [(&str, f64, [f64; 6]); 4] = [
        ("0012", 1e6, [0.0, 0.0, 0.00540, 0.0, 0.6872, 0.6872]),
        ("0012", 1e6, [5.0, 0.5544, 0.00849, 0.0025, 0.1479, 0.9864]),
        ("0012", 1e6, [10.0, 1.0779, 0.01523, 0.0057, 0.0243, 1.0]),
        ("0012", 1e5, [3.0, 0.4553, 0.01440, -0.0215, 0.6702, 1.0]),
    ];
    for (code, re, [alpha, cl, cd, cm, top, bottom]) in table {
        let p = solve(&naca(code), alpha, &at(re)).unwrap().point;
        close(p.cl, cl, 0.005, "cl");
        close(p.cd, cd, 0.025 * cd, "cd");
        close(p.cm, cm, 0.001, "cm");
        close(p.xtr[0], top, 0.004, "upper transition");
        close(p.xtr[1], bottom, 0.004, "lower transition");
    }
}

#[test]
fn polar_goes_through_stall_and_is_repeatable() {
    let foil = naca("2412");
    let alphas: Vec<f64> = (-6..=18).map(f64::from).collect();
    let p = polar(&foil, &at(1e6), &alphas);
    assert!(p.points.len() >= 24, "{}", p.points.len());
    assert!(p.points.windows(2).all(|w| w[0].alpha < w[1].alpha));
    let best = p.points.iter().copied().max_by(|a, b| a.cl.total_cmp(&b.cl)).unwrap();
    assert!((1.45..1.6).contains(&best.cl) && (14.0..17.0).contains(&best.alpha), "{best:?}");
    let q = polars(&foil, &[at(1e6), at(3e5)], &alphas);
    assert_eq!(q[0], p);
    assert!(q[1].points[6].cd > p.points[6].cd);
}

/// A thin, slightly cambered section as on model aircraft.
fn thin(thickness: f64, camber: f64) -> Foil {
    let n = 60;
    let p: Vec<[f64; 2]> = (0..=2 * n)
        .map(|i| {
            let x = 0.5 * (1.0 + (PI * f64::from(i) / f64::from(n)).cos());
            let half = 0.5 * thickness * x.sqrt() * (1.0 - x) / 0.3849;
            [x, 4.0 * camber * x * (1.0 - x) + if i <= n { half } else { -half }]
        })
        .collect();
    Foil::new(&p).unwrap()
}

#[test]
fn a_gap_below_stall_does_not_end_the_polar() {
    let alphas: Vec<f64> = (-24..=40).map(|i| f64::from(i) * 0.5).collect();
    // Four angles around zero have no solution here; the sweep once took that for stall.
    let p = polar(&thin(0.085, 0.018), &at(2e5), &alphas);
    assert!((-10..=20).map(f64::from).filter(|a| p.points.iter().any(|p| p.alpha == *a)).count() >= 28, "{:?}", p.points.last());
    // Here Newton once settled on a false solution whose lift falls while the angle grows.
    let p = polar(&thin(0.085, 0.022), &at(2.5e5), &alphas);
    let near = p.points.iter().filter(|p| (-4.0..=5.0).contains(&p.alpha)).collect::<Vec<_>>();
    assert!(near.len() > 14 && near.windows(2).all(|w| w[1].cl > w[0].cl - 0.05), "{near:?}");
}

#[test]
fn trips_and_noise_move_transition() {
    let foil = naca("0012");
    let free = solve(&foil, 0.0, &at(1e6)).unwrap().point;
    let tripped = solve(&foil, 0.0, &Conditions { trip: [0.05, 0.05], ..at(1e6) }).unwrap();
    close(tripped.point.xtr[0], 0.05, 1e-3, "trip");
    assert!(tripped.point.cd > 1.6 * free.cd);
    let noisy = solve(&foil, 0.0, &Conditions { ncrit: 4.0, ..at(1e6) }).unwrap().point;
    assert!(noisy.xtr[0] < free.xtr[0] - 0.05);
    let side = &tripped.sides[0];
    assert!(side.ctau[0] == 0.0 && side.ctau[side.ctau.len() - 1] > 0.0);
    assert_eq!(side.x.len(), side.cf.len());
}

#[test]
fn compressibility_raises_lift() {
    let foil = naca("0012");
    let slow = inviscid(&foil, 2.0, 0.0).unwrap().cl;
    let fast = inviscid(&foil, 2.0, 0.5).unwrap().cl;
    // Prandtl-Glauert says 1.155; Karman-Tsien a little more on a thick section.
    assert!((1.14..1.22).contains(&(fast / slow)), "{}", fast / slow);
    assert!(solve(&foil, 2.0, &Conditions { mach: 0.4, ..at(1e6) }).is_some());
}

#[test]
fn finds_the_angle_for_a_lift() {
    let s = at_cl(&naca("4412"), 0.8, &at(1e6)).unwrap();
    close(s.point.cl, 0.8, 1e-4, "cl");
    assert!(at_cl(&naca("0012"), 3.0, &at(1e6)).is_none());
}

#[test]
fn reads_reversed_scaled_and_rounded_outlines() {
    let foil = naca("23012");
    let rough: Vec<[f64; 2]> = foil.nodes().iter().rev().map(|p| [f64::from(p[0] as f32 * 0.3 + 5.0), f64::from(p[1] as f32 * 0.3 - 1.0)]).collect();
    let back = Foil::new(&rough).unwrap();
    close(back.facts().thickness, foil.facts().thickness, 1e-4, "thickness");
    let (a, b) = (solve(&foil, 3.0, &at(1e6)).unwrap().point, solve(&back, 3.0, &at(1e6)).unwrap().point);
    close(a.cl, b.cl, 0.003, "cl");
    close(a.cd, b.cd, 1e-4, "cd");
}

#[test]
fn facts_and_edits() {
    let foil = naca("2412");
    let f = foil.facts();
    close(f.thickness, 0.12, 5e-4, "thickness");
    close(f.thickness_x, 0.3, 0.01, "its place");
    close(f.camber, 0.02, 2e-3, "camber");
    close(f.camber_x, 0.4, 0.03, "its place");
    close(f.nose_radius, 1.1019 * 0.0144, 1e-3, "nose radius");
    close(f.te_gap, 0.0025, 1e-4, "gap");
    close(f.area, 0.082, 1e-3, "area");
    let same = foil.scaled(1.0, 1.0).unwrap().facts();
    close(same.nose_radius, f.nose_radius, 3e-4, "nose after an edit");
    close(foil.scaled(1.5, 0.0).unwrap().facts().thickness, 0.18, 1e-3, "scaled");
    let sharp = foil.with_te_gap(0.0, 0.5).unwrap();
    close(sharp.facts().te_gap, 0.0, 1e-9, "closed gap");
    assert!(solve(&sharp, 4.0, &at(1e6)).is_some());
    close(foil.blended(&naca("0018"), 0.5).unwrap().facts().thickness, 0.15, 1e-3, "blend");
    let plain = solve(&foil, 2.0, &at(1e6)).unwrap().point;
    for (y, degrees) in [(0.5, 10.0), (0.5, -10.0), (1.0, 5.0), (0.0, -1.0)] {
        let p = solve(&foil.with_flap(0.75, y, degrees).unwrap(), 2.0, &at(1e6)).unwrap().point;
        assert!((p.cl - plain.cl) * degrees > 0.0 && (p.cm - plain.cm) * degrees < 0.0, "{degrees}: {p:?}");
    }
}

#[test]
fn bad_input_gives_errors() {
    assert!(Foil::new(&[]).is_err());
    assert!(Foil::new(&[[0.0, 0.0]; 50]).is_err());
    assert!(Foil::new(&[[f64::NAN, 0.0]; 50]).is_err());
    let line: Vec<[f64; 2]> = (0..50).map(|i| [i as f64, 0.0]).collect();
    assert!(Foil::new(&line).is_err());
    for code in ["", "12", "abcd", "2412x", "99999", "2000", "é412"] {
        assert!(Foil::naca(code).is_err(), "{code}");
    }
    let foil = naca("0012");
    assert!(foil.with_flap(f64::NAN, 0.5, 5.0).is_err());
    assert!(foil.with_flap(0.7, 0.5, 200.0).is_err());
    assert!(foil.scaled(0.0, 1.0).is_err());
    assert!(solve(&foil, f64::NAN, &at(1e6)).is_none());
    for c in [at(0.0), at(f64::NAN), Conditions { mach: 1.2, ..at(1e6) }, Conditions { ncrit: -1.0, ..at(1e6) }, Conditions { trip: [f64::NAN; 2], ..at(1e6) }] {
        assert!(solve(&foil, 2.0, &c).is_none());
        assert!(polar(&foil, &c, &[0.0, 1.0]).points.is_empty());
    }
    assert!(polar(&foil, &at(1e6), &[]).points.is_empty());
    assert!(Polar::from_text("nothing here").is_err());
}

#[test]
fn text_table_round_trip() {
    let c = Conditions { re: 2.5e5, mach: 0.1, ncrit: 7.0, trip: [0.3, 0.8] };
    let p = polar(&naca("4412"), &c, &[0.0, 2.0]);
    let back = Polar::from_text(&p.to_text("NACA 4412")).unwrap();
    assert_eq!(back.conditions, c);
    assert_eq!(back.points.len(), 2);
    for (a, b) in p.points.iter().zip(&back.points) {
        close(a.cl, b.cl, 1e-4, "cl");
        close(a.cd, b.cd, 1e-5, "cd");
        close(a.xtr[1], b.xtr[1], 1e-4, "transition");
    }
}
