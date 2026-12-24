use k3d_aero::foil::{Conditions, Foil};
use k3d_aero::rotor::*;
use std::f64::consts::{PI, TAU};

const PLAIN: Corrections = Corrections { prandtl_glauert: false, drag_rise: false, stall_delay: false };

fn straight(blades: u32, radius: f64, root: f64, chord: f64) -> Rotor {
    let stations = [root, 1.0].map(|r| BladeStation { r, chord, twist: 0.0, section: 0 }).to_vec();
    Rotor { blades, radius, root, stations, flap: Flap::default() }
}

fn theory() -> AxialOptions {
    AxialOptions { elements: 120, tip_loss: false, root_loss: false, swirl: false, corrections: PLAIN, induced: 1.0 }
}

fn naca(code: &str, re: [f64; 2]) -> Vec<Section> {
    vec![Section::solve(code, &Foil::naca(code).unwrap(), re, &Conditions::default(), 12.0).unwrap()]
}

fn close(a: f64, b: f64, share: f64) -> bool {
    (a - b).abs() <= share * b.abs()
}

#[test]
fn hover_follows_the_closed_solution() {
    // Blade element momentum theory in closed form (Leishman): inflow of an untwisted blade without losses.
    let (rotor, slope) = (straight(2, 1.0, 0.1, 0.07), 5.9);
    let s = rotor.solidity() / 0.9;
    let r = axial(&rotor, &[Section::ideal(slope, 0.01)], &Air::default(), &Axial { rpm: 800.0, collective: 8.0, speed: 0.0 }, &theory()).unwrap();
    for q in &r.rings {
        let k = s * slope / 16.0;
        let inflow = k * ((1.0 + 2.0 * 8f64.to_radians() * q.r / k).sqrt() - 1.0);
        let ours = q.induced / (800.0 * PI / 30.0);
        assert!(close(ours, inflow, 0.02), "{}: {ours} {inflow}", q.r);
    }
}

#[test]
fn even_inflow_reaches_the_ideal_rotor() {
    // Pitch falling with 1/r on a straight blade gives even inflow (Leishman's ideal rotor).
    let stations = (0..=80).map(|i| 0.05 + 0.95 * i as f64 / 80.0).map(|r| BladeStation { r, chord: 0.05, twist: 4.0 / r, section: 0 }).collect();
    let rotor = Rotor { blades: 3, radius: 1.0, root: 0.05, stations, flap: Flap::default() };
    let at = Axial { speed: 0.0, rpm: 900.0, collective: 0.0 };
    let r = axial(&rotor, &[Section::ideal(TAU, 0.0)], &Air::default(), &at, &theory()).unwrap();
    let merit = r.figure_of_merit.unwrap();
    assert!((0.98..=1.003).contains(&merit), "{merit}");
}

#[test]
fn no_windmill_beats_betz() {
    let rotor = straight(3, 1.0, 0.05, 0.05);
    let air = Air::default();
    let mut top = 0.0f64;
    for pitch in [-3.0, -1.0, 0.0, 1.0, 2.0, 3.0, 4.0] {
        for ratio in 2..=14 {
            // Lift towards the wind's lee side: the axis of the thrust points into the wind.
            let at = Axial { speed: -10.0, rpm: 10.0 * ratio as f64 * 30.0 / PI, collective: -pitch };
            let o = AxialOptions { swirl: true, ..theory() };
            let r = axial(&rotor, &[Section::ideal(TAU, 0.0)], &air, &at, &o).unwrap();
            assert!(r.rings.iter().all(|q| q.solved));
            top = top.max(-r.power / (0.5 * air.rho * 1000.0 * rotor.disc_area()));
        }
    }
    assert!((0.54..16.0 / 27.0 + 1e-3).contains(&top), "{top}");
}

#[test]
fn rings_balance_momentum_and_power() {
    let rotor = Rotor::propeller(&Simple::default());
    let air = Air::default();
    let sections = naca("4412", [2e4, 2e5]);
    for speed in [0.0, 3.0, 8.0, 12.0, 30.0] {
        let r = axial(&rotor, &sections, &air, &Axial { speed, rpm: 6000.0, collective: 0.0 }, &AxialOptions::default()).unwrap();
        for q in r.rings.iter().filter(|q| q.thrust.abs() > 1e-3) {
            let a = -q.induced / speed.max(1e-9);
            if speed > 0.0 && a > 0.4 {
                continue;
            }
            let flow = air.rho * 4.0 * PI * q.r * rotor.radius * q.loss * (speed + q.induced).abs();
            assert!(close(flow * q.induced, q.thrust, 1e-5), "{speed} {}: {} {}", q.r, flow * q.induced, q.thrust);
            assert!(close(flow * q.swirl * q.r * rotor.radius, q.torque, 1e-5));
        }
        let s = &r.split;
        assert!(close(s.useful + s.induced + s.swirl + s.profile, r.power, 1e-6), "{speed}");
        assert!(close(r.cp, TAU * r.cq, 1e-12));
        if let Some(e) = r.efficiency {
            assert!(close(e, r.j * r.ct / r.cp, 1e-9) && e < 1.0);
        }
    }
}

#[test]
fn every_state_has_a_solution() {
    let sections = naca("0012", [5e4, 2e6]);
    let air = Air::default();
    for rotor in [Rotor::helicopter(2.0, 2, 0.08, -8.0), Rotor::propeller(&Simple { diameter: 2.0, blades: 4, pitch: 1.6, chord: 0.2, taper: 0.4 })] {
        let points: Vec<Axial> = (-20..=40)
            .flat_map(|v| (-6..=15).map(move |p| Axial { speed: 2.5 * v as f64, rpm: 900.0, collective: 4.0 * p as f64 }))
            .collect();
        for r in sweep(&rotor, &sections, &air, &points, &AxialOptions::default()).unwrap() {
            assert!(r.thrust.is_finite() && r.power.is_finite());
            let lost = r.rings.iter().filter(|q| !q.solved).count();
            assert!(lost == 0, "{:?}: {lost}", r.operating);
        }
    }
}

#[test]
fn hover_joins_climb_and_descent() {
    let (rotor, sections) = (straight(2, 1.0, 0.15, 0.08), naca("0012", [1e5, 2e6]));
    let at = |speed: f64| axial(&rotor, &sections, &Air::default(), &Axial { speed, rpm: 900.0, collective: 8.0 }, &AxialOptions::default()).unwrap().thrust;
    let (a, b, c) = (at(-0.01), at(0.0), at(0.01));
    assert!(close(a, b, 1e-3) && close(c, b, 1e-3) && a > c, "{a} {b} {c}");
    // Thrust at a fixed pitch grows steadily through the slow descent.
    let mut last = b;
    for i in 1..30 {
        let t = at(-0.25 * i as f64);
        assert!(t > last - 0.5, "{i}: {t} {last}");
        last = t;
    }
}

#[test]
fn few_elements_suffice() {
    let (rotor, sections) = (Rotor::propeller(&Simple::default()), naca("4412", [2e4, 2e5]));
    let at = |n: usize| {
        let o = AxialOptions { elements: n, ..Default::default() };
        axial(&rotor, &sections, &Air::default(), &Axial { speed: 6.0, rpm: 6000.0, collective: 0.0 }, &o).unwrap()
    };
    let (some, many) = (at(30), at(240));
    assert!(close(some.thrust, many.thrust, 5e-3) && close(some.power, many.power, 5e-3), "{} {}", some.thrust / many.thrust, some.power / many.power);

    let (rotor, sections) = (Rotor::helicopter(10.0, 3, 0.25, -8.0), naca("0012", [3e5, 6e6]));
    let at = |elements: usize, azimuths: usize| {
        let o = ForwardOptions { elements, azimuths, ..Default::default() };
        forward(&rotor, &sections, &Air::default(), &Forward { speed: 45.0, alpha: -4.0, rpm: 400.0, aim: Aim::Thrust(12000.0) }, &o).unwrap()
    };
    let (some, many) = (at(24, 36), at(96, 180));
    assert!(close(some.power, many.power, 5e-3) && (some.controls.collective - many.controls.collective).abs() < 0.05);
}

#[test]
fn measured_hover_and_propeller() {
    // Castles and Gray, NACA TN 2474, table V (three NACA 0015 blades, solidity 0.05).
    let radius = 0.9144;
    let (rotor, sections) = (straight(3, radius, 0.17, 0.05 * PI * radius / 3.0), naca("0015", [6e4, 6e5]));
    for (pitch, ct) in [(5.55, 0.00255), (6.45, 0.00278), (7.18, 0.00346), (8.02, 0.00374)] {
        let r = axial(&rotor, &sections, &Air::default(), &Axial { speed: 0.0, rpm: 1600.0, collective: pitch }, &AxialOptions::default()).unwrap();
        assert!(close(r.rotor_ct, ct, 0.12), "{pitch}: {} {ct}", r.rotor_ct);
    }
}

#[test]
fn measured_forward_flight() {
    // H-34 rotor, NASA TN D-4632 by way of NASA CR-2008-215370, appendix 11.6: at the measured
    // thrust the collective agrees within a degree and the torque within a sixth.
    let ft = 0.3048;
    let mut rotor = straight(4, 28.0 * ft, 0.16, 1.337 * ft);
    rotor.flap = Flap { hinge: 1.0 / 28.0, lock: 8.86 };
    let rough = Conditions { trip: [0.05; 2], ..Default::default() };
    let sections = vec![Section::solve("0012", &Foil::naca("0012").unwrap(), [3e5, 9e6], &rough, 20.0).unwrap()];
    let (air, tip) = (Air::default(), 629.34 * ft);
    let unit = air.rho * tip * tip * 4.0 * 1.337 * ft * rotor.radius;
    for (mu, collective, alpha, ct, cq) in [(0.305, 2.0, 0.0, 0.035131, 0.001259), (0.304, 4.0, 0.0, 0.058405, 0.001616), (0.304, 6.0, -5.0, 0.055684, 0.003273), (0.305, 8.0, -10.0, 0.049985, 0.004587)] {
        let at = Forward { speed: mu * tip, alpha, rpm: tip / rotor.radius * 30.0 / PI, aim: Aim::Thrust(ct * unit) };
        let r = forward(&rotor, &sections, &air, &at, &ForwardOptions::default()).unwrap();
        assert!((r.controls.collective - collective).abs() < 1.0, "{} {collective}", r.controls.collective);
        assert!(close(r.torque / unit / rotor.radius, cq, 0.17), "{} {cq}", r.torque / unit / rotor.radius);
    }
}

#[test]
fn forward_flight_balances() {
    let (rotor, sections) = (Rotor::helicopter(10.0, 3, 0.25, -8.0), naca("0012", [3e5, 6e6]));
    let air = Air::default();
    for (speed, alpha) in [(0.0, 0.0), (10.0, -1.0), (30.0, -3.0), (60.0, -7.0), (40.0, 6.0)] {
        let at = Forward { speed, alpha, rpm: 400.0, aim: Aim::Thrust(12000.0) };
        let r = forward(&rotor, &sections, &air, &at, &ForwardOptions::default()).unwrap();
        assert!(close(r.thrust, 12000.0, 1e-6));
        assert!(r.flapping.back.abs() < 1e-9 && r.flapping.side.abs() < 1e-9 && r.flapping.coning > 1.0);
        let s = &r.split;
        assert!((s.induced + s.profile + s.parasite - r.power).abs() < 1e-6 * s.profile, "{speed}: {s:?} {}", r.power);
        assert!(close(s.parasite, -r.drag * speed, 1e-6) || speed == 0.0);
        // The trimmed blade angles, given back, leave the disc where it was.
        let again = forward(&rotor, &sections, &air, &Forward { aim: Aim::Controls(r.controls), ..at }, &ForwardOptions::default()).unwrap();
        assert!(close(again.thrust, r.thrust, 1e-5) && again.flapping.back.abs() < 1e-4, "{speed}: {} {:?}", again.thrust, again.flapping);
    }
}

#[test]
fn blades_flap_the_way_they_should() {
    let sections = [Section::ideal(5.73, 0.01)];
    let mut rotor = straight(3, 5.0, 0.1, 0.25);
    rotor.flap = Flap { hinge: 0.0, lock: 8.0 };
    let o = ForwardOptions { corrections: PLAIN, ..Default::default() };
    let at = |speed: f64, c: Controls| forward(&rotor, &sections, &Air::default(), &Forward { speed, alpha: 0.0, rpm: 400.0, aim: Aim::Controls(c) }, &o).unwrap();
    // In hover a blade hinged on the axis follows cyclic pitch degree for degree, a quarter turn late.
    let still = at(0.0, Controls { collective: 8.0, longitudinal: 3.0, lateral: 0.0 });
    assert!((still.flapping.back + 3.0).abs() < 0.05 && still.flapping.side.abs() < 0.05, "{:?}", still.flapping);
    // Forward speed tilts the disc back and, by the coning, down on the advancing side.
    // The classical result (Johnson): a1 = mu (8/3 theta - 2 lambda) / (1 - mu^2 / 2); Drees' gradient
    // across the disc adds 2 mu lambda, so that the inflow drops out. Many narrow blades keep the tip loss out of it.
    let many = Rotor { flap: rotor.flap, ..straight(30, 5.0, 0.02, 0.025) };
    let mut last = 0.0;
    for mu in [0.05, 0.1, 0.2, 0.3] {
        let tip = 400.0 * PI / 30.0 * 5.0;
        let aim = Aim::Controls(Controls { collective: 8.0, ..Default::default() });
        let r = forward(&many, &sections, &Air::default(), &Forward { speed: mu * tip, alpha: 0.0, rpm: 400.0, aim }, &o).unwrap();
        let a1 = mu * (8.0 / 3.0 * 8f64.to_radians()) / (1.0 - 0.5 * mu * mu);
        assert!(close(r.flapping.back, a1.to_degrees(), 0.02), "{mu}: {} {}", r.flapping.back, a1.to_degrees());
        assert!(r.flapping.side > last);
        last = r.flapping.side;
    }
}

#[test]
fn forward_and_axial_agree_in_hover() {
    let (rotor, sections) = (Rotor::helicopter(10.0, 3, 0.25, -8.0), naca("0012", [3e5, 6e6]));
    let air = Air::default();
    let a = axial_trim(&rotor, &sections, &air, 0.0, 400.0, 12000.0, &AxialOptions::default()).unwrap();
    assert!(close(a.thrust, 12000.0, 1e-6));
    let ideal = a.thrust * (a.thrust / (2.0 * air.rho * rotor.disc_area())).sqrt();
    let o = ForwardOptions { induced: a.split.induced / ideal, ..Default::default() };
    let f = forward(&rotor, &sections, &air, &Forward { speed: 0.0, alpha: 0.0, rpm: 400.0, aim: Aim::Thrust(12000.0) }, &o).unwrap();
    assert!(close(f.power, a.power, 0.03), "{} {}", f.power, a.power);
    assert!((f.controls.collective - a.operating.collective).abs() < 0.6);
}

#[test]
fn sections_cover_the_circle() {
    let s = &naca("2412", [1e5, 1e6])[0];
    let mut last = s.coefficients(-180.0, 5e5, 0.0, 0.1, &PLAIN);
    for i in 1..=3600 {
        let c = s.coefficients(-180.0 + 0.1 * i as f64, 5e5, 0.0, 0.1, &PLAIN);
        assert!((c.cl - last.cl).abs() < 0.03 && (c.cd - last.cd).abs() < 0.01, "{i}: {last:?} {c:?}");
        assert!(c.cd > 0.0);
        last = c;
    }
    let plate = s.coefficients(90.0, 5e5, 0.0, 0.1, &PLAIN);
    assert!(plate.cl.abs() < 1e-9 && (1.1..2.01).contains(&plate.cd));
    // Mach number steepens the lift curve by Prandtl and Glauert and leaves its top alone.
    let on = Corrections { drag_rise: false, ..Default::default() };
    let slope = |m: f64| s.coefficients(2.0, 5e5, m, 0.1, &on).cl - s.coefficients(1.0, 5e5, m, 0.1, &on).cl;
    assert!(close(slope(0.5) / slope(0.0), 1.0 / 0.75f64.sqrt(), 0.06), "{}", slope(0.5) / slope(0.0));
    let top = |m: f64| (0..80).map(|i| s.coefficients(0.25 * i as f64, 5e5, m, 0.1, &on).cl).fold(0.0, f64::max);
    assert!(close(top(0.5), top(0.0), 0.01));
    // Rotation can only add lift beyond stall.
    let spin = Corrections { stall_delay: true, ..PLAIN };
    assert!(s.coefficients(25.0, 5e5, 0.0, 0.4, &spin).cl > s.coefficients(25.0, 5e5, 0.0, 0.4, &PLAIN).cl + 0.1);
}

#[test]
fn a_small_helicopter() {
    let craft = Helicopter {
        rotor: Rotor::helicopter(7.7, 2, 0.18, -8.0),
        rpm: 530.0,
        mass: 620.0,
        drag_area: 0.5,
        extra: 0.1,
        power: Some(92e3),
        engine: Engine::Piston,
    };
    let sections = naca("0012", [3e5, 6e6]);
    let air = Air::default();
    let p = craft.performance(&sections, &air, 60.0).unwrap();
    let hover = p.hover.unwrap();
    assert!((0.6..0.85).contains(&hover.figure_of_merit), "{hover:?}");
    let (slow, fast) = (p.endurance.unwrap(), p.range.unwrap());
    assert!(slow.0 > 10.0 && fast.0 > slow.0 && slow.1 < 0.8 * hover.power, "{slow:?} {fast:?}");
    for c in &p.curve {
        assert!((c.rotor.lift - craft.weight()).abs() < 1e-3 * craft.weight(), "{}", c.speed);
        let drag = 0.5 * air.rho * c.speed * c.speed * craft.drag_area;
        assert!((c.rotor.drag + drag).abs() < 2e-3 * craft.weight(), "{}: {} {drag}", c.speed, c.rotor.drag);
    }
    let low = craft.hover(&sections, &air, Some(2.0)).unwrap();
    assert!(low.power < hover.power && low.ground < 1.0);
    let ceiling = craft.hover_ceiling(&sections).unwrap();
    let light = Helicopter { mass: 520.0, ..craft.clone() }.hover_ceiling(&sections).unwrap();
    assert!(light > ceiling, "{light} {ceiling}");
    assert!(Helicopter { mass: 5000.0, ..craft }.hover(&sections, &air, None).is_err());
}

#[test]
fn bad_input_is_refused() {
    let (good, sections, air) = (Rotor::helicopter(2.0, 2, 0.1, 0.0), [Section::ideal(6.0, 0.01)], Air::default());
    let at = Axial { speed: 1.0, rpm: 900.0, collective: 5.0 };
    let run = |r: &Rotor, at: &Axial| axial(r, &sections, &air, at, &AxialOptions::default());
    assert!(run(&good, &at).is_ok());
    assert!(run(&Rotor { blades: 0, ..good.clone() }, &at).is_err());
    assert!(run(&Rotor { stations: vec![], ..good.clone() }, &at).is_err());
    assert!(run(&good, &Axial { rpm: 0.0, ..at }).is_err());
    assert!(run(&good, &Axial { speed: f64::NAN, ..at }).is_err());
    let mut other = good.clone();
    other.stations[1].section = 3;
    assert!(run(&other, &at).is_err());
    let text = serde_json::to_string(&good).unwrap();
    assert_eq!(serde_json::from_str::<Rotor>(&text).unwrap(), good);
}
