//! The flight of a rocket against answers on paper and against the Super Loki Dart, which radar followed to its top.

use k3d_aero::rocket::*;

fn near(a: f64, b: f64, by: f64) {
    assert!((a / b - 1.0).abs() < by, "{a} {b}");
}

fn upright(mass: f64) -> Launch {
    Launch { mass, gravity: 0.0, rail: 0.0, tilt: 0.0, site: 0.0 }
}

/// Pressures at the edges of the layers, U.S. Standard Atmosphere 1976, table 4 of its part 1.
#[test]
fn the_air_thins_out_as_in_the_standard() {
    const EARTH: f64 = 6_356_766.0;
    for (level, pressure, warm) in [(0.0, 101_325.0, 288.15), (11e3, 22_632.0, 216.65), (20e3, 5_474.9, 216.65), (32e3, 868.02, 228.65), (47e3, 110.91, 270.65), (51e3, 66.939, 270.65), (71e3, 3.9564, 214.65), (84_852.0, 0.3734, 186.946)] {
        // Those edges are heights in an even gravity.
        let a = atmosphere(level * EARTH / (EARTH - level));
        near(a.rho * 287.053 * warm, pressure, 3e-4);
        near(a.sound, (1.4 * 287.053 * warm).sqrt(), 1e-5);
    }
    let low = k3d_aero::rotor::Air::standard(0.0);
    near(atmosphere(0.0).rho, low.rho, 1e-4);
    assert!(atmosphere(200e3).rho > 0.0 && atmosphere(200e3).rho < 1e-9);
}

#[test]
fn without_air_the_equation_of_tsiolkovsky_holds() {
    let motor = Motor::steady(1000.0, 500.0, 0.5, 0.3, 0.05);
    let f = fly(&upright(4.5), &motor, 1.0, |_, _, _| 0.0, |_, _| 0.0).unwrap();
    // Exhaust at 2000 m/s for two seconds.
    let speed = 2000.0 * (5.0f64 / 4.5).ln() - 9.80665 * 2.0;
    near(f.burnout.speed, speed, 1e-4);
    let rise = 2000.0 * 2.0 * (1.0 - 9.0 * (5.0f64 / 4.5).ln()) - 0.5 * 9.80665 * 4.0;
    near(f.burnout.height, rise, 1e-3);
    near(f.top.height, rise + speed * speed / (2.0 * 9.80665), 1e-3);
    near(f.top.time, 2.0 + speed / 9.80665, 1e-3);
    // Tilted by 30 degrees without a rail it bends over; the drag-free energy stays.
    let t = fly(&Launch { tilt: 30.0, ..upright(4.5) }, &motor, 1.0, |_, _, _| 0.0, |_, _| 0.0).unwrap();
    assert!(t.top.height < f.top.height && t.top.range > 0.5 * t.top.height && t.top.speed > 50.0);
}

/// The formulas of Fehskens and Malewicki for a steady push and a steady drag coefficient in even air.
#[test]
fn with_steady_drag_the_hyperbolic_functions_hold() {
    let (mass, thrust, burn, area, cd) = (0.1, 6.0, 1.5, 6e-4, 0.6);
    let motor = Motor::steady(thrust * burn, thrust, 0.0, 0.07, 0.018);
    let f = fly(&upright(mass), &motor, area, |_, _, _| cd, |_, _| 0.0).unwrap();
    // The air at half of the height reached.
    let k = 0.5 * atmosphere(0.5 * f.top.height).rho * area * cd;
    let g = 9.80665;
    let last = ((thrust - mass * g) / k).sqrt();
    let speed = last * (burn * (k * (thrust - mass * g)).sqrt() / mass).tanh();
    let rise = mass / k * (burn * (k * (thrust - mass * g)).sqrt() / mass).cosh().ln();
    near(f.burnout.speed, speed, 0.01);
    near(f.top.height, rise + mass / (2.0 * k) * (1.0 + k * speed * speed / (mass * g)).ln(), 0.01);
}

fn curve(points: &[(f64, f64)], x: f64) -> f64 {
    let i = points.partition_point(|p| p.0 < x).clamp(1, points.len() - 1);
    let ((a, u), (b, v)) = (points[i - 1], points[i]);
    u + (v - u) * ((x - a) / (b - a)).clamp(0.0, 1.0)
}

const FOOT: f64 = 0.3048;

/// The dart when its booster has fallen off, pushed to its speed there in no time.
fn dart() -> (Launch, Motor) {
    let (mass, speed) = (6.12, 5886.0 * FOOT);
    let shove = Motor { curve: vec![[0.0, 1e4 * mass * speed], [1e-4, 1e4 * mass * speed], [1e-4, 0.0]], propellant: 0.0, length: 0.1, diameter: 0.01 };
    (Launch { mass, gravity: 0.6, rail: 0.0, tilt: 90.0 - 79.2, site: 5320.0 * FOOT }, shove)
}

/// Super Loki Dart Meteorological Rocket System, Final Report, NASA CR-61238, 1968, <https://ntrs.nasa.gov/citations/19680026183>:
/// tables 4.1, 5.1 and 5.2. The report says that three complete radar tracks agreed quite well with this trajectory.
#[test]
fn the_super_loki_dart_climbs_to_space() {
    let table = [(0.0, 0.350), (0.9, 0.350), (1.0, 0.576), (1.5, 0.576), (1.75, 0.489), (2.0, 0.432), (2.25, 0.393), (2.5, 0.365), (2.75, 0.345), (3.0, 0.329), (3.5, 0.308), (4.0, 0.294), (4.5, 0.284), (5.0, 0.277), (6.0, 0.277), (7.0, 0.262)];
    let (launch, shove) = dart();
    let f = fly(&launch, &shove, 9.84e-4, |m, _, _| curve(&table, m), |_, _| 0.0).unwrap();
    // Seconds after its start, feet per second, feet over the sea.
    for (time, speed, height) in [(1.0, 5637.0, 10_976.0), (3.0, 5272.0, 21_666.0), (6.0, 4923.0, 36_634.0), (10.0, 4640.0, 55_358.0)] {
        near(f.at(time).speed, speed * FOOT, 0.004);
        near(f.at(time).height + launch.site, height * FOOT, 0.005);
    }
    println!("top {:.1} km after {:.0} s, report 113.4 km after 152.4 s", 1e-3 * (f.top.height + launch.site), f.top.time);
    near(f.top.height + launch.site, 113_352.0, 0.01);
    near(f.top.time, 154.55 - 2.1, 0.01);
}

/// The same with the drag of this module. Length, diameter and mass are printed; the rest is read from figure 3.6, a picture.
#[test]
fn the_dart_with_its_shape_alone() {
    let d = 0.0413;
    let fins = Fins { count: 4, root: 0.12, tip: 0.07, span: 0.032, sweep: 0.03, thickness: 0.0025, edges: Edges::Wedge, front: 0.93 };
    let r = Rocket { nose: Nose::Ogive, nose_length: 0.276, diameter: d, length: 1.2233, tail: Some(Tail { length: 0.15, diameter: 0.027 }), fins: Some(fins), roughness: 5e-6 };
    let (launch, shove) = dart();
    let f = r.launch(&launch, &shove).unwrap();
    println!("top {:.1} km after {:.0} s, report 113.4 km", 1e-3 * (f.top.height + launch.site), f.top.time);
    for mach in [0.5, 0.9, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0] {
        let air = atmosphere(3000.0);
        println!("  Mach {mach}: CD {:.3}", r.at(mach * air.sound, &air).unwrap().drag.total());
    }
    near(f.top.height + launch.site, 113_352.0, 0.15);
}

#[test]
fn a_rail_guides_and_a_heavy_rocket_stays() {
    let motor = Motor::steady(100.0, 50.0, 0.05, 0.12, 0.029);
    let l = Launch { rail: 1.5, tilt: 5.0, ..upright(1.0) };
    let f = fly(&l, &motor, 2e-3, |_, _, _| 0.5, |m, left| 2.0 - m - left).unwrap();
    let push = 50.0 / 1.05 - 9.80665 * 5f64.to_radians().cos();
    near(f.departure.speed, (2.0 * push * 1.5).sqrt(), 0.02);
    near((f.departure.range / f.departure.height).atan().to_degrees(), 5.0, 1e-3);
    assert!(f.least_margin.mach > 0.1 && f.path.windows(2).all(|w| w[1].time > w[0].time && w[1].height >= w[0].height - 1e-9));
    assert_eq!(fly(&upright(100.0), &motor, 2e-3, |_, _, _| 0.5, |_, _| 0.0).err(), Some(Grounded::TooHeavy));
    assert_eq!(fly(&upright(1.0), &Motor { curve: vec![[0.0, 1.0]], ..motor.clone() }, 1.0, |_, _, _| 0.5, |_, _| 0.0).err(), Some(Grounded::Motor));
    // Impossible numbers from a slider must not hold up the window: a motor that burns for a day.
    let begin = std::time::Instant::now();
    let _ = fly(&upright(0.5), &Motor::steady(9e5, 10.0, 1.0, 0.1, 0.02), 2e-3, |_, _, _| 0.5, |_, _| 0.0);
    let _ = fly(&upright(5.0), &Motor::steady(9e5, 10.0, 1.0, 0.1, 0.02), 2e-3, |_, _, _| 0.5, |_, _| 0.0);
    assert!(begin.elapsed().as_secs_f64() < 1.0);
    // A slow start: it waits until the thrust exceeds the weight.
    let slow = Motor { curve: vec![[0.0, 0.0], [1.0, 40.0], [2.0, 40.0], [2.0, 0.0]], ..motor };
    let f = fly(&upright(1.0), &slow, 2e-3, |_, _, _| 0.5, |_, _| 0.0).unwrap();
    let waited = f.path.iter().find(|m| m.speed > 0.0).unwrap().time;
    assert!((0.23..0.28).contains(&waited) && f.path.iter().all(|m| m.height >= 0.0), "{waited}");
}

#[test]
fn motor_files() {
    let text = "; made up\n;\nX100 38 250 6-10 0.12 0.30 Nobody\n  0.02 120\n  0.5 110.0\n 1.1 0.0\n;\nY1 1 1 0 1 1 Z\n 1 1\n 2 0\n";
    let (name, m) = Motor::read(text).unwrap();
    assert_eq!((name.as_str(), m.curve.len(), m.burn()), ("X100", 4, 1.1));
    near(m.impulse(), 0.5 * 0.02 * 120.0 + 0.48 * 115.0 + 0.6 * 55.0, 1e-12);
    assert!((m.length - 0.25).abs() < 1e-12 && (m.diameter - 0.038).abs() < 1e-12 && m.propellant == 0.12);
    assert_eq!(m.class(), "G");
    for (impulse, class) in [(2.0, "A"), (2.5, "A"), (5.0, "B"), (10.0, "C"), (160.0, "G"), (161.0, "H"), (9000.0, "M")] {
        assert_eq!(Motor::steady(impulse, 10.0, 0.1, 0.1, 0.02).class(), class);
    }
    for bad in ["", "; only words", "X 38", "X 38 250 0 0.1 0.3 N\n", "X 38 250 0 0.1 0.3 N\n 1 5\n 0.5 0\n", "<html>"] {
        assert!(Motor::read(bad).is_none(), "{bad}");
    }
}
