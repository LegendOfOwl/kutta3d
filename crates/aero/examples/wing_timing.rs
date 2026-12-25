//! Time per angle for a conventional airplane with about 600 panels.

use k3d_aero::wing::*;
use std::time::Instant;

fn main() -> Result<(), String> {
    let surface = |kind, a: ([f64; 3], f64), b: ([f64; 3], f64), symmetric| Surface {
        kind,
        symmetric,
        stations: vec![Station::new(a.0, a.1, 0.0, 0.0), Station::new(b.0, b.1, 0.0, 1.0)],
        ..Default::default()
    };
    let plane = Airplane {
        surfaces: vec![
            surface(Kind::Main, ([0.0; 3], 1.0), ([0.1, 0.35, 4.0], 0.7), true),
            surface(Kind::Tail, ([3.8, 0.2, 0.0], 0.6), ([3.95, 0.2, 1.4], 0.45), true),
            surface(Kind::Fin, ([3.7, 0.2, 0.0], 0.8), ([4.1, 1.5, 0.0], 0.45), false),
        ],
        reference: Reference { area: 6.8, chord: 0.86, span: 8.0, point: [0.3, 0.0, 0.0] },
        mass: Some(Mass { mass: 80.0, cg: [0.3, 0.0, 0.0], ixx: 120.0, iyy: 90.0, izz: 200.0, ixz: 5.0 }),
        bodies: vec![],
    };
    let options = Options { chordwise: 9, spanwise: 25, ..Default::default() };
    println!("{} panels", Lattice::new(&plane, &options)?.panel_count());
    for (name, f) in [("symmetric", Flight::at(4.0)), ("sideslip", Flight { beta: 3.0, ..Flight::at(4.0) })] {
        let t = Instant::now();
        let r = vortex_lattice(&plane, &[], &f, &options)?;
        println!("{name}: {:.1} ms, CL {:.4}", t.elapsed().as_secs_f64() * 1e3, r.coef.cl);
    }
    let alphas: Vec<f64> = (-5..=12).map(f64::from).collect();
    for wake_follows_flow in [true, false] {
        let o = Options { wake_follows_flow, ..options };
        let t = Instant::now();
        polar(&plane, &[], &Flight::default(), &Analysis::FixedSpeed { alphas: alphas.clone() }, &o)?;
        println!("polar of {} angles, wake follows flow {wake_follows_flow}: {:.1} ms", alphas.len(), t.elapsed().as_secs_f64() * 1e3);
    }
    let t = Instant::now();
    stability(&plane, &[], &Flight { speed: 25.0, ..Flight::at(3.0) }, &options)?;
    println!("stability: {:.1} ms", t.elapsed().as_secs_f64() * 1e3);
    Ok(())
}
