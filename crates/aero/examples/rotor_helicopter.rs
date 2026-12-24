//! A two-seat helicopter of the size of a Robinson R22 (rotor from its handbook: 25 ft 2 in,
//! two blades, chord 7.2 in, twist -8 degrees, 530 rpm, 1370 lb), then the time each kind of
//! calculation takes. The section is a stand-in (NACA 0015), drag area and tail rotor share
//! are guesses: this shows the output, it is not a check against the real machine.

use k3d_aero::{
    foil::{Conditions, Foil},
    rotor::*,
};
use std::time::Instant;

fn main() -> Result<(), String> {
    let craft = Helicopter {
        rotor: Rotor::helicopter(7.67, 2, 0.183, -8.0),
        rpm: 530.0,
        mass: 621.0,
        drag_area: 0.45,
        extra: 0.12,
        power: Some(97.7e3),
        engine: Engine::Constant,
    };
    let air = Air::default();
    let ms = |t: Instant| t.elapsed().as_secs_f64() * 1e3;
    let t = Instant::now();
    let rough = Conditions { trip: [0.05; 2], ..Default::default() };
    let sections = craft.rotor.sections(&[("NACA 0015".into(), Foil::naca("0015")?)], craft.rotor.reynolds(craft.rpm, 60.0, &air), &rough)?;
    println!("section polars {:.0} ms", ms(t));
    let t = Instant::now();
    let p = craft.performance(&sections, &air, 60.0)?;
    println!("hover and 25 speeds {:.1} ms", ms(t));
    let h = p.hover.clone().ok_or("no hover")?;
    println!(
        "hover: disc loading {:.0} N/m2, collective {:.1} deg, {:.1} kW, FM {:.2}, downwash {:.1} m/s, left {:.1} kW, tip Mach {:.2}",
        h.disc_loading, h.collective, h.power / 1e3, h.figure_of_merit, h.downwash, h.margin.unwrap_or(0.0) / 1e3, h.tip_mach
    );
    for z in [2.0, 4.0, 8.0] {
        println!("  rotor {z} m above the ground: {:.1} kW", craft.hover(&sections, &air, Some(z))?.power / 1e3);
    }
    println!("{:>5} {:>7} {:>8} {:>8} {:>8} {:>7} {:>6} {:>6} {:>6} {:>6} {:>6}", "m/s", "kW", "induced", "profile", "parasite", "extra", "disc", "coll", "B1", "A1", "retr.");
    for c in p.curve.iter().step_by(2) {
        let r = &c.rotor;
        println!(
            "{:5.0} {:7.1} {:8.1} {:8.1} {:8.1} {:7.1} {:6.1} {:6.1} {:6.1} {:6.1} {:5.0}%",
            c.speed, c.power / 1e3, c.induced / 1e3, c.profile / 1e3, c.parasite / 1e3, c.extra / 1e3, c.alpha,
            r.controls.collective, r.controls.longitudinal, r.controls.lateral, 100.0 * r.retreating
        );
    }
    println!("longest in the air {:.1?}, farthest {:.1?}, fastest {:.1?} m/s, stall from {:.0?}", p.endurance, p.range, p.fastest, p.stall);
    let t = Instant::now();
    println!("hover ceiling {:.0?} m ({:.1} ms)", craft.hover_ceiling(&sections), ms(t));

    let propeller = Rotor::propeller(&Simple::default());
    let sections4 = propeller.sections(&[("NACA 4412".into(), Foil::naca("4412")?)], propeller.reynolds(6000.0, 15.0, &air), &Conditions::default())?;
    let t = Instant::now();
    for i in 0..200 {
        axial(&propeller, &sections4, &air, &Axial { speed: 0.06 * i as f64, rpm: 6000.0, collective: 0.0 }, &AxialOptions::default())?;
    }
    println!("propeller point {:.3} ms", ms(t) / 200.0);
    let points: Vec<Axial> = (0..60).map(|i| Axial { speed: 0.25 * i as f64, rpm: 6000.0, collective: 0.0 }).collect();
    let t = Instant::now();
    sweep(&propeller, &sections4, &air, &points, &AxialOptions::default())?;
    println!("sweep of 60 points {:.2} ms", ms(t));
    let t = Instant::now();
    for i in 0..50 {
        let at = Forward { speed: 1.0 + i as f64, alpha: -3.0, rpm: 530.0, aim: Aim::Thrust(6000.0) };
        forward(&craft.rotor, &sections, &air, &at, &ForwardOptions::default())?;
    }
    println!("trim in forward flight {:.2} ms", ms(t) / 50.0);
    Ok(())
}
