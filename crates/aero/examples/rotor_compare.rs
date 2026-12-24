//! `rotor_compare [hover|propeller|forward]`: rotors against measurements, expected beside
//! calculated. Sources are named in `rotor_data/mod.rs`. Section data come from our own solver;
//! `ncrit=5` changes its amplification exponent (9), `trip=0.05` forces transition (x/c).

mod rotor_data;

use k3d_aero::{
    foil::{Conditions, Foil},
    rotor::*,
};
use rotor_data::*;
use std::time::Instant;

fn surface() -> Conditions {
    let given = |name: &str| std::env::args().find_map(|a| a.strip_prefix(name)?.parse::<f64>().ok());
    Conditions { ncrit: given("ncrit=").unwrap_or(9.0), trip: [given("trip=").unwrap_or(1.0); 2], ..Default::default() }
}

fn percent(ours: f64, theirs: f64) -> f64 {
    100.0 * (ours / theirs - 1.0)
}

/// Caradonna and Tung.
fn hover() -> Result<(), String> {
    let radius = 1.143;
    let rotor = Rotor {
        blades: 2,
        radius,
        root: 0.2,
        stations: [0.2, 1.0].map(|r| BladeStation { r, chord: radius / 6.0, twist: 0.0, section: 0 }).to_vec(),
        flap: Flap::default(),
    };
    let base = Air::default();
    let re = rotor.reynolds(1250.0, 0.0, &base);
    let sections = rotor.sections(&[("NACA 0012".into(), Foil::naca("0012")?)], re, &surface())?;
    println!("\nCaradonna-Tung, hover, NACA 0012, two blades (NASA TM 81232)");
    println!("{:>5} {:>9} {:>9} {:>7} {:>6}   section lift at r/R {:?}", "pitch", "CT meas", "CT ours", "dev %", "FM", CT_R);
    for (pitch, mach, ct, lift) in CARADONNA {
        let air = Air { sound: 1250.0 * std::f64::consts::PI / 30.0 * radius / mach, ..base };
        let r = axial(&rotor, &sections, &air, &Axial { speed: 0.0, rpm: 1250.0, collective: pitch }, &AxialOptions::default())?;
        let at = |x: f64| {
            let i = r.rings.partition_point(|q| q.r < x).clamp(1, r.rings.len() - 1);
            let (a, b) = (r.rings[i - 1], r.rings[i]);
            a.cl + (b.cl - a.cl) * (x - a.r) / (b.r - a.r)
        };
        println!("{pitch:5.0} {ct:9.5} {:9.5} {:7.1} {:6.3}   measured {lift:.3?}", r.rotor_ct, percent(r.rotor_ct, ct), r.figure_of_merit.unwrap_or(0.0));
        println!("{:>43}   ours     {:.3?}", "", CT_R.map(at));
    }
    Ok(())
}

fn straight(blades: u32, radius: f64, root: f64, chord: f64) -> Rotor {
    let stations = [root, 1.0].map(|r| BladeStation { r, chord, twist: 0.0, section: 0 }).to_vec();
    Rotor { blades, radius, root, stations, flap: Flap::default() }
}

/// Knight and Hefner; Castles and Gray.
fn hover_slender() -> Result<(), String> {
    let air = Air::default();
    let foil = [("NACA 0015".to_string(), Foil::naca("0015")?)];
    let o = AxialOptions::default();
    println!("\nKnight-Hefner, hover, NACA 0015, chord over radius 0.067 (NACA TN 626)");
    println!("{:>6} {:>5} {:>9} {:>9} {:>7} {:>10} {:>10} {:>7}", "blades", "pitch", "CT meas", "CT ours", "dev %", "CQ meas", "CQ ours", "dev %");
    let sections = straight(2, 0.762, 0.17, 0.0508).sections(&foil, [4e4, 3e5], &surface())?;
    for (blades, points) in KNIGHT {
        let rotor = straight(blades, 0.762, 0.17, 0.0508);
        for (pitch, ct, cq) in points {
            let r = axial(&rotor, &sections, &air, &Axial { speed: 0.0, rpm: 960.0, collective: pitch }, &o)?;
            println!("{blades:6} {pitch:5.0} {ct:9.5} {:9.5} {:7.1} {cq:10.6} {:10.6} {:7.1}", r.rotor_ct, percent(r.rotor_ct, ct), r.rotor_cp, percent(r.rotor_cp, cq));
        }
    }
    let radius = 0.9144;
    let rotor = straight(3, radius, 0.17, 0.05 * std::f64::consts::PI * radius / 3.0);
    let sections = rotor.sections(&foil, [6e4, 6e5], &surface())?;
    let at = |speed: f64, collective: f64| axial(&rotor, &sections, &air, &Axial { speed, rpm: 1600.0, collective }, &o);
    let zero = at(0.0, 0.0)?.rotor_cp;
    println!("\nCastles-Gray, hover, NACA 0015, solidity 0.05 (NACA TN 2474). CQ less that at zero thrust");
    println!("{:>5} {:>9} {:>9} {:>7} {:>10} {:>10}", "pitch", "CT meas", "CT ours", "dev %", "CQ meas", "CQ ours");
    for (pitch, ct, cq) in CASTLES_HOVER {
        let r = at(0.0, pitch)?;
        println!("{pitch:5.2} {ct:9.5} {:9.5} {:7.1} {cq:10.6} {:10.6}", r.rotor_ct, percent(r.rotor_ct, ct), r.rotor_cp - zero);
    }
    println!("\nCastles-Gray, vertical descent at CT 0.004");
    println!("{:>8} {:>6} {:>11} {:>11} {:>11} {:>11}", "V/tip", "V/vh", "pitch meas", "pitch ours", "vi/vh meas", "vi/vh ours");
    let tip = 1600.0 * std::f64::consts::PI / 30.0 * radius;
    let hover = tip * 0.002f64.sqrt();
    let thrust = 0.004 * air.rho * rotor.disc_area() * tip * tip;
    for (v, pitch, vi) in CASTLES_DESCENT {
        let r = axial_trim(&rotor, &sections, &air, -v * tip, 1600.0, thrust, &o)?;
        println!("{v:8.4} {:6.2} {pitch:11.2} {:11.2} {vi:11.2} {:11.2}  {:?}", v * tip / hover, r.operating.collective, r.induced / hover, r.state);
    }
    Ok(())
}

fn compare(run: &Run, rotor: &Rotor, sections: &[Section], air: &Air) -> Result<(), String> {
    let d = 2.0 * rotor.radius;
    let points: Vec<Axial> = run.points.iter().map(|p| Axial { speed: p.0 * run.rpm / 60.0 * d, rpm: run.rpm, collective: run.turn }).collect();
    let t = Instant::now();
    let ours = sweep(rotor, sections, air, &points, &AxialOptions::default())?;
    let ms = t.elapsed().as_secs_f64() * 1e3;
    println!("\n{}, {:.0} rpm, {ms:.2} ms", run.name, run.rpm);
    println!("{:>6} {:>8} {:>8} {:>7}  {:>8} {:>8} {:>7}  {:>6} {:>6} {:>7}", "J", "CT meas", "CT ours", "diff", "CP meas", "CP ours", "dev %", "eta m", "eta o", "stalled");
    let (mut a, mut b) = (0.0, 0.0);
    for (p, r) in run.points.iter().zip(&ours) {
        let eta = |ct: f64, cp: f64| p.0 * ct / cp;
        println!(
            "{:6.3} {:8.4} {:8.4} {:7.4}  {:8.4} {:8.4} {:7.1}  {:6.3} {:6.3} {:6.0}%",
            p.0, p.1, r.ct, r.ct - p.1, p.2, r.cp, percent(r.cp, p.2), eta(p.1, p.2), eta(r.ct, r.cp), 100.0 * r.stalled_share()
        );
        a += (r.ct - p.1).powi(2);
        b += (r.cp - p.2).powi(2);
    }
    let n = run.points.len() as f64;
    println!("rms difference: CT {:.4}, CP {:.4}", (a / n).sqrt(), (b / n).sqrt());
    Ok(())
}

/// The propeller of NACA Report 640 as the program describes one: diameter, blades, chord, pitch and taper of the
/// blade 5868-9 (15 degrees and 12.3 % of the radius at 75 %). NACA 3409 stands in for its Clark Y of 9 %.
fn simple() -> Result<(Rotor, Vec<Section>), String> {
    let (diameter, radius) = (3.048, 1.524);
    let pitch = std::f64::consts::TAU * 0.75 * radius * 15f64.to_radians().tan();
    let rotor = Rotor::propeller(&Simple { diameter, blades: 2, pitch, chord: 0.123 * radius, taper: 0.4 });
    let sections = rotor.sections(&[("NACA 3409".into(), Foil::naca("3409")?)], rotor.reynolds(1200.0, 0.8 * 20.0 * diameter, &Air::default()), &surface())?;
    Ok((rotor, sections))
}

fn nr640(data: &Uiuc, diameter: f64, blades: u32, rpm: f64, air: &Air) -> Result<(Rotor, Vec<Section>), String> {
    let radius = 0.5 * diameter;
    let stations = data.nr640.iter().enumerate().map(|(i, s)| BladeStation { r: s.0, chord: s.1 * radius, twist: s.2, section: i }).collect();
    let rotor = Rotor { blades, radius, root: 0.2, stations, flap: Flap::default() };
    let clark = Foil::new(&data.clark_y)?;
    let own = clark.facts().thickness;
    // Like the makers of the blade: thickness scaled about the mean line.
    let foils: Vec<(String, Foil)> =
        data.nr640.iter().map(|s| Ok((format!("Clark Y {:.1} %", 100.0 * s.3), clark.scaled(s.3 / own, 1.0)?))).collect::<Result<_, String>>()?;
    let sections = rotor.sections(&foils, rotor.reynolds(rpm, 0.8 * rpm / 60.0 * diameter, air), &surface())?;
    Ok((rotor, sections))
}

fn propeller() -> Result<(), String> {
    let air = Air::default();
    let points = NACA640_CT
        .iter()
        .map(|&(j, ct)| {
            let i = NACA640_CP.partition_point(|p| p.0 < j).clamp(1, NACA640_CP.len() - 1);
            let (a, b) = (NACA640_CP[i - 1], NACA640_CP[i]);
            (j, ct, a.1 + (b.1 - a.1) * (j - a.0) / (b.0 - a.0))
        })
        .collect();
    let full = |name: &str| Run { name: name.into(), blades: 2, rpm: 1200.0, turn: 0.0, points };
    let run = full("NACA Report 640, 10 ft, 2 blades, 15 deg, as the simple blade of the program");
    let (rotor, sections) = simple()?;
    compare(&run, &rotor, &sections, &air)?;
    let Some(data) = uiuc() else {
        println!("\nThe models of the UIUC propeller database are left out: their numbers are not part of the repository.");
        return Ok(());
    };
    let (rotor, sections) = nr640(&data, 3.048, 2, 1200.0, &air)?;
    compare(&Run { name: "The same with the true shape of the blade 5868-9".into(), ..run }, &rotor, &sections, &air)?;
    let (mut rotor, sections) = nr640(&data, 0.2286, 2, 6000.0, &air)?;
    for run in &data.nr640_runs {
        rotor.blades = run.blades;
        compare(run, &rotor, &sections, &air)?;
    }
    for (s, built) in rotor.stations.iter_mut().zip(&data.nr640_built) {
        s.twist = *built;
    }
    rotor.blades = 2;
    compare(&Run { name: "NR640 9 in, 2 blades, 15 deg again, with the measured angles".into(), ..data.nr640_runs[0].clone() }, &rotor, &sections, &air)?;
    let radius = 0.1143;
    let stations = data.da4002.iter().map(|s| BladeStation { r: s.0, chord: 0.18 * radius, twist: s.1, section: 0 }).collect();
    let rotor = Rotor { blades: 2, radius, root: 0.2, stations, flap: Flap::default() };
    let as_built = Rotor {
        stations: data.da4002_built.iter().map(|s| BladeStation { r: s.0, chord: s.1 * radius, twist: s.2, section: 0 }).collect(),
        ..rotor.clone()
    };
    let sections = rotor.sections(&[("SDA1075".into(), Foil::new(&data.sda1075)?)], rotor.reynolds(5028.0, 16.0, &air), &surface())?;
    compare(&data.da4002_run, &rotor, &sections, &air)?;
    compare(&Run { name: "DA4002 again, with the measured angles".into(), ..data.da4002_run.clone() }, &as_built, &sections, &air)
}

/// H-34 in the 40 by 80 foot tunnel.
fn edgewise() -> Result<(), String> {
    const FT: f64 = 0.3048;
    let air = Air::default();
    let mut rotor = straight(4, 28.0 * FT, 0.16, 1.337 * FT);
    // 1264 slug ft^2 about the hinge at 1 ft.
    let inertia = 1264.0 * 1.355_818;
    rotor.flap = Flap { hinge: 1.0 / 28.0, lock: 1.225 * LOCK_SLOPE * 1.337 * FT * rotor.radius.powi(4) / inertia };
    let sections = rotor.sections(&[("NACA 0012".into(), Foil::naca("0012")?)], [2e5, 9e6], &surface())?;
    println!("\nH-34 rotor, 56 ft, NACA 0012 without twist, disc square to the shaft (NASA TN D-4632, CR-2008-215370)");
    println!("Coefficients over solidity {:.4}, times 1000. Lock number {:.2}", rotor.solidity(), rotor.flap.lock);
    println!("{:>5} {:>5} {:>5} | {:>6} {:>6} | {:>6} {:>6} | {:>6} {:>6} | {:>5} {:>5} | {:>5} {:>5} | {:>6}", "mu", "coll", "shaft", "CL m", "CL o", "CD m", "CD o", "CQ m", "CQ o", "B1 m", "B1 o", "A1 m", "A1 o", "retr.");
    let mut sums = [0.0f64; 5];
    let mut same = Vec::new();
    let t = Instant::now();
    for [mu, coll, alpha, b1, a1, cl, cd, cq] in H34 {
        let tip = if mu < 0.35 { H34_TIP[0] } else { H34_TIP[1] } * FT;
        let at = Forward { speed: mu * tip, alpha, rpm: tip / rotor.radius * 30.0 / std::f64::consts::PI, aim: Aim::Level { collective: coll } };
        let r = forward(&rotor, &sections, &air, &at, &ForwardOptions::default())?;
        // The report refers to four rectangular blades from the axis on.
        let unit = air.rho * tip * tip * 4.0 * 1.337 * FT * rotor.radius / 1000.0;
        let ours = [r.lift / unit, r.drag / unit, r.torque / unit / rotor.radius, r.controls.longitudinal, r.controls.lateral];
        let theirs = [1000.0 * cl, 1000.0 * cd, 1000.0 * cq, b1, a1];
        for k in 0..5 {
            sums[k] += (ours[k] - theirs[k]).powi(2);
        }
        // Again with the measured thrust instead of the measured collective.
        let (sin, cos) = alpha.to_radians().sin_cos();
        let q = forward(&rotor, &sections, &air, &Forward { aim: Aim::Thrust((cl * cos + cd * sin) * 1000.0 * unit), ..at }, &ForwardOptions::default())?;
        same.push((mu, coll, alpha, q.controls.collective, 1000.0 * cq, q.torque / unit / rotor.radius, 1000.0 * cd, q.drag / unit));
        println!("{mu:5.3} {coll:5.1} {alpha:5.1} | {:6.1} {:6.1} | {:6.2} {:6.2} | {:6.3} {:6.3} | {b1:5.1} {:5.1} | {a1:5.1} {:5.1} | {:5.0}%",
            theirs[0], ours[0], theirs[1], ours[1], theirs[2], ours[2], ours[3], ours[4], 100.0 * r.retreating);
    }
    let rms = sums.map(|s| (s / H34.len() as f64).sqrt());
    println!("rms difference: CL {:.1}, CD {:.2}, CQ {:.3} (all /1000), B1 {:.1}, A1 {:.1} degrees; {:.2} ms a point", rms[0], rms[1], rms[2], rms[3], rms[4], t.elapsed().as_secs_f64() * 1e3 / H34.len() as f64 / 2.0);
    println!("\nThe same points trimmed to the measured thrust");
    println!("{:>5} {:>5} | {:>6} {:>6} | {:>6} {:>6} | {:>6} {:>6}", "mu", "shaft", "coll m", "coll o", "CQ m", "CQ o", "CD m", "CD o");
    let mut rms = [0.0f64; 3];
    for (mu, coll, alpha, collective, cq, torque, cd, drag) in &same {
        println!("{mu:5.3} {alpha:5.1} | {coll:6.1} {collective:6.1} | {cq:6.3} {torque:6.3} | {cd:6.2} {drag:6.2}");
        rms = [rms[0] + (coll - collective).powi(2), rms[1] + (cq - torque).powi(2), rms[2] + (cd - drag).powi(2)];
    }
    let rms = rms.map(|s| (s / same.len() as f64).sqrt());
    println!("rms difference: collective {:.1} degrees, CQ {:.3}, CD {:.2} (/1000)", rms[0], rms[1], rms[2]);
    Ok(())
}

fn main() -> Result<(), String> {
    let only = std::env::args().skip(1).find(|a| !a.contains('='));
    let on = |name: &str| only.as_deref().is_none_or(|o| o == name);
    if on("hover") {
        hover()?;
        hover_slender()?;
    }
    if on("propeller") {
        propeller()?;
    }
    if on("forward") {
        edgewise()?;
    }
    Ok(())
}
