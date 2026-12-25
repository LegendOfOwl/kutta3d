//! The tables of a propeller or a helicopter.

use crate::{
    analysis::rotor::{Now, RotorReport, WIDE_BLADE},
    text::Lang,
};
use std::{fmt::Write, sync::Arc};

/// What the numbers were calculated for, as comment lines.
fn conditions(r: &RotorReport, title: &str) -> String {
    let p = &r.job.params;
    let trip = if r.job.trip >= 1.0 { "free transition".into() } else { format!("tripped at x/c {:.2}", r.job.trip) };
    let section = if p.section.label().is_ascii() { p.section.label() } else { "own section".into() };
    let mut out = format!(
        "# Kutta 3D, {title}\n\
         # Source: fast analysis (blade elements with momentum theory, section panel method with boundary layers), not the flow simulation\n\
         # Diameter {:.4} m, {} blades, chord {:.4} m at 75 % of the radius, {section}, solidity {:.4}, {:.0} rpm\n\
         # Air at sea level, Ncrit {:.1}, {trip}. Thrust: about 10 % in forward flight, 15 to 25 % too high in hover\n",
        2.0 * r.rotor.radius, r.rotor.blades, r.rotor.at(0.75).0, r.rotor.solidity(), p.rpm, r.job.ncrit,
    );
    if r.width() > WIDE_BLADE {
        out += "# Short wide blade: the thrust can be up to 45 % too high\n";
    }
    match &r.flight {
        None => {
            let _ = writeln!(out, "# Pitch {:.4} m per turn", f64::from(p.pitch) * r.job.metres);
        }
        Some(f) => {
            let _ = writeln!(out, "# Mass {:.2} kg, twist {:.1} deg, drag area {:.4} m2, tail rotor and gears {:.0} % of the main rotor's power", p.mass, p.twist_deg, f.drag_area, 100.0 * p.extra);
        }
    }
    out
}

/// The curve on the page of the rotor. Kept ones of the same kind follow, as in the polar of a wing.
pub fn curve(r: &RotorReport, kept: &[Arc<RotorReport>]) -> String {
    let mut out = conditions(r, if r.flight.is_some() { "power over speed of a helicopter in level flight" } else { "propeller over the advance ratio" });
    for (i, k) in kept.iter().enumerate() {
        out += &conditions(k, &format!("kept curve {} ({})", i + 1, k.title(Lang::English)));
    }
    out += if kept.is_empty() { "" } else { "curve," };
    out += if r.flight.is_some() {
        "speed_m_s,power_W,induced_W,profile_W,parasite_W,tail_W,disc_angle_deg,collective_deg,cyclic_forward_deg,cyclic_side_deg,retreating_stalled_share\n"
    } else {
        "J,speed_m_s,CT,CP,efficiency,thrust_N,power_W,stalled_share\n"
    };
    let named = kept.iter().enumerate().map(|(i, k)| (format!("kept {}", i + 1), &**k));
    for (name, r) in std::iter::once(("present".to_string(), r)).chain(named) {
        let first = if kept.is_empty() { String::new() } else { format!("{name},") };
        for p in &r.curve {
            let efficiency = p.efficiency.map_or(String::new(), |e| format!("{e:.4}"));
            let _ = writeln!(out, "{first}{:.4},{:.3},{:.5},{:.5},{efficiency},{:.4},{:.4},{:.3}", p.j, p.operating.speed, p.ct, p.cp, p.thrust, p.power, p.stalled_share());
        }
        for c in r.flight.iter().flat_map(|f| &f.performance.curve) {
            let k = &c.rotor.controls;
            let _ = writeln!(
                out,
                "{first}{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.3},{:.3},{:.3},{:.3},{:.3}",
                c.speed, c.power, c.induced, c.profile, c.parasite, c.extra, c.alpha, k.collective, k.longitudinal, k.lateral, c.rotor.retreating
            );
        }
    }
    out
}

/// Along the blade at the present speed; of a helicopter in flight all around the disc.
pub fn blade_loads(r: &RotorReport) -> String {
    let mut out = conditions(r, "load along the blade");
    let _ = writeln!(out, "# Speed {:.2} m/s, thrust {:.4} N, shaft power {:.3} W, collective {:.2} deg", r.job.speed, r.thrust(), r.power(), r.collective());
    match &r.now {
        Now::Axial(a) => {
            out += "r_over_R,chord_m,pitch_deg,flow_angle_deg,alpha_deg,cl,cd,Re,Mach,thrust_N_per_m_all_blades,torque_Nm_per_m_all_blades,stalled\n";
            for q in &a.rings {
                let _ = writeln!(
                    out,
                    "{:.4},{:.5},{:.3},{:.3},{:.3},{:.4},{:.5},{:.0},{:.4},{:.5},{:.6},{}",
                    q.r, q.chord, q.pitch, q.inflow, q.alpha, q.cl, q.cd, q.re, q.mach, q.thrust, q.torque, u8::from(q.stalled)
                );
            }
        }
        Now::Forward(f) => {
            out += "azimuth_deg,r_over_R,alpha_deg,cl,Mach,thrust_N_per_m_one_blade,stalled,reversed\n";
            for c in &f.disc {
                let _ = writeln!(out, "{:.1},{:.4},{:.3},{:.4},{:.4},{:.4},{},{}", c.azimuth, c.r, c.alpha, c.cl, c.mach, c.thrust, u8::from(c.stalled), u8::from(c.reversed));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::{super::tests::{number, read}, *};
    use crate::analysis::rotor::{
        report_for,
        tests::{job, preset},
    };

    #[test]
    fn the_tables_of_a_rotor_read_back() {
        let r = report_for(job(preset("propeller"), 0.254, 10.0)).unwrap();
        let kept = [Arc::new(report_for(job(k3d_geom::rotor::RotorParams { blades: 3, ..preset("propeller") }, 0.254, 10.0)).unwrap())];
        let csv = curve(&r, &[]);
        assert!(csv.contains("0.2540 m, 2 blades") && csv.contains("not the flow simulation"));
        let (names, rows) = read(&csv);
        assert_eq!((names[0], names[4], rows.len()), ("J", "efficiency", r.curve.len()));
        // At rest there is no efficiency.
        assert_eq!(rows[0][4], "");
        for (row, p) in rows.iter().zip(&r.curve).skip(1) {
            assert!((number(row[2]) - p.ct).abs() < 1e-5 && (number(row[5]) - p.thrust).abs() < 1e-4);
        }
        let csv = curve(&r, &kept);
        let (names, rows) = read(&csv);
        assert!(names[0] == "curve" && rows.iter().filter(|r| r[0] == "kept 1").count() == kept[0].curve.len());
        let csv = blade_loads(&r);
        let (names, rows) = read(&csv);
        let Now::Axial(a) = &r.now else { panic!() };
        assert!(names[9] == "thrust_N_per_m_all_blades" && rows.len() == a.rings.len());

        let h = report_for(job(preset("helicopter"), 7.7, 30.0)).unwrap();
        let csv = curve(&h, &[]);
        let (names, rows) = read(&csv);
        assert_eq!((names[0], names[1]), ("speed_m_s", "power_W"));
        for row in &rows {
            let v: Vec<f64> = row.iter().map(|t| number(t)).collect();
            assert!((v[2] + v[3] + v[4] + v[5] - v[1]).abs() < 0.1, "{row:?}");
        }
        assert_eq!(read(&blade_loads(&h)).1.len(), 36 * 24);
    }
}
