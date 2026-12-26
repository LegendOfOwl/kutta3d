//! Tables for other programs: CSV, and the polar text that XFOIL and XFLR5 read. Plain UTF-8 with a point as decimal
//! separator, whatever the language of the interface. Here those of wings and of the flow simulation.

pub mod rotor;

use crate::{
    analysis::rocket::RocketReport,
    analysis::wing::{
        Report, SectionReport,
        flight::Power,
        sweep::{self, Measure},
    },
    flow::metrics::Metrics,
    project::files,
    text::Lang,
};
use k3d_aero::{performance::Level, rocket};
use std::{
    fmt::Write,
    path::Path,
    sync::Arc,
};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Table {
    WingPolar,
    Span,
    SectionPolars,
    /// One text file per section and Reynolds number.
    SectionTexts,
    /// The wing with one measure changed.
    Measures,
    /// Level flight over the speed.
    Flight,
    /// A rocket from the start to its highest point.
    Launch,
    /// Propeller over the advance ratio, helicopter over the speed.
    RotorCurve,
    BladeLoads,
}

impl Table {
    pub fn file_name(self) -> &'static str {
        match self {
            Table::WingPolar => "wing-polar.csv",
            Table::Span => "span-loads.csv",
            Table::Measures => "wing-measure.csv",
            Table::Flight | Table::Launch => "flight.csv",
            Table::RotorCurve => "rotor-curve.csv",
            Table::BladeLoads => "blade-loads.csv",
            Table::SectionPolars | Table::SectionTexts => "section-polars.csv",
        }
    }
}

/// A name as one field of a CSV line.
fn field(text: &str) -> String {
    if text.contains([',', '"', '\n']) { format!("\"{}\"", text.replace('"', "\"\"")) } else { text.into() }
}

/// What the numbers were calculated for, as comment lines.
fn conditions(r: &Report, title: &str) -> String {
    let (q, s, a) = (&r.request, &r.request.settings, &r.plane.reference);
    let trip = if s.trip >= 1.0 { "free transition".into() } else { format!("tripped at x/c {:.2}", s.trip) };
    let mut out = format!(
        "# Kutta 3D, {title}, scene {}\n\
         # Source: fast analysis (section panel method with boundary layers, vortex lattice), not the flow simulation\n\
         # Re {:.0} on the mean chord, Mach 0, Ncrit {:.1}, {trip}\n\
         # Speed {:.3} m/s, reference area {:.5} m2, mean chord {:.5} m, span {:.5} m, moments about the quarter mean chord\n",
        q.scene.name.replace(['\n', '\r'], " "), s.re(), s.ncrit, s.speed, a.area, a.chord, a.span,
    );
    if r.ignores_bodies {
        out += "# Some body of the scene is not counted: only wings and streamlined bodies along the wind are\n";
    }
    if r.tilted {
        out += "# A tilted or shifted wing was treated as symmetric, so the numbers are approximate\n";
    }
    if q.scene.ground {
        out += "# Ground effect is not counted\n";
    }
    out
}

/// With curves kept for comparison the table has a first column that says which one a row is of.
pub fn wing_polar(r: &Report, kept: &[Arc<Report>]) -> String {
    let mut out = conditions(r, "polar of all wings");
    let stall = |out: &mut String, r: &Report| {
        if let Some(a) = r.first_stall {
            let _ = writeln!(out, "# First stall at {a:.0} deg; the method is not valid beyond, so higher angles are left out");
        }
    };
    stall(&mut out, r);
    for (i, k) in kept.iter().enumerate() {
        out += &conditions(k, &format!("kept curve {} ({})", i + 1, k.title(Lang::English)));
        stall(&mut out, k);
    }
    out += if kept.is_empty() { "" } else { "curve," };
    out += "alpha_deg,CL,CD,CDi,CDv,CD_bodies,Cm,L/D\n";
    let named = kept.iter().enumerate().map(|(i, k)| (field(&format!("kept {}", i + 1)), &**k));
    for (name, r) in std::iter::once(("present".to_string(), r)).chain(named) {
        for p in r.attached() {
            let c = p.coef;
            if !kept.is_empty() {
                out += &format!("{name},");
            }
            let _ = writeln!(
                out,
                "{:.2},{:.5},{:.6},{:.6},{:.6},{:.6},{:.5},{:.3}",
                p.flight.alpha, c.cl, c.cd, c.cdi, c.cdv, c.cdb, c.cm, c.cl / c.cd.max(1e-9)
            );
        }
    }
    out
}

/// One measure of the wing over a range.
pub fn measures(q: &sweep::Request, o: &sweep::Outcome) -> String {
    let (name, s) = (match q.measure {
        Measure::Span => "span",
        Measure::Taper => "taper",
        Measure::Twist => "twist_deg",
        Measure::Sweep => "sweep_deg",
    }, &q.settings);
    let trip = if s.trip >= 1.0 { "free transition".into() } else { format!("tripped at x/c {:.2}", s.trip) };
    let mut out = format!(
        "# Kutta 3D, one measure of the main wing changed, scene {}\n\
         # Source: fast analysis (section panel method with boundary layers, vortex lattice), not the flow simulation\n\
         # Present design: {name} {}, mean chord {:.5} m, Re {:.0}. Speed {:.3} m/s, Ncrit {:.1}, {trip}\n\
         # All designs carry {:.4} N in the columns that end in _load; the weight of a larger wing is not added\n\
         # Of the bodies only streamlined ones along the wind are counted. Lengths in units of the scene, root chord with them\n",
        q.scene.name.replace(['\n', '\r'], " "), o.now.value, s.chord_m, s.re(), s.speed, s.ncrit, o.load,
    );
    if q.measure.changes_area() {
        out += if q.same_area { "# The area of the wing stays, its chords change\n" } else { "# The root chord stays, the area of the wing changes\n" };
    }
    out += &format!("{name},root_chord,best_L/D,alpha_best_deg,CL_best,L/D_load,root_bending_Nm_load,slowest_speed_m_s_load\n");
    let Some((_, wing)) = q.wing() else { return out };
    for p in &o.points {
        // What a design cannot do stays empty.
        let field = |v: Option<f32>| v.map_or(String::new(), |v| format!("{v:.4}"));
        let _ = writeln!(
            out,
            "{},{:.4},{:.3},{:.2},{:.4},{},{},{}",
            p.value, q.measure.put(wing, p.value, q.same_area).chord, p.best, p.alpha, p.cl,
            field(p.loaded.map(|l| l.lift_to_drag)), field(p.loaded.map(|l| l.bending)), field(p.slowest),
        );
    }
    out
}

/// Level flight over the speed, with a motor also what it needs and how far that goes.
pub fn flight(scene: &str, level: &Level, power: Option<&Power>, speeds: &[f64]) -> String {
    let mut out = format!(
        "# Kutta 3D, level flight, scene {}\n\
         # Source: fast analysis (section panel method with boundary layers, vortex lattice), not the flow simulation\n\
         # Mass {:.4} kg, reference area {:.5} m2, still air at sea level. Trim drag and landing gear are not counted\n",
        scene.replace(['\n', '\r'], " "), level.weight / k3d_aero::wing::GRAVITY, level.area,
    );
    let names = "speed_m_s,CL,drag_N,sink_m_s,L/D";
    let Some(p) = power else {
        let _ = writeln!(out, "{names}");
        rows(&mut out, level, speeds, |_| String::new());
        return out;
    };
    let _ = writeln!(
        out,
        "# Battery {:.2} Wh of which {:.0}% is flown, {:.1} W at full throttle, efficiency {:.0}% without the loss of the propeller disc, propeller {:.3} m, electronics {:.2} W\n\
         {names},power_W,endurance_s,range_m,climb_m_s",
        p.battery_wh, p.usable, p.watts, p.efficiency, p.propeller, p.electronics,
    );
    let d = p.drive();
    rows(&mut out, level, speeds, |v| {
        // What the motor cannot do stays empty, and so do climbs that are too steep for the method.
        let needs = level.needs(v, &d).unwrap_or(f64::MAX);
        let time = (needs <= d.power).then(|| d.energy / (needs + d.always));
        let field = |v: Option<f64>| v.map_or(String::new(), |v| format!("{v:.3}"));
        format!(",{needs:.3},{},{},{}", field(time), field(time.map(|t| t * v)), field(level.climb(v, &d)))
    });
    out
}

/// A rocket with its motor, moment by moment.
pub fn launch(scene: &str, r: &RocketReport, f: &rocket::Flight) -> String {
    let (m, s) = (&r.motor, &r.start);
    let mut out = format!(
        "# Kutta 3D, flight of a rocket, scene {}\n\
         # Source: fast analysis (Barrowman, tables for the wave drag), not the flow simulation. Still air, no parachute\n\
         # Motor {:.2} N s, {:.2} s, propellant {:.4} kg; rocket without it {:.4} kg; rail {:.2} m, {:.1} deg from the vertical, {:.0} m over the sea\n\
         time_s,height_m,range_m,speed_m_s,Mach,acceleration_m_s2,thrust_N,drag_N,CD,mass_kg,margin_calibres\n",
        scene.replace(['\n', '\r'], " "), m.impulse(), m.burn(), m.propellant, s.mass, s.rail, s.tilt, s.site,
    );
    for m in &f.path {
        let _ = writeln!(
            out,
            "{:.4},{:.3},{:.3},{:.4},{:.5},{:.4},{:.4},{:.5},{:.5},{:.5},{:.4}",
            m.time, m.height, m.range, m.speed, m.mach, m.acceleration, m.thrust, m.drag, m.cd, m.mass, m.margin,
        );
    }
    out
}

fn rows(out: &mut String, level: &Level, speeds: &[f64], more: impl Fn(f64) -> String) {
    for v in speeds {
        if let (Some(drag), Some(sink)) = (level.drag(*v), level.sink(*v)) {
            let _ = writeln!(out, "{v:.3},{:.4},{drag:.5},{sink:.4},{:.3}{}", level.lift_coefficient(*v), level.weight / drag, more(*v));
        }
    }
}

/// Along the span at the present angle of attack.
pub fn span_loads(r: &Report) -> Option<String> {
    let now = r.now.as_ref()?;
    let mut out = conditions(r, "loads along the span");
    let _ = writeln!(out, "# Angle of attack {:.2} deg, sideslip {:.2} deg, CL {:.5}", r.request.alpha, r.request.beta, now.coef.cl);
    if r.is_stalled() {
        out += "# Beyond stall: not valid\n";
    }
    out += "surface,z_m,y_m,chord_m,Re,cl,cl_c_over_mean_chord,alpha_induced_deg,cd_profile,xtr_top,xtr_bottom,bending_Nm,beyond_clmax\n";
    for (i, surface) in r.plane.surfaces.iter().enumerate() {
        let mut strips: Vec<_> = now.strips.iter().filter(|s| s.surface == i).collect();
        strips.sort_by(|a, b| a.at[2].total_cmp(&b.at[2]));
        for s in strips {
            let _ = writeln!(
                out,
                "{},{:.5},{:.5},{:.5},{:.0},{:.5},{:.5},{:.4},{:.6},{:.4},{:.4},{:.5},{}",
                field(&surface.name), s.at[2], s.at[1], s.chord, s.re, s.cl, s.cl * s.chord / r.plane.reference.chord,
                s.alpha_i, s.cd, s.xtr[0], s.xtr[1], s.bending, u8::from(s.beyond_clmax),
            );
        }
    }
    Some(out)
}

pub fn section_polars(r: &Report) -> String {
    let mut out = conditions(r, "section polars of the main wing");
    out += "section,Re,alpha_deg,cl,cd,cdp,cm,xtr_top,xtr_bottom,cp_min\n";
    for (i, s) in r.sections.iter().enumerate() {
        for polar in &s.polars {
            for p in &polar.points {
                let _ = writeln!(
                    out,
                    "{},{:.0},{:.2},{:.5},{:.6},{:.6},{:.5},{:.4},{:.4},{:.4}",
                    field(&section_name(s, i)), polar.conditions.re, p.alpha, p.cl, p.cd, p.cdp, p.cm, p.xtr[0], p.xtr[1], p.cp_min,
                );
            }
        }
    }
    out
}

fn section_name(s: &SectionReport, i: usize) -> String {
    if s.foil_is_custom() { ["root section", "tip section"][i.min(1)].into() } else { s.name.clone() }
}

/// Name and content of one file per polar, named as XFLR5 does.
pub fn section_texts(r: &Report) -> Vec<(String, String)> {
    let all = r.sections.iter().enumerate().flat_map(|(i, s)| s.polars.iter().map(move |p| (section_name(s, i), p)));
    all.filter(|(_, p)| !p.points.is_empty())
        .map(|(name, p)| {
            let c = p.conditions;
            let file = format!("{name}_T1_Re{:.3}_M{:.2}_N{:.1}.txt", c.re / 1e6, c.mach, c.ncrit);
            (file, p.to_text(&name))
        })
        .collect()
}

/// The polar of the flow simulation as CSV; the comment lines say how far to trust it.
pub fn polar_csv(metrics: &Metrics, re: f32, cells_per_chord: f32) -> String {
    let mut out = format!(
        "# Kutta 3D, Re {re:.0}, {cells_per_chord:.0} cells per chord\n# Source of all columns: flow simulation. CD is qualitative at this resolution\nalpha_deg,CL_simulation,CD_simulation,Cm_simulation\n"
    );
    for (alpha, p) in &metrics.polar {
        out.push_str(&format!("{alpha},{:.4},{:.4},{:.4}\n", p.cl, p.cd, p.cm));
    }
    out
}

pub fn history_csv(metrics: &Metrics) -> String {
    let mut out = String::from("# Source of all columns: flow simulation. CD is qualitative\nchord_passages,CL_simulation,CD_simulation\n");
    for [time, cl, cd] in &metrics.history {
        out.push_str(&format!("{time:.3},{cl:.4},{cd:.4}\n"));
    }
    out
}

/// Every file under a name that is still free.
pub fn write_all(folder: &Path, files: &[(String, String)]) -> std::io::Result<()> {
    files.iter().try_for_each(|(name, text)| files::write_atomically(&files::free_path(folder, name), text.as_bytes()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::wing::{Request, Settings, report_for};
    use k3d_aero::foil::Polar;
    use k3d_geom::presets;

    fn report(preset: &str, alpha: f32) -> Report {
        let scene = Arc::new(presets::get(preset).unwrap());
        report_for(Request { scene, playhead: 0.0, alpha, beta: 0.0, settings: Settings::at_re(1e6) }).unwrap()
    }

    #[test]
    fn a_launch_as_a_table() {
        let scene = k3d_geom::presets::get("rocket").unwrap();
        let r = RocketReport::of(&scene, 0.9, 100.0, 0.0, 0.0).unwrap();
        let f = r.launch().unwrap();
        let text = launch("a\nb", &r, &f);
        let lines: Vec<&str> = text.lines().filter(|l| !l.starts_with('#')).collect();
        assert!(text.contains("scene a b") && lines.len() == f.path.len() + 1);
        let columns = lines[0].split(',').count();
        assert!(columns == 11 && lines[1..].iter().all(|l| l.split(',').count() == columns && l.split(',').all(|v| v.parse::<f64>().is_ok_and(f64::is_finite))));
        let last: Vec<f64> = lines[lines.len() - 1].split(',').map(|v| v.parse().unwrap()).collect();
        assert!((last[1] - f.top.height).abs() < 0.01 && last[3] < 0.1);
    }

    #[test]
    fn the_flight_table_has_the_best_numbers() {
        let level = Level::new(3.0, 0.13, 1.225, (1..=20).map(|i| f64::from(i) * 0.05).map(|cl| (cl, 0.02 + 0.05 * cl * cl)).collect()).unwrap();
        let speeds: Vec<f64> = level.along(200).collect();
        let glider = flight("a", &level, None, &speeds);
        let (names, rows) = read(&glider);
        assert_eq!((names.len(), rows.len()), (5, 201));
        let best = rows.iter().map(|r| number(r[4])).fold(0.0, f64::max);
        assert!((best / level.glide().value - 1.0).abs() < 1e-3);
        let power = Power::default();
        let motor = flight("a", &level, Some(&power), &speeds);
        let (names, rows) = read(&motor);
        assert!(names.len() == 9 && rows.iter().all(|r| r.len() == 9));
        let most = |i: usize| rows.iter().filter(|r| !r[i].is_empty()).map(|r| number(r[i])).fold(0.0, f64::max);
        let p = level.powered(&power.drive());
        assert!((most(6) / p.endurance.value - 1.0).abs() < 1e-3 && (most(7) / p.range.value - 1.0).abs() < 1e-3 && (most(8) / p.climb.value - 1.0).abs() < 0.02);
    }

    #[test]
    fn a_design_that_cannot_carry_the_load_leaves_its_fields_empty() {
        let point = |value, able| sweep::Point {
            value, best: 20.0, alpha: 5.0, cl: 0.5, slowest: able,
            loaded: able.map(|_| sweep::Loaded { lift_to_drag: 18.0, bending: 0.4 }),
        };
        let q = sweep::Request {
            scene: Arc::new(presets::get("wing").unwrap()), playhead: 0.0, settings: Settings::default(), measure: Measure::Span, same_area: true, load: None,
        };
        let now = point(4.8, Some(7.0));
        let csv = measures(&q, &sweep::Outcome { load: 4.3, now, points: vec![point(2.4, None), now], done: true });
        let (names, rows) = read(&csv);
        assert!(rows.iter().all(|r| r.len() == names.len()));
        assert_eq!(names[0], "span");
        assert_eq!(rows[0], ["2.4", "2.0000", "20.000", "5.00", "0.5000", "", "", ""]);
        assert_eq!(rows[1][5..], ["18.0000", "0.4000", "7.0000"]);
        assert!(csv.contains("4.3000 N") && csv.contains("The area of the wing stays"));
    }

    /// Column names and rows, as any reader of CSV sees them.
    pub(super) fn read(csv: &str) -> (Vec<&str>, Vec<Vec<&str>>) {
        assert!(csv.ends_with('\n') && !csv.contains("NaN") && !csv.contains("inf"));
        let mut lines = csv.lines().skip_while(|l| l.starts_with('#'));
        let names: Vec<&str> = lines.next().unwrap().split(',').collect();
        let rows: Vec<Vec<&str>> = lines.map(|l| l.split(',').collect()).collect();
        assert!(!rows.is_empty() && rows.iter().all(|r| r.len() == names.len()));
        (names, rows)
    }

    pub(super) fn number(text: &str) -> f64 {
        text.parse().unwrap_or_else(|_| panic!("{text} is not a number"))
    }

    #[test]
    fn the_wing_polar_reads_back() {
        let r = report("wing", 4.0);
        let csv = wing_polar(&r, &[]);
        assert!(csv.contains("Re 1000000 ") && csv.contains("not the flow simulation") && csv.contains("First stall at"));
        let (names, rows) = read(&csv);
        assert_eq!(names, ["alpha_deg", "CL", "CD", "CDi", "CDv", "CD_bodies", "Cm", "L/D"]);
        assert_eq!(rows.len(), r.attached().count());
        for (row, p) in rows.iter().zip(r.attached()) {
            let v: Vec<f64> = row.iter().map(|t| number(t)).collect();
            assert!((v[0] - p.flight.alpha).abs() < 1e-6 && (v[1] - p.coef.cl).abs() < 1e-5 && (v[2] - p.coef.cd).abs() < 1e-6);
            assert!((v[2] - v[3] - v[4]).abs() < 3e-6 && v[5] == 0.0 && (v[7] - v[1] / v[2]).abs() < 0.05, "{v:?}");
            assert!((v[6] - p.coef.cm).abs() < 1e-5);
        }
        assert!(number(rows.last().unwrap()[0]) <= f64::from(r.first_stall.unwrap()));
    }

    #[test]
    fn kept_curves_are_in_the_table() {
        let (r, a, b) = (report("wing", 4.0), Arc::new(report("winglet", 4.0)), Arc::new(report("airliner", 3.0)));
        let kept = [a.clone(), b.clone()];
        let csv = wing_polar(&r, &kept);
        assert!(csv.contains(&a.title(Lang::English)) && !csv.contains(&a.title(Lang::Turkish)), "{}", a.title(Lang::English));
        let (names, rows) = read(&csv);
        assert_eq!(names, ["curve", "alpha_deg", "CL", "CD", "CDi", "CDv", "CD_bodies", "Cm", "L/D"]);
        for (name, r) in [("present", &r), ("kept 1", &*a), ("kept 2", &*b)] {
            let own: Vec<_> = rows.iter().filter(|row| row[0] == name).collect();
            assert_eq!(own.len(), r.attached().count());
            for (row, p) in own.iter().zip(r.attached()) {
                assert!((number(row[2]) - p.coef.cl).abs() < 1e-5 && (number(row[3]) - p.coef.cd).abs() < 1e-6);
                let v = [3, 4, 5, 6].map(|i| number(row[i]));
                assert!((v[0] - v[1] - v[2] - v[3]).abs() < 4e-6 && (v[3] > 0.0) == (name == "kept 2"), "{v:?}");
            }
        }
    }

    #[test]
    fn the_span_loads_add_up_to_the_lift() {
        let r = report("airliner", 3.0);
        let csv = span_loads(&r).unwrap();
        assert!(csv.contains("Angle of attack 3.00 deg") && !csv.contains("not counted"));
        let mut with_box = presets::get("wing").unwrap();
        with_box.objects.push(k3d_geom::scene::Object::new("box", k3d_geom::scene::Shape::Box { size: glam::Vec3::splat(0.3) }));
        let q = Request { scene: Arc::new(with_box), playhead: 0.0, alpha: 3.0, beta: 0.0, settings: Settings::at_re(1e6) };
        assert!(span_loads(&report_for(q).unwrap()).unwrap().contains("not counted"));
        let (names, rows) = read(&csv);
        assert_eq!((names[1], names[6], rows.len()), ("z_m", "cl_c_over_mean_chord", r.now.as_ref().unwrap().strips.len()));
        // One surface after the other, each from port to starboard.
        let main: Vec<[f64; 2]> = rows.iter().filter(|r| r[0] == rows[0][0]).map(|r| [number(r[1]), number(r[6])]).collect();
        assert!(main.windows(2).all(|w| w[1][0] > w[0][0]));
        let area: f64 = main.windows(2).map(|w| 0.5 * (w[0][1] + w[1][1]) * (w[1][0] - w[0][0])).sum();
        // The column is over the mean aerodynamic chord, the coefficient over the area.
        let lift = area * r.plane.reference.chord / r.plane.reference.area;
        let cl = r.now.as_ref().unwrap().coef.cl;
        assert!((lift / cl - 1.0).abs() < 0.15, "{lift} {cl}");
    }

    #[test]
    fn section_polars_read_back_from_both_formats() {
        let r = report("airliner", 3.0);
        let (names, rows) = read(&section_polars(&r)).clone_owned();
        assert_eq!(names[..4], ["section", "Re", "alpha_deg", "cl"]);
        let points: usize = r.sections.iter().flat_map(|s| &s.polars).map(|p| p.points.len()).sum();
        assert_eq!(rows.len(), points);

        let texts = section_texts(&r);
        assert_eq!(texts.len(), r.sections.iter().map(|s| s.polars.len()).sum::<usize>());
        let mut all = rows.iter();
        for ((name, text), polar) in texts.iter().zip(r.sections.iter().flat_map(|s| &s.polars)) {
            assert!(name.is_ascii() && name.contains("_T1_Re"), "{name}");
            let back = Polar::from_text(text).unwrap();
            assert!((back.conditions.re / polar.conditions.re - 1.0).abs() < 0.03 && back.conditions.ncrit == 9.0);
            assert_eq!(back.points.len(), polar.points.len());
            for (a, b) in back.points.iter().zip(&polar.points) {
                let row = all.next().unwrap();
                assert!((a.alpha - b.alpha).abs() < 1e-3 && (a.cl - b.cl).abs() < 1e-4 && (a.cd - b.cd).abs() < 1e-5);
                assert!((number(&row[2]) - b.alpha).abs() < 1e-6 && (number(&row[4]) - b.cd).abs() < 1e-6);
            }
        }
    }

    trait CloneOwned {
        fn clone_owned(self) -> (Vec<String>, Vec<Vec<String>>);
    }

    impl CloneOwned for (Vec<&str>, Vec<Vec<&str>>) {
        fn clone_owned(self) -> (Vec<String>, Vec<Vec<String>>) {
            let own = |v: Vec<&str>| v.into_iter().map(String::from).collect::<Vec<_>>();
            (own(self.0), self.1.into_iter().map(own).collect())
        }
    }

    /// The lines in front of the table have the shape of a file that XFLR5 itself wrote:
    /// programs that read it by line and column find everything in its place.
    #[test]
    fn the_text_has_the_layout_of_xflr5() {
        const XFLR5: [&str; 8] = [
            "xflr5 v6.61",
            "",
            " Calculated polar for: NACA 0009",
            "",
            " 1 1 Reynolds number fixed          Mach number fixed",
            "",
            " xtrf =   1.000 (top)        1.000 (bottom)",
            " Mach =   0.000     Re =     0.100 e 6     Ncrit =   9.000",
        ];
        let r = report("wing", 4.0);
        let (_, text) = &section_texts(&r)[0];
        let lines: Vec<&str> = text.lines().collect();
        let shape = |line: &str| line.chars().map(|c| if c.is_ascii_digit() { '0' } else { c }).collect::<String>();
        for (k, (ours, theirs)) in lines.iter().zip(XFLR5).enumerate().skip(1) {
            let (ours, theirs) = if k == 2 { (&ours[..22], &theirs[..22]) } else { (*ours, theirs) };
            assert_eq!(shape(ours), shape(theirs), "line {k}");
        }
        assert!(lines[8].is_empty() && lines[9].contains("alpha") && lines[10].contains("-----"));
        assert!(lines[11..].iter().all(|l| l.split_whitespace().filter_map(|w| w.parse::<f64>().ok()).count() == 7));
    }

    #[test]
    fn nothing_is_overwritten_without_asking() {
        let folder = std::env::temp_dir().join(format!("kutta3d-export-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let files = |text: &str| vec![("a_Re0.100.txt".to_string(), text.to_string())];
        write_all(&folder, &files("first ş")).unwrap();
        write_all(&folder, &files("second")).unwrap();
        assert_eq!(std::fs::read_to_string(folder.join("a_Re0.100.txt")).unwrap(), "first ş");
        assert_eq!(std::fs::read_to_string(folder.join("a_Re0.100 (2).txt")).unwrap(), "second");
        std::fs::remove_dir_all(&folder).unwrap();
        assert!(write_all(&folder, &files("x")).is_err());
        assert_eq!(field("Kanat, \"sol\""), "\"Kanat, \"\"sol\"\"\"");
    }
}
