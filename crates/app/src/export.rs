//! Tables of the fast analysis for other programs: CSV, and the polar text that XFOIL and XFLR5
//! read. Plain UTF-8 with a point as decimal separator, whatever the language of the interface.

use crate::{
    analysis::{Report, SectionReport},
    app::Studio,
    files,
    i18n::{Lang, Message},
    rotor::{Now, RotorReport, WIDE_BLADE},
};
use std::{
    fmt::Write,
    path::{Path, PathBuf},
    sync::Arc,
};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Table {
    WingPolar,
    Span,
    SectionPolars,
    /// One text file per section and Reynolds number.
    SectionTexts,
    /// Propeller over the advance ratio, helicopter over the speed.
    RotorCurve,
    BladeLoads,
}

impl Table {
    pub const ALL: [Table; 4] = [Table::WingPolar, Table::Span, Table::SectionPolars, Table::SectionTexts];

    /// Those of the page of a rotor.
    pub const ROTOR: [Table; 2] = [Table::RotorCurve, Table::BladeLoads];

    fn file_name(self) -> &'static str {
        match self {
            Table::WingPolar => "wing-polar.csv",
            Table::Span => "span-loads.csv",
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
        out += "# Bodies other than wings are not counted\n";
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
    out += "alpha_deg,CL,CD,CDi,CDv,Cm,L/D\n";
    let named = kept.iter().enumerate().map(|(i, k)| (field(&format!("kept {}", i + 1)), &**k));
    for (name, r) in std::iter::once(("present".to_string(), r)).chain(named) {
        for p in r.attached() {
            let c = p.coef;
            if !kept.is_empty() {
                out += &format!("{name},");
            }
            let _ = writeln!(
                out,
                "{:.2},{:.5},{:.6},{:.6},{:.6},{:.5},{:.3}",
                p.flight.alpha, c.cl, c.cd, c.cdi, c.cdv, c.cm, c.cl / c.cd.max(1e-9)
            );
        }
    }
    out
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

fn rotor_conditions(r: &RotorReport, title: &str) -> String {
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
pub fn rotor_curve(r: &RotorReport, kept: &[Arc<RotorReport>]) -> String {
    let mut out = rotor_conditions(r, if r.flight.is_some() { "power over speed of a helicopter in level flight" } else { "propeller over the advance ratio" });
    for (i, k) in kept.iter().enumerate() {
        out += &rotor_conditions(k, &format!("kept curve {} ({})", i + 1, k.title(Lang::English)));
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
    let mut out = rotor_conditions(r, "load along the blade");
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

/// A name in the folder that is not taken yet: nobody was asked whether to overwrite.
pub fn free_path(folder: &Path, name: &str) -> PathBuf {
    let (stem, extension) = name.rsplit_once('.').unwrap_or((name, "txt"));
    let numbered = (2..).map(|n| folder.join(format!("{stem} ({n}).{extension}")));
    std::iter::once(folder.join(name)).chain(numbered).find(|p| !p.exists()).unwrap_or_else(|| folder.join(name))
}

fn write_all(folder: &Path, files: &[(String, String)]) -> std::io::Result<()> {
    files.iter().try_for_each(|(name, text)| files::write_atomically(&free_path(folder, name), text.as_bytes()))
}

impl Studio {
    /// Ask where to put a table of the fast analysis and write it.
    pub fn export_analysis(&mut self, table: Table) {
        if Table::ROTOR.contains(&table) {
            let Some(r) = crate::panels::rotor::report(self) else { return };
            let kept: Vec<_> = crate::panels::rotor::others(self, &r).into_iter().map(|k| k.0).collect();
            return self.export_csv(table.file_name(), if table == Table::RotorCurve { rotor_curve(&r, &kept) } else { blade_loads(&r) });
        }
        let Some(report) = self.analysis.report.clone() else { return };
        let csv = match table {
            Table::WingPolar => {
                let kept: Vec<_> = self.analysis.kept.iter().chain(&self.analysis.beside).cloned().collect();
                Some(wing_polar(&report, &kept))
            }
            Table::Span => span_loads(&report),
            Table::SectionPolars => Some(section_polars(&report)),
            _ => None,
        };
        if let Some(csv) = csv {
            return self.export_csv(table.file_name(), csv);
        }
        let texts = section_texts(&report);
        if table != Table::SectionTexts || texts.is_empty() {
            return;
        }
        let title = self.lang.t("Polar dosyaları için klasör", "Folder for the polar files");
        let Some(folder) = rfd::FileDialog::new().set_title(title).pick_folder() else { return };
        self.show_message(match write_all(&folder, &texts) {
            Ok(()) => Message::new(format!("{} polar dosyası yazıldı.", texts.len()), format!("{} polar files written.", texts.len())),
            Err(e) => files::cannot_save(e),
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::{Request, Settings, report_for};
    use k3d_aero::foil::Polar;
    use k3d_geom::presets;

    fn report(preset: &str, alpha: f32) -> Report {
        let scene = Arc::new(presets::get(preset).unwrap());
        report_for(Request { scene, playhead: 0.0, alpha, beta: 0.0, settings: Settings::at_re(1e6) }).unwrap()
    }

    /// Column names and rows, as any reader of CSV sees them.
    fn read(csv: &str) -> (Vec<&str>, Vec<Vec<&str>>) {
        assert!(csv.ends_with('\n') && !csv.contains("NaN") && !csv.contains("inf"));
        let mut lines = csv.lines().skip_while(|l| l.starts_with('#'));
        let names: Vec<&str> = lines.next().unwrap().split(',').collect();
        let rows: Vec<Vec<&str>> = lines.map(|l| l.split(',').collect()).collect();
        assert!(!rows.is_empty() && rows.iter().all(|r| r.len() == names.len()));
        (names, rows)
    }

    fn number(text: &str) -> f64 {
        text.parse().unwrap_or_else(|_| panic!("{text} is not a number"))
    }

    #[test]
    fn the_wing_polar_reads_back() {
        let r = report("wing", 4.0);
        let csv = wing_polar(&r, &[]);
        assert!(csv.contains("Re 1000000 ") && csv.contains("not the flow simulation") && csv.contains("First stall at"));
        let (names, rows) = read(&csv);
        assert_eq!(names, ["alpha_deg", "CL", "CD", "CDi", "CDv", "Cm", "L/D"]);
        assert_eq!(rows.len(), r.attached().count());
        for (row, p) in rows.iter().zip(r.attached()) {
            let v: Vec<f64> = row.iter().map(|t| number(t)).collect();
            assert!((v[0] - p.flight.alpha).abs() < 1e-6 && (v[1] - p.coef.cl).abs() < 1e-5 && (v[2] - p.coef.cd).abs() < 1e-6);
            assert!((v[2] - v[3] - v[4]).abs() < 3e-6 && (v[6] - v[1] / v[2]).abs() < 0.05, "{v:?}");
            assert!((v[5] - p.coef.cm).abs() < 1e-5);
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
        assert_eq!(names, ["curve", "alpha_deg", "CL", "CD", "CDi", "CDv", "Cm", "L/D"]);
        for (name, r) in [("present", &r), ("kept 1", &*a), ("kept 2", &*b)] {
            let own: Vec<_> = rows.iter().filter(|row| row[0] == name).collect();
            assert_eq!(own.len(), r.attached().count());
            for (row, p) in own.iter().zip(r.attached()) {
                assert!((number(row[2]) - p.coef.cl).abs() < 1e-5 && (number(row[3]) - p.coef.cd).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn the_span_loads_add_up_to_the_lift() {
        let r = report("airliner", 3.0);
        let csv = span_loads(&r).unwrap();
        assert!(csv.contains("Angle of attack 3.00 deg") && csv.contains("not counted"));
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

    #[test]
    fn the_tables_of_a_rotor_read_back() {
        use crate::rotor::{report_for, tests::{job, preset}};
        let r = report_for(job(preset("propeller"), 0.254, 10.0)).unwrap();
        let kept = [Arc::new(report_for(job(k3d_geom::rotor::RotorParams { blades: 3, ..preset("propeller") }, 0.254, 10.0)).unwrap())];
        let csv = rotor_curve(&r, &[]);
        assert!(csv.contains("0.2540 m, 2 blades") && csv.contains("not the flow simulation"));
        let (names, rows) = read(&csv);
        assert_eq!((names[0], names[4], rows.len()), ("J", "efficiency", r.curve.len()));
        // At rest there is no efficiency.
        assert_eq!(rows[0][4], "");
        for (row, p) in rows.iter().zip(&r.curve).skip(1) {
            assert!((number(row[2]) - p.ct).abs() < 1e-5 && (number(row[5]) - p.thrust).abs() < 1e-4);
        }
        let csv = rotor_curve(&r, &kept);
        let (names, rows) = read(&csv);
        assert!(names[0] == "curve" && rows.iter().filter(|r| r[0] == "kept 1").count() == kept[0].curve.len());
        let csv = blade_loads(&r);
        let (names, rows) = read(&csv);
        let Now::Axial(a) = &r.now else { panic!() };
        assert!(names[9] == "thrust_N_per_m_all_blades" && rows.len() == a.rings.len());

        let h = report_for(job(preset("helicopter"), 7.7, 30.0)).unwrap();
        let csv = rotor_curve(&h, &[]);
        let (names, rows) = read(&csv);
        assert_eq!((names[0], names[1]), ("speed_m_s", "power_W"));
        for row in &rows {
            let v: Vec<f64> = row.iter().map(|t| number(t)).collect();
            assert!((v[2] + v[3] + v[4] + v[5] - v[1]).abs() < 0.1, "{row:?}");
        }
        assert_eq!(read(&blade_loads(&h)).1.len(), 36 * 24);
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
