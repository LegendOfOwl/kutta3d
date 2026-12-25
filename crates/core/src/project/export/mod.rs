//! Tables for other programs: CSV, and the polar text that XFOIL and XFLR5 read. Plain UTF-8 with a point as decimal
//! separator, whatever the language of the interface. Here those of wings and of the flow simulation.

pub mod rotor;

use crate::{
    analysis::wing::{Report, SectionReport},
    flow::metrics::Metrics,
    project::files,
    text::Lang,
};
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
    /// Propeller over the advance ratio, helicopter over the speed.
    RotorCurve,
    BladeLoads,
}

impl Table {
    pub fn file_name(self) -> &'static str {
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
