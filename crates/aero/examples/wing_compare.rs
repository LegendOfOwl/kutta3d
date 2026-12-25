//! Differences against XFLR5 6.61 reference files in `validation/xflr5` (run from the
//! workspace root; another directory may be given). Geometry comes from the plane XML files
//! next to them, section data from XFLR5's own foil polars, so that only the wing methods
//! differ. A reference file is `wing_*.csv` or `plane_*.csv` with a header holding alpha
//! and any of cl, cdi (or icd), cdv (or pcd), cd (or tcd), cm; the plane is the one whose
//! name occurs in the file name.

use k3d_aero::foil::Point;
use k3d_aero::wing::*;
use std::fs;
use std::path::Path;

/// XFLR5 polars of one foil, interpolated in alpha and in log Re.
struct Table(Vec<(f64, Vec<Point>)>);

fn rows(text: &str) -> (Vec<String>, Vec<Vec<f64>>) {
    let mut lines = text.lines().filter(|l| !l.trim().is_empty() && !l.starts_with('#'));
    let head: Vec<String> = lines
        .next()
        .unwrap_or("")
        .split([',', ';'])
        .map(|h| h.trim().to_lowercase())
        .collect();
    let body = lines
        .map(|l| l.split([',', ';']).map(|v| v.trim().parse().unwrap_or(f64::NAN)).collect())
        .collect();
    (head, body)
}

impl Table {
    fn load(dir: &Path, foil: &str) -> Table {
        let mut out = Vec::new();
        for (tag, re) in [("1e5", 1e5), ("2e5", 2e5), ("5e5", 5e5), ("1e6", 1e6), ("3e6", 3e6)] {
            let Ok(text) = fs::read_to_string(dir.join(format!("foil_naca{foil}_re{tag}.csv"))) else { continue };
            let (head, body) = rows(&text);
            let col = |n: &str| head.iter().position(|h| h == n);
            let (Some(a), Some(cl), Some(cd), Some(cm)) = (col("alpha"), col("cl"), col("cd"), col("cm")) else { continue };
            let points = body
                .iter()
                .map(|r| Point { alpha: r[a], cl: r[cl], cd: r[cd], cm: r[cm], xtr: [1.0; 2], ..Default::default() })
                .collect();
            out.push((re, points));
        }
        Table(out)
    }

    fn one(points: &[Point], alpha: f64) -> Point {
        let i = points.partition_point(|p| p.alpha < alpha).clamp(1, points.len() - 1);
        let (a, b) = (points[i - 1], points[i]);
        let t = ((alpha - a.alpha) / (b.alpha - a.alpha)).clamp(0.0, 1.0);
        let l = |x: f64, y: f64| x + (y - x) * t;
        Point { alpha, cl: l(a.cl, b.cl), cd: l(a.cd, b.cd), cm: l(a.cm, b.cm), ..a }
    }
}

impl Sections for Table {
    fn at(&self, _eta: f64, re: f64, alpha: f64) -> Option<Point> {
        let n = self.0.len();
        if n == 0 {
            return None;
        }
        let i = self.0.partition_point(|p| p.0 < re).clamp(1.min(n - 1), n - 1);
        let (lo, hi) = (&self.0[i.saturating_sub(1)], &self.0[i]);
        let t = if hi.0 > lo.0 { ((re / lo.0).ln() / (hi.0 / lo.0).ln()).clamp(0.0, 1.0) } else { 0.0 };
        let (a, b) = (Self::one(&lo.1, alpha), Self::one(&hi.1, alpha));
        let l = |x: f64, y: f64| x + (y - x) * t;
        Some(Point { cl: l(a.cl, b.cl), cd: l(a.cd, b.cd), cm: l(a.cm, b.cm), ..a })
    }
}

fn tag<'a>(s: &'a str, name: &str) -> Option<&'a str> {
    let a = s.find(&format!("<{name}>"))? + name.len() + 2;
    let b = a + s[a..].find(&format!("</{name}>"))?;
    Some(s[a..b].trim())
}

/// Camber slope of a NACA four digit section.
fn camber(foil: &str) -> Vec<[f64; 2]> {
    let digit = |i: usize| foil.as_bytes().get(i).map_or(0.0, |c| f64::from(c - b'0'));
    let (m, p) = (digit(0) / 100.0, digit(1) / 10.0);
    if foil.len() != 4 || m == 0.0 || p == 0.0 {
        return Vec::new();
    }
    (0..=100)
        .map(|i| {
            let x = i as f64 / 100.0;
            let d = if x < p { p * p } else { (1.0 - p) * (1.0 - p) };
            [x, 2.0 * m / d * (p - x)]
        })
        .collect()
}

/// Single trapezoidal or multi-section wing of an XFLR5 plane file.
fn read_plane(xml: &str) -> Option<(Airplane, String)> {
    let mut stations: Vec<Station> = Vec::new();
    let mut foil = String::new();
    let (mut y, mut height) = (0.0, 0.0);
    let mut dihedral: f64 = 0.0;
    for part in xml.split("<Section>").skip(1) {
        let num = |n: &str| tag(part, n).and_then(|v| v.parse::<f64>().ok());
        foil = tag(part, "Right_Side_FoilName")?.chars().filter(char::is_ascii_digit).collect();
        let next = num("y_position")?;
        height += (next - y) * dihedral.to_radians().sin();
        let z = stations.last().map_or(0.0, |s| s.le[2]) + (next - y) * dihedral.to_radians().cos();
        (y, dihedral) = (next, num("Dihedral")?);
        let mut st = Station::new([num("xOffset")?, height, z], num("Chord")?, num("Twist")?, 0.0);
        st.camber = camber(&foil);
        stations.push(st);
    }
    let (mut area, mut moment) = (0.0, 0.0);
    for w in stations.windows(2) {
        let d = w[1].le[2] - w[0].le[2];
        let (a, b) = (w[0].chord, w[1].chord);
        area += d * (a + b);
        moment += 2.0 * d * (a * a + a * b + b * b) / 3.0;
    }
    let span = 2.0 * stations.last()?.le[2];
    let reference = Reference { area, chord: moment / area, span, point: [0.0; 3] };
    let surfaces = vec![Surface { stations, symmetric: true, ..Default::default() }];
    Some((Airplane { surfaces, reference, mass: None, bodies: vec![] }, foil))
}

fn main() -> Result<(), String> {
    let dir = std::env::args().nth(1).unwrap_or_else(|| "validation/xflr5".into());
    let dir = Path::new(&dir);
    let mut files: Vec<_> = fs::read_dir(dir)
        .map_err(|e| format!("{}: {e}", dir.display()))?
        .filter_map(|e| e.ok()?.file_name().into_string().ok())
        .filter(|n| (n.starts_with("wing_") || n.starts_with("plane_")) && n.ends_with(".csv"))
        .collect();
    files.sort();
    let mut planes: Vec<_> = fs::read_dir(dir.join("../script/plane"))
        .map(|d| d.filter_map(|e| fs::read_to_string(e.ok()?.path()).ok()).collect())
        .unwrap_or_default();
    planes.sort();
    let geometry: Vec<(String, Airplane, String)> = planes
        .iter()
        .filter_map(|x| {
            let (p, foil) = read_plane(x)?;
            Some((tag(x, "Name")?.to_lowercase(), p, foil))
        })
        .collect();
    if files.is_empty() {
        // No results to compare with yet: print ours for the reference geometries.
        println!("no wing_*.csv or plane_*.csv in {}; own results at Re(MAC) 1e6:", dir.display());
        println!("plane        alpha    VLM CL    CDi      CDv      Cm(LE)   | LLT CL    CDi      CDv");
        for (name, p, foil) in &geometry {
            let t = Table::load(dir, foil);
            let speed = 1e6 * 1.5e-5 / p.reference.chord;
            for alpha in [0.0, 4.0, 8.0] {
                let f = Flight { speed, ..Flight::at(alpha) };
                let c = vortex_lattice(p, &[&t], &f, &options())?.coef;
                let l = lifting_line(p, &t, &f);
                let l = l.map_or("-".into(), |l| format!("{:.4}   {:.5}  {:.5}", l.cl, l.cdi, l.cdv));
                println!("{name:12} {alpha:5.1}  {:8.4} {:8.5} {:8.5} {:8.4}  | {l}", c.cl, c.cdi, c.cdv, c.cm);
            }
        }
        return Ok(());
    }
    println!("file, alpha, quantity: ours / XFLR5 (difference)");
    for file in files {
        let low = file.to_lowercase();
        let Some((_, plane, foil)) = geometry.iter().find(|g| low.contains(&g.0)) else {
            println!("{file}: no matching plane geometry");
            continue;
        };
        let table = Table::load(dir, foil);
        let (head, body) = rows(&fs::read_to_string(dir.join(&file)).map_err(|e| e.to_string())?);
        let col = |names: &[&str]| head.iter().position(|h| names.contains(&h.as_str()));
        let Some(ia) = col(&["alpha"]) else {
            println!("{file}: no alpha column");
            continue;
        };
        let line = low.contains("llt");
        for row in body.iter().filter(|r| r.len() == head.len() && r[ia].abs() < 30.0) {
            let speed = col(&["qinf", "speed", "v"]).map_or(1e6 * 1.5e-5 / plane.reference.chord, |i| row[i]);
            let f = Flight { speed, ..Flight::at(row[ia]) };
            let (cl, cdi, cdv, cm) = if line {
                let l = lifting_line(plane, &table, &f)?;
                (l.cl, l.cdi, l.cdv, l.cm)
            } else {
                let c = vortex_lattice(plane, &[&table], &f, &options())?.coef;
                (c.cl, c.cdi, c.cdv, c.cm)
            };
            print!("{file} {:5.1}", row[ia]);
            // Inviscid parts first: they do not depend on the section data.
            for (name, keys, ours) in [
                ("CL", &["cl"][..], cl),
                ("CDi", &["cdi", "icd"][..], cdi),
                ("CDv", &["cdv", "pcd"][..], cdv),
                ("CD", &["cd", "tcd"][..], cdi + cdv),
                ("Cm", &["cm", "gcm"][..], cm),
            ] {
                if let Some(i) = col(keys) {
                    print!("  {name} {ours:.5}/{:.5} ({:+.5})", row[i], ours - row[i]);
                }
            }
            println!();
        }
    }
    Ok(())
}

/// The reference cases use 13 chordwise and 20 spanwise panels.
fn options() -> Options {
    Options { chordwise: 13, spanwise: 20, ..Default::default() }
}
