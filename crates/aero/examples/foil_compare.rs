//! `foil_compare [folder] [-v]`: solves every reference polar `foil_<name>_re<number>.csv`
//! on its own section `foil_<name>.dat` and prints the differences; `-v` every angle, `-p`
//! panels on the points of the file instead of our own.
//!
//! Deep in stall the reference sometimes lands on a second, attached solution with next to no
//! lift and drag, or on zero drag. Such points are left out and counted as `ghosts`. The last
//! line repeats the sums for angles from -4 to 10, where no section here is stalled.

use k3d_aero::foil::*;
use std::time::Instant;

fn outline(text: &str) -> Vec<[f64; 2]> {
    text.lines().filter_map(|l| {
        let mut w = l.split_whitespace().map(str::parse::<f64>);
        Some([w.next()?.ok()?, w.next()?.ok()?])
    }).collect()
}

fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let verbose = args.iter().any(|a| a == "-v");
    let same = args.iter().any(|a| a == "-p");
    let dir = args.iter().find(|a| !a.starts_with('-')).map_or("validation/xflr5", String::as_str);
    let mut files: Vec<_> = std::fs::read_dir(dir).map_err(|e| format!("{dir}: {e}"))?.flatten().map(|f| f.path()).collect();
    files.sort();
    println!("Differences to the reference, rms / largest. cd in 1e-4, relative cd in %.");
    println!("{:<18} {:>5} {:>7} {:>6} {:>15} {:>13} {:>13} {:>15} {:>15} {:>15} {:>13} {:>6}", "polar", "n", "missing", "ghosts", "cl", "cd", "cd %", "cm", "xtr top", "xtr bottom", "clmax ref ours", "ms");
    let (mut sums, mut inner, mut inside) = ([0.0; 6], [0.0; 6], 0);
    let (mut count, mut missing, mut total) = (0, 0, 0.0);
    for path in files {
        let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or_default().to_string();
        let Some((name, re)) = stem.strip_prefix("foil_").and_then(|s| s.split_once("_re")) else { continue };
        if path.extension().is_none_or(|e| e != "csv") {
            continue;
        }
        let read = |p: &std::path::Path| std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()));
        let reference = Polar::from_text(&read(&path)?)?;
        let points = outline(&read(&path.with_file_name(format!("foil_{name}.dat")))?);
        let foil = if same { Foil::on_points(&points)? } else { Foil::new(&points)? };
        // "1e6", "1e6_trip5", "2e5_ncrit5".
        let mut words = re.split('_');
        let re = words.next().and_then(|w| w.parse().ok()).ok_or_else(|| format!("No Reynolds number in {stem}"))?;
        let mut c = Conditions { re, ..Default::default() };
        for w in words {
            if let Some(v) = w.strip_prefix("trip").and_then(|v| v.parse::<f64>().ok()) {
                c.trip = [v / 100.0; 2];
            } else if let Some(v) = w.strip_prefix("ncrit").and_then(|v| v.parse().ok()) {
                c.ncrit = v;
            } else {
                return Err(format!("{stem}: what is {w}?"));
            }
        }
        let alphas: Vec<f64> = (0..=52).map(|i| -8.0 + 0.5 * i as f64).collect();
        let t = Instant::now();
        let ours = polar(&foil, &c, &alphas);
        let ms = t.elapsed().as_secs_f64() * 1e3;
        total += ms;
        let best = |p: &Polar| p.points.iter().map(|p| p.cl).fold(-9.0, f64::max);
        let (mut rms, mut max, mut n) = ([0.0; 6], [0.0f64; 6], 0);
        let mut lost = Vec::new();
        let mut ghosts = 0;
        for r in &reference.points {
            if r.cd < 5e-4 || (r.alpha.abs() > 8.0 && r.cd < 0.006) {
                ghosts += 1;
                continue;
            }
            let Some(p) = ours.points.iter().find(|p| (p.alpha - r.alpha).abs() < 1e-6) else {
                lost.push(r.alpha);
                continue;
            };
            let d = [p.cl - r.cl, (p.cd - r.cd) * 1e4, (p.cd / r.cd - 1.0) * 100.0, p.cm - r.cm, p.xtr[0] - r.xtr[0], p.xtr[1] - r.xtr[1]];
            for k in 0..6 {
                rms[k] += d[k] * d[k];
                sums[k] += d[k] * d[k];
                max[k] = max[k].max(d[k].abs());
                if (-4.0..=10.0).contains(&r.alpha) {
                    inner[k] += d[k] * d[k];
                }
            }
            inside += (-4.0..=10.0).contains(&r.alpha) as usize;
            n += 1;
            if verbose {
                println!("  {:6.2}  cl {:8.4} {:8.4}  cd {:8.5} {:8.5}  cm {:8.4} {:8.4}  top {:.4} {:.4}  bottom {:.4} {:.4}", r.alpha, r.cl, p.cl, r.cd, p.cd, r.cm, p.cm, r.xtr[0], p.xtr[0], r.xtr[1], p.xtr[1]);
            }
        }
        count += n;
        missing += lost.len();
        let v = |k: usize| (rms[k] / n.max(1) as f64).sqrt();
        println!(
            "{:<18} {:>5} {:>7} {:>6} {:>7.4} {:>7.4} {:>6.1} {:>6.1} {:>6.1} {:>6.1} {:>7.4} {:>7.4} {:>7.4} {:>7.4} {:>7.4} {:>7.4} {:>6.3} {:>6.3} {:>6.0}",
            format!("{name} {re}"), n, lost.len(), ghosts, v(0), max[0], v(1), max[1], v(2), max[2], v(3), max[3], v(4), max[4], v(5), max[5], best(&reference), best(&ours), ms
        );
        if verbose && !lost.is_empty() {
            println!("  not converged here: {lost:?}");
        }
    }
    let v = |k: usize| (sums[k] / count.max(1) as f64).sqrt();
    println!("all: {count} angles, {missing} missing, rms cl {:.4}, cd {:.1}e-4 ({:.1} %), cm {:.4}, xtr {:.4} {:.4}; {total:.0} ms", v(0), v(1), v(2), v(3), v(4), v(5));
    let v = |k: usize| (inner[k] / inside.max(1) as f64).sqrt();
    println!("-4 to 10 degrees: {inside} angles, rms cl {:.4}, cd {:.1}e-4 ({:.1} %), cm {:.4}, xtr {:.4} {:.4}", v(0), v(1), v(2), v(3), v(4), v(5));
    Ok(())
}
