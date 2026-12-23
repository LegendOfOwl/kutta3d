//! `foil_polar <naca|file> <re> [ncrit] [mach] [from to step] [panels]`: prints a polar.

use k3d_aero::foil::*;
use std::time::Instant;

fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let num = |i: usize, d: f64| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let name = args.first().map_or("0012", String::as_str);
    let foil = match std::fs::read_to_string(name) {
        Ok(text) => {
            let p: Vec<[f64; 2]> = text.lines().filter_map(|l| {
                let mut w = l.split([' ', ',', '\t']).filter(|w| !w.is_empty()).map(str::parse::<f64>);
                Some([w.next()?.ok()?, w.next()?.ok()?])
            }).collect();
            Foil::new(&p)?
        }
        Err(_) => Foil::naca(name)?,
    };
    let c = Conditions { re: num(1, 1e6), ncrit: num(2, 9.0), mach: num(3, 0.0), ..Default::default() };
    let (from, to, step) = (num(4, -5.0), num(5, 20.0), num(6, 1.0).abs().max(0.01));
    let alphas: Vec<f64> = (0..=((to - from) / step).round() as i32).map(|i| from + i as f64 * step).collect();
    let foil = if args.len() > 7 { foil.with_panels(num(7, 160.0) as usize)? } else { foil };
    println!("{:?}", foil.facts());
    let t = Instant::now();
    let p = polar(&foil, &c, &alphas);
    let ms = t.elapsed().as_secs_f64() * 1e3;
    print!("{}", p.to_text(name));
    println!("{} of {} angles in {ms:.0} ms", p.points.len(), alphas.len());
    Ok(())
}
