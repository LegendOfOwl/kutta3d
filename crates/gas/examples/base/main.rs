//! Behind the blunt end of a cylinder faster than sound, against Herrin and Dutton (AIAA Journal 32, 1994):
//! `cargo run --release -p k3d-gas --example base -- out=FOLDER/name cells=60 until=60 ...`, see `read`. A run that stops at its `limit`
//! (seconds) goes on when it is called again.

mod case;
mod measure;
mod pictures;

use case::Case;
use k3d_gas::les::{Order, Sensor};
use measure::Measured;
use std::{fmt::Write as _, io::Write as _, time::Instant};

struct Wish {
    case: Case,
    out: String,
    limit: f64,
    /// Steps in every submission, 0: as many as the card can do.
    batch: u32,
}

fn read() -> Wish {
    let (mut c, mut out, mut limit, mut batch) = (Case::default(), "base".to_string(), 280.0, 0);
    for a in std::env::args().skip(1) {
        let (key, v) = a.split_once('=').unwrap_or_else(|| panic!("{a}: name=value"));
        let x = || v.parse::<f64>().unwrap_or_else(|_| panic!("{a}: not a number"));
        match key {
            "out" => out = v.into(),
            "limit" => limit = x(),
            "batch" => batch = x() as u32,
            "mach" => c.mach = x(),
            "cells" => c.cells = x(),
            "order" => c.scheme.order = [Order::Limited, Order::Third, Order::Fifth][(x() as usize) / 2],
            "low" => c.scheme.low = x() > 0.0,
            "stages" => c.scheme.stages = x() as usize,
            "sensor" => c.scheme.sensor = [Sensor::Squeeze, Sensor::Pressure, Sensor::Bend][x() as usize],
            "jump" => c.scheme.jump = x() as f32,
            "strong" => c.scheme.strong = x() as f32,
            "cfl" => c.scheme.cfl = x(),
            "thick" => c.thick = x(),
            "noise" => c.noise = x() as f32,
            "reynolds" => c.reynolds = x(),
            "seed" => c.seed = x() as u64,
            "shift" => c.shift = v.split_once(',').map(|(a, b)| [a.parse().unwrap(), b.parse().unwrap()]).unwrap(),
            "side" => c.side = x(),
            "fine" => c.fine = x(),
            "end" => c.end = x(),
            "growth" => c.growth = x(),
            "ahead" => c.ahead = x(),
            "settle" => c.settle = x(),
            "block" => c.block = x(),
            "until" => c.until = x(),
            "quiet" => c.quiet = x(),
            _ => panic!("{key}: unknown"),
        }
    }
    Wish { case: c, out, limit, batch }
}

fn main() {
    let Wish { case, out, limit, batch } = read();
    let mut les = case.flow(&k3d_sim::gpu::headless().unwrap());
    les.batch = (batch > 0).then_some(batch);
    let mut seen = Measured::new(les.space.clone(), case.mach);
    let [flow_file, seen_file] = ["flow", "seen"].map(|e| format!("{out}.{e}"));
    if let (Ok(flow), Ok(old)) = (std::fs::read(&flow_file), std::fs::read(&seen_file)) {
        les.load(&flow).unwrap();
        seen.load(&bytemuck::pod_collect_to_vec::<u8, f64>(&old));
    }
    let cells = les.space.cells() as f64;
    println!(
        "{out} | Mach {}, {} cells per diameter, {:?} = {:.2} M cells, {:.0} MB on the card, {:?}, layer {:.3} R, noise {}, shift {:?}, side {}, walls {:?}, from {:.1} D/U",
        case.mach, case.cells, les.space.n(), cells / 1e6, les.memory() as f64 / 1e6, case.scheme, case.thick, case.noise, case.shift, case.side, les.walls(), les.time / case.unit()
    );
    let (mut rows, mut told, mut worked, mut steps, mut helped, mut blocks) = (String::new(), Instant::now(), 0.0, 0.0, [0.0; 2], seen.blocks.len());
    let done = case.run(&mut les, &mut seen, limit, |now, b, seen| {
        let (cp, some) = (seen.base_now(b), f64::from(b.steps));
        (worked, steps) = (worked + b.seconds, steps + some);
        helped = [helped[0] + b.helped.faces as f64, helped[1] + b.helped.cells as f64];
        let _ = writeln!(rows, "{now:.4},{cp:.5},{},{}", b.helped.faces as f64 / some, b.helped.cells as f64 / some);
        if seen.blocks.len() > blocks {
            blocks = seen.blocks.len();
            println!("  block to {now:.0} D/U: {:.4?}", seen.blocks[blocks - 1]);
        }
        if told.elapsed().as_secs() >= 20 {
            println!("  {now:.1} D/U, base Cp {cp:.4}, {:.3} billion cells a second", steps * cells / worked / 1e9);
            told = Instant::now();
        }
    });
    println!(
        "{steps} steps, {:.3} billion cells a second, {:.1} faces and {:.2} cells helped a step, now at {:.1} D/U",
        steps * cells / worked / 1e9, helped[0] / 2.0 / steps, helped[1] / steps, les.time / case.unit()
    );
    std::fs::OpenOptions::new().create(true).append(true).open(format!("{out}-time.csv")).unwrap().write_all(rows.as_bytes()).unwrap();
    if !seen.blocks.is_empty() {
        seen.report();
        pictures::means(&out, seen.means(), les.space.n()[0]);
    }
    pictures::slices(&out, &les, &[1.0, 2.0]);
    std::fs::write(flow_file, les.save()).unwrap();
    std::fs::write(seen_file, bytemuck::cast_slice(&seen.save())).unwrap();
    println!("{}", if done { "DONE" } else { "GO ON" });
}
