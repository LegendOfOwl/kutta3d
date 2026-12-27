//! Bodies of triangles faster than sound: pressure drag by parts with its spread, and pictures.
//! `cargo run --release -p k3d-gas --example body -- shape=rm10 out=FOLDER/name mach=2 cells=40 ...`, see `read`. Lengths in diameters. A run
//! that stops at its `limit` (seconds) goes on when it is called again.

mod loads;
#[path = "../base/pictures.rs"]
#[allow(dead_code)]
mod pictures;
#[allow(dead_code)]
mod shape;

use k3d_gas::les::{Fit, Les, Mesh, Scheme, Wind, calm};
use k3d_geom::rocket::RocketParams;
use loads::{Loads, loads, mean};
use std::{f64::consts::PI, time::Instant};

struct Wish {
    out: String,
    shape: String,
    fit: Fit,
    /// Over the diameter, for the friction on the skin; 0: none.
    reynolds: f64,
    /// Millions of cells at most.
    budget: f64,
    /// Means start, blocks of them, the end, in diameters over speed.
    settle: f64,
    block: f64,
    until: f64,
    limit: f64,
    /// Slices for pictures, along x.
    at: Vec<f64>,
}

fn read() -> Wish {
    let fit = Fit { across: 1.0, cells: 40.0, mach: 2.0, wake: 2.5, shift: [0.19, -0.31] };
    let mut w = Wish { out: "body".into(), shape: "rm10".into(), fit, reynolds: 0.0, budget: 45.0, settle: 45.0, block: 10.0, until: 85.0, limit: 560.0, at: vec![] };
    for a in std::env::args().skip(1) {
        let (key, v) = a.split_once('=').unwrap_or_else(|| panic!("{a}: name=value"));
        let x = |v: &str| v.parse::<f64>().unwrap_or_else(|_| panic!("{a}: not a number"));
        match key {
            "out" => w.out = v.into(),
            "shape" => w.shape = v.into(),
            "mach" => w.fit.mach = x(v),
            "cells" => w.fit.cells = x(v),
            "wake" => w.fit.wake = x(v),
            "reynolds" => w.reynolds = x(v),
            "budget" => w.budget = x(v),
            "settle" => w.settle = x(v),
            "block" => w.block = x(v),
            "until" => w.until = x(v),
            "limit" => w.limit = x(v),
            "at" => w.at = v.split(',').map(x).collect(),
            _ => panic!("{key}: unknown"),
        }
    }
    w
}

fn body(name: &str) -> Mesh {
    match name {
        "rm10" => shape::rm10(true),
        "rm10-alone" => shape::rm10(false),
        "rocket" => shape::rocket(&RocketParams::default()),
        _ => panic!("{name}: unknown"),
    }
}

fn main() {
    let begin = Instant::now();
    let w = read();
    let body = body(&w.shape);
    let mach = w.fit.mach;
    let (fit, space) = w.fit.within(&body, (w.budget * 1e6) as usize).unwrap_or_else(|e| panic!("{e}"));
    let gpu = k3d_sim::gpu::headless().unwrap();
    let scheme = Scheme { means: false, ..Scheme::default() };
    let viscosity = if w.reynolds > 0.0 { mach / w.reynolds } else { 0.0 };
    let wind = Wind { viscosity, ..Wind::along_x(mach) };
    let mut les = Les::new(&gpu.device, &gpu.queue, space, scheme, wind, &body, &|_| calm([mach, 0.0, 0.0])).unwrap();
    let cells = les.space.cells() as f64;
    println!(
        "{} | {} at Mach {mach}, Reynolds number {:.2e}, {:.1} cells per diameter, {:?} = {:.1} M cells, {:.0} MB on the card, walls {:?}, ready after {:.0} s",
        w.out, w.shape, w.reynolds, fit.cells, les.space.n(), cells / 1e6, les.memory() as f64 / 1e6, les.walls(), begin.elapsed().as_secs_f64()
    );
    let [flow_file, seen_file] = ["flow", "seen"].map(|e| format!("{}.{e}", w.out));
    let mut blocks: Vec<Loads> = vec![];
    let mut minutes = 0.0;
    if let (Ok(flow), Ok(old)) = (std::fs::read(&flow_file), std::fs::read(&seen_file)) {
        les.load(&flow).unwrap();
        let old: Vec<f64> = bytemuck::pod_collect_to_vec(&old);
        minutes = old[0];
        blocks = old[1..].chunks_exact(9).map(|b| std::array::from_fn(|p| std::array::from_fn(|a| b[3 * p + a]))).collect();
    }
    let unit = 1.0 / mach;
    let (mut told, mut last, mut worked, mut steps, mut helped, mut done) = (Instant::now(), 0.0, 0.0, 0.0, [0; 2], false);
    while !done && begin.elapsed().as_secs_f64() < w.limit {
        let now = les.time / unit;
        let averaging = now >= w.settle * (1.0 - 1e-9);
        let goal = if averaging { w.settle + w.block * (((now - w.settle) / w.block + 1e-6).floor() + 1.0) } else { w.settle };
        let b = les.advance(goal * unit, if averaging { 4 } else { 0 }, &[]);
        (worked, steps) = (worked + b.seconds, steps + f64::from(b.steps));
        helped = [helped[0] + b.helped.faces, helped[1] + b.helped.cells];
        let now = les.time / unit;
        if averaging && now >= goal - 1e-6 {
            blocks.push(loads(&les, mach, 0.25 * PI));
            les.clear_sums();
            println!("  block to {now:.0} D/U: along x {:.4?}", blocks[blocks.len() - 1].map(|p| p[0]));
            let spent = begin.elapsed().as_secs_f64();
            done = now >= w.until - 1e-6;
            if spent + 1.05 * (spent - last) > w.limit {
                break;
            }
            last = spent;
        }
        if told.elapsed().as_secs() >= 20 {
            println!("  {now:.1} D/U, {:.3} billion cells a second", steps * cells / worked / 1e9);
            told = Instant::now();
        }
    }
    minutes += begin.elapsed().as_secs_f64() / 60.0;
    println!("{steps} steps, {:.3} billion cells a second, {} faces and {} cells helped, now at {:.1} D/U", steps * cells / worked / 1e9, helped[0] / 2, helped[1], les.time / unit);
    if !blocks.is_empty() {
        println!("RESULT {} blocks of {} D/U, {minutes:.1} minutes, coefficients on the frontal area", blocks.len(), w.block);
        for (k, name) in shape::PARTS.iter().enumerate() {
            let [x, y, z] = [0, 1, 2].map(|a| mean(&blocks, |b| b[k][a]));
            println!("  {name}: along the wind {:.4} +- {:.4}, across {:+.4} +- {:.4}, {:+.4} +- {:.4}", x[0], x[1], y[0], y[1], z[0], z[1]);
        }
        let all = mean(&blocks, |b| b.iter().map(|p| p[0]).sum());
        println!("  all pressure drag {:.4} +- {:.4}", all[0], all[1]);
    }
    pictures::slices(&w.out, &les, &w.at);
    std::fs::write(flow_file, les.save()).unwrap();
    let mut seen = vec![minutes];
    seen.extend(blocks.iter().flatten().flatten());
    std::fs::write(seen_file, bytemuck::cast_slice(&seen)).unwrap();
    println!("{}", if done { "DONE" } else { "GO ON" });
}
