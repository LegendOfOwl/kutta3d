//! Turbulent flow faster than sound without a window: makes a recording, and pictures and films of one.
//! `cargo run --release -p k3d-core --example fast -- make=FILE.k3rec level=normal mach=2 alpha=0 seconds=10`, then
//! `... -- show=FILE.k3rec out=FOLDER at=2.0,2.017`.

use k3d_core::{
    flow::{
        fast::{Case, Desk, Level, Phase, Plan, Run, Show, known_drag},
        gpu::{Card, Cards},
    },
    project::{files, film},
    text::Lang,
};
use k3d_geom::presets;
use k3d_render::Renderer;
use std::{collections::HashMap, path::Path, sync::Arc, time::Instant};

fn main() {
    let args: HashMap<String, String> = std::env::args().skip(1).filter_map(|a| a.split_once('=').map(|(k, v)| (k.into(), v.into()))).collect();
    let text = |k: &str, d: &str| args.get(k).cloned().unwrap_or(d.into());
    let number = |k: &str, d: f32| args.get(k).map_or(d, |v| v.parse().unwrap_or_else(|_| panic!("{k}: not a number")));
    let card = Cards::new(&k3d_sim::gpu::Wanted::from_env(), false).open().unwrap_or_else(|e| panic!("{}", e.text(Lang::English)));
    let alpha = number("alpha", 0.0);
    if let Some(file) = args.get("make") {
        let level = match text("level", "normal").as_str() {
            "draft" => Level::Draft,
            "normal" => Level::Normal,
            "fine" => Level::Fine,
            other => panic!("{other}: no such level"),
        };
        let scene = Arc::new(presets::get(&text("preset", "rocket")).expect("a preset"));
        let case = Case { scene, mach: number("mach", 2.0).into(), alpha };
        make(&card, case, level, number("seconds", 10.0), Path::new(file));
    }
    if let Some(file) = args.get("show") {
        let tape = files::open(Path::new(file)).unwrap_or_else(|e| panic!("{}", e.text(Lang::English))).1.tape.expect("a recording");
        let size = [number("w", 1600.0) as u32, number("h", 900.0) as u32];
        let mut show = Show::new(&card.device, &card.queue, Renderer::new(&card.device, &card.queue), tape).expect("of fast flow");
        show.render().resize(size[0], size[1]);
        if let Some(view) = args.get("view") {
            film::patch_view(&mut show.view, &serde_json::from_str(view).unwrap()).unwrap();
        }
        let (out, name) = (text("out", "."), text("name", "fast"));
        let cameras = [("front", -0.75, 0.30), ("side", 0.0, 0.05), ("behind", 2.45, 0.32)];
        let mut told = vec![];
        for (k, at) in text("at", "").split(',').filter(|t| !t.is_empty()).map(|t| t.parse::<f32>().unwrap()).enumerate() {
            for (from, yaw, pitch) in cameras {
                show.camera = show.look_from(yaw, pitch);
                show.camera.dist *= number("near", 1.0);
                show.camera.target.x += show.length() * number("x", 0.0);
                let picture = show.picture(at).unwrap();
                image::save_buffer(format!("{out}/{name}-{k}-{from}.png"), &picture, size[0], size[1], image::ColorType::Rgba8).unwrap();
                let clock = Instant::now();
                for i in 0..60 {
                    show.draw(at + 0.004 * (i + 1) as f32);
                    let _ = card.device.poll(wgpu::PollType::wait_indefinitely());
                }
                told.push(60.0 / clock.elapsed().as_secs_f32());
            }
        }
        println!("pictures a second: {told:.0?}");
    }
}

fn make(card: &Card, case: Case, level: Level, seconds: f32, file: &Path) {
    let clock = Instant::now();
    let mut desk = Desk::default();
    let cost = loop {
        if let (Some(costs), true) = desk.costs(&case) {
            break costs[level as usize].clone().unwrap_or_else(|e| panic!("{}", e.text(Lang::English)));
        }
    };
    println!("fast analysis {:?}", known_drag(&case, 1.0));
    let plan = Plan::new(case, level, seconds).unwrap_or_else(|e| panic!("{}", e.text(Lang::English)));
    let cells = plan.cells();
    println!("{:.1} M cells, {:.1} per diameter; box {:.1} M, shocks {:.1} M", cells[0] as f32 / 1e6, plan.fineness(), cells[1] as f32 / 1e6, cells[2] as f32 / 1e6);
    let mut run = Run::new(&card.device, &card.queue, Renderer::new(&card.device, &card.queue), plan).unwrap_or_else(|e| panic!("{}", e.text(Lang::English)));
    println!("ready after {:.1} s, {:.0} MB for the solver", clock.elapsed().as_secs_f32(), run.memory() as f32 / 1e6);
    let (mut told, mut longest) = (Instant::now(), 0f32);
    loop {
        let begin = Instant::now();
        let phase = run.portion().unwrap_or_else(|e| panic!("{}", e.text(Lang::English)));
        longest = longest.max(begin.elapsed().as_secs_f32());
        if told.elapsed().as_secs() >= 10 {
            println!("  {:.0} s: {phase:?}", clock.elapsed().as_secs_f32());
            told = Instant::now();
        }
        if phase == Phase::Done {
            break;
        }
    }
    println!("done after {:.1} s, longest portion {longest:.3} s", clock.elapsed().as_secs_f32());
    let ((steps, longest, helped), speed) = (run.work(), run.speed().unwrap());
    println!("{steps} steps, longest submission {longest:.3} s, {:.3} billion cells a second, helped {helped:?}", speed / 1e9);
    let tape = run.into_tape();
    let [lines, smoke, shocks] = tape.sizes().map(|v| v as f32 / 1e6);
    println!("{:.0} MB: lines and pressure {lines:.0}, smoke {smoke:.0}, shocks {shocks:.0}", tape.size() as f32 / 1e6);
    println!("told beforehand {:.0} s and {:.0} MB, {:.0} MB on the card", cost.wait(seconds, speed), cost.bytes(seconds) as f32 / 1e6, cost.memory as f32 / 1e6);
    println!("{:?}", tape.about.fast);
    tape.save(file, &Default::default()).unwrap_or_else(|e| panic!("{}", e.text(Lang::English)));
}
