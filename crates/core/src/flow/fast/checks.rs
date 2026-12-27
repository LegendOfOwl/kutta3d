//! Checks on a real card: `cargo test --release -p k3d-core -- --ignored --test-threads 1 fast`.

use super::*;
use crate::flow::{gpu::Cards, tape::Tape};
use k3d_geom::presets;
use k3d_render::Renderer;
use std::sync::Arc;

/// From the scene to a file and back to a picture, with every layer in it.
#[test]
#[ignore = "needs a GPU, half a minute"]
fn a_rocket_faster_than_sound_is_recorded_and_shown() {
    let card = Cards::new(&k3d_sim::gpu::Wanted::from_env(), false).open().ok().unwrap();
    let scene = Arc::new(presets::get("rocket").unwrap());
    let plan = Plan::new(Case { scene, mach: 2.0, alpha: 0.0 }, Level::Draft, 2.0).ok().unwrap();
    let mut run = Run::new(&card.device, &card.queue, Renderer::new(&card.device, &card.queue), plan).ok().unwrap();
    let (mut last, mut longest) = (0.0, 0.0f32);
    loop {
        let begin = std::time::Instant::now();
        let phase = run.portion().ok().unwrap();
        longest = longest.max(begin.elapsed().as_secs_f32());
        let now = match phase {
            Phase::Settling(share) => share,
            Phase::Taking(share) => 1.0 + share,
            Phase::Done => break,
        };
        assert!(now >= last, "{now} after {last}");
        last = now;
    }
    let tape = run.into_tape();
    let loads = tape.about.fast.unwrap().trusted().unwrap();
    println!("longest portion {longest:.3} s, {:?} bytes, {loads:?}", tape.sizes());
    // Runs on coarser and finer cells gave 0.082 for nose and body.
    assert!(longest < 0.5 && (loads.body.mean - 0.082).abs() < 0.01 && loads.fins.mean > 0.1);
    assert!((tape.seconds() - 2.0).abs() < 0.05 && tape.has_cloud() && tape.has_shocks() && tape.sizes().iter().all(|b| *b > 1_000_000));
    let path = std::env::temp_dir().join(format!("kutta3d-fast-{}.k3rec", std::process::id()));
    tape.save(&path, &Default::default()).unwrap();
    let (again, _) = Tape::load(&path).unwrap();
    std::fs::remove_file(&path).unwrap();
    // JSON may lose the last digit.
    let read = again.about.fast.unwrap();
    assert!((read.trusted().unwrap().body.mean - loads.body.mean).abs() < 1e-12 && (read.mach, read.level) == (2.0, Level::Draft));
    assert!(again.about.shocks == tape.about.shocks && again.about.domain == tape.about.domain && again.shots.iter().zip(&tape.shots).all(|(a, b)| (&a.words, &a.cloud, &a.shocks) == (&b.words, &b.cloud, &b.shocks)));
    let mut show = Show::new(&card.device, &card.queue, Renderer::new(&card.device, &card.queue), Arc::new(again)).unwrap();
    show.render().resize(320, 180);
    let mut picture = |smoke: bool, shocks: bool| {
        (show.view.vortices.on, show.view.shocks.on) = (smoke, shocks);
        show.picture(1.0).unwrap()
    };
    let light = |p: Vec<u8>| p.into_iter().map(f64::from).sum::<f64>();
    let [bare, smoke, shocks, both] = [(false, false), (true, false), (false, true), (true, true)].map(|(a, b)| light(picture(a, b)));
    println!("light: nothing {bare}, smoke {smoke}, shocks {shocks}, both {both}");
    assert!(smoke > 1.002 * bare && shocks > 1.005 * bare && both > smoke.max(shocks));
    // Whatever was played before, a moment looks the same: no block of another one stays or takes one away.
    let fresh = show.picture(1.0).unwrap();
    for round in 0..4 {
        for i in 0..=60 {
            show.draw(i as f32 / 30.0);
        }
        let again = show.picture(1.0).unwrap();
        let most = fresh.iter().zip(&again).map(|(a, b)| a.abs_diff(*b)).max();
        assert!(most <= Some(2), "round {round}: {most:?}");
    }
}
