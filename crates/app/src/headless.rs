//! `--shot`: the same engine without a window.

use crate::{
    cli::{DEFAULT_SIZE, Options},
    engine::Engine,
    gpu,
    i18n::Lang,
    setup::Extras,
};
use eframe::egui_wgpu::WgpuSetupExisting;
use k3d_geom::scene::Scene;
use std::{
    path::Path,
    sync::Arc,
    time::{Duration, Instant},
};

const STEPS_PER_FRAME: u64 = 8;
const PASSAGES_PER_SECOND: f32 = 1.5;

pub fn shot(setup: &WgpuSetupExisting, scene: Arc<Scene>, extras: &Extras, options: &Options, path: &Path) -> Result<(), String> {
    let mut engine = Engine::new(&setup.device, &setup.queue, &setup.adapter, scene, extras.setup.as_ref(), options.cells);
    let [width, height] = options.size.unwrap_or(DEFAULT_SIZE);
    engine.render.resize(width, height);
    wait_for_build(&mut engine)?;
    if let Some(k) = &extras.camera {
        engine.camera = k.camera();
    }
    let mut remaining = engine.steps_for(options.seconds * PASSAGES_PER_SECOND);
    loop {
        let steps = remaining.min(STEPS_PER_FRAME);
        advance(&mut engine, steps as u32)?;
        remaining -= steps;
        if remaining == 0 {
            break;
        }
    }
    gpu::save(&engine, path)?;
    let m = engine.metrics.mean;
    let [pressure, friction] = engine.drag_parts.unwrap_or_default();
    println!(
        "{} | {:.1} M cells, {:.1} cells per chord | {} steps | CL {:.3} CD {:.3} (pressure {pressure:.4}, wall-law friction {friction:.4}) | {}",
        setup.adapter.get_info().name,
        engine.sim.as_ref().map_or(0.0, |s| s.domain().cells() as f32 / 1e6),
        engine.cells_per_chord(),
        engine.sim.as_ref().map_or(0, |s| s.steps_done()),
        m.x,
        m.y,
        path.display()
    );
    Ok(())
}

/// One frame, finished before this returns.
pub fn advance(engine: &mut Engine, steps: u32) -> Result<(), String> {
    engine.finish_rotors();
    engine.tick(steps, 16.0, None);
    engine.dev.poll(wgpu::PollType::wait_indefinitely()).map_err(|e| e.to_string())?;
    engine.update();
    take_error(engine)
}

pub fn wait_for_build(engine: &mut Engine) -> Result<(), String> {
    let start = Instant::now();
    while engine.is_building() {
        engine.update();
        if start.elapsed() > Duration::from_secs(25) {
            return Err("geometry build timed out".into());
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    engine.finish_rotors();
    take_error(engine)
}

fn take_error(engine: &mut Engine) -> Result<(), String> {
    engine.error.take().map_or(Ok(()), |e| Err(e.text(Lang::English).into()))
}
