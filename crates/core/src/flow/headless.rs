//! The engine without a window: `--shot`, and the steps that films and checks go through.

use crate::{flow::engine::Engine, text::Lang};
use k3d_render::{Camera, Renderer};
use std::{
    path::Path,
    sync::mpsc,
    time::{Duration, Instant},
};

const STEPS_PER_FRAME: u64 = 8;
const PASSAGES_PER_SECOND: f32 = 1.5;

/// The picture of a new engine after some seconds of flow; `card` is the name to print.
pub fn shot(mut engine: Engine, card: &str, camera: Option<Camera>, seconds: f32, [width, height]: [u32; 2], path: &Path) -> Result<(), String> {
    engine.render.resize(width, height);
    wait_for_build(&mut engine)?;
    if let Some(camera) = camera {
        engine.camera = camera;
    }
    let mut remaining = engine.steps_for(seconds * PASSAGES_PER_SECOND);
    loop {
        let steps = remaining.min(STEPS_PER_FRAME);
        advance(&mut engine, steps as u32)?;
        remaining -= steps;
        if remaining == 0 {
            break;
        }
    }
    save(&engine, path)?;
    let m = engine.metrics.mean;
    let [pressure, friction] = engine.drag_parts.unwrap_or_default();
    println!(
        "{} | {:.1} M cells, {:.1} cells per chord | {} steps | CL {:.3} CD {:.3} (pressure {pressure:.4}, wall-law friction {friction:.4}) | {}",
        card,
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
pub(crate) fn advance(engine: &mut Engine, steps: u32) -> Result<(), String> {
    engine.finish_rotors();
    engine.tick(steps, 16.0, None);
    engine.dev.poll(wgpu::PollType::wait_indefinitely()).map_err(|e| e.to_string())?;
    engine.update();
    take_error(engine)
}

pub(crate) fn wait_for_build(engine: &mut Engine) -> Result<(), String> {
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

pub(crate) fn save(e: &Engine, path: &Path) -> Result<(), String> {
    let (w, h) = e.render.size();
    image::save_buffer(path, &pixels(e)?, w, h, image::ColorType::Rgba8).map_err(|e| e.to_string())
}

/// The picture as RGBA, row by row.
pub(crate) fn pixels(e: &Engine) -> Result<Vec<u8>, String> {
    pixels_of(&e.dev, &e.queue, &e.render)
}

pub(crate) fn pixels_of(dev: &wgpu::Device, queue: &wgpu::Queue, render: &Renderer) -> Result<Vec<u8>, String> {
    let (w, h) = render.size();
    let row = (w * 4).next_multiple_of(256);
    let buf = dev.create_buffer(&wgpu::BufferDescriptor {
        label: Some("capture"),
        size: u64::from(row) * u64::from(h),
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let mut enc = dev.create_command_encoder(&Default::default());
    enc.copy_texture_to_buffer(
        render.output_texture().as_image_copy(),
        wgpu::TexelCopyBufferInfo {
            buffer: &buf,
            layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: None },
        },
        wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
    );
    queue.submit([enc.finish()]);
    let (tx, rx) = mpsc::channel();
    buf.map_async(wgpu::MapMode::Read, .., move |r| {
        let _ = tx.send(r);
    });
    dev.poll(wgpu::PollType::wait_indefinitely()).map_err(|e| e.to_string())?;
    rx.recv().map_err(|e| e.to_string())?.map_err(|e| e.to_string())?;
    let data = buf.get_mapped_range(..).map_err(|e| e.to_string())?;
    let mut px = Vec::with_capacity(w as usize * h as usize * 4);
    data.chunks(row as usize).for_each(|l| px.extend_from_slice(&l[..w as usize * 4]));
    Ok(px)
}
