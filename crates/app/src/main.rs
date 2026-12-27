//! Kutta 3D: a real-time 3D wind tunnel.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

mod areas;
mod cli;
mod diagnostics;
mod panels;
mod shell;

use k3d_core::{
    flow::{engine::Engine, gpu, headless},
    project::{
        files, film, settings,
        setup::{self, Setup},
    },
    text::{Lang, Message},
};
use k3d_geom::presets;
use std::{cell::Cell, rc::Rc, sync::Arc, time::Instant};

const MIN_WINDOW: [f32; 2] = [1100.0, 680.0];

fn run() -> Result<(), String> {
    let started = Instant::now();
    let Some(options) = cli::parse(std::env::args().skip(1))? else {
        println!("{}", cli::USAGE);
        return Ok(());
    };
    if options.list_gpus {
        println!("{}", gpu::list(&options.gpu));
        return Ok(());
    }
    let loaded = match &options.scene {
        Some(path) => files::open(path),
        None => presets::get(&options.preset)
            .map(|scene| (scene, setup::of_preset(&options.preset)))
            .ok_or_else(|| Message::with_detail("Bilinmeyen hazır sahne", "unknown preset", &options.preset)),
    };
    // The window opens with the default wing and shows the error; a capture fails.
    let ((scene, mut extras), error) = match loaded {
        Ok(loaded) => (loaded, None),
        Err(e) if options.shot.is_none() => ((presets::get("wing").ok_or("default preset missing")?, Default::default()), Some(e)),
        Err(e) => return Err(e.text(Lang::English).into()),
    };
    // The scene of a recording is known by its address.
    let scene = extras.tape.as_ref().map_or_else(|| Arc::new(scene), |t| t.about.scene.clone());
    let mut cards = gpu::Cards::new(&options.gpu, options.plain);
    let hidden = options.film.is_some() || options.shot.is_some();
    if hidden {
        let card = cards.open().map_err(|e| e.text(Lang::English).to_string())?;
        return match (&options.film, &options.out, &options.shot) {
            (Some(plan), Some(out), _) => film::run(&card, plan, out, &options.only, options.still),
            (_, _, Some(path)) => {
                let conditions = extras.setup.as_ref().map(Setup::conditions);
                let engine = Engine::new(&card.device, &card.queue, &card.adapter, scene, conditions, options.cells);
                let camera = extras.camera.map(|k| k.camera());
                headless::shot(engine, &card.adapter.get_info().name, camera, options.seconds, options.size.unwrap_or(cli::DEFAULT_SIZE), path)
            }
            _ => Ok(()),
        };
    }

    // Developer runs must not depend on what someone clicked earlier, nor change it.
    let remembers = options.script.is_none() && options.ui_shot.is_none();
    let settings = if remembers { settings::Settings::load() } else { Default::default() };
    let size = options.size.map(|size| size.map(|n| n as f32)).or(settings.window);
    // Only for the first window that opens: a recording is large and must not stay when that is done with it.
    let tape = Rc::new(Cell::new(extras.tape.take()));
    loop {
        let card = match cards.open() {
            Ok(card) => card,
            // Scripts have nobody who could close a dialog.
            Err(e) if !remembers => return Err(e.text(Lang::English).into()),
            Err(e) => {
                let text = e.both();
                let dialog = rfd::MessageDialog::new().set_level(rfd::MessageLevel::Error).set_title("Kutta 3D");
                eprintln!("{text}");
                dialog.set_description(&text).show();
                return Err("no usable graphics card".into());
            }
        };
        let gpu::Card { instance, adapter, device, queue } = card;
        let existing = eframe::egui_wgpu::WgpuSetupExisting { instance, adapter: adapter.clone(), device, queue };
        let mut native = eframe::NativeOptions {
            viewport: eframe::egui::ViewportBuilder::default()
                .with_icon(icon())
                // Linux desktops find the icon and the name of the program by this.
                .with_app_id("kutta3d")
                .with_inner_size(size.unwrap_or(cli::DEFAULT_SIZE.map(|n| n as f32)))
                .with_maximized(options.size.is_none() && settings.maximized)
                .with_min_inner_size(MIN_WINDOW),
            persist_window: false,
            ..Default::default()
        };
        native.wgpu_options.wgpu_setup = eframe::egui_wgpu::WgpuSetup::Existing(existing);
        let (options, settings, error) = (options.clone(), settings.clone(), error.clone());
        let mut opened = shell::app::Opened { scene: scene.clone(), extras: extras.clone(), error };
        let tape = tape.clone();
        let window = eframe::run_native(
            "Kutta 3D",
            native,
            Box::new(move |cc| {
                opened.extras.tape = tape.take();
                Ok(Box::new(shell::app::Studio::new(cc, options, settings, opened, started)?))
            }),
        );
        match window {
            // The card computes but cannot show anything on this screen; another one may.
            Err(eframe::Error::Wgpu(e)) => cards.failed(&adapter, e),
            other => return other.map_err(|e| e.to_string()),
        }
    }
}

fn main() {
    prefer_x11();
    attach_console();
    if let Err(e) = run() {
        eprintln!("kutta3d: {e}");
        std::process::exit(1)
    }
}

fn icon() -> eframe::egui::IconData {
    const PNG: &[u8] = include_bytes!("../../../packaging/icon/kutta3d.png");
    match image::load_from_memory(PNG).map(|i| i.into_rgba8()) {
        Ok(i) => eframe::egui::IconData { width: i.width(), height: i.height(), rgba: i.into_raw() },
        Err(_) => Default::default(),
    }
}

/// On Linux the library for windows draws no title bar under GNOME with Wayland, and takes no files
/// dropped on it with any Wayland desktop. Through X11, which these desktops still offer, both work.
fn prefer_x11() {
    #[cfg(target_os = "linux")]
    if std::env::var_os("DISPLAY").is_some_and(|d| !d.is_empty()) {
        // SAFETY: the first thing that `main` does, so there is no other thread yet.
        unsafe {
            std::env::remove_var("WAYLAND_DISPLAY");
            std::env::remove_var("WAYLAND_SOCKET");
        }
    }
}

/// A windowed program has no console of its own; use the one it was started from, if any.
fn attach_console() {
    #[cfg(windows)]
    {
        #[link(name = "kernel32")]
        unsafe extern "system" {
            fn AttachConsole(process: u32) -> i32;
        }
        const PARENT: u32 = u32::MAX;
        // SAFETY: no pointers are passed; failure (no parent console) is harmless.
        unsafe { AttachConsole(PARENT) };
    }
}
