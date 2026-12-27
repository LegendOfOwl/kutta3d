//! Synthetic input for checking the interface without a person: `--script "click @Kanat; shot a.png"`.
//! Real mouse and keyboard events are ignored while a script runs.
//!
//! Commands are separated by `;` or new lines. A target is `x,y` in window points or `@name` of a
//! marked control. Available:
//! `wait S`, `flow S` (seconds since the first flow picture), `settle`, `ready` (while paused: until nothing
//! is being built or calculated any more), `click T`, `double T`, `move T`,
//! `drag DX DY T`, `rdrag DX DY T`, `press T`, `release T`, `leave` (the pointer leaves the window),
//! `wheel AMOUNT T`, `key [ctrl+][shift+]NAME`, `text ...`, `import FILE`, `save FILE`, `load PRESET` (without asking),
//! `cells MILLIONS`, `record SECONDS MILLIONS` (cells), `fast LEVEL SECONDS MACH ANGLE` (faster than sound; 0 seconds: only the page), `save` with a name in `.k3rec` keeps either, `view JSON` (merged into the view settings), `camera YAW PITCH DIST`, `alpha DEG`,
//! `speed METRES_PER_SECOND` (of the real thing), `probe X Y Z` (velocity of the air there, m/s),
//! `beside NAME` (compare with a preset, a file or, for `present`, a copy), `swap`, `sweep`, `aim` (the next click
//! releases a particle), `state`, `perf S`, `idle S` (stop asking for frames, then print how many came anyway), `log S EVERY` (memory, speed and lift for S seconds), `lose` (destroy the GPU device), `full` (act as if the graphics memory were full),
//! `minimize`, `restore`, `shot FILE`, `quit`.

use crate::{
    areas,
    cli::Options,
    diagnostics,
    shell::{
        app::{Replace, Studio},
        compare,
        import::How,
        theme,
    },
};
use k3d_core::{
    flow::{
        engine::{Deck, GpuEvent},
        fast::Level,
        tape::EXTENSION,
    },
    project::{files, film},
};
use eframe::egui::*;
use serde_json::{Value, json};
use std::{
    collections::VecDeque,
    path::PathBuf,
    time::{Duration, Instant},
};

/// Frames that a drag takes, so that widgets see it as a movement.
const DRAG_FRAMES: usize = 24;
/// Longest time for one command other than `log`, so that a broken script cannot hang.
const TIME_LIMIT_SECONDS: f32 = 240.0;

#[derive(Clone, Debug, PartialEq)]
enum Command {
    Wait(f32),
    Flow(f32),
    Settle,
    Ready,
    Click(Target),
    Double(Target),
    Move(Target),
    Drag { by: Vec2, from: Target, button: PointerButton },
    Press(Target, bool),
    Leave,
    Wheel(f32, Target),
    Key(Key, Modifiers),
    Text(String),
    Import(PathBuf),
    Save(PathBuf),
    Load(String),
    Cells(u32),
    Record(f32, u32),
    /// Flow faster than sound: level, seconds of the recording (0: only the page), Mach number, angle.
    Fast(Level, f32, f64, f32),
    View(String),
    Camera([f32; 3]),
    Alpha(f32),
    Speed(f32),
    Probe([f32; 3]),
    Beside(String),
    Swap,
    Sweep,
    Aim,
    State,
    Perf(f32),
    Idle(f32),
    Log { seconds: f32, every: f32 },
    Lose,
    Full,
    Minimize(bool),
    Shot(PathBuf),
    Quit,
}

#[derive(Clone, Debug, PartialEq)]
enum Target {
    Point(Pos2),
    Named(String),
}

/// Input of one future frame.
type FrameEvents = Vec<Event>;

pub struct Script {
    commands: VecDeque<Command>,
    frames: VecDeque<FrameEvents>,
    command_started: Option<Instant>,
    /// Longest frame and number of frames of the current `perf`.
    perf: Option<(f32, u32)>,
    /// Lines of the current `log` that are printed.
    logged: u32,
    last_frame: Instant,
    failed: bool,
}

impl Script {
    pub fn from_options(options: &Options) -> Result<Option<Script>, String> {
        let text = match (&options.script, &options.ui_shot) {
            (Some(script), _) if std::path::Path::new(script).is_file() => {
                std::fs::read_to_string(script).map_err(|e| e.to_string())?
            }
            (Some(script), _) => script.clone(),
            (None, Some(path)) => format!("flow {}\nshot {}\nquit", options.seconds, path.display()),
            (None, None) => return Ok(None),
        };
        Ok(Some(Script {
            commands: parse(&text)?,
            frames: VecDeque::new(),
            command_started: None,
            perf: None,
            logged: 0,
            last_frame: Instant::now(),
            failed: false,
        }))
    }

    /// How long the window may sleep, during `idle`. Otherwise a script needs every frame.
    pub fn sleep_time(&self) -> Option<Duration> {
        let Some(Command::Idle(seconds)) = self.commands.front() else { return None };
        Some(Duration::from_secs_f32(*seconds).saturating_sub(self.command_started?.elapsed()))
    }

    fn fail(&mut self, why: String) {
        eprintln!("script: {why}");
        self.failed = true;
    }
}

fn parse(text: &str) -> Result<VecDeque<Command>, String> {
    text.split(['\n', ';'])
        .map(str::trim)
        .filter(|line| !line.is_empty() && !line.starts_with('#'))
        .map(|line| parse_line(line).ok_or_else(|| format!("script: cannot understand '{line}'")))
        .collect()
}

fn parse_line(line: &str) -> Option<Command> {
    let (name, rest) = line.split_once(' ').map_or((line, ""), |(a, b)| (a, b.trim()));
    let number = || rest.parse::<f32>().ok();
    Some(match name {
        "wait" => Command::Wait(number()?),
        "flow" => Command::Flow(number()?),
        "settle" => Command::Settle,
        "ready" => Command::Ready,
        "click" => Command::Click(parse_target(rest)?),
        "double" => Command::Double(parse_target(rest)?),
        "move" => Command::Move(parse_target(rest)?),
        "drag" | "rdrag" => {
            let mut words = rest.splitn(3, ' ');
            let by = vec2(words.next()?.parse().ok()?, words.next()?.parse().ok()?);
            let button = if name == "drag" { PointerButton::Primary } else { PointerButton::Secondary };
            Command::Drag { by, from: parse_target(words.next()?)?, button }
        }
        "press" => Command::Press(parse_target(rest)?, true),
        "release" => Command::Press(parse_target(rest)?, false),
        "leave" => Command::Leave,
        "wheel" => {
            let (amount, target) = rest.split_once(' ')?;
            Command::Wheel(amount.parse().ok()?, parse_target(target)?)
        }
        "key" => {
            let mut parts: Vec<&str> = rest.split('+').collect();
            let key = Key::from_name(parts.pop()?)?;
            let modifiers = parts.iter().fold(Modifiers::NONE, |m, part| match *part {
                "ctrl" => m | Modifiers::CTRL | Modifiers::COMMAND,
                "shift" => m | Modifiers::SHIFT,
                _ => m,
            });
            Command::Key(key, modifiers)
        }
        "text" => Command::Text(rest.into()),
        "import" => Command::Import(rest.into()),
        "save" => Command::Save(rest.into()),
        "load" => Command::Load(rest.into()),
        "cells" => Command::Cells(rest.parse().ok()?),
        "record" => {
            let (seconds, cells) = rest.split_once(' ')?;
            Command::Record(seconds.parse().ok()?, cells.parse().ok()?)
        }
        "fast" => {
            let word = rest.split(' ').next()?;
            let level = [("draft", Level::Draft), ("normal", Level::Normal), ("fine", Level::Fine)].into_iter().find(|l| l.0 == word)?.1;
            let v: Vec<f64> = rest.split(' ').skip(1).filter_map(|v| v.parse().ok()).collect();
            let [seconds, mach, alpha] = v.try_into().ok()?;
            Command::Fast(level, seconds as f32, mach, alpha as f32)
        }
        "view" => Command::View(rest.into()),
        "camera" => {
            let v: Vec<f32> = rest.split(' ').filter_map(|v| v.parse().ok()).collect();
            Command::Camera(v.try_into().ok()?)
        }
        "alpha" => Command::Alpha(number()?),
        "speed" => Command::Speed(number()?),
        "probe" => {
            let v: Vec<f32> = rest.split(' ').filter_map(|v| v.parse().ok()).collect();
            Command::Probe(v.try_into().ok()?)
        }
        "beside" => Command::Beside(rest.into()),
        "swap" => Command::Swap,
        "sweep" => Command::Sweep,
        "aim" => Command::Aim,
        "state" => Command::State,
        "perf" => Command::Perf(number()?),
        "idle" => Command::Idle(number()?),
        "log" => {
            let (seconds, every) = rest.split_once(' ')?;
            Command::Log { seconds: seconds.parse().ok()?, every: every.parse().ok()? }
        }
        "lose" => Command::Lose,
        "full" => Command::Full,
        "minimize" => Command::Minimize(true),
        "restore" => Command::Minimize(false),
        "shot" => Command::Shot(rest.into()),
        "quit" => Command::Quit,
        _ => return None,
    })
}

fn parse_target(text: &str) -> Option<Target> {
    if let Some(name) = text.strip_prefix('@') {
        return Some(Target::Named(name.into()));
    }
    let (x, y) = text.split_once(',')?;
    Some(Target::Point(pos2(x.trim().parse().ok()?, y.trim().parse().ok()?)))
}

/// Replace the frame's input by the script's.
pub fn run_frame(script: &mut Script, app: &mut Studio, ctx: &Context, input: &mut RawInput) {
    input.events.clear();
    input.focused = true;
    let frame_ms = script.last_frame.elapsed().as_secs_f32() * 1000.0;
    script.last_frame = Instant::now();
    if let Some((worst, frames)) = &mut script.perf {
        *worst = worst.max(frame_ms);
        *frames += 1;
    }
    if script.failed {
        std::process::exit(2);
    }
    if let Some(events) = script.frames.pop_front() {
        input.events = events;
        return;
    }
    // `perf` right after an import measures how smooth it is.
    if app.capture.is_busy() || (app.is_importing() && !matches!(script.commands.front(), Some(Command::Perf(_)))) {
        return;
    }
    let Some(command) = script.commands.front().cloned() else { return };
    let since = *script.command_started.get_or_insert_with(Instant::now);
    let elapsed = since.elapsed().as_secs_f32();
    if is_waiting(script, app, &command, elapsed) {
        if elapsed > TIME_LIMIT_SECONDS && !matches!(command, Command::Log { .. }) {
            script.fail(format!("time limit reached in {command:?}"));
        }
        return;
    }
    script.commands.pop_front();
    script.command_started = None;
    start(script, app, ctx, command);
}

fn is_waiting(script: &mut Script, app: &Studio, command: &Command, elapsed: f32) -> bool {
    match command {
        Command::Wait(seconds) => elapsed < *seconds,
        Command::Flow(seconds) => {
            let first = app.first_flow.map_or(f32::MAX, |first| first + seconds);
            app.started.elapsed().as_secs_f32() < first
        }
        Command::Settle => {
            let engines = [Some(&app.engine), app.engine_b()];
            engines.into_iter().flatten().any(|e| e.is_building() || !e.metrics.settled())
        }
        Command::Ready => {
            let engines = [Some(&app.engine), app.engine_b()];
            let analyses = [Some(&app.analysis), app.compare.as_ref().map(|c| &c.analysis)];
            engines.into_iter().flatten().any(|e| e.sim.is_none() || e.is_building() || e.has_plans() || !e.rotors_ready())
                || analyses.into_iter().flatten().any(|a| a.is_busy())
                || app.sweep_page.is_busy()
                || app.flight_page.is_busy()
                || areas::shock_is_busy(app)
                || app.readout.is_waiting()
                || matches!(app.engine.deck, Deck::Taking(_))
                || app.tape.is_busy()
        }
        Command::Perf(seconds) | Command::Idle(seconds) => {
            script.perf.get_or_insert((0.0, 0));
            elapsed < *seconds
        }
        Command::Log { seconds, every } => {
            if elapsed >= script.logged as f32 * every {
                script.logged += 1;
                println!("{}", log_line(app));
            }
            elapsed < *seconds
        }
        _ => false,
    }
}

fn start(script: &mut Script, app: &mut Studio, ctx: &Context, command: Command) {
    let locate = |target: &Target| match target {
        Target::Point(p) => Some(*p),
        Target::Named(name) => theme::marked(ctx, name).map(|r| r.center()),
    };
    match command {
        Command::Click(ref target) | Command::Double(ref target) | Command::Move(ref target) => {
            let Some(at) = locate(target) else { return script.fail(format!("no target for {command:?}")) };
            script.frames.push_back(vec![Event::PointerMoved(at)]);
            script.frames.push_back(vec![]);
            let clicks = match command {
                Command::Click(_) => 1,
                Command::Double(_) => 2,
                _ => 0,
            };
            for _ in 0..clicks {
                script.frames.push_back(vec![press(at, PointerButton::Primary, true)]);
                script.frames.push_back(vec![press(at, PointerButton::Primary, false)]);
            }
            script.frames.push_back(vec![]);
        }
        Command::Drag { by, ref from, button } => {
            let Some(at) = locate(from) else { return script.fail(format!("no target for {command:?}")) };
            script.frames.push_back(vec![Event::PointerMoved(at)]);
            script.frames.push_back(vec![]);
            script.frames.push_back(vec![press(at, button, true)]);
            for i in 1..=DRAG_FRAMES {
                script.frames.push_back(vec![Event::PointerMoved(at + by * (i as f32 / DRAG_FRAMES as f32))]);
            }
            script.frames.push_back(vec![press(at + by, button, false)]);
            script.frames.push_back(vec![]);
        }
        Command::Press(ref target, down) => {
            let Some(at) = locate(target) else { return script.fail(format!("no target for {command:?}")) };
            script.frames.push_back(vec![Event::PointerMoved(at)]);
            script.frames.push_back(vec![press(at, PointerButton::Primary, down)]);
            script.frames.push_back(vec![]);
        }
        Command::Leave => script.frames.push_back(vec![Event::PointerGone]),
        Command::Wheel(amount, ref target) => {
            let Some(at) = locate(target) else { return script.fail(format!("no target for {command:?}")) };
            script.frames.push_back(vec![Event::PointerMoved(at)]);
            script.frames.push_back(vec![Event::MouseWheel {
                unit: MouseWheelUnit::Point,
                source: MouseWheelSource::Wheel,
                delta: vec2(0.0, amount),
                phase: TouchPhase::Move,
                modifiers: Modifiers::NONE,
            }]);
            script.frames.push_back(vec![]);
        }
        Command::Key(key, modifiers) => {
            let event = |pressed| Event::Key { key, physical_key: None, pressed, repeat: false, modifiers };
            script.frames.push_back(vec![event(true)]);
            script.frames.push_back(vec![event(false)]);
        }
        Command::Text(text) => script.frames.push_back(vec![Event::Text(text)]),
        Command::Import(path) => app.import(path),
        Command::Record(seconds, cells) => app.record_flow(seconds, cells),
        Command::Fast(level, seconds, mach, alpha) => areas::start_fast(app, level, seconds, mach, alpha),
        Command::Save(path) if files::extension(&path) == EXTENSION => match app.shown_tape() {
            Some(tape) => app.write_tape(tape, path),
            _ => script.fail("nothing is recorded".into()),
        },
        Command::Save(path) => {
            app.file = Some(path);
            app.save(false);
        }
        Command::Load(name) => app.replace_scene_now(Replace::Preset(name)),
        Command::Cells(million) => {
            app.engine.tunnel.million_cells = million;
            app.change_tunnel();
        }
        Command::View(patch) => {
            if let Err(e) = patch_view(app, &patch) {
                script.fail(e);
            }
        }
        Command::Camera([yaw, pitch, dist]) => {
            let camera = &mut app.engine.camera;
            (camera.yaw, camera.pitch, camera.dist) = (yaw, pitch, dist);
        }
        Command::Alpha(degrees) => app.choose_alpha(degrees),
        Command::Speed(speed) => app.analysis.settings.speed = speed,
        Command::Probe(at) => println!("{}", probe(app, at.into())),
        Command::Beside(name) => {
            if name == "present" {
                app.toggle_comparison();
            } else if let Some(scene) = k3d_geom::presets::get(&name) {
                app.compare_with(Some(std::sync::Arc::new(scene)));
            } else {
                app.import_as(name.into(), How::Beside);
            }
        }
        Command::Swap => app.swap_designs(),
        Command::Sweep => app.toggle_sweep(),
        Command::Aim => app.aiming = true,
        Command::State => println!("{}", state(app)),
        Command::Perf(seconds) => {
            let (worst, frames) = script.perf.take().unwrap_or_default();
            println!(
                "{}",
                json!({
                    "fps": frames as f32 / seconds,
                    "worst_frame_ms": worst,
                    "steps_per_frame": app.engine.controller.steps,
                    "solver_step_ms": app.engine.controller.step_ms(),
                    "first_flow_s": app.first_flow,
                })
            );
        }
        Command::Idle(_) => {
            let (_, frames) = script.perf.take().unwrap_or_default();
            println!("{}", json!({ "frames_while_idle": frames }));
        }
        Command::Log { .. } => script.logged = 0,
        Command::Lose => {
            app.engine.dev.destroy();
            let _ = app.engine.dev.poll(wgpu::PollType::wait_indefinitely());
        }
        Command::Full => app.engine.handle_gpu_event(GpuEvent::OutOfMemory),
        Command::Minimize(on) => ctx.send_viewport_cmd(ViewportCommand::Minimized(on)),
        Command::Shot(path) => app.capture.request(path),
        Command::Quit => std::process::exit(0),
        // One frame that shows it.
        Command::Ready => script.frames.push_back(vec![]),
        Command::Wait(_) | Command::Flow(_) | Command::Settle => {}
    }
}

fn press(pos: Pos2, button: PointerButton, pressed: bool) -> Event {
    Event::PointerButton { pos, button, pressed, modifiers: Modifiers::NONE }
}

fn patch_view(app: &mut Studio, patch: &str) -> Result<(), String> {
    film::patch_view(&mut app.engine.view, &serde_json::from_str(patch).map_err(|e| e.to_string())?)
}

/// One line of a long run.
fn log_line(app: &Studio) -> Value {
    let engine = &app.engine;
    let gpu = diagnostics::gpu_mib(&engine.dev);
    let memory = diagnostics::process_mib();
    json!({
        "t": app.started.elapsed().as_secs(),
        "scene": app.scene().name,
        "million_cells": engine.sim.as_ref().map(|s| s.domain().cells() as f32 / 1e6),
        "ram_mib": memory.map(|(ram, _)| ram.round()),
        "private_mib": memory.map(|(_, private)| private.round()),
        "gpu_mib": gpu.map(|(used, _)| used.round()),
        "gpu_reserved_mib": gpu.map(|(_, reserved)| reserved.round()),
        "fps": app.fps.round(),
        "steps": engine.controller.steps,
        "economy": engine.render.economy,
        "passages": engine.metrics.time as f32,
        "cl": engine.metrics.mean.x,
    })
}

/// The second flow of a comparison.
fn beside(app: &Studio) -> Option<Value> {
    let c = app.compare.as_ref()?;
    let b = &c.pair.engine;
    Some(json!({
        "scene": b.scene.name, "running": c.running, "alpha": b.alpha, "beta": b.beta, "re": b.effective_re(),
        "grid": b.sim.as_ref().map(|s| s.domain().n), "cells_per_chord": b.cells_per_chord(),
        "steps_done": b.sim.as_ref().map(|s| s.steps_done()), "playhead": b.playhead, "shift": b.shift.to_array(),
        "cl": b.metrics.mean.x, "cd": b.metrics.mean.y, "settled": b.metrics.settled(), "polar": b.metrics.polar.len(),
        "analysis": c.analysis.report.as_ref().and_then(|r| r.now.as_ref()).map(|n| [n.coef.cl, n.coef.cd]),
        "followed": b.render.track().map(|t| t.heavy.len()), "tables": format!("{:?}", compare::tables(app)),
    }))
}

/// The air at a point of the scene, in metres per second of the real thing: at once and averaged over a cube of three cells.
fn probe(app: &Studio, at: glam::Vec3) -> Value {
    let Some(sim) = &app.engine.sim else { return Value::Null };
    let (d, field) = (*sim.domain(), sim.read_macro());
    let c = d.to_cell(at).round().as_ivec3();
    let last = glam::IVec3::from(d.n.map(|n| n as i32 - 1));
    let mut sum = glam::Vec3::ZERO;
    for k in 0..27 {
        let q = (c + glam::ivec3(k % 3, k / 3 % 3, k / 9) - 1).clamp(glam::IVec3::ZERO, last).as_uvec3();
        let v = field[(q.x + d.n[0] * (q.y + d.n[1] * q.z)) as usize];
        sum += glam::vec3(v[0], v[1], v[2]) / 27.0;
    }
    json!({ "at": at.to_array(), "m_s": (sum * app.engine.unit_speed()).to_array(), "over_unit": sum.to_array() })
}

/// What a test wants to know, as one line of JSON.
fn state(app: &Studio) -> Value {
    let engine = &app.engine;
    let selected = app.selected_object().map(|o| {
        let (pose, angles) = o.pose_at(engine.playhead);
        json!({
            "name": o.name, "pos": pose.pos.to_array(), "rot": pose.rot.to_array(), "scale": pose.scale,
            "ctl": angles, "keys": o.keys.iter().map(|k| k.t).collect::<Vec<_>>(),
        })
    });
    let m = &engine.metrics;
    let mut state = json!({
        "scene": app.scene().name,
        "objects": app.scene().objects.len(),
        "selected": selected,
        "tool": format!("{:?}", app.tool),
        "alpha": engine.alpha,
        "playhead": engine.playhead,
        "playing": engine.playing,
        "running": app.playback.running,
        "dirty": app.history.is_dirty(),
        "editor": app.section_editor.is_some(),
        "guard": app.guarded.is_some(),
        "message": app.toast.as_ref().map(|(m, _)| m.text(app.lang)),
        "drag_from_analysis": app.readout.fast,
        "analysis": app.analysis.report.as_ref().and_then(|r| r.now.as_ref()).map(|n| [n.coef.cl, n.coef.cd]),
        "values": json!({
            "beside": beside(app),
            "real": [app.analysis.settings.chord_m, app.analysis.settings.speed],
            "tunnel": [engine.tunnel.million_cells as u64, engine.tunnel.memory_budget >> 20],
            "camera": [engine.camera.yaw, engine.camera.pitch, engine.camera.dist],
            "margin": engine.tunnel.margin_for(app.scene()),
            "station": app.station,
            "analysis_ms": app.analysis.report.as_ref().map(|r| r.milliseconds),
            "real_re": app.analysis.settings.re(),
            "tunnel_re": engine.effective_re(),
            "steadiness": format!("{:?}", m.steadiness()),
            "flow": format!("{:?}", m.flow),
            "beta": engine.beta,
            "mass": app.analysis.settings.mass,
            "kept": app.analysis.kept.len(),
            "undo": app.history.can_undo(),
            "stokes": engine.stokes_number(),
            "caught": engine.render.caught().map(|c| json!([c.efficiency(), c.hits, c.straight, c.wind])),
            "followed": engine.render.track().map(|t| [t.heavy.len(), t.air.len()]),
        }),
        "standing": format!("{:?}", app.readout.standing),
        "analysis_late": app.readout.late,
        "cl": m.mean.x, "cd": m.mean.y, "cm": m.mean.z, "reversed": m.mean.w,
        "cl_spread": m.fluctuation().x,
        "settled": m.settled(),
        "laminar": engine.laminar,
        "passages": m.time,
        "polar": m.polar.iter().map(|(a, p)| (a.to_string(), json!([p.cl, p.cd]))).collect::<serde_json::Map<_, _>>(),
        "grid": engine.sim.as_ref().map(|s| s.domain().n),
        "cells_per_chord": engine.cells_per_chord(),
        "steps_done": engine.sim.as_ref().map(|s| s.steps_done()),
        "build_ms": engine.build_ms,
        "wall_limited": engine.wall_limited,
        "fps": app.fps,
        "draws": engine.draws,
        "loop": app.scene().loop_len,
        "speed": engine.speed,
        "re": engine.re,
        "window": app.ctx.input(|i| {
            let v = i.viewport();
            json!({"fullscreen": v.fullscreen, "size": i.content_rect().size().to_string(), "monitor": format!("{:?}", v.monitor_size)})
        }),
    });
    for (name, value) in areas::state(app) {
        state["values"][name] = value;
    }
    state
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands() {
        let c =
            parse("# comment\nclick @Zaman çizelgesi; drag 20 -5 100,200\nkey ctrl+shift+Z\nview {\"a\": 1}").unwrap();
        assert_eq!(c.len(), 4);
        assert_eq!(c[0], Command::Click(Target::Named("Zaman çizelgesi".into())));
        let from = Target::Point(pos2(100.0, 200.0));
        assert_eq!(c[1], Command::Drag { by: vec2(20.0, -5.0), from, button: PointerButton::Primary });
        assert!(matches!(c[2], Command::Key(Key::Z, m) if m.ctrl && m.shift));
        let c = parse("press 5,6; leave; log 180 20; ready").unwrap();
        assert_eq!(c[0], Command::Press(Target::Point(pos2(5.0, 6.0)), true));
        assert_eq!(c[2], Command::Log { seconds: 180.0, every: 20.0 });
        assert_eq!(c[3], Command::Ready);
        assert!(parse("jump 3").is_err() && parse("click here").is_err());
    }
}
