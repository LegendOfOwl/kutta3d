//! `--film plan.json --out folder`: shots rendered frame by frame to video files. Every frame
//! advances the flow by the same amount, however long it takes, so nothing stutters.
//!
//! A plan is `{"size": [1920, 1080], "fps": 60, "shots": [...]}`; see [`Shot`] for what a shot can
//! say. Needs `ffmpeg` on the PATH.

use crate::{
    colours,
    flow::{
        builder::Change,
        engine::{Deck, Engine},
        fast::Show,
        gpu::Card,
        headless::{advance, pixels, wait_for_build},
        pair::Pair,
        tape::Tape,
    },
    project::{
        camera_path::{CameraKey, camera_at, curve},
        files,
        setup::{self, Extras, Setup},
    },
    text::Lang,
};
use k3d_geom::{presets, scene::Scene};
use k3d_render::{Camera, Renderer, ViewSettings};
use k3d_sim::gpu::Wanted;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{
    collections::BTreeMap,
    io::Write,
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::Arc,
};

#[derive(Serialize, Deserialize, Debug)]
#[serde(deny_unknown_fields)]
pub(crate) struct Film {
    #[serde(default = "default_size")]
    pub(crate) size: [u32; 2],
    #[serde(default = "default_fps")]
    pub(crate) fps: u32,
    pub(crate) shots: Vec<Shot>,
}

#[derive(Clone, Serialize, Deserialize, Debug)]
#[serde(default, deny_unknown_fields)]
pub(crate) struct Shot {
    /// Of the video file, without extension.
    pub(crate) name: String,
    pub(crate) preset: String,
    /// A `.k3d` or model file instead of a preset.
    pub(crate) scene: Option<PathBuf>,
    /// A second design on the right half of the picture, in the same air and with the same camera:
    /// a file, or the name of a preset.
    pub(crate) beside: Option<PathBuf>,
    /// A recording instead of both: it plays once, and only the camera, the size and the layers of the plan count.
    pub(crate) tape: Option<PathBuf>,
    /// Million cells; none = automatic. With `beside` for each of the two.
    pub(crate) cells: Option<u32>,
    pub(crate) seconds: f32,
    /// Flow before the first frame, in chord passages.
    pub(crate) warmup: f32,
    /// Pictures averaged per frame along the camera path; 1 = no motion blur.
    pub(crate) blur: u32,
    /// Start and stop the camera gently.
    pub(crate) ease: bool,
    /// Changes to the default layers, e.g. `{"vortices": {"opacity": 0.3}}`.
    pub(crate) view: Value,
    /// Changes at a moment: `[[2.5, {"vortices": {"mode": "Vapour"}}]]`.
    pub(crate) cuts: Vec<(f32, Value)>,
    pub(crate) camera: Vec<CameraKey>,
    /// Values over time: `{"alpha": [[0, 4], [3, 18]], "pace": [[0, 1]], "vortices.opacity": ...}`.
    /// `alpha` in degrees, `pace` in chord passages per second of video, the rest are paths into
    /// the layer settings.
    pub(crate) tracks: BTreeMap<String, Vec<[f32; 2]>>,
    pub(crate) beta: f32,
    pub(crate) turbulence: Option<f32>,
    pub(crate) re: Option<f32>,
    /// Mean chord in metres and speed in m/s of the real thing, for rain and dust.
    pub(crate) real: Option<[f32; 2]>,
    pub(crate) speed: Option<f32>,
    /// Chord passages per second of the scene's own animation.
    pub(crate) anim_rate: Option<f32>,
}

fn default_size() -> [u32; 2] {
    [1920, 1080]
}

fn default_fps() -> u32 {
    60
}

impl Default for Shot {
    fn default() -> Self {
        Shot {
            name: "shot".into(),
            preset: "wing".into(),
            scene: None,
            beside: None,
            tape: None,
            cells: None,
            seconds: 4.0,
            warmup: 10.0,
            blur: 1,
            ease: true,
            view: Value::Null,
            cuts: vec![],
            camera: vec![],
            tracks: BTreeMap::new(),
            beta: 0.0,
            turbulence: None,
            re: None,
            real: None,
            speed: None,
            anim_rate: None,
        }
    }
}

const DEFAULT_PACE: f32 = 1.2;
/// More steps than this at once and the smoke would move by several cells per picture.
const STEPS_PER_TICK: u64 = 12;

/// Put `patch` over the settings, field by field.
pub fn patch_view(view: &mut ViewSettings, patch: &Value) -> Result<(), String> {
    fn merge(into: &mut Value, from: &Value) {
        match (into, from) {
            (Value::Object(into), Value::Object(from)) => {
                for (key, value) in from {
                    merge(into.entry(key).or_insert(Value::Null), value);
                }
            }
            (into, from) => *into = from.clone(),
        }
    }
    if patch.is_null() {
        return Ok(());
    }
    let mut all = serde_json::to_value(&*view).map_err(|e| e.to_string())?;
    merge(&mut all, patch);
    *view = serde_json::from_value(all).map_err(|e| e.to_string())?;
    Ok(())
}

/// `a.b.c` and a number as a patch.
fn nested(path: &str, value: f32) -> Value {
    path.rsplit('.').fold(Value::from(value), |inner, key| serde_json::json!({ key: inner }))
}

/// `only` names the shots, separated by commas; empty: all of them. `still` = a picture of that second instead of videos.
pub fn run(card: &Card, plan: &Path, out: &Path, only: &str, still: Option<f32>) -> Result<(), String> {
    let text = std::fs::read_to_string(plan).map_err(|e| format!("{}: {e}", plan.display()))?;
    let film: Film = serde_json::from_str(&text).map_err(|e| format!("{}: {e}", plan.display()))?;
    std::fs::create_dir_all(out).map_err(|e| e.to_string())?;
    let wanted: Vec<&str> = only.split(',').filter(|s| !s.is_empty()).collect();
    for shot in film.shots.iter().filter(|s| wanted.is_empty() || wanted.contains(&s.name.as_str())) {
        shoot(card, &film, shot, still, out).map_err(|e| format!("{}: {e}", shot.name))?;
    }
    Ok(())
}

fn shoot(card: &Card, film: &Film, shot: &Shot, still: Option<f32>, out: &Path) -> Result<(), String> {
    let clock = std::time::Instant::now();
    if let Some(path) = &shot.tape {
        return shoot_tape(card, film, shot, path, still, out);
    }
    let (scene, extras) = match &shot.scene {
        Some(path) => files::open(path).map_err(|e| e.text(Lang::English).to_string())?,
        None => (presets::get(&shot.preset).ok_or("unknown preset")?, setup::of_preset(&shot.preset)),
    };
    let engine = Engine::new(&card.device, &card.queue, &card.adapter, Arc::new(scene), extras.setup.as_ref().map(Setup::conditions), shot.cells);
    let [w, h] = film.size.map(|n| n & !1);
    let mut stage = Stage { engine, pair: None, size: [w, h] };
    let engine = &mut stage.engine;
    let half = if shot.beside.is_some() { (w - LINE) / 2 } else { w };
    engine.render.resize(half, h);
    if let Some(alphas) = shot.tracks.get("alpha") {
        // The tunnel has to be large enough for every angle to come, or it would be replaced and
        // the flow restarted in the middle of the shot.
        let steepest = alphas.iter().map(|k| k[1]).max_by(|a, b| a.abs().total_cmp(&b.abs()));
        engine.alpha = steepest.unwrap_or(engine.alpha);
    }
    engine.beta = shot.beta;
    engine.turbulence = shot.turbulence.unwrap_or(engine.turbulence);
    engine.re = shot.re.unwrap_or(engine.re);
    engine.real = shot.real.unwrap_or(engine.real);
    engine.speed = shot.speed.unwrap_or(engine.speed);
    engine.request(engine.scene.clone(), Change::Scene);
    wait_for_build(engine)?;
    // Loading a scene sets the pace that suits it, so the one of the plan comes after.
    engine.anim_rate = shot.anim_rate.unwrap_or(engine.anim_rate);

    patch_view(&mut engine.view, &shot.view)?;
    let mut cuts = shot.cuts.clone();
    cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut tracks = shot.tracks.clone();
    tracks.values_mut().for_each(|keys| keys.sort_by(|a, b| a[0].total_cmp(&b[0])));
    let mut camera = shot.camera.clone();
    camera.sort_by(|a, b| a.t.total_cmp(&b.t));
    if camera.is_empty() {
        camera.push(CameraKey::of(&engine.camera, 0.0));
    }
    let pace = tracks.remove("pace").unwrap_or(vec![[0.0, DEFAULT_PACE]]);
    let alpha = tracks.remove("alpha").unwrap_or(vec![[0.0, engine.alpha]]);

    if let Some(name) = &shot.beside {
        let design = match name.to_str().and_then(presets::get) {
            Some(scene) => scene,
            None => files::open(name).map(|(scene, _)| scene).map_err(|e| e.text(Lang::English).to_string())?,
        };
        let cells = engine.tunnel.at_most(shot.cells.unwrap_or(engine.tunnel.million_cells * 3 / 4).max(1));
        let cells = engine.tunnel.halved().at_most(cells);
        let mut pair = Pair::new(engine, Arc::new(design), cells);
        pair.engine.render.resize(half, h);
        stage.pair = Some(pair);
        stage.wait_for_both()?;
        let engine = &mut stage.engine;
        engine.frame_beside(stage.pair.as_ref().and_then(|p| p.engine.bounds()));
        if shot.camera.is_empty() {
            camera = vec![CameraKey::of(&engine.camera, 0.0)];
        }
    }
    let engine = &mut stage.engine;

    // What one needs to place a camera.
    let (lo, hi) = engine.render.bounds(&engine.world, &engine.visible).unwrap_or_default();
    println!(
        "{}: model {lo:.2} .. {hi:.2}, chord {:.2}, {:.0} cells per chord, framed by {}",
        shot.name,
        engine.chord(),
        engine.cells_per_chord(),
        serde_json::to_string(&CameraKey::of(&engine.camera, 0.0)).unwrap_or_default()
    );

    let mut set = |engine: &mut Engine, t: f32| -> Result<(), String> {
        while cuts.first().is_some_and(|c| c.0 <= t) {
            patch_view(&mut engine.view, &cuts.remove(0).1)?;
        }
        for (path, keys) in &tracks {
            patch_view(&mut engine.view, &nested(path, curve(keys, t, true)))?;
        }
        let a = curve(&alpha, t, true);
        if a != engine.alpha {
            engine.turn_to(a);
        }
        Ok(())
    };
    let aim = |engine: &mut Engine, t: f32| {
        if let Some(c) = camera_at(&camera, t, shot.ease) {
            engine.camera = c;
        }
    };
    set(engine, 0.0)?;
    engine.attitude_changed();
    aim(engine, 0.0);
    // `still` = one picture of that moment, for finding camera positions quickly.
    let start = still.unwrap_or(0.0).max(0.0);
    let warmup = engine.steps_for(shot.warmup);
    for _ in 0..warmup / STEPS_PER_TICK {
        stage.advance(STEPS_PER_TICK as u32)?;
    }
    let dt = 1.0 / film.fps.max(1) as f32;
    let frames = (shot.seconds * film.fps as f32).round() as u32;
    let mut owed = 0.0;
    let mut video = match still {
        Some(_) => None,
        None => Some(encoder(&out.join(format!("{}.mp4", shot.name)), [w, h], film.fps)?),
    };
    for k in 0..frames.max(1) {
        let t = k as f32 * dt;
        let engine = &mut stage.engine;
        set(engine, t)?;
        aim(engine, t);
        owed += curve(&pace, t, true).max(0.0) * dt * engine.cells_per_chord() / engine.pace.unit;
        let steps = owed as u32;
        owed -= steps as f32;
        engine.lead = owed;
        stage.advance(steps)?;
        if still.is_some() {
            if t + dt < start && k + 1 < frames {
                continue;
            }
            let path = out.join(format!("{}_{start:.1}.png", shot.name));
            return image::save_buffer(path, &stage.pixels()?, w, h, image::ColorType::Rgba8).map_err(|e| e.to_string());
        }
        let mut picture = stage.pixels()?;
        if shot.blur > 1 {
            // Half the time between two frames, like a film camera.
            let mut sum: Vec<u32> = picture.iter().map(|v| u32::from(*v)).collect();
            for j in 1..shot.blur {
                aim(&mut stage.engine, t + 0.5 * dt * j as f32 / shot.blur as f32);
                stage.advance(0)?;
                sum.iter_mut().zip(stage.pixels()?).for_each(|(s, v)| *s += u32::from(v));
            }
            picture.iter_mut().zip(sum).for_each(|(p, s)| *p = ((s + shot.blur / 2) / shot.blur) as u8);
        }
        let pipe = video.as_mut().and_then(|v| v.stdin.as_mut()).ok_or("no video")?;
        pipe.write_all(&picture).map_err(|e| format!("ffmpeg stopped: {e}"))?;
    }
    if let Some(mut video) = video {
        drop(video.stdin.take());
        if !video.wait().map_err(|e| e.to_string())?.success() {
            return Err("ffmpeg failed".into());
        }
    }
    println!("{}: {frames} frames in {:.0} s", shot.name, clock.elapsed().as_secs_f32());
    Ok(())
}

fn shoot_tape(card: &Card, film: &Film, shot: &Shot, path: &Path, still: Option<f32>, out: &Path) -> Result<(), String> {
    let (scene, extras) = files::open(path).map_err(|e| e.text(Lang::English).to_string())?;
    let tape = extras.tape.clone().ok_or("no recording")?;
    let [w, h] = film.size.map(|n| n & !1);
    let mut keys = shot.camera.clone();
    keys.sort_by(|a, b| a.t.total_cmp(&b.t));
    let look = |t: f32, now: Camera| camera_at(&keys, t, shot.ease).unwrap_or(now);
    let mut show: Box<dyn FnMut(f32) -> Result<Vec<u8>, String>> = if tape.about.fast.is_some() {
        let mut show = Show::new(&card.device, &card.queue, Renderer::new(&card.device, &card.queue), tape.clone()).ok_or("not of fast flow")?;
        show.render().resize(w, h);
        show.camera = show.look_from(show.camera.yaw, show.camera.pitch);
        patch_view(&mut show.view, &shot.view)?;
        Box::new(move |t| {
            show.camera = look(t, show.camera);
            show.picture(t)
        })
    } else {
        let mut engine = tunnel_with(card, scene, &extras, &tape, [w, h])?;
        patch_view(&mut engine.view, &shot.view)?;
        Box::new(move |t| {
            engine.camera = look(t, engine.camera);
            match &mut engine.deck {
                Deck::Playing(p) => (p.at, p.running) = (t, false),
                _ => return Err("the recording does not fit its scene".into()),
            }
            advance(&mut engine, 0)?;
            pixels(&engine)
        })
    };
    if let Some(t) = still {
        let path = out.join(format!("{}_{t:.1}.png", shot.name));
        return image::save_buffer(path, &show(t)?, w, h, image::ColorType::Rgba8).map_err(|e| e.to_string());
    }
    let mut video = encoder(&out.join(format!("{}.mp4", shot.name)), [w, h], film.fps)?;
    let frames = (tape.seconds() * film.fps as f32).round() as u32;
    for k in 0..frames {
        let picture = show(k as f32 / film.fps as f32)?;
        video.stdin.as_mut().ok_or("no video")?.write_all(&picture).map_err(|e| format!("ffmpeg stopped: {e}"))?;
    }
    drop(video.stdin.take());
    match video.wait() {
        Ok(status) if status.success() => Ok(()),
        _ => Err("ffmpeg failed".into()),
    }
}

/// The engine of the tunnel, playing a recording.
fn tunnel_with(card: &Card, scene: Scene, extras: &Extras, tape: &Arc<Tape>, [w, h]: [u32; 2]) -> Result<Engine, String> {
    let conditions = extras.setup.as_ref().map(Setup::conditions);
    // The smallest tunnel, only until that of the recording is there.
    let mut engine = Engine::new(&card.device, &card.queue, &card.adapter, Arc::new(scene), conditions, Some(1));
    engine.render.resize(w, h);
    wait_for_build(&mut engine)?;
    engine.load_tape(tape.clone());
    wait_for_build(&mut engine)?;
    // The first picture places the walls and chooses the layers.
    advance(&mut engine, 0)?;
    Ok(engine)
}

/// Pixels between the two pictures of a comparison.
const LINE: u32 = 2;

/// The flow of a shot, or two side by side.
struct Stage {
    engine: Engine,
    pair: Option<Pair>,
    size: [u32; 2],
}

impl Stage {
    fn advance(&mut self, steps: u32) -> Result<(), String> {
        let Some(pair) = &mut self.pair else { return advance(&mut self.engine, steps) };
        // A new box in the middle of a shot would stop both flows until both have it.
        if !pair.follow(&mut self.engine) {
            self.wait_for_both()?;
        }
        advance(&mut self.engine, steps)?;
        let Some(pair) = &mut self.pair else { return Ok(()) };
        pair.tick(&self.engine, steps, 16.0);
        self.engine.dev.poll(wgpu::PollType::wait_indefinitely()).map_err(|e| e.to_string())?;
        pair.engine.error.take().map_or(Ok(()), |e| Err(e.text(Lang::English).into()))
    }

    fn wait_for_both(&mut self) -> Result<(), String> {
        let Some(pair) = &mut self.pair else { return Ok(()) };
        let start = std::time::Instant::now();
        loop {
            self.engine.update();
            if pair.follow(&mut self.engine) {
                return Ok(());
            }
            if let Some(e) = self.engine.error.take().or_else(|| pair.engine.error.take()) {
                return Err(e.text(Lang::English).into());
            }
            if start.elapsed().as_secs() > 60 {
                return Err("geometry build timed out".into());
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }

    /// The whole picture as RGBA, row by row.
    fn pixels(&self) -> Result<Vec<u8>, String> {
        let left = pixels(&self.engine)?;
        let Some(pair) = &self.pair else { return Ok(left) };
        let right = pixels(&pair.engine)?;
        let [w, h] = self.size.map(|n| n as usize);
        let half = self.engine.render.size().0 as usize * 4;
        let [r, g, b] = colours::RULE;
        let line = [r, g, b, 255];
        let mut all = Vec::with_capacity(w * h * 4);
        for (a, b) in left.chunks(half).zip(right.chunks(half)) {
            all.extend_from_slice(a);
            // An odd half leaves one more pixel for the line.
            (0..w - 2 * half / 4).for_each(|_| all.extend_from_slice(&line));
            all.extend_from_slice(b);
        }
        Ok(all)
    }
}

fn encoder(path: &Path, [w, h]: [u32; 2], fps: u32) -> Result<Child, String> {
    let mut c = Command::new("ffmpeg");
    c.args(["-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", &format!("{w}x{h}"), "-r", &fps.to_string()]);
    c.args(["-i", "-", "-c:v", "libx264", "-preset", "fast", "-crf", "12", "-pix_fmt", "yuv420p", "-movflags", "+faststart"]);
    c.arg(path).stdin(Stdio::piped());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        c.creation_flags(0x0800_0000); // no console window
    }
    c.spawn().map_err(|e| format!("could not start ffmpeg: {e}"))
}

/// Render the camera path of `extras` with this scene and the layers of the engine to the video file `path`. A
/// second copy of the program does it, frame by frame, while this one stays usable.
pub fn record(path: &Path, scene: &Scene, extras: &Extras, beside: Option<&Scene>, e: &Engine, card: &Wanted, l: Lang) -> Result<Child, String> {
    let text = |e: std::io::Error| e.to_string();
    let work = work_folder();
    std::fs::create_dir_all(&work).map_err(text)?;
    let file = work.join("scene.k3d");
    files::save(scene, extras, &file).map_err(|e| e.text(l).to_string())?;
    let beside = match beside {
        Some(design) => {
            let path = work.join("beside.k3d");
            files::save(design, &Extras::default(), &path).map_err(|e| e.text(l).to_string())?;
            Some(path)
        }
        None => None,
    };
    let keys = extras.setup.as_ref().map_or(vec![], |s| s.camera_path.clone());
    let shot = Shot {
        beside,
        name: path.file_stem().unwrap_or_default().to_string_lossy().into(),
        scene: Some(file),
        cells: Some(e.tunnel.million_cells),
        seconds: keys.last().map_or(0.0, |k| k.t),
        blur: 4,
        view: serde_json::to_value(&e.view).map_err(|e| e.to_string())?,
        camera: keys,
        tracks: [("alpha".to_string(), vec![[0.0, e.alpha]])].into(),
        beta: e.beta,
        turbulence: Some(e.turbulence),
        re: Some(e.re),
        speed: Some(e.speed),
        anim_rate: Some(e.anim_rate),
        real: Some(e.real),
        ..Default::default()
    };
    start(path, shot, card)
}

fn work_folder() -> PathBuf {
    std::env::temp_dir().join(format!("kutta3d-film-{}", std::process::id()))
}

/// The recording in the work folder is as large as a video.
pub fn clean_up() {
    let _ = std::fs::remove_file(work_folder().join("tape.k3rec"));
}

/// Write a recording to the video file `path` with these layers, seen from this camera. Its camera path is used if there is one.
pub fn play(path: &Path, tape: &Tape, extras: &Extras, (view, camera): (&ViewSettings, &Camera), card: &Wanted, l: Lang) -> Result<Child, String> {
    let work = work_folder();
    std::fs::create_dir_all(&work).map_err(|e| e.to_string())?;
    let file = work.join("tape.k3rec");
    tape.save(&file, extras).map_err(|e| e.text(l).to_string())?;
    let keys = extras.setup.as_ref().map(|s| s.camera_path.clone()).filter(|k| k.len() > 1);
    let shot = Shot {
        name: path.file_stem().unwrap_or_default().to_string_lossy().into(),
        tape: Some(file),
        view: serde_json::to_value(view).map_err(|e| e.to_string())?,
        camera: keys.unwrap_or_else(|| vec![CameraKey::of(camera, 0.0)]),
        ..Default::default()
    };
    start(path, shot, card)
}

/// Have a copy of the program write this shot to the file `path`.
fn start(path: &Path, shot: Shot, card: &Wanted) -> Result<Child, String> {
    let text = |e: std::io::Error| e.to_string();
    let work = work_folder();
    let film = Film { size: [1920, 1080], fps: 60, shots: vec![shot] };
    let plan = work.join("plan.json");
    std::fs::write(&plan, serde_json::to_string_pretty(&film).map_err(|e| e.to_string())?).map_err(text)?;
    let folder = path.parent().ok_or("no folder")?;
    let program = std::env::current_exe().map_err(text)?;
    let mut copy = Command::new(program);
    copy.arg("--film").arg(plan).arg("--out").arg(folder);
    // The same graphics card as this window.
    let backend = card.backend.and_then(|b| b.iter_names().next()).map(|(name, _)| name.to_lowercase());
    for (option, value) in [("--gpu", card.name.clone()), ("--backend", backend)] {
        if let Some(value) = value {
            copy.arg(option).arg(value);
        }
    }
    copy.spawn().map_err(text)
}

/// Whether videos can be written on this computer.
pub fn has_ffmpeg() -> bool {
    std::env::var_os("PATH").is_some_and(|path| {
        std::env::split_paths(&path).any(|p| p.join("ffmpeg.exe").is_file() || p.join("ffmpeg").is_file())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plans_and_patches() {
        let film: Film = serde_json::from_str(
            r#"{"shots": [{"name": "a", "real": [2.5, 60], "cuts": [[1, {"dye": {"on": false}}]],
                "tracks": {"alpha": [[0, 2], [2, 9]]}, "camera": [{"t": 0, "target": [0, 0, 0], "yaw": 5, "pitch": 1, "dist": 3}]}]}"#,
        )
        .unwrap();
        assert!(film.fps == 60 && film.shots[0].blur == 1 && film.shots[0].camera[0].fov == 35.0);
        assert!(serde_json::from_str::<Film>(r#"{"shots": [{"nmae": "a"}]}"#).is_err());
        let mut view = ViewSettings::default();
        patch_view(&mut view, &nested("vortices.opacity", 0.25)).unwrap();
        patch_view(&mut view, &film.shots[0].cuts[0].1).unwrap();
        assert!(view.vortices.opacity == 0.25 && !view.dye.on);
        assert!(patch_view(&mut view, &nested("vortices.mode", 1.0)).is_err());
        assert_eq!(film.shots[0].real, Some([2.5, 60.0]));
        let two: Film = serde_json::from_str(r#"{"shots": [{"preset": "winglet", "beside": "wing"}]}"#).unwrap();
        assert!(two.shots[0].beside.is_some() && film.shots[0].beside.is_none());
        patch_view(&mut view, &serde_json::json!({"drops": {"on": true, "kind": "Snow"}})).unwrap();
        assert!(view.drops.on && view.drops.kind == k3d_render::DropKind::Snow && view.drops.size == 1.0);
    }
}
