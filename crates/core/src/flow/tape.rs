//! A recording of the flow: the smoke and the pressure on the walls at every moment, with the scene that it shows. The engine takes it and plays it; here is what it holds and how it goes into a file.

use crate::{
    analysis::rotor::Pace,
    flow::fast::Fast,
    project::{files, setup::Extras},
    text::Message,
};
use glam::Vec3;
use k3d_geom::{scene::Scene, types::Domain};
use k3d_render::{Rake, Shot, Smoke, Vortices, is_cloud, shot_words, smoke_particles};
use serde::{Deserialize, Serialize};
use std::{
    io::{BufReader, BufWriter, Read, Write},
    path::Path,
    sync::Arc,
};

/// Moments per second. The smoke moves by about two cells from one to the next, and what lies between is interpolated.
pub const RATE: f32 = 30.0;
/// Smoke particles, where the user has not placed the lines himself.
pub const PARTICLES: u32 = 300_000;
pub const SECONDS: std::ops::RangeInclusive<f32> = 2.0..=20.0;
/// Seconds of a recording, whatever somebody asks for.
pub(crate) fn length(seconds: f32) -> f32 {
    if seconds.is_nan() { *SECONDS.start() } else { seconds.clamp(*SECONDS.start(), *SECONDS.end()) }
}

pub const EXTENSION: &str = "k3rec";
const MAGIC: &[u8; 8] = b"KUTTAREC";
/// 1 knew no volume smoke, 2 no shocks. A recording is written as the oldest that has what it holds.
const VERSION: u32 = 3;
/// Cells along an axis, as many as a texture can have.
const MOST_CELLS: u32 = 2048;
/// Of either box of a recording of fast flow, whose fields are made as soon as it is opened. The finest level has 30 million.
const MOST_FAST: u64 = 40_000_000;

/// The engine at one moment.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct Pose {
    /// Seconds from the beginning.
    pub(crate) at: f32,
    pub(crate) playhead: f32,
    /// How far the blades of every object are turned.
    pub(crate) turns: Vec<f32>,
}

/// The wind in the tunnel. Rotors ask for another one than the scene says.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct Air {
    pub(crate) pace: Pace,
    /// Of the real thing, m/s. May be 0.
    pub(crate) wind: f32,
}

impl Air {
    fn is_sane(&self) -> bool {
        [self.pace.inlet, self.pace.unit].iter().all(|v| *v > 0.0 && v.is_finite()) && self.wind.is_finite()
    }
}

/// What it was taken of.
#[derive(Clone, Debug, PartialEq)]
pub struct About {
    pub scene: Arc<Scene>,
    pub(crate) domain: Domain,
    pub million_cells: u32,
    /// The smoke lines, and whether they are shown at the beginning.
    pub(crate) smoke: Smoke,
    pub(crate) rake: Rake,
    /// How the volume smoke looks; None: it holds none.
    pub(crate) vortices: Option<Vortices>,
    /// Cells that the oncoming air moves in a second of the recording.
    pub(crate) pace: f32,
    /// None in files that did not say.
    pub(crate) air: Option<Air>,
    /// The box of the shocks, in flows faster than sound.
    pub(crate) shocks: Option<Domain>,
    /// None in the tunnel.
    pub fast: Option<Fast>,
    /// Lift and drag say something here, and which of them leads.
    pub lift_leads: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Tape {
    pub about: About,
    pub(crate) poses: Vec<Pose>,
    pub(crate) shots: Vec<Arc<Shot>>,
    /// Second, CL and CD.
    pub loads: Vec<[f32; 3]>,
}

/// Between two moments.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Between {
    pub(crate) first: usize,
    pub(crate) mix: f32,
    /// Seconds from the first to the second.
    pub(crate) span: f32,
}

/// A box in a file.
#[derive(Clone, Copy, Serialize, Deserialize)]
struct Box3 {
    cells: [u32; 3],
    dx: f32,
    origin: Vec3,
}

/// The head of a file; the moments follow as plain words.
#[derive(Serialize, Deserialize)]
struct Head {
    cells: [u32; 3],
    dx: f32,
    origin: Vec3,
    symmetric: bool,
    ground: bool,
    ref_len: f32,
    million_cells: u32,
    smoke: Smoke,
    rake: Rake,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    vortices: Option<Vortices>,
    pace: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    air: Option<Air>,
    lift_leads: bool,
    poses: Vec<Pose>,
    clocks: Vec<f64>,
    /// Lengths of the lists of cells at the walls, and which one belongs to each moment.
    walls: Vec<usize>,
    wall_of: Vec<usize>,
    /// Words of every moment.
    words: Vec<usize>,
    /// And of the volume smoke behind each of them, if there is any.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    clouds: Vec<usize>,
    /// The same of the shocks, and their box.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    shocks: Vec<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    wide: Option<Box3>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    fast: Option<Fast>,
    loads: Vec<[f32; 3]>,
}

impl Tape {
    pub(crate) fn new(about: About) -> Tape {
        Tape { about, poses: vec![], shots: vec![], loads: vec![] }
    }

    pub(crate) fn push(&mut self, pose: Pose, mut shot: Shot) {
        // A body at rest that was looked at twice has equal lists.
        if let Some(last) = self.shots.last().filter(|l| l.cells == shot.cells) {
            shot.cells = last.cells.clone();
        }
        self.poses.push(pose);
        self.shots.push(Arc::new(shot));
    }

    pub fn seconds(&self) -> f32 {
        self.poses.last().map_or(0.0, |p| p.at)
    }

    pub fn particles(&self) -> u32 {
        self.shots.first().map_or(0, |s| (s.words.len() - s.cells.len().div_ceil(4)) as u32 / 3 * 2)
    }

    /// Chords or lengths of the body that the air moves in a second.
    pub fn passages_per_second(&self) -> f32 {
        self.about.pace * self.about.domain.dx / self.about.domain.ref_len
    }

    /// Whether it holds the volume smoke.
    pub fn has_cloud(&self) -> bool {
        self.about.vortices.is_some()
    }

    /// Whether it holds the shocks of a flow faster than sound.
    pub fn has_shocks(&self) -> bool {
        self.about.shocks.is_some()
    }

    /// Bytes of the moments, in memory as in a file.
    pub fn size(&self) -> u64 {
        self.sizes().iter().sum()
    }

    /// The same of the lines with the pressure, of the volume smoke and of the shocks.
    pub fn sizes(&self) -> [u64; 3] {
        let bytes = |of: fn(&Shot) -> usize| self.shots.iter().map(|s| 4 * of(s) as u64).sum();
        [bytes(|s| s.words.len()), bytes(|s| s.cloud.len()), bytes(|s| s.shocks.len())]
    }

    /// The two moments around a time, which there are at least.
    pub(crate) fn between(&self, t: f32) -> Between {
        let after = self.poses.partition_point(|p| p.at <= t).clamp(1, self.poses.len().max(2) - 1);
        let (a, b) = (self.poses[after - 1].at, self.poses[after].at);
        let span = (b - a).max(1e-6);
        Between { first: after - 1, mix: ((t - a) / span).clamp(0.0, 1.0), span }
    }

    /// Pressure waves run to and fro in the tunnel within a few steps; nothing of the flow is as fast. And a recording that
    /// was cut short has more loads than moments.
    pub(crate) fn finish_loads(&mut self) {
        const HALF: f32 = 0.06;
        let raw = std::mem::take(&mut self.loads);
        let near = |t: f32| raw.partition_point(|l| l[0] < t - HALF)..raw.partition_point(|l| l[0] <= t + HALF);
        let mean = |t: f32, i: usize| {
            let all = &raw[near(t)];
            all.iter().map(|l| l[i]).sum::<f32>() / all.len() as f32
        };
        let end = self.seconds();
        self.loads = raw.iter().filter(|l| l[0] <= end).map(|l| [l[0], mean(l[0], 1), mean(l[0], 2)]).collect();
    }

    /// Mean and standard deviation of CL (0) or CD (1).
    pub fn mean(&self, which: usize) -> [f32; 2] {
        let values = || self.loads.iter().map(|l| l[which + 1]);
        let n = self.loads.len().max(1) as f32;
        let mean = values().sum::<f32>() / n;
        [mean, (values().map(|v| (v - mean).powi(2)).sum::<f32>() / n).sqrt()]
    }

    /// CL (0) or CD (1) at a time.
    pub fn load_at(&self, which: usize, t: f32) -> Option<f32> {
        let after = self.loads.partition_point(|l| l[0] < t);
        let b = self.loads.get(after).or(self.loads.last())?;
        let a = self.loads.get(after.saturating_sub(1)).unwrap_or(b);
        let mix = if b[0] > a[0] { ((t - a[0]) / (b[0] - a[0])).clamp(0.0, 1.0) } else { 0.0 };
        Some(a[which + 1] + mix * (b[which + 1] - a[which + 1]))
    }

    /// `extras` as in the file of a scene.
    pub fn save(&self, path: &Path, extras: &Extras) -> Result<(), Message> {
        let a = &self.about;
        let mut lists: Vec<&Arc<Vec<u32>>> = vec![];
        let mut wall_of = vec![];
        for s in &self.shots {
            if !lists.last().is_some_and(|l| Arc::ptr_eq(l, &s.cells)) {
                lists.push(&s.cells);
            }
            wall_of.push(lists.len() - 1);
        }
        let head = Head {
            cells: a.domain.n,
            dx: a.domain.dx,
            origin: a.domain.origin,
            symmetric: a.domain.symmetric,
            ground: a.domain.ground,
            ref_len: a.domain.ref_len,
            million_cells: a.million_cells,
            smoke: a.smoke.clone(),
            rake: a.rake.clone(),
            vortices: a.vortices.clone(),
            pace: a.pace,
            air: a.air,
            lift_leads: a.lift_leads,
            poses: self.poses.clone(),
            clocks: self.shots.iter().map(|s| s.clock).collect(),
            walls: lists.iter().map(|l| l.len()).collect(),
            wall_of,
            words: self.shots.iter().map(|s| s.words.len()).collect(),
            fast: a.fast,
            wide: a.shocks.map(|d| Box3 { cells: d.n, dx: d.dx, origin: d.origin }),
            shocks: if self.has_shocks() { self.shots.iter().map(|s| s.shocks.len()).collect() } else { vec![] },
            clouds: if self.has_cloud() { self.shots.iter().map(|s| s.cloud.len()).collect() } else { vec![] },
            loads: self.loads.clone(),
        };
        let scene = extras.append_to(a.scene.to_json());
        let head = serde_json::to_string(&head).map_err(files::cannot_save)?;
        files::write_atomically_with(path, |file| {
            let mut out = BufWriter::with_capacity(1 << 20, file);
            out.write_all(MAGIC)?;
            let version = if a.fast.is_some() || self.has_shocks() { VERSION } else { 1 + u32::from(self.has_cloud()) };
            out.write_all(&version.to_le_bytes())?;
            for text in [&scene, &head] {
                out.write_all(&(text.len() as u32).to_le_bytes())?;
                out.write_all(text.as_bytes())?;
            }
            for words in lists.iter().map(|l| &l[..]).chain(self.shots.iter().flat_map(|s| [&s.words[..], &s.cloud[..], &s.shocks[..]])) {
                out.write_all(bytemuck::cast_slice(words))?;
            }
            out.flush()
        })
        .map_err(files::cannot_save)
    }

    /// The recording and what the file of its scene would hold.
    pub(crate) fn load(path: &Path) -> Result<(Tape, Extras), String> {
        let text = |e: std::io::Error| e.to_string();
        let file = std::fs::File::open(path).map_err(text)?;
        let mut left = file.metadata().map_err(text)?.len();
        let mut file = BufReader::with_capacity(1 << 20, file);
        // Nothing is made room for that the file cannot hold.
        let mut read = |bytes: u64| -> Result<Vec<u8>, String> {
            left = left.checked_sub(bytes).ok_or("recording: cut short")?;
            let mut buf = Vec::new();
            buf.try_reserve_exact(bytes as usize).map_err(|_| "recording: memory")?;
            buf.resize(bytes as usize, 0);
            file.read_exact(&mut buf).map_err(text)?;
            Ok(buf)
        };
        let number = |b: Vec<u8>| bytemuck::pod_read_unaligned::<u32>(&b);
        if read(8)? != MAGIC {
            return Err("recording: other kind".into());
        }
        if number(read(4)?) > VERSION {
            return Err("scene version".into());
        }
        let mut next = || -> Result<String, String> {
            let length = number(read(4)?);
            String::from_utf8(read(u64::from(length))?).map_err(|e| e.to_string())
        };
        let (scene, head) = (next()?, next()?);
        let extras = Extras::from_json(&scene);
        let scene = Scene::from_json(&scene)?;
        let h: Head = serde_json::from_str(&head).map_err(|e| e.to_string())?;
        let domain = Domain { n: h.cells, dx: h.dx, origin: h.origin, symmetric: h.symmetric, ground: h.ground, ref_len: h.ref_len };
        let damaged = || String::from("recording: damaged");
        let n = h.poses.len();
        let rising = h.poses.windows(2).all(|p| p[0].at < p[1].at);
        let clouds = if h.vortices.is_some() { h.clouds } else { vec![0; n] };
        let shocks = if h.wide.is_some() { h.shocks } else { vec![0; n] };
        let wide = h.wide.map(|b| Domain { n: b.cells, dx: b.dx, origin: b.origin, ..domain });
        let sizes = [h.clocks.len(), h.wall_of.len(), h.words.len(), clouds.len(), shocks.len()];
        // Large numbers in the text become infinite.
        let positive = [domain.dx, wide.map_or(1.0, |w| w.dx), domain.ref_len, h.pace].iter().all(|v| *v > 0.0 && v.is_finite());
        let boxed = |d: &Domain| d.n.iter().all(|c| (4..=MOST_CELLS).contains(c)) && d.origin.is_finite() && (h.fast.is_none() || d.cells() <= MOST_FAST);
        let sane = boxed(&domain) && wide.is_none_or(|w| boxed(&w)) && positive && h.air.is_none_or(|a| a.is_sane()) && h.fast.is_none_or(|f| f.is_sane());
        let finite = h.poses.iter().all(|p| p.playhead.is_finite() && p.turns.iter().all(|t| t.is_finite())) && h.loads.iter().flatten().all(|l| l.is_finite());
        // They rise, so the length is more than nothing. There are `RATE` of them in a second; far fewer were not recorded.
        let timed = n >= 2 && rising && h.poses[0].at >= 0.0 && h.poses[n - 1].at <= n as f32;
        if !timed || sizes != [n; 5] || !sane || !finite {
            return Err(damaged());
        }
        let mut words = |count: usize| -> Result<Vec<u32>, String> {
            let bytes = (count as u64).checked_mul(4).ok_or_else(damaged)?;
            Ok(bytemuck::pod_collect_to_vec(&read(bytes)?))
        };
        let lists = h.walls.iter().map(|l| words(*l).map(Arc::new)).collect::<Result<Vec<_>, _>>()?;
        // Walls take no more of the tunnel than the recorder has room for.
        let fits = |l: &[u32]| l.len() as u64 <= domain.cells() / 8 + 4 && l.iter().all(|c| u64::from(*c) < domain.cells());
        if !lists.iter().all(|l| fits(l)) {
            return Err(damaged());
        }
        let particles = smoke_particles(&h.smoke, &h.rake, &domain);
        let mut shots = vec![];
        for ((((length, wall), clock), cloud), shocks) in h.words.iter().zip(&h.wall_of).zip(&h.clocks).zip(&clouds).zip(&shocks) {
            let cells = lists.get(*wall).ok_or_else(damaged)?.clone();
            if *length != shot_words(particles, cells.len()) {
                return Err(damaged());
            }
            let shot = Shot { words: words(*length)?, cells, clock: *clock, cloud: words(*cloud)?, shocks: words(*shocks)? };
            if !is_cloud(&shot.cloud, &domain) || !is_cloud(&shot.shocks, wide.as_ref().unwrap_or(&domain)) {
                return Err(damaged());
            }
            shots.push(Arc::new(shot));
        }
        let about = About { scene: Arc::new(scene), domain, million_cells: h.million_cells, smoke: h.smoke, rake: h.rake, vortices: h.vortices, pace: h.pace, air: h.air, shocks: wide, fast: h.fast, lift_leads: h.lift_leads };
        Ok((Tape { about, poses: h.poses, shots, loads: h.loads }, extras))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flow::fast::{Level, Loads, Share};
    use k3d_geom::presets;

    /// `smoky`: with volume smoke.
    fn tape(smoky: bool) -> Tape {
        let domain = Domain { n: [40, 20, 20], dx: 0.05, origin: Vec3::splat(-0.5), symmetric: false, ground: false, ref_len: 1.0 };
        let scene = Arc::new(presets::get("wing").unwrap());
        let air = Some(Air { pace: Pace { inlet: 0.02, unit: 0.08 }, wind: 3.0 });
        let vortices = smoky.then(|| Vortices { opacity: 0.3, ..Default::default() });
        let (smoke, rake) = (Smoke { particles: 10_000, ..Default::default() }, Rake { count: 1, ..Default::default() });
        let words = shot_words(smoke_particles(&smoke, &rake, &domain), 5) as u32;
        let mut t = Tape::new(About { scene, domain, million_cells: 1, smoke, rake, vortices, pace: 20.0, air, shocks: None, fast: None, lift_leads: true });
        for k in 0..5u32 {
            let pose = Pose { at: k as f32 / RATE, playhead: 0.1 * k as f32, turns: vec![] };
            // Five cells at the walls, others from the third moment on.
            let cells = Arc::new(vec![k / 3, 7, 8, 9, 10]);
            // One block of smoke more every time, none at first.
            let blocks = (0..k).flat_map(|b| [b, 0xffff_0000, 7, 0, 1, 2, 3, 4, 5, 6, 7]);
            let cloud = if smoky { [k, 1].into_iter().chain(blocks).collect() } else { vec![] };
            t.push(pose, Shot { words: (0..words).map(|w| 10_000 * k + w).collect(), cells, clock: 0.01 * f64::from(k), cloud, shocks: vec![] });
        }
        t.loads = (0..9).map(|i| [i as f32 / 60.0, 1.0 + 0.1 * (i % 2) as f32, 0.2]).collect();
        t
    }

    #[test]
    fn a_file_gives_back_what_was_recorded() {
        let folder = std::env::temp_dir().join(format!("kutta3d-tape-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let path = folder.join("a.k3rec");
        for smoky in [false, true] {
            let old = tape(smoky);
            assert!(Arc::ptr_eq(&old.shots[0].cells, &old.shots[2].cells) && old.particles() == 2784);
            old.save(&path, &Extras::default()).unwrap();
            let (new, _) = Tape::load(&path).unwrap();
            assert_eq!(new, old);
            assert!(Arc::ptr_eq(&new.shots[3].cells, &new.shots[4].cells));
            // Cut short, of another kind, changed: an error and nothing worse.
            let bytes = std::fs::read(&path).unwrap();
            assert_eq!(bytes[8], 1 + u8::from(smoky));
            for cut in [0, 5, 11, 40, bytes.len() / 2, bytes.len() - 1] {
                std::fs::write(&path, &bytes[..cut]).unwrap();
                assert!(Tape::load(&path).is_err(), "{cut}");
            }
        }
        std::fs::write(&path, b"{\"objects\": []}").unwrap();
        assert!(Tape::load(&path).is_err());
        std::fs::remove_dir_all(&folder).unwrap();
    }

    /// Its fields are made when it is opened, whatever little it holds.
    #[test]
    fn a_fast_recording_of_too_many_cells_is_refused() {
        let path = std::env::temp_dir().join(format!("kutta3d-wide-{}.k3rec", std::process::id()));
        for (n, fine) in [([400, 300, 300], true), ([2048, 2048, 2048], false)] {
            let mut t = tape(false);
            t.about.domain.n = n;
            t.about.fast = Some(Fast { mach: 2.0, alpha: 0.0, tilt: 0.0, level: Level::Fine, fineness: 53.0, fin_cells: None, loads: None });
            let words = shot_words(smoke_particles(&t.about.smoke, &t.about.rake, &t.about.domain), 5);
            t.shots = t.shots.iter().map(|s| Arc::new(Shot { words: vec![0; words], cells: s.cells.clone(), clock: s.clock, cloud: vec![], shocks: vec![] })).collect();
            t.save(&path, &Extras::default()).unwrap();
            assert_eq!(Tape::load(&path).is_ok(), fine, "{n:?}");
        }
        std::fs::remove_file(&path).unwrap();
    }

    /// Whatever can be recorded can be read again.
    #[test]
    fn the_ends_of_every_setting_come_back() {
        let folder = std::env::temp_dir().join(format!("kutta3d-ends-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let path = folder.join("a.k3rec");
        let small = Domain { n: [40, 20, 20], dx: 0.05, origin: Vec3::ZERO, symmetric: false, ground: false, ref_len: 1.0 };
        let domains = [small, Domain { n: [1024, 4, 4], symmetric: true, dx: 1e-4, ..small }, Domain { n: [4, 4, 4], ground: true, dx: 50.0, ..small }];
        let paces = [(0.08, 0.0), (0.02, 300.0), (0.12, 0.01)].map(|(inlet, wind)| Air { pace: Pace::new(inlet, 100.0 * inlet), wind });
        let lines = [(10_000, false, 1), (1_000_000, true, 2048), (1_000_000, false, 2048)];
        for (domain, (air, (particles, inlet, count))) in domains.into_iter().zip(paces.into_iter().zip(lines)) {
            for scale in [0, 1, 2] {
                for moments in [2, *SECONDS.end() as u32 * RATE as u32 + 1] {
                    let (smoke, rake) = (Smoke { particles, inlet, ..Default::default() }, Rake { count, ..Default::default() });
                    // As many cells at the walls as `Recorder` has room for, and every block full. Long ones once with little in them.
                    let all = domain.cells() / 8;
                    let cells = Arc::new((0..all as u32).collect::<Vec<_>>());
                    let words = vec![7; shot_words(smoke_particles(&smoke, &rake, &domain), cells.len())];
                    if moments > 2 && words.len() > 20_000 {
                        continue;
                    }
                    let blocks: u32 = if scale == 0 { 0 } else { domain.n.iter().map(|n| n.div_ceil(scale).div_ceil(4)).product() };
                    let cloud: Vec<u32> = match scale {
                        0 => vec![],
                        _ => [blocks, scale].into_iter().chain((0..blocks).rev().flat_map(|b| [b, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])).collect(),
                    };
                    let vortices = (scale > 0).then(Vortices::default);
                    // As long as a scale of 1 is asked for, some have shocks as well, in a box of their own.
                    let shocks = (scale == 1).then_some(Domain { origin: Vec3::ONE, ..domain });
                    let share = Share { mean: 0.1, spread: 0.0 };
                    let loads = (moments > 2).then_some(Loads { body: share, fins: share, base: share });
                    let fast = (scale == 1).then_some(Fast { mach: 5.0, alpha: -10.0, tilt: 10.0, level: Level::Fine, fineness: 40.0, fin_cells: Some(1.8), loads });
                    let about = About { smoke, rake, vortices, shocks, fast, domain, air: Some(air), ..tape(false).about };
                    let mut t = Tape::new(about);
                    for k in 0..moments {
                        let pose = Pose { at: k as f32 / RATE, playhead: 0.0, turns: vec![0.0, 6.2] };
                        t.push(pose, Shot { words: words.clone(), cells: cells.clone(), clock: 0.5, cloud: cloud.clone(), shocks: if scale == 1 { cloud.clone() } else { vec![] } });
                    }
                    t.save(&path, &Extras::default()).unwrap();
                    assert!(Tape::load(&path).unwrap().0 == t, "{domain:?} {air:?}, scale {scale}, {moments} moments");
                }
            }
        }
        std::fs::remove_dir_all(&folder).unwrap();
    }

    /// Files that nobody recorded: an error, never a panic, a huge allocation or something the graphics card refuses.
    #[test]
    fn a_damaged_file_is_refused() {
        let folder = std::env::temp_dir().join(format!("kutta3d-damaged-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let path = folder.join("a.k3rec");
        tape(true).save(&path, &Extras::default()).unwrap();
        let whole = std::fs::read(&path).unwrap();
        // Magic, version, the two texts with their lengths, plain words.
        let number = |at: usize| u32::from_le_bytes(whole[at..at + 4].try_into().unwrap()) as usize;
        let head_at = 16 + number(12);
        let words_at = head_at + 4 + number(head_at);
        let head: serde_json::Value = serde_json::from_slice(&whole[head_at + 4..words_at]).unwrap();
        let with = |head: &str, words: &[u8]| [&whole[..head_at], &(head.len() as u32).to_le_bytes(), head.as_bytes(), words].concat();
        let is_refused = |bytes: &[u8]| {
            std::fs::write(&path, bytes).unwrap();
            Tape::load(&path).is_err()
        };
        assert!(!is_refused(&with(&head.to_string(), &whole[words_at..])));
        // Words that times four are few again in 64 bits.
        let wrapping = |words: usize| ((1u64 << 62) + words as u64).to_string();
        let words = tape(true).shots[4].words.len();
        let [clouds, large, cells, more] = [wrapping(0), wrapping(words), wrapping(5), (words + 3).to_string()];
        let heads: [(&str, &str); 28] = [
            ("/poses/0/at", "-0.01"),
            ("/poses/4/at", "0.05"),
            ("/poses/4/at", "5.1"),
            ("/poses/4/at", "1e30"),
            ("/poses/4/at", "1e300"),
            ("/poses/1/playhead", "1e300"),
            ("/poses", "[]"),
            ("/loads/0/1", "1e300"),
            ("/cells/0", "0"),
            ("/cells/0", "4294967295"),
            ("/cells", "[2049, 4, 4]"),
            // Too small for the blocks and the cells at the walls.
            ("/cells", "[4, 4, 4]"),
            ("/dx", "1e300"),
            ("/ref_len", "0"),
            ("/pace", "-1"),
            ("/air/pace/unit", "0"),
            ("/air/wind", "1e300"),
            ("/clocks", "[0]"),
            ("/clouds", "[2]"),
            ("/clouds/4", &clouds),
            ("/words/4", &large),
            ("/walls/1", &cells),
            // Nodes that the settings do not give.
            ("/words/4", &more),
            ("/rake/count", "2"),
            ("/words/4", "1000000000000"),
            ("/words/0", "1"),
            ("/clouds/4", "45"),
            ("/wall_of/2", "2"),
        ];
        for (place, value) in heads {
            let mut head = head.clone();
            // As text, because a number beyond the range of f64 cannot be made otherwise.
            *head.pointer_mut(place).unwrap() = "HERE".into();
            let head = head.to_string().replace("\"HERE\"", value);
            assert!(is_refused(&with(&head, &whole[words_at..])), "{place} {value}");
        }
        // The smoke of the last moment: how many, scale, then blocks 0 to 3.
        let cloud = whole.len() - 4 * (2 + 4 * 11);
        for (word, value) in [(0, 5), (0, 3), (0, u32::MAX), (1, 0), (1, 3), (2, 3), (2 + 3 * 11, 250), (2 + 3 * 11, u32::MAX)] {
            let mut bytes = whole.clone();
            bytes[cloud + 4 * word..][..4].copy_from_slice(&value.to_le_bytes());
            assert!(is_refused(&bytes), "word {word}: {value}");
        }
        for cut in [words_at - 1, words_at, cloud, cloud + 4, whole.len() - 1] {
            assert!(is_refused(&whole[..cut]), "cut at {cut}");
        }
        // Odd numbers of cells: 10 x 6 x 6 blocks instead of 10 x 5 x 5.
        let odd = head.to_string().replace("\"cells\":[40,20,20]", "\"cells\":[40,21,21]");
        assert!(odd.contains("[40,21,21]") && !is_refused(&with(&odd, &whole[words_at..])));
        std::fs::remove_dir_all(&folder).unwrap();
    }

    #[test]
    fn a_recording_has_a_sane_length() {
        assert_eq!([-1.0, 0.0, 7.0, 1e30, f32::INFINITY, f32::NAN].map(length), [2.0, 2.0, 7.0, 20.0, 20.0, 2.0]);
    }

    #[test]
    fn every_time_lies_between_two_moments() {
        let t = tape(false);
        let at = |s: f32| t.between(s);
        assert_eq!((at(0.0).first, at(0.0).mix), (0, 0.0));
        assert_eq!((at(-1.0).first, at(-1.0).mix), (0, 0.0));
        assert_eq!((at(9.0).first, at(9.0).mix), (3, 1.0));
        let b = at(2.25 / RATE);
        assert!(b.first == 2 && (b.mix - 0.25).abs() < 1e-3 && (b.span - 1.0 / RATE).abs() < 1e-5);
        assert!((t.load_at(0, 0.5 / 60.0).unwrap() - 1.05).abs() < 1e-5);
        let mut even = t.clone();
        even.finish_loads();
        assert!(even.loads.len() == t.loads.len() && even.mean(0)[1] < 0.4 * t.mean(0)[1] && (even.mean(0)[0] - t.mean(0)[0]).abs() < 0.01);
        // Nothing is left of what came after the last moment.
        even.poses.truncate(3);
        even.finish_loads();
        assert_eq!(even.loads.len(), 5);
        assert!((t.mean(1)[0] - 0.2).abs() < 1e-6 && t.mean(1)[1] < 1e-6);
    }
}
