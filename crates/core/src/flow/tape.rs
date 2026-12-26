//! A recording of the flow: where the smoke lines and the pressure on the walls were at every moment, with the scene that
//! it shows. The engine takes it and plays it; here is what it holds and how it goes into a file.

use crate::{
    project::{files, setup::Extras},
    text::Message,
};
use glam::Vec3;
use k3d_geom::{scene::Scene, types::Domain};
use k3d_render::{Rake, Shot, Smoke};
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
pub const EXTENSION: &str = "k3rec";
const MAGIC: &[u8; 8] = b"KUTTAREC";
const VERSION: u32 = 1;

/// The engine at one moment.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct Pose {
    /// Seconds from the beginning.
    pub(crate) at: f32,
    pub(crate) playhead: f32,
    /// How far the blades of every object are turned.
    pub(crate) turns: Vec<f32>,
}

/// What it was taken of.
#[derive(Clone, Debug, PartialEq)]
pub struct About {
    pub scene: Arc<Scene>,
    pub(crate) domain: Domain,
    pub million_cells: u32,
    /// The smoke lines.
    pub(crate) smoke: Smoke,
    pub(crate) rake: Rake,
    /// Cells that the oncoming air moves in a second of the recording.
    pub(crate) pace: f32,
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
    pace: f32,
    lift_leads: bool,
    poses: Vec<Pose>,
    clocks: Vec<f64>,
    /// Lengths of the lists of cells at the walls, and which one belongs to each moment.
    walls: Vec<usize>,
    wall_of: Vec<usize>,
    /// Words of every moment.
    words: Vec<usize>,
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

    /// Bytes of the moments, in memory as in a file.
    pub fn size(&self) -> u64 {
        self.shots.iter().map(|s| 4 * s.words.len() as u64).sum()
    }

    /// The two moments around a time, which there are at least.
    pub(crate) fn between(&self, t: f32) -> Between {
        let after = self.poses.partition_point(|p| p.at <= t).clamp(1, self.poses.len().max(2) - 1);
        let (a, b) = (self.poses[after - 1].at, self.poses[after].at);
        let span = (b - a).max(1e-6);
        Between { first: after - 1, mix: ((t - a) / span).clamp(0.0, 1.0), span }
    }

    /// Pressure waves run to and fro in the tunnel within a few steps; nothing of the flow is as fast.
    pub(crate) fn smooth_loads(&mut self) {
        const HALF: f32 = 0.06;
        let raw = std::mem::take(&mut self.loads);
        let near = |t: f32| raw.partition_point(|l| l[0] < t - HALF)..raw.partition_point(|l| l[0] <= t + HALF);
        let mean = |t: f32, i: usize| {
            let all = &raw[near(t)];
            all.iter().map(|l| l[i]).sum::<f32>() / all.len() as f32
        };
        self.loads = raw.iter().map(|l| [l[0], mean(l[0], 1), mean(l[0], 2)]).collect();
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
            pace: a.pace,
            lift_leads: a.lift_leads,
            poses: self.poses.clone(),
            clocks: self.shots.iter().map(|s| s.clock).collect(),
            walls: lists.iter().map(|l| l.len()).collect(),
            wall_of,
            words: self.shots.iter().map(|s| s.words.len()).collect(),
            loads: self.loads.clone(),
        };
        let scene = extras.append_to(a.scene.to_json());
        let head = serde_json::to_string(&head).map_err(files::cannot_save)?;
        files::write_atomically_with(path, |file| {
            let mut out = BufWriter::with_capacity(1 << 20, file);
            out.write_all(MAGIC)?;
            out.write_all(&VERSION.to_le_bytes())?;
            for text in [&scene, &head] {
                out.write_all(&(text.len() as u32).to_le_bytes())?;
                out.write_all(text.as_bytes())?;
            }
            for words in lists.iter().map(|l| &l[..]).chain(self.shots.iter().map(|s| &s.words[..])) {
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
        let n = h.poses.len();
        let rising = h.poses.windows(2).all(|p| p[0].at < p[1].at);
        let sizes = [h.clocks.len(), h.wall_of.len(), h.words.len()];
        let sane = domain.n.iter().all(|c| (4..=4096).contains(c)) && domain.dx > 0.0 && domain.origin.is_finite() && domain.ref_len > 0.0 && h.pace > 0.0;
        if n < 2 || !rising || sizes != [n; 3] || !sane || h.poses.iter().any(|p| !p.at.is_finite()) {
            return Err("recording: damaged".into());
        }
        let mut words = |count: usize| -> Result<Vec<u32>, String> { Ok(bytemuck::pod_collect_to_vec(&read(4 * count as u64)?)) };
        let lists = h.walls.iter().map(|l| words(*l).map(Arc::new)).collect::<Result<Vec<_>, _>>()?;
        if lists.iter().any(|l| l.iter().any(|c| u64::from(*c) >= domain.cells())) {
            return Err("recording: damaged".into());
        }
        let mut shots = vec![];
        for ((length, wall), clock) in h.words.iter().zip(&h.wall_of).zip(&h.clocks) {
            let cells = lists.get(*wall).ok_or("recording: damaged")?.clone();
            if *length < cells.len().div_ceil(4) {
                return Err("recording: damaged".into());
            }
            shots.push(Arc::new(Shot { words: words(*length)?, cells, clock: *clock }));
        }
        let about = About { scene: Arc::new(scene), domain, million_cells: h.million_cells, smoke: h.smoke, rake: h.rake, pace: h.pace, lift_leads: h.lift_leads };
        Ok((Tape { about, poses: h.poses, shots, loads: h.loads }, extras))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::presets;

    fn tape() -> Tape {
        let domain = Domain { n: [40, 20, 20], dx: 0.05, origin: Vec3::splat(-0.5), symmetric: false, ground: false, ref_len: 1.0 };
        let scene = Arc::new(presets::get("wing").unwrap());
        let mut t = Tape::new(About { scene, domain, million_cells: 1, smoke: Smoke::default(), rake: Rake::default(), pace: 20.0, lift_leads: true });
        for k in 0..5u32 {
            let pose = Pose { at: k as f32 / RATE, playhead: 0.1 * k as f32, turns: vec![] };
            // Eight nodes and five cells, others from the third moment on.
            let cells = Arc::new(vec![k / 3, 7, 8, 9, 10]);
            t.push(pose, Shot { words: (0..14).map(|w| 100 * k + w).collect(), cells, clock: 0.01 * f64::from(k) });
        }
        t.loads = (0..9).map(|i| [i as f32 / 60.0, 1.0 + 0.1 * (i % 2) as f32, 0.2]).collect();
        t
    }

    #[test]
    fn a_file_gives_back_what_was_recorded() {
        let folder = std::env::temp_dir().join(format!("kutta3d-tape-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let path = folder.join("a.k3rec");
        let old = tape();
        assert!(Arc::ptr_eq(&old.shots[0].cells, &old.shots[2].cells) && old.particles() == 8);
        old.save(&path, &Extras::default()).unwrap();
        let (new, _) = Tape::load(&path).unwrap();
        assert_eq!(new, old);
        assert!(Arc::ptr_eq(&new.shots[3].cells, &new.shots[4].cells));
        // Cut short, of another kind, changed: an error and nothing worse.
        let bytes = std::fs::read(&path).unwrap();
        for cut in [0, 5, 11, 40, bytes.len() / 2, bytes.len() - 1] {
            std::fs::write(&path, &bytes[..cut]).unwrap();
            assert!(Tape::load(&path).is_err(), "{cut}");
        }
        std::fs::write(&path, b"{\"objects\": []}").unwrap();
        assert!(Tape::load(&path).is_err());
        std::fs::remove_dir_all(&folder).unwrap();
    }

    #[test]
    fn every_time_lies_between_two_moments() {
        let t = tape();
        let at = |s: f32| t.between(s);
        assert_eq!((at(0.0).first, at(0.0).mix), (0, 0.0));
        assert_eq!((at(-1.0).first, at(-1.0).mix), (0, 0.0));
        assert_eq!((at(9.0).first, at(9.0).mix), (3, 1.0));
        let b = at(2.25 / RATE);
        assert!(b.first == 2 && (b.mix - 0.25).abs() < 1e-3 && (b.span - 1.0 / RATE).abs() < 1e-5);
        assert!((t.load_at(0, 0.5 / 60.0).unwrap() - 1.05).abs() < 1e-5);
        let mut even = t.clone();
        even.smooth_loads();
        assert!(even.loads.len() == t.loads.len() && even.mean(0)[1] < 0.4 * t.mean(0)[1] && (even.mean(0)[0] - t.mean(0)[0]).abs() < 0.01);
        assert!((t.mean(1)[0] - 0.2).abs() < 1e-6 && t.mean(1)[1] < 1e-6);
    }
}
