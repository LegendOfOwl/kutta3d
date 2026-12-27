//! Moments of the smoke and of the pressure on the walls, taken from the flow and shown again later: the camera is
//! free then, and the flow need not run. The volume smoke has a file of its own, tape_cloud.rs. What a moment is worth and when to take one is up to the caller.

use crate::{
    Moment,
    gpu::{Card, Maker, group, over_cells, volume_texture},
    smoke, tape_cloud,
};
use bytemuck::{Pod, Zeroable};
use k3d_geom::types::Domain;
use std::sync::{
    Arc,
    atomic::{
        AtomicU8,
        Ordering::{Acquire, Release},
    },
};
use wgpu::*;

/// Moments on their way from the graphics card.
const SLOTS: usize = 4;
const FREE: u8 = 0;
const BUSY: u8 = 1;
const READY: u8 = 2;
const FAILED: u8 = 3;

/// Why a moment has not arrived.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShotError {
    /// The memory of the computer is full.
    Memory,
    /// The graphics card did not hand it over.
    Lost,
}

impl From<std::collections::TryReserveError> for ShotError {
    fn from(_: std::collections::TryReserveError) -> Self {
        ShotError::Memory
    }
}

/// One moment. It means something only together with the domain and the smoke settings it was taken with.
#[derive(Debug, PartialEq)]
pub struct Shot {
    /// Three words for every two nodes of the smoke, then a byte for every one of `cells`, see tape.wgsl.
    pub words: Vec<u32>,
    /// The cells at the walls; the same for all moments of a body at rest.
    pub cells: Arc<Vec<u32>>,
    /// Where the nodes are in their lives, 0..1.
    pub clock: f64,
    /// The volume smoke, see `is_cloud`. Empty if it was not taken.
    pub cloud: Vec<u32>,
    /// The shocks of a flow faster than sound in the same form, in the box of `Renderer::bind_shocks`.
    pub shocks: Vec<u32>,
}

/// What lies between two moments.
#[derive(Clone)]
pub struct Play {
    pub first: Arc<Shot>,
    pub second: Arc<Shot>,
    /// 0..1 from one to the other.
    pub mix: f32,
    /// Cells of flow between them.
    pub span: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct PlayU {
    mix: f32,
    walls: f32,
    count: u32,
    smoke: u32,
}

pub(crate) struct Pipes {
    find: ComputePipeline,
    take_smoke: ComputePipeline,
    take_walls: ComputePipeline,
    play_smoke: ComputePipeline,
    play_walls: ComputePipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        let take = |entry| m.compute(entry, "tape_take", &m.l.tape_take);
        let play = |entry| m.compute(entry, "tape_play", &m.l.tape_play);
        Pipes {
            find: take("cs_find"),
            take_smoke: take("cs_take_smoke"),
            take_walls: take("cs_take_walls"),
            play_smoke: play("cs_play_smoke"),
            play_walls: play("cs_play_walls"),
        }
    }
}

/// Words that the smoke of a moment takes.
fn smoke_words(particles: u32) -> usize {
    particles.div_ceil(2) as usize * 3
}

/// `Shot::words` of a moment with so many nodes and cells at the walls.
pub fn shot_words(particles: u32, cells: usize) -> usize {
    smoke_words(particles) + cells.div_ceil(4)
}

struct Slot {
    buf: Buffer,
    state: Arc<AtomicU8>,
    clock: f64,
    /// The cells were looked for anew.
    found: bool,
}

/// Takes moments.
pub(crate) struct Recorder {
    slots: Vec<Slot>,
    /// In the order in which they were taken.
    under_way: std::collections::VecDeque<usize>,
    /// Where one moment is gathered.
    taken: Buffer,
    /// How many cells there are at the walls, then which.
    found: Buffer,
    /// The volume smoke and the shocks.
    clouds: [Option<tape_cloud::Taker>; 2],
    /// How many of the cells fit.
    room: u32,
    particles: u32,
    cells: Option<Arc<Vec<u32>>>,
}

impl Recorder {
    /// `room` for so many cells at the walls.
    pub fn new(card: &Card, particles: u32, room: u32, clouds: [Option<tape_cloud::Taker>; 2]) -> Recorder {
        let room = room.next_multiple_of(4).max(4);
        let buffer = |label, size, usage| card.dev.create_buffer(&BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false });
        let gathered = BufferUsages::STORAGE | BufferUsages::COPY_SRC | BufferUsages::COPY_DST;
        let taken = buffer("tape moment", 4 * smoke_words(particles) as u64 + u64::from(room), gathered);
        let found = buffer("tape walls", 4 + 4 * u64::from(room), gathered);
        let whole = taken.size() + found.size() + clouds.iter().flatten().map(|c| c.gathered.size()).sum::<u64>();
        let slots = (0..SLOTS)
            .map(|_| Slot {
                buf: buffer("tape readback", whole, BufferUsages::MAP_READ | BufferUsages::COPY_DST),
                state: Arc::new(AtomicU8::new(FREE)),
                clock: 0.0,
                found: false,
            })
            .collect();
        Recorder { slots, under_way: Default::default(), taken, found, clouds, room, particles, cells: None }
    }

    pub fn is_ready(&self) -> bool {
        self.slots.iter().any(|s| s.state.load(Acquire) == FREE)
    }

    /// Take the present moment. `shown`: the volume smoke, as `cs_show` leaves it, and the shocks. `moved`: the walls stand elsewhere than at the last one.
    pub fn take(&mut self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, d: &Domain, (smoke, shown): (&smoke::Layer, [Option<(&TextureView, Domain)>; 2]), moved: bool) {
        let Some(index) = self.slots.iter().position(|s| s.state.load(Acquire) == FREE) else { return };
        let find = moved || self.cells.is_none() && self.under_way.is_empty();
        let all = [&smoke.nodes, &self.taken, &self.found].map(|b| b.as_entire_binding());
        let own = group(&card.dev, &card.l.tape_take, &(0..).zip(all).collect::<Vec<_>>());
        if find {
            enc.clear_buffer(&self.found, 0, Some(4));
        }
        {
            let pipes = &card.p.tape;
            let mut p = enc.begin_compute_pass(&ComputePassDescriptor { label: Some("tape take"), timestamp_writes: None });
            p.set_bind_group(0, globals, &[]);
            p.set_bind_group(1, &own, &[]);
            if find {
                p.set_pipeline(&pipes.find);
                over_cells(&mut p, d.n);
            }
            p.set_pipeline(&pipes.take_smoke);
            p.dispatch_workgroups(self.particles.div_ceil(2).div_ceil(64), 1, 1);
            p.set_pipeline(&pipes.take_walls);
            p.dispatch_workgroups(self.room.div_ceil(4).div_ceil(64), 1, 1);
        }
        for (cloud, shown) in self.clouds.iter().zip(shown) {
            if let (Some(cloud), Some((shown, d))) = (cloud, shown) {
                cloud.take(enc, card, globals, &d, shown);
            }
        }
        let s = &mut self.slots[index];
        enc.copy_buffer_to_buffer(&self.taken, 0, &s.buf, 0, self.taken.size());
        if find {
            enc.copy_buffer_to_buffer(&self.found, 0, &s.buf, self.taken.size(), self.found.size());
        }
        let mut at = self.taken.size() + self.found.size();
        for cloud in self.clouds.iter().flatten() {
            enc.copy_buffer_to_buffer(&cloud.gathered, 0, &s.buf, at, cloud.gathered.size());
            at += cloud.gathered.size();
        }
        (s.clock, s.found) = (smoke.clock, find);
        s.state.store(BUSY, Release);
        let state = s.state.clone();
        enc.map_buffer_on_submit(&s.buf, MapMode::Read, .., move |r| state.store(if r.is_ok() { READY } else { FAILED }, Release));
        self.under_way.push_back(index);
    }

    /// The next moment, in order, once it has arrived or failed. The device has to be polled by somebody.
    pub fn next(&mut self) -> Option<Result<Shot, ShotError>> {
        let index = *self.under_way.front()?;
        let s = &self.slots[index];
        match s.state.load(Acquire) {
            READY => {}
            FAILED => {
                self.under_way.pop_front();
                s.state.store(FREE, Release);
                return Some(Err(ShotError::Lost));
            }
            _ => return None,
        }
        self.under_way.pop_front();
        let shot = s.buf.slice(..).get_mapped_range().map_err(|_| ShotError::Lost).and_then(|bytes| {
            let bytes: &[u8] = &bytes;
            let (moment, found) = bytes.split_at(self.taken.size() as usize);
            let (found, mut rest) = found.split_at(self.found.size() as usize);
            if s.found {
                let count = bytemuck::pod_read_unaligned::<u32>(&found[..4]).min(self.room) as usize;
                self.cells = Some(Arc::new(copied(&found[4..4 + 4 * count])?));
            }
            let cells = self.cells.clone().unwrap_or_default();
            let length = 4 * shot_words(self.particles, cells.len());
            let mut blocks = [vec![], vec![]];
            for (blocks, taker) in blocks.iter_mut().zip(&mut self.clouds) {
                if let Some(taker) = taker {
                    let (own, others) = rest.split_at(taker.gathered.size() as usize);
                    (*blocks, rest) = (copied(&own[..taker.length(own)])?, others);
                }
            }
            let [cloud, shocks] = blocks;
            Ok(Shot { words: copied(&moment[..length])?, cells, clock: s.clock, cloud, shocks })
        });
        s.buf.unmap();
        s.state.store(FREE, Release);
        Some(shot)
    }
}

fn copied(bytes: &[u8]) -> Result<Vec<u32>, std::collections::TryReserveError> {
    let mut words = Vec::new();
    words.try_reserve_exact(bytes.len() / 4)?;
    words.extend(bytes.chunks_exact(4).map(bytemuck::pod_read_unaligned::<u32>));
    Ok(words)
}

/// A storage buffer with these words, in an old one if it has the right size.
pub(crate) fn upload(card: &Card, words: &[u32], old: Option<Buffer>) -> Buffer {
    let size = (4 * words.len() as u64).max(16);
    let buf = old.filter(|b| b.size() >= size && b.size() < 2 * size).unwrap_or_else(|| {
        let usage = BufferUsages::STORAGE | BufferUsages::COPY_DST;
        card.dev.create_buffer(&BufferDescriptor { label: Some("tape moment"), size, usage, mapped_at_creation: false })
    });
    card.queue.write_buffer(&buf, 0, bytemuck::cast_slice(words));
    buf
}

/// Shows moments again.
pub(crate) struct Player {
    play: Play,
    /// The buffers of the two moments, which change places as the time goes on.
    held: [Option<(Arc<Shot>, Buffer)>; 2],
    cells: Option<(Arc<Vec<u32>>, Buffer)>,
    uniform: Buffer,
    cloud: Option<tape_cloud::Player>,
    shocks: tape_cloud::Pair,
    /// Stands where the shaders find the flow, which is written to here.
    pub blank: TextureView,
    pub no_geo: Buffer,
}

impl Player {
    pub fn new(card: &Card, play: Play) -> Player {
        let usage = BufferUsages::UNIFORM | BufferUsages::COPY_DST;
        let uniform = card.dev.create_buffer(&BufferDescriptor { label: Some("tape play"), size: size_of::<PlayU>() as u64, usage, mapped_at_creation: false });
        let no_geo = card.dev.create_buffer(&BufferDescriptor { label: Some("blank geo"), size: 16, usage: BufferUsages::STORAGE, mapped_at_creation: false });
        Player { play, held: [None, None], cells: None, uniform, cloud: None, shocks: Default::default(), blank: volume_texture(&card.dev, "blank", [1; 3], TextureUsages::TEXTURE_BINDING), no_geo }
    }

    pub fn set(&mut self, play: Play) {
        self.play = play;
    }

    pub fn span(&self) -> f32 {
        self.play.span
    }

    /// Of the moment that is shown, for nodes that live for `life` cells.
    pub fn clock(&self, life: f32) -> f64 {
        self.play.first.clock + f64::from(self.play.mix * self.play.span / life)
    }

    /// Whether both moments have volume smoke.
    pub fn has_cloud(&self) -> bool {
        !self.play.first.cloud.is_empty() && !self.play.second.cloud.is_empty()
    }

    /// The shocks of both moments and how far it is from the first to the second. `n`: cells of their box.
    pub fn shocks(&mut self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, n: [u32; 3]) -> Option<([&TextureView; 2], f32)> {
        let pair = self.shocks.hold(enc, card, globals, n, tape_cloud::Kind::Shocks, [&self.play.first, &self.play.second])?;
        Some((pair, self.play.mix))
    }

    /// Put the volume smoke in the place of that of the flow. `globals`: with the flow, whose walls count.
    pub fn encode_cloud(&mut self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, m: &Moment, show: &TextureView) {
        let cloud = self.cloud.get_or_insert_with(|| tape_cloud::Player::new(card));
        cloud.encode(enc, card, globals, m.d.n, [&self.play.first, &self.play.second], (self.play.mix, self.play.span), show);
    }

    /// Bring both moments to the graphics card, unless they are there.
    fn hold(&mut self, card: &Card) {
        let wanted = [&self.play.first, &self.play.second];
        let is = |held: &Option<(Arc<Shot>, Buffer)>, shot: &Arc<Shot>| held.as_ref().is_some_and(|h| Arc::ptr_eq(&h.0, shot));
        if !is(&self.held[0], wanted[0]) && (is(&self.held[1], wanted[0]) || is(&self.held[0], wanted[1])) {
            self.held.swap(0, 1);
        }
        for (held, shot) in self.held.iter_mut().zip(wanted) {
            if !is(held, shot) {
                *held = Some((shot.clone(), upload(card, &shot.words, held.take().map(|h| h.1))));
            }
        }
    }

    /// Put the nodes and the pressure of the moment in place of those of the flow; `globals` with `blank` for it. A moment that does not belong to these
    /// settings is left out.
    pub fn encode(&mut self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, m: &Moment, smoke: (&smoke::Layer, &smoke::Work), field: &TextureView) {
        let particles = smoke.1.particles();
        let fits = |s: &Shot| s.words.len() == shot_words(particles, s.cells.len()) && s.cells.iter().all(|c| u64::from(*c) < m.d.cells());
        // The cells are looked at once per list only.
        let known = |s: &Shot| self.cells.as_ref().is_some_and(|c| Arc::ptr_eq(&c.0, &s.cells)) && s.words.len() == shot_words(particles, s.cells.len());
        if ![&self.play.first, &self.play.second].iter().all(|s| known(s) || fits(s)) {
            return;
        }
        self.hold(card);
        // A moving body has other cells at every moment: those of the nearer one.
        let (first, second, mix) = (&self.play.first, &self.play.second, self.play.mix);
        let same = Arc::ptr_eq(&first.cells, &second.cells) || first.cells == second.cells;
        let walls = if same { mix } else { mix.round() };
        let cells = if walls < 0.5 { &first.cells } else { &second.cells };
        if !self.cells.as_ref().is_some_and(|c| Arc::ptr_eq(&c.0, cells)) {
            self.cells = Some((cells.clone(), upload(card, cells, self.cells.take().map(|c| c.1))));
        }
        card.queue.write_buffer(&self.uniform, 0, bytemuck::bytes_of(&PlayU { mix, walls, count: cells.len() as u32, smoke: smoke_words(particles) as u32 }));
        let ([Some(a), Some(b)], Some(list)) = (&self.held, &self.cells) else { return };
        let own = group(
            &card.dev,
            &card.l.tape_play,
            &[
                (0, smoke.0.nodes.as_entire_binding()),
                (1, a.1.as_entire_binding()),
                (2, b.1.as_entire_binding()),
                (3, list.1.as_entire_binding()),
                (4, self.uniform.as_entire_binding()),
                (5, BindingResource::TextureView(field)),
            ],
        );
        let pipes = &card.p.tape;
        let mut p = enc.begin_compute_pass(&ComputePassDescriptor { label: Some("tape play"), timestamp_writes: None });
        p.set_bind_group(0, globals, &[]);
        p.set_bind_group(1, &own, &[]);
        if smoke.1.on {
            p.set_pipeline(&pipes.play_smoke);
            p.dispatch_workgroups(particles.div_ceil(64), 1, 1);
        }
        let groups = (cells.len() as u32).div_ceil(64);
        if groups > 0 {
            p.set_pipeline(&pipes.play_walls);
            p.dispatch_workgroups(groups.min(65535), groups.div_ceil(65535), 1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Renderer, ViewSettings,
        tests::{WALL, domain, gpu},
    };
    use glam::Vec4;

    #[test]
    #[ignore = "needs a GPU"]
    fn what_lies_between_two_moments_comes_back() {
        let g = gpu();
        let mut r = Renderer::new(&g.dev, &g.q);
        let d = domain();
        g.blow(&mut r, d);
        r.resize(200, 120);
        let mut v = ViewSettings::default();
        (v.smoke.on, v.smoke.particles, v.vortices.on, v.dye.on) = (true, 20_000, false, false);
        for _ in 0..3 {
            g.frame(&mut r, &v, &[], 7.0);
        }
        r.start_tape(&v.smoke, &v.rake, 100, [None; 2]);
        let nodes = |r: &Renderer| -> Vec<Vec4> { g.read(&copied(&g, &r.smoke.nodes)) };
        let take = |r: &mut Renderer| {
            let mut enc = g.dev.create_command_encoder(&Default::default());
            r.take_shot(&mut enc, false);
            g.q.submit([enc.finish()]);
            let _ = g.dev.poll(PollType::wait_indefinitely());
            Arc::new(r.next_shot().unwrap().unwrap())
        };
        let first = take(&mut r);
        g.frame(&mut r, &v, &[], 1.0);
        let middle = nodes(&r);
        g.frame(&mut r, &v, &[], 1.0);
        let second = take(&mut r);
        let end = nodes(&r);
        // The cells at the wall, found once.
        assert_eq!(first.cells.iter().copied().collect::<std::collections::BTreeSet<_>>(), (WALL as u32..WALL as u32 + 5).collect());
        assert!(Arc::ptr_eq(&first.cells, &second.cells));
        // Cp 0 is the middle of the scale.
        assert_eq!(first.words[first.words.len() - 2], 0x80808080);
        let particles = middle.len();
        for (mix, wanted) in [(0.5, &middle), (1.0, &end)] {
            r.play(Some(Play { first: first.clone(), second: second.clone(), mix, span: 2.0 }));
            g.frame(&mut r, &v, &[], 0.0);
            let shown = nodes(&r);
            let mut compared = 0;
            for (i, (a, b)) in wanted.iter().zip(&shown).enumerate() {
                assert!((a.w.abs() - b.w.abs()).abs() < 0.01 || a.w.abs() < 1.02, "age of {i}: {a} {b}");
                // Nodes that begin anew before the second moment are too old to be seen.
                if a.w > 1.02 && b.w > 0.0 && a.w < 410.0 {
                    let speed = shown[particles + i].x;
                    assert!(a.truncate().distance(b.truncate()) < 0.03 * d.dx && (speed - 1.0).abs() < 0.02, "{i} at {mix}: {a} {b}, speed {speed}");
                    compared += 1;
                }
            }
            assert!(compared > particles / 2, "{compared} of {particles}");
        }
        // Back to the flow: the smoke fills the tunnel anew.
        r.play(None);
        g.frame(&mut r, &v, &[], 1.0);
        assert!(nodes(&r)[..particles].iter().all(|n| n.is_finite() && n.w.abs() >= 1.0));
    }

    #[test]
    #[ignore = "needs a GPU"]
    fn a_moment_that_fails_is_told_in_its_turn() {
        let g = gpu();
        let mut r = Renderer::new(&g.dev, &g.q);
        g.blow(&mut r, domain());
        r.resize(64, 48);
        let mut v = ViewSettings::default();
        (v.smoke.on, v.smoke.particles, v.vortices.on, v.dye.on) = (true, 10_000, false, false);
        g.frame(&mut r, &v, &[], 1.0);
        r.start_tape(&v.smoke, &v.rake, 100, [None; 2]);
        let take = |r: &mut Renderer| {
            let mut enc = g.dev.create_command_encoder(&Default::default());
            r.take_shot(&mut enc, false);
            g.q.submit([enc.finish()]);
        };
        (0..3).for_each(|_| take(&mut r));
        // The second one is taken back before it has arrived.
        r.recorder.as_ref().unwrap().slots[1].buf.unmap();
        g.dev.poll(PollType::wait_indefinitely()).unwrap();
        assert!(r.next_shot().unwrap().is_ok());
        assert_eq!(r.next_shot().unwrap().unwrap_err(), ShotError::Lost);
        assert!(r.next_shot().unwrap().is_ok() && r.next_shot().is_none());
        // All places are free again.
        for _ in 0..2 * SLOTS {
            assert!(r.takes_shots());
            take(&mut r);
            g.dev.poll(PollType::wait_indefinitely()).unwrap();
            assert!(r.next_shot().unwrap().is_ok());
        }
    }

    fn copied(g: &crate::tests::Gpu, from: &Buffer) -> Buffer {
        let usage = BufferUsages::COPY_SRC | BufferUsages::COPY_DST;
        let to = g.dev.create_buffer(&BufferDescriptor { label: None, size: from.size(), usage, mapped_at_creation: false });
        let mut enc = g.dev.create_command_encoder(&Default::default());
        enc.copy_buffer_to_buffer(from, 0, &to, 0, from.size());
        g.q.submit([enc.finish()]);
        to
    }
}
