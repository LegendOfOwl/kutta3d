//! The volume smoke of a recording: `tape_cloud_take.wgsl` packs what `cs_show` made of a moment, `tape_cloud_fill.wgsl`
//! unpacks it, `tape_cloud_play.wgsl` puts what lies between two moments in the place of the smoke of the flow. The light on it and
//! the march through it are those of `vortices.rs`.

use crate::{
    gpu::{Card, Maker, group, over_cells},
    tape::{Shot, upload},
};
use k3d_geom::types::Domain;
use std::sync::{Arc, OnceLock};
use wgpu::*;

/// Words before the blocks: how many there are, and cells along each side of a place.
const HEAD: usize = 2;
/// Words of a block of 4 x 4 x 4 places.
const BLOCK: usize = 11;
pub(crate) struct Pipes {
    take: [ComputePipeline; 2],
    fill: ComputePipeline,
    wipe: ComputePipeline,
    play: ComputePipeline,
}

impl Pipes {
    pub fn new(m: &Maker) -> Pipes {
        Pipes {
            take: ["cs_take_cloud", "cs_take_shock"].map(|entry| m.compute(entry, "tape_cloud_take", &m.l.cloud_take)),
            fill: m.compute("cs_fill_cloud", "tape_cloud_fill", &m.l.cloud_fill),
            wipe: m.compute("cs_wipe_cloud", "tape_cloud_fill", &m.l.cloud_fill),
            play: m.compute("cs_play_cloud", "tape_cloud_play", &m.l.cloud_play),
        }
    }
}

/// Bytes of the smoke of a moment, if a `share` of the tunnel is full of it. `most` as for `Renderer::start_tape`.
pub fn cloud_bytes(cells: u64, share: f32, most: u64) -> u64 {
    let fine = (cells / 64 * 4 * BLOCK as u64) as f32 * share;
    if fine as u64 <= most { fine as u64 } else { fine as u64 / 7 }
}

/// Whether these words are the smoke of a moment in this tunnel, with every block at most once. No words at all are none.
pub fn is_cloud(words: &[u32], d: &Domain) -> bool {
    let [count, scale, blocks @ ..] = words else { return words.is_empty() };
    if !(1..=2).contains(scale) || blocks.len() as u64 != u64::from(*count) * BLOCK as u64 {
        return false;
    }
    let all: u64 = places(d.n, *scale).iter().map(|n| u64::from(n.div_ceil(4))).product();
    if u64::from(*count) > all {
        return false;
    }
    let mut seen = vec![0u64; all.div_ceil(64) as usize];
    blocks.iter().step_by(BLOCK).all(|b| {
        let Some(word) = seen.get_mut(*b as usize / 64).filter(|_| u64::from(*b) < all) else { return false };
        let is_new = *word >> (b % 64) & 1 == 0;
        *word |= 1 << (b % 64);
        is_new
    })
}

fn places(n: [u32; 3], scale: u32) -> [u32; 3] {
    n.map(|n| n.div_ceil(scale))
}

/// Takes the smoke of moments.
pub(crate) struct Taker {
    /// Where one moment is gathered. All of the tunnel fits.
    pub gathered: Buffer,
    /// Bytes of a moment beyond which a place is 2 x 2 x 2 cells from then on.
    most: u64,
    scale: u32,
    /// The shocks instead of the smoke.
    shocks: bool,
}

impl Taker {
    pub fn new(card: &Card, d: &Domain, most: u64, shocks: bool) -> Taker {
        Taker { shocks, ..Taker::with_room(card, d.n.iter().map(|n| u64::from(n.div_ceil(4))).product(), most) }
    }

    fn with_room(card: &Card, blocks: u64, most: u64) -> Taker {
        let size = 4 * (HEAD as u64 + BLOCK as u64 * blocks);
        let usage = BufferUsages::STORAGE | BufferUsages::COPY_SRC | BufferUsages::COPY_DST;
        let gathered = card.dev.create_buffer(&BufferDescriptor { label: Some("tape cloud"), size, usage, mapped_at_creation: false });
        Taker { gathered, most, scale: 1, shocks: false }
    }

    /// `show`: as `cs_show` left it.
    pub fn take(&self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, d: &Domain, show: &TextureView) {
        card.queue.write_buffer(&self.gathered, 0, bytemuck::cast_slice(&[0, self.scale]));
        let own = group(&card.dev, &card.l.cloud_take, &[(0, BindingResource::TextureView(show)), (1, self.gathered.as_entire_binding())]);
        let mut p = enc.begin_compute_pass(&ComputePassDescriptor { label: Some("tape cloud"), timestamp_writes: None });
        p.set_bind_group(0, globals, &[]);
        p.set_bind_group(1, &own, &[]);
        p.set_pipeline(&card.p.tape_cloud.take[usize::from(self.shocks)]);
        let [x, y, z] = places(d.n, self.scale).map(|n| n.div_ceil(16));
        p.dispatch_workgroups(x, y, z);
    }

    /// Bytes of a moment that has arrived.
    pub fn length(&mut self, bytes: &[u8]) -> usize {
        let count = bytemuck::pod_read_unaligned::<u32>(&bytes[..4]) as usize;
        let length = (4 * (HEAD + BLOCK * count)).min(bytes.len());
        if length as u64 > self.most {
            self.scale = 2;
        }
        length
    }
}

/// Counts the blocks that have smoke, which are not looked at themselves.
pub(crate) struct Counter {
    buf: Buffer,
    /// Whether the count has arrived, once that is decided.
    arrived: Arc<OnceLock<bool>>,
}

impl Counter {
    /// `show`: as for `Taker::take`.
    pub fn new(enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, d: &Domain, show: &TextureView) -> Counter {
        let taker = Taker::with_room(card, 1, u64::MAX);
        taker.take(enc, card, globals, d, show);
        let usage = BufferUsages::MAP_READ | BufferUsages::COPY_DST;
        let buf = card.dev.create_buffer(&BufferDescriptor { label: Some("tape cloud count"), size: 4, usage, mapped_at_creation: false });
        enc.copy_buffer_to_buffer(&taker.gathered, 0, &buf, 0, 4);
        let arrived = Arc::new(OnceLock::new());
        let told = arrived.clone();
        enc.map_buffer_on_submit(&buf, MapMode::Read, .., move |r| {
            let _ = told.set(r.is_ok());
        });
        Counter { buf, arrived }
    }

    /// None: not known yet. Then how many there are, or nothing if that got lost.
    pub fn result(&self) -> Option<Option<u32>> {
        let arrived = *self.arrived.get()?;
        let bytes = self.buf.slice(..).get_mapped_range().ok().filter(|_| arrived);
        Some(bytes.map(|b| bytemuck::pod_read_unaligned(&b)))
    }
}

/// Which of the two a moment holds in blocks.
#[derive(Clone, Copy)]
pub(crate) enum Kind {
    Smoke,
    Shocks,
}

impl Kind {
    fn of(self, shot: &Shot) -> &[u32] {
        match self {
            Kind::Smoke => &shot.cloud,
            Kind::Shocks => &shot.shocks,
        }
    }
}

/// A moment on the graphics card.
struct Held {
    shot: Arc<Shot>,
    blocks: Buffer,
    smoke: TextureView,
    places: [u32; 3],
}

impl Held {
    fn new(card: &Card, enc: &mut CommandEncoder, globals: &BindGroup, n: [u32; 3], (kind, shot): (Kind, &Arc<Shot>), old: Option<Held>) -> Held {
        let words = kind.of(shot);
        let places = places(n, words[1]);
        let old = old.filter(|h| h.places == places);
        let blocks = upload(card, words, None);
        let bind = |blocks: &Buffer, smoke: &TextureView| {
            group(&card.dev, &card.l.cloud_fill, &[(0, blocks.as_entire_binding()), (1, BindingResource::TextureView(smoke))])
        };
        let count = |shot: &Shot| kind.of(shot)[0];
        let wipe = old.as_ref().map(|h| (bind(&h.blocks, &h.smoke), count(&h.shot)));
        // A new one is zero: clean air.
        let smoke = old.map(|h| h.smoke).unwrap_or_else(|| texture(card, places));
        let fill = (bind(&blocks, &smoke), count(shot));
        let mut write = |pipe: &ComputePipeline, (own, count): (BindGroup, u32)| {
            if count > 0 {
                let mut p = enc.begin_compute_pass(&ComputePassDescriptor { label: Some("tape cloud"), timestamp_writes: None });
                p.set_bind_group(0, globals, &[]);
                p.set_pipeline(pipe);
                p.set_bind_group(1, &own, &[]);
                p.dispatch_workgroups(count.min(65535), count.div_ceil(65535), 1);
            }
            // wgpu 30 lets two writes to a texture run into each other on DirectX 12, and blocks were wiped after they had been filled.
            // Asked for reading in between, it waits.
            let reading = TextureTransition { texture: smoke.texture(), selector: None, state: TextureUses::RESOURCE };
            enc.transition_resources([].into_iter(), [reading].into_iter());
        };
        let pipes = &card.p.tape_cloud;
        if let Some(wipe) = wipe {
            write(&pipes.wipe, wipe);
        }
        write(&pipes.fill, fill);
        Held { shot: shot.clone(), blocks, smoke, places }
    }
}

fn texture(card: &Card, n: [u32; 3]) -> TextureView {
    card.dev
        .create_texture(&TextureDescriptor {
            label: Some("tape cloud"),
            size: Extent3d { width: n[0], height: n[1], depth_or_array_layers: n[2] },
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D3,
            format: TextureFormat::Rgba8Unorm,
            usage: TextureUsages::TEXTURE_BINDING | TextureUsages::STORAGE_BINDING,
            view_formats: &[],
        })
        .create_view(&Default::default())
}

/// The blocks of one kind of two moments, which change places as the time goes on.
#[derive(Default)]
pub(crate) struct Pair([Option<Held>; 2]);

impl Pair {
    /// Bring both moments to the card, unless they are there. Nothing if one of them has no such blocks.
    pub fn hold(&mut self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, n: [u32; 3], kind: Kind, shots: [&Arc<Shot>; 2]) -> Option<[&TextureView; 2]> {
        if shots.iter().any(|s| kind.of(s).is_empty()) {
            return None;
        }
        let is = |held: &Option<Held>, shot: &Arc<Shot>| held.as_ref().is_some_and(|h| Arc::ptr_eq(&h.shot, shot));
        if !is(&self.0[0], shots[0]) && (is(&self.0[1], shots[0]) || is(&self.0[0], shots[1])) {
            self.0.swap(0, 1);
        }
        for (held, shot) in self.0.iter_mut().zip(shots) {
            if !is(held, shot) {
                *held = Some(Held::new(card, enc, globals, n, (kind, shot), held.take()));
            }
        }
        let [Some(a), Some(b)] = &self.0 else { return None };
        Some([&a.smoke, &b.smoke])
    }
}

/// Shows the smoke of moments again.
pub(crate) struct Player {
    smoke: Pair,
    uniform: Buffer,
}

impl Player {
    pub fn new(card: &Card) -> Player {
        let usage = BufferUsages::UNIFORM | BufferUsages::COPY_DST;
        let uniform = card.dev.create_buffer(&BufferDescriptor { label: Some("tape cloud"), size: 16, usage, mapped_at_creation: false });
        Player { smoke: Pair::default(), uniform }
    }

    /// `globals` with the walls of the tunnel. Both moments have smoke, see `is_cloud`.
    pub fn encode(&mut self, enc: &mut CommandEncoder, card: &Card, globals: &BindGroup, n: [u32; 3], shots: [&Arc<Shot>; 2], (mix, span): (f32, f32), show: &TextureView) {
        let Some([a, b]) = self.smoke.hold(enc, card, globals, n, Kind::Smoke, shots) else { return };
        card.queue.write_buffer(&self.uniform, 0, bytemuck::cast_slice(&[mix, span, 0.0, 0.0]));
        let view = |v| BindingResource::TextureView(v);
        let own = group(&card.dev, &card.l.cloud_play, &[(0, view(a)), (1, view(b)), (2, self.uniform.as_entire_binding()), (3, view(show))]);
        let mut p = enc.begin_compute_pass(&ComputePassDescriptor { label: Some("tape cloud play"), timestamp_writes: None });
        p.set_bind_group(0, globals, &[]);
        p.set_bind_group(1, &own, &[]);
        p.set_pipeline(&card.p.tape_cloud.play);
        over_cells(&mut p, n);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Play, Renderer, ViewSettings,
        tests::{domain, gpu},
    };

    #[test]
    fn smoke_that_does_not_belong_to_the_tunnel_is_told() {
        let d = domain();
        let block = |number: u32| -> Vec<u32> { std::iter::once(number).chain([0; BLOCK - 1]).collect() };
        // 80 x 30 x 25 blocks, or 40 x 15 x 13 of two cells a place.
        let cloud = |scale: u32, numbers: &[u32]| -> Vec<u32> { [numbers.len() as u32, scale].into_iter().chain(numbers.iter().flat_map(|n| block(*n))).collect() };
        assert!(is_cloud(&[], &d) && is_cloud(&cloud(1, &[]), &d) && is_cloud(&cloud(1, &[0, 59_999]), &d) && is_cloud(&cloud(2, &[7_799]), &d));
        assert!(!is_cloud(&cloud(1, &[60_000]), &d) && !is_cloud(&cloud(2, &[7_800]), &d) && !is_cloud(&cloud(3, &[0]), &d) && !is_cloud(&cloud(0, &[0]), &d));
        // One twice, and more than there is room for.
        assert!(!is_cloud(&cloud(1, &[7, 8, 7]), &d) && !is_cloud(&cloud(2, &(0..7_801).collect::<Vec<_>>()), &d));
        assert!(is_cloud(&cloud(2, &(0..7_800).rev().collect::<Vec<_>>()), &d) && !is_cloud(&[u32::MAX, 1], &d));
        // 2 x 2 x 1 blocks, or 1 of two cells a place.
        let odd = Domain { n: [7, 5, 3], ..d };
        assert!(is_cloud(&cloud(1, &[3, 0]), &odd) && !is_cloud(&cloud(1, &[4]), &odd));
        assert!(is_cloud(&cloud(2, &[0]), &odd) && !is_cloud(&cloud(2, &[1]), &odd));
        assert!(!is_cloud(&[1], &d) && !is_cloud(&cloud(1, &[0])[..5], &d));
    }

    #[test]
    fn a_large_recording_is_stored_coarser() {
        assert_eq!(cloud_bytes(64_000, 0.5, 30_000), 22_000);
        assert!(cloud_bytes(64_000, 0.5, 20_000) < 4_000);
    }

    /// Smoke from a wall in an even wind, at every cell and at every other one, also where they do not come out even.
    #[test]
    #[ignore = "needs a graphics card"]
    fn recorded_smoke_looks_like_that_of_the_flow() {
        let gpu = gpu();
        let mut v = ViewSettings::default();
        (v.dye.on, v.smoke.on, v.smoke.particles, v.post.bloom) = (false, true, 10_000, 0.0);
        let picture = |r: &Renderer| -> Vec<u8> {
            let usage = BufferUsages::COPY_SRC | BufferUsages::COPY_DST;
            let buf = gpu.dev.create_buffer(&BufferDescriptor { label: None, size: 1024 * 144, usage, mapped_at_creation: false });
            let mut enc = gpu.dev.create_command_encoder(&Default::default());
            let layout = TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(1024), rows_per_image: None };
            enc.copy_texture_to_buffer(r.output_texture().as_image_copy(), TexelCopyBufferInfo { buffer: &buf, layout }, r.output_texture().size());
            gpu.q.submit([enc.finish()]);
            gpu.read(&buf)
        };
        let apart = |a: &[u8], b: &[u8]| a.iter().zip(b).map(|(a, b)| f32::from(a.abs_diff(*b))).sum::<f32>() / a.len() as f32;
        let odd = Domain { n: [317, 119, 99], ..domain() };
        for (d, most, scale, limit) in [(domain(), u64::MAX, 1, 0.12), (domain(), 1, 2, 0.6), (odd, u64::MAX, 1, 0.12), (odd, 1, 2, 0.6)] {
            let [nx, ny, _] = d.n.map(u64::from);
            let smoky: Vec<u64> = (0..16 * 12 * 6).map(|i| 60 + i % 6 + nx * (52 + i / 6 % 16 + ny * (i / 96))).collect();
            let mut r = Renderer::new(&gpu.dev, &gpu.q);
            gpu.blow_past(&mut r, d, &smoky);
            r.resize(256, 144);
            r.start_tape(&v.smoke, &v.rake, 100, [Some(most), None]);
            let take = |r: &mut Renderer| {
                let mut enc = gpu.dev.create_command_encoder(&Default::default());
                r.take_shot(&mut enc, false);
                gpu.q.submit([enc.finish()]);
                let _ = gpu.dev.poll(PollType::wait_indefinitely());
                (Arc::new(r.next_shot().unwrap().unwrap()), picture(r))
            };
            for _ in 0..60 {
                gpu.frame(&mut r, &v, &[], 1.5);
            }
            // What is too large is noticed when it arrives.
            let (fine, _) = take(&mut r);
            let mut enc = gpu.dev.create_command_encoder(&Default::default());
            assert!(fine.cloud[1] == 1 && r.count_smoke(&mut enc) && r.is_counting());
            gpu.q.submit([enc.finish()]);
            let _ = gpu.dev.poll(PollType::wait_indefinitely());
            let share = r.smoke_share().unwrap();
            assert!((share * d.cells() as f32 / 64.0 - fine.cloud[0] as f32).abs() < 0.1 && !r.is_counting());
            // One that is taken back tells nothing, which is not the same as clean air.
            let mut enc = gpu.dev.create_command_encoder(&Default::default());
            r.count_smoke(&mut enc);
            gpu.q.submit([enc.finish()]);
            r.count.as_ref().unwrap().buf.unmap();
            let _ = gpu.dev.poll(PollType::wait_indefinitely());
            assert!(r.is_counting() && r.smoke_share().is_none() && !r.is_counting());
            let (first, start) = take(&mut r);
            gpu.frame(&mut r, &v, &[], 3.0);
            let middle = picture(&r);
            gpu.frame(&mut r, &v, &[], 3.0);
            let (second, end) = take(&mut r);
            assert!([&first, &second].iter().all(|s| s.cloud[1] == scale && s.cloud[0] > 20 && is_cloud(&s.cloud, &d)));
            v.vortices.on = false;
            gpu.frame(&mut r, &v, &[], 0.0);
            let without = picture(&r);
            v.vortices.on = true;
            for (mix, wanted) in [(0.0, &start), (1.0, &end), (0.5, &middle), (0.0, &start)] {
                r.play(Some(Play { first: first.clone(), second: second.clone(), mix, span: 6.0 }));
                gpu.frame(&mut r, &v, &[], 0.0);
                let shown = picture(&r);
                let (off, all) = (apart(&shown, wanted), apart(&without, wanted));
                println!("scale {scale}, {mix}: {off} of {all}");
                assert!(off < limit * all, "scale {scale} at {mix}: {off} of {all}");
            }
        }
    }
}
