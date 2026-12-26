//! Turns a scene into solver parts, a tunnel box and a ready solver on a worker thread. Creating a
//! solver compiles shaders and allocates close to a gigabyte, far too slow for the UI thread.

use crate::{flow::gpu, text::Message};
use glam::{BVec3, Mat4, Vec3};
use k3d_geom::{
    scene::{BakeCache, DomainParams, RefValues, Scene},
    types::{Domain, MAX_PARTS, Part},
};
use k3d_geom::mesh::TriMesh;
use k3d_render::Prepared;
use k3d_sim::{SimParams, Solver};
use std::sync::{Arc, Weak, mpsc};

/// A new box is worth a restart of the flow when its cells would be this much smaller. Happens
/// when a model shrinks, or when an edit that enlarged it is undone.
const WASTEFUL: f32 = 0.8;

/// Everything that decides the size and resolution of the simulated box.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Tunnel {
    pub million_cells: u32,
    /// Scales the free space around the model. None: what suits it, see `margin_for`.
    pub margin: Option<f32>,
    /// Simulate one half when model and flow allow it.
    pub symmetry: bool,
    /// Gap between the lowest point and a moving ground, world units.
    pub clearance: f32,
    /// Most GPU memory the solver may take, bytes.
    pub memory_budget: u64,
    /// Most cells that fit the largest buffer of the card.
    pub(crate) max_cells: u64,
    /// The solver stores 16-bit populations: half the memory, nearly twice the speed.
    pub compact: bool,
}

pub const CELL_CHOICES: [u32; 7] = [1, 3, 5, 8, 12, 20, 30];

impl Tunnel {
    pub(crate) fn for_card(adapter: &wgpu::Adapter, dev: &wgpu::Device) -> Self {
        const MIB: u64 = 1 << 20;
        let discrete = adapter.get_info().device_type == wgpu::DeviceType::DiscreteGpu;
        let (assumed_mib, cap_mib) = if discrete { (2048, 4096) } else { (448, 768) };
        let budget_mib = gpu::free_mib(adapter).map_or(assumed_mib, |free| free * 2 / 5).min(cap_mib);
        let compact = Solver::compact(dev.features());
        // 5 M cells give the default wing over 32 cells per mean chord at 60 fps on a fast
        // laptop GPU, 8 M do with 16-bit storage. Each million costs about 172 or 96 MB.
        let million_cells = match budget_mib {
            1400.. if discrete && compact => 8,
            1400.. if discrete => 5,
            800.. if discrete => 3,
            _ => 1,
        };
        let max_cells = Solver::max_cells(&dev.limits(), compact);
        let mut tunnel = Tunnel {
            million_cells,
            margin: None,
            symmetry: true,
            clearance: 0.02,
            memory_budget: budget_mib * MIB,
            max_cells,
            compact,
        };
        tunnel.million_cells = tunnel.at_most(million_cells);
        tunnel
    }

    pub fn margin_for(&self, scene: &Scene) -> f32 {
        self.margin.unwrap_or_else(|| default_margin(scene))
    }

    /// Whether a grid of this size fits the memory budget and the buffers of the card.
    pub fn affords(&self, million_cells: u32) -> bool {
        let cells = u64::from(million_cells) * 1_000_000;
        cells <= self.max_cells && cells * Solver::bytes_per_cell(self.compact) <= self.memory_budget
    }

    /// What each of two flows may take that are simulated at the same time.
    pub(crate) fn halved(&self) -> Self {
        Tunnel { memory_budget: self.memory_budget / 2, ..*self }
    }

    /// The largest choice that the card affords, up to `million_cells`.
    pub(crate) fn at_most(&self, million_cells: u32) -> u32 {
        let fits = |n: &u32| *n <= million_cells && self.affords(*n);
        CELL_CHOICES.into_iter().rev().find(fits).unwrap_or(CELL_CHOICES[0])
    }
}

/// A wing needs its cells along the chord. A blunt body fills more of the tunnel, and near walls
/// speed up the air around it.
pub(crate) fn default_margin(scene: &Scene) -> f32 {
    match () {
        () if scene.has_wing() => 1.0,
        // A disc lets the air through. What it needs is a long way behind it.
        () if scene.is_led_by_rotor() => 1.3,
        // Slender: it fills little of the tunnel, and needs its cells across the fins.
        () if scene.is_led_by_rocket() => 1.0,
        () => 2.0,
    }
}

/// What a request is allowed to change. Later variants include the earlier ones.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
pub enum Change {
    /// Shapes or poses; the box and its flow stay.
    Geometry,
    /// Choose the box again; the flow restarts.
    Tunnel,
    /// Another scene: also place camera, rake and slices.
    Scene,
}

pub(crate) struct Request {
    /// Counts requests and edits, so that the engine can tell old results from new ones.
    pub(crate) generation: u64,
    pub(crate) scene: Arc<Scene>,
    pub(crate) change: Change,
    /// The box in use, if any.
    pub(crate) current: Option<Domain>,
    /// The solver in use has no shaders for rotors. They take seconds, so a new one is made here instead.
    pub(crate) lacks_discs: bool,
    pub(crate) tunnel: Tunnel,
    pub(crate) alpha: f32,
    pub(crate) beta: f32,
    /// The design that this one is compared with: the box has to suit both.
    pub(crate) beside: Option<Arc<Scene>>,
    /// The box of the first of two flows, which the second one takes over.
    pub(crate) follow: Option<Domain>,
    /// The box of a recording.
    pub(crate) given: Option<Domain>,
}

pub(crate) struct Built {
    pub(crate) generation: u64,
    pub(crate) scene: Arc<Scene>,
    pub(crate) change: Change,
    /// The box that was in use at the request.
    pub(crate) current: Option<Domain>,
    pub(crate) domain: Domain,
    /// Holds the parts already. None when the box in use is kept.
    pub(crate) solver: Option<Solver>,
    pub(crate) parts: Vec<Part>,
    pub(crate) pivot: Vec3,
    pub(crate) reference: RefValues,
    /// Only for designs that are compared, see `Scene::nose`.
    pub(crate) nose: Option<Vec3>,
    /// Per part, the vertices that can move fastest when it turns.
    pub(crate) outermost: Vec<Vec<Vec3>>,
    /// For the picture, of the meshes that are new.
    pub(crate) vertices: Prepared,
    /// The model no longer matches the kept box: it sticks out, its symmetry changed, or it became
    /// so small that most cells are wasted.
    pub(crate) needs_new_box: bool,
}

pub(crate) struct Failed {
    pub(crate) change: Change,
    pub(crate) message: Message,
}

/// Owns the worker thread. At most one request is under way; the caller keeps the newest next one.
pub(crate) struct Builder {
    requests: mpsc::Sender<Request>,
    results: mpsc::Receiver<Result<Built, Failed>>,
}

impl Builder {
    pub(crate) fn spawn(dev: wgpu::Device, queue: wgpu::Queue) -> Self {
        let (requests, inbox) = mpsc::channel::<Request>();
        let (outbox, results) = mpsc::channel();
        std::thread::spawn(move || {
            let mut cache = BakeCache::default();
            let mut drawn: Vec<Weak<TriMesh>> = vec![];
            while let Ok(request) = inbox.recv() {
                let change = request.change;
                let lacks_discs = request.lacks_discs && request.scene.main_rotor().is_some();
                let work = std::panic::AssertUnwindSafe(|| {
                    let mut built = build(request, &mut cache)?;
                    if built.current != Some(built.domain) || lacks_discs {
                        built.solver = Some(create_solver(&dev, &queue, &built)?);
                    }
                    drawn.retain(|w| w.strong_count() > 0);
                    for part in &built.parts {
                        if !drawn.iter().any(|w| w.as_ptr() == Arc::as_ptr(&part.mesh)) {
                            built.vertices.push((part.mesh.clone(), part.mesh.render_vertices()));
                            drawn.push(Arc::downgrade(&part.mesh));
                        }
                    }
                    Ok(built)
                });
                let result = std::panic::catch_unwind(work).unwrap_or_else(|_| {
                    cache = BakeCache::default();
                    Err(Message::new("Geometri oluşturulamadı.", "The geometry could not be built."))
                });
                if outbox.send(result.map_err(|message| Failed { change, message })).is_err() {
                    break;
                }
            }
        });
        Builder { requests, results }
    }

    pub(crate) fn send(&self, request: Request) {
        let _ = self.requests.send(request);
    }

    pub(crate) fn try_recv(&self) -> Option<Result<Built, Failed>> {
        self.results.try_recv().ok()
    }
}

fn build(request: Request, cache: &mut BakeCache) -> Result<Built, Message> {
    let Request { generation, scene, change, current, tunnel, alpha, beta, beside, follow, given, .. } = request;
    let wanted_parts: usize = scene.objects.iter().map(|o| o.hinges().len()).sum();
    if wanted_parts > MAX_PARTS {
        return Err(Message::new(
            format!("Sahne {wanted_parts} parça içeriyor; en fazla {MAX_PARTS} parça desteklenir."),
            format!("The scene has {wanted_parts} parts; at most {MAX_PARTS} are supported."),
        ));
    }
    let other = beside.as_deref();
    let symmetric = tunnel.symmetry && scene.is_symmetric(beta) && other.is_none_or(|s| s.is_symmetric(beta));
    let kept = current.filter(|_| change == Change::Geometry);
    let reference = scene.reference();
    let taken_over = follow.map(|d| Domain { ref_len: reference.chord, ..d });
    let domain = kept.or(taken_over).or(given).unwrap_or_else(|| choose_domain(&scene, other, &tunnel, alpha, beta, symmetric));
    check_memory(&domain, &tunnel)?;
    // Two designs are compared fairly only with their walls sampled at the same distance.
    let compared = other.is_some() || follow.is_some();
    cache.exact = compared;
    let parts = scene.build(domain.dx, cache);
    let pivot = scene.pivot();
    let needs_new_box = if follow.is_some() {
        // The first flow chose it for both, and `Engine` looks after turned models.
        domain.symmetric && !symmetric
    } else {
        kept.is_some()
            && (domain.symmetric != symmetric
                || domain.ground != scene.ground
                || sticks_out_during_loop(&scene, &parts, &domain, alpha, beta, pivot)
                || choose_domain(&scene, other, &tunnel, alpha, beta, symmetric).dx < WASTEFUL * domain.dx)
    };
    let nose = compared.then(|| scene.nose()).flatten();
    let outermost = parts.iter().map(outermost_vertices).collect();
    let solver = None;
    Ok(Built { generation, scene, change, current, domain, solver, parts, pivot, reference, nose, outermost, vertices: vec![], needs_new_box })
}

/// A solver with the parts in place. The one in use keeps running meanwhile: the memory budget is
/// below half of what is free, so both fit for a moment. If they do not, the old one stays.
fn create_solver(dev: &wgpu::Device, queue: &wgpu::Queue, b: &Built) -> Result<Solver, Message> {
    check_limits(&dev.limits(), Solver::compact(dev.features()), &b.domain, &b.parts)?;
    // Error scopes belong to the calling thread, so nothing from the UI thread ends up here.
    let memory = dev.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
    let other = dev.push_error_scope(wgpu::ErrorFilter::Validation);
    let mut solver = Solver::new(dev, queue, b.domain, SimParams::default());
    solver.set_parts(&b.parts.iter().map(|p| p.sdf.clone()).collect::<Vec<_>>());
    if b.scene.main_rotor().is_some() {
        solver.prepare_discs();
    }
    let other = pollster::block_on(other.pop());
    if pollster::block_on(memory.pop()).is_some() {
        return Err(Message::new(
            "Ekran kartı belleği yetmedi. Daha küçük bir hücre sayısı seçin.",
            "The graphics card ran out of memory. Choose fewer cells.",
        ));
    }
    match other {
        Some(e) => {
            eprintln!("{e}");
            Err(Message::new("Tünel oluşturulamadı.", "The tunnel could not be created."))
        }
        None => Ok(solver),
    }
}

fn check_limits(limits: &wgpu::Limits, compact: bool, domain: &Domain, parts: &[Part]) -> Result<(), Message> {
    let largest_buffer = limits.max_storage_buffer_binding_size.min(limits.max_buffer_size);
    let populations = domain.cells() * 19 * if compact { 2 } else { 4 };
    let atlas: u64 = parts.iter().map(|p| p.sdf.data.len() as u64 * 2).sum();
    let longest = domain.n.into_iter().max().unwrap_or(0);
    if populations.max(atlas) <= largest_buffer && longest <= limits.max_texture_dimension_3d {
        return Ok(());
    }
    Err(Message::new(
        "Ekran kartı bu kadar büyük bir ızgarayı desteklemiyor. Daha küçük bir hücre sayısı seçin.",
        "This graphics card does not support a grid of that size. Choose fewer cells.",
    ))
}

fn choose_domain(scene: &Scene, other: Option<&Scene>, tunnel: &Tunnel, alpha: f32, beta: f32, symmetric: bool) -> Domain {
    // Free space for the usual angles. Steeper ones still fit in the box, only with less space
    // around them; a wider range would cost resolution at all angles. A model on the ground
    // touches it at one angle only.
    let alpha_range = if scene.ground { (alpha, alpha) } else { (alpha.min(0.0), alpha.max(10.0)) };
    let params = DomainParams {
        budget_cells: u64::from(tunnel.million_cells) * 1_000_000,
        alpha: alpha_range,
        beta,
        ground: scene.ground,
        margin: other.into_iter().map(|o| tunnel.margin_for(o)).fold(tunnel.margin_for(scene), f32::max),
        symmetric,
        clearance: Some(tunnel.clearance),
    };
    match other {
        Some(other) => scene.auto_domain_beside(other, &params),
        None => scene.auto_domain(&params),
    }
}

fn check_memory(domain: &Domain, tunnel: &Tunnel) -> Result<(), Message> {
    let need = Solver::memory_bytes(domain, tunnel.compact);
    if need <= tunnel.memory_budget {
        return Ok(());
    }
    let (need, have) = (need >> 20, tunnel.memory_budget >> 20);
    Err(Message::new(
        format!(
            "Bu ayar {need} MB ekran kartı belleği ister; ayrılabilen {have} MB. Daha küçük bir hücre sayısı seçin."
        ),
        format!("This setting needs {need} MB of GPU memory; {have} MB can be used. Choose fewer cells."),
    ))
}

fn sticks_out_during_loop(scene: &Scene, parts: &[Part], domain: &Domain, alpha: f32, beta: f32, pivot: Vec3) -> bool {
    let mut times = vec![0.0];
    if scene.loop_len > 0.0 {
        times.extend((1..=8).map(|i| scene.loop_len * i as f32 / 8.0));
    }
    times.extend(scene.objects.iter().flat_map(|o| o.keys.iter().map(|k| k.t)));
    let visible: Vec<bool> = parts.iter().map(|p| scene.objects[p.object].visible).collect();
    times.into_iter().any(|t| sticks_out(domain, parts, &scene.transforms(t, alpha, beta, pivot), &visible))
}

/// The farthest vertex in each of 26 directions.
fn outermost_vertices(part: &Part) -> Vec<Vec3> {
    let steps = [-1.0, 0.0, 1.0];
    let directions = steps.iter().flat_map(|x| steps.iter().flat_map(move |y| steps.map(|z| Vec3::new(*x, *y, z))));
    let farthest = |d: Vec3| part.mesh.pos.iter().copied().max_by(|a, b| a.dot(d).total_cmp(&b.dot(d)));
    directions.filter(|d| *d != Vec3::ZERO).filter_map(farthest).collect()
}

/// Corners of an axis-aligned box.
fn corners(lo: Vec3, hi: Vec3) -> [Vec3; 8] {
    std::array::from_fn(|i| Vec3::select(BVec3::new(i & 1 != 0, i & 2 != 0, i & 4 != 0), hi, lo))
}

/// Whether a visible part leaves the simulated box. One cell of tolerance, for wheels on the ground.
pub(crate) fn sticks_out(domain: &Domain, parts: &[Part], world: &[Mat4], visible: &[bool]) -> bool {
    let (lo, hi) = k3d_render::world_box(domain);
    let slack = Vec3::splat(domain.dx);
    let outside = |p: Vec3| p.cmplt(lo - slack).any() || p.cmpgt(hi + slack).any();
    parts.iter().zip(world).zip(visible).any(|((part, m), visible)| {
        let (a, b) = part.mesh.bounds();
        // The box of a turned part is larger than the part, so confirm with its vertices.
        *visible
            && corners(a, b).iter().any(|p| outside(m.transform_point3(*p)))
            && part.mesh.pos.iter().any(|p| outside(m.transform_point3(*p)))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::presets;

    const TUNNEL: Tunnel =
        Tunnel { million_cells: 5, margin: None, symmetry: true, clearance: 0.02, memory_budget: 4 << 30, max_cells: u64::MAX, compact: false };

    fn request(scene: k3d_geom::scene::Scene, change: Change, current: Option<Domain>) -> Request {
        Request { generation: 0, scene: Arc::new(scene), change, current, lacks_discs: false, tunnel: TUNNEL, alpha: 6.0, beta: 0.0, beside: None, follow: None, given: None }
    }

    #[test]
    fn default_quality_resolves_the_default_wing() {
        let b = build(request(presets::get("wing").unwrap(), Change::Scene, None), &mut BakeCache::default());
        let b = b.ok().unwrap();
        let cells_per_chord = b.reference.chord / b.domain.dx;
        println!("{cells_per_chord} {:?}", b.domain);
        assert!(cells_per_chord >= 33.0, "{cells_per_chord}");
        assert!(b.domain.symmetric);
        // Every angle the interface offers stays inside.
        for alpha in [-40.0, -20.0, 20.0, 40.0] {
            let world = b.scene.transforms(0.0, alpha, 0.0, b.pivot);
            assert!(!sticks_out(&b.domain, &b.parts, &world, &vec![true; b.parts.len()]), "{alpha}");
        }
    }

    #[test]
    fn box_is_kept_until_the_model_leaves_it() {
        let mut cache = BakeCache::default();
        let mut scene = presets::get("wing").unwrap();
        let first = build(request(scene.clone(), Change::Scene, None), &mut cache).ok().unwrap();
        scene.objects[0].base.pos.x = 0.1;
        let moved = build(request(scene.clone(), Change::Geometry, Some(first.domain)), &mut cache).ok().unwrap();
        assert!(moved.domain == first.domain && !moved.needs_new_box);
        scene.objects[0].base.pos.x = 9.0;
        let gone = build(request(scene.clone(), Change::Geometry, Some(first.domain)), &mut cache).ok().unwrap();
        assert!(gone.domain == first.domain && gone.needs_new_box);
        scene.objects[0].base.pos.x = 0.0;
        scene.objects[0].base.scale = 0.5;
        let small = build(request(scene.clone(), Change::Geometry, Some(first.domain)), &mut cache).ok().unwrap();
        assert!(small.needs_new_box);
        scene.objects[0].base.scale = 1.0;
        scene.objects[0].ctl[1] = 10.0; // aileron: no longer symmetric
        let rolled = build(request(scene, Change::Geometry, Some(first.domain)), &mut cache).ok().unwrap();
        assert!(rolled.needs_new_box);
    }

    #[test]
    fn refuses_what_does_not_fit_in_memory() {
        let mut r = request(presets::get("sphere").unwrap(), Change::Scene, None);
        r.tunnel.memory_budget = 1 << 20;
        assert!(build(r, &mut BakeCache::default()).is_err());
    }
}
