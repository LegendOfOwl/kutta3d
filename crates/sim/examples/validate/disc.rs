//! Actuator discs against momentum theory. The unit of length is the diameter of the disc.
//! No constant is fitted; the disc is the solver's default, 3 cells thick.

use super::*;
use k3d_sim::{Loads, Disc, DiscLoad, DiscTable, induced};

const AREA: f32 = 0.25 * PI;

/// Many steps in batches of a tenth of a second or so: one that runs into the time limit of the
/// graphics driver (2 s) resets the card, for all programs. Returns the last loads.
fn go(s: &mut Solver, steps: u32) -> Loads {
    let most = ((3e8 / s.domain().cells() as f64) as u32).clamp(4, 100);
    let mut left = steps.max(2);
    loop {
        // Never one step alone: loads are the mean of two.
        let n = if left <= most + 1 { left } else { most };
        let l = s.run(n);
        assert!(!l.unstable, "the flow blew up");
        left -= n;
        if left == 0 {
            return l;
        }
    }
}

/// Time means of the flow, taken over snapshots.
struct Mean {
    d: Domain,
    /// u, v, w, Cp, then rho u times u, v, w; speeds over that of the wind.
    v: Vec<[f32; 7]>,
    /// What rho u gained per unit of time (D / U) meanwhile: sound in the tunnel dies slowly.
    gain: Vec<f32>,
}

impl Mean {
    fn take(s: &mut Solver, time: f32, shots: u32) -> (Mean, DiscLoad) {
        let d = *s.domain();
        let gap = (time / shots as f32 / (s.params().u * d.dx)) as u32;
        let u = s.params().u;
        let mut v = vec![[0f32; 7]; d.cells() as usize];
        let mut load = DiscLoad::default();
        let mut gain = vec![0f32; v.len()];
        for shot in 0..shots {
            let l = go(s, gap);
            if let Some(l) = l.discs.first() {
                let k = 1.0 / shots as f32;
                load.thrust += k * l.thrust;
                load.torque += k * l.torque;
                load.through += k * l.through;
                load.around += k * l.around;
                load.covered += k * l.covered;
                load.bands.iter_mut().zip(&l.bands).for_each(|(a, b)| a.through += k * b.through);
                (load.asked, load.share) = (l.asked, l.share);
            }
            // Not the texture, whose 16 bits are too coarse for a small difference of large fluxes.
            let ends = [-1.0, 1.0][(shot > 0) as usize] / ((shots - 1).max(1) * gap.max(2)) as f32 / (u * d.dx);
            let ends = if shot == 0 || shot + 1 == shots { ends } else { 0.0 };
            for ((a, g), m) in v.iter_mut().zip(&mut gain).zip(read_state(s)) {
                let [r, x, y, z] = [m[0], m[1] / u, m[2] / u, m[3] / u];
                let mu = (1.0 + r) * x;
                *g += ends * mu;
                for (x, y) in a.iter_mut().zip([x, y, z, r / (1.5 * u * u), mu * x, mu * y, mu * z]) {
                    *x += y / shots as f32;
                }
            }
        }
        (Mean { d, v, gain }, load)
    }

    fn at(&self, x: u32, y: u32, z: u32) -> &[f32; 7] {
        &self.v[(x + self.d.n[0] * (y + self.d.n[1] * z)) as usize]
    }

    /// Cells of the plane at `x`: world y and z, and the mean of the two cells beside it.
    fn plane(&self, x: f32) -> impl Iterator<Item = (f32, f32, [f32; 7])> + '_ {
        let c = self.d.to_cell(vec3(x, 0.0, 0.0)).x;
        let (i, f) = (c.floor() as u32, c - c.floor());
        let [_, ny, nz] = self.d.n;
        (0..ny * nz).map(move |k| {
            let (y, z) = (k % ny, k / ny);
            let p = self.d.to_world(vec3(0.0, y as f32, z as f32));
            let (a, b) = (self.at(i, y, z), self.at(i + 1, y, z));
            (p.y, p.z, std::array::from_fn(|q| a[q] * (1.0 - f) + b[q] * f))
        })
    }

    /// Force on the air in the box from x0 to x1 and `b` to either side, over q: what flows out
    /// of all faces less what flows in, the pressure on the ends and what the box stores.
    fn momentum(&self, x0: f32, x1: f32, b: f32) -> f32 {
        // The faces of the box lie between cells lo - 1 and lo, and between hi - 1 and hi.
        let lo = (self.d.to_cell(vec3(x0, -b, -b)).round().as_ivec3()).max(glam::IVec3::ZERO).as_uvec3();
        let hi = self.d.to_cell(vec3(x1, b, b)).round().as_uvec3();
        let mut sum = 0f64;
        for z in lo.z..hi.z {
            for y in lo.y..hi.y {
                let end = |x: u32| [x - 1, x].iter().map(|x| self.at(*x, y, z)).map(|m| (m[4] + 0.5 * m[3]) as f64).sum::<f64>();
                sum += end(hi.x) - end(lo.x);
            }
            for x in lo.x..hi.x {
                let side = |y: u32| (self.at(x, y - 1, z)[5] + self.at(x, y, z)[5]) as f64;
                sum += side(hi.y) - side(lo.y);
                sum += (lo.y..hi.y).map(|y| 2.0 * self.d.dx * self.gain[(x + self.d.n[0] * (y + self.d.n[1] * z)) as usize]).sum::<f32>() as f64;
            }
        }
        for y in lo.y..hi.y {
            for x in lo.x..hi.x {
                let side = |z: u32| (self.at(x, y, z - 1)[6] + self.at(x, y, z)[6]) as f64;
                sum += side(hi.z) - if lo.z == 0 { 0.0 } else { side(lo.z) };
            }
        }
        sum as f32 * self.d.dx * self.d.dx * if self.d.symmetric { 2.0 } else { 1.0 }
    }

    /// Speed in the core of the wake at x (inner half of its radius) and the radius at which the speed is
    /// half way between the core and the air outside.
    fn wake(&self, x: f32) -> (f32, f32) {
        let ring = |lo: f32, hi: f32| {
            let v = self.plane(x).filter(|(y, z, _)| (lo..hi).contains(&y.hypot(*z))).fold((0.0, 0.0), |s, (_, _, m)| (s.0 + m[0], s.1 + 1.0));
            v.0 / f32::max(v.1, 1.0)
        };
        let core = ring(0.0, 0.2);
        let half = 0.5 * (core + ring(0.9, 1.1));
        let step = self.d.dx;
        let v: Vec<f32> = (0..(1.0 / step) as usize).map(|i| ring((i as f32 - 0.5) * step, (i as f32 + 0.5) * step)).collect();
        let i = (1..v.len()).rfind(|i| (v[i - 1] - half) * (v[*i] - half) <= 0.0).unwrap_or(1);
        (core, (i as f32 - 1.0 + (half - v[i - 1]) / (v[i] - v[i - 1])) * step)
    }

    /// Angular momentum about the x axis that flows through the plane at x, over q.
    fn swirl(&self, x: f32) -> f32 {
        let da = self.d.dx * self.d.dx;
        self.plane(x).filter(|(y, z, _)| y.hypot(*z) < 1.5).map(|(y, z, m)| 2.0 * (y * m[6] - z * m[5])).sum::<f32>() * da
    }
}

struct Tunnel {
    cells: f32,
    up: f32,
    down: f32,
    side: f32,
    u: f32,
    symmetric: bool,
    /// No limit on the slipstream, to see what it is good for.
    free: bool,
    compact: bool,
}

impl Default for Tunnel {
    fn default() -> Self {
        Tunnel { cells: 32.0, up: 3.0, down: 5.0, side: 8.0, u: 0.08, symmetric: true, free: false, compact: true }
    }
}

fn solver(g: &Gpu, t: &Tunnel) -> Solver {
    let span = if t.symmetric { 0.5 * t.side } else { t.side };
    let d = tunnel(t.cells, t.up, t.down, t.side, span, t.symmetric);
    let p = SimParams { u: t.u, re: 1e6, ..Default::default() };
    let wake_max = if t.free { 1.0 } else { k3d_sim::WAKE_MAX };
    Solver::with_options(&g.device, &g.queue, d, p, Options { wake_max, compact: t.compact, ..Default::default() })
}

fn blow(g: &Gpu, t: &Tunnel, disc: Disc) -> (Mean, DiscLoad) {
    let mut s = solver(g, t);
    s.set_discs(&[disc]);
    // Until the starting vortex has left; it moves with the mean of wind and wake.
    let steps = 1.6 * t.down / (t.u * s.domain().dx);
    go(&mut s, steps as u32);
    Mean::take(&mut s, 3.0, 6)
}

fn case(g: &Gpu, t: &Tunnel, c: f32) {
    let a = induced(c, 1.0, 0.0);
    let (m, l) = blow(g, t, Disc::uniform(Vec3::ZERO, 0.5, c));
    let far = 1.0 + 2.0 * a;
    let radius = 0.5 * ((1.0 + a) / far).sqrt();
    let x = 2.0;
    let (core, r) = m.wake(x);
    let note = format!("R = {} cells, inlet {}, side {} D, blockage {:.1} %", 0.5 * t.cells, t.u, t.side, 100.0 * AREA / (t.side * t.side));
    let name = |s: &str| format!("disc C {c}: {s}");
    row(&name("thrust put in / asked"), 1.0, l.thrust / l.asked, &note);
    row(&name("momentum gained / thrust"), 1.0, m.momentum(-1.0, 1.0, 1.0) / l.thrust, "box of 2 D around the disc, all faces");
    let inner = mean(l.bands[..7].iter().map(|b| b.through));
    row(&name("speed through the disc, 1 + a"), 1.0 + a, l.through, &format!("without the outermost eighth, where the rim is smeared: {inner:.3}"));
    row(&name("speed far behind, 1 + 2 a"), far, core, &format!("core at 2 D; at 1 D {:.3}, 3 D {:.3}", m.wake(1.0).0, m.wake(3.0).0));
    row(&name("wake radius / R"), 2.0 * radius, 2.0 * r, "half way between core and outside, 2 D behind");
}

pub fn momentum(g: &Gpu) {
    for c in [0.2, 1.0, 3.0, -0.4, -0.8] {
        case(g, &Tunnel::default(), c);
    }
    case(g, &Tunnel { u: 0.05, ..Default::default() }, 8.0);
}

/// Three numbers of one run: speed through the disc, speed and radius of the wake 2 D behind.
fn three(g: &Gpu, t: &Tunnel, c: f32) -> [f32; 3] {
    let (m, l) = blow(g, t, Disc::uniform(Vec3::ZERO, 0.5, c));
    let (core, r) = m.wake(2.0);
    [l.through, core, 2.0 * r]
}

/// The same disc on finer grids: the thickness stays at 3 cells, so it shrinks.
pub fn grid(g: &Gpu) {
    for c in [1.0, -0.8] {
        let a = induced(c, 1.0, 0.0);
        for cells in [16.0, 32.0, 48.0] {
            let [disc, far, r] = three(g, &Tunnel { cells, ..Default::default() }, c);
            row(&format!("disc C {c}, R = {} cells: 1 + a", 0.5 * cells), 1.0 + a, disc, &format!("far behind {:.3}: {far:.3}, wake radius {:.3}: {r:.3}", 1.0 + 2.0 * a, ((1.0 + a) / (1.0 + 2.0 * a)).sqrt()));
        }
    }
}

/// How much the walls of the tunnel matter.
pub fn walls(g: &Gpu) {
    for c in [3.0, -0.8] {
        let a = induced(c, 1.0, 0.0);
        for side in [3.0, 5.0, 8.0, 12.0] {
            let [disc, far, r] = three(g, &Tunnel { cells: 24.0, side, ..Default::default() }, c);
            row(&format!("disc C {c}, side {side} D: 1 + a"), 1.0 + a, disc, &format!("blockage {:.1} %, R = 12 cells, far behind {:.3}: {far:.3}, radius {r:.3}", 100.0 * AREA / side / side, 1.0 + 2.0 * a));
        }
    }
}

/// Up to which speed of the slipstream the lattice can be trusted: the same flow at rising
/// inlet speeds.
pub fn mach(g: &Gpu) {
    for (c, speeds) in [(3.0, [0.03, 0.06, 0.08, 0.1, 0.12]), (8.0, [0.02, 0.04, 0.0533, 0.0667, 0.08])] {
        let a = induced(c, 1.0, 0.0);
        for u in speeds {
            let [disc, far, r] = three(g, &Tunnel { cells: 24.0, side: 6.0, down: 4.0, u, free: true, ..Default::default() }, c);
            row(&format!("disc C {c}, slipstream {:.3} cells/step: 1 + a", u * (1.0 + 2.0 * a)), 1.0 + a, disc, &format!("inlet {u}, far behind {:.3}: {far:.3}, radius {r:.3}", 1.0 + 2.0 * a));
        }
    }
}

/// The torque comes back as angular momentum in the wake.
pub fn swirl(g: &Gpu) {
    for (c, b) in [(1.0, 0.3), (3.0, -0.5)] {
        let disc = Disc { hub: 0.1, load: DiscTable::uniform(c, b), ..Disc::uniform(Vec3::ZERO, 0.5, c) };
        let [_, torque] = disc.asked();
        let (m, l) = blow(g, &Tunnel { side: 5.0, down: 4.0, symmetric: false, ..Default::default() }, disc);
        row(&format!("disc C {c}, swirl {b}: torque / asked"), 1.0, l.torque / torque, "R = 16 cells, hub 0.2 R, whole tunnel 5 D wide");
        // Counter-clockwise seen from ahead is negative about x.
        for x in [0.5, 1.0, 2.0] {
            row(&format!("  angular momentum at {x} D / torque"), 1.0, -m.swirl(x) / l.torque, "");
        }
        // Angular momentum theory: half of the final swirl acts in the disc, all of it behind.
        row("  mean swirl speed in the disc / U", 0.25 * b / l.through, l.around, "half of what is behind it");
    }
}

/// Oblique to the grid: a periodic box full of air that moves along the axis of the disc.
pub fn tilt(g: &Gpu) {
    let cells = 24.0;
    let mut first = [0.0; 3];
    for (k, (name, turn)) in [("straight", Mat4::IDENTITY), ("30 deg", Mat4::from_rotation_z(PI / 6.0)), ("30 and 30 deg", Mat4::from_rotation_y(PI / 6.0) * Mat4::from_rotation_z(PI / 6.0))].into_iter().enumerate() {
        let n = 8 * cells as u32;
        let d = Domain { n: [n; 3], dx: 1.0 / cells, origin: Vec3::splat(-0.5 * n as f32 / cells + 0.5 / cells), symmetric: false, ground: false, ref_len: 1.0 };
        let p = SimParams { u: 0.08, re: 1e6, ..Default::default() };
        let mut s = Solver::with_options(&g.device, &g.queue, d, p, Options { periodic: [true; 3], ..Default::default() });
        let wind = turn.transform_vector3(Vec3::X);
        s.write_state(|_| (1.0, wind.to_array().map(|v| 0.08 * v as f64)));
        s.set_discs(&[Disc { axis: -wind, ..Disc::uniform(Vec3::ZERO, 0.5, 2.0) }]);
        // Before the wake meets the disc again.
        let l = go(&mut s, (3.0 * cells / 0.08) as u32);
        let v = s.read_macro();
        let mut core = (0.0, 0.0);
        for (i, m) in v.iter().enumerate() {
            let i = i as u32;
            let q = d.to_world(vec3((i % n) as f32, (i / n % n) as f32, (i / n / n) as f32));
            let x = q.dot(wind);
            if (x - 1.0).abs() < 0.05 && (q - x * wind).length() < 0.2 {
                core = (core.0 + vec3(m[0], m[1], m[2]).dot(wind), core.1 + 1.0);
            }
        }
        let got = [-l.discs[0].force.dot(-wind) / l.discs[0].asked, l.discs[0].through, core.0 / core.1];
        if k == 0 { first = got; }
        for (what, i) in [("thrust", 0), ("speed through the disc", 1), ("speed 1 D behind", 2)] {
            row(&format!("disc against the grid, {name}: {what}"), first[i], got[i], if k == 0 { "C 2, R = 12 cells, periodic box, after 3 D; the others against this" } else { "" });
        }
    }
    // And truly oblique to the wind, against Glauert's formula.
    for deg in [0.0f32, 30.0, 60.0] {
        let (sin, cos) = deg.to_radians().sin_cos();
        let v = induced(1.0, cos, sin);
        let (_, l) = blow(g, &Tunnel { cells: 24.0, ..Default::default() }, Disc { axis: vec3(-cos, sin, 0.0), ..Disc::uniform(Vec3::ZERO, 0.5, 1.0) });
        row(&format!("disc C 1 at {deg} deg to the wind: added speed"), v, l.through - cos, "Glauert: C = 4 v |V + v|, R = 12 cells");
    }
}

/// Towards hover: the wind falls against the induced speed of hover, vh = U sqrt(C) / 2.
pub fn hover(g: &Gpu) {
    for (ratio, side) in [(1.0f32, 8.0), (0.5, 8.0), (0.3, 8.0), (0.2, 8.0), (0.1, 8.0), (0.2, 12.0), (0.1, 12.0), (0.02, 12.0)] {
        let c = 4.0 / (ratio * ratio);
        let a = induced(c, 1.0, 0.0);
        let u = 0.12 / (1.0 + 2.0 * a);
        let t = Tunnel { cells: 24.0, side, up: 0.4 * side, down: 0.6 * side, u, ..Default::default() };
        let mut s = solver(g, &t);
        s.set_discs(&[Disc::uniform(Vec3::ZERO, 0.5, c)]);
        // Time counts in diameters of the slipstream, not of the wind.
        let per = (1.0 / (0.06 * s.domain().dx)) as u32;
        let mut track = vec![];
        for k in 0..40 {
            let l = go(&mut s, per);
            assert!(l.limited == 0);
            if k % 8 == 7 { track.push(l.discs[0].through * ratio); }
        }
        let (m, l) = Mean::take(&mut s, 3.0 * u / 0.06, 4);
        let (core, r) = m.wake(1.5);
        let beside = m.at((t.up * t.cells) as u32, m.d.n[1] - 6, 0);
        let list: Vec<String> = track.iter().map(|v| format!("{v:.3}")).collect();
        row(&format!("climb at {ratio} vh, side {side} D: speed in disc / vh"), (1.0 + a) * ratio, l.through * ratio,
            &format!("C {c:.0}, inlet {u:.4}; behind {:.2}: {:.2}, radius {:.2}; near the wall u/vh {:.3} v/vh {:.3}; over time {}", (1.0 + 2.0 * a) * ratio, core * ratio, 2.0 * r, beside[0] * ratio, beside[1] * ratio, list.join(" ")));
    }
}

/// A rotor level in the tunnel, axis up, in a light and in a fresh wind. The wake goes down to the
/// lower wall, whose cells are pinned to the wind and let some of it through.
pub fn level(g: &Gpu) {
    for (ratio, side, above, cells) in [(0.1f32, 6.0f32, 4.5f32, 24.0f32), (0.1, 6.0, 2.0, 24.0), (0.1, 4.0, 1.0, 24.0), (0.5, 6.0, 4.5, 24.0), (1.0, 6.0, 4.5, 24.0), (2.0, 6.0, 4.5, 16.0), (2.0, 6.0, 4.5, 24.0), (2.0, 6.0, 4.5, 48.0), (2.0, 10.0, 7.0, 24.0)] {
        // Across the wind: v^2 (V^2 + v^2) = vh^4.
        let v = ((0.25 * ratio.powi(4) + 1.0).sqrt() - 0.5 * ratio * ratio).sqrt();
        let u = 0.12 / (ratio * ratio + 4.0 * v * v).sqrt() * ratio;
        let mut s = solver(g, &Tunnel { cells, side, up: 0.4 * side, down: 0.6 * side, u, ..Default::default() });
        s.set_discs(&[Disc { axis: Vec3::Y, ..Disc::uniform(vec3(0.0, above - 0.5 * side, 0.0), 0.5, 4.0 / (ratio * ratio)) }]);
        let per = (1.0 / (0.06 * s.domain().dx)) as u32;
        let mut track = vec![];
        for k in 0..if ratio < 1.0 { 48 } else { 16 } {
            let l = go(&mut s, per);
            if k % 8 == 7 { track.push(l.discs[0].through * ratio); }
        }
        let list: Vec<String> = track.iter().map(|v| format!("{v:.3}")).collect();
        row(&format!("level rotor, wind {ratio} vh: speed in disc / vh"), v, track[track.len() - 1], &format!("inlet {u:.4}, R = {} cells, {above} D above the lower wall, side {side} D; every 8 D of slipstream: {}", 0.5 * cells, list.join(" ")));
    }
}

/// A wing of unit chord, AR 6, half a chord behind a disc of two chords, both in the middle.
pub fn wing(g: &Gpu) {
    let (cells, c, radius, x) = (24.0, 1.0, 1.0, -1.5);
    let run = |symmetric: bool, load: Option<[f32; 2]>| {
        let d = tunnel(cells, 4.0, 5.0, 8.0, if symmetric { 5.0 } else { 10.0 }, symmetric);
        let mut s = Solver::new(&g.device, &g.queue, d, SimParams { u: 0.08, re: 1e5, ..Default::default() });
        s.set_parts(&[shapes::wing("0012", AR, 0.5 * d.dx)]);
        s.set_transforms(&[wing_at(4.0, 0.0)], &[true], true);
        if let Some([c, b]) = load {
            s.set_discs(&[Disc { hub: 0.2, load: DiscTable::uniform(c, b), ..Disc::uniform(vec3(x, 0.0, 0.0), radius, c) }]);
        }
        go(&mut s, (12.0 * cells / 0.08) as u32);
        let (mut span, mut cl) = (vec![0f32; d.n[2] as usize], 0.0);
        for _ in 0..60 {
            let l = s.run(20);
            cl += l.parts[0].force.y / AR / 60.0;
            span.iter_mut().zip(&l.span).for_each(|(a, b)| *a += b.y / 60.0);
        }
        // Mean section lift between two places along the span.
        let part = move |lo: f32, hi: f32| {
            let z = |k: usize| d.to_world(vec3(0.0, 0.0, k as f32)).z;
            mean(span.iter().enumerate().filter(|(k, _)| (lo..hi).contains(&z(*k))).map(|(_, v)| *v).collect::<Vec<_>>().into_iter())
        };
        (cl, part)
    };
    let a = induced(c, 1.0, 0.0);
    // Vortex tube: what of 2 a has built up at the quarter chord.
    let s = a * (1.0 - x / (x * x + radius * radius).sqrt());
    let washed = radius * ((1.0 + a) / (1.0 + s)).sqrt();
    let (cl0, plain) = run(true, None);
    let (cl1, blown) = run(true, Some([c, 0.0]));
    let gain = blown(0.25, 0.8 * washed) / plain(0.25, 0.8 * washed);
    row("wing behind a disc: lift of the washed part", (1.0 + s).powi(2), gain, &format!("against the wing alone; C {c}, slipstream {:.2} U; {:.2} (a thin jet) to {:.2} (a wide one) expected", 1.0 + s, 1.0 + s, (1.0 + s).powi(2)));
    let strip = 1.0 + 2.0 * washed / AR * ((1.0 + s).powi(2) - 1.0);
    row("wing behind a disc: CL", cl0 * strip, cl1, &format!("alone {cl0:.3}; strips, upper bound; outside the slipstream lift changes by {:+.1} %", 100.0 * (blown(1.5, 2.5) / plain(1.5, 2.5) - 1.0)));
    let (_, turned) = run(false, Some([c, 0.3]));
    // The blades rise on the side of positive z, so the air does as well.
    let (up, down) = (turned(0.25, 0.8 * washed), turned(-0.8 * washed, -0.25));
    let around = 0.5 * 0.3 / (1.0 + a) / (1.0 + s);
    row("wing in swirl: lift, rising less falling side", 0.0, up - down, &format!("must be positive; flow turned by up to {:.1} deg, strips {:.2}", around.atan().to_degrees(), 2.0 * lifting_line().0 * around * (1.0 + s).powi(2)));
}

/// Both ways: a rotor whose thrust falls as more air comes through it. The rotor takes either
/// the speed that the simulation shows (direct), or that less what it induces itself by its own
/// theory, as its wind (own inflow kept), which is what a blade element solver wants.
pub fn couple(g: &Gpu) {
    let (slope, stop) = (8.0f32, 1.5f32);
    // The rotor by itself in a wind w: C = 4 v (w + v) = slope (stop - w - v). Returns C and v.
    let alone = |w: f32| {
        let p = 4.0 * w + slope;
        let v = (-p + (p * p + 16.0 * slope * (stop - w)).sqrt()) / 8.0;
        (slope * (stop - w - v), v)
    };
    let (free, own) = alone(1.0);
    for (direct, relax) in [(true, 0.1f32), (true, 1.0), (false, 0.1), (false, 0.3), (false, 1.0)] {
        let mut s = solver(g, &Tunnel { cells: 24.0, side: 5.0, down: 4.0, ..Default::default() });
        let (mut c, mut w) = (free, 1.0);
        let batch = (0.1 * 24.0 / 0.08) as u32;
        let (mut track, mut through) = (vec![], 1.0);
        for k in 0..120 {
            s.set_discs(&[Disc::uniform(Vec3::ZERO, 0.5, c)]);
            let l = go(&mut s, batch);
            through = mean(l.discs[0].bands[..7].iter().map(|b| b.through));
            if direct {
                c += relax * (slope * (stop - through) - c);
            } else {
                w += relax * (through - alone(w).1 - w);
                c = alone(w).0;
            }
            if k % 15 == 14 { track.push(format!("{c:.3}")); }
        }
        let how = if direct { "direct" } else { "own inflow kept" };
        row(&format!("coupled rotor, {how}, relaxation {relax}: 1 + a"), 1.0 + own, through, &format!("C {free:.3}: {} every 1.5 D / U", track.join(" ")));
    }
}
