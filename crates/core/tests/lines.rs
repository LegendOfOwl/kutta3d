//! Which of the faint lines behind a shock are waves of the air, and which does the calculation make? For the bodies of the
//! supersonic page: finer cells, first order, other fluxes, a body moved by parts of a cell, more air above the body, the
//! entropy, and the pressure along straight probes, beside exact answers where there are any. DESIGN.md has the outcome.
//! Needs a graphics card, about five minutes: `cargo test --release -p k3d-core --test lines -- --ignored --nocapture --test-threads 1`.

use k3d_aero::supersonic as exact;
use k3d_core::analysis::supersonic::{Body, Case, TALL, Whole};
use k3d_gas::{GAMMA, Gas, Grid, Method, Outline, Snapshot, Symmetry, depths, entropy};
use k3d_sim::gpu::{Gpu, headless};

/// The cells of the page, over the whole height.
const PAGE: u32 = 736;

/// How a case is calculated.
#[derive(Clone, Copy)]
struct Way {
    name: &'static str,
    rows: u32,
    method: Method,
    /// Of the body, in cells.
    moved: [f32; 2],
    /// Height of the air over that of the page.
    tall: u32,
}

const fn way(name: &'static str) -> Way {
    Way { name, rows: PAGE, method: Method { strong: 1.8, flat: false }, moved: [0.0; 2], tall: 1 }
}

const COARSE: Way = Way { rows: PAGE / 2, ..way("2 h") };
const USUAL: Way = way("h, as on the page");
const FINE: Way = Way { rows: 2 * PAGE, ..way("h / 2") };
const FINEST: Way = Way { rows: 4 * PAGE, ..way("h / 4") };
const FLAT: Way = Way { method: Method { strong: 1.8, flat: true }, ..way("first order") };
const HLL: Way = Way { method: Method { strong: 0.0, flat: false }, ..way("HLL only") };
const HLLC: Way = Way { method: Method { strong: 1e9, flat: false }, ..way("HLLC only") };
const EARLY: Way = Way { method: Method { strong: 1.2, flat: false }, ..way("HLL from 1.2 on") };
const LATE: Way = Way { method: Method { strong: 3.0, flat: false }, ..way("HLL from 3 on") };
const QUARTER: Way = Way { moved: [0.25, 0.0], ..way("1/4 cell back") };
const HALF: Way = Way { moved: [0.5, 0.0], ..way("1/2 cell back") };
const QUARTER_UP: Way = Way { moved: [0.0, 0.25], ..way("1/4 cell up") };
const HALF_UP: Way = Way { moved: [0.0, 0.5], ..way("1/2 cell up") };
const HIGH: Way = Way { tall: 2, ..way("twice the air") };

/// All that make sense for every body. Up and down can move only what is not mirrored.
const WAYS: [Way; 11] = [COARSE, USUAL, FINE, FLAT, HLL, HLLC, EARLY, LATE, QUARTER, HALF, HIGH];

struct Flow {
    air: Snapshot,
    /// The lower edge of the page in it.
    low: f32,
}

fn flow(gpu: &Gpu, case: &Case, way: &Way) -> Flow {
    let Grid { n, dx } = case.grid(way.rows);
    let grid = Grid { n: [n[0], n[1] * way.tall], dx };
    // Air is added above, or on both sides of a body that hangs in the middle.
    let low = if case.symmetry() == Symmetry::Open { ((grid.n[1] - n[1]) / 2) as f32 * dx } else { 0.0 };
    let [x, y] = way.moved.map(|v| v * dx);
    let body = Outline(case.outline().0.iter().map(|p| [p[0] + x, p[1] + y + low]).collect());
    let mut gas = Gas::with(&gpu.device, &gpu.queue, grid, case.symmetry(), case.mach, way.method);
    gas.set_body(depths(&grid, &[body]));
    let air = gas.settle(2.5);
    assert!(air.is_sound(), "{}", way.name);
    Flow { air, low }
}

/// One rise or fall of the pressure on the way along a probe, over the pressure ahead.
#[derive(Clone, Copy, Debug)]
struct Step {
    /// Where half of it is done, from the start of the probe.
    at: f32,
    jump: f32,
    /// From a tenth to nine tenths, in cells.
    cells: f32,
}

impl Flow {
    /// From one point to another, or to the skin. A new step begins where the pressure turns, and where its slope sinks under
    /// half of that of the lesser of the two neighbours.
    fn steps(&self, from: [f32; 2], to: [f32; 2], least: f32) -> Vec<Step> {
        let dx = self.air.grid.dx;
        let d = [to[0] - from[0], to[1] - from[1]];
        let far = d[0].hypot(d[1]);
        let count = (4.0 * far / dx) as usize;
        let place = |i: usize| (i as f32 + 0.5) / count as f32;
        let p: Vec<f32> = (0..count).map_while(|i| self.air.at(from[0] + place(i) * d[0], self.low + from[1] + place(i) * d[1])).map(|a| a[3]).collect();
        let n = p.len();
        // Over two cells, so that the kinks between the cells do not count.
        let slope: Vec<f32> = (0..n).map(|i| if i < 4 || i + 4 >= n { 0.0 } else { p[i + 4] - p[i - 4] }).collect();
        let peaks = (1..n - 1).filter(|i| slope[*i].abs() >= slope[i - 1].abs() && slope[*i].abs() > slope[i + 1].abs());
        let mut cuts = vec![0];
        let mut last: Option<usize> = None;
        for peak in peaks {
            if let Some(before) = last {
                let same = |i: &usize| if slope[*i] * slope[before] > 0.0 { slope[*i].abs() } else { 0.0 };
                let valley = (before..=peak).min_by(|a, b| same(a).total_cmp(&same(b))).unwrap();
                if same(&valley) < 0.5 * slope[before].abs().min(slope[peak].abs()) {
                    cuts.push(valley);
                } else if slope[peak].abs() <= slope[before].abs() {
                    continue;
                }
            }
            last = Some(peak);
        }
        cuts.push(n - 1);
        let step = |c: &[usize]| {
            let (a, b) = (c[0], c[1]);
            let jump = p[b] - p[a];
            let passes = |share: f32| (a..=b).find(|i| (p[*i] - p[a]) / jump >= share).map_or(0.0, |i| place(i) * far);
            (jump.abs() >= least).then(|| Step { at: passes(0.5), jump, cells: (passes(0.9) - passes(0.1)) / dx })
        };
        cuts.windows(2).filter_map(step).collect()
    }

    /// Smallest entropy in the flow, and the greatest ahead of all shocks, where there should be none.
    fn entropies(&self) -> (f32, f32) {
        let a = &self.air;
        let of = |k: usize| entropy([a.air[k][0], 0.0, 0.0, a.air[k][3] * GAMMA]);
        let least = (0..a.air.len()).filter(|k| a.depth[*k] >= 0.0).map(of).fold(f32::MAX, f32::min);
        let ahead = (0..a.air.len()).step_by(a.grid.n[0] as usize).map(|k| of(k).abs()).fold(0.0, f32::max);
        (least, ahead)
    }
}

fn write(way: &Way, steps: &[Step]) {
    let line: Vec<String> = steps.iter().map(|s| format!("{:.4}: {:+.4} ({:.0} cells)", s.at, s.jump, s.cells)).collect();
    println!("  {:18} {}", way.name, line.join(" | "));
}

/// The strongest step of a sign between two places of the probe.
fn strongest(steps: &[Step], up: bool, within: (f32, f32)) -> f32 {
    steps.iter().filter(|s| (s.jump > 0.0) == up && s.at > within.0 && s.at < within.1).map(|s| s.jump).fold(0.0, |a, b| if b.abs() > a.abs() { b } else { a })
}

/// Pressure behind a turn of the flow into itself (more than 0) or away from itself, over the one before it.
fn turned(mach: f64, by: f64) -> (f64, f64) {
    if by > 0.0 {
        let w = exact::wedge(mach, by).unwrap();
        return (w.mach, w.pressure);
    }
    let after = exact::expanded(mach, -by);
    (after, exact::stagnation(mach) / exact::stagnation(after))
}

const WEDGE: Case = Case {
    body: Body::Wedge,
    mach: 2.0,
    angle: 12.0,
    nose: k3d_aero::rocket::Nose::Ogive,
    slender: 3.0,
    thickness: 8.0,
    alpha: 3.0,
    round: false,
    whole: None,
};
const TIP: f32 = 0.4;

struct Probe {
    name: &'static str,
    from: [f32; 2],
    to: [f32; 2],
    least: f32,
}

/// Prints every step of every probe in every way of calculating, and returns them in this order.
fn table<const N: usize>(gpu: &Gpu, case: &Case, ways: &[Way; N], probes: &[Probe]) -> [Vec<Vec<Step>>; N] {
    let all = ways.map(|way| {
        let f = flow(gpu, case, &way);
        let (least, ahead) = f.entropies();
        println!("{:?}, {}: entropy at least {least:+.1e}, ahead {ahead:.0e}", case.body, way.name);
        probes.iter().map(|p| f.steps(p.from, p.to, p.least)).collect::<Vec<_>>()
    });
    for (k, p) in probes.iter().enumerate() {
        println!("{:?}, {}", case.body, p.name);
        ways.iter().zip(&all).for_each(|(way, steps)| write(way, &steps[k]));
    }
    all
}

/// Across the shock of the wedge at a distance from its tip, from ahead of it.
fn across(name: &'static str, far: f32, before: f32, behind: f32, least: f32) -> Probe {
    let shock = exact::wedge(f64::from(WEDGE.mach), f64::from(WEDGE.angle)).unwrap().shock.to_radians() as f32;
    let (sin, cos) = shock.sin_cos();
    let on = |by: f32| [TIP + far * cos - by * sin, far * sin + by * cos];
    Probe { name, from: on(before), to: on(-behind), least }
}

fn wedge<const N: usize>(ways: &[Way; N]) -> [Vec<Vec<Step>>; N] {
    let upright = Probe { name: "straight down at x = 1.45, from the edge to the skin", from: [1.45, 0.695], to: [1.45, 0.2], least: 0.002 };
    table(&headless().unwrap(), &WEDGE, ways, &[across("across the shock, 0.5 from the tip", 0.5, 0.08, 0.5, 0.002), across("across the shock, 0.05 from the tip", 0.05, 0.03, 0.08, 0.002), upright])
}

fn section<const N: usize>(ways: &[Way; N]) -> [Vec<Vec<Step>>; N] {
    let down = |name, x: f32, from: f32, to: f32| Probe { name, from: [x, from], to: [x, to], least: 0.004 };
    let middle = 0.5 * TALL;
    let probes = [
        down("below its front half, x = 0.7", 0.7, 0.2, middle - 0.04),
        down("above its front half, x = 0.7", 0.7, 2.0 * middle - 0.15, middle + 0.02),
        down("below its wake, x = 1.35", 1.35, 0.3, middle - 0.04),
        down("above its wake, x = 1.35", 1.35, 2.0 * middle - 0.15, middle - 0.01),
    ];
    table(&headless().unwrap(), &Case { body: Body::Section, ..WEDGE }, ways, &probes)
}

fn sphere<const N: usize>(ways: &[Way; N]) -> [Vec<Vec<Step>>; N] {
    table(&headless().unwrap(), &Case { body: Body::Sphere, ..WEDGE }, ways, &[Probe { name: "straight down behind it, x = 1.2", from: [1.2, 0.65], to: [1.2, 0.12], least: 0.02 }])
}

fn rocket<const N: usize>(ways: &[Way; N]) -> [Vec<Vec<Step>>; N] {
    let whole = Some(Whole { long: 12.0, tail: 1.5, narrow: 0.7 });
    table(&headless().unwrap(), &Case { body: Body::Rocket, whole, ..WEDGE }, ways, &[Probe { name: "straight down behind it, x = 1.4", from: [1.4, 0.695], to: [1.4, 0.1], least: 0.002 }])
}

/// How far the pressure along the skin of a cone strays from a smooth curve, root of the mean square: the stripes between its
/// shock and its skin.
fn stripes(gpu: &Gpu, way: &Way) -> f32 {
    let f = flow(gpu, &Case { body: Body::Cone, ..WEDGE }, way);
    let (sin, cos) = WEDGE.angle.to_radians().sin_cos();
    // On a line beside the skin; smooth is the mean of its surroundings.
    let p: Vec<f32> = (0..2000).map(|i| 0.35 + 0.00025 * i as f32).map(|t| f.air.at(TIP + t, (t * sin + 0.05) / cos).unwrap()[3]).collect();
    let mean = |k: usize| p[k - 200..=k + 200].iter().sum::<f32>() / 401.0;
    ((200..p.len() - 200).map(|k| (p[k] - mean(k)).powi(2)).sum::<f32>() / (p.len() - 400) as f32).sqrt()
}

/// The first of these ways in the order of `WAYS`.
const LEVELS: [usize; 3] = [0, 1, 2];
/// All that keep the slope in the cells; first order smears weak waves, real or not.
const SHARP: [usize; 9] = [0, 1, 2, 4, 5, 6, 7, 8, 9];
const TALL_AIR: usize = 10;

#[test]
#[ignore = "needs a graphics card"]
fn a_wedge_has_a_shock_and_a_fan_and_nothing_else() {
    let all = wedge(&WAYS);
    let (behind, pressure) = turned(2.0, 12.0);
    let (shock, fan) = ((pressure - 1.0) as f32, (pressure * (turned(behind, -12.0).1 - 1.0)) as f32);
    println!("exact: shock {shock:+.4}, fan {fan:+.4}");
    for steps in &all {
        let main = strongest(&steps[0], true, (0.0, 1.0));
        assert!((main / shock - 1.0).abs() < 0.01, "{main} {shock}");
        let after: f32 = steps[2].iter().filter(|s| s.at > 0.25).map(|s| s.jump).sum();
        assert!((after / fan - 1.0).abs() < 0.025, "{after} {fan}");
    }
    // The second line at the tip: the grid sees a blunt one, whose shock is too strong. It goes with the cells.
    let over = LEVELS.map(|k| strongest(&all[k][1], true, (0.0, 1.0)) - shock);
    println!("too much at the tip: {over:.4?}");
    assert!(over[1] < 0.4 * over[0] && over[2] < 0.4 * over[1]);
    // The line that comes down from where the shock meets the upper edge is as strong on every grid, and yet no wave of the
    // air: with more air above it is not there.
    let edge = |k: usize| strongest(&all[k][2], false, (0.0, 0.25));
    println!("from the edge: {:.4?}, with more air {:.4}", LEVELS.map(edge), edge(TALL_AIR));
    assert!(LEVELS.iter().all(|k| (edge(*k) + 0.079).abs() < 0.003) && edge(TALL_AIR) == 0.0);
}

/// Entropy on a line from the skin of the wedge out to its shock, 0.6 behind the tip.
#[test]
#[ignore = "needs a graphics card"]
fn the_layer_on_the_skin_of_a_wedge_goes_with_the_cells() {
    let gpu = headless().unwrap();
    let shock = exact::wedge(2.0, 12.0).unwrap().shock.to_radians();
    let right = exact::shock_entropy(2.0 * shock.sin()) as f32;
    let (sin, cos) = WEDGE.angle.to_radians().sin_cos();
    let thick = [COARSE, USUAL, FINE].map(|way| {
        let f = flow(&gpu, &WEDGE, &way);
        let line: Vec<f32> = (0..600).map(|i| 0.0002 * i as f32).filter_map(|t| f.air.at(TIP + 0.6 * cos - t * sin, 0.6 * sin + t * cos)).map(entropy).collect();
        let (most, far) = (line.iter().fold(0.0f32, |a, b| a.max(*b)), line[line.len() - 1]);
        let layer = 0.0002 * line.iter().rposition(|s| *s > 2.0 * right).unwrap() as f32;
        println!("{:18} on the skin {most:.4}, outside {far:.5} / {right:.5}, a shock across the flow {:.4}, layer {layer:.4} = {:.0} cells", way.name, exact::shock_entropy(2.0), layer / f.air.grid.dx);
        assert!((far / right - 1.0).abs() < 0.04 || way.rows < PAGE);
        layer
    });
    assert!(thick[1] < 0.75 * thick[0] && thick[2] < 0.75 * thick[1]);
}

#[test]
#[ignore = "needs a graphics card"]
fn the_lines_of_a_wing_section() {
    let [a, b, c, d, e, f, g, h, i, j, k] = WAYS;
    let all = section(&[a, b, c, d, e, f, g, h, i, j, k, QUARTER_UP, HALF_UP]);
    // From the exact shocks and fans, and behind the end the direction in which both sides have the same pressure.
    let half = 0.08f64.atan().to_degrees();
    let [upper, lower] = [half - 3.0, half + 3.0].map(|front| {
        let (mach, p) = turned(2.0, front);
        let (after, q) = turned(mach, -2.0 * half);
        (p as f32, after, p * q)
    });
    let ends = |turn: f64| [upper.2 * turned(upper.1, turn + half + 3.0).1, lower.2 * turned(lower.1, half - 3.0 - turn).1];
    let (mut low, mut high) = (-3.0, 1.5);
    for _ in 0..50 {
        let middle = 0.5 * (low + high);
        let [p, q] = ends(middle);
        if p < q { low = middle } else { high = middle }
    }
    let tails = [ends(low)[1] - lower.2, ends(low)[0] - upper.2].map(|v| v as f32);
    let fronts = [lower.0 - 1.0, upper.0 - 1.0];
    println!("exact: shocks in front, below and above {fronts:+.4?}, behind {tails:+.4?}");
    // Together the lines behind the end are one shock on either side.
    let sum = |steps: &[Step], within: (f32, f32)| steps.iter().filter(|s| s.at > within.0 && s.at < within.1).map(|s| s.jump).sum::<f32>();
    for way in SHARP.into_iter().chain([TALL_AIR, 11, 12]) {
        // A blunt tip sends a shock that is too strong and a fan or two behind it. Together they are the one shock of a sharp tip.
        for (probe, front) in fronts.iter().enumerate() {
            let together = sum(&all[way][probe], (0.0, 0.5));
            assert!((together - front).abs() < 0.03, "{way} {probe}: {together} {front}");
        }
    }
    for way in LEVELS {
        let found = [sum(&all[way][2], (0.15, 0.3)), sum(&all[way][3], (0.4, 0.5))];
        println!("behind {}: {found:+.4?}", WAYS[way].name);
        assert!(found.iter().zip(&tails).all(|(a, b)| (a - b).abs() < 0.02));
    }
    let over = |way: usize| [0, 1].map(|probe| strongest(&all[way][probe], true, (0.0, 1.0)) - fronts[probe]);
    println!("too much in front: {:.4?}, half a cell up {:.4?}", LEVELS.map(over), over(12));
    for probe in [0, 1] {
        let [a, b, c] = LEVELS.map(|k| over(k)[probe]);
        assert!(b < 0.8 * a && c < 0.8 * b);
    }
    assert!(over(12)[0] > 2.0 * over(1)[0]);
}

#[test]
#[ignore = "needs a graphics card"]
fn two_real_shocks_behind_a_sphere_and_the_waves_of_a_rocket() {
    let shocks = |all: &[Vec<Vec<Step>>]| SHARP.map(|k| [(0.3, 0.4), (0.42, 0.48)].map(|w| strongest(&all[k][0], true, w)));
    let found = shocks(&sphere(&WAYS));
    println!("behind a sphere: {found:.4?}");
    // Neither the grid nor the flux nor the place of the cells takes them away. The second one moves with the wake.
    assert!(found.iter().all(|[a, b]| (0.13..0.18).contains(a) && *b > 0.15));
    let waves = |all: &[Vec<Vec<Step>>]| SHARP.map(|k| [(false, (0.43, 0.48)), (true, (0.48, 0.53)), (false, (0.53, 0.57)), (true, (0.56, 0.6))].map(|(up, w)| strongest(&all[k][0], up, w)));
    let found = waves(&rocket(&WAYS));
    println!("behind a rocket: {found:.4?}");
    // Fan and compression of the tail cone, fan and shock of the base: they grow a little with finer cells.
    assert!(LEVELS.windows(2).all(|k| found[k[0]].iter().zip(&found[k[1]]).all(|(a, b)| a * b > 0.0 && b.abs() > a.abs())));
}

/// Behind the shock of an ogive the pressure falls towards the skin of the tube and at one line begins to rise: the Mach wave
/// from the place where the curve of the nose ends. There the slope jumps, not the pressure.
#[test]
#[ignore = "needs a graphics card"]
fn the_end_of_an_ogive_sends_a_wave() {
    let gpu = headless().unwrap();
    for way in WAYS {
        let f = flow(&gpu, &Case { body: Body::Rocket, ..WEDGE }, &way);
        let slope = |y: f32| (f.air.at(1.2, y + 0.01).unwrap()[3] - f.air.at(1.2, y - 0.01).unwrap()[3]) / 0.02;
        let at = (0..400).map(|i| 0.5 - 0.001 * i as f32).filter(|y| (0.2..0.45).contains(y)).find(|y| slope(*y) < 0.0).unwrap();
        println!("ogive, {:18} pale line at y = {at:.3}, slope {:+.2} above it and {:+.2} below", way.name, slope(at + 0.02), slope(at - 0.02));
        assert!((at - 0.34).abs() < 0.03 && slope(at + 0.02) > 0.2 && slope(at - 0.02) < -0.15);
    }
}

#[test]
#[ignore = "needs a graphics card"]
fn the_stripes_behind_the_shock_of_a_cone_go_with_the_cells() {
    let gpu = headless().unwrap();
    let found = WAYS.map(|way| {
        let s = stripes(&gpu, &way);
        println!("cone, {:18} stripes {s:.5} of the pressure ahead", way.name);
        s
    });
    assert!(found[1] < 0.7 * found[0] && found[2] < 0.7 * found[1] && found[3] < 0.5 * found[1]);
}

/// Another halving, some twenty minutes. Only tables.
#[test]
#[ignore = "needs a graphics card for twenty minutes"]
fn finest() {
    let way = [FINEST];
    wedge(&way);
    section(&way);
    sphere(&way);
    rocket(&way);
    println!("cone, stripes {:.5}", stripes(&headless().unwrap(), &FINEST));
}
