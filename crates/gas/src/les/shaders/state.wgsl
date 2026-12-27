// Air without friction faster than sound in three directions, on cells whose widths change along each axis on its own.
// What the cells cannot hold of the eddies, the fluxes take away: an implicit large eddy simulation.
// State of a cell: density, momentum, energy per volume, over density and speed of sound of the air ahead.

struct Params {
    n: vec3u,
    dt: f32,
    wind: vec3f,
    // Share of the state at the start of the step, for the stages in time.
    keep: f32,
    // Neighbours whose pressures differ by more than the first get HLL; from the second on the limiter starts to work.
    strong: f32,
    jump: f32,
    // RMS of the eddies in the oncoming layer, over the wind.
    noise: f32,
    // Faces of free cells that are walls.
    walls: u32,
    // The first centre before the inlet, and the way to the next.
    before: f32,
    apart: f32,
    // The line around which means are taken.
    axis: vec2f,
    // Of the air ahead, over density and speed of sound times length; 0: no friction at the walls.
    viscosity: f32,
}

@group(0) @binding(0) var<uniform> p: Params;
@group(0) @binding(1) var<storage, read> src: array<f32>;
@group(0) @binding(2) var<storage, read_write> dst: array<f32>;
@group(0) @binding(3) var<storage, read_write> sense: array<f32>;
// SOLID in the body, 0 far from it. Else 64, a bit for every side with a wall (to and from along x, y, z), and above them the
// place of the first of those walls.
@group(0) @binding(4) var<storage, read> kind: array<u32>;
// Of every cell along x, then y, then z: weights of five neighbours for its upper face and for its lower one, one over its width, its centre.
@group(0) @binding(5) var<storage, read> rows: array<vec4f>;
// Density and velocity in the three layers of cells before the inlet.
@group(0) @binding(6) var<storage, read_write> inflow: array<vec4f>;
@group(0) @binding(7) var<storage, read_write> tally: array<atomic<u32>>;
// Density, speed over that of the wind, strength of the eddies.
@group(0) @binding(8) var<storage, read> profile: array<vec4f>;
// Wave and phase, then direction and frequency.
@group(0) @binding(9) var<storage, read> waves: array<vec4f>;
@group(0) @binding(10) var<storage, read_write> clock: array<f32>;
@group(0) @binding(11) var<storage, read> mirror: array<u32>;
@group(0) @binding(12) var<storage, read_write> total: array<f32>;
// What a cell sees behind each of its walls, one and two cells deep, five numbers each, and what the friction there takes from its momentum.
@group(0) @binding(13) var<storage, read_write> behind: array<f32>;
// Sums for every wall: what the air pushes on it, less the pressure of the air ahead, and the pressure in its cell.
@group(0) @binding(14) var<storage, read_write> pushed: array<f32>;

// The far ends of every axis touch.
override WRAP = false;
override LIMITED = false;

const G = 1.4;
const FLOOR = 1e-4;
const REST = 1.0 / G;
const SOLID = 0xffffffffu;

struct Air { a: vec4f, p: f32 }

fn place(c: vec3i) -> u32 { return u32(c.y) + p.n.y * (u32(c.z) + p.n.z * u32(c.x)); }

fn load(i: u32) -> Air {
    let k = 5u * i;
    let r = max(src[k], FLOOR);
    let v = vec3f(src[k + 1u], src[k + 2u], src[k + 3u]) / r;
    return Air(vec4f(r, v), max((G - 1.0) * (src[k + 4u] - 0.5 * r * dot(v, v)), FLOOR));
}

fn beyond(at: vec3i) -> Air {
    let n = vec3i(p.n);
    var c = at;
    if (WRAP) { return load(place((c + n) % n)); }
    if (any(c.yz < vec2i(0)) || any(c.yz >= n.yz)) { return Air(vec4f(1.0, p.wind), REST); }
    if (c.x < 0) { return Air(inflow[u32(c.y) + p.n.y * (u32(c.z) + p.n.z * u32(-1 - c.x))], REST); }
    c.x = min(c.x, n.x - 1);
    return load(place(c));
}

fn at(c: vec3i, edge: bool) -> Air {
    if (edge) { return beyond(c); }
    return load(place(c));
}

// Its bits, none beyond the edge.
fn walls(c: vec3i, edge: bool) -> u32 {
    let n = vec3i(p.n);
    if (!edge) { return kind[place(c)]; }
    if (WRAP) { return kind[place((c + n) % n)]; }
    if (any(c < vec3i(0)) || any(c >= n)) { return 0u; }
    return kind[place(c)];
}

fn mirrored(bits: u32, side: u32, deep: u32) -> Air {
    let k = 13u * ((bits >> 7u) + countOneBits(bits & ((1u << side) - 1u))) + 5u * deep;
    return Air(vec4f(behind[k], behind[k + 1u], behind[k + 2u], behind[k + 3u]), behind[k + 4u]);
}

fn row(axis: u32, i: i32) -> u32 { return 3u * u32(clamp(i, 0, i32(p.n[axis]) - 1)) + 3u * select(select(p.n.x + p.n.y, p.n.x, axis == 1u), 0u, axis == 0u); }
