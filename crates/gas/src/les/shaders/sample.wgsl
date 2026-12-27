// The flow on even cells, for whoever draws it. The cells of the solver change their widths, so every even cell has its place among them
// worked out beforehand, axis by axis. Cells in the body have no flow and are left out of every mean.

struct Grid {
    // Even cells, and those of the solver.
    n: vec3u,
    // The wind over the speed of sound of the air ahead.
    mach: f32,
    cells: vec3u,
    // One over the width of an even cell, times the unit of length of the rotation.
    turn: f32,
}

@group(0) @binding(0) var<uniform> grid: Grid;
@group(0) @binding(1) var<storage, read> state: array<f32>;
@group(0) @binding(2) var<storage, read> kind: array<u32>;
// Per even cell along x, then y, then z: the lower one of the two centres around it, and the bits of its share of the way to the next.
@group(0) @binding(3) var<storage, read> places: array<vec2u>;
// Distance to the body in even cells in the low half, as `Fields::geo` in k3d-render.
@group(0) @binding(4) var<storage, read> geo: array<u32>;
// Velocity over that of the wind, pressure coefficient.
@group(0) @binding(5) var field: texture_storage_3d<rgba16float, write>;
@group(0) @binding(6) var field_t: texture_3d<f32>;
// Rotation and lost pressure, or how strong a shock is, 0 to 1.
@group(0) @binding(7) var told: texture_storage_3d<rgba16float, write>;

const G = 1.4;
const SOLID = 0xffffffffu;

fn place(c: vec3u) -> u32 { return c.y + grid.cells.y * (c.z + grid.cells.z * c.x); }
fn is_wall(id: vec3u) -> bool { return unpack2x16float(geo[id.x + grid.n.x * (id.y + grid.n.y * id.z)]).x <= 0.0; }

struct Around { low: vec3u, share: vec3f }
fn around(id: vec3u) -> Around {
    let a = places[id.x];
    let b = places[grid.n.x + id.y];
    let c = places[grid.n.x + grid.n.y + id.z];
    return Around(vec3u(a.x, b.x, c.x), bitcast<vec3f>(vec3u(a.y, b.y, c.y)));
}
fn corner(k: u32) -> vec3u { return vec3u(k & 1u, (k >> 1u) & 1u, k >> 2u); }
fn weight(share: vec3f, o: vec3u) -> f32 {
    let w = select(1.0 - share, share, o == vec3u(1u));
    return w.x * w.y * w.z;
}

fn air(i: u32) -> vec4f {
    let k = 5u * i;
    let r = max(state[k], 1e-4);
    let v = vec3f(state[k + 1u], state[k + 2u], state[k + 3u]) / r;
    let p = (G - 1.0) * (state[k + 4u] - 0.5 * r * dot(v, v));
    return vec4f(v / grid.mach, (p - 1.0 / G) / (0.5 * grid.mach * grid.mach));
}

@compute @workgroup_size(8, 8, 4)
fn sample_field(@builtin(global_invocation_id) id: vec3u) {
    if any(id >= grid.n) { return; }
    if is_wall(id) { textureStore(field, id, vec4f(0.0)); return; }
    let a = around(id);
    var sum = vec4f(0.0);
    var all = 0.0;
    for (var k = 0u; k < 8u; k++) {
        let i = place(a.low + corner(k));
        if kind[i] == SOLID { continue; }
        let w = weight(a.share, corner(k)) + 1e-4;
        sum += w * air(i);
        all += w;
    }
    if all < 0.02 {
        // Among cells of the body, where that has a thinner skin here than there: the nearest that are free.
        for (var k = 0; k < 125; k++) {
            let o = vec3i(k % 5, k / 5 % 5, k / 25) - 2;
            let c = clamp(vec3i(a.low) + o, vec3i(0), vec3i(grid.cells) - 1);
            let i = place(vec3u(c));
            if kind[i] == SOLID { continue; }
            let away = vec3f(o) - a.share;
            let w = 1.0 / pow(dot(away, away) + 0.1, 3.0);
            sum += w * air(i);
            all += w;
        }
    }
    textureStore(field, id, sum / max(all, 1e-9));
}

fn density(c: vec3i, own: f32) -> f32 {
    let i = place(vec3u(clamp(c, vec3i(0), vec3i(grid.cells) - 1)));
    return select(state[5u * i], own, kind[i] == SOLID);
}
fn speed(c: vec3i, axis: u32, own: f32) -> f32 {
    let i = place(vec3u(clamp(c, vec3i(0), vec3i(grid.cells) - 1)));
    return select(state[5u * i + 1u + axis] / max(state[5u * i], 1e-4), own, kind[i] == SOLID);
}

// Change of the density from cell to cell, over the density. A shock is a few cells thick whatever their width, so this shows it alike
// everywhere. Negative where the air spreads out.
fn squeeze(c: vec3i, i: u32) -> f32 {
    let r = state[5u * i];
    var slope = vec3f(0.0);
    var apart = 0.0;
    for (var a = 0u; a < 3u; a++) {
        let o = vec3i(vec3u(0u, 1u, 2u) == vec3u(a));
        slope[a] = 0.5 * (density(c + o, r) - density(c - o, r));
        let u = state[5u * i + 1u + a] / max(r, 1e-4);
        apart += speed(c + o, a, u) - speed(c - o, a, u);
    }
    return select(1.0, -1.0, apart > 0.0) * length(slope) / max(r, 1e-4);
}

fn field_at(c: vec3i) -> vec3f { return textureLoad(field_t, clamp(c, vec3i(0), vec3i(grid.n) - 1), 0).xyz; }

// Air that has lost pressure for good, by shocks a little and by eddies a lot: the wake. 0 to 1, from the entropy over that of the wind.
fn lost(i: u32) -> f32 {
    let k = 5u * i;
    let r = max(state[k], 1e-4);
    let v = vec3f(state[k + 1u], state[k + 2u], state[k + 3u]) / r;
    let p = max((G - 1.0) * (state[k + 4u] - 0.5 * r * dot(v, v)), 1e-4);
    // Friction heats the air as far as stopping does, so the faster the wind, the more is much.
    let most = G * log(1.0 + 0.5 * (G - 1.0) * grid.mach * grid.mach);
    return smoothstep(0.17, 1.10, (log(G * p) - G * log(r)) / most);
}

@compute @workgroup_size(8, 8, 4)
fn sample_rotation(@builtin(global_invocation_id) id: vec3u) {
    if any(id >= grid.n) { return; }
    if is_wall(id) { textureStore(told, id, vec4f(0.0)); return; }
    let c = vec3i(id);
    let x = field_at(c + vec3i(1, 0, 0)) - field_at(c - vec3i(1, 0, 0));
    let y = field_at(c + vec3i(0, 1, 0)) - field_at(c - vec3i(0, 1, 0));
    let z = field_at(c + vec3i(0, 0, 1)) - field_at(c - vec3i(0, 0, 1));
    let a = around(id);
    var sum = 0.0;
    var all = 0.0;
    for (var k = 0u; k < 8u; k++) {
        let i = place(a.low + corner(k));
        if kind[i] == SOLID { continue; }
        let w = weight(a.share, corner(k)) + 1e-4;
        sum += w * lost(i);
        all += w;
    }
    textureStore(told, id, vec4f(0.5 * grid.turn * vec3f(y.z - z.y, z.x - x.z, x.y - y.x), sum / max(all, 1e-9)));
}

// Usually wider cells than those of the flow, and no walls: cells in the body have no shocks anyway.
@compute @workgroup_size(8, 8, 4)
fn sample_shocks(@builtin(global_invocation_id) id: vec3u) {
    if any(id >= grid.n) { return; }
    let a = around(id);
    var sum = 0.0;
    var all = 0.0;
    for (var k = 0u; k < 8u; k++) {
        let c = a.low + corner(k);
        let i = place(c);
        if kind[i] == SOLID { continue; }
        let w = weight(a.share, corner(k)) + 1e-4;
        sum += w * squeeze(vec3i(c), i);
        all += w;
    }
    // A sixth from one cell to the next is as strong as it gets; weak ones are lifted, or the eye would miss them.
    let strength = pow(clamp(6.0 * sum / max(all, 1e-9), 0.0, 1.0), 0.6);
    textureStore(told, id, vec4f(strength, 0.0, 0.0, 0.0));
}

// A shock is about as thin as these cells, and where it leans against them they would show it as stairs: every cell gets something of its
// neighbours, 1 2 1 along each axis.
@compute @workgroup_size(8, 8, 4)
fn soften(@builtin(global_invocation_id) id: vec3u) {
    if any(id >= grid.n) { return; }
    var sum = 0.0;
    for (var k = 0; k < 27; k++) {
        let o = vec3i(k % 3, k / 3 % 3, k / 9) - 1;
        let w = 2 - abs(o);
        sum += f32(w.x * w.y * w.z) * field_at(vec3i(id) + o).x;
    }
    textureStore(told, id, vec4f(sum / 64.0, 0.0, 0.0, 0.0));
}
