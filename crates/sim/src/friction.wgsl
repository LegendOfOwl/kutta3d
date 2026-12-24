// Skin friction: the shear that the wall law, or the laminar layer, of step.wgsl assumes in
// every wall cell. This pass only reads the flow. Friction is not taken from the momentum
// that the walls exchange, because at thin noses most of that is numerical viscosity.

struct Walls { // the first members of `Params` in step.wgsl
    u: f32,
    tau: f32,
    smag: f32,
    sponge: f32,
    centre: vec3f,
    arm: f32,
    nu: f32,
    wall_model: f32,
    gusts: f32,
    csm: f32,
    unit: f32, // of the speeds in the texture, and of what comes out
    pad0: f32,
    pad1: f32,
    pad2: f32,
    walls: array<vec4f, 96>,
}
struct Params {
    n: vec3i,
    blend: f32, // weight of this batch in the running mean
    flags: u32, // 1: mirror plane at z = 0, 2: ground, 4: the bodies moved, 8: keep the field
}

@group(0) @binding(0) var<uniform> P: Params;
@group(0) @binding(1) var<uniform> W: Walls;
@group(0) @binding(2) var<storage, read> geo: array<u32>;
@group(0) @binding(3) var macro_in: texture_3d<f32>;
@group(0) @binding(4) var<storage, read> layer: array<u32>;
// Shear over the dynamic pressure of the wind as a vector (three f16), and its weight in
// a mean over neighbours, 0 off the walls. There is one in all cells within BAND, not only in
// those that touch the wall: the law depends on the height of the cell above the wall, so a
// single layer of cells shows the steps of the grid. The weight ends smoothly at both ends.
@group(0) @binding(5) var<storage, read_write> shear: array<vec2u>;
@group(0) @binding(6) var<storage, read_write> sums: array<atomic<i32>>; // force per part

const BAND = 1.75; // as in step.wgsl, like Q_MIN and U_WALL_MAX
const Q_MIN = 0.05;
const U_WALL_MAX = 0.12;
const FIX = 33554432.0;

fn at(q: vec3i) -> u32 {
    let r = clamp(q, vec3i(0), P.n - 1);
    return u32(r.x + P.n.x * (r.y + P.n.y * r.z));
}
fn phi(q: vec3i) -> f32 { return unpack2x16float(geo[at(q)]).x; }

// Friction velocity squared at speed s and distance y; see wall_slip and laminar_slip.
fn wall_shear(s: f32, y: f32, c: u32) -> f32 {
    if W.wall_model == 2.0 {
        let k = unpack2x16float(layer[c]).x;
        // Behind a laminar separation there is no layer to go by; the turbulent law, which
        // is plain shear at low speeds, stands in.
        if k == 0.0 { return W.nu * s / y; } // before the first pass of layer.wgsl
        if k > 0.0 { return W.nu * s * max(0.22 / sqrt(W.nu * k), 1.0 / y); }
    }
    if s * y > 139.6 * W.nu { return pow(s / 8.3, 1.75) * pow(W.nu / y, 0.25); }
    return W.nu * s / y;
}

@compute @workgroup_size(64, 1, 1)
fn main(@builtin(global_invocation_id) id: vec3u) {
    let p = vec3i(id);
    if any(p >= P.n) { return; }
    let c = at(p);
    let g = geo[c];
    let f = unpack2x16float(g).x;
    if f < 0.0 || f >= BAND {
        // Clean up behind a moving body.
        if (P.flags & 12u) == 12u { shear[c] = vec2u(0u); }
        return;
    }
    // Area of the wall in this cell as a vector: every link that ends in the body carries 6 w
    // of it, so that the sum over a closed surface is exact.
    var area = vec3f(0.0);
    for (var i = 0; i < 27; i++) {
        let d = vec3i(i % 3, i / 3 % 3, i / 9) - 1;
        let l = dot(d, d);
        if l == 0 || l == 3 { continue; }
        let q = p - d;
        if ((P.flags & 2u) != 0u && q.y < 0) || phi(q) >= 0.0 { continue; }
        area += vec3f(d) * select(1.0 / 6.0, 1.0 / 3.0, l == 1);
    }
    let grad = vec3f(phi(p + vec3i(1, 0, 0)) - phi(p - vec3i(1, 0, 0)),
                     phi(p + vec3i(0, 1, 0)) - phi(p - vec3i(0, 1, 0)),
                     phi(p + vec3i(0, 0, 1)) - phi(p - vec3i(0, 0, 1)));
    let l = length(grad);
    var normal = vec3f(0.0); // none between two walls
    if l >= 0.2 { normal = grad / l; }
    let part = (g >> 16u) & 0x7fffu;
    let foot = vec4f(vec3f(p) - normal * f, 1.0);
    var uw = vec3f(dot(W.walls[part * 3u], foot), dot(W.walls[part * 3u + 1u], foot), dot(W.walls[part * 3u + 2u], foot));
    uw *= min(length(uw), U_WALL_MAX) / max(length(uw), 1e-12);
    let m = textureLoad(macro_in, p, 0);
    let v = m.xyz * W.unit - uw;
    let ut = v - normal * dot(v, normal);
    let s = length(ut);
    let rho = 1.0 + m.w * 1.5 * W.unit * W.unit;
    let tau = ut / max(s, 1e-9) * (rho * wall_shear(s, max(f, Q_MIN), c) / (0.5 * W.unit * W.unit));
    let size = select(max(dot(area, normal), 0.0), length(area), l < 0.2);
    let push = vec3i(round(clamp(tau * size, vec3f(-60.0), vec3f(60.0)) * (0.5 * W.unit * W.unit * FIX)));
    atomicAdd(&sums[part * 3u], push.x);
    atomicAdd(&sums[part * 3u + 1u], push.y);
    atomicAdd(&sums[part * 3u + 2u], push.z);
    if (P.flags & 8u) == 0u { return; }
    let old = shear[c];
    let zw = unpack2x16float(old.y);
    let mean = mix(vec3f(unpack2x16float(old.x), zw.x), tau, select(P.blend, 1.0, zw.y == 0.0));
    shear[c] = vec2u(pack2x16float(mean.xy), pack2x16float(vec2f(mean.z, max(smoothstep(0.0, 0.6, f) * (1.0 - smoothstep(1.1, BAND, f)), 1e-4))));
}
