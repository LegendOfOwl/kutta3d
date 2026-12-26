// Air without friction faster than sound: the Euler equations on square cells, in two directions or around an axis.
// State: density, momentum, energy per volume, over density and speed of sound of the air ahead.

struct Params {
    n: vec2u,
    dx: f32,
    dt: f32,
    mach: f32,
    // Share of the state at the start of the step, for the two stages.
    keep: f32,
    // 1: around the axis y = 0.
    round: f32,
    // 1: the flow below y = 0 mirrors the one above. 0: it is open there.
    mirror: u32,
}

@group(0) @binding(0) var<uniform> p: Params;
@group(0) @binding(1) var<storage, read> distance_: array<f32>;
@group(0) @binding(2) var<storage, read> src: array<vec4f>;
@group(0) @binding(3) var<storage, read_write> shock: array<f32>;
@group(0) @binding(4) var<storage, read> start: array<vec4f>;
@group(0) @binding(5) var<storage, read_write> dst: array<vec4f>;

const G = 1.4;
// Where the pressure of two neighbours differs by more, the flux that smears a little more takes over.
const STRONG = 1.8;

fn place(c: vec2i) -> u32 {
    let k = vec2u(clamp(c, vec2i(0), vec2i(p.n) - 1));
    return k.x + p.n.x * k.y;
}

// To the skin, in cells, negative inside the body.
fn depth(c: vec2i) -> f32 { return distance_[place(c)]; }

fn normal(c: vec2i) -> vec2f {
    let d = vec2f(depth(c + vec2i(1, 0)) - depth(c - vec2i(1, 0)), depth(c + vec2i(0, 1)) - depth(c - vec2i(0, 1)));
    return d / max(length(d), 1e-6);
}

fn primitive(u: vec4f) -> vec4f {
    let r = max(u.x, 1e-3);
    let v = u.yz / r;
    return vec4f(r, v, max((G - 1.0) * (u.w - 0.5 * r * dot(v, v)), 1e-3));
}

// Density, velocity and pressure as if there were no body.
fn open(c: vec2i) -> vec4f {
    if (c.x < 0) { return vec4f(1.0, p.mach, 0.0, 1.0 / G); }
    return primitive(src[place(c)]);
}

// Inside the body the mirror image of the flow outside, so that nothing passes the skin.
fn solid(c: vec2i) -> vec4f {
    let d = depth(c);
    if (d >= 0.0 || c.x < 0) { return open(c); }
    let n = normal(c);
    let image = vec2f(c) - 2.0 * d * n;
    let k = vec2i(floor(image));
    let t = image - floor(image);
    var sum = vec4f(0.0);
    var weight = 0.0;
    for (var i = 0; i < 4; i++) {
        let o = vec2i(i & 1, i >> 1);
        if (depth(k + o) < 0.0) { continue; }
        let w = mix(1.0 - t.x, t.x, f32(o.x)) * mix(1.0 - t.y, t.y, f32(o.y));
        sum += w * open(k + o);
        weight += w;
    }
    if (weight < 1e-4) { return vec4f(1.0, 0.0, 0.0, 1.0 / G); }
    let w = sum / weight;
    return vec4f(w.x, w.yz - 2.0 * dot(w.yz, n) * n, w.w);
}

fn state(c: vec2i) -> vec4f {
    if (c.y >= 0 || p.mirror == 0u) { return solid(c); }
    let w = solid(vec2i(c.x, -1 - c.y));
    return vec4f(w.x, w.y, -w.z, w.w);
}

// The limiter of van Albada, for every quantity.
fn slope(a: vec4f, b: vec4f) -> vec4f {
    let e = 1e-6;
    return select(vec4f(0.0), (a * (b * b + e) + b * (a * a + e)) / (a * a + b * b + 2.0 * e), a * b > vec4f(0.0));
}

// Flux through a face between two states whose velocity across it stands first: Toro, Spruce and Speares (HLLC), or
// Harten, Lax and van Leer (HLL) at strong shocks, where the sharper one can make a shock along the cells buckle.
fn flux(l: vec4f, r: vec4f, strong: bool) -> vec4f {
    let al = sqrt(G * l.w / l.x);
    let ar = sqrt(G * r.w / r.x);
    let sl = min(l.y - al, r.y - ar);
    let sr = max(l.y + al, r.y + ar);
    let el = l.w / (G - 1.0) + 0.5 * l.x * dot(l.yz, l.yz);
    let er = r.w / (G - 1.0) + 0.5 * r.x * dot(r.yz, r.yz);
    let ul = vec4f(l.x, l.x * l.y, l.x * l.z, el);
    let ur = vec4f(r.x, r.x * r.y, r.x * r.z, er);
    let fl = vec4f(ul.y, ul.y * l.y + l.w, ul.y * l.z, l.y * (el + l.w));
    let fr = vec4f(ur.y, ur.y * r.y + r.w, ur.y * r.z, r.y * (er + r.w));
    if (sl >= 0.0) { return fl; }
    if (sr <= 0.0) { return fr; }
    if (strong) { return (sr * fl - sl * fr + sl * sr * (ur - ul)) / (sr - sl); }
    let ml = l.x * (sl - l.y);
    let mr = r.x * (sr - r.y);
    let s = (r.w - l.w + l.y * ml - r.y * mr) / (ml - mr);
    if (s >= 0.0) {
        let k = ml / (sl - s);
        return fl + sl * (k * vec4f(1.0, s, l.z, el / l.x + (s - l.y) * (s + l.w / ml)) - ul);
    }
    let k = mr / (sr - s);
    return fr + sr * (k * vec4f(1.0, s, r.z, er / r.x + (s - r.y) * (s + r.w / mr)) - ur);
}

fn turn(w: vec4f) -> vec4f { return vec4f(w.x, w.z, w.y, w.w); }

// The largest ratio of the pressures around a cell. Both sides of a face read the same two numbers, so what leaves one
// cell enters the other.
@compute @workgroup_size(8, 8)
fn find_shocks(@builtin(global_invocation_id) id: vec3u) {
    if (any(id.xy >= p.n)) { return; }
    let c = vec2i(id.xy);
    var low = 1e9;
    var high = 0.0;
    if (depth(c) >= 0.0) {
        for (var i = 0; i < 5; i++) {
            let q = state(c + array(vec2i(0, 0), vec2i(1, 0), vec2i(-1, 0), vec2i(0, 1), vec2i(0, -1))[i]).w;
            low = min(low, q);
            high = max(high, q);
        }
    }
    shock[place(c)] = high / low;
}

fn strong(a: vec2i, b: vec2i) -> bool { return max(shock[place(a)], shock[place(b)]) > STRONG; }

@compute @workgroup_size(8, 8)
fn advance(@builtin(global_invocation_id) id: vec3u) {
    if (any(id.xy >= p.n)) { return; }
    let c = vec2i(id.xy);
    let i = place(c);
    if (depth(c) < 0.0) {
        dst[i] = vec4f(1.0, 0.0, 0.0, 1.0 / G / (G - 1.0));
        return;
    }
    let w = state(c);
    var out: array<vec4f, 4>;
    for (var k = 0; k < 2; k++) {
        let e = select(vec2i(0, 1), vec2i(1, 0), k == 0);
        var row: array<vec4f, 5>;
        for (var j = 0; j < 5; j++) {
            let q = state(c + (j - 2) * e);
            row[j] = select(turn(q), q, k == 0);
        }
        let before = 0.5 * slope(row[1] - row[0], row[2] - row[1]);
        let here = 0.5 * slope(row[2] - row[1], row[3] - row[2]);
        let after = 0.5 * slope(row[3] - row[2], row[4] - row[3]);
        out[2 * k] = flux(row[1] + before, row[2] - here, strong(c - e, c));
        out[2 * k + 1] = flux(row[2] + here, row[3] - after, strong(c, c + e));
    }
    // Around an axis the faces grow with the radius, and the pressure on the sides of the sector pushes outward.
    let radius = f32(c.y) + 0.5;
    let below = mix(1.0, (radius - 0.5) / radius, p.round);
    let above = mix(1.0, (radius + 0.5) / radius, p.round);
    var change = out[0] - out[1] + turn(out[2] * below - out[3] * above);
    change.z += p.round * w.w / radius;
    dst[i] = p.keep * start[i] + (1.0 - p.keep) * (src[i] + p.dt / p.dx * change);
}
