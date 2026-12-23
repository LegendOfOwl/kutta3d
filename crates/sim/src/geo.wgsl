// Signed distance of every cell to the nearest part, in cells, packed with the
// part id. One dispatch per part covers the part's bounding box. The top bit marks
// surroundings of a sharp, tapering edge (step.wgsl, edge_ahead).

struct Part {
    // Rows of the map from cell coordinates to the part's SDF sample coordinates.
    rx: vec4f,
    ry: vec4f,
    rz: vec4f,
    dims: vec3u,
    offset: u32,
    lo: vec3u,
    id: u32,
    hi: vec3u,     // one past the last cell of the bounding box
    band: f32,     // distance in cells that a stored +-1 stands for
    n: vec3u,
}

@group(0) @binding(0) var<uniform> P: Part;
@group(0) @binding(1) var<storage, read_write> geo: array<u32>;
@group(0) @binding(2) var<storage, read> atlas: array<u32>;

const FAR = 8.0;
// How far, in cells, an edge may taper before it counts as a thin body. This much
// of a sharp trailing edge may fall between the cell centres.
const TAPER = 4.0;
// Depth there up to which it is a tail and not a corner: a wedge of about 45 degrees.
const TAIL = 1.5;

@compute @workgroup_size(8, 8, 4)
fn clear(@builtin(global_invocation_id) id: vec3u) {
    if any(id >= P.n) { return; }
    geo[id.x + P.n.x * (id.y + P.n.y * id.z)] = pack2x16float(vec2f(FAR, 0.0));
}

fn sample_at(x: u32, y: u32, z: u32) -> f32 {
    let i = P.offset + x + P.dims.x * (y + P.dims.y * z);
    let v = unpack2x16snorm(atlas[i >> 1u]);
    return select(v.x, v.y, (i & 1u) == 1u);
}

// Trilinear distance at sample coordinates, in units of the band.
fn sdf(at: vec3f) -> f32 {
    let t = clamp(at, vec3f(0.0), vec3f(P.dims - 1u));
    let b = min(vec3u(t), P.dims - 2u);
    let f = t - vec3f(b);
    let y0 = mix(mix(sample_at(b.x, b.y, b.z), sample_at(b.x + 1u, b.y, b.z), f.x),
                 mix(sample_at(b.x, b.y + 1u, b.z), sample_at(b.x + 1u, b.y + 1u, b.z), f.x), f.y);
    let y1 = mix(mix(sample_at(b.x, b.y, b.z + 1u), sample_at(b.x + 1u, b.y, b.z + 1u), f.x),
                 mix(sample_at(b.x, b.y + 1u, b.z + 1u), sample_at(b.x + 1u, b.y + 1u, b.z + 1u), f.x), f.y);
    return mix(y0, y1, f.z);
}

// Unit normal from differences over 2 h samples.
fn normal(t: vec3f, h: f32) -> vec3f {
    let g = vec3f(
        sdf(t + vec3f(h, 0.0, 0.0)) - sdf(t - vec3f(h, 0.0, 0.0)),
        sdf(t + vec3f(0.0, h, 0.0)) - sdf(t - vec3f(0.0, h, 0.0)),
        sdf(t + vec3f(0.0, 0.0, h)) - sdf(t - vec3f(0.0, 0.0, h)));
    return g / max(length(g), 1e-9);
}

// Distance in cells; where the stored band ends inside a body, all we know is "deep".
fn depth(t: vec3f) -> f32 {
    let v = sdf(t);
    return select(v * P.band, -FAR, v < -0.98);
}

// Deepest distance at t and up to a cell under the surface point nearest to t.
fn depth_near(t: vec3f, cell: f32) -> f32 {
    let phi = depth(t);
    let n = normal(t, 0.25 * cell) * cell;
    return min(phi, min(depth(t - n * (phi + 0.5)), min(depth(t - n * (phi + 0.75)), depth(t - n * (phi + 1.0)))));
}

// Bodies thinner than a cell, such as plates, would fall between the cell centres
// and leave a random pattern of holes. x: how much to inflate the body here so that
// it is at least one cell thick; y: 1 at an edge that tapers.
//
// Tapering edges are left alone: inflating rounds them, and flow that slips turns
// around a round trailing edge as it likes, so that lift jumped with every small
// move. A tail that is a few cells short costs far less.
fn thicken(t: vec3f, phi: f32) -> vec2f {
    let cell = length(P.rx.xyz); // samples per cell (the map is a similarity)
    let n = normal(t, 0.25 * cell);
    // Walk a cell into the body; the deepest point is half its thickness.
    var low = phi;
    var m = t;
    for (var k = 0; k <= 8; k++) {
        let q = t - n * (phi + 0.125 * f32(k)) * cell;
        let v = depth(q);
        if v < low { low = v; m = q; }
    }
    if low <= -1.0 { return vec2f(0.0); }
    let own = low;
    // Is it thicker nearby? Look along the edge's own axis, which the distance a few
    // cells around the surface point gives, and along the surface in all directions.
    let s = t - n * phi * cell;
    low = min(low, depth_near(s - normal(s, 0.5 * TAPER * cell) * TAPER * cell, cell));
    let a = normalize(cross(n, select(vec3f(1.0, 0.0, 0.0), vec3f(0.0, 1.0, 0.0), abs(n.x) > 0.7)));
    let b = cross(n, a);
    for (var k = 0; k < 8 && low > -1.0; k++) {
        let w = 0.7853982 * f32(k);
        low = min(low, depth_near(m + (a * cos(w) + b * sin(w)) * TAPER * cell, cell));
    }
    return vec2f(clamp(0.5 + low, 0.0, 0.5), f32(low <= -0.4 && low <= own - 0.25 && low > -TAIL));
}

@compute @workgroup_size(4, 4, 4)
fn part(@builtin(global_invocation_id) id: vec3u) {
    let p = P.lo + id;
    if any(p >= P.hi) { return; }
    let h = vec4f(vec3f(p), 1.0);
    let t = vec3f(dot(P.rx, h), dot(P.ry, h), dot(P.rz, h));
    if any(t < vec3f(0.0)) || any(t > vec3f(P.dims - 1u)) { return; }
    let s = sdf(t);
    if s >= 0.999 { return; } // the band ends here; the true distance is unknown but far
    var phi = clamp(s * P.band, -FAR, FAR);
    var tail = 0u;
    if abs(phi) < 2.5 {
        let k = thicken(t, phi);
        phi -= k.x;
        tail = u32(k.y);
    }
    let c = p.x + P.n.x * (p.y + P.n.y * p.z);
    if phi < unpack2x16float(geo[c]).x {
        geo[c] = (pack2x16float(vec2f(phi, 0.0)) & 0xffffu) | (P.id << 16u) | (tail << 31u);
    }
}
