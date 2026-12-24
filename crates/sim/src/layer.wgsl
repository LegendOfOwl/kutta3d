// The laminar boundary layer along the walls, for bodies on which it is far thinner than a
// cell. Thwaites (1949): with U the speed at the edge of the layer and theta its momentum
// thickness, K = theta^2 / nu follows from  K U^6 = 0.45 integral U^5 ds  along the wall, and
// the layer separates where  lambda = K dU/ds  falls below -0.09. The integral is carried
// from wall cell to wall cell along the flow, one cell per batch; U comes from the pressure.
// The walls count as resting. Lattice units throughout.

struct Params {
    n: vec3u,
    u: f32, // speed of the wind
    unit: f32, // of the speeds in the texture
    pad0: f32,
    pad1: f32,
    pad2: f32,
}

@group(0) @binding(0) var<uniform> P: Params;
@group(0) @binding(1) var<storage, read> geo: array<u32>;
@group(0) @binding(2) var macro_in: texture_3d<f32>;
@group(0) @binding(3) var<storage, read> before: array<u32>;
@group(0) @binding(4) var<storage, read_write> after: array<u32>;

const BAND = 1.75; // wall cells, as in step.wgsl
const SEPARATED = -1.0; // in place of K
const SLOW = 0.2; // edge speed over that of the wind, 4 % of the dynamic pressure
const LONGEST = 6e4; // of K, within the range of f16

fn at(q: vec3i) -> u32 {
    let r = vec3u(clamp(q, vec3i(0), vec3i(P.n) - 1));
    return r.x + P.n.x * (r.y + P.n.y * r.z);
}

fn phi(q: vec3i) -> f32 { return unpack2x16float(geo[at(q)]).x; }

// Speed at the edge of the layer by Bernoulli.
fn edge_speed(q: vec3i) -> f32 {
    let cp = textureLoad(macro_in, clamp(q, vec3i(0), vec3i(P.n) - 1), 0).w;
    let wind = P.u / P.unit;
    return P.unit * sqrt(clamp(wind * wind - cp, 1e-4, 9.0));
}

@compute @workgroup_size(8, 8, 4)
fn main(@builtin(global_invocation_id) id: vec3u) {
    if any(id >= P.n) { return; }
    let p = vec3i(id);
    let c = at(p);
    let f = phi(p);
    if f < 0.0 || f >= BAND { after[c] = 0u; return; }
    let grad = vec3f(phi(p + vec3i(1, 0, 0)) - phi(p - vec3i(1, 0, 0)),
                     phi(p + vec3i(0, 1, 0)) - phi(p - vec3i(0, 1, 0)),
                     phi(p + vec3i(0, 0, 1)) - phi(p - vec3i(0, 0, 1)));
    let n = grad / max(length(grad), 1e-6);
    let u = textureLoad(macro_in, p, 0).xyz;
    let ut = u - n * dot(u, n);
    let speed = length(ut);
    let e = ut / max(speed, 1e-6);
    // `before` also holds the edge speed averaged over the wall cells around each one: the
    // pressure differs from cell to cell by how deep each sits under the staircase. Its slope
    // is that of the best line through the neighbours.
    var weight = 0.0;
    var ds = 0.0;
    var k_up = 0.0;
    var u_up = 0.0;
    var gone = 0.0;
    var mean = 0.0;
    var count = 0.0;
    var moment = 0.0;
    var spread = 0.0;
    let here = unpack2x16float(before[c]).y;
    for (var i = 0; i < 27; i++) {
        let d = vec3i(i % 3, i / 3 % 3, i / 9) - 1;
        let q = p + d;
        let g = phi(q);
        if g < 0.0 || g >= BAND { continue; }
        mean += edge_speed(q);
        count += 1.0;
        let l = unpack2x16float(before[at(q)]);
        let along = dot(vec3f(d), e);
        moment += along * (l.y - here);
        spread += along * along;
        // The cells that the flow comes from, those straight upstream first. Flow that runs
        // the other way does not come here: a stagnation or separation line lies between.
        if along > -0.3 || dot(textureLoad(macro_in, q, 0).xyz, e) <= 0.0 { continue; }
        let a = along * along / dot(vec3f(d), vec3f(d));
        let w = a * a;
        weight += w;
        ds -= w * along;
        u_up += w * l.y;
        if l.x < 0.0 { gone += w; } else { k_up += w * l.x; }
    }
    mean = max(mean / count, 1e-3 * P.u);
    var k = LONGEST;
    if here == 0.0 {
        k = 0.0; // first pass: no speeds yet
    } else if weight == 0.0 || here < SLOW * P.u {
        // Around a stagnation point a new layer starts: U = a s and K = 0.075 / a. The slope
        // of so small a speed is all noise.
        k = min(0.075 / here, LONGEST);
    } else if gone > 0.5 * weight {
        k = SEPARATED;
    } else {
        ds /= weight;
        let r = u_up / weight / here;
        k = min(k_up / (weight - gone) * pow(r, 6.0) + 0.225 * (pow(r, 5.0) + 1.0) * ds / here, LONGEST);
        if k * moment / spread < -0.09 { k = SEPARATED; }
    }
    after[c] = pack2x16float(vec2f(k, mean));
}
