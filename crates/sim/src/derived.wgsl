// Vorticity and Q-criterion from the macroscopic texture, for display.

struct Params { n: vec3i, scale: f32 /* ref_len in cells */, symmetric: u32 }

@group(0) @binding(0) var<uniform> P: Params;
@group(0) @binding(1) var<storage, read> geo: array<u32>;
@group(0) @binding(2) var macro_in: texture_3d<f32>;
@group(0) @binding(3) var derived_out: texture_storage_3d<rgba16float, write>;

fn vel(q: vec3i) -> vec3f {
    var r = clamp(q, vec3i(0), P.n - 1);
    var u = textureLoad(macro_in, r, 0).xyz;
    if P.symmetric != 0u && q.z < 0 { u.z = -u.z; }
    return u;
}

@compute @workgroup_size(8, 8, 4)
fn main(@builtin(global_invocation_id) id: vec3u) {
    let p = vec3i(id);
    if any(p >= P.n) { return; }
    let phi = unpack2x16float(geo[p.x + P.n.x * (p.y + P.n.y * p.z)]).x;
    var o = vec4f(0.0);
    // Differences across the wall layer would show the body itself as a vortex.
    if phi > 1.0 {
        let k = 0.5 * P.scale;
        let dx = (vel(p + vec3i(1, 0, 0)) - vel(p - vec3i(1, 0, 0))) * k;
        let dy = (vel(p + vec3i(0, 1, 0)) - vel(p - vec3i(0, 1, 0))) * k;
        let dz = (vel(p + vec3i(0, 0, 1)) - vel(p - vec3i(0, 0, 1))) * k;
        let w = vec3f(dy.z - dz.y, dz.x - dx.z, dx.y - dy.x);
        // Q = (|rotation|^2 - |strain|^2) / 2 = -tr(grad u ^2) / 2.
        let q = -0.5 * (dx.x * dx.x + dy.y * dy.y + dz.z * dz.z) - dy.x * dx.y - dz.x * dx.z - dz.y * dy.z;
        o = vec4f(w, q);
    }
    textureStore(derived_out, p, clamp(o, vec4f(-6e4), vec4f(6e4)));
}
