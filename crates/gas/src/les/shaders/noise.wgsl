// Eddies in the oncoming layer.

@compute @workgroup_size(1)
fn tick() { clock[0] += p.dt; }

// The oncoming layer with waves without divergence that travel through it.
@compute @workgroup_size(8, 8, 3)
fn blow(@builtin(global_invocation_id) id: vec3u) {
    if (any(id.xy >= p.n.yz)) { return; }
    let i = id.x + p.n.y * id.y;
    let q = profile[i];
    var v = p.wind * q.y;
    if (q.z * p.noise > 0.0) {
        let o = vec3f(p.before - p.apart * f32(id.z), rows[row(1u, i32(id.x)) + 2u].w, rows[row(2u, i32(id.y)) + 2u].w);
        var eddy = vec3f(0.0);
        for (var k = 0u; k < arrayLength(&waves); k += 2u) {
            let w = waves[k];
            eddy += waves[k + 1u].xyz * cos(dot(w.xyz, o) + w.w - waves[k + 1u].w * clock[0]);
        }
        v += p.noise * q.z * length(p.wind) * eddy;
    }
    inflow[i + p.n.y * p.n.z * id.z] = vec4f(q.x, v);
}
