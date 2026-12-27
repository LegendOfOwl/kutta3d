// Sums for means around the axis: velocity along, away from and around it, pressure, their squares, along times away, density.
@compute @workgroup_size(8, 4, 4)
fn add_up(@builtin(global_invocation_id) id: vec3u) {
    let c = vec3i(id.zxy);
    if (any(vec3u(c) >= p.n)) { return; }
    let i = place(c);
    let w = load(i);
    let o = vec2f(rows[row(1u, c.y) + 2u].w, rows[row(2u, c.z) + 2u].w) - p.axis;
    let e = o / max(length(o), 1e-9);
    let v = vec3f(w.a.y, dot(w.a.zw, e), dot(w.a.zw, vec2f(-e.y, e.x)));
    let k = 9u * i;
    total[k] += v.x;
    total[k + 1u] += v.y;
    total[k + 2u] += v.z;
    total[k + 3u] += w.p;
    total[k + 4u] += v.x * v.x;
    total[k + 5u] += v.y * v.y;
    total[k + 6u] += v.z * v.z;
    total[k + 7u] += v.x * v.y;
    total[k + 8u] += w.a.x;
}
