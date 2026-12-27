// One stage in time, and how long a step may be.

// The velocity along the axis first.
fn turn(w: Air, axis: u32) -> Air {
    if (axis == 0u) { return w; }
    if (axis == 1u) { return Air(w.a.xzwy, w.p); }
    return Air(w.a.xwyz, w.p);
}

fn back(w: Air, axis: u32) -> Air {
    if (axis == 0u) { return w; }
    if (axis == 1u) { return Air(w.a.xwyz, w.p); }
    return Air(w.a.xzwy, w.p);
}

fn sensed(c: vec3i, edge: bool) -> f32 {
    let n = vec3i(p.n);
    if (!edge) { return sense[place(c)]; }
    if (WRAP) { return sense[place((c + n) % n)]; }
    return sense[place(clamp(c, vec3i(0), n - 1))];
}

struct Three { a: Air, b: Air, c: Air }

// The next three cells on one side, or what stands for them behind a wall. Whoever looks past the same cell sees the same.
fn beside(c: vec3i, e: vec3i, side: u32, near: bool, edge: bool) -> Three {
    if (near) {
        let k = walls(c, edge);
        if (((k >> side) & 1u) != 0u) {
            let deep = mirrored(k, side, 1u);
            return Three(mirrored(k, side, 0u), deep, deep);
        }
        let k1 = walls(c + e, edge);
        if (((k1 >> side) & 1u) != 0u) { return Three(at(c + e, edge), mirrored(k1, side, 0u), mirrored(k1, side, 1u)); }
        let k2 = walls(c + 2 * e, edge);
        if (((k2 >> side) & 1u) != 0u) { return Three(at(c + e, edge), at(c + 2 * e, edge), mirrored(k2, side, 0u)); }
    }
    return Three(at(c + e, edge), at(c + 2 * e, edge), at(c + 3 * e, edge));
}

// Flux through the lower and the upper face of a cell, the velocity along the axis first.
fn through(c: vec3i, e: vec3i, axis: u32, edge: bool, w3: Air) -> array<Air, 2> {
    let own = kind[place(c)];
    let below = beside(c, -e, 2u * axis, own != 0u, edge);
    let above = beside(c, e, 2u * axis + 1u, own != 0u, edge);
    let w0 = turn(below.c, axis);
    let w1 = turn(below.b, axis);
    let w2 = turn(below.a, axis);
    let w4 = turn(above.a, axis);
    let w5 = turn(above.b, axis);
    let w6 = turn(above.c, axis);
    let s1 = sensed(c - 2 * e, edge);
    let s2 = sensed(c - e, edge);
    let s3 = sensed(c, edge);
    let s4 = sensed(c + e, edge);
    let s5 = sensed(c + 2 * e, edge);
    let i = c[axis];
    let before = row(axis, i - 1);
    let here = row(axis, i);
    let after = row(axis, i + 1);
    let middle = turn(w3, axis);
    let a = face(w0, w1, w2, middle, w4, w5, min(max(max(s1, s2), max(s3, s4)), 1.0), max(s2, s3) > 1.5,
        rows[before], rows[before + 1u].x, vec4f(rows[here + 1u].yzw, rows[here + 2u].x), rows[here + 2u].y);
    let b = face(w1, w2, middle, w4, w5, w6, min(max(max(s2, s3), max(s4, s5)), 1.0), max(s3, s4) > 1.5,
        rows[here], rows[here + 1u].x, vec4f(rows[after + 1u].yzw, rows[after + 2u].x), rows[after + 2u].y);
    return array(a, b);
}

// What the fluxes along one axis leave in the cell.
fn along(c: vec3i, e: vec3i, axis: u32, edge: bool, w: Air) -> Air {
    let f = through(c, e, axis, edge, w);
    let k = rows[row(axis, c[axis]) + 2u].z;
    return back(Air(k * (f[0].a - f[1].a), k * (f[0].p - f[1].p)), axis);
}

@compute @workgroup_size(8, 4, 4)
fn advance(@builtin(global_invocation_id) id: vec3u) {
    let c = vec3i(id.zxy);
    if (any(vec3u(c) >= p.n)) { return; }
    let i = place(c);
    if (kind[i] == SOLID) { return; }
    let edge = any(c < vec3i(3)) || any(c >= vec3i(p.n) - 3);
    let w = load(i);
    let x = along(c, vec3i(1, 0, 0), 0u, edge, w);
    let y = along(c, vec3i(0, 1, 0), 1u, edge, w);
    let z = along(c, vec3i(0, 0, 1), 2u, edge, w);
    let k = 5u * i;
    var u = vec4f(src[k], src[k + 1u], src[k + 2u], src[k + 3u]) + p.dt * (x.a + y.a + z.a);
    var energy = src[k + 4u] + p.dt * (x.p + y.p + z.p);
    // The wall stands still and takes no heat: friction changes the momentum, not the energy.
    if (p.viscosity > 0.0 && (kind[i] & 63u) != 0u) {
        let first = 13u * (kind[i] >> 7u) + 10u;
        for (var side = 0u; side < countOneBits(kind[i] & 63u); side++) {
            let b = first + 13u * side;
            u -= p.dt * vec4f(0.0, behind[b], behind[b + 1u], behind[b + 2u]);
        }
    }
    if (p.keep > 0.0) {
        u = mix(u, vec4f(dst[k], dst[k + 1u], dst[k + 2u], dst[k + 3u]), p.keep);
        energy = mix(energy, dst[k + 4u], p.keep);
    }
    let still = 0.5 * dot(u.yzw, u.yzw) / max(u.x, FLOOR);
    if (u.x < FLOOR || (G - 1.0) * (energy - still) < FLOOR) {
        atomicAdd(&tally[1], 1u);
        u.x = max(u.x, FLOOR);
        energy = max(energy, still + FLOOR / (G - 1.0));
    }
    dst[k] = u.x;
    dst[k + 1u] = u.y;
    dst[k + 2u] = u.z;
    dst[k + 3u] = u.w;
    dst[k + 4u] = energy;
}

var<workgroup> fastest: atomic<u32>;

// The most that a signal can cross in a unit of time, in cells, as the bits of a float: they sort like the numbers.
@compute @workgroup_size(8, 4, 4)
fn hurry(@builtin(global_invocation_id) id: vec3u, @builtin(local_invocation_index) l: u32) {
    let c = vec3i(id.zxy);
    if (all(vec3u(c) < p.n)) {
        let i = place(c);
        if (kind[i] != SOLID) {
            let w = load(i);
            let k = vec3f(rows[row(0u, c.x) + 2u].z, rows[row(1u, c.y) + 2u].z, rows[row(2u, c.z) + 2u].z);
            atomicMax(&fastest, bitcast<u32>(dot(abs(w.a.yzw) + sqrt(G * w.p / w.a.x), k)));
        }
    }
    workgroupBarrier();
    if (l == 0u) { atomicMax(&tally[2], atomicLoad(&fastest)); }
}
