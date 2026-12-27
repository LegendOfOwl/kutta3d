// What the air loses at the walls and the edges.

// Mass that leaves every cell now through its walls, and through the edges of all cells: two numbers per cell, over the time.
@compute @workgroup_size(8, 4, 4)
fn gauge(@builtin(global_invocation_id) id: vec3u) {
    let c = vec3i(id.zxy);
    if (any(vec3u(c) >= p.n)) { return; }
    let i = place(c);
    var lost = vec2f(0.0);
    if (kind[i] != SOLID) {
        let edge = any(c < vec3i(3)) || any(c >= vec3i(p.n) - 3);
        let narrow = vec3f(rows[row(0u, c.x) + 2u].z, rows[row(1u, c.y) + 2u].z, rows[row(2u, c.z) + 2u].z);
        for (var axis = 0u; axis < 3u; axis++) {
            var e = vec3i(0);
            e[axis] = 1;
            let f = through(c, e, axis, edge, load(i));
            let area = narrow[axis] / (narrow.x * narrow.y * narrow.z);
            for (var up = 0u; up < 2u; up++) {
                let out = area * select(-f[0].a.x, f[1].a.x, up == 1u);
                if (((kind[i] >> (2u * axis + up)) & 1u) != 0u) {
                    lost.x += out;
                } else if (!WRAP && c[axis] == select(0, i32(p.n[axis]) - 1, up == 1u)) {
                    lost.y += out;
                }
            }
        }
    }
    total[2u * i] = lost.x;
    total[2u * i + 1u] = lost.y;
}

// Adds what the air pushes on every wall now: its pressure times the side of the cell. Not the momentum that the flux takes there: a slanted
// skin takes in a little air through its steps, and the momentum of that made the drag of a cone a fifth too small.
@compute @workgroup_size(8, 4, 4)
fn press(@builtin(global_invocation_id) id: vec3u) {
    let c = vec3i(id.zxy);
    if (any(vec3u(c) >= p.n)) { return; }
    let i = place(c);
    if (kind[i] == SOLID || (kind[i] & 63u) == 0u) { return; }
    let narrow = vec3f(rows[row(0u, c.x) + 2u].z, rows[row(1u, c.y) + 2u].z, rows[row(2u, c.z) + 2u].z);
    let pressure = load(i).p;
    var k = 4u * (kind[i] >> 7u);
    for (var side = 0u; side < 6u; side++) {
        if (((kind[i] >> side) & 1u) == 0u) { continue; }
        let axis = side >> 1u;
        let area = narrow[axis] / (narrow.x * narrow.y * narrow.z);
        pushed[k + axis] += (pressure - REST) * area * select(-1.0, 1.0, (side & 1u) == 1u);
        pushed[k + 3u] += pressure;
        k += 4u;
    }
}
