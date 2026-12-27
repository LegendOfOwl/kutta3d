// Where the flow is too steep for states of high order.

// Who finds the shocks: 0 compression against rotation and jumps, 1 jumps of the pressure alone, 2 compression times curvature of the pressure.
override SENSOR = 0u;

fn next(c: vec3i, side: u32, bits: u32, edge: bool) -> Air {
    if (((bits >> side) & 1u) != 0u) { return mirrored(bits, side, 0u); }
    return at(c, edge);
}

// How much of the limited states a cell asks for, or 2 at a strong shock. Both sides of a face read the same numbers, so what
// leaves one cell enters the other.
@compute @workgroup_size(8, 4, 4)
fn find_shocks(@builtin(global_invocation_id) id: vec3u) {
    let c = vec3i(id.zxy);
    if (any(vec3u(c) >= p.n)) { return; }
    let i = place(c);
    if (kind[i] == SOLID) {
        sense[i] = 1.0;
        return;
    }
    let edge = any(c < vec3i(1)) || any(c >= vec3i(p.n) - 1);
    let w = load(i);
    let x0 = next(c - vec3i(1, 0, 0), 0u, kind[i], edge);
    let x1 = next(c + vec3i(1, 0, 0), 1u, kind[i], edge);
    let y0 = next(c - vec3i(0, 1, 0), 2u, kind[i], edge);
    let y1 = next(c + vec3i(0, 1, 0), 3u, kind[i], edge);
    let z0 = next(c - vec3i(0, 0, 1), 4u, kind[i], edge);
    let z1 = next(c + vec3i(0, 0, 1), 5u, kind[i], edge);
    let high = max(max(max(x0.p, x1.p), max(y0.p, y1.p)), max(max(z0.p, z1.p), w.p));
    let low = min(min(min(x0.p, x1.p), min(y0.p, y1.p)), min(min(z0.p, z1.p), w.p));
    if (high > p.strong * low) {
        sense[i] = 2.0;
        return;
    }
    if (LIMITED || (kind[i] & 63u) != 0u) {
        sense[i] = 1.0;
        return;
    }
    let ratio = high / low;
    let dense = max(max(max(x0.a.x, x1.a.x), max(y0.a.x, y1.a.x)), max(max(z0.a.x, z1.a.x), w.a.x))
        / min(min(min(x0.a.x, x1.a.x), min(y0.a.x, y1.a.x)), min(min(z0.a.x, z1.a.x), w.a.x));
    let k = 0.5 * vec3f(rows[row(0u, c.x) + 2u].z, rows[row(1u, c.y) + 2u].z, rows[row(2u, c.z) + 2u].z);
    let dx = (x1.a.yzw - x0.a.yzw) * k.x;
    let dy = (y1.a.yzw - y0.a.yzw) * k.y;
    let dz = (z1.a.yzw - z0.a.yzw) * k.z;
    let div = dx.x + dy.y + dz.z;
    let curl = vec3f(dy.z - dz.y, dz.x - dx.z, dx.y - dy.x);
    let sound = G * w.p / w.a.x * max(k.x, max(k.y, k.z)) * max(k.x, max(k.y, k.z));
    let squeeze = select(0.0, div * div / (div * div + dot(curl, curl) + 0.01 * sound), div < 0.0);
    var s = 0.0;
    if (SENSOR == 0u) {
        s = max(squeeze, 2.0 * (max(ratio, dense) - p.jump));
    } else if (SENSOR == 1u) {
        s = select(0.0, 1.0, ratio > p.jump);
    } else {
        let bend = max(max(abs(x0.p - 2.0 * w.p + x1.p) / (x0.p + 2.0 * w.p + x1.p), abs(y0.p - 2.0 * w.p + y1.p) / (y0.p + 2.0 * w.p + y1.p)), abs(z0.p - 2.0 * w.p + z1.p) / (z0.p + 2.0 * w.p + z1.p));
        s = max(25.0 * squeeze * bend, select(0.0, 1.0, dense > p.jump));
    }
    sense[i] = clamp(s, 0.0, 1.0);
}
