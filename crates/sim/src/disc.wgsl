// Actuator discs: propellers and rotors as a body force, spliced into step.wgsl only while
// there are any (see codegen.rs). Everything here is in cells and lattice units.
//
// How the force enters. Guo, Zheng and Shi (2002): the velocity is u = (sum c f + F/2) / rho,
// and the collision adds (1 - 1/(2 tau)) F_i, whose moments are 0, F and uF + Fu. Projected on
// the Hermite moments that the recursive-regularized collision keeps, the outcome is
//   momentum       rho u + F/2
//   second order   rho uu + (uF + Fu)/2 + (1 - 1/tau) P
//   with           P = sum cc f - rho/3 - rho uu + (uF + Fu)/2   (= -2 rho tau S / 3, the viscous part).
// With b = u - F/(2 rho), the bare velocity of the pulled populations, and a = u + F/(2 rho):
//   rho uu - (uF + Fu)/2 = rho bb - FF/(4 rho),   rho uu + (uF + Fu)/2 = rho aa - FF/(4 rho).
// So P is the moment that the shader has anyway plus FF/(4 rho), and the outcome is the usual
// reconstruction at the velocity a with (1 - 1/tau) P - FF/(4 rho). The third-order moments follow
// by the same recursion at a, which equals Guo's up to terms of order F^2 u. Mass and momentum
// are exact, the eddy viscosity sees the true strain, and the scheme is second order in time.

struct Disc {
    centre: vec3f,
    radius: f32,
    axis: vec3f,  // the way the rotor pulls; it blows the air along -axis
    hub: f32,
    aft: vec3f,   // azimuth 0
    reach: f32,   // the force fades to nothing this far before and behind the disc
    side: vec3f,  // azimuth 90 degrees, the way the blades turn
    edge: f32,    // half the width over which it fades at the tip
    hub_edge: f32,
    share: f32,   // of the load that the speed limit lets through, times the dynamic pressure
    flow_scale: f32, // fixed point of the sums
    push_scale: f32,
}

struct Discs {
    lo: vec3i, // cells that any disc may touch
    count: i32,
    hi: vec3i,
    pad: i32,
    disc: array<Disc, MAX_DISCS>,
}

@group(0) @binding(9) var<uniform> D: Discs;
@group(0) @binding(10) var<storage, read> disc_load: array<vec2f>; // per disc, ring, sector: along -axis, along the rotation
@group(0) @binding(11) var<storage, read_write> disc_sums: array<atomic<i32>>;

// What one disc does in one cell.
struct Blow {
    push: vec3f,   // force on the air
    weight: f32,   // share of the disc area in this cell
    around: vec3f, // direction of the rotation, shorter near the axis
    r: f32,
}

// 0 to 1 between t = -1 and 1: the integral of a raised cosine.
fn ramp(t: f32) -> f32 {
    let x = clamp(t, -1.0, 1.0);
    return 0.5 * (1.0 + x) + sin(PI * x) / (2.0 * PI);
}

fn disc_at(k: i32, p: vec3i) -> Blow {
    var b: Blow;
    let d = vec3f(p) - D.disc[k].centre;
    let axis = D.disc[k].axis;
    let s = dot(d, axis);
    let radius = D.disc[k].radius;
    let edge = D.disc[k].edge;
    let hub = D.disc[k].hub;
    let r2 = max(dot(d, d) - s * s, 0.0);
    let reach = D.disc[k].reach;
    if abs(s) >= reach || r2 >= (radius + edge) * (radius + edge) { return b; }
    // A raised cosine: its sum over the cells is 1 wherever the disc lies between them.
    // The rim fades evenly in r^2, which keeps the thrust.
    var w = (1.0 + cos(PI * s / reach)) / (2.0 * reach) * ramp((radius * radius - r2) / (2.0 * radius * edge));
    if hub > 0.0 { w *= ramp((r2 - hub * hub) / (2.0 * hub * D.disc[k].hub_edge)); }
    let r = sqrt(r2);
    let x = dot(d, D.disc[k].aft);
    let y = dot(d, D.disc[k].side);
    let around = (x * D.disc[k].side - y * D.disc[k].aft) / max(r, 1.0);
    // Bilinear in radius and azimuth.
    let ring = clamp((r - hub) / (radius - hub) * f32(RINGS) - 0.5, 0.0, f32(RINGS) - 1.0);
    var turn = 0.0;
    if r > 1e-3 { turn = atan2(y, x) / (2.0 * PI); }
    let sector = (turn - floor(turn)) * f32(SECTORS);
    let i = min(i32(ring), RINGS - 2);
    let j = i32(sector) % SECTORS;
    let first = (k * RINGS + i) * SECTORS;
    let next = (j + 1) % SECTORS;
    let f = sector - floor(sector);
    let low = mix(disc_load[first + j], disc_load[first + next], f);
    let high = mix(disc_load[first + SECTORS + j], disc_load[first + SECTORS + next], f);
    let load = mix(low, high, ring - f32(i)) * (w * D.disc[k].share);
    b.push = around * load.y - axis * load.x;
    b.weight = w;
    b.around = around;
    b.r = r;
    return b;
}

fn disc_push(p: vec3i) -> vec3f {
    var f = vec3f(0.0);
    if any(p < D.lo) || any(p > D.hi) { return f; }
    for (var k = 0; k < D.count; k++) { f += disc_at(k, p).push; }
    return f;
}

fn disc_add(at: i32, v: f32, scale: f32) {
    atomicAdd(&disc_sums[at], i32(round(clamp(v * scale, -1e9, 1e9))));
}

// Adds up what the discs put in and the flow through them.
fn disc_measure(p: vec3i, u: vec3f) {
    if any(p < D.lo) || any(p > D.hi) { return; }
    for (var k = 0; k < D.count; k++) {
        let b = disc_at(k, p);
        if b.weight <= 0.0 { continue; }
        let hub = D.disc[k].hub;
        let radius = D.disc[k].radius;
        let band = clamp(i32((b.r - hub) / (radius - hub) * f32(BANDS)), 0, BANDS - 1);
        let base = k * (5 * BANDS + 3);
        let at = base + 5 * band;
        let flow = D.disc[k].flow_scale;
        let push = D.disc[k].push_scale;
        disc_add(at, b.weight, flow);
        disc_add(at + 1, -dot(u, D.disc[k].axis) * b.weight, flow);
        disc_add(at + 2, dot(u, b.around) * b.weight, flow);
        disc_add(at + 3, -dot(b.push, D.disc[k].axis), push);
        disc_add(at + 4, dot(b.push, b.around) * b.r / radius, push);
        disc_add(base + 5 * BANDS, b.push.x, push);
        disc_add(base + 5 * BANDS + 1, b.push.y, push);
        disc_add(base + 5 * BANDS + 2, b.push.z, push);
    }
}
