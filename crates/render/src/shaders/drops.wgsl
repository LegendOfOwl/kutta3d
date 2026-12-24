// Particles with weight, see drops.rs. Lengths along the way are in cells, speeds in U, times in
// cells that the wind moves.
struct Drop {
  pos: vec3f,
  age: f32,  // |age| - 1: since the release; negative: its flight is over
  vel: vec3f, // after a hit the normal of the wall
  mark: f32, // flying: age at which it would strike if it flew straight on; over: age at which it struck; 0: never
};
struct Track {
  hits: atomic<u32>,     // sixteenths, of all particles
  straight: atomic<u32>,
  pad: vec2u,
  now: array<Drop, 2>,   // the followed particle and the air beside it
  points: array<vec4f>,  // position, age | speed, Cp, end, -
};
struct Sample { pos: vec3f, part_n: u32 };
struct Part { m: mat4x4f, color: vec4f, look: vec4f }; // color.w: 1 if visible
@group(1) @binding(0) var<storage, read_write> drops: array<Drop>;
@group(1) @binding(1) var<storage, read_write> track: Track;
// Two per cell: hits in 256ths, area in 4096ths of a cell face.
@group(1) @binding(2) var<storage, read_write> caught: array<atomic<u32>>;
@group(1) @binding(3) var<storage, read> samples: array<Sample>;
@group(1) @binding(4) var<storage, read> parts: array<Part>;

// Sobol points in the order of their release, scrambled after Owen as in Burley (JCGT 2020): even
// like a grid at every size, without the rows of one.
fn scramble(v: u32, seed: u32) -> u32 {
  var x = reverseBits(v) + seed;
  x ^= x * 0x6c50b47cu;
  x ^= x * 0xb82f1e52u;
  x ^= x * 0xc7afe638u;
  x ^= x * 0x8d22f6e6u;
  return reverseBits(x);
}
fn even_point(k: u32) -> vec2f {
  var y = 0u;
  var v = 0x80000000u;
  for (var i = k; i != 0u; i >>= 1u) {
    if (i & 1u) != 0u { y ^= v; }
    v ^= v >> 1u;
  }
  let s = vec2u(scramble(reverseBits(k), 0x3c6ef372u), scramble(y, 0xa54ff53au));
  return vec2f(s >> vec2u(8u)) / 16777216.0;
}
fn way_of_the_free() -> vec3f { return vec3f(1.0, -g.drops[2].w, 0.0); }

// Uphill in wall distance.
fn off_wall(p: vec3f) -> vec3f {
  let e = vec2f(0.7 * g.lo.w, 0.0);
  let d = vec3f(phi_at(p + e.xyy) - phi_at(p - e.xyy), phi_at(p + e.yxy) - phi_at(p - e.yxy), phi_at(p + e.yyx) - phi_at(p - e.yyx));
  return d / max(length(d), 1e-4);
}
// The box is a piece of a wider stream: outside of it the wind blows undisturbed.
fn air(p: vec3f) -> vec3f {
  if !inside_box(p) { return vec3f(1.0, 0.0, 0.0); }
  return flow(p).xyz;
}
fn wall(p: vec3f) -> f32 { return select(8.0, phi_at(p), inside_box(p)); }

// Where between two points a wall was met, 0..1, else -1. The distance does not go below zero in
// something thinner than a cell; there the way out turns round from one side to the other.
fn struck(p: vec3f, q: vec3f, a: f32, b: f32) -> f32 {
  if b <= 0.0 { return select(clamp(a / (a - b), 0.0, 1.0), 0.0, a <= 0.0); }
  if a < 0.6 && b < 0.6 && dot(off_wall(p), off_wall(q)) < 0.0 { return 0.5; }
  return -1.0;
}

// Age at which a particle that nothing disturbs meets a body, 0 if it does not.
fn straight_on(start: vec3f) -> f32 {
  let way = way_of_the_free();
  let speed = length(way);
  let t = (g.lo.xyz - start) / select(way, vec3f(1e-9), abs(way) < vec3f(1e-9));
  let s = (g.hi.xyz - start) / select(way, vec3f(1e-9), abs(way) < vec3f(1e-9));
  let into = max(max(min(t.x, s.x), min(t.y, s.y)), max(min(t.z, s.z), 0.0));
  let out = min(max(t.x, s.x), min(max(t.y, s.y), max(t.z, s.z)));
  var at = into + 1e-3 * g.lo.w;
  var p = start + way * at;
  var a = wall(p);
  for (var k = 0; k < 400 && at < out; k++) {
    let h = max(0.45, 0.7 * a) * g.lo.w / speed;
    let q = p + way * h;
    let b = wall(q);
    let hit = struck(p, q, a, b);
    if hit >= 0.0 { return max((at + hit * h) / g.lo.w, 1e-3); }
    at += h;
    p = q;
    a = b;
  }
  return 0.0;
}

struct Flight { p: vec3f, v: vec3f, t: f32, end: f32 }; // end: 0 flies on, 1 on a body, 2 gone, 3 on the ground
// Drag after Schiller and Naumann, with the solution for constant air over every step: exact for
// heavy particles, and for the lightest it goes over into the motion of the air without a limit
// on the step.
fn fly(from_p: vec3f, from_v: vec3f, start: f32, time: f32, weightless: bool) -> Flight {
  let dx = g.lo.w;
  let tau = g.drops[1].y;
  let re = g.drops[1].z;
  let weight = vec3f(0.0, -g.drops[1].w, 0.0);
  var f = Flight(from_p, from_v, start, 0.0);
  var left = time;
  var a = wall(f.p);
  for (var k = 0; k < 1500 && left > 0.0; k++) {
    let pace = max(length(f.v), 0.25);
    let h = min(clamp(0.6 * a, 0.35, 1.6) / pace, left);
    left = select(left - h, 0.0, left - h < 1e-4);
    var q = f.p;
    var v = f.v;
    if weightless {
      v = air(f.p + air(f.p) * (0.5 * h * dx));
      q += v * (h * dx);
    } else {
      let u = air(f.p + f.v * (0.5 * h * dx));
      let slip = re * length(u - f.v);
      let rate = select(1.0 + 0.15 * pow(max(slip, 1e-12), 0.687), 0.44 / 24.0 * slip, slip > 1000.0) / tau;
      let kh = rate * h;
      let rest = u + weight / rate;
      // (1 - exp(-kh)) / kh, which loses its digits for small kh.
      let mean = select((1.0 - exp(-kh)) / max(kh, 1e-9), 1.0 - 0.5 * kh + kh * kh / 6.0, kh < 0.02);
      v = rest + (f.v - rest) * (1.0 - kh * mean);
      q += (rest + (f.v - rest) * mean) * (h * dx);
    }
    let b = wall(q);
    if weightless {
      // Air does not end on a wall; what goes in there is the error of the interpolation.
      if b < 0.3 { q += off_wall(q) * ((0.3 - b) * dx); }
    } else if min(a, b) < 1.0 {
      let hit = struck(f.p, q, a, b);
      if hit >= 0.0 {
        let n = off_wall(f.p);
        return Flight(mix(f.p, q, hit), n, f.t + hit * h, 1.0);
      }
    }
    f = Flight(q, v, f.t + h, 0.0);
    a = b;
    if q.y < g.lo.y && g.misc.z > 0.5 { return Flight(vec3f(q.x, g.lo.y, q.z), vec3f(0.0, 1.0, 0.0), f.t, 3.0); }
    if q.x > g.hi.x || q.y < g.lo.y { f.end = 2.0; return f; }
  }
  return f;
}

fn cell_at(p: vec3f, n: vec3f) -> u32 {
  // Counted a cell off the wall, so that the two sides of something thin stay apart.
  return geo_index(vec3i(round(cell_of(p + n * g.lo.w))));
}

@compute @workgroup_size(64)
fn cs_drops(@builtin(global_invocation_id) id: vec3u) {
  let i = id.x;
  let count = u32(g.drops[0].x);
  if i >= count { return; }
  let life = g.drops[0].y;
  let phase = f32(i) / f32(count) + g.drops[0].z;
  let age = fract(phase) * life;
  let advance = g.drops[0].w;
  let fill = advance >= life;
  let counts = g.drops[3].z > 0.5 && !fill && i % 16u != 0u;
  var a = drops[i];
  var left = advance;
  if fill || age < abs(a.age) - 1.0 {
    // The slots release one after the other, always the same number per cell of flow.
    let turn = u32(g.drops[1].x) + u32(floor(phase));
    // One in sixteen is drawn and starts from the whole window, the others only in front of the body.
    let k = turn * count - i;
    let seen = i % 16u == 0u;
    let half = g.drops[3].xy - select(g.drops[5].z, 0.0, seen);
    let s = (even_point(select(k / 16u * 15u + k % 16u, k / 16u, seen)) * 2.0 - 1.0) * half;
    let way = way_of_the_free();
    a.pos = g.drops[2].xyz + normalize(vec3f(-way.y, way.x, 0.0)) * s.x + vec3f(0.0, 0.0, s.y);
    a.vel = way;
    a.mark = straight_on(a.pos);
    left = age;
  } else if a.age < 0.0 {
    drops[i].age = -(age + 1.0);
    return;
  }
  let f = fly(a.pos, a.vel, age - left, left, false);
  // Counted when it is due, not when it is released: with the hits, that is.
  let due = a.mark > 0.0 && (age >= a.mark || f.end == 1.0);
  if counts && due { atomicAdd(&track.straight, 16u); }
  if f.end == 1.0 && counts {
    atomicAdd(&track.hits, 16u);
    if g.drops[3].w > 0.5 && inside_box(f.p) { atomicAdd(&caught[2u * cell_at(f.p, f.v)], 256u); }
  }
  var mark = select(a.mark, 0.0, due);
  if f.end > 0.5 { mark = select(0.0, max(f.t, 1e-3), f.end != 2.0); }
  drops[i] = Drop(f.p, select(age + 1.0, -(age + 1.0), f.end > 0.5), f.v, mark);
}

// The area of the surfaces in every cell, in the same way as the hits.
@compute @workgroup_size(64)
fn cs_area(@builtin(global_invocation_id) id: vec3u) {
  if id.x >= arrayLength(&samples) { return; }
  let s = samples[id.x];
  let part = parts[s.part_n >> 24u];
  if part.color.w < 0.5 { return; }
  let p = (part.m * vec4f(s.pos, 1.0)).xyz;
  if !inside_box(p) { return; }
  var n = normalize((part.m * vec4f(unpack4x8snorm(s.part_n).xyz, 0.0)).xyz + vec3f(1e-9));
  if dot(n, off_wall(p)) < -0.3 { n = -n; }
  let m = mat3x3f(part.m[0].xyz, part.m[1].xyz, part.m[2].xyz);
  let area = g.drops[4].z * pow(abs(determinant(m)), 2.0 / 3.0) / (g.lo.w * g.lo.w);
  atomicAdd(&caught[2u * cell_at(p, n) + 1u], u32(round(area * 4096.0)));
}

// Old counts lose weight, so that the start of the flow is forgotten.
@compute @workgroup_size(64)
fn cs_halve(@builtin(global_invocation_id) id: vec3u) {
  let c = id.x + (id.y << 20u);
  if c == 0u {
    atomicStore(&track.hits, atomicLoad(&track.hits) / 2u);
    atomicStore(&track.straight, atomicLoad(&track.straight) / 2u);
  }
  if 2u * c + 1u < arrayLength(&caught) { atomicStore(&caught[2u * c], atomicLoad(&caught[2u * c]) / 2u); }
}

// The followed particle and the air that started with it.
@compute @workgroup_size(2)
fn cs_track(@builtin(global_invocation_id) id: vec3u) {
  let i = id.x;
  if i > 1u { return; }
  var a = track.now[i];
  if a.age > 0.0 {
    let f = fly(a.pos, a.vel, a.age - 1.0, g.drops[5].y, i == 1u);
    a = Drop(f.p, select(f.t + 1.0, -(f.t + 1.0), f.end > 0.5), f.v, f.end);
    track.now[i] = a;
  }
  let k = 2u * (2u * u32(g.drops[5].x) + i);
  let speed = select(length(a.vel), 0.0, a.mark == 1.0 || a.mark == 3.0);
  track.points[k] = vec4f(a.pos, abs(a.age) - 1.0);
  track.points[k + 1u] = vec4f(speed, select(0.0, flow_near(a.pos).w, inside_box(a.pos)), a.mark, 0.0);
}
