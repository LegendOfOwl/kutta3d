// Dye: fine passive grains seeping from fixed ports all over the bodies. They
// carry no model of their own: whatever they draw (sheets, rolls, threads) is
// the velocity field at work, resolved finer than the grid can show vorticity.
struct Grain {
  pos: vec3f,
  age: f32,    // |age| - 1: cells of flow since the release; negative: gone
  vel: vec3f,  // over U
  tag: f32,    // what the colour is read from
};
struct Port { pos: vec3f, part: f32, n: vec3f, pad: f32 };
struct Part { m: mat4x4f, color: vec4f, look: vec4f }; // color.w: 1 if visible
@group(1) @binding(0) var<storage, read_write> grains: array<Grain>;
@group(1) @binding(1) var<storage, read> ports: array<Port>;
@group(1) @binding(2) var<storage, read> parts: array<Part>;

fn hash(n: u32) -> f32 {
  var x = n * 747796405u + 2891336453u;
  x = ((x >> ((x >> 28u) + 4u)) ^ x) * 277803737u;
  return f32(((x >> 22u) ^ x) >> 8u) / 16777216.0;
}
// Uphill in wall distance.
fn off_wall(p: vec3f) -> vec3f {
  let e = vec2f(g.lo.w, 0.0);
  let d = vec3f(phi_at(p + e.xyy) - phi_at(p - e.xyy), phi_at(p + e.yxy) - phi_at(p - e.yxy), phi_at(p + e.yyx) - phi_at(p - e.yyx));
  return d / max(length(d), 1e-3);
}
struct Seed { pos: vec3f, side: f32, ok: bool };
// A port gives dye in puffs, so the threads visibly travel even where the flow
// is steady. A few tries find one that is open, visible and not buried.
fn release(i: u32, turn: u32, at: f32) -> Seed {
  let count = arrayLength(&ports);
  let dx = g.lo.w;
  for (var k = 0u; k < 8u; k++) {
    let r = hash(i * 8u + k + turn * 0x9e3779b9u);
    let q = min(u32(r * f32(count)), count - 1u);
    let period = (0.5 + 0.7 * hash(q * 2u + 1u)) * g.n.w / dx;
    if fract(at / period + hash(q * 2u)) > 0.4 { continue; }
    let port = ports[q];
    let part = parts[u32(port.part)];
    if part.color.w < 0.5 { continue; }
    let n = normalize((part.m * vec4f(port.n, 0.0)).xyz);
    // Every port has its own height in the boundary layer.
    let p = (part.m * vec4f(port.pos, 1.0)).xyz + n * dx * mix(0.4, 1.3, hash(q * 2u + 77777u));
    if !inside_box(p) || phi_at(p) < 0.35 { continue; }
    return Seed(p, n.y, true);
  }
  return Seed(vec3f(0.0), 0.0, false);
}

@compute @workgroup_size(64)
fn cs_dye(@builtin(global_invocation_id) id: vec3u) {
  let i = id.x + id.y * 65535u * 64u;
  let count = u32(g.dye.x);
  if i >= count { return; }
  let life = g.dye.y;
  let dx = g.lo.w;
  // Ages are spread evenly, so the same amount leaves the body all the time.
  let phase = f32(i) / f32(count) + g.dye.z;
  let age = fract(phase) * life;
  var a = grains[i];
  var left = g.dye.w;
  let turn = u32(g.dye2.w) + u32(floor(phase));
  if left >= life || age < abs(a.age) - 1.0 {
    left = age;
    let s = release(i, turn, (f32(turn) - f32(i) / f32(count)) * life);
    if !s.ok { grains[i].age = -(age + 1.0); return; }
    a.pos = s.pos;
    a.tag = s.side;
  } else if a.age < 0.0 {
    grains[i].age = -(age + 1.0);
    return;
  }
  let steps = clamp(i32(ceil(left / select(0.8, 1.6, left > 20.0))), 1, 600);
  let h = left / f32(steps) * dx;
  var p = a.pos;
  var alive = true;
  for (var k = 0; k < steps && alive; k++) {
    if left > 0.0 {
      let mid = p + flow(p).xyz * (0.5 * h);
      p += flow(mid).xyz * h;
    }
    alive = inside_box(p);
    if phi_cell(vec3i(round(cell_of(p)))) < 1.2 {
      // Interpolation error and moving walls must not swallow the dye.
      let d = phi_at(p);
      if d < 0.3 { p += off_wall(p) * (0.3 - d) * dx; }
      alive = alive && d > -2.5;
    }
  }
  a.pos = p;
  a.vel = flow(p).xyz;
  a.age = select(-(age + 1.0), age + 1.0, alive);
  grains[i] = a;
}
