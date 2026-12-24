@group(1) @binding(0) var<storage, read> nodes: array<vec4f>;
@group(1) @binding(1) var vol_t: texture_2d<f32>;
@group(1) @binding(2) var vol_hit: texture_2d<f32>;

struct V { @builtin(position) pos: vec4f, @location(0) color: vec3f, @location(1) a: f32, @location(2) @interpolate(linear) s: f32, @location(3) dist: f32 };

const NONE = V(vec4f(0.0, 0.0, 2.0, 1.0), vec3f(0.0), 0.0, 0.0, 0.0);

fn node(r: u32, k: u32) -> vec4f { return nodes[r * u32(g.air.x) + k]; }
fn gone(n: vec4f) -> bool { return n.w < 0.0; }

// How far the mesh around a point is pulled apart, in both directions. A thread that is crumpled
// but not longer has lost its neighbours, so this finds what the length of a link alone does not.
fn strain(r: u32, k: u32) -> f32 {
  let K = u32(g.air.x);
  let upright = u32(g.air2.w);
  let n = node(r, k);
  let near = array<vec4f, 4>(node(r, (k + 1u) % K), node(r, (k + K - 1u) % K), node(max(r, 1u) - 1u, k), node(min(r + 1u, u32(g.air.y) - 1u), k));
  let ok = array<bool, 4>(near[0].w > n.w, near[1].w < n.w, r != upright, r + 1u != upright);
  var m = 0.0;
  for (var j = 0; j < 4; j++) {
    if ok[j] && !gone(near[j]) { m = max(m, distance(near[j].xyz, n.xyz)); }
  }
  return m / g.air2.x;
}

// The two ends of a link, the points before and after it (or the ends themselves).
struct Link { a: vec4f, b: vec4f, before: vec4f, after: vec4f, ok: bool };

// Along a timeline: from row r to the next one.
fn across(r: u32, k: u32) -> Link {
  let R = u32(g.air.y);
  let upright = u32(g.air2.w);
  let first = r == 0u || r == upright;
  let last = r + 2u >= R || r + 2u == upright;
  var l = Link(node(r, k), node(r + 1u, k), vec4f(0.0), vec4f(0.0), r + 1u != upright);
  l.before = l.a;
  l.after = l.b;
  if !first { let n = node(r - 1u, k); if !gone(n) { l.before = n; } }
  if !last { let n = node(r + 2u, k); if !gone(n) { l.after = n; } }
  l.ok = l.ok && !gone(l.a) && !gone(l.b);
  return l;
}
// Along a streak line: from column k to the one released just before it.
fn along(r: u32, k: u32) -> Link {
  let K = u32(g.air.x);
  var l = Link(node(r, k), node(r, (k + 1u) % K), node(r, (k + K - 1u) % K), node(r, (k + 2u) % K), true);
  // Also rejects the link from the oldest point to the newest.
  l.ok = !gone(l.a) && !gone(l.b) && l.b.w > l.a.w;
  if gone(l.before) || l.before.w > l.a.w { l.before = l.a; }
  if gone(l.after) || l.after.w < l.b.w { l.after = l.b; }
  return l;
}
// A link through a body is cut, not drawn across it.
fn through_body(a: vec3f, b: vec3f) -> bool {
  let near = min(phi_cell(vec3i(round(cell_of(a)))), phi_cell(vec3i(round(cell_of(b)))));
  if near > 6.0 { return false; }
  for (var k = 1; k < 6; k++) {
    if phi_at(mix(a, b, f32(k) / 6.0)) < 0.0 { return true; }
  }
  return false;
}
// Fade towards the faces of the tunnel, and where the grid is pulled apart.
fn presence(p: vec3f, stretch: f32) -> f32 {
  let x = (p.x - g.lo.x) / (g.hi.x - g.lo.x);
  let e = min(p.yz - g.lo.yz, g.hi.yz - p.yz) / (g.hi.yz - g.lo.yz);
  let floor_fade = select(smoothstep(0.02, 0.16, e.x), 1.0, g.misc.z > 0.5 && p.y < 0.5 * (g.lo.y + g.hi.y));
  return smoothstep(0.0, 0.05, x) * (1.0 - smoothstep(0.72, 0.97, x)) * floor_fade * smoothstep(0.02, 0.12, e.y)
    * (1.0 - smoothstep(2.2, 5.5, stretch));
}
// The colours of the streamlines, drawn out a little: most of the bending happens within a third
// of the wind speed.
fn hue(speed: f32) -> vec3f { return stream_map(g.wind.x + 1.5 * (speed - g.wind.x)); }
// Quiet where nothing happens, brighter where the air is faster.
fn glow(speed: f32) -> vec3f {
  return hue(speed) * (0.50 + 1.7 * smoothstep(0.03, 0.55, speed - g.wind.x) + 0.25 * smoothstep(0.03, 0.35, g.wind.x - speed));
}

@vertex fn vs_air(@builtin(vertex_index) vi: u32, @builtin(instance_index) i: u32) -> V {
  let K = u32(g.air.x);
  let R = u32(g.air.y);
  let sub = u32(g.air2.y);
  let upright = u32(g.air2.w);
  let timelines = K / sub * (R - 1u);
  var l: Link;
  var at: vec2u;
  if i < timelines {
    at = vec2u(i % (R - 1u), i / (R - 1u) * sub);
    l = across(at.x, at.y);
    at.x += vi & 1u;
  } else {
    let j = i - timelines;
    let line = j / K;
    let n = (upright + sub - 1u) / sub;
    at = vec2u(select(upright + (line - n) * sub, line * sub, line < n), j % K);
    l = along(at.x, at.y);
    at.y = (at.y + (vi & 1u)) % K;
  }
  if !l.ok { return NONE; }
  // A link is dropped as a whole or not at all: moving just one end away
  // would draw a spike across the screen.
  if min(dot(l.a.xyz - g.eye.xyz, g.fwd.xyz), dot(l.b.xyz - g.eye.xyz, g.fwd.xyz)) < g.fwd.w * 2.0 { return NONE; }
  let own = distance(l.a.xyz, l.b.xyz) / g.air2.x;
  if own > 8.0 || through_body(l.a.xyz, l.b.xyz) { return NONE; }
  let end = (vi & 1u) == 1u;
  let p = select(l.a, l.b, end).xyz;
  let from_p = select(l.before, l.a, end).xyz;
  let to_p = select(l.b, l.after, end).xyz;
  let t = to_p - from_p;
  let stretch = strain(at.x, at.y);
  let toeye = g.eye.xyz - p;
  let depth = -dot(toeye, g.fwd.xyz);
  let v = normalize(toeye);
  let side = cross(t, v) / max(length(t), 1e-9);
  let sl = max(length(side), 1e-4);
  let px = depth * g.eye.w * max(g.res.y / 900.0, 0.5);
  let e = (f32(vi >> 1u) * 2.0 - 1.0) * 5.0;
  var a = g.air4.x * presence(p, stretch);
  // A crumpled thread says nothing any more.
  let turn = dot(normalize(p - from_p + vec3f(1e-9, 0.0, 0.0)), normalize(to_p - p + vec3f(1e-9, 0.0, 0.0)));
  if any(from_p != p) && any(to_p != p) { a *= mix(0.12, 1.0, smoothstep(0.1, 0.75, turn)); }
  // Lines seen end-on would pile up into dots.
  a *= mix(0.3, 1.0, clamp(sl * 1.6, 0.0, 1.0));
  if a > 0.001 { a *= slice_transmittance(p); }
  let speed = length(flow_near(p).xyz);
  return V(g.vp * vec4f(p + side / sl * (e * px), 1.0), glow(speed), a, e, length(toeye));
}

fn veil(in: V) -> f32 {
  // Behind a translucent vortex surface.
  if g.vort.w > 0.5 {
    let c = vec2i(in.pos.xy) / vol_div(textureDimensions(vol_hit));
    if in.dist > textureLoad(vol_hit, c, 0).x { return 1.0 - textureLoad(vol_t, c, 0).a; }
  }
  return 1.0;
}
fn line_light(in: V) -> vec4f {
  let core = 1.0 - smoothstep(0.35, 1.25, abs(in.s));
  let halo = exp(-0.30 * in.s * in.s) * (1.0 - smoothstep(4.0, 5.0, abs(in.s)));
  let a = in.a * veil(in);
  // The halo only adds light, so lines glow without blurring what is behind them.
  return vec4f(in.color * a * (core * 0.85 + halo * 0.13), a * core * 0.7);
}
@fragment fn fs_air(in: V) -> @location(0) vec4f { return line_light(in); }
// Seen faintly through the model, so that a sheet inside the span can be followed from the side.
@fragment fn fs_air_hidden(in: V) -> @location(0) vec4f { return line_light(in) * 0.16; }

// The cells, a breath of colour where the air is faster or slower than the wind.
@vertex fn vs_air_fill(@builtin(vertex_index) vi: u32, @builtin(instance_index) i: u32) -> V {
  let K = u32(g.air.x);
  let k = i % K;
  let r = i / K;
  let k1 = (k + 1u) % K;
  if r + 1u == u32(g.air2.w) { return NONE; }
  var q = array<vec4f, 4>(node(r, k), node(r, k1), node(r + 1u, k), node(r + 1u, k1));
  if gone(q[0]) || gone(q[1]) || gone(q[2]) || gone(q[3]) || q[1].w < q[0].w { return NONE; }
  // No lone cells left over in a torn wake.
  if gone(node(max(r, 1u) - 1u, k)) || gone(node(min(r + 2u, u32(g.air.y) - 1u), k)) { return NONE; }
  for (var j = 0; j < 4; j++) {
    if dot(q[j].xyz - g.eye.xyz, g.fwd.xyz) < g.fwd.w * 2.0 { return NONE; }
  }
  let stretch = max(max(distance(q[0].xyz, q[1].xyz), distance(q[2].xyz, q[3].xyz)),
    max(distance(q[0].xyz, q[2].xyz), distance(q[1].xyz, q[3].xyz))) / g.air2.x;
  if stretch > 8.0 || through_body(q[0].xyz, q[3].xyz) || through_body(q[0].xyz, q[2].xyz) { return NONE; }
  let p = q[vi].xyz;
  let speed = length(flow_near(p).xyz);
  let a = g.air4.y * presence(p, stretch) * smoothstep(0.02, 0.45, abs(speed - g.wind.x));
  return V(g.vp * vec4f(p, 1.0), hue(speed), a, 0.0, distance(p, g.eye.xyz));
}
@fragment fn fs_air_fill(in: V) -> @location(0) vec4f {
  let a = in.a * veil(in);
  return vec4f(in.color * a, a * 0.8);
}
