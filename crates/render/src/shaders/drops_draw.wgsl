struct Drop { pos: vec3f, age: f32, vel: vec3f, mark: f32 };
@group(1) @binding(0) var<storage, read> drops: array<Drop>;
@group(1) @binding(1) var vol_t: texture_2d<f32>;
@group(1) @binding(2) var vol_hit: texture_2d<f32>;

struct V {
  @builtin(position) pos: vec4f,
  @location(0) @interpolate(flat) color: vec4f,
  @location(1) uv: vec2f,       // across and along, in units of the radius
  @location(2) @interpolate(flat) len: f32, // half length of the core over the radius
  @location(3) @interpolate(flat) dist: f32,
};

fn hash(n: u32) -> f32 {
  var x = n * 747796405u + 2891336453u;
  x = ((x >> ((x >> 28u) + 4u)) ^ x) * 277803737u;
  return f32(((x >> 22u) ^ x) >> 8u) / 16777216.0;
}

@vertex fn vs_drops(@builtin(vertex_index) vi: u32, @builtin(instance_index) i: u32) -> V {
  let none = V(vec4f(0.0, 0.0, 2.0, 1.0), vec4f(0.0), vec2f(0.0), 0.0, 0.0);
  let a = drops[i * 16u];
  let l = g.n.w;
  let kind = i32(g.drops[5].w);
  // Radius, way drawn as a streak (both in reference lengths), one in so many is drawn, opacity.
  var look = array<vec4f, 4>(
    vec4f(0.0018, 0.060, 1.0, 0.62),
    vec4f(0.0028, 0.004, 1.0, 0.50),
    vec4f(0.0022, 0.012, 1.0, 0.70),
    vec4f(0.0052, 0.004, 3.0, 0.75))[kind];
  var color = array<vec3f, 4>(vec3f(0.55, 0.70, 0.95), vec3f(0.72, 0.82, 0.95), vec3f(1.0, 0.62, 0.27), vec3f(0.92, 0.95, 1.0))[kind];
  if i % u32(look.z) != 0u { return none; }
  let r = hash(i);
  let since = abs(a.age) - 1.0;
  var p = a.pos;
  var radius = look.x * l * mix(0.75, 1.3, r);
  var reach = a.vel * (0.5 * look.y * l * mix(0.8, 1.2, r));
  var alpha = look.w;
  if a.age < 0.0 {
    if a.mark <= 0.0 { return none; }
    // On the wall: rain bursts, the rest stays for a moment.
    let gone = (since - a.mark) * g.lo.w / l;
    let stay = select(0.25, 0.06, kind == 0);
    let t = gone / stay;
    if t >= 1.0 { return none; }
    p += a.vel * (0.4 * g.lo.w);
    reach = vec3f(0.0);
    if kind == 0 { radius *= 1.5 + 5.0 * sqrt(t); alpha *= 1.1; }
    alpha *= 1.0 - t;
  } else {
    alpha *= smoothstep(0.0, 0.06, since * g.lo.w / l);
  }
  let toeye = g.eye.xyz - p;
  let depth = -dot(toeye, g.fwd.xyz);
  if depth < g.fwd.w * 4.0 { return none; }
  let v = normalize(toeye);
  let px = depth * g.eye.w;
  // Never thinner than a pixel, and paler instead: nothing flickers.
  let w = max(radius, 0.9 * px);
  alpha *= min(radius / w, 1.0);
  let flat_reach = reach - v * dot(reach, v);
  let half = length(flat_reach);
  var dir = g.right.xyz;
  if half > 1e-6 { dir = flat_reach / half; }
  // Seen along its way a streak is a dot and would be too bright.
  if a.age > 0.0 {
    // The shower ends softly. Where in its cross-section a particle flies hardly changes on the way.
    let way = normalize(vec2f(1.0, -g.drops[2].w));
    let from_middle = p - g.drops[2].xyz;
    let s = abs(vec2f(dot(from_middle.xy, vec2f(-way.y, way.x)), from_middle.z));
    let rim = smoothstep(vec2f(0.0), vec2f(0.33 * l), g.drops[3].xy - s);
    alpha *= rim.x * rim.y;
  }
  let edge = min(p.y - g.lo.y, g.hi.x - p.x);
  if g.misc.z < 0.5 { alpha *= smoothstep(0.0, 0.25 * l, edge); }
  let mid = dot(0.5 * (g.lo + g.hi).xyz - g.eye.xyz, g.fwd.xyz);
  alpha *= clamp(0.95 - 0.5 * (depth - mid) / (0.5 * length(g.hi.xyz - g.lo.xyz)), 0.35, 1.2);
  // Very close ones would fill the picture.
  alpha *= smoothstep(4.0 * g.fwd.w, max(12.0 * g.fwd.w, 0.35 * l), depth);
  if alpha < 0.004 { return none; }
  if any(g.slice_op.xyz > vec3f(0.0)) && inside_box(p) { alpha *= slice_transmittance(p); }
  let uv = vec2f(f32(vi & 1u), f32(vi >> 1u)) * 2.0 - 1.0;
  let long = half + w;
  let q = p + dir * (uv.x * long) + cross(dir, v) * (uv.y * w);
  let light = 0.75 + 0.5 * (r - 0.5);
  return V(g.vp * vec4f(q, 1.0), vec4f(color * light, alpha), vec2f(uv.x * long / w, uv.y), half / w, length(toeye));
}
@fragment fn fs_drops(in: V) -> @location(0) vec4f {
  // Distance to the core line; a streak also fades towards its ends.
  let along = max(abs(in.uv.x) - in.len, 0.0);
  let s = in.uv.y * in.uv.y + along * along;
  let tail = 1.0 - 0.75 * smoothstep(0.0, 1.0, abs(in.uv.x) / (in.len + 1.0)) * step(0.5, in.len);
  var a = in.color.a * exp(-2.6 * s) * (1.0 - smoothstep(0.6, 1.0, s)) * tail;
  if g.vort.w > 0.5 {
    let c = vec2i(in.pos.xy) / vol_div(textureDimensions(vol_hit));
    if in.dist > textureLoad(vol_hit, c, 0).x { a *= 1.0 - textureLoad(vol_t, c, 0).a; }
  }
  return vec4f(in.color.rgb * a, a);
}
