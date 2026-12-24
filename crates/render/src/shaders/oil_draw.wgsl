// The lines of oil.wgsl, every link a strip of constant width on screen.
@group(1) @binding(0) var<storage, read> pts: array<vec4f>;

struct V { @builtin(position) pos: vec4f, @location(0) color: vec4f, @location(1) s: vec2f };

@vertex fn vs_oil(@builtin(vertex_index) vi: u32, @builtin(instance_index) i: u32) -> V {
  let none = V(vec4f(0.0, 0.0, 2.0, 1.0), vec4f(0.0), vec2f(0.0));
  let M = u32(g.oil.w);
  let k = i % M;
  if k + 1u >= M { return none; }
  let a = pts[i];
  let b = pts[i + 1u];
  if a.w < -2.0 || b.w < -2.0 { return none; }
  if min(dot(a.xyz - g.eye.xyz, g.fwd.xyz), dot(b.xyz - g.eye.xyz, g.fwd.xyz)) < g.fwd.w * 2.0 { return none; }
  let end = vi & 1u;
  let here = select(a, b, end == 1u);
  let toeye = g.eye.xyz - here.xyz;
  let v = normalize(toeye);
  let side = normalize(cross(b.xyz - a.xyz, v) + vec3f(1e-7, 0.0, 0.0));
  let px = dot(here.xyz - g.eye.xyz, g.fwd.xyz) * g.eye.w;
  // From a faint tail to the head, so that the direction can be read.
  let along = f32(k + end) / f32(M - 1u);
  let full = (0.4 + 0.6 * along) * max(g.res.y / 900.0, 0.7);
  // Thinner from far away, where they would hide the colours.
  let half = min(full, 0.0035 * g.n.w / px * (0.4 + 0.6 * along));
  let w = max(half, 0.35) + 0.5;
  let e = f32(vi >> 1u) * 2.0 - 1.0;
  var c = vec3f(0.012, 0.016, 0.024);
  // Bright on the dark end of the friction scale, and where it runs against the wind in the
  // colour that the scale has there.
  let strong = round(here.w / 4.0);
  if i32(g.misc.x) == 3 { c = mix(vec3f(0.62, 0.68, 0.76), c, smoothstep(9.0, 15.0, strong)); }
  c = mix(c, tint(-1.0) * 0.9, clamp((here.w - 4.0 * strong) * 0.5 + 0.5, 0.0, 1.0));
  // The mesh and the grid disagree a little about where the wall is.
  let near = g.vp * vec4f(here.xyz + v * min(0.8 * g.lo.w, 0.3 * length(toeye)), 1.0);
  var pos = g.vp * vec4f(here.xyz + side * w * px * e, 1.0);
  pos.z = near.z / near.w * pos.w;
  return V(pos, vec4f(c, (0.08 + 0.62 * along) * min(half / 0.35, 1.0)), vec2f(e * w, max(half, 0.35)));
}
@fragment fn fs_oil(in: V) -> @location(0) vec4f {
  let a = in.color.a * (1.0 - smoothstep(in.s.y - 0.5, in.s.y + 0.5, abs(in.s.x)));
  if a < 0.01 { discard; }
  return vec4f(in.color.rgb * a, a);
}
