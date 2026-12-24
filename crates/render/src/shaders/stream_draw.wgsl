@group(1) @binding(0) var<storage, read> pts: array<vec4f>;

struct V { @builtin(position) pos: vec4f, @location(0) color: vec3f, @location(1) side: vec3f, @location(2) toeye: vec3f, @location(3) s: vec3f };

fn tail(p: vec4f) -> vec2f { return unpack2x16float(bitcast<u32>(p.w)); }

@vertex fn vs_stream(@builtin(vertex_index) vi: u32, @builtin(instance_index) i: u32) -> V {
  let none = V(vec4f(0.0, 0.0, 2.0, 1.0), vec3f(0.0), vec3f(0.0), vec3f(0.0), vec3f(0.0));
  let M = u32(g.stream.x);
  let k = i % M;
  if k + 1u >= M { return none; }
  let a = pts[i];
  let b = pts[i + 1u];
  if tail(a).x < 0.0 || tail(b).x < 0.0 { return none; }
  // A link is dropped as a whole or not at all: moving just one end away
  // would draw a spike across the screen.
  if min(dot(a.xyz - g.eye.xyz, g.fwd.xyz), dot(b.xyz - g.eye.xyz, g.fwd.xyz)) < g.fwd.w * 2.0 { return none; }
  let end = vi & 1u;
  let here = select(a, b, end == 1u);
  var t = b.xyz - a.xyz;
  let j = i + end;
  let kj = k + end;
  if kj > 0u && kj + 1u < M && tail(pts[j + 1u]).x >= 0.0 { t = pts[j + 1u].xyz - pts[j - 1u].xyz; }
  let toeye = g.eye.xyz - here.xyz;
  let depth = -dot(toeye, g.fwd.xyz);
  let v = normalize(toeye);
  let side = normalize(cross(t, v) + vec3f(1e-7, 0.0, 0.0));
  let px = depth * g.eye.w;
  // Rounded start at the wire.
  let r = min(g.stream.y, 0.35 * g.lo.w) * smoothstep(-1.0, 6.0, f32(kj));
  let w = max(r, 0.7 * px) + 0.5 * px;
  let e = f32(vi >> 1u) * 2.0 - 1.0;
  let q = tail(here);
  let phase = fract((q.y - g.stream.w) / 0.9 + 0.37 * f32(i / M));
  // Comets that run along the lines at the speed of the air.
  let comet = exp(-9.0 * phase);
  let pulse = 1.0 + g.stream.z * (3.2 * comet - 0.55);
  let c = mix(stream_map(q.x), vec3f(1.0), 0.35 * g.stream.z * comet) * pulse;
  let calm = 1.0 - smoothstep(0.03, 0.30, abs(q.x - g.wind.x));
  let fade = min(1.0, max(r, 0.35 * px) / (0.7 * px)) * mix(1.0, 0.55, calm * (1.0 - g.stream.z * comet)) * smoothstep(0.0, 24.0, f32(kj)) * (1.0 - smoothstep(0.80, 0.99, (here.x - g.lo.x) / (g.hi.x - g.lo.x)));
  return V(g.vp * vec4f(here.xyz + side * w * e, 1.0), c, side, toeye, vec3f(e * w / px, w / px, fade));
}
@fragment fn fs_stream(in: V) -> @location(0) vec4f {
  // Shade the flat ribbon as a tube.
  let r = in.s.y - 0.5;
  let x = clamp(in.s.x / r, -1.0, 1.0);
  let v = normalize(in.toeye);
  let n = normalize(normalize(in.side) * x + v * sqrt(1.0 - x * x));
  let key = normalize(g.right.xyz * -0.5 + g.up.xyz * 0.8 - g.fwd.xyz * 0.5);
  let d = 0.38 + 0.72 * max(dot(n, key), 0.0);
  let s = pow(max(dot(n, normalize(key + v)), 0.0), 30.0) * 0.22;
  let a = in.s.z * (1.0 - smoothstep(r - 0.5, r + 0.5, abs(in.s.x)));
  if a < 0.01 { discard; }
  return vec4f((in.color * d + s) * a, a);
}
