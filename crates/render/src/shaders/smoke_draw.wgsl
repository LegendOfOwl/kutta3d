@group(1) @binding(0) var<storage, read> nodes: array<vec4f>;
@group(1) @binding(1) var vol_t: texture_2d<f32>;
@group(1) @binding(2) var vol_hit: texture_2d<f32>;

struct V { @builtin(position) pos: vec4f, @location(0) color: vec3f, @location(1) a: f32, @location(2) s: f32, @location(3) dist: f32 };

@vertex fn vs_smoke(@builtin(vertex_index) vi: u32, @builtin(instance_index) i: u32) -> V {
  let none = V(vec4f(0.0, 0.0, 2.0, 1.0), vec3f(0.0), 0.0, 0.0, 0.0);
  let K = u32(g.smoke.x);
  let base = i - i % K;
  let k = i % K;
  let a = nodes[i];
  let b = nodes[base + (k + 1u) % K];
  // Also rejects the link from the oldest node to the newest.
  if a.w < 0.0 || b.w < 0.0 || b.w < a.w { return none; }
  // A link is dropped as a whole or not at all: moving just one end away
  // would draw a spike across the screen.
  if min(dot(a.xyz - g.eye.xyz, g.fwd.xyz), dot(b.xyz - g.eye.xyz, g.fwd.xyz)) < g.fwd.w * 2.0 { return none; }
  let end = (vi & 1u) == 1u;
  let here = select(a, b, end);
  var before = nodes[base + select((k + K - 1u) % K, k, end)];
  var after = nodes[base + select((k + 1u) % K, (k + 2u) % K, end)];
  if before.w < 0.0 || before.w > here.w { before = here; }
  if after.w < 0.0 || after.w < here.w { after = here; }
  let p = here.xyz;
  let toeye = g.eye.xyz - p;
  let depth = -dot(toeye, g.fwd.xyz);
  let t = after.xyz - before.xyz;
  let len = length(t);
  let rest = g.smoke.y / f32(K) * g.lo.w * select(2.0, 1.0, all(before == here) || all(after == here));
  let stretch = len / rest;
  // The link's own length too: a zigzag hides in the average.
  let torn = max(stretch, distance(a.xyz, b.xyz) * f32(K) / (g.smoke.y * g.lo.w));
  let dir = t / max(len, 1e-9);
  let v = normalize(toeye);
  let side = cross(dir, v);
  let sl = max(length(side), 1e-4);
  // Diffusion: strands widen slowly with age.
  let age = (here.w - 1.0) / g.smoke.y;
  let radius = g.smoke2.x * (0.42 + 1.1 * sqrt(age));
  let px = depth * g.eye.w;
  let w = max(radius, 0.85 * px);
  let q = p + side / sl * (w * (f32(vi >> 1u) * 2.0 - 1.0));

  let strands = g.rake_size.w;
  var alpha = g.smoke2.y * 0.62 / pow(strands, 0.62) * min(radius / w, 1.0);
  // The same smoke over a longer thread is thinner. Badly torn links vanish.
  alpha *= min(1.25, 1.0 / max(stretch, 0.4)) * (1.0 - smoothstep(3.0, 7.0, torn));
  // Threads seen end-on would pile up into dots.
  alpha *= mix(0.35, 1.0, clamp(sl * 1.6, 0.0, 1.0));
  alpha *= 1.0 - smoothstep(0.80, 0.98, age);
  alpha *= 1.0 - smoothstep(0.93, 1.0, (p.x - g.lo.x) / (g.hi.x - g.lo.x));
  if alpha > 0.001 { alpha *= slice_transmittance(p); }

  // Lines lit like thin cylinders show the turn of a vortex.
  let key = normalize(g.right.xyz * -0.45 + g.up.xyz * 0.9 - g.fwd.xyz * 0.35);
  let lt = dot(key, dir);
  let light = 0.50 + 0.62 * sqrt(max(1.0 - lt * lt, 0.0));
  let mid = dot(0.5 * (g.lo + g.hi).xyz - g.eye.xyz, g.fwd.xyz);
  let haze = clamp(0.92 - 0.45 * (depth - mid) / (0.5 * length(g.hi.xyz - g.lo.xyz)), 0.45, 1.25);
  let white = vec3f(0.80, 0.86, 0.93);
  var c = white;
  if g.smoke2.z > 2.5 {
    // From a recording, see tape_play.wgsl.
    let speed = nodes[K * u32(g.rake_size.w) * u32(g.rake_size.z) + select(i, base + (k + 1u) % K, end)].x;
    c = mix(speed_map(speed * 0.5), white, 0.10) * 1.15;
  } else if g.smoke2.z > 1.5 {
    let s = swirl(p);
    let m = clamp(s.x / (0.45 * g.slice_field.w), -1.0, 1.0);
    c = mix(white, tint(m) * 1.25, smoothstep(0.08, 0.6, abs(m)));
  } else if g.smoke2.z > 0.5 {
    c = mix(speed_map(length(flow(p).xyz) * 0.5), white, 0.10) * 1.15;
  }
  return V(g.vp * vec4f(q, 1.0), c * light * haze, alpha, f32(vi >> 1u) * 2.0 - 1.0, length(toeye));
}
@fragment fn fs_smoke(in: V) -> @location(0) vec4f {
  var a = in.a * exp(-3.2 * in.s * in.s);
  // Behind a translucent vortex surface.
  if g.vort.w > 0.5 {
    let c = vec2i(in.pos.xy) / vol_div(textureDimensions(vol_hit));
    if in.dist > textureLoad(vol_hit, c, 0).x { a *= 1.0 - textureLoad(vol_t, c, 0).a; }
  }
  a = clamp(a, 0.0, 0.95);
  return vec4f(in.color * a, a);
}
