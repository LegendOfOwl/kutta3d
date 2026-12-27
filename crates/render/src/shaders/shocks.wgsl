struct Veil {
  lo: vec3f,
  dx: f32,
  hi: vec3f,
  strength: f32,
  mix: f32,    // from the first moment to the second
  smoke: f32,  // 1 if there is volume smoke
};
@group(1) @binding(0) var<uniform> veil: Veil;
@group(1) @binding(1) var first_t: texture_3d<f32>;
@group(1) @binding(2) var second_t: texture_3d<f32>;
@group(1) @binding(3) var depth_t: texture_depth_multisampled_2d;
@group(1) @binding(4) var vol_t: texture_2d<f32>;
@group(1) @binding(5) var vol_hit: texture_2d<f32>;

struct Full { @builtin(position) pos: vec4f, @location(0) ndc: vec2f };
@vertex fn vs_full(@builtin(vertex_index) i: u32) -> Full {
  let p = vec2f(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0;
  return Full(vec4f(p, 0.0, 1.0), p);
}

fn strength_at(p: vec3f) -> f32 {
  let at = (p - veil.lo) / (veil.hi - veil.lo);
  // Shocks stand still while the wind goes through them, so the moments are blended where they are.
  return mix(textureSampleLevel(first_t, lin, at, 0.0).x, textureSampleLevel(second_t, lin, at, 0.0).x, veil.mix);
}

// Light that a shock bends towards the eye: a thin veil, bright where one looks along it.
@fragment fn fs_shocks(in: Full) -> @location(0) vec4f {
  let px = vec2i(in.pos.xy);
  let dir = normalize(g.fwd.xyz + g.right.xyz * in.ndc.x * g.right.w + g.up.xyz * in.ndc.y * g.up.w);
  let d = textureLoad(depth_t, px, 0);
  let scene = select(1e6, g.fwd.w / max(d, 1e-9) / dot(dir, g.fwd.xyz), d > 0.0);
  let eye = g.eye.xyz;
  let inv = 1.0 / select(dir, vec3f(1e-7), abs(dir) < vec3f(1e-7));
  let ta = (veil.lo - eye) * inv;
  let tb = (veil.hi - eye) * inv;
  let t0 = max(max(max(min(ta.x, tb.x), min(ta.y, tb.y)), min(ta.z, tb.z)), g.fwd.w);
  let t1 = min(min(min(max(ta.x, tb.x), max(ta.y, tb.y)), max(ta.z, tb.z)), scene);
  if t1 <= t0 { discard; }
  // What lies behind the front of the smoke shows only through it. Thin smoke has no front.
  let small = px / vol_div(textureDimensions(vol_t));
  let front = select(1e6, textureLoad(vol_hit, small, 0).x, veil.smoke > 0.5);
  let smoke = textureLoad(vol_t, small, 0).a;
  let through = 1.0 - select(0.0, smoke * smoothstep(0.4, 0.8, smoke), veil.smoke > 0.5);
  let h = 0.8 * veil.dx;
  let middle = 0.5 * (veil.lo + veil.hi);
  let reach = 0.5 * (veil.hi - veil.lo);
  var t = t0 + h * fract(52.9829189 * fract(dot(in.pos.xy, vec2f(0.06711056, 0.00583715))));
  var light = 0.0;
  var trans = 1.0;
  for (var i = 0; i < 900 && t < t1; i++) {
    let p = eye + dir * t;
    let s = strength_at(p);
    if s > 0.15 {
      // They end softly well before the box, around its axis.
      let away = length((p.yz - middle.yz) / reach.yz);
      let along = (p.x - veil.lo.x) / (veil.hi.x - veil.lo.x);
      let near = 1.0 - min(away * away, 1.0);
      let fade = near * near * near * (1.0 - smoothstep(0.80, 0.99, along));
      let a = 1.0 - exp(-0.32 * s * s * s * smoothstep(0.15, 0.35, s) * veil.strength * fade);
      light += trans * a * select(1.0, through, t > front);
      trans *= 1.0 - 0.6 * a;
    }
    t += h;
  }
  // In the dark even this little would show as an edge.
  if light < 0.0001 { discard; }
  return vec4f(light * vec3f(0.62, 0.80, 1.0), 0.6 * min(light, 1.0));
}
