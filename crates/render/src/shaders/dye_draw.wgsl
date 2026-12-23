struct Grain { pos: vec3f, age: f32, vel: vec3f, tag: f32 };
@group(1) @binding(0) var<storage, read> grains: array<Grain>;
@group(1) @binding(1) var vol_t: texture_2d<f32>;
@group(1) @binding(2) var vol_hit: texture_2d<f32>;
@group(1) @binding(3) var depth_t: texture_depth_multisampled_2d;
@group(1) @binding(4) var light_t: texture_3d<f32>;

struct V {
  @builtin(position) pos: vec4f,
  @location(0) @interpolate(flat) color: vec3f,
  @location(1) @interpolate(flat) tau: vec2f, // optical depth; weight of the colour
  @location(2) uv: vec2f,
  @location(3) @interpolate(flat) depth: f32,
};

// A grain is a short soft streak along its path, never thinner than a pixel;
// its optical depth pays for any extra size.
@vertex fn vs_dye(@builtin(vertex_index) vi: u32, @builtin(instance_index) i: u32) -> V {
  let none = V(vec4f(0.0, 0.0, 2.0, 1.0), vec3f(0.0), vec2f(0.0), vec2f(0.0), 0.0);
  let a = grains[i];
  if a.age < 0.0 { return none; }
  let toeye = g.eye.xyz - a.pos;
  let depth = -dot(toeye, g.fwd.xyz);
  if depth < g.fwd.w * 4.0 { return none; }
  let clip = g.vp * vec4f(a.pos, 1.0);
  if any(abs(clip.xy) > vec2f(1.05 * clip.w)) { return none; }
  let v = normalize(toeye);
  let speed = length(a.vel);
  let along = a.vel / max(speed, 1e-4);
  // Half length: what the grain covers in half a cell of flow.
  let reach = a.vel * 0.5 * g.lo.w;
  let flat_reach = reach - v * dot(reach, v);
  let px = depth * g.eye.w;
  let age = (a.age - 1.0) / g.dye.y;
  // Dye diffuses: old grains are wider and thinner.
  let w = max(g.dye2.y * (1.0 + 1.6 * sqrt(age)), 0.8 * px);
  var dir = g.right.xyz;
  if length(flat_reach) > 1e-6 { dir = normalize(flat_reach); }
  let l = length(flat_reach) + w;
  let side = cross(dir, v);
  let uv = vec2f(f32(vi & 1u), f32(vi >> 1u)) * 2.0 - 1.0;
  let q = a.pos + dir * (uv.x * l) + side * (uv.y * w);

  var tau = g.dye2.x * g.dye2.y * g.dye2.y / (w * l);
  // Dye piles up where the air barely moves; let what moves stand out.
  tau *= mix(0.25, 1.0, smoothstep(0.05, 0.7, speed));
  tau *= smoothstep(0.0, 0.02, age) * (1.0 - smoothstep(0.7, 1.0, age));
  tau *= 1.0 - smoothstep(0.90, 0.99, (a.pos.x - g.lo.x) / (g.hi.x - g.lo.x));
  if tau <= 0.0 { return none; }
  if any(g.slice_op.xyz > vec3f(0.0)) { tau *= slice_transmittance(a.pos); }
  if g.vort.w > 0.5 {
    let at = (clip.xy / clip.w * vec2f(0.5, -0.5) + 0.5) * g.res.xy;
    let c = clamp(vec2i(at), vec2i(0), vec2i(g.res.xy) - 1) / vol_div(textureDimensions(vol_hit));
    if length(toeye) > textureLoad(vol_hit, c, 0).x { tau *= 1.0 - textureLoad(vol_t, c, 0).a; }
  }

  let white = vec3f(0.78, 0.84, 0.92);
  var c = white;
  if g.dye2.z > 1.5 {
    c = mix(white, tint(a.tag) * 1.2, 0.85);
  } else if g.dye2.z > 0.5 {
    c = mix(speed_map(speed * 0.5), white, 0.10) * 1.15;
  } else {
    let s = swirl(a.pos).x / (0.45 * g.slice_field.w);
    c = mix(white, tint(s) * 1.2, 0.9 * smoothstep(0.1, 1.2, abs(s)));
  }
  // Lit like thin fibres, so a sheet shows which way it turns.
  let key = key_light();
  let lt = dot(key, along);
  let lit = textureSampleLevel(light_t, lin, (a.pos - g.lo.xyz) / (g.hi.xyz - g.lo.xyz), 0.0);
  let sun = max(exp(-0.9 * lit.x), 0.35 * exp(-0.25 * lit.x));
  let light = 0.15 + 0.25 * lit.y + 0.75 * sqrt(max(1.0 - lt * lt, 0.0)) * sun;
  let mid = dot(0.5 * (g.lo + g.hi).xyz - g.eye.xyz, g.fwd.xyz);
  let haze = clamp(0.95 - 0.45 * (depth - mid) / (0.5 * length(g.hi.xyz - g.lo.xyz)), 0.45, 1.25);
  // Near grains count for more of the colour: order-independent, yet the wake
  // keeps its front layer instead of averaging to grey.
  let front = exp(clamp(-2.2 * (depth - mid) / g.n.w, -6.0, 6.0));
  return V(g.vp * vec4f(q, 1.0), c * light * haze, vec2f(tau, tau * front), uv, depth);
}
struct Sum { @location(0) color: vec4f, @location(1) tau: vec4f };
@fragment fn fs_dye(in: V) -> Sum {
  // Reversed depth: z = near / view depth.
  if textureLoad(depth_t, vec2i(in.pos.xy), 0) > g.fwd.w / in.depth { discard; }
  let s = exp(-2.5 * dot(in.uv, in.uv));
  return Sum(vec4f(in.color, 1.0) * in.tau.y * s, vec4f(in.tau.x * s, 0.0, 0.0, 0.0));
}
