// The gathered dye as one translucent layer.
@group(1) @binding(0) var sum_t: texture_2d<f32>;
@group(1) @binding(1) var tau_t: texture_2d<f32>;

@vertex fn vs_full(@builtin(vertex_index) i: u32) -> @builtin(position) vec4f {
  return vec4f(vec2f(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0, 0.0, 1.0);
}
@fragment fn fs_dye_over(@builtin(position) pos: vec4f) -> @location(0) vec4f {
  let px = vec2i(pos.xy);
  let tau = textureLoad(tau_t, px, 0).r;
  if tau < 0.002 { discard; }
  let s = textureLoad(sum_t, px, 0);
  // Dye between this pixel and the key light, up and to the left.
  var above = 0.0;
  for (var k = 1; k <= 4; k++) {
    let q = clamp(px + vec2i(-k, -2 * k) * 2, vec2i(0), vec2i(g.res.xy) - 1);
    above += textureLoad(tau_t, q, 0).r * 0.25;
  }
  let shade = mix(0.55, 1.15, exp(-0.9 * above));
  let a = 0.97 * (1.0 - exp(-tau));
  return vec4f(s.rgb / max(s.a, 1e-6) * shade * a, a);
}
