// Bloom chain and the final picture.
@group(1) @binding(0) var src: texture_2d<f32>;
@group(1) @binding(1) var bloom_t: texture_2d<f32>;
@group(1) @binding(2) var mask_t: texture_2d<f32>;

struct Full { @builtin(position) pos: vec4f, @location(0) uv: vec2f };
@vertex fn vs_full(@builtin(vertex_index) i: u32) -> Full {
  let p = vec2f(f32((i << 1u) & 2u), f32(i & 2u));
  return Full(vec4f(p * 2.0 - 1.0, 0.0, 1.0), vec2f(p.x, 1.0 - p.y));
}
fn box13(uv: vec2f) -> vec3f {
  let t = 1.0 / vec2f(textureDimensions(src));
  var c = textureSampleLevel(src, lin, uv, 0.0).rgb * 0.5;
  for (var k = 0; k < 4; k++) {
    let o = vec2f(f32(k & 1), f32(k >> 1)) * 2.0 - 1.0;
    c += textureSampleLevel(src, lin, uv + o * t, 0.0).rgb * 0.125;
  }
  return c;
}
@fragment fn fs_bright(in: Full) -> @location(0) vec4f {
  let c = min(box13(in.uv), vec3f(8.0));
  let l = max(c.r, max(c.g, c.b));
  // A soft knee: only what is close to white, or a saturated peak, glows.
  return vec4f(c * smoothstep(0.5, 1.5, l), 1.0);
}
@fragment fn fs_down(in: Full) -> @location(0) vec4f { return vec4f(box13(in.uv), 1.0); }
@fragment fn fs_up(in: Full) -> @location(0) vec4f {
  let t = 1.0 / vec2f(textureDimensions(src));
  var c = vec3f(0.0);
  for (var y = -1; y <= 1; y++) { for (var x = -1; x <= 1; x++) {
    c += textureSampleLevel(src, lin, in.uv + vec2f(f32(x), f32(y)) * t, 0.0).rgb * f32((2 - abs(x)) * (2 - abs(y)));
  } }
  return vec4f(c / 16.0, 1.0);
}

// Identity up to 0.7, then a shoulder: colour maps match their legends and
// highlights still roll off.
fn tone(c: vec3f) -> vec3f {
  let a = 0.7;
  let x = max(c, vec3f(0.0));
  let y = (x - a) / (1.0 - a);
  return select(x, a + (1.0 - a) * y / (1.0 + y * 0.75), x > vec3f(a));
}
@fragment fn fs_final(in: Full) -> @location(0) vec4f {
  var c = textureLoad(src, vec2i(in.pos.xy), 0).rgb;
  c += textureSampleLevel(bloom_t, lin, in.uv, 0.0).rgb * g.post.y * 0.22;
  let q = in.uv * 2.0 - 1.0;
  let r2 = dot(q, q) * 0.5;
  c *= g.post.x * (1.0 - g.post.z * smoothstep(0.25, 1.15, r2) * 0.8);
  var s = to_srgb(clamp(tone(c), vec3f(0.0), vec3f(1.0)));
  if g.post.w > 0.5 {
    let m = textureSampleLevel(mask_t, lin, in.uv, 0.0).r;
    var e = 0.0;
    for (var k = 0; k < 16; k++) {
      let a = 6.2831853 * f32(k) / 16.0;
      let rad = select(1.1, 2.2, (k & 1) == 0);
      e = max(e, textureSampleLevel(mask_t, lin, in.uv + vec2f(cos(a), sin(a)) * rad * g.res.zw, 0.0).r);
    }
    s = mix(s, vec3f(0.62, 0.86, 1.0), clamp(e - m, 0.0, 1.0) * 0.95);
  }
  // Half a step of fixed noise removes banding from the dark gradients.
  let n = fract(52.9829189 * fract(dot(in.pos.xy, vec2f(0.06711056, 0.00583715))));
  return vec4f(clamp(s + (n - 0.5) / 255.0, vec3f(0.0), vec3f(1.0)), 1.0);
}
