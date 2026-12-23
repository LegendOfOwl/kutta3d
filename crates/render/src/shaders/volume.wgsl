// Ray march of the vortices (fog, and everything on very large outputs, at half
// resolution), then a depth-aware resolve.
@group(1) @binding(0) var peak_t: texture_3d<f32>;
@group(1) @binding(1) var depth_t: texture_depth_multisampled_2d;
@group(1) @binding(2) var vol_t: texture_2d<f32>;
@group(1) @binding(3) var vol_hit: texture_2d<f32>;
@group(1) @binding(4) var show_t: texture_3d<f32>;
@group(1) @binding(5) var light_t: texture_3d<f32>;

// See `cs_show`. The mirror only matters for the sense.
fn show_at(p: vec3f) -> vec4f {
  let s = textureSampleLevel(show_t, lin, (cell_of(p) + 0.5) / g.n.xyz, 0.0);
  return vec4f(s.xy, s.z * flip(p), s.w);
}

struct Full { @builtin(position) pos: vec4f, @location(0) ndc: vec2f };
@vertex fn vs_full(@builtin(vertex_index) i: u32) -> Full {
  let p = vec2f(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0;
  return Full(vec4f(p, 0.0, 1.0), p);
}
fn ray_dir(ndc: vec2f) -> vec3f {
  return normalize(g.fwd.xyz + g.right.xyz * ndc.x * g.right.w + g.up.xyz * ndc.y * g.up.w);
}
// Depth buffer value to distance along a ray.
fn ray_dist(d: f32, dir: vec3f) -> f32 {
  return select(1e6, g.fwd.w / max(d, 1e-9) / dot(dir, g.fwd.xyz), d > 0.0);
}

// Coloured by the sense of rotation about the wind axis, pale otherwise.
// s: share of the wind axis in the vorticity, signed.
fn sense(s: f32) -> vec3f {
  return mix(vec3f(0.36, 0.42, 0.50), tint(s), smoothstep(0.15, 0.75, abs(s)));
}

// Vapour is pale; the sense of rotation only tints it.
fn vapour(s: f32) -> vec3f {
  return mix(vec3f(0.80, 0.84, 0.90), mist(s), g.vort2.y * smoothstep(0.1, 0.9, abs(s)));
}

// Light left behind the slice planes that lie before `t`. Each counts once.
fn through_planes(light: f32, at: ptr<function, vec3f>, alpha: vec3f, t: f32) -> f32 {
  let passed = *at < vec3f(t);
  let k = select(vec3f(1.0), 1.0 - alpha, passed);
  *at = select(*at, vec3f(1e9), passed);
  return light * k.x * k.y * k.z;
}

struct Out { @location(0) color: vec4f, @location(1) hit: vec2f };
@fragment fn fs_volume(in: Full) -> Out {
  let DIV = select(1, 2, g.res.x * g.res.y > 3.2e6);
  let px = min(vec2i(in.pos.xy) * DIV, vec2i(g.res.xy) - 1);
  let ndc = (vec2f(px) + 0.5) * g.res.zw * vec2f(2.0, -2.0) + vec2f(-1.0, 1.0);
  let dir = ray_dir(ndc);
  let scene = ray_dist(textureLoad(depth_t, px, 0), dir);
  let eye = g.eye.xyz;
  let inv = 1.0 / select(dir, vec3f(1e-7), abs(dir) < vec3f(1e-7));
  let ta = (g.lo.xyz - eye) * inv;
  let tb = (g.hi.xyz - eye) * inv;
  let t0 = max(max(max(min(ta.x, tb.x), min(ta.y, tb.y)), min(ta.z, tb.z)), g.fwd.w);
  let t1 = min(min(min(max(ta.x, tb.x), max(ta.y, tb.y)), max(ta.z, tb.z)), scene);
  var out = Out(vec4f(0.0), vec2f(1e6, scene));
  if t1 <= t0 { return out; }

  // Slice planes in the way dim everything behind them.
  var plane_t = vec3f(1e9);
  var plane_a = vec3f(0.0);
  for (var k = 0; k < 3; k++) {
    if g.slice_op[k] <= 0.0 { continue; }
    let t = (g.slice_pos[k] - eye[k]) * inv[k];
    if t <= 0.0 || t >= scene * 1.001 { continue; }
    let q = put(eye + dir * t, k, g.slice_pos[k]);
    if any(q < g.lo.xyz) || any(q > g.hi.xyz) || phi_cell(vec3i(round(cell_of(q)))) < 0.0 { continue; }
    plane_t = put(plane_t, k, t);
    plane_a = put(plane_a, k, slice_alpha(k, q, slice_value(k, q)));
  }

  let dx = g.lo.w;
  let fog = g.vort.w > 1.5;
  let weak = g.vort2.x > 0.0;
  let h = select(1.0, 0.8 * g.vort2.z, fog) * dx;
  let last = vec3i(textureDimensions(peak_t)) - 1;
  // Interleaved gradient noise hides the steps of the march.
  let jitter = select(0.5, fract(52.9829189 * fract(dot(in.pos.xy, vec2f(0.06711056, 0.00583715)))), fog);
  let key = normalize(g.right.xyz * -0.5 + g.up.xyz * 0.8 - g.fwd.xyz * 0.5);
  var t = t0 + h * jitter;
  var prev = vec2f(-1e4);
  var before = prev;
  var veils = 0;
  var tp = t0;
  var col = vec3f(0.0);
  var trans = 1.0;
  let far = 0.5 * length(g.hi.xyz - g.lo.xyz);
  let mid_t = dot(0.5 * (g.lo + g.hi).xyz - eye, dir);
  for (var i = 0; i < 640 && t < t1 && trans > 0.06; i++) {
    let p = eye + dir * t;
    let c = cell_of(p);
    var cd = dir / dx;
    if mirrored() && p.z < 0.0 { cd.z = -cd.z; }
    let brick = clamp(vec3i(floor(c / 8.0)), vec3i(0), last);
    let pk = textureLoad(peak_t, brick, 0);
    let calm = select(pk.x < 1.0 && (!weak || pk.y < 1.0), pk.w < g.vort.z, fog);
    if calm {
      // The first brick reaches down to the box face at -0.5.
      let lo = select(vec3f(brick) * 8.0, vec3f(-0.5), brick == vec3i(0));
      let hi = vec3f(brick + 1) * 8.0;
      let e = (select(lo, hi, cd > vec3f(0.0)) - c) / select(cd, vec3f(1e-6), abs(cd) < vec3f(1e-6));
      tp = t;
      t += max(min(e.x, min(e.y, e.z)), 0.0) + 0.02 * dx;
      prev = vec2f(-1e4);
      before = prev;
      continue;
    }
    let s = show_at(p);
    var fade = 1.0 - smoothstep(0.90, 0.985, (p.x - g.lo.x) / (g.hi.x - g.lo.x));
    if fog {
      // The far field is held still at the faces of the box; what piles up there is no eddy.
      var side = min(p.y - g.lo.y, g.hi.y - p.y);
      if g.misc.z > 0.5 { side = g.hi.y - p.y; }
      side = min(side, min(g.hi.z - p.z, p.z - g.lo.z));
      fade *= smoothstep(2.0, 14.0, side / dx);
      trans = through_planes(trans, &plane_t, plane_a, t);
      let rho = murk(s) * fade * smoothstep(1.8, 4.5, phi_at(p));
      if rho > 1e-3 {
        let a = 1.0 - exp(-rho * h / dx);
        let l = textureSampleLevel(light_t, lin, (p - g.lo.xyz) / (g.hi.xyz - g.lo.xyz), 0.0);
        // Light that scattered a few times goes deeper than the direct beam.
        let sun = max(exp(-1.1 * l.x), 0.35 * exp(-0.28 * l.x));
        // Thin edges scatter forward and glow a little.
        let powder = 1.0 - 0.45 * exp(-3.0 * rho);
        let haze = clamp(0.95 - 0.40 * (t - mid_t) / far, 0.5, 1.2);
        col += trans * a * haze * vapour(s.z) * (vec3f(1.05, 1.0, 0.93) * sun * powder * 1.25 + vec3f(0.20, 0.25, 0.34) * l.y);
        trans *= 1.0 - a;
        if trans < 0.6 && out.hit.x > 1e5 { out.hit.x = t; }
      }
    } else {
      // Only the faces turned to the eye: the back of every tube on top of
      // its front is what turns a dense wake to mush. The weak level encloses
      // the strong one, so it comes first.
      for (var level = 1; level >= 0; level--) {
        // A few veils say it all, and each one costs a good part of a march.
        if (level == 1 && (!weak || veils > 2)) || prev[level] >= 1.0 { continue; }
        // A calm brick ended here: start from just before it.
        var lo = vec2f(tp, prev[level]);
        if lo.y < -9e3 { lo = vec2f(max(t - h, t0), min(show_at(eye + dir * max(t - h, t0))[level], 0.99)); }
        var hi = vec2f(t, s[level]);
        if hi.y < 1.0 {
          // Grazed between two samples: without the peak of the parabola
          // through the last three, outlines come out ragged.
          let a = before[level];
          let m = prev[level];
          if a < -9e3 || m <= max(a, hi.y) { continue; }
          let o = 0.5 * (a - hi.y) / (a - 2.0 * m + hi.y);
          lo = vec2f(tp - h, a);
          hi = vec2f(tp + o * h, m - 0.25 * (a - hi.y) * o);
          if hi.y < 1.0 { continue; }
        }
        var u = t;
        let strong = level == 0;
        for (var k = 0; k < 2; k++) {
          u = mix(lo.x, hi.x, clamp((1.0 - lo.y) / (hi.y - lo.y), 0.05, 0.95));
          var m = 0.0;
          if strong { m = eddies(swirl_cubic(eye + dir * u)).x; } else { m = show_at(eye + dir * u).y; }
          if m < 1.0 { lo = vec2f(u, m); } else { hi = vec2f(u, m); }
        }
        u = mix(lo.x, hi.x, clamp((1.0 - lo.y) / (hi.y - lo.y), 0.0, 1.0));
        trans = through_planes(trans, &plane_t, plane_a, u);
        let x = eye + dir * u;
        let e = vec2f(dx, 0.0);
        let gr = vec3f(
          show_at(x + e.xyy)[level] - show_at(x - e.xyy)[level],
          show_at(x + e.yxy)[level] - show_at(x - e.yxy)[level],
          show_at(x + e.yyx)[level] - show_at(x - e.yyx)[level]);
        var n = -normalize(gr + vec3f(1e-6));
        if dot(n, dir) > 0.0 { n = normalize(n - 1.02 * dot(n, dir) * dir); }
        let w = show_at(x);
        // The attached boundary layer would wrap the model in a grey film.
        let across = smoothstep(0.1, 0.7, abs(w.z));
        let film = mix(smoothstep(1.5, 4.0, phi_at(x)), 1.0, across);
        let f = pow(1.0 - clamp(-dot(n, dir), 0.0, 1.0), 2.0);
        // Neighbours block the sky and the key light: this is what separates
        // one tube from the next in a dense wake.
        var sky = 0.0;
        var shade = 0.0;
        for (var k = 0; k < 4 && strong; k++) {
          let r = array<f32, 4>(1.5, 3.2, 6.0, 10.0)[k];
          sky += clamp(show_at(x + n * r * dx).x, 0.0, 1.0) * array<f32, 4>(0.30, 0.28, 0.24, 0.18)[k];
          shade += clamp(show_at(x + (key * r * 1.4 + n * 0.8) * dx).x, 0.0, 1.0);
        }
        let ao = 1.0 - 0.75 * sky;
        let sun = exp(-0.9 * shade) * clamp(dot(n, key) * 0.75 + 0.25, 0.0, 1.0);
        let spec = pow(max(dot(n, normalize(key - dir)), 0.0), 48.0) * exp(-1.5 * shade);
        let haze = clamp(0.95 - 0.40 * (u - mid_t) / far, 0.5, 1.2);
        let solid = 1.0 - pow(1.0 - min(g.vort.y, 0.999), 3.3);
        let thin = g.vort2.x * mix(0.16, 0.75, f);
        let a = clamp(select(thin, solid, strong) * mix(0.40, 1.0, across) * film, 0.0, 1.0) * fade;
        col += trans * a * haze * (sense(w.z) * ((0.30 + 0.22 * f) * ao + 0.85 * sun) + vec3f(0.25) * spec);
        trans *= 1.0 - a;
        if !strong { veils++; }
        if a > 0.25 { out.hit.x = min(out.hit.x, u); }
      }
    }
    before = prev;
    prev = s.xy;
    tp = t;
    t += h;
  }
  // Planes behind the last sample do not belong to the volume's alpha, and
  // planes in front only dim it: they were already drawn.
  var seen = 1.0;
  for (var k = 0; k < 3; k++) { if plane_a[k] > 0.0 && plane_t[k] > 1e8 { seen *= 1.0 - plane_a[k]; } }
  out.color = vec4f(col, clamp(seen - trans, 0.0, 1.0));
  return out;
}

@fragment fn fs_composite(in: Full, @builtin(sample_index) si: u32) -> @location(0) vec4f {
  let px = vec2i(in.pos.xy);
  let dir = ray_dir(in.ndc);
  let d = ray_dist(textureLoad(depth_t, px, i32(si)), dir);
  let lim = vec2i(textureDimensions(vol_t)) - 1;
  // Texel k sits on output pixel DIV * k.
  let div = vol_div(textureDimensions(vol_t));
  let b = px / div;
  let f = vec2f(px % div) / f32(div);
  var sum = vec4f(0.0);
  var w = 0.0;
  for (var k = 0; k < 5; k++) {
    var o = vec2i(k & 1, k >> 1);
    var e = mix(1.0 - f, f, vec2f(o));
    if div == 1 {
      // A small cross softens the stairs of the surface outlines.
      o = array<vec2i, 5>(vec2i(0), vec2i(1, 0), vec2i(-1, 0), vec2i(0, 1), vec2i(0, -1))[k];
      e = vec2f(select(0.13, 0.48, k == 0), 1.0);
    } else if k == 4 { break; }
    let q = clamp(b + o, vec2i(0), lim);
    let z = textureLoad(vol_hit, q, 0).y;
    let near = abs(z - d) / min(z, d);
    let a = (e.x * e.y + 1e-3) / (1.0 + 4000.0 * near * near);
    sum += a * textureLoad(vol_t, q, 0);
    w += a;
  }
  sum /= max(w, 1e-9);
  if sum.a < 0.001 { discard; }
  return sum;
}
