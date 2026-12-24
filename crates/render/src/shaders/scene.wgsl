// Background, floor, bodies, lines, arrows, slice planes.

struct Full { @builtin(position) pos: vec4f, @location(0) ndc: vec2f };
@vertex fn vs_full(@builtin(vertex_index) i: u32) -> Full {
  let p = vec2f(f32((i << 1u) & 2u), f32(i & 2u)) * 2.0 - 1.0;
  return Full(vec4f(p, 0.0, 1.0), p);
}
@fragment fn fs_background(in: Full) -> @location(0) vec4f {
  let d = normalize(g.fwd.xyz + g.right.xyz * in.ndc.x * g.right.w + g.up.xyz * in.ndc.y * g.up.w);
  // A faint glow around the horizon, darker overhead and underfoot.
  let h = exp(-abs(d.y + 0.05) * 3.2);
  let base = mix(vec3f(0.0022, 0.0034, 0.0066), vec3f(0.0082, 0.0128, 0.0215), h);
  return vec4f(base, 1.0);
}

// ---- floor
struct Floor { @builtin(position) pos: vec4f, @location(0) p: vec3f };
@vertex fn vs_floor(@builtin(vertex_index) i: u32) -> Floor {
  let c = 0.5 * (g.lo + g.hi).xyz;
  let r = 3.0 * length(g.hi.xyz - g.lo.xyz);
  let q = vec2f(f32(i & 1u), f32(i >> 1u)) * 2.0 - 1.0;
  let p = vec3f(c.x + q.x * r, g.misc.y, c.z + q.y * r);
  return Floor(g.vp * vec4f(p, 1.0), p);
}
fn grid_line(c: vec2f, px: f32) -> f32 {
  let w = fwidth(c);
  let d = abs(fract(c - 0.5) - 0.5) / max(w, vec2f(1e-5));
  let a = (1.0 - smoothstep(vec2f(px * 0.5), vec2f(px * 0.5 + 1.0), d)) * (1.0 - smoothstep(vec2f(0.15), vec2f(0.5), w));
  return max(a.x, a.y);
}
@fragment fn fs_floor(in: Floor) -> @location(0) vec4f {
  let c = 0.5 * (g.lo + g.hi).xyz;
  let ext = g.hi.xyz - g.lo.xyz;
  let r = length((in.p - c).xz) / (0.5 * length(ext.xz));
  let ground = g.misc.z > 0.5;
  // The belt under a car runs with the wind; its grid shows that.
  let shift = select(0.0, g.stream.w * g.n.w, ground);
  let q = vec2f(in.p.x - shift, in.p.z) / g.misc.w;
  let v = normalize(g.eye.xyz - in.p);
  let far = 1.0 - smoothstep(0.6, 2.6, r);
  // Seen from below the floor is in front of the model, so keep it faint.
  let side = select(0.35, 1.0, g.eye.y > g.misc.y);
  let facing = smoothstep(0.02, 0.2, abs(v.y));
  let l = grid_line(q, 0.5) * 0.016 + grid_line(q * 0.25, 0.7) * 0.038;
  var col = vec3f(0.52, 0.68, 0.86) * l * far * side * mix(0.5, 1.0, facing);
  var a = 0.0;
  let e = min(in.p.xz - g.lo.xz, g.hi.xz - in.p.xz);
  if ground && has_flow() && min(e.x, e.y) > 0.0 && g.eye.y > g.misc.y {
    let edge = smoothstep(0.0, 0.25 * g.n.w, min(e.x, e.y));
    // March the distance field toward the light for a soft shadow.
    let L = normalize(vec3f(-0.25, 1.0, 0.35));
    var t = 0.7;
    var s = 1.0;
    for (var k = 0; k < 40 && s > 0.01; k++) {
      let p = in.p + L * (t * g.lo.w);
      if !inside_box(p) { break; }
      let h = phi_at(p);
      s = min(s, 0.5 + 0.5 * h / (0.10 * t + 0.6));
      t += clamp(h, 0.6, 7.0);
    }
    s = clamp(s, 0.0, 1.0);
    let contact = smoothstep(-1.0, 7.0, phi_at(in.p + vec3f(0.0, 0.5 * g.lo.w, 0.0)));
    let lit = s * s * (3.0 - 2.0 * s) * mix(0.35, 1.0, contact);
    col = col * mix(0.4, 1.0, lit) + vec3f(0.026, 0.031, 0.039) * lit * edge;
    a = 0.75 * edge;
  }
  return vec4f(col, a);
}

// ---- bodies
struct Part { m: mat4x4f, color: vec4f, look: vec4f };
@group(1) @binding(0) var<storage, read> parts: array<Part>;
@group(1) @binding(1) var<storage, read> caught: array<vec2u>; // see drops.wgsl
struct BodyV {
  @builtin(position) pos: vec4f,
  @location(0) p: vec3f,
  @location(1) n: vec3f,
  @location(2) @interpolate(flat) look: vec3f, // roughness, metalness, 1 if no quantity is painted on it
  @location(3) @interpolate(flat) color: vec3f,
};
// `n.w` is the metalness; `c` the colour of the material in sRGB with its roughness.
@vertex fn vs_body(@location(0) p: vec3f, @location(1) n: vec4f, @location(2) c: vec4f, @builtin(instance_index) id: u32) -> BodyV {
  let part = parts[id];
  let w = (part.m * vec4f(p, 1.0)).xyz;
  let own = part.look.x > 0.5;
  let look = select(part.look.yz, vec2f(c.a, n.w), own);
  let color = select(part.color.rgb, to_linear(c.rgb), own);
  return BodyV(g.vp * vec4f(w, 1.0), w, (part.m * vec4f(n.xyz, 0.0)).xyz, vec3f(look, part.look.w), color);
}
fn field_ao(p: vec3f, n: vec3f) -> f32 {
  // Along the normal the distance grows one to one over open space; where it
  // grows more slowly another surface is near.
  var occ = 0.0;
  for (var k = 0; k < 3; k++) {
    let d = array<f32, 3>(2.0, 4.0, 7.0)[k];
    let h = phi_at(p + n * (d * g.lo.w));
    occ += clamp((d - max(h, 0.0)) / d - 0.12, 0.0, 1.0) * array<f32, 3>(0.40, 0.35, 0.25)[k];
  }
  return clamp(1.0 - 1.1 * occ, 0.0, 1.0);
}
// Local catch efficiency: hits around a point of the surface over the area around it, both taken a
// cell off the wall and with the weights of a quadratic B-spline.
fn catch_at(p: vec3f, n: vec3f) -> f32 {
  let at = cell_of(p + n * g.lo.w);
  let base = vec3i(round(at));
  let last = vec3i(g.n.xyz) - 1;
  var sum = vec2f(0.0);
  for (var k = 0; k < 27; k++) {
    let q = base + vec3i(k % 3, k / 3 % 3, k / 9) - 1;
    if any(q < vec3i(0)) || any(q > last) { continue; }
    let d = abs(vec3f(q) - at);
    let w = select(0.5 * (1.5 - d) * (1.5 - d), 0.75 - d * d, d < vec3f(0.5));
    sum += w.x * w.y * w.z * vec2f(caught[geo_index(q)]);
  }
  return sum.x / max(sum.y, 1.0) * g.drops[4].x;
}
@fragment fn fs_body(in: BodyV) -> @location(0) vec4f {
  let v = normalize(g.eye.xyz - in.p);
  var n = normalize(in.n);
  // Open imported shells show their inside too.
  if dot(n, v) < -0.15 { n = -n; }
  var ao = 1.0;
  var albedo = in.color;
  let mode = select(i32(g.misc.x), 0, in.look.z > 0.5);
  if has_flow() && inside_box(in.p) {
    ao = field_ao(in.p, n);
    if mode == 1 { albedo = cp_map(flow_fluid(in.p + n * (1.2 * g.lo.w)).w); }
    if mode == 2 { albedo = speed_map(length(flow_fluid(in.p + n * (2.2 * g.lo.w)).xyz) * 0.5); }
    if mode == 3 {
      // Thin trailing edges end a few cells early on the grid: take what flows onto them.
      var s = vec4f(0.0);
      for (var k = 0; k < 4 && s.w == 0.0; k++) { s = shear_at(in.p - vec3f(1.5 * f32(k) * g.lo.w, 0.0, 0.0), n); }
      albedo = select(vec3f(0.12), friction_map(s.xyz), s.w > 0.0);
    }
    if mode == 4 {
      let beta = catch_at(in.p, normalize(in.n));
      albedo = mix(vec3f(0.06), ramp(4u, 0.5 + 0.5 * clamp(beta, 0.0, 1.0)), g.drops[4].y);
    }
    if mode > 0 {
      // Keep the colours close to the legend: flatter light, no tint.
      let s = studio(n, v, vec3f(1.0), ao);
      return vec4f(albedo * mix(0.80, s.g, 0.42), 1.0);
    }
  }
  return vec4f(finish(n, v, albedo, in.look.x, in.look.y, ao), 1.0);
}
// What a surface mirrors of the studio: dark floor, pale walls, two rows of lamps on the ceiling
// along the wind. The rougher the surface, the softer. A function, not a picture.
fn surroundings(d: vec3f, rough: f32) -> vec3f {
  let soft = 0.05 + 0.75 * rough;
  let sky = mix(vec3f(0.20, 0.235, 0.29), vec3f(0.065, 0.08, 0.11), smoothstep(-0.1, 1.0, d.y));
  var c = mix(vec3f(0.012, 0.014, 0.018), sky, smoothstep(-soft, soft, d.y));
  // The lamps in the plane one unit above, and what blurring takes from their brightness.
  let q = d.xz / max(d.y, 0.02);
  let e = 0.05 + 0.9 * rough;
  let across = 1.0 - smoothstep(0.17 - 0.3 * e, 0.17 + e, abs(abs(q.y) - 0.55));
  let along = 1.0 - smoothstep(2.2 - e, 2.2 + 2.0 * e, abs(q.x));
  c += vec3f(1.0, 0.975, 0.94) * across * along * smoothstep(0.05, 0.35, d.y) * 1.5 / (1.0 + 3.0 * rough);
  return c;
}
// Lights of `studio` with the gloss of the material.
fn finish(n: vec3f, v: vec3f, albedo: vec3f, rough: f32, metal: f32, ao: f32) -> vec3f {
  let back = normalize(vec3f(-g.fwd.x, 0.0, -g.fwd.z) + vec3f(0.0, 0.0, 1e-4));
  let key = normalize(g.right.xyz * -0.55 + vec3f(0.0, 0.85, 0.0) + back * 0.6);
  let fill = normalize(g.right.xyz * 0.8 + back * 0.5 + vec3f(0.0, -0.15, 0.0));
  let ndl = dot(n, key);
  let ndv = clamp(dot(n, v), 0.001, 1.0);
  let kd = pow(clamp((ndl + 0.2) / 1.2, 0.0, 1.0), 1.3);
  let sky = mix(vec3f(0.036, 0.042, 0.054), vec3f(0.13, 0.15, 0.185), n.y * 0.5 + 0.5);
  let light = vec3f(1.0, 0.975, 0.94) * kd * 0.52 * mix(1.0, ao, 0.5) + sky * ao + vec3f(0.10, 0.12, 0.16) * max(dot(n, fill), 0.0) * ao;
  // A little of a metal stays matte: the studio is too empty to be all it shows.
  let matte = albedo * light * (1.0 - 0.75 * metal);
  // Split-sum fit of the specular response (Karis 2014).
  let r = vec4f(-1.0, -0.0275, -0.572, 0.022) * rough + vec4f(1.0, 0.0425, 1.04, -0.04);
  let s = min(r.x * r.x, exp2(-9.28 * ndv)) * r.x + r.y;
  let f0 = mix(vec3f(0.04), albedo, metal);
  let gloss = f0 * (r.z - 1.04 * s) + 1.04 * s + r.w;
  // The highlight of the key lamp (GGX), wide enough not to sparkle on small triangles.
  let a = max(rough * rough, 0.03);
  let ndh = max(dot(n, normalize(key + v)), 0.0);
  let d = ndh * ndh * (a * a - 1.0) + 1.0;
  let spot = min(a * a / (d * d) / max(4.0 * a, 0.2), 4.0) * smoothstep(-0.05, 0.2, ndl);
  // Reflections below the horizon of a crevice are other parts of the body: dark.
  let open = clamp(pow(ndv + ao, 1.0 + 2.0 * (1.0 - rough)) - 1.0 + ao, 0.0, 1.0);
  return matte + max(gloss, vec3f(0.0)) * (surroundings(reflect(-v, n), rough) * open + spot * 0.35 * ao);
}
@fragment fn fs_mask(in: BodyV) -> @location(0) vec4f { return vec4f(1.0); }

// ---- thin lines of constant pixel width
struct LineV { @builtin(position) pos: vec4f, @location(0) color: vec4f, @location(1) s: vec2f };
@vertex fn vs_line(@builtin(vertex_index) i: u32, @location(0) a: vec4f, @location(1) b: vec4f, @location(2) color: vec4f) -> LineV {
  var p = a.xyz;
  var q = b.xyz;
  // Clip to the near plane first: the box can surround the camera.
  let near = g.fwd.w * 1.01;
  let dp = dot(p - g.eye.xyz, g.fwd.xyz);
  let dq = dot(q - g.eye.xyz, g.fwd.xyz);
  if dp < near && dq < near { return LineV(vec4f(0.0, 0.0, 2.0, 1.0), color, vec2f(0.0)); }
  if dp < near { p = mix(p, q, (near - dp) / (dq - dp)); }
  if dq < near { q = mix(a.xyz, q, (near - dp) / (dq - dp)); }
  let cp = g.vp * vec4f(p, 1.0);
  let cq = g.vp * vec4f(q, 1.0);
  let sp = cp.xy / cp.w * g.res.xy;
  let sq = cq.xy / cq.w * g.res.xy;
  let d = normalize(sq - sp + vec2f(1e-6, 0.0));
  let end = (i & 1u) == 1u;
  let side = f32(i >> 1u) * 2.0 - 1.0;
  let half = a.w * 0.5 + 1.0;
  var c = select(cp, cq, end);
  c = vec4f(c.xy + vec2f(-d.y, d.x) * side * half * 2.0 * g.res.zw * c.w, c.zw);
  // The far side of the box recedes.
  let depth = dot(select(p, q, end) - g.eye.xyz, g.fwd.xyz);
  let mid = dot(0.5 * (g.lo + g.hi).xyz - g.eye.xyz, g.fwd.xyz);
  let fade = clamp(1.0 - 0.55 * (depth - mid) / (0.5 * length(g.hi.xyz - g.lo.xyz)), 0.35, 1.4);
  return LineV(c, vec4f(color.rgb, color.a * mix(1.0, fade, b.w)), vec2f(side * half, a.w * 0.5));
}
@fragment fn fs_line_hidden(in: LineV) -> @location(0) vec4f { return line_color(in) * 0.3; }
@fragment fn fs_line(in: LineV) -> @location(0) vec4f { return line_color(in); }
fn line_color(in: LineV) -> vec4f {
  let a = in.color.a * (1.0 - smoothstep(in.s.y - 0.5, in.s.y + 0.5, abs(in.s.x)));
  return vec4f(in.color.rgb * a, a);
}

// ---- arrows (triangles built on the CPU)
struct ArrowV { @builtin(position) pos: vec4f, @location(0) p: vec3f, @location(1) n: vec3f, @location(2) color: vec3f };
@vertex fn vs_arrow(@location(0) p: vec3f, @location(1) n: vec3f, @location(2) c: vec3f) -> ArrowV {
  return ArrowV(g.vp * vec4f(p, 1.0), p, n, c);
}
@fragment fn fs_arrow(in: ArrowV) -> @location(0) vec4f {
  let v = normalize(g.eye.xyz - in.p);
  let s = studio(normalize(in.n), v, vec3f(1.0), 1.0);
  return vec4f(to_linear(in.color) * (0.45 + 0.65 * s.g), 1.0);
}
// The part hidden inside the model shows through faintly.
@fragment fn fs_arrow_ghost(in: ArrowV) -> @location(0) vec4f {
  let a = 0.22;
  return vec4f(to_linear(in.color) * 0.8 * a, a);
}

// ---- results of the fast analysis: panels, fills and lines
struct SheetV { @builtin(position) pos: vec4f, @location(0) p: vec3f, @location(1) uv: vec2f, @location(2) color: vec3f };
@vertex fn vs_sheet(@location(0) p: vec3f, @location(1) uv: vec2f, @location(2) c: vec3f) -> SheetV {
  return SheetV(g.vp * vec4f(p, 1.0), p, uv, c);
}
@fragment fn fs_sheet(in: SheetV) -> @location(0) vec4f {
  let w = max(fwidth(in.uv), vec2f(1e-5));
  let d = min(in.uv, 1.0 - in.uv) / w;
  // Outlines fade where panels get as small as pixels.
  let fine = 1.0 - smoothstep(vec2f(0.12), vec2f(0.4), w);
  let line = max((1.0 - smoothstep(0.2, 1.0, d.x)) * fine.x, (1.0 - smoothstep(0.2, 1.0, d.y)) * fine.y);
  // Hardly any shading: the colours belong to the legend.
  let n = normalize(cross(dpdx(in.p), dpdy(in.p)));
  let v = normalize(g.eye.xyz - in.p);
  let c = to_linear(in.color) * (0.62 + 0.22 * abs(dot(n, v)));
  return vec4f(c * (1.0 - 0.45 * line), 1.0);
}
// The wing around the panels: clear when looked through, bright along its silhouette.
@fragment fn fs_glass(in: BodyV) -> @location(0) vec4f {
  let v = normalize(g.eye.xyz - in.p);
  let rim = pow(1.0 - abs(dot(normalize(in.n), v)), 3.0);
  let a = 0.025 + 0.40 * rim;
  return vec4f(vec3f(0.42, 0.56, 0.70) * a, a * 0.8);
}
struct InkV { @builtin(position) pos: vec4f, @location(0) color: vec4f };
@vertex fn vs_ink(@location(0) p: vec3f, @location(1) c: vec4f) -> InkV { return InkV(g.vp * vec4f(p, 1.0), c); }
fn ink(c: vec4f, share: f32) -> vec4f {
  let a = c.a * share;
  return vec4f(to_linear(c.rgb) * a, a);
}
@fragment fn fs_ink(in: InkV) -> @location(0) vec4f { return ink(in.color, 1.0); }
@fragment fn fs_ink_hidden(in: InkV) -> @location(0) vec4f { return ink(in.color, 0.3); }

// ---- slice planes, cut into pieces that the CPU sorts back to front
struct SliceV { @builtin(position) pos: vec4f, @location(0) p: vec3f, @location(1) @interpolate(flat) axis: i32 };
@vertex fn vs_slice(@builtin(vertex_index) i: u32, @location(0) a: vec4f, @location(1) b: vec4f) -> SliceV {
  let axis = i32(a.w);
  var p = a.xyz;
  let u = (axis + 1) % 3;
  let w = (axis + 2) % 3;
  if (i & 1u) == 1u { p = put(p, u, b[u]); }
  if (i & 2u) == 2u { p = put(p, w, b[w]); }
  return SliceV(g.vp * vec4f(p, 1.0), p, axis);
}
@fragment fn fs_slice(in: SliceV) -> @location(0) vec4f {
  let v = slice_value(in.axis, in.p);
  // Iso-lines, ten per half scale; derivatives must come before any discard.
  // Offset for speed, so that no line sits on the free stream value.
  let q = v.x * 10.0 + select(0.0, 0.5, i32(g.slice_field[in.axis]) == 0);
  let w = fwidth(q);
  let d = abs(fract(q - 0.5) - 0.5) / max(w, 1e-5);
  // The mesh covers the last half cell, so its own silhouette is the edge.
  let phi = phi_at(in.p);
  let pw = max(fwidth(phi), 1e-4);
  let cut = clamp((phi + 0.45) / pw + 0.5, 0.0, 1.0);
  if cut <= 0.0 { discard; }
  var line = (1.0 - smoothstep(0.4, 1.4, d)) * (1.0 - smoothstep(0.12, 0.35, w)) * smoothstep(1.0, 3.0, phi);
  // The zero line of a signed field meanders through the free stream.
  if i32(g.slice_field[in.axis]) != 0 { line *= smoothstep(0.03, 0.08, abs(v.x)); }
  let a = slice_alpha(in.axis, in.p, v) * cut;
  let c = slice_color(in.axis, v.x) * (1.0 - 0.55 * line * g.slice_pos.w);
  return vec4f(c * a, a);
}
