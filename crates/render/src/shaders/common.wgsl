// Shared by every shader: frame uniforms, flow sampling, colour maps.
struct Globals {
  vp: mat4x4f,
  eye: vec4f,      // w: world size of a pixel at unit view depth
  right: vec4f,    // w: aspect / focal
  up: vec4f,       // w: 1 / focal
  fwd: vec4f,      // w: near plane
  lo: vec4f,       // visible box; w: cell size
  hi: vec4f,       // w: 1 if flow fields are bound
  origin: vec4f,   // centre of cell 0; w: 1 if mirrored at z = 0
  n: vec4f,        // cells; w: reference length
  res: vec4f,      // output size and its inverse
  slice_pos: vec4f,   // w: iso-line strength
  slice_op: vec4f,    // 0 = off; w: neutral fade
  slice_field: vec4f, // w: vorticity range
  rake: vec4f,        // centre; w: rows
  rake_size: vec4f,   // height, width, filaments, strands per filament
  smoke: vec4f,       // nodes per strand, life (cells of flow), clock 0..1, advance (cells of flow)
  smoke2: vec4f,      // radius, strength, tint, whole inlet
  stream: vec4f,      // points per line, radius, pulse, clock (reference lengths)
  vort: vec4f,        // threshold, opacity, fog floor, mode (0 off, 1 surface, 2 vapour, 3 smoke)
  vort2: vec4f,       // opacity of the weak eddies, colour of the vapour, stride of the march through smoke, 1 if the flow itself tells its smoke
  cloud: vec4f,       // carry by (cells of flow), since the last carry, what a carry keeps, w: share of the new field in the mean
  dye: vec4f,         // grains, life (cells of flow), clock 0..1, advance (cells of flow)
  dye2: vec4f,        // optical depth, size (world), colour, whole lives gone by
  post: vec4f,        // exposure, bloom, vignette, outline
  misc: vec4f,        // body colour mode, floor y, ground, grid period
  oil: vec4f,         // end of the friction scale, 1 if there is friction, friction lines, points per line
  air: vec4f,         // grid of air: columns, rows, clock 0..1, advance (cells of flow)
  air2: vec4f,        // spacing of its points (world), points per mesh, life (cells of flow), rows of the upright sheet
  air3: vec4f,        // upright sheet: lowest y, z; flat sheet: y, first z
  air4: vec4f,        // opacity of the lines, of the cells
  // Particles with weight: 0 count, life (cells of flow), clock 0..1, advance (cells of flow);
  // 1 lives gone by, way to take on the speed of the air (cells), Reynolds number at slip U, fall per cell;
  // 2 middle of the window they start from, speed of fall over U; 3 its half sizes, count, count on the surface;
  // 4 hits to efficiency, trust in it, area of a surface sample, speed when undisturbed; 5 point of the followed path, its advance, what the window of the counted is smaller by, kind
  drops: array<vec4f, 6>,
  ramps: array<vec4f, 45>,  // speed, pressure, signed vorticity, its magnitude, friction; sRGB
  stream_c: array<vec4f, 3>, // streamlines at wind speed (w: gain), slower, faster; these and the next linear
  tint: array<vec4f, 2>,
  mist: array<vec4f, 2>,
  // x: speed of the wind in the unit of the field, 1 but for rotors near hover; y: turning rotors, z: pressure coefficient at the ends of its colours.
  wind: vec4f,
  // Per rotor: centre, radius | axis, angle between two blades | direction of a blade, angle that they turned since the last carry of the smoke.
  rotor: array<vec4f, 12>,
};
@group(0) @binding(0) var<uniform> g: Globals;
@group(0) @binding(1) var lin: sampler;
@group(0) @binding(2) var macro_t: texture_3d<f32>;
@group(0) @binding(3) var derived_t: texture_3d<f32>;
@group(0) @binding(4) var<storage, read> geo: array<u32>;
@group(0) @binding(5) var<storage, read> shear: array<vec2u>;

fn mirrored() -> bool { return g.origin.w > 0.5; }
fn has_flow() -> bool { return g.hi.w > 0.5; }

// v with component k replaced. Written this way because the DirectX compiler (FXC) cannot assign to
// v[k] and then tries to unroll the loops around it.
fn put(v: vec3f, k: i32, x: f32) -> vec3f { return select(v, vec3f(x), vec3i(0, 1, 2) == vec3i(k)); }

fn cell_of(p: vec3f) -> vec3f {
  var q = p;
  if mirrored() { q.z = abs(q.z); }
  return (q - g.origin.xyz) / g.lo.w;
}
// Sign for the components that flip in the mirror half; passes through zero
// within the first cell so nothing jumps at the symmetry plane.
fn flip(p: vec3f) -> f32 {
  return select(1.0, clamp(p.z / (0.5 * g.lo.w), -1.0, 1.0), mirrored());
}
// Velocity / U and Cp.
fn flow(p: vec3f) -> vec4f {
  let s = textureSampleLevel(macro_t, lin, (cell_of(p) + 0.5) / g.n.xyz, 0.0);
  return vec4f(s.xy, s.z * flip(p), s.w);
}
// Vorticity and Q. Vorticity is a pseudovector: in the mirror x and y flip.
fn swirl(p: vec3f) -> vec4f {
  let s = textureSampleLevel(derived_t, lin, (cell_of(p) + 0.5) / g.n.xyz, 0.0);
  return vec4f(s.xy * flip(p), s.zw);
}
// The same through a cubic B-spline (8 filtered taps): smooth to the second
// derivative, so what is drawn from it has neither stairs nor creases.
fn swirl_cubic(p: vec3f) -> vec4f {
  let c = cell_of(p);
  let i = floor(c);
  let f = c - i;
  let f2 = f * f;
  let f3 = f2 * f;
  let w0 = (1.0 - 3.0 * f + 3.0 * f2 - f3) / 6.0;
  let w1 = (4.0 - 6.0 * f2 + 3.0 * f3) / 6.0;
  let w3 = f3 / 6.0;
  let ga = w0 + w1;
  let a = (i - 0.5 + w1 / ga) / g.n.xyz;
  let b = (i + 1.5 + w3 / (1.0 - ga)) / g.n.xyz;
  var s = vec4f(0.0);
  for (var k = 0; k < 8; k++) {
    let o = vec3<bool>((k & 1) > 0, (k & 2) > 0, (k & 4) > 0);
    let w = select(ga, 1.0 - ga, o);
    s += w.x * w.y * w.z * textureSampleLevel(derived_t, lin, select(a, b, o), 0.0);
  }
  return vec4f(s.xy * flip(p), s.zw);
}
// What the vortex surfaces are drawn from, both at level 1. x: Q against the
// threshold. y: weak eddies, Q against a small part of the threshold plus the
// local rotation, so a slow eddy counts and a strong plain shear layer does not.
fn eddies(s: vec4f) -> vec2f {
  let q = s.w / g.vort.x;
  return vec2f(q, s.w / (0.10 * g.vort.x + 0.16 * dot(s.xyz, s.xyz)));
}
// How much the air at a point is worth showing, optical depth per cell. `s` is a value of
// `show`. Weak rotation is a breath, cores are nearly solid. Scaled with the grid, because
// the vorticity of the smallest eddies grows with the resolution.
fn murk(s: vec4f) -> f32 {
  if g.vort.w > 2.5 { return s.w * s.w * g.vort.y * g.vort.y * 2.8; }
  let scale = 0.42 * g.n.w / g.lo.w;
  let m = clamp((s.w - g.vort.z) / scale, 0.0, 1.6);
  // What rolls up counts fully, plain shear layers for less.
  let roll = smoothstep(-0.4, 1.2, s.y);
  return m * m * mix(0.35, 1.0, roll) * g.vort.y * 1.3;
}
// Up and to the left of the camera, a little behind it.
fn key_light() -> vec3f {
  return normalize(g.right.xyz * -0.55 + g.up.xyz * 0.80 - g.fwd.xyz * 0.30);
}
// The layer of air on a wall is full of smoke.
fn smoke_source(phi: f32) -> f32 { return select(1.0 - smoothstep(0.9, 2.0, phi), 0.0, g.vort2.w > 0.5); }
// And smoke leaves the tips of turning blades, over the arc that they swept since the last time.
fn blade_smoke(p: vec3f) -> f32 {
  var most = 0.0;
  for (var k = 0; k < i32(g.wind.y); k++) {
    let hub = g.rotor[3 * k];
    let axis = g.rotor[3 * k + 1];
    let blade = g.rotor[3 * k + 2];
    let d = p - hub.xyz;
    let s = dot(d, axis.xyz) / g.lo.w;
    if abs(s) > 1.6 { continue; }
    let r = length(d - axis.xyz * (s * g.lo.w));
    let off = (r - 0.97 * hub.w) / g.lo.w;
    if abs(off) > 1.6 { continue; }
    // The blades turn right-handed about the axis; the smoke lies behind them.
    let past = -atan2(dot(d, cross(axis.xyz, blade.xyz)), dot(d, blade.xyz));
    let behind = past - floor(past / axis.w) * axis.w;
    if behind > blade.w { continue; }
    most = max(most, (1.0 - smoothstep(0.6, 1.6, abs(off))) * (1.0 - smoothstep(0.6, 1.6, abs(s))));
  }
  return most;
}
fn geo_index(c: vec3i) -> u32 {
  let n = vec3i(g.n.xyz);
  let i = clamp(c, vec3i(0), n - 1);
  return u32(i.x + n.x * (i.y + n.y * i.z));
}
fn phi_cell(c: vec3i) -> f32 { return unpack2x16float(geo[geo_index(c)]).x; }
// Distance to the nearest wall in cells, trilinear, clamped to +-8.
fn phi_at(p: vec3f) -> f32 {
  let c = cell_of(p);
  let i = vec3i(floor(c));
  let f = c - floor(c);
  let a = mix(phi_cell(i), phi_cell(i + vec3i(1, 0, 0)), f.x);
  let b = mix(phi_cell(i + vec3i(0, 1, 0)), phi_cell(i + vec3i(1, 1, 0)), f.x);
  let d = mix(phi_cell(i + vec3i(0, 0, 1)), phi_cell(i + vec3i(1, 0, 1)), f.x);
  let e = mix(phi_cell(i + vec3i(0, 1, 1)), phi_cell(i + vec3i(1, 1, 1)), f.x);
  return mix(mix(a, b, f.y), mix(d, e, f.y), f.z);
}
fn inside_box(p: vec3f) -> bool { return all(p > g.lo.xyz) && all(p < g.hi.xyz); }

// Interpolation that skips solid cells: next to a wall the plain filter would
// mix in the zeros stored inside the body.
fn flow_fluid(p: vec3f) -> vec4f {
  let c = cell_of(p);
  let i = vec3i(floor(c));
  let f = c - floor(c);
  let n = vec3i(g.n.xyz) - 1;
  var sum = vec4f(0.0);
  var w = 0.0;
  for (var k = 0; k < 8; k++) {
    let o = vec3i(k & 1, (k >> 1) & 1, k >> 2);
    let q = clamp(i + o, vec3i(0), n);
    if phi_cell(q) <= 0.0 { continue; }
    let e = mix(1.0 - f, f, vec3f(o));
    let a = e.x * e.y * e.z + 1e-4;
    sum += a * textureLoad(macro_t, q, 0);
    w += a;
  }
  if w == 0.0 { return flow(p); }
  sum /= w;
  return vec4f(sum.xy, sum.z * flip(p), sum.w);
}

// Wall shear over the dynamic pressure of the wind at a point p of a body with the normal n;
// w = 0 where there is none. Only wall cells hold a value, so this is their mean with their
// own weights and those of a quadratic B-spline. Cells below the surface belong to the other side of something thin.
fn shear_at(p: vec3f, n: vec3f) -> vec4f {
  let behind = mirrored() && p.z < 0.0;
  let m = vec3f(1.0, 1.0, select(1.0, -1.0, behind));
  let c = cell_of(p);
  let at = c + n * m * 0.5;
  let base = vec3i(round(at));
  let last = vec3i(g.n.xyz) - 1;
  var sum = vec4f(0.0);
  for (var k = 0; k < 27; k++) {
    let q = base + vec3i(k % 3, k / 3 % 3, k / 9) - 1;
    if any(q < vec3i(0)) || any(q > last) { continue; }
    let fade = clamp(1.0 + dot(vec3f(q) - c, n * m) / 0.4, 0.0, 1.0);
    if fade == 0.0 { continue; }
    let s = shear[geo_index(q)];
    let zw = unpack2x16float(s.y);
    if zw.y == 0.0 { continue; }
    let d = abs(vec3f(q) - at);
    let w = select(0.5 * (1.5 - d) * (1.5 - d), 0.75 - d * d, d < vec3f(0.5));
    sum += fade * zw.y * w.x * w.y * w.z * vec4f(unpack2x16float(s.x), zw.x, 1.0);
  }
  if sum.w < 1e-5 { return vec4f(0.0); }
  return vec4f(sum.xyz / sum.w * m, 1.0);
}

fn to_linear(c: vec3f) -> vec3f {
  return select(pow((c + 0.055) / 1.055, vec3f(2.4)), c / 12.92, c <= vec3f(0.04045));
}
fn to_srgb(c: vec3f) -> vec3f {
  return select(1.055 * pow(max(c, vec3f(0.0)), vec3f(1.0 / 2.4)) - 0.055, c * 12.92, c <= vec3f(0.0031308));
}
// The colours of the chosen palette, see palette.rs. Ramps interpolate in sRGB, as in the 2D original.
fn ramp(k: u32, t: f32) -> vec3f {
  let x = clamp(t, 0.0, 1.0) * 8.0;
  let i = min(u32(x), 7u);
  return to_linear(mix(g.ramps[k * 9u + i].rgb, g.ramps[k * 9u + i + 1u].rgb, x - f32(i)));
}
fn speed_map(t: f32) -> vec3f { return ramp(0u, t); }
fn cp_map(cp: f32) -> vec3f { return ramp(1u, 0.5 * cp / g.wind.z + 0.5); }
fn vort_map(w: f32) -> vec3f { return ramp(2u, w * 0.5 + 0.5); }
// Friction: from the middle up along the wind, down where it runs against it.
fn friction_map(t: vec3f) -> vec3f {
  let size = length(t);
  let along = 2.0 * smoothstep(-0.2, 0.0, t.x / max(size, 1e-9)) - 1.0;
  return ramp(4u, size / g.oil.x * along * 0.5 + 0.5);
}
fn amount_map(w: f32) -> vec3f { return ramp(3u, w); }
// The two senses of rotation, for dye, smoke lines and vortex surfaces, and paler for smoke.
fn tint(s: f32) -> vec3f { return select(g.tint[0].rgb, g.tint[1].rgb, s < 0.0); }
fn mist(s: f32) -> vec3f { return select(g.mist[0].rgb, g.mist[1].rgb, s < 0.0); }

// Pale where the air moves with the wind, so that what the body does to it stands out:
// one colour where it slows down, the other where it speeds up.
fn stream_map(speed: f32) -> vec3f {
  let s = 1.0 + (speed - g.wind.x) * g.stream_c[0].a;
  let calm = g.stream_c[0].rgb;
  let slow = mix(calm, g.stream_c[1].rgb, smoothstep(0.0, 0.75, 1.0 - s));
  let fast = mix(calm, g.stream_c[2].rgb, smoothstep(0.02, 0.45, s - 1.0));
  return select(fast, slow, s < 1.0);
}

const HELICITY_FLOOR: f32 = 1.0; // as in view.rs
// Value of slice `axis` at p: x = value for iso-lines, normalized, y = |t| for
// the neutral fade.
fn slice_value(axis: i32, p: vec3f) -> vec2f {
  let f = i32(g.slice_field[axis]);
  if f == 0 {
    let s = length(flow(p).xyz);
    return vec2f(s * 0.5, abs(s - g.wind.x) * 1.6);
  }
  if f == 1 {
    let c = flow_near(p).w / 1.5;
    return vec2f(c, abs(c));
  }
  let w = swirl(p);
  if f == 5 {
    // The cosine between velocity and vorticity, let go where either is too small to have a direction.
    let u = flow(p).xyz;
    let turn = length(w.xyz);
    let speed = length(u);
    let h = dot(u, w.xyz) / max(turn * speed, 1e-6);
    let v = h * smoothstep(HELICITY_FLOOR, 2.0 * HELICITY_FLOOR, turn) * smoothstep(0.02, 0.08, speed);
    return vec2f(v, abs(v));
  }
  if f == 6 {
    let v = w.w / (0.25 * g.slice_field.w * g.slice_field.w);
    return vec2f(v, abs(v));
  }
  var v = length(w.xyz);
  if f == 3 { v = w.x; }
  if f == 4 { v = w.z; }
  v /= g.slice_field.w;
  return vec2f(v, abs(v));
}
// Cp is stored as 0 inside bodies, so interpolate around them, but only pay
// for that close to a wall.
fn flow_near(p: vec3f) -> vec4f {
  if phi_cell(vec3i(round(cell_of(p)))) < 2.0 { return flow_fluid(p); }
  return flow(p);
}
fn slice_color(axis: i32, v: f32) -> vec3f {
  let f = i32(g.slice_field[axis]);
  if f == 0 { return speed_map(v); }
  if f == 1 { return ramp(1u, 0.5 * v + 0.5); }
  if f == 2 { return amount_map(v); }
  return vort_map(v);
}
fn slice_alpha(axis: i32, p: vec3f, v: vec2f) -> f32 {
  // Soft borders instead of a hard card in space.
  let e = min(p - g.lo.xyz, g.hi.xyz - p) / (g.hi.xyz - g.lo.xyz);
  var a = g.slice_op[axis];
  for (var k = 0; k < 3; k++) {
    if k != axis { a *= smoothstep(0.0, 0.05, e[k]); }
  }
  return a * mix(1.0, smoothstep(0.0, 0.4, v.y), g.slice_op.w);
}
// How much light from p reaches the eye through the slice planes. Drawing
// order cannot sort smoke against planes; this makes it exact.
fn slice_transmittance(p: vec3f) -> f32 {
  var t = 1.0;
  for (var k = 0; k < 3; k++) {
    if g.slice_op[k] <= 0.0 { continue; }
    let s = (g.slice_pos[k] - g.eye[k]) / (p[k] - g.eye[k]);
    if !(s > 0.0 && s < 0.9999) { continue; }
    let q = put(mix(g.eye.xyz, p, s), k, g.slice_pos[k]);
    if any(q < g.lo.xyz) || any(q > g.hi.xyz) { continue; }
    if phi_cell(vec3i(round(cell_of(q)))) < 0.0 { continue; }
    t *= 1.0 - slice_alpha(k, q, slice_value(k, q));
  }
  return t;
}

// Studio lighting. The key follows the camera's heading, so the model reads
// equally well from the front, from behind and from below.
fn studio(n: vec3f, v: vec3f, albedo: vec3f, ao: f32) -> vec3f {
  let back = normalize(vec3f(-g.fwd.x, 0.0, -g.fwd.z) + vec3f(0.0, 0.0, 1e-4));
  let key = normalize(g.right.xyz * -0.55 + vec3f(0.0, 0.85, 0.0) + back * 0.6);
  let fill = normalize(g.right.xyz * 0.8 + back * 0.5 + vec3f(0.0, -0.15, 0.0));
  let ndl = dot(n, key);
  // Slightly wrapped: ceramic scatters a little under the surface.
  let kd = pow(clamp((ndl + 0.25) / 1.25, 0.0, 1.0), 1.4);
  let sky = mix(vec3f(0.040, 0.046, 0.060), vec3f(0.13, 0.15, 0.185), n.y * 0.5 + 0.5);
  let fd = max(dot(n, fill), 0.0);
  let ndv = max(dot(n, v), 0.0);
  let rim = pow(1.0 - ndv, 3.5) * (0.35 + 0.65 * clamp(n.y * 0.7 + 0.4, 0.0, 1.0));
  let h = normalize(key + v);
  let spec = pow(max(dot(n, h), 0.0), 38.0) * 0.07 * step(0.0, ndl) + pow(max(dot(n, h), 0.0), 7.0) * 0.055;
  let light = vec3f(1.0, 0.975, 0.94) * kd * 0.50 * mix(1.0, ao, 0.5) + sky * ao + vec3f(0.10, 0.12, 0.16) * fd * ao;
  return albedo * light + (vec3f(0.30, 0.38, 0.50) * rim * 0.55 + spec) * ao;
}

// Output pixels per texel of the vortex layer, 1 or 2.
fn vol_div(size: vec2u) -> i32 { return i32((u32(g.res.x) + size.x - 1u) / size.x); }
