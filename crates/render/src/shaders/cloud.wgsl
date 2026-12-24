// Smoke as a density on the solver's grid: it seeps from every surface and the
// velocity field carries it off (MacCormack: a step forth, a step back, and the
// error of the two taken out). It has no motion of its own.
@group(1) @binding(0) var old_t: texture_3d<f32>;
@group(1) @binding(1) var guess_t: texture_3d<f32>;
@group(1) @binding(2) var next: texture_storage_3d<rgba16float, write>;

fn at(c: vec3u) -> vec3f { return g.origin.xyz + vec3f(c) * g.lo.w; }
// Where the air at p was `cells` of flow ago.
fn origin_of(p: vec3f, cells: f32) -> vec3f {
  let h = cells * g.lo.w;
  return p - flow(p - flow(p).xyz * (0.5 * h)).xyz * h;
}
fn place(p: vec3f) -> vec3f { return (cell_of(p) + 0.5) / g.n.xyz; }

@compute @workgroup_size(8, 8, 4)
fn cs_guess(@builtin(global_invocation_id) id: vec3u) {
  if any(id >= vec3u(g.n.xyz)) { return; }
  textureStore(next, id, textureSampleLevel(old_t, lin, place(origin_of(at(id), g.cloud.x)), 0.0));
}

@compute @workgroup_size(8, 8, 4)
fn cs_carry(@builtin(global_invocation_id) id: vec3u) {
  if any(id >= vec3u(g.n.xyz)) { return; }
  let phi = phi_cell(vec3i(id));
  if phi <= 0.0 { textureStore(next, id, vec4f(1.0, 0.0, 0.0, 0.0)); return; }
  let p = at(id);
  let start = origin_of(p, g.cloud.x);
  var c = 0.0;
  if inside_box(start) {
    let back = textureSampleLevel(guess_t, lin, place(origin_of(p, -g.cloud.x)), 0.0).x;
    c = textureLoad(guess_t, id, 0).x + 0.5 * (textureLoad(old_t, id, 0).x - back);
    // Nothing may come out that was not there.
    let q = vec3i(floor(cell_of(start)));
    var lo = 1e9;
    var hi = -1e9;
    for (var k = 0; k < 8; k++) {
      let v = textureLoad(old_t, clamp(q + vec3i(k & 1, (k >> 1) & 1, k >> 2), vec3i(0), vec3i(g.n.xyz) - 1), 0).x;
      lo = min(lo, v);
      hi = max(hi, v);
    }
    c = clamp(c, lo, hi) * g.cloud.z;
  }
  c = max(max(c, smoke_source(phi)), blade_smoke(p));
  textureStore(next, id, vec4f(c, 0.0, 0.0, 0.0));
}
