// Streamlines of the current field, one per rake filament, traced from
// scratch every frame at equal arc length.
@group(1) @binding(0) var<storage, read_write> pts: array<vec4f>;
@group(1) @binding(1) var mean_t: texture_3d<f32>;

fn mean(p: vec3f) -> vec3f {
  let s = textureSampleLevel(mean_t, lin, (cell_of(p) + 0.5) / g.n.xyz, 0.0);
  return vec3f(s.xy, s.z * flip(p));
}

@compute @workgroup_size(8)
fn cs_stream(@builtin(global_invocation_id) id: vec3u) {
  let M = u32(g.stream.x);
  let line = id.x;
  if line >= u32(g.rake_size.z) { return; }
  var p = seed_point(line, 0u);
  let h = 1.12 * (g.hi.x - g.lo.x) / f32(M);
  var tof = 0.0;
  var alive = phi_at(p) > 0.0;
  for (var k = 0u; k < M; k++) {
    let v = mean(p);
    let s = length(v);
    if s < 0.015 { alive = false; }
    // w: speed and time of flight (reference lengths); negative speed = ended.
    pts[line * M + k] = vec4f(p, bitcast<f32>(pack2x16float(vec2f(select(-1.0, s, alive), tof))));
    if !alive { continue; }
    let d0 = v / s;
    let v1 = mean(p + d0 * (0.5 * h));
    let s1 = max(length(v1), 0.02);
    p += v1 / s1 * h;
    tof += h / (s1 * g.n.w);
    alive = inside_box(p) && phi_at(p) > 0.05;
  }
}
