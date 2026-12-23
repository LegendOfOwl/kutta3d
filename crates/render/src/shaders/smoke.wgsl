// Smoke: every filament is a bundle of strands, every strand a true streak
// line: a ring of nodes released from one point at equal intervals. Drawing
// the links between neighbours, not the nodes, gives unbroken threads that
// thin out as the flow stretches them.

fn hash(n: u32) -> f32 {
  var x = n * 747796405u + 2891336453u;
  x = ((x >> ((x >> 28u) + 4u)) ^ x) * 277803737u;
  return f32((x >> 22u) ^ x) / 4294967296.0;
}
fn seed_point(f: u32, s: u32) -> vec3f {
  var p = g.rake.xyz;
  let count = u32(g.rake_size.z);
  if g.smoke2.w > 0.5 {
    // Whole inlet: a low-discrepancy scatter.
    let u = fract(vec2f(0.5) + f32(f + 1u) * vec2f(0.7548776662, 0.5698402910));
    p = vec3f(g.lo.x + 1.5 * g.lo.w, mix(g.lo.yz, g.hi.yz, 0.02 + 0.96 * u));
  } else {
    let rows = max(u32(g.rake.w), 1u);
    let cols = max((count + rows - 1u) / rows, 1u);
    let r = f32(f / cols);
    let c = f32(f % cols);
    if rows > 1u { p.y += g.rake_size.x * (r / f32(rows - 1u) - 0.5); }
    if cols > 1u { p.z += g.rake_size.y * (c / f32(cols - 1u) - 0.5); }
  }
  if s > 0u {
    let k = f * 64u + s;
    let a = 6.2831853 * hash(k * 2u);
    let r = g.smoke2.x * 0.8 * sqrt(-2.0 * log(max(hash(k * 2u + 1u), 0.02)));
    p += vec3f(0.0, cos(a), sin(a)) * r;
  }
  return clamp(p, g.lo.xyz + 0.6 * g.lo.w, g.hi.xyz - 0.6 * g.lo.w);
}

// xyz: position; |w| - 1: age in cells of flow; w < 0: gone.
@group(1) @binding(0) var<storage, read_write> nodes: array<vec4f>;

@compute @workgroup_size(64)
fn cs_smoke(@builtin(global_invocation_id) id: vec3u) {
  let K = u32(g.smoke.x);
  let strands = u32(g.rake_size.w);
  let i = id.x;
  if i >= K * strands * u32(g.rake_size.z) { return; }
  let life = g.smoke.y;
  let age = fract(f32(i % K) / f32(K) + g.smoke.z) * life;
  let old = nodes[i];
  var p = old.xyz;
  var left = g.smoke.w;
  // The clock wrapped: this node leaves the rake again, part of a frame ago.
  if left >= life || age < abs(old.w) - 1.0 {
    let strand = i / K;
    p = seed_point(strand / strands, strand % strands);
    left = age;
  } else if old.w < 0.0 {
    nodes[i].w = -(age + 1.0);
    return;
  }
  let steps = clamp(i32(ceil(left / select(0.75, 1.5, left > 20.0))), 1, 1200);
  let h = left / f32(steps) * g.lo.w;
  var alive = true;
  for (var k = 0; k < steps && alive; k++) {
    let mid = p + flow(p).xyz * (0.5 * h);
    p += flow(mid).xyz * h;
    alive = inside_box(p) && phi_cell(vec3i(round(cell_of(p)))) > -0.3;
  }
  nodes[i] = vec4f(p, select(-(age + 1.0), age + 1.0, alive));
}
