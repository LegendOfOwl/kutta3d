// Grid of air: a sheet of material points, released upstream in a square pattern and carried by the
// flow. Columns are timelines (released together), rows are streak lines (released at one place).
// Only every few rows and columns are drawn; the ones between make the drawn lines curves.

// xyz: position; |w| - 1: age in cells of flow; w < 0: gone.
@group(1) @binding(0) var<storage, read_write> nodes: array<vec4f>;
@group(1) @binding(1) var mean_t: texture_3d<f32>;

// The averaged flow: the gusts of the oncoming air would crease the mesh long before the body does.
fn carrier(p: vec3f) -> vec3f {
  let s = textureSampleLevel(mean_t, lin, (cell_of(p) + 0.5) / g.n.xyz, 0.0);
  return vec3f(s.xy, s.z * flip(p));
}

fn release_point(r: u32) -> vec3f {
  let x = g.lo.x + 1.5 * g.lo.w;
  let upright = u32(g.air2.w);
  if r < upright { return vec3f(x, g.air3.x + f32(r) * g.air2.x, g.air3.y); }
  return vec3f(x, g.air3.z, g.air3.w + f32(r - upright) * g.air2.x);
}

@compute @workgroup_size(64)
fn cs_air(@builtin(global_invocation_id) id: vec3u) {
  let K = u32(g.air.x);
  let i = id.x + id.y * 65536u;
  if i >= K * u32(g.air.y) { return; }
  let life = g.air2.z;
  let age = fract(f32(i % K) / f32(K) + g.air.z) * life;
  let old = nodes[i];
  var p = old.xyz;
  var left = g.air.w;
  // The clock wrapped: this point is released again, part of a frame ago.
  if left >= life || age < abs(old.w) - 1.0 {
    p = release_point(i / K);
    left = age;
  } else if old.w < 0.0 {
    nodes[i].w = -(age + 1.0);
    return;
  }
  let steps = clamp(i32(ceil(left / select(0.75, 1.5, left > 20.0))), 1, 1200);
  let h = left / f32(steps) * g.lo.w;
  var alive = true;
  for (var k = 0; k < steps && alive; k++) {
    let mid = p + carrier(p) * (0.5 * h);
    p += carrier(mid) * h;
    alive = inside_box(p) && phi_cell(vec3i(round(cell_of(p)))) > -0.3;
  }
  nodes[i] = vec4f(p, select(-(age + 1.0), age + 1.0, alive));
}
