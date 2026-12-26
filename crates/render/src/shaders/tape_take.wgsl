const FAR: f32 = 3.1;     // cells off a wall up to which a body looks for its pressure, see `fs_body`

struct Cells { count: atomic<u32>, at: array<u32> };
@group(1) @binding(0) var<storage, read> now: array<vec4f>;
@group(1) @binding(1) var<storage, read_write> taken: array<u32>;
@group(1) @binding(2) var<storage, read_write> found: Cells;

@compute @workgroup_size(8, 8, 4)
fn cs_find(@builtin(global_invocation_id) id: vec3u) {
  if any(id >= vec3u(g.n.xyz)) { return; }
  let phi = phi_cell(vec3i(id));
  if phi <= 0.0 || phi > FAR { return; }
  let k = atomicAdd(&found.count, 1u);
  if k < arrayLength(&found.at) { found.at[k] = geo_index(vec3i(id)); }
}

// Three times 16 bits, across the box.
fn packed(i: u32) -> vec3u {
  if i >= node_count() || now[i].w < 0.0 { return vec3u(GONE); }
  return vec3u(clamp((now[i].xyz - g.lo.xyz) / (g.hi.xyz - g.lo.xyz), vec3f(0.0), vec3f(1.0)) * 65534.0 + 0.5);
}
@compute @workgroup_size(64)
fn cs_take_smoke(@builtin(global_invocation_id) id: vec3u) {
  if 2u * id.x >= node_count() { return; }
  let a = packed(2u * id.x);
  let b = packed(2u * id.x + 1u);
  taken[3u * id.x] = a.x | (a.y << 16u);
  taken[3u * id.x + 1u] = a.z | (b.x << 16u);
  taken[3u * id.x + 2u] = b.y | (b.z << 16u);
}

@compute @workgroup_size(64)
fn cs_take_walls(@builtin(global_invocation_id) id: vec3u) {
  let room = arrayLength(&found.at);
  let count = min(atomicLoad(&found.count), room);
  if 4u * id.x >= count { return; }
  var cp = vec4f(0.0);
  for (var k = 0u; k < 4u; k++) {
    let j = 4u * id.x + k;
    if j < count { cp = select(cp, vec4f(textureLoad(macro_t, cell_at(found.at[j]), 0).w), vec4u(0u, 1u, 2u, 3u) == vec4u(k)); }
  }
  taken[(node_count() + 1u) / 2u * 3u + id.x] = pack4x8unorm(clamp(0.5 + 0.5 * cp / CP, vec4f(0.0), vec4f(1.0)));
}
