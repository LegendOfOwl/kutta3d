// Peaks of `show` per brick of 8 cells (plus the next layer, which
// interpolation can reach), so the ray march can leap over calm air.
@group(1) @binding(0) var peak: texture_storage_3d<rgba16float, write>;
@group(1) @binding(1) var show_t: texture_3d<f32>;

@compute @workgroup_size(4, 4, 4)
fn cs_peak(@builtin(global_invocation_id) id: vec3u) {
  if any(id >= textureDimensions(peak)) { return; }
  let n = vec3i(g.n.xyz) - 1;
  var m = vec4f(-1e4);
  for (var z = 0; z < 9; z++) { for (var y = 0; y < 9; y++) { for (var x = 0; x < 9; x++) {
    m = max(m, textureLoad(show_t, min(vec3i(id) * 8 + vec3i(x, y, z), n), 0));
  } } }
  textureStore(peak, id, m);
}
