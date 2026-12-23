// Running average of the velocity for the streamlines. Lines through a single instant of a
// turbulent wake are kinked and jump from frame to frame; those of the mean flow show the way.
@group(1) @binding(0) var old_t: texture_3d<f32>;
@group(1) @binding(1) var next: texture_storage_3d<rgba16float, write>;

@compute @workgroup_size(8, 8, 4)
fn cs_mean(@builtin(global_invocation_id) id: vec3u) {
  if any(id >= vec3u(g.n.xyz)) { return; }
  textureStore(next, id, mix(textureLoad(old_t, id, 0), textureLoad(macro_t, id, 0), g.cloud.w));
}
