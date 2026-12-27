// Per cell: the two eddy measures from the smoothed field, the sense of
// rotation about the wind and the vorticity magnitude.
@group(1) @binding(0) var show: texture_storage_3d<rgba16float, write>;
@group(1) @binding(1) var cloud_t: texture_3d<f32>;

@compute @workgroup_size(8, 8, 4)
fn cs_show(@builtin(global_invocation_id) id: vec3u) {
  if any(id >= textureDimensions(show)) { return; }
  // The nodes of the B-spline: weights 1 4 1 per axis, as 8 filtered taps.
  var s = vec4f(0.0);
  for (var k = 0; k < 8; k++) {
    let o = (vec3f(vec3i(k & 1, (k >> 1) & 1, k >> 2)) * 2.0 - 1.0) / 3.0;
    s += 0.125 * textureSampleLevel(derived_t, lin, (vec3f(id) + 0.5 + o) / g.n.xyz, 0.0);
  }
  let w = length(s.xyz);
  var thick = min(w, 6e4);
  if g.vort2.w > 0.5 {
    thick = select(textureLoad(derived_t, id, 0).w, 0.0, phi_cell(vec3i(id)) <= 0.0);
  } else if g.vort.w > 2.5 {
    // The smoke, moved on by the flow since it was last carried.
    let p = g.origin.xyz + vec3f(id) * g.lo.w;
    let q = p - flow(p).xyz * g.cloud.y * g.lo.w;
    thick = textureSampleLevel(cloud_t, lin, (cell_of(q) + 0.5) / g.n.xyz, 0.0).x;
    // The source does not move along, or the skin of the body would twitch at every carry.
    // Nothing inside the body, whose shadow would draw a dark line around it.
    let phi = phi_cell(vec3i(id));
    thick = select(max(thick, smoke_source(phi)), 0.0, phi <= 0.0);
  }
  textureStore(show, id, vec4f(clamp(eddies(s), vec2f(-1e3), vec2f(1e3)), s.x / max(w, 1e-3), thick));
}
