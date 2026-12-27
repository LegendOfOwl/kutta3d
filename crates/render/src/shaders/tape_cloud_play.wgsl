// Takes the place of `cs_show` for a recording.
struct Between {
  mix: f32,   // from the first moment to the second
  span: f32,  // cells of flow between them
};
@group(1) @binding(0) var first_t: texture_3d<f32>;
@group(1) @binding(1) var second_t: texture_3d<f32>;
@group(1) @binding(2) var<uniform> between: Between;
@group(1) @binding(3) var show: texture_storage_3d<rgba16float, write>;

// Cells that so many places reach over: with two cells each a little beyond a tunnel of an odd number.
fn cells_in(places: vec3u) -> vec3f {
  let n = vec3u(g.n.xyz);
  return vec3f(places * ((n + places - 1u) / places));
}

// Off the layer of air that is always full of smoke and does not move along, see `smoke_source`.
fn off_wall(c: vec3f) -> f32 { return smoothstep(1.5, 4.0, phi_cell(vec3i(round(c)))); }

@compute @workgroup_size(8, 8, 4)
fn cs_play_cloud(@builtin(global_invocation_id) id: vec3u) {
  if any(id >= vec3u(g.n.xyz)) { return; }
  let phi = phi_cell(vec3i(id));
  if phi <= 0.0 { textureStore(show, id, vec4f(0.0)); return; }
  // Between the moments the smoke moves with the wind. Blended where it stands, everything would be there twice.
  let c = vec3f(id);
  let way = vec3f(g.wind.x * between.span, 0.0, 0.0);
  let before = c - between.mix * way;
  let after = c + (1.0 - between.mix) * way;
  let a = textureSampleLevel(first_t, lin, (before + 0.5) / cells_in(textureDimensions(first_t)), 0.0);
  let b = textureSampleLevel(second_t, lin, (after + 0.5) / cells_in(textureDimensions(second_t)), 0.0);
  // The smoke on a wall must not show before its nose or behind its tail: the moment that would bring it counts less.
  let here = off_wall(c) + 1e-3;
  let u = (1.0 - between.mix) * min(1.0, (off_wall(before) + 1e-3) / here);
  let v = between.mix * min(1.0, (off_wall(after) + 1e-3) / here);
  let s = (u * a + v * b) / (u + v);
  textureStore(show, id, vec4f(0.0, 0.0, select(0.0, 2.0 * s.y / s.w - 1.0, s.w > 0.0), max(s.x, smoke_source(phi))));
}
