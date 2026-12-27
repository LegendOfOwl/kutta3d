// Light that reaches each point through the vortical air, at half the grid's resolution
// and over both mirror halves: what makes a cloud of eddies read as a solid, deep thing.
@group(1) @binding(0) var light: texture_storage_3d<rgba16float, write>;
@group(1) @binding(1) var show_t: texture_3d<f32>;

fn body(p: vec3f) -> f32 {
  if !inside_box(p) { return 0.0; }
  return murk(textureSampleLevel(show_t, lin, (cell_of(p) + 0.5) / g.n.xyz, 0.0));
}

@compute @workgroup_size(4, 4, 4)
fn cs_light(@builtin(global_invocation_id) id: vec3u) {
  let n = textureDimensions(light);
  if any(id >= n) { return; }
  let p = mix(g.lo.xyz, g.hi.xyz, (vec3f(id) + 0.5) / vec3f(n));
  let dx = g.lo.w;
  let key = key_light();
  // Strides grow: near neighbours carve the shapes, far ones shade the whole.
  var sun = 0.0;
  var at = 0.0;
  // The wakes of fins are thin sheets, which wide strides would step over here and there: their shadow would end in stairs.
  let thin = g.vort2.w > 0.5;
  for (var k = 0; k < select(14, 28, thin); k++) {
    let h = min(1.2 * pow(1.22, f32(k)), select(100.0, 3.0, thin));
    at += h;
    sun += body(p + key * at * dx) * h;
  }
  // The sky: a few wide steps in five directions.
  var sky = 0.0;
  for (var k = 0; k < 5; k++) {
    let d = array<vec3f, 5>(
      vec3f(0.0, 1.0, 0.0), vec3f(0.6, 0.5, 0.6), vec3f(-0.6, 0.5, 0.6), vec3f(0.6, 0.5, -0.6), vec3f(-0.6, 0.5, -0.6))[k];
    var tau = 0.0;
    for (var i = 0; i < 4; i++) {
      let r = array<f32, 4>(1.5, 4.0, 9.0, 18.0)[i];
      tau += body(p + d * r * dx) * array<f32, 4>(2.0, 3.5, 7.0, 10.0)[i];
    }
    sky += exp(-0.6 * tau) * 0.2;
  }
  textureStore(light, id, vec4f(sun, sky, 0.0, 0.0));
}
