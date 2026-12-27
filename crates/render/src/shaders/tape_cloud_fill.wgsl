struct Moment { count: u32, scale: u32, blocks: array<u32> };
@group(1) @binding(0) var<storage, read> moment: Moment;
// Density, sense of rotation, nothing, 1 where the sense is known: it is averaged over those places only.
@group(1) @binding(1) var smoke: texture_storage_3d<rgba8unorm, write>;

fn block_at(number: u32) -> vec3u {
  let n = block_count(textureDimensions(smoke));
  return vec3u(number % n.x, number / n.x % n.y, number / (n.x * n.y));
}

// One group per block.
@compute @workgroup_size(64)
fn cs_fill_cloud(@builtin(workgroup_id) group: vec3u, @builtin(local_invocation_index) i: u32) {
  let b = group.x + 65535u * group.y;
  if b >= moment.count { return; }
  let at = b * BLOCK;
  let c = place_in(block_at(moment.blocks[at]), i);
  if any(c >= textureDimensions(smoke)) { return; }
  let range = unpack2x16unorm(moment.blocks[at + 1u]);
  let share = f32((moment.blocks[at + 3u + i / 8u] >> (4u * (i % 8u))) & 15u) / 15.0;
  let sense = f32((moment.blocks[at + 2u] >> (4u * eighth(i))) & 15u) / 14.0;
  textureStore(smoke, c, vec4f(mix(range.x, range.y, share), sense, 0.0, 1.0));
}

// The same blocks as clean air again.
@compute @workgroup_size(64)
fn cs_wipe_cloud(@builtin(workgroup_id) group: vec3u, @builtin(local_invocation_index) i: u32) {
  let b = group.x + 65535u * group.y;
  if b >= moment.count { return; }
  let c = place_in(block_at(moment.blocks[b * BLOCK]), i);
  if any(c >= textureDimensions(smoke)) { return; }
  textureStore(smoke, c, vec4f(0.0));
}
