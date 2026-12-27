struct Moment { count: atomic<u32>, scale: u32, blocks: array<u32> };
@group(1) @binding(0) var show_t: texture_3d<f32>;
@group(1) @binding(1) var<storage, read_write> taken: Moment;

const FAINT: f32 = 0.10;  // the same of a shock
const LEAST: f32 = 0.02;  // density that `fs_volume` leaps over

// One invocation per block.
@compute @workgroup_size(4, 4, 4)
fn cs_take_cloud(@builtin(global_invocation_id) id: vec3u) { take(id, false); }
@compute @workgroup_size(4, 4, 4)
fn cs_take_shock(@builtin(global_invocation_id) id: vec3u) { take(id, true); }

fn take(id: vec3u, shocks: bool) {
  let cells = textureDimensions(show_t);
  let scale = taken.scale;
  let places = (cells + scale - 1u) / scale;
  let blocks = block_count(places);
  if any(id >= blocks) { return; }
  let each = scale * scale * scale;
  let last = cells - 1u;
  var density: array<f32, 64>;
  var turning: array<f32, 8>;
  var weight: array<f32, 8>;
  var lo = 1e9;
  var hi = 0.0;
  for (var i = 0u; i < 64u; i++) {
    var sum = 0.0;
    var turn = 0.0;
    for (var k = 0u; k < each; k++) {
      let c = place_in(id, i) * scale + vec3u(k % scale, k / scale % scale, k / (scale * scale));
      // Beyond the tunnel, where a block or a place is not full, the last cells go on.
      let all = textureLoad(show_t, min(c, last), 0);
      let s = select(all, vec4f(0.0, 0.0, 0.0, all.x), shocks);
      sum += s.w;
      turn += s.w * s.z;
    }
    let e = eighth(i);
    turning[e] += turn;
    weight[e] += sum;
    density[i] = clamp(sum / f32(each), 0.0, 1.0);
    lo = min(lo, density[i]);
    hi = max(hi, density[i]);
  }
  if hi < select(LEAST, FAINT, shocks) { return; }
  let slot = atomicAdd(&taken.count, 1u);
  let at = slot * BLOCK;
  if at + BLOCK > arrayLength(&taken.blocks) { return; }
  taken.blocks[at] = id.x + blocks.x * (id.y + blocks.y * id.z);
  taken.blocks[at + 1u] = pack2x16unorm(vec2f(lo, hi));
  var senses = 0u;
  for (var e = 0u; e < 8u; e++) {
    let s = clamp(turning[e] / max(weight[e], 1e-6), -1.0, 1.0);
    senses |= u32(7.0 * s + 7.5) << (4u * e);
  }
  taken.blocks[at + 2u] = senses;
  for (var w = 0u; w < 8u; w++) {
    var word = 0u;
    for (var k = 0u; k < 8u; k++) {
      word |= u32((density[8u * w + k] - lo) / max(hi - lo, 1e-6) * 15.0 + 0.5) << (4u * k);
    }
    taken.blocks[at + 3u + w] = word;
  }
}
