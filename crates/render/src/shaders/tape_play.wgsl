struct Play {
  mix: f32,      // from the first moment to the second
  walls: f32,    // the same for the pressure; 0 or 1 where the two moments have other cells
  count: u32,    // of cells at the walls
  smoke: u32,    // words of the smoke in a moment
};
// The nodes as `cs_smoke` leaves them, and behind them how fast each one moves.
@group(1) @binding(0) var<storage, read_write> nodes: array<vec4f>;
@group(1) @binding(1) var<storage, read> first: array<u32>;
@group(1) @binding(2) var<storage, read> second: array<u32>;
@group(1) @binding(3) var<storage, read> cells: array<u32>;
@group(1) @binding(4) var<uniform> play: Play;
@group(1) @binding(5) var field: texture_storage_3d<rgba16float, write>;

fn unpacked(a: vec3u) -> vec4f {
  let p = g.lo.xyz + (g.hi.xyz - g.lo.xyz) * vec3f(a) / 65534.0;
  return vec4f(p, select(1.0, 0.0, a.x == GONE));
}
fn three(w: vec3u, odd: bool) -> vec3u {
  return select(vec3u(w.x & 0xffffu, w.x >> 16u, w.y & 0xffffu), vec3u(w.y >> 16u, w.z & 0xffffu, w.z >> 16u), odd);
}

@compute @workgroup_size(64)
fn cs_play_smoke(@builtin(global_invocation_id) id: vec3u) {
  let i = id.x;
  let total = node_count();
  if i >= total { return; }
  let K = u32(g.smoke.x);
  let life = g.smoke.y;
  let age = fract(f32(i % K) / f32(K) + g.smoke.z) * life;
  // Cells of flow since the first moment and until the second.
  let span = g.smoke.w;
  let since = play.mix * span;
  let left = span - since;
  let at = 3u * (i / 2u);
  let a = unpacked(three(vec3u(first[at], first[at + 1u], first[at + 2u]), (i & 1u) == 1u));
  let b = unpacked(three(vec3u(second[at], second[at + 1u], second[at + 2u]), (i & 1u) == 1u));
  var p = a.xyz;
  var alive = a.w > 0.0;
  var speed = 0.0;
  if age < since {
    // It left the rake after the first moment.
    let start = seed_point(i / K / u32(g.rake_size.w), i / K % u32(g.rake_size.w));
    let whole = max(age + left, 1e-3);
    p = mix(start, b.xyz, age / whole);
    speed = distance(start, b.xyz) / (whole * g.lo.w);
    alive = b.w > 0.0;
  } else if age + left < life {
    p = mix(a.xyz, b.xyz, play.mix);
    speed = distance(a.xyz, b.xyz) / max(span * g.lo.w, 1e-9);
    alive = alive && b.w > 0.0;
  }
  // Otherwise it has begun anew by the second moment, and is too old to be seen.
  nodes[i] = vec4f(p, select(-(age + 1.0), age + 1.0, alive));
  nodes[total + i] = vec4f(speed, 0.0, 0.0, 0.0);
}

@compute @workgroup_size(64)
fn cs_play_walls(@builtin(global_invocation_id) id: vec3u) {
  let j = id.x + 65535u * 64u * id.y;
  if j >= play.count { return; }
  let at = play.smoke + j / 4u;
  let cp = mix(unpack4x8unorm(first[at])[j % 4u], unpack4x8unorm(second[at])[j % 4u], play.walls);
  textureStore(field, cell_at(cells[j]), vec4f(0.0, 0.0, 0.0, (2.0 * cp - 1.0) * CP));
}
