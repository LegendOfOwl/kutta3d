// A recording: where every node of the smoke lines is, and the pressure on the walls. tape_take.wgsl writes one moment
// of the flow, tape_play.wgsl puts back what lies between two of them. A moment is three words for every two nodes, then a
// byte for every cell at the walls.

const CP: f32 = 1.6;      // end of the scale of the stored pressure, a little beyond that of the colours
const GONE: u32 = 65535u;

fn node_count() -> u32 { return u32(g.smoke.x) * u32(g.rake_size.w) * u32(g.rake_size.z); }
fn cell_at(i: u32) -> vec3i {
  let n = vec2u(g.n.xy);
  return vec3i(vec3u(i % n.x, i / n.x % n.y, i / (n.x * n.y)));
}
