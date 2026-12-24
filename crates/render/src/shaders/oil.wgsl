// Friction lines: short lines on the bodies along the wall shear, as oil shows them in a wind
// tunnel. They converge where the flow leaves the wall and part where it comes back. Unlike the
// dye they know nothing of the air above the wall.
struct Port { pos: vec3f, part: f32, n: vec3f, pad: f32 };
struct Part { m: mat4x4f, color: vec4f, look: vec4f }; // color.w: 1 if visible
// w: -4 where the line ends, else the friction in 64ths of its scale (0..64) times 4 plus
// whether it points against the wind (-1..1, smooth).
@group(1) @binding(0) var<storage, read_write> pts: array<vec4f>;
@group(1) @binding(1) var<storage, read> ports: array<Port>;
@group(1) @binding(2) var<storage, read> parts: array<Part>;

fn slope(p: vec3f) -> vec3f {
  let e = vec2f(0.7 * g.lo.w, 0.0);
  return vec3f(phi_at(p + e.xyy) - phi_at(p - e.xyy), phi_at(p + e.yxy) - phi_at(p - e.yxy), phi_at(p + e.yyx) - phi_at(p - e.yyx));
}

@compute @workgroup_size(64)
fn cs_oil(@builtin(global_invocation_id) id: vec3u) {
  let M = u32(g.oil.w);
  let lines = u32(g.oil.z);
  if id.x >= lines { return; }
  let port = ports[u32((f32(id.x) + 0.5) / f32(lines) * f32(arrayLength(&ports)))];
  let part = parts[u32(port.part)];
  var p = (part.m * vec4f(port.pos, 1.0)).xyz;
  var n = normalize((part.m * vec4f(port.n, 0.0)).xyz);
  let step = 0.13 * g.n.w / f32(M - 1u);
  var alive = part.color.w > 0.5 && inside_box(p);
  var last = vec3f(0.0);
  var count = 0u;
  for (var k = 0u; k < M; k++) {
    var mark = -4.0;
    if alive {
      let s = shear_at(p, n);
      let t = s.xyz - n * dot(s.xyz, n);
      let size = length(t);
      let e = t / max(size, 1e-9);
      // Where a line would turn back it has met a separation line.
      alive = s.w > 0.0 && size > 1e-7 && dot(e, last) >= 0.0;
      if alive {
        mark = 4.0 * round(64.0 * clamp(size / g.oil.x, 0.0, 1.0)) + 1.0 - 2.0 * smoothstep(-0.2, 0.0, s.x / max(length(s.xyz), 1e-9));
        last = e;
        count++;
      }
    }
    pts[id.x * M + k] = vec4f(p, mark);
    if alive {
      p += last * step;
      // Back onto the wall, unless the grid has lost the body there (at a thin edge).
      let d = slope(p);
      let phi = phi_at(p);
      if length(d) > 0.3 && abs(phi) < 1.0 {
        n = normalize(d);
        p -= n * phi * g.lo.w;
      } else { alive = false; }
    }
  }
  // Specks tell nothing.
  if count < 4u { pts[id.x * M + 1u].w = -4.0; pts[id.x * M + 2u].w = -4.0; }
}
