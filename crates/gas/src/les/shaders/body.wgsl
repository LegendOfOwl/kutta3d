// What the free cells see behind their walls: the flow on their own side turned over at the wall, so that nothing passes. Every face has
// images of its own; at an edge or behind a thin plate one cell of the body would have to show two.
// The stress of a turbulent layer on a wall without heat flow, from the speed at some height in it: u+ = 8.3 y+^(1/7) with the density and
// the viscosity at the reference temperature of Eckert.
fn stress(w: Air, along: f32, height: f32) -> f32 {
    let warm = G * w.p / w.a.x;
    let mach2 = along * along / warm;
    let hot = warm * (0.5 + 0.5 * (1.0 + 0.178 * mach2) + 0.039 * mach2);
    let density = G * w.p / hot;
    let thin = p.viscosity * pow(hot, 0.76) / density;
    let u = pow(along / 8.3 * pow(thin / height, 1.0 / 7.0), 0.875);
    return density * u * u;
}

@compute @workgroup_size(64)
fn fold(@builtin(global_invocation_id) id: vec3u) {
    if (id.x >= p.walls) { return; }
    let g = 7u * id.x;
    let n = vec3f(bitcast<f32>(mirror[g]), bitcast<f32>(mirror[g + 1u]), bitcast<f32>(mirror[g + 2u]));
    for (var deep = 0u; deep < 2u; deep++) {
        let w = load(mirror[g + 3u + deep]);
        let v = w.a.yzw - 2.0 * dot(w.a.yzw, n) * n;
        let k = 13u * id.x + 5u * deep;
        behind[k] = w.a.x;
        behind[k + 1u] = v.x;
        behind[k + 2u] = v.y;
        behind[k + 3u] = v.z;
        behind[k + 4u] = w.p;
    }
    var drag = vec3f(0.0);
    if (p.viscosity > 0.0) {
        let w = load(mirror[g + 3u]);
        let v = w.a.yzw - dot(w.a.yzw, n) * n;
        let along = max(length(v), 1e-6);
        drag = v / along * stress(w, along, bitcast<f32>(mirror[g + 5u])) * bitcast<f32>(mirror[g + 6u]);
    }
    let k = 13u * id.x + 10u;
    behind[k] = drag.x;
    behind[k + 1u] = drag.y;
    behind[k + 2u] = drag.z;
}
