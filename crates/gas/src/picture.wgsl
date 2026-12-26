// The flow as a picture. Values are written as the screen shows them, without conversion.

struct Look {
    // Lower left corner in lengths, lengths per pixel, cell size.
    corner: vec2f,
    pixel: f32,
    dx: f32,
    n: vec2u,
    // 0: open below, 1: mirrored.
    mirror: u32,
    // 0 shocks, 1 Mach number, 2 pressure, 3 temperature, 4 entropy.
    shade: u32,
    // Ends of the scale.
    low: f32,
    high: f32,
    height: f32,
    pad: f32,
}

@group(0) @binding(0) var<uniform> look: Look;
@group(0) @binding(1) var<storage, read> air: array<vec4f>;
@group(0) @binding(2) var<storage, read> depths: array<f32>;

const G = 1.4;

@vertex
fn corners(@builtin(vertex_index) i: u32) -> @builtin(position) vec4f {
    return vec4f(f32(i & 1u) * 4.0 - 1.0, f32(i >> 1u) * 4.0 - 1.0, 0.0, 1.0);
}

fn index(c: vec2i) -> u32 {
    let k = vec2u(clamp(c, vec2i(0), vec2i(look.n) - 1));
    return k.x + look.n.x * k.y;
}

fn depth(q: vec2f) -> f32 {
    let u = q / look.dx - 0.5;
    let c = vec2i(floor(u));
    let t = u - floor(u);
    let below = mix(depths[index(c)], depths[index(c + vec2i(1, 0))], t.x);
    let above = mix(depths[index(c + vec2i(0, 1))], depths[index(c + vec2i(1, 1))], t.x);
    return mix(below, above, t.y);
}

// Density, speed over sound, pressure and temperature over those ahead; only from cells outside the body. The entropy, over
// the gas constant and less that of the air ahead, takes the place of the temperature where it is wanted.
fn sample(q: vec2f) -> vec4f {
    let u = q / look.dx - 0.5;
    let c = vec2i(floor(u));
    let t = u - floor(u);
    var sum = vec4f(0.0);
    var weight = 0.0;
    for (var i = 0; i < 4; i++) {
        let o = vec2i(i & 1, i >> 1);
        let k = index(c + o);
        if (depths[k] < 0.0) { continue; }
        let w = mix(1.0 - t.x, t.x, f32(o.x)) * mix(1.0 - t.y, t.y, f32(o.y));
        let s = air[k];
        let v = s.yz / s.x;
        let p = max((G - 1.0) * (s.w - 0.5 * s.x * dot(v, v)), 1e-4);
        var last = p * G / s.x;
        if (look.shade == 4u) { last = (log(p * G) - G * log(s.x)) / (G - 1.0); }
        sum += w * vec4f(s.x, length(v) / sqrt(G * p / s.x), p * G, last);
        weight += w;
    }
    return sum / max(weight, 1e-4);
}

fn ramp(t: f32) -> vec3f {
    let x = clamp(t, 0.0, 1.0) * 4.0;
    let a = array(vec3f(0.09, 0.13, 0.36), vec3f(0.13, 0.42, 0.72), vec3f(0.32, 0.74, 0.66), vec3f(0.93, 0.80, 0.36), vec3f(0.86, 0.27, 0.18));
    let i = min(u32(x), 3u);
    return mix(a[i], a[i + 1u], x - f32(i));
}

// Less than ahead cannot be: there the calculation errs, and it says so in a colour of its own.
fn entropy_color(s: f32) -> vec3f {
    let c = ramp(log(max(s, look.low) / look.low) / log(look.high / look.low));
    return mix(c, vec3f(0.80, 0.36, 0.86), smoothstep(1.0, 2.0, -s / look.low));
}

fn color(q0: vec2f) -> vec3f {
    let q = vec2f(q0.x, select(q0.y, abs(q0.y), look.mirror == 1u));
    let d = depth(q);
    // The dark lines of a shadow picture: where the density changes most.
    let h = look.dx;
    let own = sample(q);
    let gradient = vec2f(sample(q + vec2f(h, 0.0)).x - sample(q - vec2f(h, 0.0)).x, sample(q + vec2f(0.0, h)).x - sample(q - vec2f(0.0, h)).x) * 0.5;
    var line = length(gradient) / max(own.x, 0.01);
    line *= smoothstep(0.5, 3.0, d);
    var c: vec3f;
    if (look.shade == 0u) {
        c = mix(vec3f(0.80, 0.86, 0.92), vec3f(0.05, 0.08, 0.12), 1.0 - exp(-24.0 * line));
    } else {
        let value = select(select(own.w, own.z, look.shade == 2u), own.y, look.shade == 1u);
        c = ramp((value - look.low) / (look.high - look.low));
        if (look.shade == 4u) { c = entropy_color(own.w); }
        c *= 0.35 + 0.65 * exp(-9.0 * line);
    }
    let body = mix(vec3f(0.36, 0.41, 0.47), vec3f(0.62, 0.68, 0.74), smoothstep(-4.0, 0.0, d));
    let edge = look.pixel / look.dx;
    return mix(body, c, smoothstep(-0.5 * edge, 0.5 * edge, d));
}

@fragment
fn paint(@builtin(position) at: vec4f) -> @location(0) vec4f {
    let q = look.corner + vec2f(at.x, look.height - at.y) * look.pixel;
    return vec4f(color(q), 1.0);
}
