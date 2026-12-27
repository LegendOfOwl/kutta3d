// What passes a face: states on both sides of it from the cells around, and the flux between them.

// Thornber's correction for slow eddies.
override LOW = true;

// The limiter of van Albada, for every quantity.
fn slope(a: vec4f, b: vec4f) -> vec4f {
    let e = 1e-6;
    return select(vec4f(0.0), (a * (b * b + e) + b * (a * a + e)) / (a * a + b * b + 2.0 * e), a * b > vec4f(0.0));
}

fn slope1(a: f32, b: f32) -> f32 {
    let e = 1e-6;
    return select(0.0, (a * (b * b + e) + b * (a * a + e)) / (a * a + b * b + 2.0 * e), a * b > 0.0);
}

// Flux through a face between two states whose velocity across it stands first: Toro, Spruce and Speares (HLLC), or
// Harten, Lax and van Leer (HLL) at strong shocks.
fn flux(l: Air, r: Air, strong: bool) -> Air {
    let al = sqrt(G * l.p / l.a.x);
    let ar = sqrt(G * r.p / r.a.x);
    let sl = min(l.a.y - al, r.a.y - ar);
    let sr = max(l.a.y + al, r.a.y + ar);
    let el = l.p / (G - 1.0) + 0.5 * l.a.x * dot(l.a.yzw, l.a.yzw);
    let er = r.p / (G - 1.0) + 0.5 * r.a.x * dot(r.a.yzw, r.a.yzw);
    let ul = vec4f(l.a.x, l.a.x * l.a.yzw);
    let ur = vec4f(r.a.x, r.a.x * r.a.yzw);
    let fl = Air(ul * l.a.y + vec4f(0.0, l.p, 0.0, 0.0), l.a.y * (el + l.p));
    let fr = Air(ur * r.a.y + vec4f(0.0, r.p, 0.0, 0.0), r.a.y * (er + r.p));
    if (sl >= 0.0) { return fl; }
    if (sr <= 0.0) { return fr; }
    if (strong) {
        let d = 1.0 / (sr - sl);
        return Air((sr * fl.a - sl * fr.a + sl * sr * (ur - ul)) * d, (sr * fl.p - sl * fr.p + sl * sr * (er - el)) * d);
    }
    let ml = l.a.x * (sl - l.a.y);
    let mr = r.a.x * (sr - r.a.y);
    let s = (r.p - l.p + l.a.y * ml - r.a.y * mr) / (ml - mr);
    if (s >= 0.0) {
        let k = ml / (sl - s);
        return Air(fl.a + sl * (k * vec4f(1.0, s, l.a.zw) - ul), fl.p + sl * (k * (el / l.a.x + (s - l.a.y) * (s + l.p / ml)) - el));
    }
    let k = mr / (sr - s);
    return Air(fr.a + sr * (k * vec4f(1.0, s, r.a.zw) - ur), fr.p + sr * (k * (er / r.a.x + (s - r.a.y) * (s + r.p / mr)) - er));
}

// Between the third and the fourth of six cells in a row. `s`: share of the limited states.
fn face(w0: Air, w1: Air, w2: Air, w3: Air, w4: Air, w5: Air, s: f32, hard: bool, up: vec4f, up4: f32, down: vec4f, down4: f32) -> Air {
    var l = Air(vec4f(0.0), 0.0);
    var r = l;
    if (!LIMITED && s < 1.0) {
        l = Air(up.x * w0.a + up.y * w1.a + up.z * w2.a + up.w * w3.a + up4 * w4.a, up.x * w0.p + up.y * w1.p + up.z * w2.p + up.w * w3.p + up4 * w4.p);
        r = Air(down.x * w1.a + down.y * w2.a + down.z * w3.a + down.w * w4.a + down4 * w5.a, down.x * w1.p + down.y * w2.p + down.z * w3.p + down.w * w4.p + down4 * w5.p);
    }
    if (LIMITED || s > 0.0) {
        let t = select(s, 1.0, LIMITED);
        let l2 = Air(w2.a + 0.5 * slope(w2.a - w1.a, w3.a - w2.a), w2.p + 0.5 * slope1(w2.p - w1.p, w3.p - w2.p));
        let r2 = Air(w3.a - 0.5 * slope(w3.a - w2.a, w4.a - w3.a), w3.p - 0.5 * slope1(w3.p - w2.p, w4.p - w3.p));
        l = Air(mix(l.a, l2.a, t), mix(l.p, l2.p, t));
        r = Air(mix(r.a, r2.a, t), mix(r.p, r2.p, t));
    }
    if (l.a.x < 0.1 * w2.a.x || l.p < 0.1 * w2.p || r.a.x < 0.1 * w3.a.x || r.p < 0.1 * w3.p) {
        atomicAdd(&tally[0], 1u);
        return flux(w2, w3, true);
    }
    if (LOW) {
        // Thornber and others, 2008: slow eddies must not pay for the speed of sound.
        let m = sqrt(max(dot(l.a.yzw, l.a.yzw) * l.a.x / l.p, dot(r.a.yzw, r.a.yzw) * r.a.x / r.p) / G);
        let half = 0.5 * min(1.0, m) * (l.a.yzw - r.a.yzw);
        let middle = 0.5 * (l.a.yzw + r.a.yzw);
        l.a = vec4f(l.a.x, middle + half);
        r.a = vec4f(r.a.x, middle - half);
    }
    return flux(l, r, hard);
}
