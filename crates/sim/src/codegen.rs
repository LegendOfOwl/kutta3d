//! Prints the per-direction parts of the step shader from the lattice tables.

use crate::disc::{BANDS, MAX_DISCS, RINGS, SECTORS};
use crate::lattice::{C, M2, PAIRS, ghost, mirror_z, opp, reconstruction, weight};
use std::fmt::Write;

#[derive(Clone, Copy, Debug)]
pub struct Flags {
    pub n: [u32; 3],
    pub symmetric: bool,
    pub ground: bool,
    pub periodic: [bool; 3],
    pub workgroup: [u32; 3],
    /// Store populations as 16-bit floats.
    pub compact: bool,
    /// See `Options::isotropic`.
    pub isotropic: bool,
}

/// Factor on populations that are stored as 16-bit floats.
pub const COMPACT_SCALE: f32 = 32768.0;

fn lit(v: f64) -> String {
    let s = format!("{:?}", v as f32);
    if v < 0.0 { format!("({s})") } else { s }
}

/// Signed sum of terms with small integer factors, skipping zeros.
fn sum(terms: impl Iterator<Item = (i32, String)>) -> String {
    let mut s = String::new();
    for (k, t) in terms.filter(|t| t.0 != 0) {
        s += match (k > 0, s.is_empty()) {
            (true, true) => "",
            (true, false) => " + ",
            (false, true) => "-",
            (false, false) => " - ",
        };
        s += &t;
    }
    if s.is_empty() { "0.0".into() } else { s }
}

/// `collision(variant)` text: moments of the pulled f0..f18.
fn moments() -> String {
    let mut s = String::new();
    // Opposite pairs share all even moments through their sum and all odd ones
    // through their difference.
    for k in PAIRS {
        let i = 2 * k + 1;
        let _ = writeln!(s, "    let s{k} = f{i} + f{};\n    let d{k} = f{i} - f{};", i + 1, i + 1);
    }
    let _ = writeln!(s, "    var drho = f0 + {};", sum(PAIRS.map(|k| (1, format!("s{k}")))));
    let j: Vec<String> = (0..3).map(|a| sum(PAIRS.map(|k| (C[2 * k + 1][a], format!("d{k}"))))).collect();
    let _ = writeln!(s, "    var j = vec3f({});", j.join(", "));
    let _ = writeln!(s, "    var pn: array<f32, 6>;\n    {{\n    let v = j / clamp(1.0 + drho, 0.5, 2.0);\n    let iso = drho * {};", lit(1.0 / 3.0));
    for (m, (a, b)) in M2.into_iter().enumerate() {
        let t = sum(PAIRS.map(|k| (C[2 * k + 1][a] * C[2 * k + 1][b], format!("s{k}"))));
        let iso = if a == b { " - iso" } else { "" };
        let _ = writeln!(s, "    pn[{m}] = {t} - j[{a}] * v[{b}]{iso};");
    }
    s + "    }\n"
}

/// Reconstruct and store all populations from drho, rho, j, u and pn.
fn store(isotropic: bool) -> String {
    let mut s = String::new();
    for (m, (a, b)) in M2.into_iter().enumerate() {
        let _ = writeln!(s, "    let a{m} = j[{a}] * u[{b}] + pn[{m}];");
    }
    s += "    let xxy = j.x * u.x * u.y + 2.0 * u.x * pn[3] + u.y * pn[0];
    let yzz = j.y * u.z * u.z + 2.0 * u.z * pn[5] + u.y * pn[2];
    let xzz = j.x * u.z * u.z + 2.0 * u.z * pn[4] + u.x * pn[2];
    let xyy = j.x * u.y * u.y + 2.0 * u.y * pn[3] + u.x * pn[1];
    let yyz = j.y * u.y * u.z + 2.0 * u.y * pn[5] + u.z * pn[1];
    let xxz = j.x * u.x * u.z + 2.0 * u.x * pn[4] + u.z * pn[0];
    let t0 = xxy + yzz;
    let t1 = xxy - yzz;
    let t2 = xzz + xyy;
    let t3 = xzz - xyy;
    let t4 = yyz + xxz;
    let t5 = yyz - xxz;\n";
    let name = |m: usize| match m {
        0 => "drho".to_string(),
        1..=3 => format!("j[{}]", m - 1),
        4..=9 => format!("a{}", m - 4),
        _ => format!("t{}", m - 10),
    };
    let odd = |m: usize| (1..=3).contains(&m) || m >= 10;
    let part = |i: usize, want_odd: bool| {
        let r = reconstruction(i);
        let t: Vec<String> = (0..16)
            .filter(|m| odd(*m) == want_odd && r[*m].abs() > 1e-12)
            .map(|m| format!("{} * {}", lit(r[m]), name(m)))
            .collect();
        t.join(" + ")
    };
    if isotropic {
        s += "    let g0 = j.x * u.x * (1.0 / 6.0);\n    let g1 = j.y * u.y * (1.0 / 6.0);\n    let g2 = j.z * u.z * (1.0 / 6.0);\n";
    }
    let round = |i: usize| -> String {
        let used = (0..3).filter(|k| isotropic && ghost(i, *k) != 0.0);
        used.map(|k| format!(" + {} * g{k}", lit(ghost(i, k)))).collect()
    };
    let _ = writeln!(s, "    save(c, {}{});", part(0, false), round(0));
    for k in PAIRS {
        let i = 2 * k + 1;
        let _ = writeln!(s, "    let e{k} = {};\n    let o{k} = {};", part(i, false) + &round(i), part(i, true));
        let _ = writeln!(s, "    save({i}u * N + c, e{k} + o{k});\n    save({}u * N + c, e{k} - o{k});", i + 1);
    }
    s
}

fn ivec(i: usize) -> String {
    format!("vec3i({}, {}, {})", C[i][0], C[i][1], C[i][2])
}

/// The places in step.wgsl where a disc acts, see disc.wgsl for the derivation. Without a
/// disc the lines go away altogether, so the shader stays what it was.
fn disc_parts(on: bool, measure: bool) -> [(&'static str, String); 4] {
    let names = ["//{disc_lib}\n", "//{disc_before}\n", "//{disc_measure}\n", "//{disc_after}\n"];
    if !on {
        return names.map(|n| (n, String::new()));
    }
    let lib = format!(
        "const PI = 3.1415927;\nconst MAX_DISCS = {MAX_DISCS};\nconst RINGS = {RINGS};\nconst SECTORS = {SECTORS};\nconst BANDS = {BANDS};\n{}\n",
        include_str!("disc.wgsl").replace("\r\n", "\n")
    );
    let squares: Vec<String> = M2.iter().map(|(a, b)| format!("blow[{a}] * blow[{b}]")).collect();
    let before = format!(
        "    let blow = disc_push(p);\n    j += 0.5 * blow;\n    let blow2 = array<f32, 6>({});\n    let quarter = 0.25 / rho;\n    \
         for (var k = 0; k < 6; k++) {{ pn[k] += quarter * blow2[k]; }}\n",
        squares.join(", ")
    );
    let after = "    for (var k = 0; k < 6; k++) { pn[k] -= quarter * blow2[k]; }\n    j += 0.5 * blow;\n    u = j / rho;\n";
    let sums = if measure { "    disc_measure(p, u);\n" } else { "" };
    let text = [lib, before, sums.into(), after.into()];
    let mut it = text.into_iter();
    names.map(|n| (n, it.next().unwrap()))
}

/// Complete shader. `measure` adds loads and the macroscopic texture; without
/// `write` the state is left alone (a refresh while the flow is paused). `discs` adds the
/// body force of disc.wgsl and three more bindings.
pub fn step_shader(f: &Flags, measure: bool, write: bool, discs: bool) -> String {
    let [nx, ny, nz] = f.n;
    let stride = [1i64, nx as i64, nx as i64 * ny as i64];
    let [px, py, pz] = f.periodic;
    let [wx, wy, wz] = f.workgroup;
    // Scaled into the upper part of the f16 range, where small values keep their digits;
    // healthy populations (differences from rest) stay far below the largest one, 2.
    let stored = if f.compact {
        format!("enable f16;\nalias Stored = f16;\nconst STORE_SCALE = {};\n", lit(COMPACT_SCALE as f64))
    } else {
        "alias Stored = f32;\nconst STORE_SCALE = 1.0;\n".into()
    };
    let mut head = stored
        + &format!(
        "const NX = {nx};\nconst NY = {ny};\nconst NZ = {nz};\nconst N = {}u;\nconst SYM = {};\nconst GROUND = {};\n\
         const PER = vec3<bool>({px}, {py}, {pz});\nconst MEASURE = {measure};\nconst WRITE = {write};\n\
         const WGX = {wx};\nconst WGY = {wy};\nconst WGZ = {wz};\n",
        nx as u64 * ny as u64 * nz as u64,
        f.symmetric,
        f.ground
    );
    let dirs: Vec<String> = (0..19).map(ivec).collect();
    let _ = writeln!(head, "const DIR = array<vec3i, 19>({});", dirs.join(", "));
    let (mut declare, mut pull, mut edge, mut walls) = (String::new(), String::new(), String::new(), String::new());
    declare += "    let f0 = load(c);\n";
    edge += "        var belt = vec3f(0.0);\n        if GROUND && p.y == 0 { belt = belt_velocity(c, tau0); }\n";
    for i in 1..19 {
        let (o, m) = (opp(i), mirror_z(i));
        let _ = writeln!(declare, "    var f{i}: f32;");
        let off: i64 = (0..3).map(|a| C[i][a] as i64 * stride[a]).sum();
        let sign = if off > 0 { "-" } else { "+" };
        let _ = writeln!(pull, "        f{i} = load({i}u * N + c {sign} {}u);", off.abs());
        let fetch = format!("fetch({i}u, {m}u, p - {})", ivec(i));
        if f.ground && C[i][1] == 1 {
            // Half-way bounce-back from the belt.
            let kick = lit(6.0 * weight(i));
            let _ = writeln!(
                edge,
                "        if p.y == 0 {{ f{i} = load({o}u * N + c) + {kick} * dot(vec3f({}), belt); }} else {{ f{i} = {fetch}; }}",
                ivec(i)
            );
        } else {
            let _ = writeln!(edge, "        f{i} = {fetch};");
        }
        let _ = writeln!(
            walls,
            "        f{i} = link({i}u, {o}u, {m}u, {}u, {}, {}, p, c, phi, f{i});",
            mirror_z(o),
            ivec(i),
            lit(weight(i))
        );
    }
    let mut body = include_str!("step.wgsl").replace("\r\n", "\n");
    for (name, text) in disc_parts(discs, measure) {
        body = body.replace(name, &text);
    }
    let body = body
        .replace("//{store_eq}", &store(f.isotropic))
        .replace("//{declare}", &declare)
        .replace("//{pull}", &pull)
        .replace("//{pull_edge}", &edge)
        .replace("//{walls}", &walls)
        .replace("//{moments}", &moments())
        .replace("//{store}", &store(f.isotropic));
    head + &body
}
