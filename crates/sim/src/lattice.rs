//! D3Q19 velocity set, the coefficients of the recursive-regularized collision,
//! and a CPU twin of that collision. The WGSL generator prints its code from the
//! same tables, so the unit tests here also cover the shader's arithmetic.

/// Directions come in opposite pairs (1,2), (3,4), ...: the odd member first.
pub const C: [[i32; 3]; 19] = [
    [0, 0, 0],
    [1, 0, 0],
    [-1, 0, 0],
    [0, 1, 0],
    [0, -1, 0],
    [0, 0, 1],
    [0, 0, -1],
    [1, 1, 0],
    [-1, -1, 0],
    [1, -1, 0],
    [-1, 1, 0],
    [1, 0, 1],
    [-1, 0, -1],
    [1, 0, -1],
    [-1, 0, 1],
    [0, 1, 1],
    [0, -1, -1],
    [0, 1, -1],
    [0, -1, 1],
];

pub const PAIRS: std::ops::Range<usize> = 0..9;

pub fn weight(i: usize) -> f64 {
    match i {
        0 => 1.0 / 3.0,
        1..=6 => 1.0 / 18.0,
        _ => 1.0 / 36.0,
    }
}

pub fn opp(i: usize) -> usize {
    if i == 0 { 0 } else { ((i - 1) ^ 1) + 1 }
}

/// Direction with the z component mirrored (specular reflection at z = 0).
pub fn mirror_z(i: usize) -> usize {
    let c = [C[i][0], C[i][1], -C[i][2]];
    C.iter().position(|d| *d == c).unwrap()
}

/// Order of the second moments everywhere: xx, yy, zz, xy, xz, yz.
pub const M2: [(usize, usize); 6] = [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)];

/// `f_i - w_i` is the dot product of this row with
/// `[drho, jx, jy, jz, A(M2) x6, xxy+yzz, xxy-yzz, xzz+xyy, xzz-xyy, yyz+xxz, yyz-xxz]`.
pub type Row = [f64; 16];

/// Hermite reconstruction on D3Q19. Only the combinations of third-order
/// polynomials that the 19 velocities can represent appear (Coreixas, Feng);
/// everything else would alias into momentum.
pub fn reconstruction(i: usize) -> Row {
    let c = C[i].map(|v| v as f64);
    let w = weight(i);
    let h3 = |a: usize, b: usize| (c[a] * c[a] - 1.0 / 3.0) * c[b];
    let (x, y, z) = (0, 1, 2);
    let mut r = [0.0; 16];
    r[0] = w;
    for a in 0..3 {
        r[1 + a] = 3.0 * w * c[a];
    }
    for (k, (a, b)) in M2.into_iter().enumerate() {
        // Off-diagonal entries appear twice in the full contraction H2:A2.
        r[4 + k] = if a == b { 4.5 * w * (c[a] * c[a] - 1.0 / 3.0) } else { 9.0 * w * c[a] * c[b] };
    }
    for (k, (p, q)) in [(h3(x, y), h3(z, y)), (h3(z, x), h3(y, x)), (h3(y, z), h3(x, z))].into_iter().enumerate() {
        r[10 + 2 * k] = 13.5 * w * (p + q);
        r[11 + 2 * k] = 4.5 * w * (p - q);
    }
    r
}

/// Collide shifted populations `f_i - w_i`; the reference for the shader.
pub fn collide(f: &[f64; 19], tau: f64, cs: f64) -> [f64; 19] {
    let drho: f64 = f.iter().sum();
    let rho = 1.0 + drho;
    let j: [f64; 3] = std::array::from_fn(|a| (0..19).map(|i| f[i] * C[i][a] as f64).sum());
    let u = j.map(|v| v / rho);
    let p: [f64; 6] = std::array::from_fn(|k| {
        let (a, b) = M2[k];
        let s: f64 = (0..19).map(|i| f[i] * (C[i][a] * C[i][b]) as f64).sum();
        s - rho * u[a] * u[b] - if a == b { drho / 3.0 } else { 0.0 }
    });
    let mag = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2] + 2.0 * (p[3] * p[3] + p[4] * p[4] + p[5] * p[5])).sqrt();
    let tau = 0.5 * (tau + (tau * tau + 18.0 * 2f64.sqrt() * cs * cs * mag / rho).sqrt());
    reconstruct(drho, j, p.map(|v| v * (1.0 - 1.0 / tau)))
}

/// Shifted populations with the given density, momentum and non-equilibrium
/// second moments; the third-order ones follow by recursion.
pub fn reconstruct(drho: f64, j: [f64; 3], p: [f64; 6]) -> [f64; 19] {
    let rho = 1.0 + drho;
    let [ux, uy, uz] = j.map(|v| v / rho);
    let [pxx, pyy, pzz, pxy, pxz, pyz] = p;
    let xxy = rho * ux * ux * uy + 2.0 * ux * pxy + uy * pxx;
    let yzz = rho * uy * uz * uz + 2.0 * uz * pyz + uy * pzz;
    let xzz = rho * ux * uz * uz + 2.0 * uz * pxz + ux * pzz;
    let xyy = rho * ux * uy * uy + 2.0 * uy * pxy + ux * pyy;
    let yyz = rho * uy * uy * uz + 2.0 * uy * pyz + uz * pyy;
    let xxz = rho * ux * ux * uz + 2.0 * ux * pxz + uz * pxx;
    let u = [ux, uy, uz];
    let mut m = [0.0; 16];
    m[0] = drho;
    m[1..4].copy_from_slice(&j);
    for (k, (a, b)) in M2.into_iter().enumerate() {
        m[4 + k] = rho * u[a] * u[b] + p[k];
    }
    m[10..].copy_from_slice(&[xxy + yzz, xxy - yzz, xzz + xyy, xzz - xyy, yyz + xxz, yyz - xxz]);
    std::array::from_fn(|i| reconstruction(i).iter().zip(&m).map(|(a, b)| a * b).sum())
}

/// What the equilibrium of population i needs besides `reconstruction` per rho u_k^2 / 6 for
/// the fourth-order moment of the plane across axis k to be that of a gas. On D3Q19 the
/// polynomial H2_zz is not orthogonal to cx^2 cy^2, so without this the moment carries
/// -rho uz^2 / 6, which singles out the axes of the grid: a round jet turns into a star of four
/// points within a few diameters (compare Bauer, Silva and Ruede 2020 on the truncation errors
/// of D3Q19). Lower moments do not notice. The non-equilibrium part must stay out: with it the
/// scheme is unstable.
pub fn ghost(i: usize, k: usize) -> f64 {
    let on = |a: usize| C[i][a % 3] != 0;
    match (on(k), on(k + 1), on(k + 2)) {
        (false, false, false) => 1.0,
        (false, true, true) => 0.25,
        (false, true, false) | (false, false, true) => -0.5,
        _ => 0.0,
    }
}

pub fn equilibrium(rho: f64, u: [f64; 3]) -> [f64; 19] {
    reconstruct(rho - 1.0, u.map(|v| v * rho), [0.0; 6])
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Small deterministic generator, so failures reproduce.
    fn rng(seed: &mut u64) -> f64 {
        *seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (*seed >> 33) as f64 / (1u64 << 31) as f64 * 2.0 - 1.0
    }

    fn moments(f: &[f64; 19]) -> (f64, [f64; 3], [f64; 6]) {
        let s = |g: &dyn Fn(usize) -> f64| (0..19).map(|i| f[i] * g(i)).sum::<f64>();
        (
            s(&|_| 1.0),
            std::array::from_fn(|a| s(&|i| C[i][a] as f64)),
            std::array::from_fn(|k| s(&|i| (C[i][M2[k].0] * C[i][M2[k].1]) as f64)),
        )
    }

    #[test]
    fn velocity_set_is_consistent() {
        assert!(((0..19).map(weight).sum::<f64>() - 1.0).abs() < 1e-14);
        for i in 0..19 {
            assert_eq!(C[opp(i)], C[i].map(|v| -v));
            assert_eq!(mirror_z(mirror_z(i)), i);
        }
        for a in 0..3 {
            let s: f64 = (0..19).map(|i| weight(i) * (C[i][a] * C[i][a]) as f64).sum();
            assert!((s - 1.0 / 3.0).abs() < 1e-14);
        }
    }

    #[test]
    fn collision_keeps_mass_momentum_and_second_moments() {
        let mut s = 7;
        for _ in 0..200 {
            let tau = 0.5 + 0.5 * rng(&mut s).abs() + 1e-3;
            let u: [f64; 3] = std::array::from_fn(|_| 0.1 * rng(&mut s));
            let mut f = equilibrium(1.0 + 0.05 * rng(&mut s), u);
            (0..19).for_each(|i| f[i] += weight(i) * 0.02 * rng(&mut s));
            let g = collide(&f, tau, 0.0);
            let ((r0, j0, s0), (r1, j1, s1)) = (moments(&f), moments(&g));
            assert!((r0 - r1).abs() < 1e-13, "mass {r0} {r1}");
            for a in 0..3 {
                assert!((j0[a] - j1[a]).abs() < 1e-13, "momentum");
            }
            // Every second moment must relax to its equilibrium at rate 1/tau.
            let rho = 1.0 + r0;
            for (k, (a, b)) in M2.into_iter().enumerate() {
                let eq = j0[a] * j0[b] / rho + if a == b { r0 / 3.0 } else { 0.0 };
                let want = eq + (1.0 - 1.0 / tau) * (s0[k] - eq);
                assert!((s1[k] - want).abs() < 1e-13, "second moment {k}: {} {want}", s1[k]);
            }
        }
    }

    #[test]
    fn the_ghost_term_makes_the_planes_isotropic_and_hides_from_lower_moments() {
        let (rho, u) = (1.02, [0.09, -0.04, 0.06]);
        let mut f = equilibrium(rho, u);
        let before = moments(&f);
        (0..19).for_each(|i| f[i] += (0..3).map(|k| ghost(i, k) * rho * u[k] * u[k] / 6.0).sum::<f64>());
        let after = moments(&f);
        assert!((before.0 - after.0).abs() < 1e-15);
        (0..3).for_each(|a| assert!((before.1[a] - after.1[a]).abs() < 1e-15));
        (0..6).for_each(|k| assert!((before.2[k] - after.2[k]).abs() < 1e-15));
        for (a, b) in [(0, 1), (0, 2), (1, 2)] {
            let m: f64 = (0..19).map(|i| f[i] * (C[i][a] * C[i][a] * C[i][b] * C[i][b]) as f64).sum();
            let want = (rho - 1.0) / 9.0 + rho * (u[a] * u[a] + u[b] * u[b]) / 3.0;
            assert!((m - want).abs() < 1e-14, "{a}{b}: {m} {want}");
        }
    }

    #[test]
    fn third_order_part_matches_the_quadratic_flux() {
        // The representable third moments (all but xxx, yyy, zzz) of the
        // equilibrium must equal rho u u u plus the ideal-gas part. This is what
        // pins the 13.5 and 4.5 factors.
        let (rho, u) = (1.03, [0.07, -0.05, 0.03]);
        let f = equilibrium(rho, u);
        for (a, b) in [(0, 1), (2, 1), (2, 0), (1, 0), (1, 2), (0, 2)] {
            let m: f64 = (0..19).map(|i| f[i] * (C[i][a] * C[i][a] * C[i][b]) as f64).sum();
            let want = rho * u[a] * u[a] * u[b] + rho * u[b] / 3.0;
            assert!((m - want).abs() < 1e-13, "{a}{a}{b}: {m} {want}");
        }
    }
}
