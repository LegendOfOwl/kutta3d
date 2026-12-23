//! The little linear algebra the wing methods need: vectors, a dense LU, eigenvalues of
//! small matrices and a matrix exponential.

use rayon::prelude::*;

pub type V3 = [f64; 3];

pub fn add(a: V3, b: V3) -> V3 { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
pub fn sub(a: V3, b: V3) -> V3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
pub fn mul(a: V3, s: f64) -> V3 { [a[0] * s, a[1] * s, a[2] * s] }
pub fn dot(a: V3, b: V3) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn norm(a: V3) -> f64 { dot(a, a).sqrt() }
pub fn unit(a: V3) -> V3 {
    let n = norm(a);
    if n > 0.0 { mul(a, 1.0 / n) } else { [0.0; 3] }
}
pub fn lerp(a: V3, b: V3, t: f64) -> V3 { add(a, mul(sub(b, a), t)) }

/// LU factors with partial pivoting, row major.
pub struct Lu {
    n: usize,
    a: Vec<f64>,
    perm: Vec<usize>,
}

impl Lu {
    pub fn new(n: usize, mut a: Vec<f64>) -> Result<Lu, String> {
        let mut perm: Vec<usize> = (0..n).collect();
        for k in 0..n {
            let p = (k..n).max_by(|&i, &j| a[i * n + k].abs().total_cmp(&a[j * n + k].abs())).unwrap();
            if !(a[p * n + k].abs() > 1e-13) {
                return Err("singular system: overlapping or degenerate surfaces".into());
            }
            if p != k {
                for j in 0..n {
                    a.swap(p * n + j, k * n + j);
                }
                perm.swap(p, k);
            }
            let (head, tail) = a.split_at_mut((k + 1) * n);
            let row = &head[k * n..];
            let elim = |r: &mut [f64]| {
                let f = r[k] / row[k];
                r[k] = f;
                for (x, y) in r[k + 1..].iter_mut().zip(&row[k + 1..]) {
                    *x -= f * y;
                }
            };
            // Threads only pay while the remaining block is large.
            if n - k > 160 {
                tail.par_chunks_mut(n).with_min_len(32).for_each(elim);
            } else {
                tail.chunks_mut(n).for_each(elim);
            }
        }
        Ok(Lu { n, a, perm })
    }

    pub fn solve(&self, b: &[f64]) -> Vec<f64> {
        let n = self.n;
        let mut x: Vec<f64> = self.perm.iter().map(|&i| b[i]).collect();
        for i in 1..n {
            let s: f64 = self.a[i * n..i * n + i].iter().zip(&x[..i]).map(|(a, x)| a * x).sum();
            x[i] -= s;
        }
        for i in (0..n).rev() {
            let s: f64 = self.a[i * n + i + 1..(i + 1) * n].iter().zip(&x[i + 1..]).map(|(a, x)| a * x).sum();
            x[i] = (x[i] - s) / self.a[i * n + i];
        }
        x
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Complex {
    pub re: f64,
    pub im: f64,
}

impl Complex {
    fn new(re: f64, im: f64) -> Self { Complex { re, im } }
    fn add(self, o: Self) -> Self { Self::new(self.re + o.re, self.im + o.im) }
    fn sub(self, o: Self) -> Self { Self::new(self.re - o.re, self.im - o.im) }
    fn mul(self, o: Self) -> Self { Self::new(self.re * o.re - self.im * o.im, self.re * o.im + self.im * o.re) }
    fn conj(self) -> Self { Self::new(self.re, -self.im) }
    pub fn abs(self) -> f64 { self.re.hypot(self.im) }
    fn sqrt(self) -> Self {
        let r = self.abs();
        let re = ((r + self.re) * 0.5).max(0.0).sqrt();
        let im = ((r - self.re) * 0.5).max(0.0).sqrt();
        Self::new(re, if self.im < 0.0 { -im } else { im })
    }
}

/// Eigenvalues of a small real square matrix (row major), by shifted QR in complex
/// arithmetic: slower than the real double shift, but short and hard to get wrong.
pub fn eigenvalues(n: usize, a: &[f64]) -> Vec<Complex> {
    let mut m: Vec<Complex> = a.iter().map(|&x| Complex::new(x, 0.0)).collect();
    let scale = a.iter().fold(0.0f64, |s, x| s.max(x.abs())).max(1e-300);
    let mut out = Vec::with_capacity(n);
    let mut k = n;
    let mut it = 0;
    while k > 0 {
        let off: f64 = (0..k - 1).map(|j| m[(k - 1) * n + j].abs()).sum();
        if k == 1 || off < 1e-14 * scale || it > 500 {
            out.push(m[(k - 1) * n + k - 1]);
            k -= 1;
            it = 0;
            continue;
        }
        // Wilkinson shift from the trailing 2x2 block, perturbed now and then against cycles.
        let (p, q) = (k - 2, k - 1);
        let (a11, a12, a21, a22) = (m[p * n + p], m[p * n + q], m[q * n + p], m[q * n + q]);
        let half = Complex::new(0.5, 0.0);
        let d = a11.sub(a22).mul(half);
        let root = d.mul(d).add(a12.mul(a21)).sqrt();
        let mid = a11.add(a22).mul(half);
        let (l1, l2) = (mid.add(root), mid.sub(root));
        let mut mu = if l1.sub(a22).abs() < l2.sub(a22).abs() { l1 } else { l2 };
        it += 1;
        if it % 30 == 0 {
            mu = mu.add(Complex::new(off, off * 0.5));
        }
        for i in 0..k {
            m[i * n + i] = m[i * n + i].sub(mu);
        }
        let mut rot = Vec::with_capacity(k);
        for c in 0..k {
            for r in c + 1..k {
                let (x, y) = (m[c * n + c], m[r * n + c]);
                let h = x.abs().hypot(y.abs());
                if h == 0.0 {
                    continue;
                }
                let inv = Complex::new(1.0 / h, 0.0);
                let (cx, cy) = (x.mul(inv), y.mul(inv));
                for j in 0..k {
                    let (u, v) = (m[c * n + j], m[r * n + j]);
                    m[c * n + j] = cx.conj().mul(u).add(cy.conj().mul(v));
                    m[r * n + j] = cx.mul(v).sub(cy.mul(u));
                }
                rot.push((c, r, cx, cy));
            }
        }
        for &(c, r, cx, cy) in &rot {
            for i in 0..k {
                let (u, v) = (m[i * n + c], m[i * n + r]);
                m[i * n + c] = u.mul(cx).add(v.mul(cy));
                m[i * n + r] = v.mul(cx.conj()).sub(u.mul(cy.conj()));
            }
        }
        for i in 0..k {
            m[i * n + i] = m[i * n + i].add(mu);
        }
    }
    // A real matrix has real or conjugate roots; drop the rounding noise on the real ones.
    for e in &mut out {
        if e.im.abs() < 1e-9 * (e.re.abs() + 1e-9 * scale) {
            e.im = 0.0;
        }
    }
    out
}

/// exp(a) by scaling and squaring of the Taylor series.
pub fn expm(n: usize, a: &[f64]) -> Vec<f64> {
    let norm = (0..n).map(|i| a[i * n..(i + 1) * n].iter().map(|x| x.abs()).sum::<f64>()).fold(0.0, f64::max);
    let squarings = if norm > 0.5 { ((norm / 0.5).log2().ceil() as u32).min(60) } else { 0 };
    let s: Vec<f64> = a.iter().map(|x| x / 2f64.powi(squarings as i32)).collect();
    let prod = |x: &[f64], y: &[f64]| {
        let mut z = vec![0.0; n * n];
        for i in 0..n {
            for k in 0..n {
                for j in 0..n {
                    z[i * n + j] += x[i * n + k] * y[k * n + j];
                }
            }
        }
        z
    };
    let mut sum = vec![0.0; n * n];
    for i in 0..n {
        sum[i * n + i] = 1.0;
    }
    let mut term = sum.clone();
    for k in 1..=14 {
        term = prod(&term, &s);
        for (t, u) in term.iter_mut().zip(sum.iter_mut()) {
            *t /= k as f64;
            *u += *t;
        }
    }
    for _ in 0..squarings {
        sum = prod(&sum, &sum);
    }
    sum
}
