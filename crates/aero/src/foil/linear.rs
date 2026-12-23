//! Dense linear algebra, row-major.

#[derive(Clone, Debug)]
pub struct Matrix {
    pub rows: usize,
    pub cols: usize,
    pub a: Vec<f64>,
}

impl Matrix {
    pub fn zeros(rows: usize, cols: usize) -> Self {
        Matrix { rows, cols, a: vec![0.0; rows * cols] }
    }

    #[inline]
    pub fn row(&self, i: usize) -> &[f64] {
        &self.a[i * self.cols..(i + 1) * self.cols]
    }

    #[inline]
    pub fn row_mut(&mut self, i: usize) -> &mut [f64] {
        &mut self.a[i * self.cols..(i + 1) * self.cols]
    }

    #[inline]
    pub fn at(&mut self, i: usize, j: usize) -> &mut f64 {
        &mut self.a[i * self.cols + j]
    }

    pub fn get(&self, i: usize, j: usize) -> f64 {
        self.a[i * self.cols + j]
    }

    pub fn mul(&self, o: &Matrix) -> Matrix {
        let mut out = Matrix::zeros(self.rows, o.cols);
        for i in 0..self.rows {
            let dst = &mut out.a[i * o.cols..(i + 1) * o.cols];
            for (k, &f) in self.row(i).iter().enumerate() {
                axpy(dst, f, o.row(k));
            }
        }
        out
    }
}

#[inline(always)]
pub fn axpy(dst: &mut [f64], f: f64, src: &[f64]) {
    if f != 0.0 {
        for (d, s) in dst.iter_mut().zip(src) {
            *d += f * s;
        }
    }
}

/// Solves `m x = rhs` for all columns of `rhs` in place; false when singular.
/// Four pivot rows are applied per sweep over the rest, which halves the memory traffic.
/// Inlined, so that it is compiled for the caller's instruction set.
#[inline(always)]
pub fn solve(m: &mut Matrix, rhs: &mut Matrix) -> bool {
    let n = m.rows;
    let (w, k) = (m.cols, rhs.cols);
    debug_assert!(n == w && rhs.rows == n);
    // Scale rows, so that pivoting compares like with like.
    for i in 0..n {
        let top = m.row(i).iter().fold(0.0f64, |a, b| a.max(b.abs()));
        if !(top.is_finite() && top > 0.0) {
            return false;
        }
        let f = 1.0 / top;
        m.row_mut(i).iter_mut().chain(rhs.row_mut(i)).for_each(|v| *v *= f);
    }
    let mut start = 0;
    while start < n {
        let end = (start + 4).min(n);
        // Factor the block column. Pivoting may still swap rows of the block with later ones,
        // so what lies right of it waits until the order is settled.
        for p in start..end {
            let best = (p..n).max_by(|&a, &b| m.get(a, p).abs().total_cmp(&m.get(b, p).abs())).unwrap_or(p);
            if best != p {
                for j in 0..w {
                    m.a.swap(p * w + j, best * w + j);
                }
                for j in 0..k {
                    rhs.a.swap(p * k + j, best * k + j);
                }
            }
            let pivot = m.get(p, p);
            if !(pivot.abs() > 1e-14) {
                return false;
            }
            let inv = 1.0 / pivot;
            let (head, tail) = m.a.split_at_mut((p + 1) * w);
            let row = &head[p * w..];
            for r in tail.chunks_exact_mut(w) {
                let f = r[p] * inv;
                r[p] = f;
                axpy(&mut r[p + 1..end], -f, &row[p + 1..end]);
            }
            let (head, tail) = rhs.a.split_at_mut((p + 1) * k);
            for (i, r) in tail.chunks_exact_mut(k).enumerate() {
                axpy(r, -m.a[(p + 1 + i) * w + p], &head[p * k..]);
            }
        }
        for p in start..end {
            let (head, tail) = m.a.split_at_mut((p + 1) * w);
            for r in tail.chunks_exact_mut(w).take(end - p - 1) {
                let f = r[p];
                axpy(&mut r[end..], -f, &head[p * w + end..]);
            }
        }
        if end - start == 4 && end < n {
            let (head, tail) = m.a.split_at_mut(end * w);
            let rows: [&[f64]; 4] = std::array::from_fn(|i| &head[(start + i) * w + end..(start + i + 1) * w]);
            for r in tail.chunks_exact_mut(w) {
                let f: [f64; 4] = std::array::from_fn(|i| r[start + i]);
                update4(&mut r[end..], f, rows);
            }
        }
        start = end;
    }
    for p in (0..n).rev() {
        let inv = 1.0 / m.get(p, p);
        let (head, tail) = rhs.a.split_at_mut((p + 1) * k);
        let dst = &mut head[p * k..];
        for (i, r) in tail.chunks_exact(k).enumerate() {
            axpy(dst, -m.a[p * w + p + 1 + i], r);
        }
        dst.iter_mut().for_each(|v| *v *= inv);
    }
    rhs.a.iter().all(|v| v.is_finite())
}

#[inline(always)]
fn update4(dst: &mut [f64], f: [f64; 4], s: [&[f64]; 4]) {
    let n = dst.len();
    let [a, b, c, d] = s.map(|r| &r[..n]);
    for i in 0..n {
        dst[i] -= f[0] * a[i] + f[1] * b[i] + f[2] * c[i] + f[3] * d[i];
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solves_with_pivoting() {
        // Small diagonal forces swaps across block borders.
        let n = 23;
        let mut seed = 7u64;
        let mut next = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 33) as f64 / (1u64 << 31) as f64 - 0.5
        };
        let mut m = Matrix::zeros(n, n);
        m.a.iter_mut().for_each(|v| *v = next());
        (0..n).for_each(|i| *m.at(i, i) *= 1e-3);
        let mut x = Matrix::zeros(n, 3);
        x.a.iter_mut().for_each(|v| *v = next());
        let mut rhs = m.mul(&x);
        assert!(solve(&mut m.clone(), &mut rhs));
        assert!(rhs.a.iter().zip(&x.a).all(|(a, b)| (a - b).abs() < 1e-9));
        let mut flat = Matrix::zeros(3, 3);
        assert!(!solve(&mut flat, &mut Matrix::zeros(3, 1)));
    }
}
