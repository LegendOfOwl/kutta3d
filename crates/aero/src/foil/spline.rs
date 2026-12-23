//! Parametric cubic splines through outline points, broken at corners.

/// One coordinate over the shared parameter. Second derivatives have one entry per point and
/// side, because a corner has two of them.
#[derive(Clone, Debug)]
pub struct Curve {
    pub s: Vec<f64>,
    x: [Vec<f64>; 2],
    /// Second derivatives at the left and right end of each span.
    m: [Vec<[f64; 2]>; 2],
}

impl Curve {
    /// Splines `p` over its chord length. `corners` are indices where the slope may jump.
    pub fn new(p: &[[f64; 2]], corners: &[usize]) -> Curve {
        let n = p.len();
        let mut s = vec![0.0; n];
        for i in 1..n {
            s[i] = s[i - 1] + (p[i][0] - p[i - 1][0]).hypot(p[i][1] - p[i - 1][1]);
        }
        let x = [0, 1].map(|k| p.iter().map(|q| q[k]).collect::<Vec<_>>());
        let mut m = [vec![[0.0; 2]; n - 1], vec![[0.0; 2]; n - 1]];
        let mut cuts = vec![0];
        cuts.extend(corners.iter().copied().filter(|&c| c > 0 && c + 1 < n));
        cuts.push(n - 1);
        for w in cuts.windows(2) {
            let (a, b) = (w[0], w[1]);
            for k in 0..2 {
                let second = second_derivatives(&s[a..=b], &x[k][a..=b]);
                for i in a..b {
                    m[k][i] = [second[i - a], second[i - a + 1]];
                }
            }
        }
        Curve { s, x, m }
    }

    pub fn length(&self) -> f64 {
        self.s[self.s.len() - 1]
    }

    fn span(&self, s: f64) -> usize {
        self.s.partition_point(|&v| v <= s).clamp(1, self.s.len() - 1) - 1
    }

    /// Position, first and second derivative.
    pub fn eval(&self, s: f64) -> [[f64; 2]; 3] {
        let i = self.span(s);
        let h = self.s[i + 1] - self.s[i];
        let (b, a) = ((s - self.s[i]) / h, (self.s[i + 1] - s) / h);
        let mut out = [[0.0; 2]; 3];
        for k in 0..2 {
            let ([m0, m1], x) = (self.m[k][i], &self.x[k]);
            out[0][k] = a * x[i] + b * x[i + 1] + ((a * a * a - a) * m0 + (b * b * b - b) * m1) * h * h / 6.0;
            out[1][k] = (x[i + 1] - x[i]) / h + ((1.0 - 3.0 * a * a) * m0 + (3.0 * b * b - 1.0) * m1) * h / 6.0;
            out[2][k] = a * m0 + b * m1;
        }
        out
    }

    pub fn at(&self, s: f64) -> [f64; 2] {
        self.eval(s)[0]
    }

    pub fn curvature(&self, s: f64) -> f64 {
        let [_, d, e] = self.eval(s);
        let q = d[0].hypot(d[1]).max(1e-9);
        (d[0] * e[1] - d[1] * e[0]) / (q * q * q)
    }

    /// Parameter in `[lo, hi]` at which `f(position, derivative)` changes sign.
    pub fn root(&self, mut lo: f64, mut hi: f64, f: impl Fn([f64; 2], [f64; 2]) -> f64) -> f64 {
        let e = self.eval(lo);
        let sign = f(e[0], e[1]).signum();
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            let e = self.eval(mid);
            if f(e[0], e[1]) * sign > 0.0 { lo = mid } else { hi = mid }
        }
        0.5 * (lo + hi)
    }
}

/// C2 cubic with constant second derivative over the end spans.
fn second_derivatives(s: &[f64], x: &[f64]) -> Vec<f64> {
    let n = s.len();
    let mut m = vec![0.0; n];
    if n < 3 {
        return m;
    }
    // Thomas algorithm for the inner points; the end conditions fold into the diagonal.
    let mut up = vec![0.0; n];
    for i in 1..n - 1 {
        let (h0, h1) = (s[i] - s[i - 1], s[i + 1] - s[i]);
        let mut diag = 2.0 * (h0 + h1);
        let rhs = 6.0 * ((x[i + 1] - x[i]) / h1 - (x[i] - x[i - 1]) / h0);
        let mut low = h0;
        let mut high = h1;
        if i == 1 {
            diag += h0;
            low = 0.0;
        }
        if i == n - 2 {
            diag += h1;
            high = 0.0;
        }
        let d = diag - low * up[i - 1];
        up[i] = high / d;
        m[i] = (rhs - low * m[i - 1]) / d;
    }
    for i in (1..n - 1).rev() {
        m[i] -= up[i] * m[i + 1];
    }
    m[0] = m[1];
    m[n - 1] = m[n - 2];
    m
}
