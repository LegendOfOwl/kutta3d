//! Forward-mode derivatives: a value with its partials towards `N` variables. The layer
//! equations are written once as plain formulas and Newton gets the exact Jacobian from them;
//! `Dual<0>` is an ordinary number.

use std::ops::{Add, Div, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug)]
pub struct Dual<const N: usize> {
    pub v: f64,
    pub d: [f64; N],
}

impl<const N: usize> Dual<N> {
    pub fn cst(v: f64) -> Self {
        Dual { v, d: [0.0; N] }
    }

    /// The `i`-th independent variable.
    pub fn var(v: f64, i: usize) -> Self {
        let mut d = [0.0; N];
        d[i] = 1.0;
        Dual { v, d }
    }

    /// Chain rule: a function value and its slope at `self`.
    #[inline]
    fn chain(self, v: f64, slope: f64) -> Self {
        Dual { v, d: self.d.map(|d| d * slope) }
    }

    pub fn ln(self) -> Self {
        self.chain(self.v.ln(), 1.0 / self.v)
    }

    pub fn exp(self) -> Self {
        let e = self.v.exp();
        self.chain(e, e)
    }

    pub fn sqrt(self) -> Self {
        let r = self.v.sqrt();
        self.chain(r, 0.5 / r)
    }

    pub fn tanh(self) -> Self {
        let t = self.v.tanh();
        self.chain(t, 1.0 - t * t)
    }

    pub fn powf(self, p: f64) -> Self {
        let q = self.v.powf(p - 1.0);
        self.chain(q * self.v, p * q)
    }

    pub fn sq(self) -> Self {
        self * self
    }

    pub fn max(self, floor: f64) -> Self {
        if self.v < floor { Self::cst(floor) } else { self }
    }

    pub fn min(self, cap: f64) -> Self {
        if self.v > cap { Self::cst(cap) } else { self }
    }

    pub fn larger(self, o: Self) -> Self {
        if self.v >= o.v { self } else { o }
    }

    pub fn smaller(self, o: Self) -> Self {
        if self.v <= o.v { self } else { o }
    }
}

impl<const N: usize> Add for Dual<N> {
    type Output = Self;
    #[inline]
    fn add(mut self, o: Self) -> Self {
        self.v += o.v;
        for i in 0..N {
            self.d[i] += o.d[i];
        }
        self
    }
}

impl<const N: usize> Sub for Dual<N> {
    type Output = Self;
    #[inline]
    fn sub(mut self, o: Self) -> Self {
        self.v -= o.v;
        for i in 0..N {
            self.d[i] -= o.d[i];
        }
        self
    }
}

impl<const N: usize> Mul for Dual<N> {
    type Output = Self;
    #[inline]
    fn mul(mut self, o: Self) -> Self {
        for i in 0..N {
            self.d[i] = self.d[i] * o.v + self.v * o.d[i];
        }
        self.v *= o.v;
        self
    }
}

impl<const N: usize> Div for Dual<N> {
    type Output = Self;
    #[inline]
    fn div(mut self, o: Self) -> Self {
        let r = 1.0 / o.v;
        self.v *= r;
        for i in 0..N {
            self.d[i] = (self.d[i] - self.v * o.d[i]) * r;
        }
        self
    }
}

impl<const N: usize> Neg for Dual<N> {
    type Output = Self;
    fn neg(self) -> Self {
        self * -1.0
    }
}

impl<const N: usize> Add<f64> for Dual<N> {
    type Output = Self;
    #[inline]
    fn add(mut self, o: f64) -> Self {
        self.v += o;
        self
    }
}

impl<const N: usize> Sub<f64> for Dual<N> {
    type Output = Self;
    #[inline]
    fn sub(mut self, o: f64) -> Self {
        self.v -= o;
        self
    }
}

impl<const N: usize> Mul<f64> for Dual<N> {
    type Output = Self;
    #[inline]
    fn mul(self, o: f64) -> Self {
        self.chain(self.v * o, o)
    }
}

impl<const N: usize> Div<f64> for Dual<N> {
    type Output = Self;
    #[inline]
    fn div(self, o: f64) -> Self {
        self * (1.0 / o)
    }
}

/// `a / x`.
pub fn over<const N: usize>(a: f64, x: Dual<N>) -> Dual<N> {
    let v = a / x.v;
    x.chain(v, -v / x.v)
}
