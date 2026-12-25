//! Curves of a STEP file and the points along an edge.

use super::part21::{Entity, File, Value};
use glam::DVec3;
use std::f64::consts::{PI, TAU};

/// The longest arc between two points, whatever the tolerance says: twelve to a turn. The picture smooths edges flatter
/// than 40 degrees, so even the smallest hole looks round.
pub const ARC: f64 = PI / 6.0;

#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub o: DVec3,
    pub x: DVec3,
    pub y: DVec3,
    pub z: DVec3,
}

impl Frame {
    /// AXIS2_PLACEMENT_3D, or AXIS1_PLACEMENT, where x is any direction.
    pub fn read(f: &File, v: &Value) -> Option<Frame> {
        let e = f.at(v)?;
        let o = point(f, e.arg(1))?;
        let z = direction(f, e.arg(2)).unwrap_or(DVec3::Z);
        let wish = direction(f, e.arg(3)).unwrap_or(DVec3::X);
        Some(Self::new(o, z, wish))
    }

    pub fn new(o: DVec3, z: DVec3, wish: DVec3) -> Frame {
        let flat = wish - z * wish.dot(z);
        let x = if flat.length() > 1e-9 { flat.normalize() } else { z.any_orthonormal_vector() };
        Frame { o, x, y: z.cross(x), z }
    }

    pub fn at(&self, x: f64, y: f64, z: f64) -> DVec3 {
        self.o + self.x * x + self.y * y + self.z * z
    }

    pub fn local(&self, p: DVec3) -> DVec3 {
        let d = p - self.o;
        DVec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }
}

pub fn point(f: &File, v: &Value) -> Option<DVec3> {
    let e = f.at(v)?;
    if e.name() != "CARTESIAN_POINT" {
        return None;
    }
    let c = e.arg(1).numbers();
    let p = DVec3::new(*c.first()?, c.get(1).copied().unwrap_or(0.0), c.get(2).copied().unwrap_or(0.0));
    p.is_finite().then_some(p)
}

pub fn direction(f: &File, v: &Value) -> Option<DVec3> {
    let c = f.at(v)?.arg(1).numbers();
    DVec3::new(*c.first()?, *c.get(1)?, c.get(2).copied().unwrap_or(0.0)).try_normalize()
}

/// Knots written out as often as they count.
pub fn knots(counts: &Value, values: &Value) -> Vec<f64> {
    let (n, k) = (counts.numbers(), values.numbers());
    n.iter().zip(k).flat_map(|(n, k)| std::iter::repeat_n(k, n.clamp(0.0, 64.0) as usize)).collect()
}

/// Knots of the forms that do not write them.
pub fn implied_knots(name: &str, degree: usize, points: usize) -> Vec<f64> {
    let n = points + degree + 1;
    match name {
        "UNIFORM" => (0..n).map(|i| i as f64 - degree as f64).collect(),
        "BEZIER" => (0..n).map(|i| (i.max(1) - 1).min(points.max(1) - 1) / degree.max(1)).map(|v| v as f64).collect(),
        // Quasi uniform: the ends count degree + 1 times.
        _ => (0..n).map(|i| i.clamp(degree, points) as f64 - degree as f64).collect(),
    }
}

/// The knot span of `t` and the values of the basis functions there.
pub fn basis(k: &[f64], degree: usize, points: usize, t: f64) -> (usize, Vec<f64>) {
    let span = k[degree + 1..points].partition_point(|v| *v <= t) + degree;
    let mut n = vec![1.0; degree + 1];
    for d in 1..=degree {
        let mut carry = 0.0;
        for r in 0..d {
            let (lo, hi) = (k[span + 1 + r - d], k[span + 1 + r]);
            let part = if hi > lo { n[r] / (hi - lo) } else { 0.0 };
            n[r] = carry + (hi - t) * part;
            carry = (t - lo) * part;
        }
        n[d] = carry;
    }
    (span, n)
}

pub fn good_knots(k: &[f64], degree: usize, points: usize) -> bool {
    (1..=25).contains(&degree) && points > degree && k.len() == points + degree + 1 && k.windows(2).all(|w| w[0] <= w[1]) && k[points] > k[degree]
}

#[derive(Clone, Debug)]
pub struct Spline {
    degree: usize,
    knots: Vec<f64>,
    /// Weighted points and their weights.
    points: Vec<(DVec3, f64)>,
    closed: bool,
}

#[derive(Clone, Debug)]
pub enum Curve {
    Line(DVec3, DVec3),
    Ellipse(Frame, f64, f64),
    Hyperbola(Frame, f64, f64),
    Parabola(Frame, f64),
    Spline(Spline),
    Chain(Vec<DVec3>),
}

impl Curve {
    pub fn read(f: &File, v: &Value, depth: usize) -> Option<Curve> {
        let e = f.at(v)?;
        if depth > 8 {
            return None;
        }
        if let Some(b) = e.part("B_SPLINE_CURVE") {
            let (points, degree) = (b.arg(1), b.arg(0));
            let weights = e.part("RATIONAL_B_SPLINE_CURVE").map(|r| r.arg(0).numbers());
            let k = e.part("B_SPLINE_CURVE_WITH_KNOTS").map(|k| knots(k.arg(0), k.arg(1)));
            return Self::spline(f, degree, points, k, weights, kind_of_knots(&e));
        }
        match e.name() {
            "LINE" => {
                let way = f.at(e.arg(2))?;
                Some(Curve::Line(point(f, e.arg(1))?, direction(f, way.arg(1))? * way.arg(2).number()?))
            }
            "CIRCLE" => Some(Curve::Ellipse(Frame::read(f, e.arg(1))?, e.arg(2).number()?, e.arg(2).number()?)),
            "ELLIPSE" => Some(Curve::Ellipse(Frame::read(f, e.arg(1))?, e.arg(2).number()?, e.arg(3).number()?)),
            "HYPERBOLA" => Some(Curve::Hyperbola(Frame::read(f, e.arg(1))?, e.arg(2).number()?, e.arg(3).number()?)),
            "PARABOLA" => Some(Curve::Parabola(Frame::read(f, e.arg(1))?, e.arg(2).number()?)),
            "B_SPLINE_CURVE_WITH_KNOTS" => Self::spline(f, e.arg(1), e.arg(2), Some(knots(e.arg(6), e.arg(7))), None, ""),
            "QUASI_UNIFORM_CURVE" | "UNIFORM_CURVE" | "BEZIER_CURVE" => Self::spline(f, e.arg(1), e.arg(2), None, None, kind_of_knots(&e)),
            "POLYLINE" => Self::chain(e.arg(1).list().iter().filter_map(|p| point(f, p)).collect()),
            "SURFACE_CURVE" | "SEAM_CURVE" | "INTERSECTION_CURVE" | "TRIMMED_CURVE" => Self::read(f, e.arg(1), depth + 1),
            "COMPOSITE_CURVE" => {
                let mut all: Vec<DVec3> = vec![];
                for s in e.arg(1).list() {
                    let s = f.at(s)?;
                    let mut piece = Self::piece(f, s.arg(2), depth + 1)?;
                    if !s.arg(1).is_true() {
                        piece.reverse();
                    }
                    all.extend(piece);
                }
                Self::chain(all)
            }
            _ => None,
        }
    }

    fn chain(mut p: Vec<DVec3>) -> Option<Curve> {
        p.dedup();
        (p.len() > 1).then_some(Curve::Chain(p))
    }

    fn spline(f: &File, degree: &Value, points: &Value, k: Option<Vec<f64>>, w: Option<Vec<f64>>, form: &str) -> Option<Curve> {
        let degree = degree.number()? as usize;
        let points: Vec<DVec3> = points.list().iter().map(|p| point(f, p)).collect::<Option<_>>()?;
        let knots = k.unwrap_or_else(|| implied_knots(form, degree, points.len()));
        let weights = w.unwrap_or_else(|| vec![1.0; points.len()]);
        if !good_knots(&knots, degree, points.len()) || weights.len() != points.len() || weights.iter().any(|w| !(*w > 0.0)) {
            return None;
        }
        let mut s = Spline { degree, knots, points: points.iter().zip(weights).map(|(p, w)| (*p * w, w)).collect(), closed: false };
        let (a, b) = s.domain();
        let size = points.iter().map(|p| p.distance(points[0])).fold(0.0, f64::max);
        s.closed = s.at(a).distance(s.at(b)) < 1e-6 * size;
        Some(Curve::Spline(s))
    }

    /// A curve that carries its own ends, as points along it.
    fn piece(f: &File, v: &Value, depth: usize) -> Option<Vec<DVec3>> {
        let e = f.at(v)?;
        let curve = Self::read(f, v, depth)?;
        let (a, b) = if e.name() == "TRIMMED_CURVE" {
            let end = |l: &Value| {
                let by_value = l.list().iter().find(|v| matches!(v, Value::Typed(_))).and_then(Value::number);
                by_value.or_else(|| l.list().iter().find_map(|v| point(f, v)).map(|p| curve.nearest(p)))
            };
            let (a, b) = (end(e.arg(2))?, end(e.arg(3))?);
            Some(match (curve.period(), e.arg(4).is_true()) {
                (Some(p), true) if b <= a => (a, b + p),
                (Some(p), false) if b >= a => (a, b - p),
                _ => (a, b),
            })
        } else {
            curve.domain()
        }?;
        let n = 64;
        Some((0..=n).map(|i| curve.at(a + (b - a) * i as f64 / n as f64)).collect())
    }

    /// Where the curve begins and ends, if it does.
    pub fn domain(&self) -> Option<(f64, f64)> {
        match self {
            Curve::Line(..) | Curve::Hyperbola(..) | Curve::Parabola(..) => None,
            Curve::Ellipse(..) => Some((0.0, TAU)),
            Curve::Spline(s) => Some(s.domain()),
            Curve::Chain(p) => Some((0.0, (p.len() - 1) as f64)),
        }
    }

    pub fn period(&self) -> Option<f64> {
        match self {
            Curve::Ellipse(..) => Some(TAU),
            Curve::Spline(s) if s.closed => Some(s.domain().1 - s.domain().0),
            Curve::Chain(p) if p[0].distance(p[p.len() - 1]) < 1e-6 * p.iter().map(|q| q.distance(p[0])).fold(0.0, f64::max) => Some((p.len() - 1) as f64),
            _ => None,
        }
    }

    /// Closed curves go on round and round.
    pub fn at(&self, t: f64) -> DVec3 {
        let wrapped = || match (self.period(), self.domain()) {
            (Some(p), Some((a, b))) if t < a || t > b => a + (t - a).rem_euclid(p),
            _ => t,
        };
        match self {
            Curve::Line(p, d) => *p + *d * t,
            Curve::Ellipse(f, a, b) => f.at(a * t.cos(), b * t.sin(), 0.0),
            Curve::Hyperbola(f, a, b) => f.at(a * t.cosh(), b * t.sinh(), 0.0),
            Curve::Parabola(f, c) => f.at(c * t * t, 2.0 * c * t, 0.0),
            Curve::Spline(s) => s.at(wrapped()),
            Curve::Chain(p) => {
                let t = wrapped().clamp(0.0, (p.len() - 1) as f64);
                let i = (t as usize).min(p.len() - 2);
                p[i].lerp(p[i + 1], t - i as f64)
            }
        }
    }

    pub fn nearest(&self, p: DVec3) -> f64 {
        self.nearest_by(&|q| q.distance_squared(p), Some(p))
    }

    /// Where `far` is least; `p` is the point it belongs to, if it is the plain distance.
    pub fn nearest_by(&self, far: &dyn Fn(DVec3) -> f64, p: Option<DVec3>) -> f64 {
        match (self, p) {
            (Curve::Line(o, d), Some(p)) => return (p - *o).dot(*d) / d.length_squared(),
            (Curve::Ellipse(f, a, b), Some(p)) => {
                let l = f.local(p);
                return (l.y / b).atan2(l.x / a).rem_euclid(TAU);
            }
            (Curve::Hyperbola(f, _, b), Some(p)) => return (f.local(p).y / b).asinh(),
            (Curve::Parabola(f, c), Some(p)) => return f.local(p).y / (2.0 * c),
            _ => {}
        }
        let (a, b) = self.domain().unwrap_or((-1.0, 1.0));
        let n = match self {
            Curve::Spline(s) => 4 * s.points.len().max(8),
            Curve::Chain(p) => p.len() - 1,
            _ => 64,
        };
        let step = (b - a) / n as f64;
        let d = |t: f64| far(self.at(t));
        let best = (0..=n).map(|i| a + step * i as f64).min_by(|s, t| d(*s).total_cmp(&d(*t))).unwrap_or(a);
        // Golden section between the neighbours.
        let unbounded = self.domain().is_none();
        let (mut lo, mut hi) = if unbounded || self.period().is_some() { (best - step, best + step) } else { ((best - step).max(a), (best + step).min(b)) };
        for _ in 0..60 {
            let (s, t) = (hi - 0.618_034 * (hi - lo), lo + 0.618_034 * (hi - lo));
            if d(s) < d(t) { hi = t } else { lo = s }
        }
        let t = 0.5 * (lo + hi);
        // The ends exactly, where they are as good.
        if unbounded {
            return t;
        }
        let t = if self.period().is_some() && !(a..=b).contains(&t) { a + (t - a).rem_euclid(b - a) } else { t };
        [a, b].into_iter().find(|e| (t - e).abs() < 1e-6 * (b - a) && d(*e) <= d(t) + 1e-30).unwrap_or(t)
    }

    /// Points from `p` to `q` in the direction of the curve, or against it. Both ends are kept as they are.
    pub fn between(&self, p: DVec3, q: DVec3, forward: bool, tolerance: f64) -> Vec<DVec3> {
        let (a, mut b) = (self.nearest(p), self.nearest(q));
        let same = p.distance(q) <= 1e-9 * (1.0 + p.length());
        let (mut a, turn) = (a, self.period());
        if let Some(turn) = turn {
            let tiny = 1e-7 * turn;
            if forward && b <= a + tiny {
                b += turn;
            } else if !forward && b >= a - tiny {
                b -= turn;
            }
        } else if same {
            let Some((lo, hi)) = self.domain().filter(|_| !matches!(self, Curve::Line(..))) else { return vec![p, q] };
            (a, b) = if forward { (lo, hi) } else { (hi, lo) };
        }
        let pieces = match self {
            Curve::Line(..) => return vec![p, q],
            // At least two: a face may have nothing but two arcs around it.
            Curve::Ellipse(..) => ((b - a).abs() / ARC).ceil().max(2.0) as usize,
            Curve::Spline(s) => s.spans(a.min(b), a.max(b)),
            Curve::Chain(_) => ((b - a).abs().ceil() as usize).max(1),
            _ => 4,
        };
        let mut out = vec![p];
        let at = |i: usize| a + (b - a) * i as f64 / pieces as f64;
        for i in 0..pieces.min(4096) {
            self.refine(at(i), at(i + 1), tolerance, 0, &mut out);
        }
        out.pop();
        out.push(q);
        out
    }

    /// Everything after `a`, up to and with `b`.
    fn refine(&self, a: f64, b: f64, tolerance: f64, depth: usize, out: &mut Vec<DVec3>) {
        let (p, q) = (self.at(a), self.at(b));
        let off = |s: f64| self.at(a + (b - a) * s).distance(p.lerp(q, s));
        // At the quarter as well: an S has nothing in its middle.
        if depth < 7 && off(0.5).max(off(0.25)) > tolerance {
            let m = 0.5 * (a + b);
            self.refine(a, m, tolerance, depth + 1, out);
            self.refine(m, b, tolerance, depth + 1, out);
        } else {
            out.push(q);
        }
    }
}

pub fn kind_of_knots(e: &Entity) -> &'static str {
    let has = |n: &str| e.part(n).is_some();
    if has("UNIFORM_CURVE") || has("UNIFORM_SURFACE") {
        "UNIFORM"
    } else if has("BEZIER_CURVE") || has("BEZIER_SURFACE") {
        "BEZIER"
    } else {
        ""
    }
}

impl Spline {
    fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.points.len()])
    }

    fn at(&self, t: f64) -> DVec3 {
        let (a, b) = self.domain();
        let (span, n) = basis(&self.knots, self.degree, self.points.len(), t.clamp(a, b));
        let (p, w) = n.iter().zip(&self.points[span - self.degree..]).fold((DVec3::ZERO, 0.0), |(s, v), (n, (p, w))| (s + *p * *n, v + n * w));
        p / w
    }

    /// Pieces between the knots in a range, each of which is smooth.
    fn spans(&self, a: f64, b: f64) -> usize {
        let mut k: Vec<f64> = self.knots.iter().copied().filter(|k| *k > a && *k < b).collect();
        k.dedup();
        (k.len() + 1).max(2)
    }
}
