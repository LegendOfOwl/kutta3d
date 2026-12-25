//! Surfaces of a STEP file: a point for every pair of parameters, and the pair for a point.

use super::{
    curve::{ARC, Curve, Frame, basis, good_knots, implied_knots, kind_of_knots, knots, point},
    part21::{File, Value},
};
use glam::{DVec2, DVec3, dvec2};
use std::{
    f64::consts::{FRAC_PI_2, TAU},
    sync::OnceLock,
};

pub enum Surface {
    Plane(Frame),
    Cylinder(Frame, f64),
    /// Radius at the origin and its growth along the axis.
    Cone(Frame, f64, f64),
    Sphere(Frame, f64),
    Torus(Frame, f64, f64),
    Extrusion(Curve, DVec3),
    /// The axis is z of the frame.
    Revolution(Curve, Frame),
    Spline(Net),
    Offset(Box<Surface>, f64),
}

pub struct Net {
    degree: [usize; 2],
    knots: [Vec<f64>; 2],
    count: [usize; 2],
    /// Weighted points and weights, v fastest.
    points: Vec<(DVec3, f64)>,
    closed: [bool; 2],
    /// Points at even steps, from which a search begins.
    seeds: OnceLock<Vec<(DVec2, DVec3)>>,
}

impl Surface {
    /// `angle` is the unit of angles in this file.
    pub fn read(f: &File, v: &Value, angle: f64, depth: usize) -> Option<Surface> {
        let e = f.at(v)?;
        if depth > 8 {
            return None;
        }
        if let Some(b) = e.part("B_SPLINE_SURFACE") {
            let weights = e.part("RATIONAL_B_SPLINE_SURFACE").map(|r| r.arg(0).list().iter().map(Value::numbers).collect());
            let k = e.part("B_SPLINE_SURFACE_WITH_KNOTS").map(|k| [knots(k.arg(0), k.arg(2)), knots(k.arg(1), k.arg(3))]);
            return Net::new(f, [b.arg(0), b.arg(1)], b.arg(2), k, weights, kind_of_knots(&e)).map(Surface::Spline);
        }
        let frame = || Frame::read(f, e.arg(1));
        let positive = |i: usize| e.arg(i).number().filter(|r| *r > 0.0);
        Some(match e.name() {
            "PLANE" => Surface::Plane(frame()?),
            "CYLINDRICAL_SURFACE" => Surface::Cylinder(frame()?, positive(2)?),
            "CONICAL_SURFACE" => Surface::Cone(frame()?, e.arg(2).number()?, (e.arg(3).number()? * angle).tan()),
            "SPHERICAL_SURFACE" => Surface::Sphere(frame()?, positive(2)?),
            "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" => Surface::Torus(frame()?, positive(2)?, positive(3)?),
            "SURFACE_OF_LINEAR_EXTRUSION" => {
                let way = f.at(e.arg(2))?;
                Surface::Extrusion(Curve::read(f, e.arg(1), 0)?, super::curve::direction(f, way.arg(1))? * way.arg(2).number()?)
            }
            "SURFACE_OF_REVOLUTION" => Surface::Revolution(Curve::read(f, e.arg(1), 0)?, Frame::read(f, e.arg(2))?),
            "B_SPLINE_SURFACE_WITH_KNOTS" => {
                let k = [knots(e.arg(8), e.arg(10)), knots(e.arg(9), e.arg(11))];
                Surface::Spline(Net::new(f, [e.arg(1), e.arg(2)], e.arg(3), Some(k), None, "")?)
            }
            "QUASI_UNIFORM_SURFACE" | "UNIFORM_SURFACE" | "BEZIER_SURFACE" => {
                Surface::Spline(Net::new(f, [e.arg(1), e.arg(2)], e.arg(3), None, None, kind_of_knots(&e))?)
            }
            "RECTANGULAR_TRIMMED_SURFACE" | "CURVE_BOUNDED_SURFACE" => Self::read(f, e.arg(1), angle, depth + 1)?,
            "OFFSET_SURFACE" => Surface::Offset(Box::new(Self::read(f, e.arg(1), angle, depth + 1)?), e.arg(2).number()?),
            _ => return None,
        })
    }

    pub fn period(&self) -> [Option<f64>; 2] {
        match self {
            Surface::Plane(_) => [None; 2],
            Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) => [Some(TAU), None],
            Surface::Torus(..) => [Some(TAU); 2],
            Surface::Extrusion(c, _) => [c.period(), None],
            Surface::Revolution(c, _) => [Some(TAU), c.period()],
            Surface::Spline(n) => [0, 1].map(|k| n.closed[k].then(|| n.domain(k).1 - n.domain(k).0)),
            Surface::Offset(s, _) => s.period(),
        }
    }

    /// Where a parameter begins and ends. The one along a cylinder has no ends.
    pub fn domain(&self) -> [Option<(f64, f64)>; 2] {
        match self {
            Surface::Plane(_) => [None; 2],
            Surface::Cylinder(..) => [Some((0.0, TAU)), None],
            // To the tip.
            Surface::Cone(_, r, k) if k.abs() < 1e-9 || !r.is_finite() => [Some((0.0, TAU)), None],
            Surface::Cone(_, r, k) if *k > 0.0 => [Some((0.0, TAU)), Some((-r / k, f64::INFINITY))],
            Surface::Cone(_, r, k) => [Some((0.0, TAU)), Some((f64::NEG_INFINITY, -r / k))],
            Surface::Sphere(..) => [Some((0.0, TAU)), Some((-FRAC_PI_2, FRAC_PI_2))],
            Surface::Torus(..) => [Some((0.0, TAU)); 2],
            Surface::Extrusion(c, _) => [c.domain(), None],
            Surface::Revolution(c, _) => [Some((0.0, TAU)), c.domain()],
            Surface::Spline(n) => [Some(n.domain(0)), Some(n.domain(1))],
            Surface::Offset(s, _) => s.domain(),
        }
    }

    pub fn at(&self, p: DVec2) -> DVec3 {
        let (u, v) = (p.x, p.y);
        match self {
            Surface::Plane(f) => f.at(u, v, 0.0),
            Surface::Cylinder(f, r) => f.at(r * u.cos(), r * u.sin(), v),
            Surface::Cone(f, r, k) => f.at((r + k * v) * u.cos(), (r + k * v) * u.sin(), v),
            Surface::Sphere(f, r) => f.at(r * v.cos() * u.cos(), r * v.cos() * u.sin(), r * v.sin()),
            Surface::Torus(f, big, r) => f.at((big + r * v.cos()) * u.cos(), (big + r * v.cos()) * u.sin(), r * v.sin()),
            Surface::Extrusion(c, d) => c.at(u) + *d * v,
            Surface::Revolution(c, f) => {
                let l = f.local(c.at(v));
                let (s, k) = u.sin_cos();
                f.at(l.x * k - l.y * s, l.x * s + l.y * k, l.z)
            }
            Surface::Spline(n) => n.at(p),
            Surface::Offset(s, d) => s.at(p) + s.normal(p) * *d,
        }
    }

    /// Steps small enough for a difference and large enough for its digits.
    fn step(&self, k: usize) -> f64 {
        match self.domain()[k] {
            Some((a, b)) if (b - a).is_finite() => 1e-5 * (b - a),
            _ => 1e-4,
        }
    }

    /// Derivatives along u and v, inward at an edge.
    pub fn slopes(&self, p: DVec2) -> [DVec3; 2] {
        [0, 1].map(|k| {
            let h = self.step(k);
            let mut ends = [p[k] - h, p[k] + h];
            if self.period()[k].is_none()
                && let Some((a, b)) = self.domain()[k]
            {
                ends = ends.map(|e| e.clamp(a, b));
            }
            let at = |t: f64| self.at(if k == 0 { dvec2(t, p.y) } else { dvec2(p.x, t) });
            if ends[1] > ends[0] { (at(ends[1]) - at(ends[0])) / (ends[1] - ends[0]) } else { DVec3::ZERO }
        })
    }

    pub fn normal(&self, p: DVec2) -> DVec3 {
        let n = |p| {
            let [u, v] = self.slopes(p);
            u.cross(v).try_normalize()
        };
        // At a pole the normal is that beside it.
        let beside = || {
            let (a, b) = self.domain()[1]?;
            let middle = 0.5 * (a + b);
            middle.is_finite().then(|| dvec2(p.x, p.y + 1e-3 * (middle - p.y)))
        };
        n(p).or_else(|| n(beside()?)).unwrap_or_default()
    }

    /// The parameters of a point on the surface. `hint` is that of a point near by.
    pub fn parameters(&self, p: DVec3, hint: Option<DVec2>) -> DVec2 {
        let round = |f: &Frame| {
            let l = f.local(p);
            (l, l.y.atan2(l.x).rem_euclid(TAU))
        };
        match self {
            Surface::Plane(f) => f.local(p).truncate(),
            Surface::Cylinder(f, _) | Surface::Cone(f, ..) => {
                let (l, mut u) = round(f);
                // Behind the tip the radius is negative.
                if let Surface::Cone(_, r, k) = self
                    && r + k * l.z < 0.0
                {
                    u = (u + 0.5 * TAU).rem_euclid(TAU);
                }
                dvec2(u, l.z)
            }
            Surface::Sphere(f, _) => {
                let (l, u) = round(f);
                dvec2(u, l.z.atan2(l.x.hypot(l.y)))
            }
            Surface::Torus(f, big, _) => {
                let (l, u) = round(f);
                dvec2(u, l.z.atan2(l.x.hypot(l.y) - big).rem_euclid(TAU))
            }
            Surface::Extrusion(c, d) => {
                let flat = |q: DVec3| {
                    let e = q - p;
                    (e - *d * (e.dot(*d) / d.length_squared())).length_squared()
                };
                let u = c.nearest_by(&flat, None);
                dvec2(u, (p - c.at(u)).dot(*d) / d.length_squared())
            }
            Surface::Revolution(c, f) => {
                let l = f.local(p);
                let (r, z) = (l.x.hypot(l.y), l.z);
                let v = c.nearest_by(
                    &|q| {
                        let q = f.local(q);
                        (q.x.hypot(q.y) - r).powi(2) + (q.z - z).powi(2)
                    },
                    None,
                );
                let q = f.local(c.at(v));
                dvec2((l.y.atan2(l.x) - q.y.atan2(q.x)).rem_euclid(TAU), v)
            }
            Surface::Spline(n) => {
                let near = hint.map(|h| self.approach(p, h));
                let good = |q: &DVec2| self.at(*q).distance(p);
                let size = n.seeds().iter().map(|s| s.1.distance(n.seeds()[0].1)).fold(0.0, f64::max);
                if let Some(q) = near
                    && good(&q) < 1e-5 * size
                {
                    return q;
                }
                let mut starts: Vec<&(DVec2, DVec3)> = n.seeds().iter().collect();
                let few = starts.len().min(4);
                starts.select_nth_unstable_by(few - 1, |a, b| a.1.distance_squared(p).total_cmp(&b.1.distance_squared(p)));
                let found = starts[..few].iter().map(|s| self.approach(p, s.0)).chain(near);
                found.min_by(|a, b| good(a).total_cmp(&good(b))).unwrap_or_default()
            }
            Surface::Offset(s, d) => {
                let first = s.parameters(p, hint);
                let foot = s.parameters(p - s.normal(first) * *d, Some(first));
                self.approach(p, foot)
            }
        }
    }

    /// Gauss-Newton towards the nearest point.
    fn approach(&self, p: DVec3, mut q: DVec2) -> DVec2 {
        let mut far = self.at(q).distance_squared(p);
        for _ in 0..25 {
            let e = p - self.at(q);
            let [u, v] = self.slopes(q);
            let (a, b, c) = (u.length_squared(), u.dot(v), v.length_squared());
            let (x, y) = (e.dot(u), e.dot(v));
            let det = a * c - b * b;
            let full = if det > 1e-12 * a * c { dvec2(c * x - b * y, a * y - b * x) / det } else { dvec2(if a > 0.0 { x / a } else { 0.0 }, if c > 0.0 { y / c } else { 0.0 }) };
            let mut share = 1.0;
            let next = loop {
                let t = self.keep(q + full * share);
                let d = self.at(t).distance_squared(p);
                if d < far {
                    break Some((t, d));
                }
                share *= 0.25;
                if share < 1e-3 {
                    break None;
                }
            };
            let Some((t, d)) = next else { break };
            let done = far - d < 1e-16 * (far + 1e-30) || t.distance(q) < 1e-14;
            (q, far) = (t, d);
            if done {
                break;
            }
        }
        q
    }

    /// Within the ends, or round once more where the surface is closed.
    fn keep(&self, mut q: DVec2) -> DVec2 {
        for k in 0..2 {
            if let (None, Some((a, b))) = (self.period()[k], self.domain()[k]) {
                q[k] = q[k].clamp(a, b);
            }
        }
        q
    }

    /// Whether a parameter means nothing at this place, as the longitude at a pole.
    pub fn collapsed(&self, p: DVec2, size: f64) -> [bool; 2] {
        [0, 1].map(|k| {
            let Some((a, b)) = self.domain()[k].filter(|(a, b)| (b - a).is_finite()) else { return false };
            let at = |s: f64| {
                let t = a + (b - a) * s;
                self.at(if k == 0 { dvec2(t, p.y) } else { dvec2(p.x, t) })
            };
            let o = at(0.0);
            [0.31, 0.5, 0.77].iter().all(|s| at(*s).distance(o) < 1e-6 * size)
        })
    }

    /// Even pieces into which a range of one parameter has to be cut, so that straight lines stay within `tolerance`.
    pub fn pieces(&self, k: usize, lo: DVec2, hi: DVec2, tolerance: f64) -> usize {
        let straight = match self {
            Surface::Plane(_) => true,
            Surface::Cylinder(..) | Surface::Cone(..) => k == 1,
            Surface::Extrusion(c, _) => k == 1 || matches!(c, Curve::Line(..)),
            Surface::Revolution(c, _) => k == 1 && matches!(c, Curve::Line(..)),
            _ => false,
        };
        if straight || !(hi[k] > lo[k]) {
            return 1;
        }
        let round = match self {
            Surface::Cylinder(..) | Surface::Cone(..) | Surface::Sphere(..) | Surface::Torus(..) => true,
            Surface::Revolution(..) => k == 0,
            _ => false,
        };
        let least = if round { ((hi[k] - lo[k]) / ARC).ceil() as usize } else { 1 };
        let o = 1 - k;
        let at = |s: f64, across: f64| {
            let mut q = DVec2::ZERO;
            q[k] = lo[k] + (hi[k] - lo[k]) * s;
            q[o] = lo[o] + (hi[o] - lo[o]) * across;
            self.at(q)
        };
        let mut n = least.max(1);
        while n < 128 {
            let flat = [0.1, 0.5, 0.9].iter().all(|w| {
                (0..n).all(|i| {
                    let (a, b) = (at(i as f64 / n as f64, *w), at((i + 1) as f64 / n as f64, *w));
                    [0.25, 0.5].iter().all(|s| at((i as f64 + s) / n as f64, *w).distance(a.lerp(b, *s)) <= tolerance)
                })
            });
            if flat {
                break;
            }
            n *= 2;
        }
        n
    }
}

impl Net {
    fn new(f: &File, degree: [&Value; 2], points: &Value, k: Option<[Vec<f64>; 2]>, w: Option<Vec<Vec<f64>>>, form: &str) -> Option<Net> {
        let degree = [degree[0].number()? as usize, degree[1].number()? as usize];
        let rows: Vec<Vec<DVec3>> = points.list().iter().map(|r| r.list().iter().map(|p| point(f, p)).collect::<Option<_>>()).collect::<Option<_>>()?;
        let count = [rows.len(), rows.first()?.len()];
        let knots = k.unwrap_or_else(|| [0, 1].map(|i| implied_knots(form, degree[i], count[i])));
        if rows.iter().any(|r| r.len() != count[1]) || (0..2).any(|i| !good_knots(&knots[i], degree[i], count[i])) {
            return None;
        }
        let weights: Vec<f64> = w.map_or_else(|| vec![1.0; count[0] * count[1]], |w| w.into_iter().flatten().collect());
        if weights.len() != count[0] * count[1] || weights.iter().any(|w| !(*w > 0.0)) {
            return None;
        }
        let points: Vec<(DVec3, f64)> = rows.into_iter().flatten().zip(weights).map(|(p, w)| (p * w, w)).collect();
        let mut n = Net { degree, knots, count, points, closed: [false; 2], seeds: OnceLock::new() };
        let (u, v) = (n.domain(0), n.domain(1));
        let place = |a: f64, b: f64| dvec2(u.0 + (u.1 - u.0) * a, v.0 + (v.1 - v.0) * b);
        let across = [0.0, 0.23, 0.5, 0.71, 1.0];
        let middle = n.at(place(0.5, 0.5));
        let size = across.iter().flat_map(|a| across.map(|b| n.at(place(*a, b)).distance(middle))).fold(0.0, f64::max);
        let joined = |a: DVec2, b: DVec2| n.at(a).distance(n.at(b)) < 1e-6 * size;
        n.closed = [across.iter().all(|s| joined(place(0.0, *s), place(1.0, *s))), across.iter().all(|s| joined(place(*s, 0.0), place(*s, 1.0)))];
        Some(n)
    }

    fn domain(&self, k: usize) -> (f64, f64) {
        (self.knots[k][self.degree[k]], self.knots[k][self.count[k]])
    }

    fn at(&self, p: DVec2) -> DVec3 {
        let [(iu, nu), (iv, nv)] = [0, 1].map(|k| {
            let (a, b) = self.domain(k);
            let t = if self.closed[k] && !(a..=b).contains(&p[k]) { a + (p[k] - a).rem_euclid(b - a) } else { p[k].clamp(a, b) };
            basis(&self.knots[k], self.degree[k], self.count[k], t)
        });
        let (mut s, mut w) = (DVec3::ZERO, 0.0);
        for (i, a) in nu.iter().enumerate() {
            let row = (iu - self.degree[0] + i) * self.count[1] + iv - self.degree[1];
            for (b, (q, v)) in nv.iter().zip(&self.points[row..]) {
                s += *q * (a * b);
                w += v * a * b;
            }
        }
        s / w
    }

    fn seeds(&self) -> &[(DVec2, DVec3)] {
        self.seeds.get_or_init(|| {
            let n = [0, 1].map(|k| (3 * self.count[k]).clamp(8, 60));
            let place = |k: usize, i: usize| self.domain(k).0 + (self.domain(k).1 - self.domain(k).0) * i as f64 / n[k] as f64;
            (0..=n[0]).flat_map(|i| (0..=n[1]).map(move |j| dvec2(place(0, i), place(1, j)))).map(|p| (p, self.at(p))).collect()
        })
    }
}
