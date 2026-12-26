//! Vortex lattice: vortex rings on the chord surfaces, the last row open into trailing
//! lines (Katz & Plotkin ch. 12). Camber and control deflection only turn the normals.
//! Lift and moments from Kutta-Joukowski on every bound segment, induced drag from the
//! Trefftz plane, profile drag strip by strip from the section data.

use super::linalg::*;
use super::{Airplane, Flight, Kind, Sections, Station, Surface, at_cl};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Options {
    /// Panels along the chord.
    pub chordwise: usize,
    /// Strips per semi-span of the largest surface; others get proportionally fewer.
    pub spanwise: usize,
    /// Trailing lines follow the free stream. Off: they stay along x, and one factorised
    /// matrix then serves every angle.
    pub wake_follows_flow: bool,
    /// Solve one half when everything is symmetric.
    pub use_symmetry: bool,
}

impl Default for Options {
    fn default() -> Self {
        Options { chordwise: 8, spanwise: 24, wake_follows_flow: true, use_symmetry: true }
    }
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct Coefficients {
    pub cl: f64,
    /// Induced, far field.
    pub cdi: f64,
    /// Profile, from the sections.
    pub cdv: f64,
    /// The part of `cdv` that is form drag, pressure on the sections; the rest is friction.
    pub cdp: f64,
    /// Of the bodies beside the wings.
    #[serde(default)]
    pub cdb: f64,
    /// All of it.
    pub cd: f64,
    /// Toward starboard.
    pub cy: f64,
    /// Roll, starboard wing down positive (body axes).
    pub croll: f64,
    /// Pitch, nose up positive.
    pub cm: f64,
    /// Yaw, nose to starboard positive.
    pub cn: f64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Strip {
    pub surface: usize,
    /// Port copy of a symmetric surface.
    pub port: bool,
    /// Quarter-chord point of the strip.
    pub at: [f64; 3],
    /// Unit direction in which `cl` pushes: up on a wing, inward on a starboard winglet.
    pub normal: [f64; 3],
    /// Distance from the root along the surface.
    pub s: f64,
    pub width: f64,
    pub chord: f64,
    pub eta: f64,
    pub cl: f64,
    pub cd: f64,
    /// Induced angle from the far field, degrees, positive for downwash.
    pub alpha_i: f64,
    pub re: f64,
    pub xtr: [f64; 2],
    /// The strip asks for more than the sections are known to carry.
    pub beyond_clmax: bool,
    /// Bending moment here from the loads further out, tips bending up positive, N m.
    pub bending: f64,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct Panel {
    pub surface: usize,
    /// Leading port, leading starboard, trailing starboard, trailing port.
    pub corners: [[f64; 3]; 4],
    /// Pressure jump over dynamic pressure, positive along the panel normal.
    pub dcp: f64,
    pub circulation: f64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct VlmResult {
    pub flight: Flight,
    pub coef: Coefficients,
    /// Total force including the drag of sections and bodies, N, geometry axes.
    pub force: [f64; 3],
    /// Vector moment r x F about the reference point, geometry axes.
    pub moment: [f64; 3],
    pub strips: Vec<Strip>,
    pub panels: Vec<Panel>,
    /// Trailing lines: start on the trailing edge and unit direction.
    pub wake: Vec<[[f64; 3]; 2]>,
    /// At the root of the first main surface, N m.
    pub root_bending: f64,
}

/// One chordwise column of panels.
struct Col {
    surface: usize,
    port: bool,
    /// Edge stations (port side a, starboard side b) and the one at the control points.
    a: Station,
    b: Station,
    mid: Station,
    /// Position of the control points between a and b.
    frac: f64,
    s: f64,
    /// Semi-span fraction of the control points, for the controls.
    sf: f64,
    /// The same at the edges a and b.
    edge: [f64; 2],
}

fn chord_vec(st: &Station, n: V3) -> V3 {
    let (s, c) = st.twist_deg.to_radians().sin_cos();
    mul(sub([c, 0.0, 0.0], mul(n, s)), st.chord)
}

fn mirror(p: V3) -> V3 { [p[0], p[1], -p[2]] }

fn mirror_station(s: &Station) -> Station {
    Station { le: mirror(s.le), ..s.clone() }
}

fn between(a: &Station, b: &Station, t: f64) -> Station {
    let l = |x: f64, y: f64| x + (y - x) * t;
    let camber = if a.camber.is_empty() && b.camber.is_empty() {
        Vec::new()
    } else {
        let xs = if a.camber.len() >= b.camber.len() { &a.camber } else { &b.camber };
        xs.iter().map(|p| [p[0], l(a.slope(p[0]), b.slope(p[0]))]).collect()
    };
    Station {
        le: lerp(a.le, b.le, t),
        chord: l(a.chord, b.chord),
        twist_deg: l(a.twist_deg, b.twist_deg),
        eta: l(a.eta, b.eta),
        camber,
        alpha0: l(a.alpha0, b.alpha0),
        kink: false,
        thickness: l(a.thickness, b.thickness),
    }
}

/// Arc length of the stations in the y-z plane.
fn arc(s: &Surface) -> Vec<f64> {
    let mut out = vec![0.0];
    for w in s.stations.windows(2) {
        let d = sub(w[1].le, w[0].le);
        out.push(out.last().unwrap() + d[1].hypot(d[2]));
    }
    out
}

/// Columns of the starboard half, root to tip. Spacing is sinusoidal, fine at the tip, and
/// the control points sit at the middle of the angle, not of the width: with that the far
/// field drag of an elliptic wing comes out right even on coarse lattices (Lan 1974).
fn columns(surface: &Surface, index: usize, n: usize) -> Result<Vec<Col>, String> {
    let len = arc(surface);
    let total = *len.last().unwrap();
    if !(total > 1e-9) {
        return Err(format!("surface '{}' has no span", surface.name));
    }
    let to_u = |sf: f64| sf.clamp(0.0, 1.0).asin() * 2.0 / PI;
    let mut breaks: Vec<f64> = len.iter().map(|&s| s / total).collect();
    breaks.extend(surface.control.iter().flat_map(|c| [c.s0, c.s1]).filter(|x| (0.0..=1.0).contains(x)));
    breaks.sort_by(f64::total_cmp);
    breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    let station_at = |sf: f64| {
        let s = sf * total;
        let i = len.partition_point(|&x| x < s).clamp(1, len.len() - 1);
        let d = len[i] - len[i - 1];
        let t = if d > 0.0 { ((s - len[i - 1]) / d).clamp(0.0, 1.0) } else { 0.0 };
        between(&surface.stations[i - 1], &surface.stations[i], t)
    };
    // Many short intervals (a finely described planform) must not force many strips.
    let mut kept = vec![breaks[0]];
    let corner = |sf: f64| {
        surface.control.iter().any(|c| (c.s0 - sf).abs() < 1e-6 || (c.s1 - sf).abs() < 1e-6)
            || (1..len.len() - 1).any(|i| {
                if (len[i] / total - sf).abs() > 1e-6 {
                    return false;
                }
                if surface.stations[i].kink {
                    return true;
                }
                let dir = |a: usize, b: usize| unit(sub(surface.stations[b].le, surface.stations[a].le));
                dot(dir(i - 1, i), dir(i, i + 1)) < 0.985
            })
    };
    for &b in &breaks[1..breaks.len() - 1] {
        if corner(b) || (to_u(b) - to_u(*kept.last().unwrap()) >= 0.9 / n as f64 && 1.0 - to_u(b) >= 0.9 / n as f64) {
            kept.push(b);
        }
    }
    kept.push(*breaks.last().unwrap());
    let mut cols = Vec::new();
    for w in kept.windows(2) {
        let (u0, u1) = (to_u(w[0]), to_u(w[1]));
        let k = (((u1 - u0) * n as f64).round() as usize).max(1);
        for j in 0..k {
            let u = |t: f64| (u0 + (u1 - u0) * t / k as f64) * PI / 2.0;
            let sa = u(j as f64).sin();
            let sb = u(j as f64 + 1.0).sin();
            let sm = u(j as f64 + 0.5).sin();
            if (sb - sa) * total < 1e-9 {
                continue;
            }
            let mid = station_at(sm);
            if !(mid.chord > 1e-9) {
                return Err(format!("surface '{}' has a part without chord", surface.name));
            }
            cols.push(Col {
                surface: index,
                port: false,
                a: station_at(sa),
                b: station_at(sb),
                mid,
                frac: (sm - sa) / (sb - sa),
                s: sm * total,
                sf: sm,
                edge: [sa, sb],
            });
        }
    }
    Ok(cols)
}

pub(crate) struct Ring {
    /// Front edge and rear edge (the trailing edge for the last row), sides a and b.
    fa: V3,
    fb: V3,
    ra: V3,
    rb: V3,
    last: bool,
    core: f64,
}

/// Velocity of a unit vortex segment; `core` removes the singularity.
fn seg(p: V3, a: V3, b: V3, core: f64) -> V3 {
    let (r1, r2) = (sub(p, a), sub(p, b));
    let c = cross(r1, r2);
    let r0 = sub(b, a);
    let (l1, l2) = (norm(r1), norm(r2));
    let den = dot(c, c) + core * core * dot(r0, r0);
    if l1 < 1e-10 || l2 < 1e-10 || den < 1e-20 {
        return [0.0; 3];
    }
    mul(c, (dot(r0, r1) / l1 - dot(r0, r2) / l2) / (4.0 * PI * den))
}

/// The same for a line from `a` to infinity along the unit vector `t`.
fn ray(p: V3, a: V3, t: V3, core: f64) -> V3 {
    let r = sub(p, a);
    let c = cross(t, r);
    let l = norm(r);
    let den = dot(c, c) + core * core;
    if l < 1e-10 || den < 1e-20 {
        return [0.0; 3];
    }
    mul(c, (1.0 + dot(t, r) / l) / (4.0 * PI * den))
}

impl Ring {
    fn velocity(&self, p: V3, wake: V3, core: f64) -> V3 {
        let mut v = add(seg(p, self.fb, self.fa, core), seg(p, self.fa, self.ra, core));
        v = add(v, seg(p, self.rb, self.fb, core));
        if self.last {
            add(v, sub(ray(p, self.ra, wake, core), ray(p, self.rb, wake, core)))
        } else {
            add(v, seg(p, self.ra, self.rb, core))
        }
    }
}

/// Mirror in the ground plane: n.x = d.
#[derive(Clone, Copy)]
struct Ground {
    n: V3,
    d: f64,
}

impl Ground {
    fn point(&self, p: V3) -> V3 { sub(p, mul(self.n, 2.0 * (dot(p, self.n) - self.d))) }
    fn vector(&self, v: V3) -> V3 { sub(v, mul(self.n, 2.0 * dot(v, self.n))) }
}

/// Geometry of the lattice, independent of the flight condition.
pub struct Lattice<'a> {
    plane: &'a Airplane,
    options: Options,
    cols: Vec<Col>,
    nc: usize,
    /// ring index = column * nc + row
    rings: Vec<Ring>,
    cp: Vec<V3>,
    normal: Vec<V3>,
    panels: Vec<Panel>,
    area: Vec<f64>,
    /// Starboard partner of every column, when the whole airplane is mirror symmetric.
    half: Option<Vec<(usize, Option<usize>)>>,
}

impl<'a> Lattice<'a> {
    pub fn new(plane: &'a Airplane, options: &Options) -> Result<Self, String> {
        plane.check()?;
        let nc = options.chordwise.clamp(1, 40);
        let ns = options.spanwise.clamp(2, 200);
        let longest = plane.surfaces.iter().map(|s| *arc(s).last().unwrap()).fold(0.0, f64::max);
        let mut cols = Vec::new();
        // (starboard column, port column)
        let mut pairs = Vec::new();
        let mut symmetric = true;
        for (i, s) in plane.surfaces.iter().enumerate() {
            let n = ((ns as f64 * (arc(s).last().unwrap() / longest).sqrt()).round() as usize).max(4);
            let right = columns(s, i, n)?;
            if s.symmetric {
                let first = cols.len();
                for c in right.iter().rev() {
                    cols.push(Col {
                        surface: i,
                        port: true,
                        a: mirror_station(&c.b),
                        b: mirror_station(&c.a),
                        mid: mirror_station(&c.mid),
                        frac: 1.0 - c.frac,
                        s: c.s,
                        sf: c.sf,
                        edge: [c.edge[1], c.edge[0]],
                    });
                }
                let k = right.len();
                pairs.extend((0..k).map(|j| (first + k + j, Some(first + k - 1 - j))));
                cols.extend(right);
                symmetric &= s.control.iter().all(|c| !c.anti || c.deflection == 0.0);
            } else {
                // A surface in the plane of symmetry carries nothing in symmetric flight.
                let idle = s.stations.iter().all(|t| {
                    t.le[2].abs() < 1e-9 && t.twist_deg == 0.0 && t.alpha0 == 0.0 && t.camber.iter().all(|p| p[1] == 0.0)
                }) && s.control.iter().all(|c| c.deflection == 0.0);
                symmetric &= idle;
                cols.extend(right);
            }
        }
        let half = (symmetric && options.use_symmetry && !pairs.is_empty())
            .then(|| pairs.into_iter().collect::<Vec<_>>());
        if cols.len() * nc > 6000 {
            return Err("lattice too large".into());
        }

        let mut lat = Lattice {
            plane, options: *options, cols: Vec::new(), nc,
            rings: Vec::new(), cp: Vec::new(), normal: Vec::new(), panels: Vec::new(), area: Vec::new(), half,
        };
        // Across the span line of each column, up for a wing running to starboard.
        let across: Vec<V3> = cols
            .iter()
            .map(|c| {
                let span = sub(c.b.le, c.a.le);
                unit(cross(unit([0.0, span[1], span[2]]), [1.0, 0.0, 0.0]))
            })
            .collect();
        // Neighbours turn their shared edge by the mean of the two. Each on its own, twist
        // at a bend (winglet, dihedral at the root) would tear the surface open there and
        // leave two nearly coincident vortex lines that do not cancel.
        let shared = |i: usize, j: usize| {
            cols[i].surface == cols[j].surface && norm(sub(cols[i].b.le, cols[j].a.le)) < 1e-9
        };
        let count = cols.len();
        for (k, c) in cols.iter().enumerate() {
            let left = if k > 0 && shared(k - 1, k) { unit(add(across[k - 1], across[k])) } else { across[k] };
            let right = if k + 1 < count && shared(k, k + 1) { unit(add(across[k], across[k + 1])) } else { across[k] };
            lat.build_column(c, left, right);
        }
        lat.cols = cols;
        Ok(lat)
    }

    fn build_column(&mut self, c: &Col, na: V3, nb: V3) {
        let surface = &self.plane.surfaces[c.surface];
        let span = sub(c.b.le, c.a.le);
        let (ca, cb) = (chord_vec(&c.a, na), chord_vec(&c.b, nb));
        let cm = lerp(ca, cb, c.frac);
        let on = |le: V3, chord: V3, x: f64| add(le, mul(chord, x));
        let nc = self.nc as f64;
        let width = norm([0.0, span[1], span[2]]);
        for i in 0..self.nc {
            let (x0, x1) = (i as f64 / nc, (i + 1) as f64 / nc);
            let (q, r, p) = ((i as f64 + 0.25) / nc, (i as f64 + 1.25) / nc, (i as f64 + 0.75) / nc);
            let last = i + 1 == self.nc;
            let r = if last { 1.0 } else { r };
            self.rings.push(Ring {
                fa: on(c.a.le, ca, q),
                fb: on(c.b.le, cb, q),
                ra: on(c.a.le, ca, r),
                rb: on(c.b.le, cb, r),
                last,
                core: 0.15 * width,
            });
            let le = lerp(c.a.le, c.b.le, c.frac);
            let xc = unit(cm);
            let along = sub(on(c.b.le, cb, p), on(c.a.le, ca, p));
            let across = unit(cross(along, xc));
            let mut nn = unit(sub(across, mul(xc, c.mid.slope(p))));
            for ctl in &surface.control {
                if c.sf < ctl.s0 || c.sf > ctl.s1 || ctl.deflection == 0.0 {
                    continue;
                }
                // Partly covered panels turn by their share, so the hinge moves smoothly.
                let share = ((x1 - ctl.hinge) / (x1 - x0)).clamp(0.0, 1.0);
                let sign = if ctl.anti && c.port { -1.0 } else { 1.0 };
                let ang = -sign * ctl.deflection.to_radians() * share;
                let k = unit(sub(on(c.b.le, cb, ctl.hinge), on(c.a.le, ca, ctl.hinge)));
                let (s, co) = ang.sin_cos();
                nn = add(add(mul(nn, co), mul(cross(k, nn), s)), mul(k, dot(k, nn) * (1.0 - co)));
            }
            self.cp.push(on(le, cm, p));
            self.normal.push(nn);
            let corners = [on(c.a.le, ca, x0), on(c.b.le, cb, x0), on(c.b.le, cb, x1), on(c.a.le, ca, x1)];
            let area = 0.5 * norm(cross(sub(corners[2], corners[0]), sub(corners[1], corners[3])));
            self.area.push(area);
            self.panels.push(Panel { surface: c.surface, corners, dcp: 0.0, circulation: 0.0 });
        }
    }

    /// Panels along the chord. Panel `k * rows() + i` is the i-th from the nose of strip k.
    pub fn rows(&self) -> usize {
        self.nc
    }

    /// Where every strip begins and ends (toward starboard), as shares of the distance from
    /// the root to the end of its surface.
    pub fn strip_edges(&self) -> Vec<[f64; 2]> {
        self.cols.iter().map(|c| c.edge).collect()
    }

    pub fn panel_count(&self) -> usize {
        self.rings.len()
    }

    /// Induced velocity at `p` of all rings with circulations `g`; `own` is the surface of
    /// `p`, whose rings get no core.
    fn induced(&self, p: V3, own: usize, g: &[f64], wake: V3, ground: Option<Ground>) -> V3 {
        let mut v = [0.0; 3];
        let image = ground.map(|gr| (gr, gr.point(p)));
        for (j, ring) in self.rings.iter().enumerate() {
            if g[j] == 0.0 {
                continue;
            }
            let core = if self.cols[j / self.nc].surface == own { 0.0 } else { ring.core };
            let mut u = ring.velocity(p, wake, core);
            if let Some((gr, q)) = image {
                u = add(u, gr.vector(ring.velocity(q, wake, core)));
            }
            v = add(v, mul(u, g[j]));
        }
        v
    }

    /// Whether a wing passes through a body here, or lies on it: there the flow follows the wing.
    fn leads(&self, p: V3, radius: f64) -> bool {
        self.cols.iter().any(|c| {
            let (a, b) = (c.a.le, c.b.le);
            let across = [0.0, b[1] - a[1], b[2] - a[2]];
            let t = (dot(sub(p, a), across) / dot(across, across).max(1e-18)).clamp(0.0, 1.0);
            let front = lerp(a, b, t);
            let chord = c.a.chord + t * (c.b.chord - c.a.chord);
            (p[1] - front[1]).hypot(p[2] - front[2]) < 1.2 * radius && (front[0]..front[0] + chord).contains(&p[0])
        })
    }

    fn basis(&self, f: &Flight) -> (V3, V3, V3) {
        let (sa, ca) = f.alpha.to_radians().sin_cos();
        let (sb, cb) = f.beta.to_radians().sin_cos();
        let stream = [ca * cb, sa * cb, -sb];
        let lift = [-sa, ca, 0.0];
        let wake = if self.options.wake_follows_flow { stream } else { [1.0, 0.0, 0.0] };
        (stream, lift, wake)
    }

    fn ground(&self, f: &Flight) -> Option<Ground> {
        f.ground.map(|h| {
            let (_, n, _) = self.basis(f);
            Ground { n, d: dot(self.plane.reference.point, n) - h }
        })
    }

    fn symmetric_flight(&self, f: &Flight) -> bool {
        f.beta == 0.0 && f.rates[0] == 0.0 && f.rates[2] == 0.0 && self.plane.cg()[2] == 0.0
    }

    /// Factorise the influence matrix for the wake and ground of `f`.
    pub fn factorize(&self, f: &Flight) -> Result<Factor, String> {
        f.check()?;
        let (_, _, wake) = self.basis(f);
        let ground = self.ground(f);
        let half = self.half.as_ref().filter(|_| self.symmetric_flight(f));
        let nc = self.nc;
        let unknowns: Vec<(usize, Option<usize>)> = match half {
            Some(pairs) => pairs
                .iter()
                .flat_map(|&(s, p)| (0..nc).map(move |i| (s * nc + i, p.map(|p| p * nc + i))))
                .collect(),
            None => (0..self.rings.len()).map(|j| (j, None)).collect(),
        };
        let n = unknowns.len();
        let mut a = vec![0.0; n * n];
        a.par_chunks_mut(n).enumerate().for_each(|(r, row)| {
            let i = unknowns[r].0;
            let p = self.cp[i];
            let own = self.cols[i / nc].surface;
            let image = ground.map(|gr| (gr, gr.point(p)));
            let infl = |j: usize| {
                let ring = &self.rings[j];
                let core = if self.cols[j / nc].surface == own { 0.0 } else { ring.core };
                let mut u = ring.velocity(p, wake, core);
                if let Some((gr, q)) = image {
                    u = add(u, gr.vector(ring.velocity(q, wake, core)));
                }
                dot(u, self.normal[i])
            };
            for (c, &(j, k)) in unknowns.iter().enumerate() {
                row[c] = infl(j) + k.map_or(0.0, infl);
            }
        });
        Ok(Factor { lu: Lu::new(n, a)?, unknowns, wake, ground: f.ground, alpha: f.alpha })
    }

    /// Solve one flight condition with a factorisation made for the same wake and ground.
    pub fn solve_with(&self, fac: &Factor, f: &Flight, sections: &[&dyn Sections]) -> Result<VlmResult, String> {
        f.check()?;
        let (stream, lift_dir, wake) = self.basis(f);
        if norm(sub(wake, fac.wake)) > 1e-12
            || f.ground != fac.ground
            || (f.ground.is_some() && f.alpha != fac.alpha)
            || (fac.unknowns.len() < self.rings.len() && !self.symmetric_flight(f))
        {
            return Err("factorisation does not fit this flight condition".into());
        }
        let ground = self.ground(f);
        let cg = self.plane.cg();
        let reference = self.plane.reference;
        let vinf = mul(stream, f.speed);
        // Body rates as a rotation vector in geometry axes.
        let omega = [f.rates[0], f.rates[2], -f.rates[1]];
        let local = |p: V3| sub(vinf, cross(omega, sub(p, cg)));

        let rhs: Vec<f64> = fac.unknowns.iter().map(|&(i, _)| -dot(local(self.cp[i]), self.normal[i])).collect();
        let sol = fac.lu.solve(&rhs);
        let mut g = vec![0.0; self.rings.len()];
        for (&(j, k), &x) in fac.unknowns.iter().zip(&sol) {
            g[j] = x;
            if let Some(k) = k {
                g[k] = x;
            }
        }

        // Bound segments with their net circulation: (column, row, a, b, gamma).
        let nc = self.nc;
        let ncols = self.cols.len();
        let joined = |k: usize| {
            k + 1 < ncols && self.cols[k].surface == self.cols[k + 1].surface
                && norm(sub(self.rings[k * nc].fb, self.rings[(k + 1) * nc].fa)) < 1e-9
        };
        let mut segs: Vec<(usize, usize, V3, V3, f64)> = Vec::new();
        for k in 0..ncols {
            for i in 0..nc {
                let j = k * nc + i;
                let r = &self.rings[j];
                let prev = if i > 0 { g[j - 1] } else { 0.0 };
                segs.push((k, i, r.fb, r.fa, g[j] - prev));
                if k == 0 || !joined(k - 1) {
                    segs.push((k, i, r.fa, r.ra, g[j]));
                }
                let next = if joined(k) { g[j + nc] } else { 0.0 };
                segs.push((k, i, r.rb, r.fb, g[j] - next));
            }
        }
        let forces: Vec<(V3, V3)> = segs
            .par_iter()
            .map(|&(k, _, a, b, gamma)| {
                if gamma == 0.0 {
                    return ([0.0; 3], a);
                }
                let m = lerp(a, b, 0.5);
                let v = add(local(m), self.induced(m, self.cols[k].surface, &g, wake, ground));
                (mul(cross(v, sub(b, a)), f.rho * gamma), m)
            })
            .collect();

        let mut col_force = vec![[0.0; 3]; ncols];
        // Moment of each column about its own quarter chord.
        let mut col_moment = vec![[0.0; 3]; ncols];
        let mut panel_force = vec![[0.0; 3]; self.rings.len()];
        let quarter: Vec<V3> = self
            .cols
            .iter()
            .map(|c| add(c.mid.le, [0.25 * c.mid.chord, 0.0, 0.0]))
            .collect();
        for (&(k, i, ..), &(force, at)) in segs.iter().zip(&forces) {
            col_force[k] = add(col_force[k], force);
            col_moment[k] = add(col_moment[k], cross(sub(at, quarter[k]), force));
            panel_force[k * nc + i] = add(panel_force[k * nc + i], force);
        }

        // Trefftz plane: each column leaves a pair of point vortices.
        let ends: Vec<(V3, V3, f64)> = (0..ncols)
            .map(|k| {
                let r = &self.rings[k * nc + nc - 1];
                (r.ra, r.rb, g[k * nc + nc - 1])
            })
            .collect();
        let vortex2d = |p: V3, at: V3| {
            let mut r = sub(p, at);
            r = sub(r, mul(wake, dot(r, wake)));
            let d = dot(r, r);
            if d < 1e-18 { [0.0; 3] } else { mul(cross(wake, r), 1.0 / (2.0 * PI * d)) }
        };
        let downwash: Vec<(f64, f64)> = (0..ncols)
            .into_par_iter()
            .map(|k| {
                let c = &self.cols[k];
                let (a, b, _) = ends[k];
                let p = lerp(a, b, c.frac);
                let mut t = sub(b, a);
                t = sub(t, mul(wake, dot(t, wake)));
                let width = norm(t);
                let n = unit(cross(t, wake));
                let at = |q: V3| {
                    let mut v = [0.0; 3];
                    for &(ea, eb, gm) in &ends {
                        v = add(v, mul(sub(vortex2d(q, ea), vortex2d(q, eb)), gm));
                    }
                    v
                };
                let mut v = at(p);
                if let Some(gr) = ground {
                    v = add(v, gr.vector(at(gr.point(p))));
                }
                (dot(v, n), width)
            })
            .collect();

        let q = 0.5 * f.rho * f.speed * f.speed;
        let induced_drag: f64 = (0..ncols).map(|k| -0.5 * f.rho * ends[k].2 * downwash[k].0 * downwash[k].1).sum();

        let mut strips = Vec::with_capacity(ncols);
        let mut force = [0.0; 3];
        let mut moment = [0.0; 3];
        let (mut viscous_drag, mut form_drag) = (0.0, 0.0);
        for k in 0..ncols {
            let c = &self.cols[k];
            let area: f64 = self.area[k * nc..(k + 1) * nc].iter().sum();
            let at = quarter[k];
            let v = local(at);
            let speed = norm(v);
            let dir = unit(v);
            let span = unit(sub(self.rings[k * nc].fb, self.rings[k * nc].fa));
            let up = unit(cross(span, dir));
            let cl = dot(col_force[k], up) / (0.5 * f.rho * speed * speed * area);
            let re = speed * c.mid.chord / f.nu;
            let mut strip = Strip {
                surface: c.surface,
                port: c.port,
                at,
                normal: up,
                s: c.s,
                width: downwash[k].1,
                chord: c.mid.chord,
                eta: c.mid.eta,
                cl,
                cd: 0.0,
                alpha_i: (-0.5 * downwash[k].0 / f.speed).atan().to_degrees(),
                re,
                xtr: [1.0; 2],
                beyond_clmax: false,
                bending: 0.0,
            };
            let mut pressure = 0.0;
            let surface = &self.plane.surfaces[c.surface];
            let provider = sections.get(surface.section).or(sections.last());
            if let Some(s) = provider
                && let Some((p, beyond)) = at_cl(*s, c.mid.eta, re, cl)
            {
                strip.cd = p.cd;
                pressure = p.cdp;
                strip.xtr = p.xtr;
                strip.beyond_clmax = beyond;
            }
            let drag = mul(dir, 0.5 * f.rho * speed * speed * area * strip.cd);
            viscous_drag += dot(drag, stream);
            form_drag += 0.5 * f.rho * speed * speed * area * pressure * dot(dir, stream);
            let total = add(col_force[k], drag);
            force = add(force, total);
            moment = add(moment, add(col_moment[k], cross(sub(at, reference.point), total)));
            strips.push(strip);
        }
        // Without section data the answer is that of a flow without friction.
        let counted = if sections.is_empty() { &[][..] } else { &self.plane.bodies[..] };
        let bodies = counted.iter().fold(0.0, |sum, b| sum + b.drag_area(stream, f.speed, f.nu));
        force = add(force, mul(stream, q * bodies));
        for b in &self.plane.bodies {
            let wind: Vec<Option<V3>> = b
                .slices
                .par_iter()
                .map(|s| {
                    let radius = (s.area / PI).sqrt();
                    if self.leads(s.at, radius) {
                        return None;
                    }
                    // Beside the axis, on which the inner ends of both halves of a wing lie.
                    let aside = unit(cross(b.axis, [0.0, 0.0, 1.0]));
                    let other = cross(b.axis, aside);
                    let at = |d: V3, by: f64| add(s.at, mul(d, by * 0.7 * radius.max(1e-6)));
                    let points = [at(other, 1.0), at(other, -1.0)];
                    let sum = points.iter().fold([0.0; 3], |sum, p| add(sum, add(local(*p), self.induced(*p, usize::MAX, &g, wake, ground))));
                    Some(mul(sum, 0.5))
                })
                .collect();
            let [f1, m1] = b.push(f.speed, |i| wind[i]).map(|v| mul(v, f.rho));
            // What it takes from the wind along the stream is part of the drag above.
            let f1 = sub(f1, mul(stream, dot(f1, stream)));
            force = add(force, f1);
            moment = add(moment, sub(m1, cross(reference.point, f1)));
        }

        // Bending moment from the strips further out on the same half.
        for k in 0..ncols {
            let (surf, port, s, at) = (strips[k].surface, strips[k].port, strips[k].s, strips[k].at);
            let mut m = 0.0;
            for j in 0..ncols {
                if strips[j].surface == surf && strips[j].port == port && strips[j].s > s {
                    m += cross(sub(strips[j].at, at), col_force[j])[0];
                }
            }
            strips[k].bending = if port { m } else { -m };
        }
        let root_bending = self
            .plane
            .surfaces
            .iter()
            .position(|s| s.kind == Kind::Main)
            .map_or(0.0, |i| {
                let root = self.plane.surfaces[i].stations[0].le;
                (0..ncols)
                    .filter(|&k| self.cols[k].surface == i && !self.cols[k].port)
                    .map(|k| {
                        let at = [quarter[k][0], root[1], root[2]];
                        -cross(sub(quarter[k], at), col_force[k])[0]
                    })
                    .sum()
            });

        let mut panels = self.panels.clone();
        for (j, p) in panels.iter_mut().enumerate() {
            p.dcp = dot(panel_force[j], self.normal[j]) / (q * self.area[j].max(1e-12));
            p.circulation = g[j];
        }

        let qs = q * reference.area;
        let side = cross(stream, lift_dir);
        let coef = Coefficients {
            cl: dot(force, lift_dir) / qs,
            cdi: induced_drag / qs,
            cdv: viscous_drag / qs,
            cdp: form_drag / qs,
            cdb: bodies / reference.area,
            cd: (induced_drag + viscous_drag) / qs + bodies / reference.area,
            cy: dot(force, side) / qs,
            croll: moment[0] / (qs * reference.span),
            cm: -moment[2] / (qs * reference.chord),
            cn: moment[1] / (qs * reference.span),
        };
        if !(coef.cl.is_finite() && coef.cd.is_finite() && coef.cm.is_finite()) {
            return Err("solution is not finite".into());
        }
        let wake_lines = (0..ncols)
            .flat_map(|k| {
                let r = &self.rings[k * nc + nc - 1];
                let first = (k == 0 || !joined(k - 1)).then_some([r.ra, wake]);
                first.into_iter().chain([[r.rb, wake]])
            })
            .collect();
        Ok(VlmResult { flight: *f, coef, force, moment, strips, panels, wake: wake_lines, root_bending })
    }
}

/// A factorised influence matrix.
pub struct Factor {
    lu: Lu,
    unknowns: Vec<(usize, Option<usize>)>,
    wake: V3,
    ground: Option<f64>,
    alpha: f64,
}

/// One flight condition. `sections[surface.section]` gives the profile drag; with an empty
/// slice the result is inviscid.
pub fn vortex_lattice(
    plane: &Airplane,
    sections: &[&dyn Sections],
    flight: &Flight,
    options: &Options,
) -> Result<VlmResult, String> {
    let lat = Lattice::new(plane, options)?;
    let fac = lat.factorize(flight)?;
    lat.solve_with(&fac, flight, sections)
}
