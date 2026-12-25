use k3d_aero::foil::Point;
use k3d_aero::wing::*;
use std::f64::consts::PI;

/// Thin airfoil with a soft stall.
struct Thin {
    a0: f64,
}

impl Sections for Thin {
    fn at(&self, _eta: f64, _re: f64, alpha: f64) -> Option<Point> {
        let linear = 2.0 * PI * (alpha - self.a0).to_radians();
        let max = 1.4;
        // Linear up to 80 % of the maximum, then a parabola over the top.
        let x = linear.abs() / max;
        let cl = if x < 0.8 {
            linear
        } else {
            let y = if x < 1.2 { 0.8 + (x - 0.8) - (x - 0.8).powi(2) / 0.8 } else { 1.0 - 0.3 * (x - 1.2) };
            y.max(0.6) * max * linear.signum()
        };
        Some(Point { alpha, cl, cd: 0.008 + 0.01 * cl * cl, xtr: [0.5, 1.0], ..Default::default() })
    }
}

const THIN: Thin = Thin { a0: 0.0 };

fn surface(kind: Kind, stations: Vec<Station>, symmetric: bool) -> Surface {
    Surface { kind, stations, symmetric, name: format!("{kind:?}"), ..Default::default() }
}

fn plane(surfaces: Vec<Surface>, area: f64, chord: f64, span: f64, x: f64) -> Airplane {
    Airplane { surfaces, reference: Reference { area, chord, span, point: [x, 0.0, 0.0] }, mass: None, bodies: vec![] }
}

fn rect(ar: f64) -> Airplane {
    let s = vec![Station::new([0.0; 3], 1.0, 0.0, 0.0), Station::new([0.0, 0.0, ar / 2.0], 1.0, 0.0, 1.0)];
    plane(vec![surface(Kind::Main, s, true)], ar, 1.0, ar, 0.25)
}

/// Straight quarter chord line.
fn elliptic(ar: f64) -> Airplane {
    let b = 10.0;
    let area = b * b / ar;
    let c0 = 4.0 * area / (PI * b);
    let st = (0..=40)
        .map(|i| {
            let e = (i as f64 / 40.0 * PI / 2.0).sin();
            let c = c0 * (1.0 - e * e).max(0.0).sqrt();
            Station::new([-0.25 * c, 0.0, e * b / 2.0], c, 0.0, e)
        })
        .collect();
    plane(vec![surface(Kind::Main, st, true)], area, area / b, b, 0.0)
}

fn inviscid(p: &Airplane, alpha: f64, o: &Options) -> Coefficients {
    vortex_lattice(p, &[], &Flight::at(alpha), o).unwrap().coef
}

fn slope(p: &Airplane) -> f64 {
    (inviscid(p, 1.0, &Options::default()).cl - inviscid(p, -1.0, &Options::default()).cl) / 2f64.to_radians()
}

fn close(a: f64, b: f64, rel: f64, what: &str) {
    println!("{what}: {a:.5} expected {b:.5}");
    assert!((a - b).abs() <= rel * b.abs(), "{what}: {a} vs {b}");
}

#[test]
fn elliptic_wing() {
    let ar = 8.0;
    let p = elliptic(ar);
    let c = inviscid(&p, 4.0, &Options::default());
    close(c.cl * c.cl / (PI * ar * c.cdi), 1.0, 0.02, "VLM elliptic e");
    let l = lifting_line(&p, &THIN, &Flight::at(4.0)).unwrap();
    assert!(l.converged);
    close(l.cl * l.cl / (PI * ar * l.cdi), 1.0, 0.01, "LLT elliptic e");
    close(l.cl / 4f64.to_radians(), 2.0 * PI * ar / (ar + 2.0), 0.015, "LLT elliptic slope");
    // Lifting surface theory lies below the lifting line (Helmbold).
    let helmbold = 2.0 * PI * ar / (2.0 + (ar * ar + 4.0).sqrt());
    close(slope(&p), helmbold, 0.05, "VLM elliptic slope");
}

#[test]
fn rectangular_wing() {
    let p = rect(6.0);
    let l = lifting_line(&p, &THIN, &Flight::at(4.0)).unwrap();
    close(l.cl / 4f64.to_radians(), 4.53, 0.01, "LLT rect AR6 slope");
    // Lifting surface value for the AR 6 flat rectangle.
    close(slope(&p), 4.2, 0.03, "VLM rect AR6 slope");
    let c = inviscid(&p, 4.0, &Options::default());
    let e = c.cl * c.cl / (PI * 6.0 * c.cdi);
    assert!(e > 0.9 && e < 1.0, "e = {e}");
    assert!(l.root_bending > 0.0);
    let r = vortex_lattice(&p, &[&THIN], &Flight::at(4.0), &Options::default()).unwrap();
    assert!(r.coef.cdv > 0.0 && r.root_bending > 0.0);
    assert!(r.strips.iter().all(|s| s.alpha_i > 0.0 && s.bending >= -1e-9 && !s.beyond_clmax));
    close(r.root_bending, l.root_bending * r.coef.cl / l.cl, 0.05, "root bending");
}

/// Straight quarter line of a wing given by (share of the half span, chord), swept from panel to panel.
fn paneled(half: f64, stations: &[(f64, f64)], sweep: &[f64]) -> Airplane {
    let mut x = 0.0;
    let mut list = vec![];
    let (mut area, mut square) = (0.0, 0.0);
    for (i, &(e, c)) in stations.iter().enumerate() {
        if i > 0 {
            let (d, b) = ((e - stations[i - 1].0) * half, stations[i - 1].1);
            x += d * sweep[i - 1].to_radians().tan();
            area += d * (b + c);
            square += d * (b * b + b * c + c * c) / 1.5;
        }
        let mut s = Station::new([x - 0.25 * c, 0.0, e * half], c, 0.0, e);
        s.kink = i > 0 && i + 1 < stations.len();
        list.push(s);
    }
    plane(vec![surface(Kind::Main, list, true)], area, square / area, 2.0 * half, 0.0)
}

/// Three panels whose chords lie on an ellipse of the same area come close to its span efficiency of 1.
#[test]
fn three_panels_near_an_ellipse() {
    let half = 5.0;
    // Tip chord above zero, or the ellipse ends in a point.
    let p = paneled(half, &[(0.0, 1.0), (0.5, 0.89), (0.82, 0.62), (1.0, 0.3)], &[0.0; 3]);
    let ar = 4.0 * half * half / p.reference.area;
    let l = lifting_line(&p, &THIN, &Flight::at(4.0)).unwrap();
    let c = inviscid(&p, 4.0, &Options::default());
    let e = [efficiency(&p, c.cl, c.cdi), l.cl * l.cl / (PI * ar * l.cdi)];
    println!("AR {ar:.2}: e = {:.4} lattice, {:.4} lifting line", e[0], e[1]);
    assert!(l.converged && e.iter().all(|e| (0.985..1.01).contains(e)));
    close(l.cl / 4f64.to_radians(), 2.0 * PI * ar / (ar + 2.0), 0.01, "LLT slope against the ellipse");
    close(slope(&p), 2.0 * PI * ar / (2.0 + (ar * ar + 4.0).sqrt()), 0.04, "VLM slope against Helmbold");
    // Better than the plain rectangle and the trapezoid between the same ends.
    let plain = paneled(half, &[(0.0, 1.0), (1.0, 1.0)], &[0.0]);
    let c = inviscid(&plain, 4.0, &Options::default());
    let worse = efficiency(&plain, c.cl, c.cdi);
    assert!(worse < e[0] - 0.02, "{worse}");
}

/// Inner panel swept, outer straight: between the straight wing and the swept one.
#[test]
fn a_cranked_wing_lies_between_the_two_simple_ones() {
    let chords = [(0.0, 1.0), (0.5, 0.8), (1.0, 0.6)];
    let wing = |a: f64, b: f64| paneled(4.0, &chords, &[a, b]);
    let (straight, crank, swept) = (wing(0.0, 0.0), wing(40.0, 0.0), wing(40.0, 40.0));
    let s = [&straight, &crank, &swept].map(slope);
    println!("slopes: straight {:.4}, cranked {:.4}, swept {:.4}", s[0], s[1], s[2]);
    assert!(s[0] > s[1] && s[1] > s[2]);
    // Aerodynamic centre behind the root quarter chord, as well.
    let x = [&straight, &crank, &swept].map(|p| neutral_point(p, &Flight::at(2.0), &Options::default()).unwrap().0);
    println!("neutral points: {x:.4?}");
    assert!(x[0] < x[1] && x[1] < x[2]);
    // For high aspect ratios it lies near the quarter points averaged over the area.
    let mean = |p: &Airplane| {
        let t = &p.surfaces[0].stations;
        let parts = t.windows(2).map(|w| {
            let (d, a, b) = (w[1].le[2] - w[0].le[2], w[0].chord, w[1].chord);
            let q = |s: &Station| s.le[0] + 0.25 * s.chord;
            d * (q(&w[0]) * (2.0 * a + b) + q(&w[1]) * (a + 2.0 * b)) / 6.0
        });
        2.0 * parts.sum::<f64>() / p.reference.area
    };
    for (p, x) in [(&crank, x[1]), (&swept, x[2])] {
        assert!((x - mean(p)).abs() < 0.12 * p.reference.chord, "{x} {}", mean(p));
    }
}

/// With an edge at every break the lattice settles quickly. Without them it would cut the corners.
#[test]
fn strips_at_the_breaks_converge() {
    let p = paneled(5.0, &[(0.0, 1.4), (0.36, 0.8), (1.0, 0.3)], &[22.0, 26.0]);
    let at = |spanwise| inviscid(&p, 4.0, &Options { spanwise, ..Default::default() });
    let fine = at(96);
    for n in [12, 24, 48] {
        let c = at(n);
        println!("{n} strips: CL {:.5} ({:+.2} %), CDi {:.6} ({:+.2} %), Cm {:.5}", c.cl, 100.0 * (c.cl / fine.cl - 1.0), c.cdi, 100.0 * (c.cdi / fine.cdi - 1.0), c.cm);
        let limit = 0.12 / n as f64;
        assert!((c.cl / fine.cl - 1.0).abs() < limit && (c.cdi / fine.cdi - 1.0).abs() < 2.0 * limit);
    }
    println!("96 strips: CL {:.5}, CDi {:.6}, Cm {:.5}", fine.cl, fine.cdi, fine.cm);
    let lattice = Lattice::new(&p, &Options::default()).unwrap();
    assert!(lattice.strip_edges().iter().any(|e| (e[0] - 0.36).abs() < 0.02 || (e[1] - 0.36).abs() < 0.02));
}

#[test]
fn stall_is_reported() {
    let l = lifting_line(&rect(6.0), &THIN, &Flight::at(25.0)).unwrap();
    assert!(l.stations.iter().any(|s| s.beyond_clmax) && l.cl < 1.45);
    let r = vortex_lattice(&rect(6.0), &[&THIN], &Flight::at(25.0), &Options::default()).unwrap();
    assert!(r.strips.iter().any(|s| s.beyond_clmax));
}

#[test]
fn slender_delta() {
    let ar = 0.25;
    let st = vec![Station::new([0.0; 3], 16.0, 0.0, 0.0), Station::new([16.0, 0.0, 1.0], 0.0, 0.0, 1.0)];
    let p = plane(vec![surface(Kind::Main, st, true)], 16.0, 8.0, 2.0, 8.0);
    let o = Options { chordwise: 20, spanwise: 14, ..Default::default() };
    let a = 1.0;
    close(inviscid(&p, a, &o).cl / f64::to_radians(a), PI * ar / 2.0, 0.08, "slender delta slope");
}

#[test]
fn winglet_and_ground_reduce_drag() {
    let base = rect(6.0);
    let mut w = base.clone();
    w.surfaces[0].stations.push(Station::new([0.0, 0.5, 3.0], 1.0, 0.0, 1.0));
    let k = |c: Coefficients| c.cdi / (c.cl * c.cl);
    let o = Options::default();
    let (plain, winglet) = (inviscid(&base, 4.0, &o), inviscid(&w, 4.0, &o));
    println!("CDi/CL^2 plain {:.5} winglet {:.5}", k(plain), k(winglet));
    assert!(k(winglet) < 0.92 * k(plain));
    let near = vortex_lattice(&base, &[], &Flight { ground: Some(0.6), ..Flight::at(4.0) }, &o).unwrap().coef;
    println!("CDi/CL^2 ground {:.5}, CL {:.4} vs {:.4}", k(near), near.cl, plain.cl);
    assert!(k(near) < 0.8 * k(plain) && near.cl > plain.cl);
    let far = vortex_lattice(&base, &[], &Flight { ground: Some(500.0), ..Flight::at(4.0) }, &o).unwrap().coef;
    close(far.cl, plain.cl, 1e-4, "far ground");
}

fn conventional() -> Airplane {
    let wing = vec![Station::new([0.0, 0.0, 0.0], 1.0, 2.0, 0.0), Station::new([0.1, 0.35, 4.0], 0.7, 1.0, 1.0)];
    let tail = vec![Station::new([3.8, 0.2, 0.0], 0.6, -1.0, 0.0), Station::new([3.95, 0.2, 1.4], 0.45, -1.0, 1.0)];
    let fin = vec![Station::new([3.7, 0.2, 0.0], 0.8, 0.0, 0.0), Station::new([4.1, 1.5, 0.0], 0.45, 0.0, 1.0)];
    let mut wing = surface(Kind::Main, wing, true);
    wing.control.push(ControlRange { s0: 0.6, s1: 0.95, hinge: 0.75, deflection: 0.0, anti: true });
    let mut tail = surface(Kind::Tail, tail, true);
    tail.control.push(ControlRange { s0: 0.0, s1: 1.0, hinge: 0.65, deflection: 0.0, anti: false });
    let mut fin = surface(Kind::Fin, fin, false);
    fin.control.push(ControlRange { s0: 0.0, s1: 1.0, hinge: 0.65, deflection: 0.0, anti: false });
    let mut p = plane(vec![wing, tail, fin], 6.8, 0.86, 8.0, 0.36);
    p.mass = Some(Mass { mass: 80.0, cg: [0.36, 0.0, 0.0], ixx: 120.0, iyy: 90.0, izz: 200.0, ixz: 5.0 });
    p
}

#[test]
fn half_solve_equals_full() {
    let p = conventional();
    let full = Options { use_symmetry: false, ..Default::default() };
    let f = Flight { ground: Some(2.0), ..Flight::at(5.0) };
    for f in [Flight::at(5.0), f] {
        let a = vortex_lattice(&p, &[&THIN], &f, &Options::default()).unwrap();
        let b = vortex_lattice(&p, &[&THIN], &f, &full).unwrap();
        for (x, y) in [(a.coef.cl, b.coef.cl), (a.coef.cd, b.coef.cd), (a.coef.cm, b.coef.cm)] {
            assert!((x - y).abs() < 1e-9, "{x} {y}");
        }
        assert!(b.coef.croll.abs() < 1e-6 && b.coef.cy.abs() < 1e-6, "{:?}", b.coef);
    }
}

#[test]
fn neutral_point_and_tail() {
    let o = Options::default();
    let (x, _) = neutral_point(&rect(6.0), &Flight::at(2.0), &o).unwrap();
    close(x, 0.25, 0.08, "rect neutral point");
    let p = conventional();
    let mut no_tail = p.clone();
    no_tail.surfaces.truncate(1);
    let a = neutral_point(&no_tail, &Flight::at(2.0), &o).unwrap();
    let b = neutral_point(&p, &Flight::at(2.0), &o).unwrap();
    println!("neutral point wing {:.3}, with tail {:.3}, margin {:.3}", a.0, b.0, b.1);
    assert!(b.0 > a.0 + 0.2 && b.1 > 0.05);
}

#[test]
fn control_signs() {
    let o = Options::default();
    let p = conventional();
    let base = inviscid(&p, 3.0, &o);
    let with = |surface: usize, d: f64| {
        let mut q = p.clone();
        q.surfaces[surface].control[0].deflection = d;
        inviscid(&q, 3.0, &o)
    };
    // Starboard aileron down rolls to port; elevator down pitches the nose down.
    assert!(with(0, 5.0).croll < -0.01);
    let e = with(1, 5.0);
    assert!(e.cm < base.cm - 0.03 && e.cl > base.cl);
    // Wind from starboard: side force to port, nose turns into the wind, dihedral rolls
    // away from the wind.
    let s = vortex_lattice(&p, &[], &Flight { beta: 5.0, ..Flight::at(3.0) }, &o).unwrap().coef;
    println!("sideslip cy {:.4} cn {:.4} croll {:.4}", s.cy, s.cn, s.croll);
    assert!(s.cy < 0.0 && s.cn > 0.0 && s.croll < 0.0);
}

#[test]
fn flight_types() {
    let p = conventional();
    let base = Flight::default();
    let fast = Options { wake_follows_flow: false, ..Default::default() };
    for o in [Options::default(), fast] {
        let a = Analysis::FixedLift { mass: 80.0, alphas: vec![-8.0, 2.0, 6.0] };
        let r = polar(&p, &[&THIN], &base, &a, &o).unwrap();
        assert_eq!(r.len(), 2);
        for x in &r {
            let q = 0.5 * 1.225 * x.flight.speed.powi(2);
            close(q * p.reference.area * x.coef.cl, 80.0 * GRAVITY, 1e-6, "weight");
        }
        let b = Analysis::Sideslip { alpha: 2.0, betas: vec![0.0, 4.0] };
        let r = polar(&p, &[], &base, &b, &o).unwrap();
        assert!(r[1].coef.cn > r[0].coef.cn);
        let c = Analysis::FixedAlpha { alpha: 2.0, speeds: vec![15.0, 30.0] };
        assert_eq!(polar(&p, &[&THIN], &base, &c, &o).unwrap().len(), 2);
    }
}

#[test]
fn trim_stability_and_derivatives() {
    let p = conventional();
    let o = Options::default();
    let base = Flight { speed: 25.0, ..Default::default() };
    let t = trim(&p, &[&THIN], &base, Some((1, 0)), &o).unwrap();
    println!("trim alpha {:.2} elevator {:.2}", t.flight.alpha, t.deflection.unwrap());
    assert!(t.result.coef.cm.abs() < 1e-4);
    let free = trim(&p, &[&THIN], &base, None, &o).unwrap();
    assert!(free.result.coef.cm.abs() < 1e-4);
    let mut q = p.clone();
    q.surfaces[1].control[0].deflection = t.deflection.unwrap();
    let s = stability(&q, &[&THIN], &t.flight, &o).unwrap();
    let d = s.derivatives;
    println!("{d:#?}");
    // Against plain differences of full solutions with wider steps.
    let at = |f: Flight| vortex_lattice(&q, &[&THIN], &f, &o).unwrap().coef;
    let step = |g: &dyn Fn(&mut Flight, f64)| {
        let (mut a, mut b) = (t.flight, t.flight);
        g(&mut a, -1.0);
        g(&mut b, 1.0);
        (at(a), at(b))
    };
    let k = 2f64.to_radians();
    let (a, b) = step(&|f, s| f.alpha += s);
    close(d.cl_alpha, (b.cl - a.cl) / k, 0.01, "cl_alpha");
    close(d.cm_alpha, (b.cm - a.cm) / k, 0.02, "cm_alpha");
    // Side force in body axes, not wind axes.
    let side = |f: f64| {
        let r = vortex_lattice(&q, &[&THIN], &Flight { beta: f, ..t.flight }, &o).unwrap();
        r.force[2] / (0.5 * 1.225 * 25.0 * 25.0 * q.reference.area)
    };
    close(d.cy_beta, (side(1.0) - side(-1.0)) / k, 0.02, "cy_beta");
    assert!(d.cm_q < 0.0 && d.cl_q > 0.0 && d.croll_p < 0.0 && d.cn_r < 0.0 && d.croll_r > 0.0 && d.cn_beta > 0.0);
    assert!(d.croll_beta < 0.0);
    let elevator = s.controls.iter().find(|c| c.surface == 1).unwrap();
    assert!(elevator.cm < 0.0);
    for m in &s.modes {
        println!("{:14} {:8.3} {:+8.3}i  zeta {:.3}", m.name, m.root.re, m.root.im, m.damping);
    }
    let get = |n: &str| s.modes.iter().find(|m| m.name == n).unwrap_or_else(|| panic!("no {n}"));
    let (sp, ph, dr, roll, spiral) = (get("short period"), get("phugoid"), get("dutch roll"), get("roll"), get("spiral"));
    assert!(sp.root.re < 0.0 && sp.omega_n > 2.0 && ph.omega_n < 1.0 && ph.root.im > 0.0);
    // Phugoid with incidence and pitch rate taken as settled (Lanchester's sqrt(2) g / V
    // lowered by the pitch damping).
    let a = &s.longitudinal.a;
    close(a[1][0], -2.0 * GRAVITY / 25.0, 0.05, "Z_u/m");
    let w2 = -GRAVITY * a[1][0] * a[2][1] / (a[1][2] * a[2][1] - a[1][1] * a[2][2]);
    close(ph.omega_n, w2.sqrt(), 0.1, "phugoid frequency");
    assert!(dr.root.re < 0.0 && dr.omega_n > 1.0 && roll.root.re < -3.0 && spiral.root.re.abs() < 0.3);
    let r = s.longitudinal.response([0.0, 1.0, 0.0, 0.0], None, 0.01, 3.0);
    assert!(r.last().unwrap().1[1].abs() < 0.2);
    let r = s.lateral.response([0.0; 4], Some((0, 5.0)), 0.01, 1.0);
    assert!(r.last().unwrap().1[1] < -0.01);
}

#[test]
fn eigen() {
    // Companion matrix of (x+1)(x+2)(x^2+2x+5).
    let a = [-5.0, -13.0, -19.0, -10.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0];
    let mut e = eigenvalues(4, &a);
    e.sort_by(|a, b| ((a.re * 1e6).round(), a.im).partial_cmp(&((b.re * 1e6).round(), b.im)).unwrap());
    for (x, y) in e.iter().zip([(-2.0, 0.0), (-1.0, -2.0), (-1.0, 0.0), (-1.0, 2.0)]) {
        assert!((x.re - y.0).abs() < 1e-6 && (x.im - y.1).abs() < 1e-6, "{e:?}");
    }
}

#[test]
fn odd_input_is_an_error() {
    let o = Options::default();
    let mut p = rect(6.0);
    p.surfaces[0].stations[1].le = [0.0; 3];
    assert!(vortex_lattice(&p, &[], &Flight::at(1.0), &o).is_err());
    assert!(lifting_line(&p, &THIN, &Flight::at(1.0)).is_err());
    let mut p = rect(6.0);
    p.surfaces[0].stations[0].chord = f64::NAN;
    assert!(vortex_lattice(&p, &[], &Flight::at(1.0), &o).is_err());
    assert!(vortex_lattice(&rect(6.0), &[], &Flight::at(f64::NAN), &o).is_err());
    // Coincident stations are simply merged.
    let mut p = rect(6.0);
    let s = p.surfaces[0].stations[1].clone();
    p.surfaces[0].stations.push(s);
    close(inviscid(&p, 4.0, &o).cl, inviscid(&rect(6.0), 4.0, &o).cl, 1e-9, "coincident");
    // Two surfaces on top of each other are nonsense, but must not panic.
    let mut p = rect(6.0);
    let s = p.surfaces[0].clone();
    p.surfaces.push(s);
    let _ = vortex_lattice(&p, &[], &Flight::at(1.0), &o);
}

/// Station from its quarter-chord point, as the app builds them.
fn quarter(q: [f64; 3], chord: f64, twist: f64, eta: f64) -> Station {
    let (s, c) = twist.to_radians().sin_cos();
    let mut st = Station::new([q[0] - 0.25 * chord * c, q[1] + 0.25 * chord * s, q[2]], chord, twist, eta);
    // NACA 24xx camber line.
    st.camber = (0..=50)
        .map(|i| {
            let x = i as f64 / 50.0;
            let d = if x < 0.4 { 0.16 } else { 0.36 };
            [x, 0.04 / d * (0.4 - x)]
        })
        .collect();
    st
}

/// Swept, tapered, twisted airliner wing with dihedral; `end` is what follows the tip.
fn airliner(end: &[Station]) -> Airplane {
    let tip = [2.7 * 27f64.to_radians().tan(), 2.7 * 6f64.to_radians().tan(), 2.7];
    let mut st = vec![quarter([0.0; 3], 1.0, 0.0, 0.0), quarter(tip, 0.3, -3.0, 1.0)];
    st.extend_from_slice(end);
    plane(vec![surface(Kind::Main, st, true)], 2.0 * 0.65 * 2.7, 0.72, 5.4, 0.3)
}

/// Blended winglet: 0.22 along the path, cant 80 degrees, 35 degrees of sweep.
fn winglet() -> Vec<Station> {
    let tip = [2.7 * 27f64.to_radians().tan(), 2.7 * 6f64.to_radians().tan(), 2.7];
    let (a0, a1, h) = (6f64.to_radians(), 80f64.to_radians(), 0.22);
    let radius = (0.45 * h / (a1 - a0)).max(2.5 * (0.05 + 0.75 * 3f64.to_radians().sin()) * 0.3);
    let arc = radius * (a1 - a0);
    let at = |s: f64| {
        let d = (a1 - a0) * (s / arc).min(1.0);
        let l = 2.0 * radius * (0.5 * d).sin();
        let straight = (s - arc).max(0.0);
        let z = l * (a0 + 0.5 * d).cos() + straight * a1.cos();
        let y = l * (a0 + 0.5 * d).sin() + straight * a1.sin();
        let x = s * 35f64.to_radians().tan();
        quarter([tip[0] + x, tip[1] + y, tip[2] + z], 0.3 * (1.0 - 0.55 * s / h), -3.0, 1.0)
    };
    vec![at(0.5 * arc), at(arc), at(h)]
}

/// Lift, far-field induced drag, near-field induced drag and the strip sum, inviscid.
fn drag_check(p: &Airplane, o: &Options) -> (f64, f64, f64, f64) {
    let r = vortex_lattice(p, &[], &Flight::at(6.0), o).unwrap();
    let (s, c) = 6f64.to_radians().sin_cos();
    let qs = 0.5 * 1.225 * 400.0 * p.reference.area;
    let near = (r.force[0] * c + r.force[1] * s) / qs;
    let sum: f64 = r
        .strips
        .iter()
        .map(|t| t.cl * t.chord * t.width * (t.normal[1] * c - t.normal[0] * s))
        .sum::<f64>()
        / p.reference.area;
    (r.coef.cl, r.coef.cdi, near, sum)
}

fn efficiency(p: &Airplane, cl: f64, cdi: f64) -> f64 {
    cl * cl / (PI * p.reference.span.powi(2) / p.reference.area * cdi)
}

#[test]
fn winglet_on_a_swept_twisted_wing() {
    let p = airliner(&winglet());
    let plain = drag_check(&airliner(&[]), &Options::default());
    for wake_follows_flow in [false, true] {
        let o = Options { wake_follows_flow, ..Default::default() };
        let (cl, far, near, sum) = drag_check(&p, &o);
        let e = efficiency(&p, cl, far);
        println!("winglet: CL {cl:.4} CDi {far:.5} near {near:.5} e {e:.3} strips {sum:.4}");
        assert!(e > 1.02 && e < 1.2, "e = {e}");
        close(sum, cl, 0.01, "strip sum");
        // Leading edge suction of a swept wing converges slowly in the near field (the
        // wing without winglet differs by the same 6 % on the default lattice).
        let (_, f2, n2, _) = drag_check(&p, &Options { chordwise: 16, spanwise: 48, ..o });
        close(n2, f2, 0.05, "near against far field, fine lattice");
        assert!(cl > plain.0 && far / (cl * cl) < plain.1 / (plain.0 * plain.0));
        let fine = drag_check(&p, &Options { spanwise: 48, ..o });
        close(fine.0, cl, 0.01, "CL with twice the strips");
        close(fine.1, far, 0.015, "CDi with twice the strips");
    }
    // The same length added flat gains nearly the square of the span.
    let z = 2.92;
    let longer = airliner(&[quarter([z * 27f64.to_radians().tan(), z * 6f64.to_radians().tan(), z], 0.245, -3.0, 1.0)]);
    let (cl, far, ..) = drag_check(&longer, &Options::default());
    close(far / (cl * cl) / (plain.1 / (plain.0 * plain.0)), (2.7f64 / 2.92).powi(2), 0.05, "span gain");
}

#[test]
fn vertical_winglet_stays_below_the_optimum() {
    let base = rect(6.0);
    let mut w = base.clone();
    w.surfaces[0].stations.push(Station::new([0.0, 0.6, 3.0], 1.0, 0.0, 1.0));
    let (a, b) = (drag_check(&base, &Options::default()), drag_check(&w, &Options::default()));
    let gain = efficiency(&w, b.0, b.1) / efficiency(&base, a.0, a.1);
    println!("vertical winglet of 20 % semi-span: efficiency gain {gain:.3}");
    // Optimum loading gains 1.2 to 1.25; an untwisted box-like one cannot do better.
    assert!(gain > 1.05 && gain < 1.25);
    close(b.2, b.1, 0.05, "near against far field");
}

#[test]
fn stagger_of_a_tail() {
    let at = |x: f64| {
        let mut p = rect(6.0);
        let st = vec![Station::new([x, 0.6, 0.0], 0.6, 3.0, 0.0), Station::new([x, 0.6, 1.2], 0.6, 3.0, 1.0)];
        p.surfaces.push(surface(Kind::Tail, st, true));
        drag_check(&p, &Options { wake_follows_flow: false, ..Default::default() })
    };
    let (a, b) = (at(3.0), at(6.0));
    for t in [a, b] {
        println!("tail: CL {:.4} CDi far {:.5} near {:.5}", t.0, t.1, t.2);
        close(t.2, t.1, 0.05, "near against far field");
    }
    // Far behind the wing the loads hardly change, and by Munk neither does the drag.
    close(b.1 / (b.0 * b.0), a.1 / (a.0 * a.0), 0.03, "stagger");
}
