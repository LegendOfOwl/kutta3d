//! Section polars of the wings: which ones are needed, those kept from before, and the blend between them.

use super::{Problem, Settings};
use k3d_aero::{
    foil::{self, Conditions, Foil, Point, Polar},
    wing::Sections,
};
use k3d_geom::profile::{self, Profile};
use std::sync::Arc;


/// Section polars of one surface at several Reynolds numbers, for each of the sections that are given.
/// Between them the wing blends its outline, and this the polars.
pub(super) struct Table {
    pub(super) places: Vec<(f64, Arc<Vec<Polar>>)>,
}

/// The two places around `eta`, and the share of the outer one.
pub(super) fn around<T>(places: &[(f64, T)], eta: f64) -> (&T, &T, f64) {
    let k = places.partition_point(|p| p.0 < eta).clamp(1, places.len() - 1);
    let (a, b) = (&places[k - 1], &places[k]);
    (&a.1, &b.1, ((eta - a.0) / (b.0 - a.0)).clamp(0.0, 1.0))
}

fn mix(a: &Point, b: &Point, t: f64) -> Point {
    let m = |x: f64, y: f64| x + (y - x) * t;
    Point {
        alpha: m(a.alpha, b.alpha),
        cl: m(a.cl, b.cl),
        cd: m(a.cd, b.cd),
        cdp: m(a.cdp, b.cdp),
        cm: m(a.cm, b.cm),
        xtr: [m(a.xtr[0], b.xtr[0]), m(a.xtr[1], b.xtr[1])],
        cp_min: m(a.cp_min, b.cp_min),
    }
}

/// Between two neighbouring angles of a polar; gaps of a few degrees are bridged.
fn at_angle(polar: &Polar, alpha: f64) -> Option<Point> {
    let p = &polar.points;
    let i = p.partition_point(|q| q.alpha < alpha);
    if i < p.len() && p[i].alpha == alpha {
        return Some(p[i]);
    }
    let (a, b) = (p.get(i.checked_sub(1)?)?, p.get(i)?);
    (b.alpha - a.alpha <= 3.0).then(|| mix(a, b, (alpha - a.alpha) / (b.alpha - a.alpha)))
}

impl Sections for Table {
    fn at(&self, eta: f64, re: f64, alpha: f64) -> Option<Point> {
        let end = |polars: &[Polar]| {
            let i = polars.partition_point(|p| p.conditions.re < re).clamp(1, polars.len().max(2) - 1);
            let (a, b) = (polars.get(i - 1)?, polars.get(i).or(polars.last())?);
            let (ra, rb) = (a.conditions.re.ln(), b.conditions.re.ln());
            let t = if rb > ra { ((re.ln() - ra) / (rb - ra)).clamp(0.0, 1.0) } else { 0.0 };
            match (at_angle(a, alpha), at_angle(b, alpha)) {
                (Some(p), Some(q)) => Some(mix(&p, &q, t)),
                // Beyond the end of one polar the nearer one decides.
                (Some(p), None) if t < 0.5 => Some(p),
                (None, Some(q)) if t >= 0.5 => Some(q),
                _ => None,
            }
        };
        let (inner, outer, share) = around(&self.places, eta);
        match (end(inner), end(outer)) {
            (Some(a), Some(b)) => Some(mix(&a, &b, share)),
            (Some(a), None) if share < 0.5 => Some(a),
            (None, Some(b)) if share >= 0.5 => Some(b),
            _ => None,
        }
    }
}

pub(crate) fn outline(profile: &Profile) -> Vec<[f64; 2]> {
    let points = match profile {
        Profile::Naca(_) => profile.outline(),
        // Its trailing edge may be blunt, and its last point far from it.
        Profile::Custom(_) => profile::open_path(profile),
    };
    points.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect()
}

/// Enough for an airplane whose wing has a section at every break, and a few steps of undo.
const MOST_CACHED: usize = 32;

/// Kept between requests: section polars are the slow part and rarely change.
pub(super) struct Cache {
    kept: Vec<((Profile, [u64; 3]), Arc<Vec<Polar>>)>,
    /// Reynolds numbers over the range that is asked for.
    points: usize,
}

impl Cache {
    /// For one speed: what differs is the chord.
    pub(super) const fn new() -> Self {
        Cache { kept: Vec::new(), points: 5 }
    }

    /// For slow and fast flight in one.
    pub(super) const fn fine() -> Self {
        Cache { kept: Vec::new(), points: 10 }
    }

    /// The oldest go. One that this airplane still needs is calculated again, which is rare.
    pub(super) fn trim(&mut self) {
        let surplus = self.kept.len().saturating_sub(MOST_CACHED);
        self.kept.drain(..surplus);
    }
}

fn cache_key(profile: &Profile, re: [f64; 2], s: &Settings) -> (Profile, [u64; 3]) {
    (profile.clone(), [re[0].to_bits(), re[1].to_bits(), (u64::from(s.ncrit.to_bits()) << 32) | u64::from(s.trip.to_bits())])
}

/// Calculate at the same time what several sections still need. Troubles are left to `section_polars`.
pub(super) fn prepare_polars<'a>(cache: &mut Cache, wanted: impl Iterator<Item = (&'a Profile, [f64; 2])>, s: &Settings) {
    let mut missing: Vec<((Profile, [u64; 3]), [f64; 2])> = vec![];
    for (profile, re) in wanted {
        let key = cache_key(profile, re, s);
        if !cache.kept.iter().any(|c| c.0 == key) && !missing.iter().any(|m| m.0 == key) {
            missing.push((key, re));
        }
    }
    let points = cache.points;
    let done: Vec<_> = std::thread::scope(|scope| {
        let work: Vec<_> = missing.iter().map(|(key, re)| scope.spawn(move || calculate_polars(&key.0, *re, points, s))).collect();
        work.into_iter().map(|w| w.join()).collect()
    });
    for ((key, _), polars) in missing.into_iter().zip(done) {
        if let Ok(Ok(polars)) = polars {
            cache.kept.push((key, Arc::new(polars)));
        }
    }
}

pub(super) fn section_polars(cache: &mut Cache, profile: &Profile, re: [f64; 2], s: &Settings) -> Result<Arc<Vec<Polar>>, Problem> {
    let key = cache_key(profile, re, s);
    if let Some(i) = cache.kept.iter().position(|c| c.0 == key) {
        let hit = cache.kept.remove(i);
        let polars = hit.1.clone();
        cache.kept.push(hit);
        return Ok(polars);
    }
    let polars = Arc::new(calculate_polars(profile, re, cache.points, s)?);
    cache.kept.push((key, polars.clone()));
    if cache.kept.len() > MOST_CACHED {
        cache.kept.remove(0);
    }
    Ok(polars)
}

fn calculate_polars(profile: &Profile, re: [f64; 2], points: usize, s: &Settings) -> Result<Vec<Polar>, Problem> {
    let foil = Foil::new(&outline(profile)).map_err(|_| Problem::Section(profile.label(), re))?;
    let conditions: Vec<Conditions> = (0..points)
        .map(|i| Conditions {
            re: (re[0].ln() + (re[1] / re[0]).ln() * i as f64 / (points - 1) as f64).exp(),
            ncrit: f64::from(s.ncrit),
            trip: [f64::from(s.trip); 2],
            ..Default::default()
        })
        .collect();
    let alphas: Vec<f64> = (-24..=40).map(|i| f64::from(i) * 0.5).collect();
    let polars = foil::polars(&foil, &conditions, &alphas);
    if polars.iter().all(|p| p.points.is_empty()) { Err(Problem::Section(profile.label(), re)) } else { Ok(polars) }
}

/// Round limits, so that a small edit finds the polars of the last one.
pub(super) fn re_range(low: f64, high: f64) -> [f64; 2] {
    let step = 1.5f64.ln();
    let low = ((low.max(2e4) * 0.8).ln() / step).floor() * step;
    let high = ((high.max(2.5e4) * 1.2).ln() / step).ceil() * step;
    [low.exp(), high.max(low + step).exp()]
}
