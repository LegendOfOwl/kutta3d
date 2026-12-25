//! Skin friction on both sides of the wings, from solutions of their sections.

use super::{Settings, airplane::Lifting, polars::{around, outline}};
use k3d_aero::{
    foil::{self, Conditions, Foil, Solution},
    wing::VlmResult,
};

/// Places along the chord at which the friction of a strip is known, close together at both ends.
pub(crate) const FRICTION_POINTS: usize = 49;

pub(crate) fn friction_x(i: usize) -> f32 {
    0.5 * (1.0 - (std::f32::consts::PI * i as f32 / (FRICTION_POINTS - 1) as f32).cos())
}

/// Cf at `friction_x` on the upper and the lower side, below zero where it points upstream.
pub(crate) type Friction = [[f32; FRICTION_POINTS]; 2];

/// Friction on the outline of a section. Each side of the solution starts at the stagnation
/// point; the piece up to the nose lies on the other surface, and there the air runs upstream.
fn section_friction(s: &Solution) -> Friction {
    let nose = |side: &foil::Side| (0..side.x.len()).min_by(|a, b| side.x[*a].total_cmp(&side.x[*b])).unwrap_or(0);
    [0, 1].map(|k| {
        let (own, other) = (&s.sides[k], &s.sides[1 - k]);
        let front = (0..nose(other)).map(|i| (other.x[i], -other.cf[i]));
        let mut curve: Vec<(f64, f64)> = front.chain((nose(own)..own.x.len()).map(|i| (own.x[i], own.cf[i]))).collect();
        curve.sort_by(|a, b| a.0.total_cmp(&b.0));
        std::array::from_fn(|i| {
            let x = f64::from(friction_x(i));
            let j = curve.partition_point(|p| p.0 < x).clamp(1, curve.len().max(2) - 1);
            let (Some(a), Some(b)) = (curve.get(j - 1), curve.get(j)) else { return 0.0 };
            (a.1 + (b.1 - a.1) * ((x - a.0) / (b.0 - a.0).max(1e-9)).clamp(0.0, 1.0)) as f32
        })
    })
}

/// Sections solved per half of a surface; the strips between them are interpolated.
const FRICTION_STATIONS: usize = 9;

/// Friction of every strip from section solutions at its own Reynolds number and lift.
pub(super) fn friction(parts: &[Lifting], now: &VlmResult, s: &Settings) -> Vec<Option<Friction>> {
    let foils: Vec<Vec<(f64, Option<Foil>)>> =
        parts.iter().map(|p| p.sections.iter().map(|(at, s)| (*at, Foil::new(&outline(s)).ok())).collect()).collect();
    let strips = &now.strips;
    // Runs of strips of one half, and in each the ones to solve.
    let mut runs: Vec<(std::ops::Range<usize>, Vec<usize>)> = vec![];
    for run in (0..strips.len()).collect::<Vec<_>>().chunk_by(|a, b| (strips[*a].surface, strips[*a].port) == (strips[*b].surface, strips[*b].port)) {
        let last = run.len() - 1;
        let mut picked: Vec<usize> = (0..FRICTION_STATIONS).map(|i| run[(i * last + (FRICTION_STATIONS - 1) / 2) / (FRICTION_STATIONS - 1)]).collect();
        picked.dedup();
        runs.push((run[0]..run[last] + 1, picked));
    }
    // Both halves of a wing in straight flight ask for the same.
    let key = |k: usize| (strips[k].surface, (strips[k].cl * 1e6).round() as i64, strips[k].re.round() as i64, (strips[k].eta * 1e6).round() as i64);
    let mut jobs: Vec<usize> = runs.iter().flat_map(|r| r.1.iter().copied()).collect();
    jobs.sort_by_key(|k| key(*k));
    jobs.dedup_by_key(|k| key(*k));
    let solve = |k: usize| -> Option<Friction> {
        let strip = &strips[k];
        let c = Conditions { re: strip.re, ncrit: f64::from(s.ncrit), trip: [f64::from(s.trip); 2], ..Default::default() };
        let at = |f: &Foil| foil::at_cl(f, strip.cl, &c).map(|s| section_friction(&s));
        let (inner, outer, share) = around(&foils[strip.surface], strip.eta);
        let own = &parts[strip.surface].sections;
        let same = own.windows(2).all(|w| w[0].1 == w[1].1);
        // A strip at the root needs no other section, one at the tip only that.
        match share {
            _ if same || share == 0.0 => at(inner.as_ref()?),
            1.0 => at(outer.as_ref()?),
            _ => Some(blend(&at(inner.as_ref()?)?, &at(outer.as_ref()?)?, share as f32)),
        }
    };
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(jobs.len().max(1));
    let solved: Vec<(usize, Option<Friction>)> = std::thread::scope(|scope| {
        let work: Vec<_> = (0..threads)
            .map(|t| {
                let (jobs, solve) = (&jobs, &solve);
                scope.spawn(move || jobs.iter().skip(t).step_by(threads).map(|k| (*k, solve(*k))).collect::<Vec<_>>())
            })
            .collect();
        work.into_iter().flat_map(|w| w.join().unwrap_or_default()).collect()
    });
    let find = |k: usize| solved.iter().find(|j| key(j.0) == key(k)).and_then(|j| j.1);
    let mut out = vec![None; strips.len()];
    for (run, picked) in runs {
        for k in run {
            let i = picked.partition_point(|p| *p <= k).clamp(1, picked.len().max(2) - 1);
            let (a, b) = (picked[i - 1], *picked.get(i).unwrap_or(&picked[i - 1]));
            let t = if b > a { (k - a) as f32 / (b - a) as f32 } else { 0.0 };
            out[k] = match (find(a), find(b)) {
                (Some(a), Some(b)) => Some(blend(&a, &b, t)),
                (Some(a), None) if t < 0.5 => Some(a),
                (None, Some(b)) if t >= 0.5 => Some(b),
                _ => None,
            };
        }
    }
    out
}

fn blend(a: &Friction, b: &Friction, t: f32) -> Friction {
    std::array::from_fn(|side| std::array::from_fn(|i| a[side][i] + (b[side][i] - a[side][i]) * t))
}
