//! Two designs in words and numbers: how they differ, and what the fast analysis says about both. The
//! numbers of the flow are in `flow::pair`.

use crate::{
    analysis::{rocket, rotor, wing::Report},
    text::Lang,
};
use k3d_geom::{
    rotor::RotorKind,
    scene::{Scene, Shape},
};

/// Section, span and sweep of a wing, blades, pitch and rotation of a rotor; for anything else its name.
pub(crate) fn describe(scene: &Scene, l: Lang) -> String {
    if let (true, Some((p, _))) = (scene.is_led_by_rotor(), scene.main_rotor()) {
        let shape = match p.kind {
            RotorKind::Propeller => format!("{} {:.2}", l.t("hatve/çap", "pitch/diameter"), p.pitch / p.diameter),
            RotorKind::Helicopter => format!("{:.0} kg", p.mass),
        };
        return l.digits(format!("{} {} · {shape} · {:.0} {}", p.blades, l.t("pal", "blades"), p.rpm, rotor::rpm_name(l)));
    }
    if let (true, Some((_, p, _))) = (scene.is_led_by_rocket(), scene.main_rocket()) {
        return rocket::describe(p, l);
    }
    let wings = scene.objects.iter().filter(|o| o.visible).filter_map(|o| match &o.shape {
        Shape::Wing(w) => Some((w, w.span * o.base.scale)),
        _ => None,
    });
    let others = scene.objects.iter().any(|o| o.visible && !matches!(o.shape, Shape::Wing(_)));
    let Some((w, span)) = wings.max_by(|a, b| (a.1 * a.0.chord).total_cmp(&(b.1 * b.0.chord))) else {
        return l.name(&scene.name).to_string();
    };
    let label = w.root.label();
    // The label of a drawn section has a sign in it, see `SectionReport::foil_is_custom`.
    let section = if label.is_ascii() { label } else { l.t("özel kesit", "own section").into() };
    let mut parts = vec![section, format!("{} {span:.1}", l.t("açıklık", "span"))];
    let sweep = k3d_geom::wing::planform(w).sweep_deg;
    if sweep.abs() >= 0.5 {
        parts.push(format!("{} {sweep:.0}°", l.t("ok", "sweep")));
    }
    if !w.breaks.is_empty() {
        parts.push(format!("{} {}", w.breaks.len(), l.t("ara kesit", if w.breaks.len() == 1 { "break" } else { "breaks" })));
    }
    if w.winglet > 0.0 {
        parts.push(l.t("uç kanatçığı", "winglet").into());
    }
    if others {
        parts.insert(0, l.name(&scene.name).to_string());
    }
    l.digits(parts.join(" · "))
}

/// Both descriptions. Where they say the same although the designs differ, a word more.
pub fn descriptions(a: &Scene, b: &Scene, l: Lang) -> [String; 2] {
    let [x, y] = [a, b].map(|s| describe(s, l));
    if x != y {
        return [x, y];
    }
    let taper = |s: &Scene| s.objects.iter().find_map(|o| if let Shape::Wing(w) = &o.shape { Some((w.taper, w.chord, w.twist_deg, w.dihedral_deg)) } else { None });
    let (Some(p), Some(q)) = (taper(a), taper(b)) else { return [x, y] };
    let names = [l.t("sivrilme", "taper"), l.t("veter", "chord"), l.t("burulma", "twist"), l.t("dihedral", "dihedral")];
    let values = |t: (f32, f32, f32, f32)| [t.0, t.1, t.2, t.3];
    let area = |s: &Scene| s.reference().area;
    match (0..4).find(|i| values(p)[*i] != values(q)[*i]) {
        Some(i) => [(x, p), (y, q)].map(|(text, t)| l.digits(format!("{text} · {} {:.2}", names[i], values(t)[i]))),
        // The same trapezoid with other breaks.
        None if (area(a) - area(b)).abs() >= 0.005 => [(x, a), (y, b)].map(|(text, s)| l.digits(format!("{text} · {} {:.2}", l.t("alan", "area"), area(s)))),
        None => [x, y],
    }
}

/// A minus B.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Difference {
    Of(f32),
    /// Nothing that would show in the digits.
    None,
    /// Within the uncertainty of the two.
    Unclear,
}

/// One quantity of both designs, from one source.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Compared {
    pub a: f32,
    pub b: f32,
    pub difference: Difference,
}

impl Compared {
    /// `least` is the smallest difference that the digits show. An unknown `uncertainty` is infinite.
    pub fn new(a: f32, b: f32, least: f32, uncertainty: f32) -> Self {
        let d = a - b;
        let difference = match d.abs() {
            _ if a == b => Difference::None,
            size if size > uncertainty.max(least) => Difference::Of(d),
            size if size <= least && uncertainty == 0.0 => Difference::None,
            _ => Difference::Unclear,
        };
        Compared { a, b, difference }
    }
}

/// What a source says about both designs. A quantity that it does not know well enough for either
/// of them is None.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Table {
    pub cl: Compared,
    pub cd: Option<Compared>,
    pub ratio: Option<Compared>,
    pub cm: Compared,
}

/// Least differences that count: the last digit shown.
const FAST_LEAST: [f32; 4] = [5e-4, 5e-5, 0.05, 5e-4];

pub(crate) fn fast_table(a: &Report, b: &Report) -> Option<Table> {
    let c = |r: &Report| r.now.as_ref().map(|n| [n.coef.cl, n.coef.cd, n.coef.cl / n.coef.cd, n.coef.cm].map(|v| v as f32));
    let at_what = |r: &Report| (r.request.alpha, r.request.beta, r.request.settings.re(), r.request.settings.ncrit, r.request.settings.trip);
    // While the angle is dragged one of the two may be a step behind.
    let together = at_what(a) == at_what(b);
    let (a, b) = (c(a)?, c(b)?);
    let at = |i: usize| Compared::new(a[i], b[i], FAST_LEAST[i], if together { 0.0 } else { f32::INFINITY });
    Some(Table { cl: at(0), cd: Some(at(1)), ratio: Some(at(2)), cm: at(3) })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::wing::{Request, Settings, report_for};
    use k3d_geom::presets;
    use std::sync::Arc;

    fn winglet(size: f32) -> Arc<Scene> {
        let mut scene = presets::get("winglet").unwrap();
        let Shape::Wing(w) = &mut scene.objects[0].shape else { panic!() };
        w.winglet = size;
        Arc::new(scene)
    }

    #[test]
    fn differences_count_only_beyond_the_uncertainty() {
        let of = |a, b, uncertainty| Compared::new(a, b, 0.01, uncertainty).difference;
        assert!(matches!(of(0.60, 0.50, 0.04), Difference::Of(d) if (d - 0.1).abs() < 1e-6));
        assert!(matches!(of(0.50, 0.60, 0.04), Difference::Of(d) if d < 0.0));
        assert_eq!(of(0.60, 0.57, 0.04), Difference::Unclear);
        assert_eq!(of(0.60, 0.595, 0.0), Difference::None);
        // Still settling: nothing is known, unless both are the very same.
        assert_eq!(of(0.9, 0.1, f32::INFINITY), Difference::Unclear);
        assert_eq!(of(0.3, 0.3, f32::INFINITY), Difference::None);
    }

    #[test]
    fn the_fast_analysis_tells_a_winglet() {
        let at = |scene: Arc<Scene>, alpha| report_for(Request { scene, playhead: 0.0, alpha, beta: 0.0, settings: Settings::default() }).unwrap();
        let (with, without) = (at(winglet(0.45), 6.0), at(winglet(0.0), 6.0));
        let t = fast_table(&with, &without).unwrap();
        assert!(matches!(t.cl.difference, Difference::Of(d) if d > 0.01), "{t:?}");
        assert!(matches!(t.ratio.unwrap().difference, Difference::Of(d) if d > 0.1), "{t:?}");
        let same = fast_table(&with, &with).unwrap();
        for c in [Some(same.cl), same.cd, same.ratio, Some(same.cm)] {
            assert_eq!(c.unwrap().difference, Difference::None);
        }
        // Reports at two angles have no difference to show.
        assert_eq!(fast_table(&with, &at(winglet(0.0), 7.0)).unwrap().cl.difference, Difference::Unclear);
    }

    #[test]
    fn designs_are_told_apart() {
        let (a, b) = (winglet(0.45), winglet(0.0));
        let l = Lang::Turkish;
        assert_eq!(descriptions(&a, &b, l), ["NACA 2412 · açıklık 6,4 · ok 22° · uç kanatçığı", "NACA 2412 · açıklık 6,4 · ok 22°"]);
        let mut twisted = (*b).clone();
        let Shape::Wing(w) = &mut twisted.objects[0].shape else { panic!() };
        w.twist_deg = -5.0;
        let [x, y] = descriptions(&twisted, &b, Lang::English);
        assert!(x.ends_with("twist -5.00") && y.ends_with("twist -2.00"), "{x} | {y}");
        assert_eq!(describe(&presets::get("car").unwrap(), Lang::English), Lang::English.name("car"));
    }
}
