//! The sections of a wing, a prism or a blade: which one is meant, how to read and replace it, and
//! small changes of its outline. The stations of a wing count from the root, 0, to the tip.

use crate::text::{Lang, Message};
use glam::Vec2;
use k3d_geom::{
    profile::{self, NacaProblem, Node, Profile},
    scene::Shape,
    wing::WingParams,
};
use std::borrow::Cow;

#[derive(Clone, Copy, PartialEq, Default, Debug)]
pub enum Section {
    #[default]
    Root,
    /// Between them, counted from the root.
    Break(usize),
    Tip,
}

/// The outline of a wing section or prism. A wing without a tip section uses the root, a break
/// without one the blend of its neighbours.
pub fn profile_of(shape: &Shape, section: Section) -> Option<Cow<'_, Profile>> {
    match (shape, section) {
        (Shape::Wing(w), Section::Tip) => Some(Cow::Borrowed(w.tip.as_ref().unwrap_or(&w.root))),
        (Shape::Wing(w), Section::Root) => Some(Cow::Borrowed(&w.root)),
        (Shape::Wing(w), Section::Break(i)) => match &w.breaks.get(i)?.section {
            Some(own) => Some(Cow::Borrowed(own)),
            None => Some(Cow::Owned(w.section_of_break(i))),
        },
        (Shape::Prism { profile, .. }, _) => Some(Cow::Borrowed(profile)),
        (Shape::Rotor(p), _) => Some(Cow::Borrowed(&p.section)),
        _ => None,
    }
}

pub fn set_profile(shape: &mut Shape, section: Section, new: Profile) {
    match (shape, section) {
        (Shape::Wing(w), Section::Tip) => w.tip = Some(new),
        (Shape::Wing(w), Section::Root) => w.root = new,
        (Shape::Wing(w), Section::Break(i)) => {
            if let Some(b) = w.breaks.get_mut(i) {
                b.section = Some(new);
            }
        }
        (Shape::Prism { profile, .. }, _) => *profile = new,
        (Shape::Rotor(p), _) => p.section = new,
        _ => {}
    }
}

/// How many stations of a shape one can choose from: only those of a wing with breaks.
pub fn stations(shape: &Shape) -> usize {
    match shape {
        Shape::Wing(w) if !w.breaks.is_empty() => w.breaks.len() + 2,
        _ => 0,
    }
}

/// The station that belongs to a section, where one can choose.
pub fn station_in(shape: &Shape, section: Section) -> Option<usize> {
    match shape {
        Shape::Wing(w) if !w.breaks.is_empty() => Some(station_of(w, section)),
        _ => None,
    }
}

/// The section at a chosen station.
pub fn section_at(shape: &Shape, station: usize) -> Option<Section> {
    match shape {
        Shape::Wing(w) => Some(section_of(w, station)),
        _ => None,
    }
}

pub fn section_of(wing: &WingParams, station: usize) -> Section {
    match station {
        0 => Section::Root,
        k if k <= wing.breaks.len() => Section::Break(k - 1),
        _ => Section::Tip,
    }
}

pub fn station_of(wing: &WingParams, section: Section) -> usize {
    match section {
        Section::Root => 0,
        Section::Break(i) => i + 1,
        Section::Tip => wing.breaks.len() + 1,
    }
}

pub fn station_name(wing: &WingParams, station: usize, l: Lang) -> String {
    match section_of(wing, station) {
        Section::Root => l.t("Kök", "Root").into(),
        Section::Break(i) => (i + 1).to_string(),
        Section::Tip => l.t("Uç", "Tip").into(),
    }
}

/// Why a NACA code gives no section.
pub fn naca_message(code: &str, problem: NacaProblem) -> Message {
    let (tr, en) = match problem {
        NacaProblem::Digits => (
            "dört veya beş rakam olmalı, örneğin 2412 ya da 23012".to_string(),
            "it needs four or five digits, such as 2412 or 23012".to_string(),
        ),
        NacaProblem::Thickness(t) => (
            format!("son iki rakam kalınlıktır; %{t} çizilemez, %1 ile %60 arasında olmalı"),
            format!("the last two digits are the thickness; {t}% cannot be drawn, it has to be from 1% to 60%"),
        ),
        NacaProblem::CamberPlace => (
            "ikinci rakam en büyük kamburluğun yeridir ve 0 olamaz; kamburluksuz kesit 00 ile başlar".to_string(),
            "the second digit is the place of the largest camber and cannot be 0; a section without camber begins with 00".to_string(),
        ),
        NacaProblem::MeanLine => (
            "beş haneli kesitte ikinci ve üçüncü rakam 10, 20, 30, 40 veya 50 olmalı".to_string(),
            "in a five-digit section the second and third digit have to be 10, 20, 30, 40 or 50".to_string(),
        ),
    };
    Message::new(format!("NACA {code}: {tr}."), format!("NACA {code}: {en}."))
}

// ---- outlines ----

/// Insert a node on edge `i` at `t`, keeping the outline nearly unchanged.
pub fn insert_node(nodes: &mut Vec<Node>, i: usize, t: f32) -> usize {
    let (a, b) = (nodes[i], nodes[(i + 1) % nodes.len()]);
    let position = profile::edge_at(nodes, i, t);
    let straight = a.h == Vec2::ZERO && b.h == Vec2::ZERO;
    let h = if straight {
        Vec2::ZERO
    } else {
        let step = 1e-3;
        let ahead = profile::edge_at(nodes, i, (t + step).min(1.0));
        let behind = profile::edge_at(nodes, i, (t - step).max(0.0));
        (ahead - behind) / (2.0 * step) / 3.0 * t.min(1.0 - t)
    };
    nodes.insert(i + 1, Node { p: position, h });
    i + 1
}

/// Edge and parameter of the outline point closest to `p`, with its distance.
pub fn nearest_on_outline(nodes: &[Node], p: Vec2) -> (usize, f32, f32) {
    const SAMPLES: usize = 32;
    let mut best = (0, 0.5, f32::MAX);
    for i in 0..nodes.len() {
        for k in 1..SAMPLES {
            let t = k as f32 / SAMPLES as f32;
            let d = profile::edge_at(nodes, i, t).distance(p);
            if d < best.2 {
                best = (i, t, d);
            }
        }
    }
    best
}

/// Largest thickness and its position, as fractions of the outline's length.
pub fn thickness(outline: &[Vec2]) -> Option<(f32, f32)> {
    let (lo, hi) = outline.iter().fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p.x), b.max(p.x)));
    let chord = hi - lo;
    if outline.len() < 3 || chord <= 1e-6 {
        return None;
    }
    let height_at = |x: f32| {
        let crossings = (0..outline.len()).filter_map(|i| {
            let (a, b) = (outline[i], outline[(i + 1) % outline.len()]);
            ((a.x <= x) != (b.x <= x)).then(|| a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x))
        });
        let (bottom, top) = crossings.fold((f32::MAX, f32::MIN), |(a, b), y| (a.min(y), b.max(y)));
        (top - bottom).max(0.0)
    };
    (1..100)
        .map(|i| i as f32 / 100.0)
        .map(|f| (height_at(lo + chord * f) / chord, f))
        .max_by(|a, b| a.0.total_cmp(&b.0))
}

/// Switch between a corner and a curve that follows the neighbours.
pub fn toggle_corner(nodes: &mut [Node], i: usize) {
    let n = nodes.len();
    nodes[i].h =
        if nodes[i].h == Vec2::ZERO { (nodes[(i + 1) % n].p - nodes[(i + n - 1) % n].p) / 6.0 } else { Vec2::ZERO };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inserted_nodes_barely_change_the_outline() {
        let nodes = Profile::Naca("2412".into()).nodes();
        let before = profile::area(&profile::flatten(&nodes)).abs();
        for edge in 0..nodes.len() {
            let mut edited = nodes.clone();
            assert_eq!(insert_node(&mut edited, edge, 0.5), edge + 1);
            let after = profile::area(&profile::flatten(&edited)).abs();
            assert!((after / before - 1.0).abs() < 0.02, "edge {edge}: {before} {after}");
        }
    }

    #[test]
    fn nearest_edge() {
        let square = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(x, y)| Node::corner(x, y));
        let (edge, t, distance) = nearest_on_outline(&square, Vec2::new(1.1, 0.5));
        assert!(edge == 1 && (t - 0.5).abs() < 0.05 && (distance - 0.1).abs() < 1e-3);
    }

    #[test]
    fn thickness_of_a_known_section() {
        let (t, x) = thickness(&Profile::Naca("0012".into()).outline()).unwrap();
        assert!((t - 0.12).abs() < 0.002 && (x - 0.3).abs() < 0.03, "{t} {x}");
    }

    #[test]
    fn corners_toggle() {
        let mut nodes = Profile::Naca("0012".into()).nodes();
        nodes[2].h = Vec2::ZERO;
        toggle_corner(&mut nodes, 2);
        assert!(nodes[2].h != Vec2::ZERO);
        toggle_corner(&mut nodes, 2);
        assert!(nodes[2].h == Vec2::ZERO);
    }

    #[test]
    fn stations_and_sections_match() {
        let mut wing = WingParams::default();
        wing.add_break();
        wing.add_break();
        for k in 0..4 {
            assert_eq!(station_of(&wing, section_of(&wing, k)), k);
        }
        assert_eq!([0, 1, 2, 3].map(|k| section_of(&wing, k)), [Section::Root, Section::Break(0), Section::Break(1), Section::Tip]);
        let names: Vec<String> = (0..4).map(|k| station_name(&wing, k, Lang::Turkish)).collect();
        assert_eq!(names, ["Kök", "1", "2", "Uç"]);
    }
}
