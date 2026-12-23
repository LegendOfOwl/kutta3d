//! SVG import: every filled subpath becomes an outline.

use crate::profile::{self, Node, Profile};
use crate::scene::{Object, Pose, Shape};
use glam::{Vec2, vec2};
use usvg::tiny_skia_path::{PathSegment, Point};

/// Outlines normalized as one drawing: x spans 0..1 over its width, y points up
/// with the vertical middle at 0 (the .dat convention of the 2D original).
pub fn outlines(data: &[u8]) -> Result<Vec<Vec<Vec2>>, String> {
    let tree = usvg::Tree::from_data(data, &usvg::Options::default(), &usvg::Resolvers::default())
        .map_err(|e| e.to_string())?;
    let (mut filled, mut other) = (vec![], vec![]);
    walk(tree.root(), &mut filled, &mut other);
    // A pure line drawing has nothing filled; take its paths as outlines then.
    let mut out = if filled.is_empty() { other } else { filled };
    if out.is_empty() {
        return Err("SVG has no drawable outlines".into());
    }
    let (lo, hi) = out.iter().flatten().fold((Vec2::MAX, Vec2::MIN), |(a, b), p| (a.min(*p), b.max(*p)));
    let k = 1.0 / (hi.x - lo.x).max(1e-9);
    for p in out.iter_mut().flatten() {
        *p = vec2(p.x - lo.x, (lo.y + hi.y) * 0.5 - p.y) * k;
    }
    Ok(out)
}

fn walk(g: &usvg::Group, filled: &mut Vec<Vec<Vec2>>, other: &mut Vec<Vec<Vec2>>) {
    for n in g.children() {
        match n {
            usvg::Node::Group(g) => walk(g, filled, other),
            usvg::Node::Path(p) if p.is_visible() => {
                let out = if p.fill().is_some() { &mut *filled } else { &mut *other };
                let t = p.abs_transform();
                let map = |mut q: Point| {
                    t.map_point(&mut q);
                    vec2(q.x, q.y)
                };
                let mut cur: Vec<Vec2> = vec![];
                let close = |cur: &mut Vec<Vec2>, out: &mut Vec<Vec<Vec2>>| {
                    let mut c = std::mem::take(cur);
                    c.dedup_by(|a, b| a.distance(*b) < 1e-4);
                    if c.len() > 1 && c[0].distance(c[c.len() - 1]) < 1e-4 {
                        c.pop();
                    }
                    if c.len() >= 3 && profile::area(&c).abs() > 1e-6 {
                        out.push(c);
                    }
                };
                for s in p.data().segments() {
                    match s {
                        PathSegment::MoveTo(a) => {
                            close(&mut cur, out);
                            cur.push(map(a));
                        }
                        PathSegment::LineTo(a) => cur.push(map(a)),
                        PathSegment::QuadTo(a, b) => {
                            let p0 = *cur.last().unwrap_or(&Vec2::ZERO);
                            let (a, b) = (map(a), map(b));
                            let (c1, c2) = (p0 + (a - p0) * (2.0 / 3.0), b + (a - b) * (2.0 / 3.0));
                            cur.extend((1..=16).map(|i| profile::cubic(p0, c1, c2, b, i as f32 / 16.0)));
                        }
                        PathSegment::CubicTo(a, b, c) => {
                            let p0 = *cur.last().unwrap_or(&Vec2::ZERO);
                            let (a, b, c) = (map(a), map(b), map(c));
                            cur.extend((1..=16).map(|i| profile::cubic(p0, a, b, c, i as f32 / 16.0)));
                        }
                        PathSegment::Close => close(&mut cur, out),
                    }
                }
                close(&mut cur, out);
            }
            _ => {}
        }
    }
}

/// One prism per subpath, the drawing 1 unit long and centred on the origin.
/// Each object's own origin is the centre of its outline, so it rotates in place.
pub fn import(data: &[u8], name: &str) -> Result<Vec<Object>, String> {
    let all = outlines(data)?;
    let many = all.len() > 1;
    Ok(all
        .into_iter()
        .enumerate()
        .map(|(i, o)| {
            let (lo, hi) = o.iter().fold((Vec2::MAX, Vec2::MIN), |(a, b), p| (a.min(*p), b.max(*p)));
            let c = (lo + hi) * 0.5;
            let nodes = profile::orient(o).iter().map(|p| Node::corner(p.x - c.x, p.y - c.y)).collect();
            let shape = Shape::Prism { profile: Profile::Custom(nodes), chord: 1.0, width: 0.5, round: 0.3 };
            let label = if many { format!("{name} {}", i + 1) } else { name.to_string() };
            let mut obj = Object::new(&label, shape);
            obj.base = Pose::at((c - vec2(0.5, 0.0)).extend(0.0));
            obj
        })
        .collect())
}
