//! Solid models from CAD programs: STEP files (AP203, AP214, AP242) as triangles. Read are solids and shells of
//! faces with edges, where the assembly puts them, and their colours; not dimensions, sketches or features.
//!
//! The way to triangulate a face follows foxtrot by Matt Keeter (Formlabs, MIT or Apache-2.0), written anew.

mod curve;
mod face;
mod part21;
mod surface;

use crate::mesh::{Material, TriMesh};
use curve::{Frame, direction, point};
use face::{Faces, Triangle};
use glam::{DMat4, DVec3};
use part21::{Entity, File, Value};
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};

const SOLIDS: [&str; 5] = ["MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS", "FACETED_BREP", "SHELL_BASED_SURFACE_MODEL", "FACE_BASED_SURFACE_MODEL"];
const PLACES: [&str; 5] = [
    "SHAPE_REPRESENTATION",
    "ADVANCED_BREP_SHAPE_REPRESENTATION",
    "MANIFOLD_SURFACE_SHAPE_REPRESENTATION",
    "FACETED_BREP_SHAPE_REPRESENTATION",
    "SHAPE_REPRESENTATION_WITH_PARAMETERS",
];
const OTHERS: [&str; 9] = [
    "SHAPE_REPRESENTATION_RELATIONSHIP",
    "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION",
    "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION",
    "SHAPE_DEFINITION_REPRESENTATION",
    "REPRESENTATION_MAP",
    "STYLED_ITEM",
    "OVER_RIDING_STYLED_ITEM",
    "VERTEX_POINT",
    "POLY_LOOP",
];

/// Far more than the flow or the picture can use.
const MOST_TRIANGLES: usize = 6_000_000;

/// What became of the faces.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Count {
    pub faces: usize,
    pub failed: usize,
}

pub fn load(data: &[u8]) -> Result<TriMesh, String> {
    let (mesh, count) = read(data)?;
    // A hole here and there is closed by the grid; half a model is another shape.
    if count.failed * 5 > count.faces { Err(format!("STEP: {} of {} faces not understood", count.failed, count.faces)) } else { Ok(mesh) }
}

pub fn read(data: &[u8]) -> Result<(TriMesh, Count), String> {
    let kinds: Vec<&'static str> = SOLIDS.iter().chain(&PLACES).chain(&OTHERS).copied().collect();
    let f = File::new(data, &kinds)?;
    let placed = placed(&f);
    if placed.is_empty() {
        return Err("STEP: no solids".into());
    }
    let faces = Faces::new(&f, size(&f));
    let angles = angles(&f);
    let colours = colours(&f);
    let mut solids: Vec<u32> = placed.iter().map(|p| p.0).collect();
    solids.sort_unstable();
    solids.dedup();
    let made: HashMap<u32, (Vec<(Material, Vec<Triangle>)>, Count)> = solids.par_iter().map(|id| (*id, solid(&f, &faces, angles.get(id).copied().unwrap_or(1.0), &colours, *id))).collect();
    let mut mesh = TriMesh::default();
    let mut count = Count::default();
    for id in &solids {
        count.faces += made[id].1.faces;
        count.failed += made[id].1.failed;
    }
    for (id, m) in placed {
        let mirrored = m.determinant() < 0.0;
        for (material, triangles) in &made[&id].0 {
            if mesh.tri.len() + triangles.len() > MOST_TRIANGLES {
                return Err("STEP: too many triangles".into());
            }
            let mut part = TriMesh::default();
            for t in triangles {
                let k = part.pos.len() as u32;
                part.pos.extend(t.iter().map(|p| m.transform_point3(*p).as_vec3()));
                part.tri.push(if mirrored { [k, k + 2, k + 1] } else { [k, k + 1, k + 2] });
            }
            mesh.append_in(&part, *material);
        }
    }
    Ok((mesh, count))
}

/// Triangles by colour.
fn solid(f: &File, faces: &Faces, angle: f64, colours: &HashMap<u32, Material>, id: u32) -> (Vec<(Material, Vec<Triangle>)>, Count) {
    let Some(e) = f.get(id) else { return Default::default() };
    let own = colours.get(&id).copied();
    // The hollows of a BREP_WITH_VOIDS are left out: no air gets there.
    let shells = if e.arg(1).id().is_some() { vec![e.arg(1).clone()] } else { e.arg(1).list().to_vec() };
    let mut work: Vec<(u32, bool, Option<Material>)> = vec![];
    for s in &shells {
        let (mut shell, mut turned, mut at) = (f.at(s), false, s.clone());
        if let Some(o) = shell.clone().filter(|o| o.name().starts_with("ORIENTED_")) {
            // ORIENTED_CLOSED_SHELL: name, *, shell, orientation.
            turned = !o.arg(3).is_true();
            at = o.arg(2).clone();
            shell = f.at(&at);
        }
        let Some(shell) = shell else { continue };
        let colour = at.id().and_then(|i| colours.get(&i).copied()).or(own);
        work.extend(shell.arg(1).ids().into_iter().map(|i| (i, turned, colour)));
    }
    let done: Vec<Option<(Material, Vec<Triangle>)>> = work
        .par_iter()
        .map(|(id, turned, colour)| {
            let (face, more) = plain_face(f, *id);
            let mut t = faces.triangles(face, angle)?;
            if *turned != more {
                t.iter_mut().for_each(|t| t.swap(1, 2));
            }
            Some((colours.get(&face).copied().or(*colour).unwrap_or_default(), t))
        })
        .collect();
    let count = Count { faces: done.len(), failed: done.iter().filter(|d| d.is_none()).count() };
    let mut out: Vec<(Material, Vec<Triangle>)> = vec![];
    for (material, t) in done.into_iter().flatten() {
        match out.iter_mut().find(|o| o.0 == material) {
            Some(o) => o.1.extend(t),
            None => out.push((material, t)),
        }
    }
    (out, count)
}

/// The face behind an ORIENTED_FACE, and whether that turns it.
fn plain_face(f: &File, id: u32) -> (u32, bool) {
    match f.get(id) {
        Some(e) if e.name() == "ORIENTED_FACE" => (e.arg(2).id().unwrap_or(id), !e.arg(3).is_true()),
        _ => (id, false),
    }
}

/// Extent of the corners. Zero for a ball, which has one or none.
fn size(f: &File) -> f64 {
    let corners = f.of_kind("VERTEX_POINT").iter().filter_map(|i| point(f, f.get(*i)?.arg(1)));
    let loops = f.of_kind("POLY_LOOP").iter().filter_map(|i| f.get(*i)).flat_map(|e| e.arg(1).list().iter().filter_map(|p| point(f, p)).collect::<Vec<_>>());
    let (lo, hi) = corners.chain(loops).fold((DVec3::MAX, DVec3::MIN), |(a, b), p| (a.min(p), b.max(p)));
    (hi - lo).max_element().max(0.0)
}

/// Radians in the unit of angles of every solid. A file may hold several units, one for the shape and one for its dimensions.
fn angles(f: &File) -> HashMap<u32, f64> {
    let unit = |context: &Value| {
        let units = f.at(context)?.part("GLOBAL_UNIT_ASSIGNED_CONTEXT")?.arg(0).ids();
        let made = units.into_iter().filter_map(|u| f.get(u)).find(|u| u.part("PLANE_ANGLE_UNIT").is_some())?;
        f.at(made.part("CONVERSION_BASED_UNIT")?.arg(1))?.arg(0).number()
    };
    let mut out = HashMap::new();
    for e in PLACES.iter().flat_map(|k| f.of_kind(k)).filter_map(|i| f.get(*i)) {
        let a = unit(e.arg(2)).filter(|a| *a > 0.0).unwrap_or(1.0);
        out.extend(e.arg(1).ids().into_iter().map(|i| (i, a)));
    }
    out
}

// ---- where the parts are ----

fn matrix(f: &Frame) -> DMat4 {
    DMat4::from_cols(f.x.extend(0.0), f.y.extend(0.0), f.z.extend(0.0), f.o.extend(1.0))
}

/// AXIS2_PLACEMENT_3D, or an operator that may also scale and mirror.
fn placement(f: &File, v: &Value) -> Option<DMat4> {
    let e = f.at(v)?;
    if e.name() == "AXIS2_PLACEMENT_3D" {
        return Frame::read(f, v).map(|f| matrix(&f));
    }
    let args = || e.0.iter().flat_map(|r| &r.args);
    let o = args().find_map(|a| point(f, a))?;
    let ways: Vec<DVec3> = args().filter(|a| f.at(a).is_some_and(|e| e.name() == "DIRECTION")).filter_map(|a| direction(f, a)).collect();
    let scale = args().find_map(Value::number).filter(|s| *s > 0.0).unwrap_or(1.0);
    let x = ways.first().copied().unwrap_or(DVec3::X);
    let y = ways.get(1).copied().unwrap_or(DVec3::Y);
    let z = ways.get(2).copied().unwrap_or_else(|| x.cross(y));
    Some(DMat4::from_cols((x * scale).extend(0.0), (y * scale).extend(0.0), (z * scale).extend(0.0), o.extend(1.0)))
}

/// Places that stand for the same thing.
struct Same(HashMap<u32, u32>);

impl Same {
    fn of(&self, mut i: u32) -> u32 {
        while let Some(j) = self.0.get(&i).filter(|j| **j != i) {
            i = *j;
        }
        i
    }

    fn join(&mut self, a: u32, b: u32) {
        let (a, b) = (self.of(a), self.of(b));
        if a != b {
            self.0.insert(a.max(b), a.min(b));
        }
    }
}

/// Every solid as often as it is built in, with its place.
fn placed(f: &File) -> Vec<(u32, DMat4)> {
    let mut same = Same(HashMap::new());
    let mut moves = vec![];
    let ends = |e: &Entity| {
        let r = e.part("REPRESENTATION_RELATIONSHIP").or_else(|| e.part("SHAPE_REPRESENTATION_RELATIONSHIP"))?;
        Some((r.arg(2).id()?, r.arg(3).id()?))
    };
    let mut links: Vec<u32> = [OTHERS[0], OTHERS[1]].iter().flat_map(|k| f.of_kind(k)).copied().collect();
    links.sort_unstable();
    links.dedup();
    for id in links {
        let Some(e) = f.get(id) else { continue };
        let Some((a, b)) = ends(&e) else { continue };
        match e.part("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION") {
            Some(t) => moves.push((id, a, b, t.arg(0).clone())),
            None => same.join(a, b),
        }
    }
    // Which of the two places is the part: the use of it in the assembly tells.
    let definition = |v: &Value| f.at(v)?.arg(2).id();
    let mut shape_of: HashMap<u32, HashSet<u32>> = HashMap::new();
    for id in f.of_kind("SHAPE_DEFINITION_REPRESENTATION") {
        if let Some(e) = f.get(*id)
            && let (Some(d), Some(r)) = (definition(e.arg(0)), e.arg(1).id())
        {
            shape_of.entry(d).or_default().insert(same.of(r));
        }
    }
    let mut part_of: HashMap<u32, u32> = HashMap::new();
    for id in f.of_kind("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") {
        let part = || {
            let e = f.get(*id)?;
            // NEXT_ASSEMBLY_USAGE_OCCURRENCE: id, name, description, assembly, part.
            Some((e.arg(0).id()?, f.get(definition(e.arg(1))?)?.arg(4).id()?))
        };
        part_of.extend(part());
    }
    let mut inner: HashMap<u32, Vec<(u32, DMat4)>> = HashMap::new();
    let mut is_part: HashSet<u32> = HashSet::new();
    for (id, a, b, how) in moves {
        let (a, b) = (same.of(a), same.of(b));
        let Some(e) = f.at(&how) else { continue };
        let to_b = if e.name() == "ITEM_DEFINED_TRANSFORMATION" {
            let (Some(p), Some(q)) = (placement(f, e.arg(2)), placement(f, e.arg(3))) else { continue };
            q * p.inverse()
        } else {
            let Some(m) = placement(f, &how) else { continue };
            m
        };
        let shapes = part_of.get(&id).and_then(|d| shape_of.get(d));
        let turned = shapes.is_some_and(|s| s.contains(&b) && !s.contains(&a));
        let (part, whole, m) = if turned { (b, a, to_b.inverse()) } else { (a, b, to_b) };
        if part != whole && m.is_finite() {
            inner.entry(whole).or_default().push((part, m));
            is_part.insert(part);
        }
    }
    // MAPPED_ITEM: a copy of a whole representation.
    let mut items: HashMap<u32, Vec<u32>> = HashMap::new();
    let mut places: Vec<u32> = PLACES.iter().flat_map(|k| f.of_kind(k)).copied().collect();
    places.sort_unstable();
    places.dedup();
    let solids: HashSet<u32> = SOLIDS.iter().flat_map(|k| f.of_kind(k)).copied().collect();
    let sources: HashSet<u32> = f.of_kind("REPRESENTATION_MAP").iter().filter_map(|i| f.get(*i)?.arg(1).id()).map(|i| same.of(i)).collect();
    for id in &places {
        let Some(e) = f.get(*id) else { continue };
        let here = same.of(*id);
        for i in e.arg(1).ids() {
            if solids.contains(&i) {
                items.entry(here).or_default().push(i);
            } else if !sources.is_empty()
                && let Some(m) = f.get(i).filter(|m| m.name() == "MAPPED_ITEM")
            {
                let copy = || {
                    let map = f.at(m.arg(1))?;
                    Some((same.of(map.arg(1).id()?), placement(f, m.arg(2))? * placement(f, map.arg(0))?.inverse()))
                };
                inner.entry(here).or_default().extend(copy());
            }
        }
    }
    let mut out = vec![];
    let mut seen: HashSet<u32> = HashSet::new();
    let mut roots: Vec<u32> = places.iter().map(|p| same.of(*p)).filter(|p| !is_part.contains(p) && !sources.contains(p)).collect();
    roots.sort_unstable();
    roots.dedup();
    // Assemblies first. Beside them the same solid may stand in lists of its own, for its volume or its dimensions.
    roots.sort_by_key(|r| !inner.contains_key(r));
    let mut todo: Vec<(u32, DMat4, usize)> = roots.into_iter().rev().map(|r| (r, DMat4::IDENTITY, 0)).collect();
    while let Some((at, m, depth)) = todo.pop() {
        let alone = depth == 0 && !inner.contains_key(&at);
        out.extend(items.get(&at).into_iter().flatten().filter(|i| !alone || seen.insert(**i)).map(|i| (*i, m)));
        seen.extend(items.get(&at).into_iter().flatten());
        // Deeper than any assembly: it holds itself.
        if depth < 32 && out.len() + todo.len() < 200_000 {
            todo.extend(inner.get(&at).into_iter().flatten().map(|(p, n)| (*p, m * *n, depth + 1)));
        }
    }
    if out.is_empty() {
        let mut all: Vec<u32> = solids.into_iter().collect();
        all.sort_unstable();
        out = all.into_iter().map(|i| (i, DMat4::IDENTITY)).collect();
    }
    out
}

// ---- colours ----

fn colours(f: &File) -> HashMap<u32, Material> {
    let mut out = HashMap::new();
    for kind in ["STYLED_ITEM", "OVER_RIDING_STYLED_ITEM"] {
        for id in f.of_kind(kind) {
            // Name, styles, item.
            let Some(e) = f.get(*id) else { continue };
            let Some(s) = e.part("STYLED_ITEM").or(e.0.first()) else { continue };
            if let (Some(item), Some(color)) = (s.arg(2).id(), colour(f, s.arg(1), 0)) {
                out.insert(item, Material { color, ..Default::default() });
            }
        }
    }
    out
}

/// The first colour of a surface behind a style.
fn colour(f: &File, v: &Value, depth: usize) -> Option<[f32; 3]> {
    if depth > 12 {
        return None;
    }
    match v {
        Value::List(l) => l.iter().find_map(|v| colour(f, v, depth + 1)),
        Value::Ref(id) => {
            let e = f.get(*id)?;
            match e.name() {
                "COLOUR_RGB" => {
                    let c = [1, 2, 3].map(|i| e.arg(i).number());
                    Some([c[0]?, c[1]?, c[2]?].map(|c| c.clamp(0.0, 1.0) as f32))
                }
                "DRAUGHTING_PRE_DEFINED_COLOUR" => {
                    let Value::Word(name) = e.arg(0) else { return None };
                    let named = [
                        ("red", [1.0, 0.0, 0.0]),
                        ("green", [0.0, 1.0, 0.0]),
                        ("blue", [0.0, 0.0, 1.0]),
                        ("yellow", [1.0, 1.0, 0.0]),
                        ("magenta", [1.0, 0.0, 1.0]),
                        ("cyan", [0.0, 1.0, 1.0]),
                        ("black", [0.0; 3]),
                        ("white", [1.0; 3]),
                    ];
                    named.iter().find(|n| n.0 == name).map(|n| n.1)
                }
                "CURVE_STYLE" | "POINT_STYLE" => None,
                _ => e.0.iter().flat_map(|r| &r.args).find_map(|v| colour(f, v, depth + 1)),
            }
        }
        _ => None,
    }
}
