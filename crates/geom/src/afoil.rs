//! Import of the 2D original's `.afoil` scenes (s-expressions). Each closed
//! outline becomes a prism; its keys carry over. 144 grid cells = 1 chord.

use crate::profile::{self, Node, Profile};
use crate::scene::{Key, Object, Pose, Scene, Shape};
use crate::svg;
use glam::{Vec2, Vec3, vec2};
use std::path::Path;

const CELLS_PER_CHORD: f32 = 144.0;
const WIDTH: f32 = 1.0;

#[derive(Debug)]
enum Sx {
    List(Vec<Sx>),
    Atom(String),
    Str(String),
}

fn parse(src: &str) -> Result<Sx, String> {
    let mut stack: Vec<Vec<Sx>> = vec![vec![]];
    let mut it = src.chars().peekable();
    while let Some(c) = it.next() {
        match c {
            '(' => {
                if stack.len() > 64 {
                    return Err("nesting too deep".into());
                }
                stack.push(vec![]);
            }
            ')' => {
                let l = stack.pop().unwrap();
                stack.last_mut().ok_or("unbalanced ')'")?.push(Sx::List(l));
            }
            ';' => while it.next().is_some_and(|c| c != '\n') {},
            '"' => {
                let mut s = String::new();
                loop {
                    match it.next().ok_or("unterminated string")? {
                        '"' => break,
                        '\\' => s.push(it.next().ok_or("unterminated string")?),
                        c => s.push(c),
                    }
                }
                stack.last_mut().ok_or("unbalanced ')'")?.push(Sx::Str(s));
            }
            c if c.is_whitespace() => {}
            c => {
                let mut s = c.to_string();
                while let Some(&n) = it.peek() {
                    if n.is_whitespace() || "();\"".contains(n) {
                        break;
                    }
                    s.push(n);
                    it.next();
                }
                stack.last_mut().ok_or("unbalanced ')'")?.push(Sx::Atom(s));
            }
        }
    }
    let top = stack.pop().unwrap();
    if !stack.is_empty() {
        return Err("unbalanced '('".into());
    }
    top.into_iter().find(|s| tagged(s).is_some_and(|t| t.0 == "scene")).ok_or_else(|| "no (scene ...) form".into())
}

fn tagged(s: &Sx) -> Option<(&str, &[Sx])> {
    match s {
        Sx::List(l) => match l.first()? {
            Sx::Atom(a) => Some((a, &l[1..])),
            _ => None,
        },
        _ => None,
    }
}

fn nums(v: &[Sx]) -> Result<Vec<f32>, String> {
    v.iter()
        .map(|s| match s {
            Sx::Atom(a) => a.parse::<f32>().ok().filter(|v| v.is_finite()),
            _ => None,
        })
        .map(|v| v.ok_or_else(|| "expected a number".to_string()))
        .collect()
}

fn points(v: &[Sx]) -> Result<Vec<Vec2>, String> {
    v.iter()
        .map(|p| match tagged(p) {
            Some(("point", a)) => match nums(a)?[..] {
                [x, y] => Ok(vec2(x, y)),
                _ => Err("point needs x y".into()),
            },
            _ => Err("expected (point x y)".into()),
        })
        .collect()
}

struct Raw {
    name: String,
    nodes: Vec<Node>,
    /// NACA code, chord and leading edge, while the section is still symbolic.
    naca: Option<(String, f32, Vec2)>,
    pivot: Option<Vec2>,
    keys: Vec<(f32, [f32; 4])>,
    broken: bool,
}

/// A referenced file, looked up beside the scene and in the folders above it
/// (the original resolves paths against the directory it is run from).
fn read(base: &Path, path: &str) -> Result<Vec<u8>, String> {
    let p = Path::new(path);
    let name = p.file_name().map(Path::new).unwrap_or(p);
    base.ancestors()
        .take(3)
        .map(|a| a.join(p))
        .chain([base.join(name)])
        .find_map(|c| std::fs::read(c).ok())
        .ok_or_else(|| format!("cannot read {path}"))
}

fn outline_form(tag: &str, a: &[Sx], base: &Path, raw: &mut Raw) -> Result<(), String> {
    let Some(Sx::Str(s)) = a.first() else { return Err(format!("{tag}: expected a string")) };
    let n = nums(&a[1..])?;
    if n.len() < 3 {
        return Err(format!("{tag}: needs chord leadX leadY"));
    }
    let (chord, lead) = (n[0], vec2(n[1], n[2]));
    let unit: Vec<Vec2> = match tag {
        "naca" => {
            raw.naca = Some((s.clone(), chord, lead));
            if profile::naca(s, 8).is_none() {
                return Err(format!("bad NACA code {s}"));
            }
            raw.nodes = Profile::Naca(s.clone()).nodes();
            raw.nodes.iter_mut().for_each(|q| *q = Node { p: q.p * chord + lead, h: q.h * chord });
            return Ok(());
        }
        "dat" => {
            let text = read(base, s)?;
            profile::parse_dat(&String::from_utf8_lossy(&text)).ok_or("bad .dat file")?
        }
        _ => {
            let mut all = svg::outlines(&read(base, s)?)?;
            let i = n.get(3).map_or(0, |v| *v as usize);
            if i >= all.len() {
                return Err(format!("svg subpath {i} out of range"));
            }
            all.swap_remove(i)
        }
    };
    raw.naca = None;
    raw.nodes = unit.iter().map(|p| Node { p: *p * chord + lead, h: Vec2::ZERO }).collect();
    Ok(())
}

fn object(a: &[Sx], base: &Path) -> Result<Raw, String> {
    let Some(Sx::Str(name)) = a.first() else { return Err("object needs a name".into()) };
    let mut raw = Raw { name: name.clone(), nodes: vec![], naca: None, pivot: None, keys: vec![], broken: false };
    let (mut handles, mut smooth) = (vec![], false);
    for form in &a[1..] {
        let (tag, a) = tagged(form).ok_or_else(|| format!("object {name}: unexpected element"))?;
        match tag {
            "shape" => {
                raw.naca = None;
                raw.nodes = points(a)?.iter().map(|p| Node { p: *p, h: Vec2::ZERO }).collect();
            }
            "naca" | "dat" | "svg" => outline_form(tag, a, base, &mut raw)?,
            "handles" => handles = points(a)?,
            "gaps" => raw.broken |= !a.is_empty(),
            "open" => raw.broken = true,
            "curved" => smooth = true,
            "control" => {}
            "pivot" => match nums(a)?[..] {
                [x, y] => raw.pivot = Some(vec2(x, y)),
                _ => return Err("pivot needs x y".into()),
            },
            "keys" => {
                for k in a {
                    let Some(("key", [t, pose])) = tagged(k) else { return Err("keys: (key t (pose ...))".into()) };
                    let t = nums(std::slice::from_ref(t))?[0];
                    let Some(("pose", p)) = tagged(pose) else { return Err("expected (pose ...)".into()) };
                    let p = nums(p)?;
                    if p.len() < 3 {
                        return Err("pose needs dx dy rot".into());
                    }
                    raw.keys.push((t, [p[0], p[1], p[2], p.get(3).copied().unwrap_or(1.0)]));
                }
                raw.keys.sort_by(|a, b| a.0.total_cmp(&b.0));
            }
            _ => return Err(format!("object {name}: unknown element {tag}")),
        }
    }
    if raw.nodes.len() < 3 {
        return Err(format!("object {name}: missing shape"));
    }
    if !handles.is_empty() || smooth {
        raw.naca = None;
    }
    if handles.len() == raw.nodes.len() {
        raw.nodes.iter_mut().zip(handles).for_each(|(n, h)| n.h = h);
    } else if smooth {
        profile::auto_smooth(&mut raw.nodes, 0.0);
    }
    Ok(raw)
}

/// `base` is the folder that dat/svg paths are relative to.
pub fn import(src: &str, base: &Path) -> Result<Scene, String> {
    let root = parse(src)?;
    let (mut raws, mut loop_len) = (vec![], 0.0);
    for form in tagged(&root).unwrap().1 {
        match tagged(form) {
            Some(("object", a)) => raws.push(object(a, base)?),
            Some(("loop", a)) => loop_len = nums(a)?.first().copied().unwrap_or(0.0),
            _ => return Err("scene: unknown element".into()),
        }
    }
    if raws.is_empty() {
        return Err("scene has no objects".into());
    }
    let (lo, hi) = raws
        .iter()
        .flat_map(|r| &r.nodes)
        .fold((Vec2::MAX, Vec2::MIN), |(a, b), n| (a.min(n.p), b.max(n.p)));
    let centre = (lo + hi) * 0.5;
    let world = |p: Vec2| ((p - centre) / CELLS_PER_CHORD).extend(0.0);
    let objects = raws
        .into_iter()
        .map(|r| {
            let pivot = r.pivot.unwrap_or_else(|| r.nodes.iter().map(|n| n.p).sum::<Vec2>() / r.nodes.len() as f32);
            let (profile, chord, pos) = match &r.naca {
                // A static NACA section can stay symbolic.
                Some((code, chord, lead)) if r.keys.is_empty() && r.pivot.is_none() => {
                    (Profile::Naca(code.clone()), chord / CELLS_PER_CHORD, world(*lead))
                }
                _ => {
                    let local = r
                        .nodes
                        .iter()
                        .map(|n| Node { p: (n.p - pivot) / CELLS_PER_CHORD, h: n.h / CELLS_PER_CHORD })
                        .collect();
                    (Profile::Custom(local), 1.0, world(pivot))
                }
            };
            let mut o = Object::new(&r.name, Shape::Prism { profile, chord, width: WIDTH, round: 0.0 });
            o.base = Pose::at(pos);
            // Broken outlines are not solid in the original either.
            o.visible = !r.broken;
            o.keys = r
                .keys
                .iter()
                .map(|(t, [dx, dy, rot, scale])| Key {
                    t: *t,
                    pose: Pose { pos: pos + Vec3::new(*dx, *dy, 0.0) / CELLS_PER_CHORD, rot: Vec3::new(0.0, 0.0, *rot), scale: *scale },
                    ctl: vec![],
                    smooth: false,
                })
                .collect();
            o
        })
        .collect();
    Ok(Scene { objects, loop_len, ..Default::default() })
}

pub fn load(path: &Path) -> Result<Scene, String> {
    let src = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let mut s = import(&src, path.parent().unwrap_or(Path::new(".")))?;
    s.name = path.file_stem().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    Ok(s)
}
