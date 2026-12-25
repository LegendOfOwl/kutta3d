//! Triangle meshes in the simpler file formats: STL, PLY, OFF and 3MF.

use crate::mesh::{Material, TriMesh};
use glam::{Mat4, Vec3, vec3};
use std::{collections::HashMap, io::Read};

/// Fan of a face with any number of corners.
fn fan(m: &mut TriMesh, corners: &[u32]) {
    for w in corners.windows(2).skip(1) {
        m.tri.push([corners[0], w[0], w[1]]);
    }
}

// ---- STL ----

pub fn stl(b: &[u8]) -> Result<TriMesh, String> {
    let mut m = TriMesh::default();
    let mut push = |v: [Vec3; 3]| {
        let k = m.pos.len() as u32;
        m.pos.extend(v);
        m.tri.push([k, k + 1, k + 2]);
    };
    let count = b.get(80..84).map(|c| u32::from_le_bytes(c.try_into().unwrap()) as usize);
    let room = b.len().saturating_sub(84) / 50;
    // Some binary files also begin with "solid", so trust the size, not the tag.
    let mut binary = count.filter(|n| *n > 0 && *n <= room);
    if binary.is_none() {
        // The name of a part may be in any encoding.
        let text = String::from_utf8_lossy(b);
        let v: Vec<Vec3> = text
            .lines()
            .filter_map(|l| {
                let l = l.trim();
                let numbers = l.get(..6).filter(|w| w.eq_ignore_ascii_case("vertex")).and_then(|_| l.get(6..))?;
                let c: Vec<f32> = numbers.split_whitespace().filter_map(|t| t.parse().ok()).collect();
                (c.len() == 3).then(|| vec3(c[0], c[1], c[2]))
            })
            .collect();
        v.chunks_exact(3).for_each(|c| push([c[0], c[1], c[2]]));
        if !v.is_empty() {
            return Ok(m);
        }
        // Written without its count, which some programs leave at zero or at the highest number.
        binary = (count.is_some_and(|n| n == 0 || n == u32::MAX as usize) && room > 0 && (b.len() - 84).is_multiple_of(50)).then_some(room);
    }
    let Some(n) = binary else {
        let empty = b.get(..5).is_some_and(|w| w.eq_ignore_ascii_case(b"solid"));
        return if empty { Ok(m) } else { Err("not a valid STL file".into()) };
    };
    for t in b[84..].chunks_exact(50).take(n) {
        let f = |i: usize| f32::from_le_bytes(t[i..i + 4].try_into().unwrap());
        push([0, 1, 2].map(|k| vec3(f(12 + k * 12), f(16 + k * 12), f(20 + k * 12))));
    }
    Ok(m)
}

// ---- OFF ----

pub fn off(b: &[u8]) -> Result<TriMesh, String> {
    let text = String::from_utf8_lossy(b);
    let mut lines = text.lines().map(|l| l.split('#').next().unwrap_or_default().trim()).filter(|l| !l.is_empty());
    let bad = || "not an OFF file".to_string();
    let first = lines.next().ok_or_else(bad)?;
    let (head, rest) = first.split_at(first.find("OFF").ok_or_else(bad)? + 3);
    if head.contains("4") || rest.contains("BINARY") {
        return Err(bad());
    }
    let counts = if rest.trim().is_empty() { lines.next().ok_or_else(bad)? } else { rest };
    let n: Vec<usize> = counts.split_whitespace().filter_map(|w| w.parse().ok()).collect();
    let &[points, faces, ..] = n.as_slice() else { return Err(bad()) };
    let mut m = TriMesh::default();
    for l in lines.by_ref().take(points) {
        let c: Vec<f32> = l.split_whitespace().take(3).filter_map(|w| w.parse().ok()).collect();
        m.pos.push(vec3(*c.first().ok_or_else(bad)?, *c.get(1).ok_or_else(bad)?, *c.get(2).ok_or_else(bad)?));
    }
    for l in lines.take(faces) {
        let mut w = l.split_whitespace().map_while(|w| w.parse::<u32>().ok());
        let n = w.next().ok_or_else(bad)? as usize;
        let c: Vec<u32> = w.take(n).collect();
        fan(&mut m, &c);
    }
    Ok(m)
}

// ---- PLY ----

#[derive(Clone, Copy, PartialEq)]
enum Order {
    Text,
    Little,
    Big,
}

struct Property {
    name: String,
    kind: String,
    /// Type of the length of a list.
    list: Option<String>,
}

/// The numbers of a PLY file one after the other.
struct Numbers<'a> {
    data: &'a [u8],
    at: usize,
    order: Order,
}

impl Numbers<'_> {
    fn next(&mut self, kind: &str) -> Option<f64> {
        if self.order == Order::Text {
            let d = &self.data[self.at..];
            let start = d.iter().position(|c| !c.is_ascii_whitespace())?;
            let len = d[start..].iter().position(u8::is_ascii_whitespace).unwrap_or(d.len() - start);
            self.at += start + len;
            return std::str::from_utf8(&d[start..start + len]).ok()?.parse().ok();
        }
        let size = match kind {
            "char" | "int8" | "uchar" | "uint8" => 1,
            "short" | "int16" | "ushort" | "uint16" => 2,
            "int" | "int32" | "uint" | "uint32" | "float" | "float32" => 4,
            "double" | "float64" => 8,
            _ => return None,
        };
        let mut b = [0u8; 8];
        b[..size].copy_from_slice(self.data.get(self.at..self.at + size)?);
        self.at += size;
        if self.order == Order::Big {
            b[..size].reverse();
        }
        let whole = u64::from_le_bytes(b);
        Some(match kind {
            "char" | "int8" => whole as u8 as i8 as f64,
            "short" | "int16" => whole as u16 as i16 as f64,
            "int" | "int32" => whole as u32 as i32 as f64,
            "float" | "float32" => f32::from_bits(whole as u32) as f64,
            "double" | "float64" => f64::from_bits(whole),
            _ => whole as f64,
        })
    }
}

pub fn ply(b: &[u8]) -> Result<TriMesh, String> {
    let bad = || "not a PLY file".to_string();
    let mark = b"end_header";
    let end = b.windows(mark.len()).take(100_000).position(|w| w == mark).ok_or_else(bad)? + mark.len();
    let body = end + b[end..].iter().position(|c| *c == b'\n').ok_or_else(bad)? + 1;
    let head = String::from_utf8_lossy(&b[..end]);
    let mut order = None;
    let mut elements: Vec<(String, usize, Vec<Property>)> = vec![];
    for (i, l) in head.lines().enumerate() {
        let w: Vec<&str> = l.split_whitespace().collect();
        match w.as_slice() {
            ["ply"] if i == 0 => {}
            _ if i == 0 => return Err(bad()),
            ["format", f, ..] => {
                order = match *f {
                    "ascii" => Some(Order::Text),
                    "binary_little_endian" => Some(Order::Little),
                    "binary_big_endian" => Some(Order::Big),
                    _ => None,
                }
            }
            ["element", name, n] => elements.push((name.to_string(), n.parse().map_err(|_| bad())?, vec![])),
            ["property", "list", n, kind, name] => {
                elements.last_mut().ok_or_else(bad)?.2.push(Property { name: name.to_string(), kind: kind.to_string(), list: Some(n.to_string()) });
            }
            ["property", kind, name] => elements.last_mut().ok_or_else(bad)?.2.push(Property { name: name.to_string(), kind: kind.to_string(), list: None }),
            _ => {}
        }
    }
    let mut n = Numbers { data: b, at: body, order: order.ok_or_else(bad)? };
    let mut m = TriMesh::default();
    let mut corners = vec![];
    for (name, count, properties) in &elements {
        if properties.is_empty() {
            continue;
        }
        for _ in 0..*count {
            let mut p = Vec3::ZERO;
            for q in properties {
                if let Some(length) = &q.list {
                    let k = n.next(length).ok_or_else(bad)? as usize;
                    corners.clear();
                    for _ in 0..k {
                        corners.push(n.next(&q.kind).ok_or_else(bad)? as u32);
                    }
                    if name == "face" && q.name.starts_with("vertex_ind") {
                        fan(&mut m, &corners);
                    }
                } else {
                    let v = n.next(&q.kind).ok_or_else(bad)? as f32;
                    if let Some(k) = ["x", "y", "z"].iter().position(|a| *a == q.name) {
                        p[k] = v;
                    }
                }
            }
            if name == "vertex" {
                m.pos.push(p);
            }
        }
    }
    Ok(m)
}

// ---- 3MF ----

/// No model needs more; a small file that claims it is broken or malicious.
const MOST_UNPACKED: u64 = 1 << 30;

/// Files in a ZIP archive whose names end in `ending`.
fn unzip(b: &[u8], ending: &str) -> Option<HashMap<String, Vec<u8>>> {
    let u16_at = |i: usize| Some(u16::from_le_bytes(b.get(i..i + 2)?.try_into().ok()?) as usize);
    let u32_at = |i: usize| Some(u32::from_le_bytes(b.get(i..i + 4)?.try_into().ok()?) as usize);
    // The directory stands at the end, before a comment of at most 64 kB.
    let last = b.len().checked_sub(22)?;
    let end = (last.saturating_sub(65_536)..=last).rev().find(|i| b[*i..].starts_with(b"PK\x05\x06"))?;
    let (count, mut at) = (u16_at(end + 10)?, u32_at(end + 16)?);
    let mut out = HashMap::new();
    let mut left = MOST_UNPACKED;
    for _ in 0..count {
        if !b.get(at..)?.starts_with(b"PK\x01\x02") {
            return None;
        }
        let (method, packed) = (u16_at(at + 10)?, u32_at(at + 20)?);
        let (name, extra, comment, place) = (u16_at(at + 28)?, u16_at(at + 30)?, u16_at(at + 32)?, u32_at(at + 42)?);
        let path = String::from_utf8_lossy(b.get(at + 46..at + 46 + name)?).to_string();
        at += 46 + name + extra + comment;
        if !path.to_ascii_lowercase().ends_with(ending) {
            continue;
        }
        let start = place + 30 + u16_at(place + 26)? + u16_at(place + 28)?;
        let data = b.get(start..start + packed)?;
        let mut file = vec![];
        match method {
            0 => file = data.to_vec(),
            8 => {
                flate2::read::DeflateDecoder::new(data).take(left).read_to_end(&mut file).ok()?;
            }
            _ => return None,
        }
        left = left.checked_sub(file.len() as u64).filter(|l| *l > 0)?;
        out.insert(path.trim_start_matches('/').to_string(), file);
    }
    Some(out)
}

pub fn three_mf(b: &[u8]) -> Result<TriMesh, String> {
    let bad = || "not a 3MF file".to_string();
    let files = unzip(b, ".model").ok_or_else(bad)?;
    let texts: HashMap<&str, String> = files.iter().map(|(n, f)| (n.as_str(), String::from_utf8_lossy(f).into_owned())).collect();
    let options = || roxmltree::ParsingOptions { nodes_limit: 50_000_000, ..Default::default() };
    let documents: HashMap<&str, roxmltree::Document> =
        texts.iter().map(|(n, t)| Ok((*n, roxmltree::Document::parse_with_options(t, options()).map_err(|_| bad())?))).collect::<Result<_, String>>()?;
    let model = Package { documents };
    let mut out = TriMesh::default();
    // The one with something to build is the main one.
    for (name, d) in &model.documents {
        for i in d.root_element().children().filter(|n| n.has_tag_name("build")).flat_map(|b| b.children()).filter(|n| n.has_tag_name("item")) {
            model.add(name, &i, Mat4::IDENTITY, 0, &mut out).ok_or_else(bad)?;
        }
        // Sorted out by size: far above what is of use here.
        if out.tri.len() > 20_000_000 {
            return Err(bad());
        }
    }
    Ok(out)
}

struct Package<'a> {
    documents: HashMap<&'a str, roxmltree::Document<'a>>,
}

impl Package<'_> {
    /// What an `item` or a `component` refers to.
    fn add(&self, file: &str, use_: &roxmltree::Node, outer: Mat4, depth: usize, out: &mut TriMesh) -> Option<()> {
        if depth > 16 {
            return None;
        }
        let file = use_.attributes().find(|a| a.name() == "path").map_or(file, |a| a.value().trim_start_matches('/'));
        let m = outer * use_.attribute("transform").map_or(Some(Mat4::IDENTITY), transform)?;
        let id = use_.attribute("objectid")?;
        let root = self.documents.get(file)?.root_element();
        let resources = root.children().find(|n| n.has_tag_name("resources"))?;
        let object = resources.children().find(|n| n.has_tag_name("object") && n.attribute("id") == Some(id))?;
        // A lattice support or a hidden helper is not part of the shape.
        if object.attribute("type").is_some_and(|t| t != "model" && t != "solidsupport" && t != "surface") {
            return Some(());
        }
        for c in object.children() {
            if c.has_tag_name("components") {
                for c in c.children().filter(|n| n.has_tag_name("component")) {
                    self.add(file, &c, m, depth + 1, out)?;
                }
            } else if c.has_tag_name("mesh") {
                let colour = |set: Option<&str>, index: Option<&str>| {
                    let set = resources.children().find(|n| n.is_element() && n.attribute("id") == set && set.is_some())?;
                    let c = set.children().filter(roxmltree::Node::is_element).nth(index?.parse().ok()?)?;
                    hex(c.attribute("displaycolor").or_else(|| c.attribute("color"))?)
                };
                let set = object.attribute("pid");
                let own = colour(set, object.attribute("pindex"));
                let list = |name: &'static str| c.children().filter(move |n| n.has_tag_name(name)).flat_map(|n| n.children()).filter(roxmltree::Node::is_element);
                let number = |n: &roxmltree::Node, a: &str| n.attribute(a)?.trim().parse::<f32>().ok();
                let pos: Vec<Vec3> = list("vertices").map(|v| Some(vec3(number(&v, "x")?, number(&v, "y")?, number(&v, "z")?))).collect::<Option<_>>()?;
                let mut parts: Vec<(Option<[f32; 3]>, Vec<[u32; 3]>)> = vec![];
                // The last look-up again and again: neighbours are of one colour.
                let mut known: Option<((Option<String>, Option<String>), Option<[f32; 3]>)> = None;
                for t in list("triangles") {
                    let i = |a: &str| t.attribute(a)?.parse::<u32>().ok();
                    let v = [i("v1")?, i("v2")?, i("v3")?];
                    let key = (t.attribute("pid").map(str::to_string), t.attribute("p1").map(str::to_string));
                    let color = match &known {
                        _ if key.1.is_none() => own,
                        Some((k, c)) if *k == key => *c,
                        _ => {
                            let c = colour(t.attribute("pid").or(set), t.attribute("p1")).or(own);
                            known = Some((key, c));
                            c
                        }
                    };
                    match parts.iter_mut().find(|p| p.0 == color) {
                        Some(p) => p.1.push(v),
                        None => parts.push((color, vec![v])),
                    }
                }
                for (color, mut tri) in parts {
                    if m.determinant() < 0.0 {
                        tri.iter_mut().for_each(|t| t.swap(1, 2));
                    }
                    if tri.iter().flatten().any(|i| *i as usize >= pos.len()) {
                        return None;
                    }
                    let material = color.map_or_else(Material::default, |color| Material { color, ..Default::default() });
                    out.append_in(&TriMesh { pos: pos.iter().map(|p| m.transform_point3(*p)).collect(), tri, ..Default::default() }, material);
                }
            }
        }
        Some(())
    }
}

/// Twelve numbers, row by row, for points written as rows.
fn transform(s: &str) -> Option<Mat4> {
    let n: Vec<f32> = s.split_whitespace().map(|w| w.parse().ok()).collect::<Option<_>>()?;
    let row = |i: usize| Some(vec3(*n.get(i)?, *n.get(i + 1)?, *n.get(i + 2)?));
    Some(Mat4::from_cols(row(0)?.extend(0.0), row(3)?.extend(0.0), row(6)?.extend(0.0), row(9)?.extend(1.0)))
}

/// `#RRGGBB`, perhaps with an opacity behind it.
fn hex(s: &str) -> Option<[f32; 3]> {
    let v = |i: usize| Some(u8::from_str_radix(s.get(i..i + 2)?, 16).ok()? as f32 / 255.0);
    Some([v(1)?, v(3)?, v(5)?])
}

#[cfg(test)]
mod tests {
    use super::*;

    const FACET: &str = "facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n";

    #[test]
    fn stl_of_every_kind() {
        assert_eq!(stl(format!("solid x\n{FACET}endsolid").as_bytes()).unwrap().tri.len(), 1);
        assert_eq!(stl(format!("SOLID X\n{}ENDSOLID", FACET.to_uppercase()).as_bytes()).unwrap().tri.len(), 1);
        // "solid Parça1" as a Turkish Windows writes it, which is not UTF-8.
        let turkish = [b"solid Par\xe7a1\r\n", FACET.repeat(3).as_bytes()].concat();
        assert_eq!(stl(&turkish).unwrap().tri.len(), 3);
        let mut b = vec![0u8; 84 + 50];
        b[..5].copy_from_slice(b"solid");
        b[84 + 12..84 + 16].copy_from_slice(&2.0f32.to_le_bytes());
        for count in [1, 0, u32::MAX] {
            b[80..84].copy_from_slice(&count.to_le_bytes());
            assert_eq!(stl(&b).unwrap().pos[0].x, 2.0, "{count}");
        }
        assert!(stl(b"\x01\x02 nothing").is_err() && stl(b"solid x\nendsolid").unwrap().tri.is_empty());
    }

    #[test]
    fn off_and_ply() {
        let m = off(b"OFF\n# a square\n4 1 0\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n4 0 1 2 3 255 0 0\n").unwrap();
        assert_eq!((m.pos.len(), m.tri), (4, vec![[0, 1, 2], [0, 2, 3]]));
        assert!(off(b"4OFF\n1 1 1").is_err() && off(b"OFF\n3 1 0\n0 0 0").is_ok_and(|m| m.tri.is_empty()));
        let head = |f: &str| format!("ply\nformat {f} 1.0\ncomment x\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n");
        let text = head("ascii") + "0 0 0 9\n1 0 0 9\n0 2.5 0 9\n3 0 1 2\n";
        let mut little = head("binary_little_endian").into_bytes();
        let mut big = head("binary_big_endian").into_bytes();
        for p in [[0.0f32, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 2.5, 0.0]] {
            p.iter().for_each(|v| {
                little.extend(v.to_le_bytes());
                big.extend(v.to_be_bytes());
            });
            little.push(9);
            big.push(9);
        }
        little.push(3);
        big.push(3);
        (0..3i32).for_each(|i| {
            little.extend(i.to_le_bytes());
            big.extend(i.to_be_bytes());
        });
        for b in [text.as_bytes(), &little, &big] {
            let m = ply(b).unwrap();
            assert_eq!((m.pos[2].y, m.tri), (2.5, vec![[0, 1, 2]]));
        }
        assert!(ply(&little[..little.len() - 1]).is_err() && ply(b"ply\n").is_err());
    }

    /// An archive with one file in it, stored or packed.
    fn zip(name: &str, text: &str, pack: bool) -> Vec<u8> {
        use std::io::Write;
        let data = if pack {
            let mut e = flate2::write::DeflateEncoder::new(vec![], flate2::Compression::default());
            e.write_all(text.as_bytes()).unwrap();
            e.finish().unwrap()
        } else {
            text.as_bytes().to_vec()
        };
        let method = if pack { 8u16 } else { 0 };
        let sizes = [0u32.to_le_bytes(), (data.len() as u32).to_le_bytes(), (text.len() as u32).to_le_bytes()].concat();
        let names = [(name.len() as u16).to_le_bytes(), 0u16.to_le_bytes()].concat();
        let mut out = [&b"PK\x03\x04\x14\0\0\0"[..], &method.to_le_bytes(), &[0; 4], &sizes, &names, name.as_bytes(), &data].concat();
        let at = out.len() as u32;
        out.extend([&b"PK\x01\x02\x14\0\x14\0\0\0"[..], &method.to_le_bytes(), &[0; 4], &sizes, &names, &[0; 14], name.as_bytes()].concat());
        let size = out.len() as u32 - at;
        out.extend([&b"PK\x05\x06\0\0\0\0\x01\0\x01\0"[..], &size.to_le_bytes(), &at.to_le_bytes(), &[0; 2]].concat());
        out
    }

    #[test]
    fn three_mf_with_parts_and_colours() {
        let text = r##"<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>
            <basematerials id="5"><base name="a" displaycolor="#FF0000"/><base name="b" displaycolor="#0000FFFF"/></basematerials>
            <object id="1" type="model" pid="5" pindex="0"><mesh><vertices><vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0"/><vertex x="0" y="0" z="1"/></vertices>
            <triangles><triangle v1="0" v2="2" v3="1"/><triangle v1="0" v2="1" v3="3" pid="5" p1="1"/><triangle v1="1" v2="2" v3="3"/><triangle v1="0" v2="3" v3="2"/></triangles></mesh></object>
            <object id="2" type="model"><components><component objectid="1"/><component objectid="1" transform="1 0 0 0 1 0 0 0 1 10 0 0"/></components></object>
            </resources><build><item objectid="2" transform="2 0 0 0 2 0 0 0 2 0 0 5"/></build></model>"##;
        for pack in [false, true] {
            let m = three_mf(&zip("3D/3dmodel.model", text, pack)).unwrap();
            assert_eq!((m.tri.len(), m.materials.len()), (8, 2));
            assert_eq!(m.bounds(), (vec3(0.0, 0.0, 5.0), vec3(22.0, 2.0, 7.0)));
            assert!((m.volume() - 2.0 * 8.0 / 6.0).abs() < 1e-3 && m.open_edge_fraction() < 1e-6);
        }
        assert!(three_mf(b"PK nothing").is_err() && three_mf(&zip("3D/3dmodel.model", "<model", true)).is_err());
    }
}
