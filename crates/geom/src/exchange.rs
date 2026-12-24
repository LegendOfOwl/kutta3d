//! Wing geometry for other programs: a plain table, and the XML in which XFLR5 describes a plane.
//!
//! What the numbers of that XML mean is taken from its published guidelines, the names of the fields from files
//! that we wrote for it ourselves. A panel is given by its length along the wing, so `y_position` is measured on the
//! wing laid flat; the leading edge offset is the one before twisting; twist turns a section about its quarter
//! point; a dihedral belongs to the panel from its section outward.

use crate::profile::{self, Profile};
use crate::scene::{Object, Pose, Shape};
use crate::wing::{Break, MAX_BREAKS, MIN_PANEL, WingParams};
use glam::{Vec3, vec3};
use std::fmt::Write;

/// Steepest panel; a steeper one at the tip becomes a winglet.
const STEEPEST: f32 = 45.0;

/// One line of the table. Lengths in metres.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    pub y: f32,
    pub chord: f32,
    pub offset: f32,
    /// Of the panel from here outward.
    pub dihedral_deg: f32,
    pub twist_deg: f32,
    pub section: Profile,
    /// None at the end of a winglet.
    pub station: Option<usize>,
}

/// Root, breaks, tip and, where there is one, the end of the winglet. `metres` is the length of one unit.
pub fn rows(p: &WingParams, metres: f32) -> Vec<Row> {
    let semi = if p.both_sides { 0.5 * p.span } else { p.span } * metres;
    let last = p.breaks.len() + 1;
    let tip = p.tip.as_ref().unwrap_or(&p.root);
    let mut out: Vec<Row> = vec![];
    let (mut y, mut quarter, mut before) = (0.0, 0.0, 0.0);
    for k in 0..=last {
        let (at, chord, twist_deg, section) = match k {
            0 => (0.0, 1.0, 0.0, p.root.clone()),
            k if k == last => (1.0, p.taper, p.twist_deg, tip.clone()),
            k => {
                let b = &p.breaks[k - 1];
                (b.at, b.chord, b.twist_deg, p.section_of_break(k - 1))
            }
        };
        if k > 0 {
            let [sweep, dihedral] = p.angles(k - 1).map(|a| a.to_radians());
            let run = (at - before) * semi;
            y += run / dihedral.cos();
            quarter += run * sweep.tan();
        }
        before = at;
        let chord = chord * p.chord * metres;
        let offset = quarter + 0.25 * (p.chord * metres - chord);
        let dihedral_deg = if k < last { p.angles(k)[1] } else { 0.0 };
        out.push(Row { y, chord, offset, dihedral_deg, twist_deg, section, station: Some(k) });
    }
    if p.winglet > 0.0 {
        // As one straight panel; the bend into it is left to the other program.
        let (h, end) = (p.winglet * metres, out.last_mut().expect("a wing has stations"));
        end.dihedral_deg = p.winglet_cant_deg;
        let chord = 0.45 * end.chord;
        let offset = end.offset + h * p.angles(last - 1)[0].max(35.0).to_radians().tan() + 0.25 * (end.chord - chord);
        let row = Row { y: end.y + h, chord, offset, dihedral_deg: 0.0, station: None, ..end.clone() };
        out.push(row);
    }
    out
}

/// A name for the section of every row. The same section has the same name.
pub fn section_names(rows: &[Row], own: &str) -> Vec<String> {
    let mut names: Vec<String> = vec![];
    for (i, r) in rows.iter().enumerate() {
        let known = rows[..i].iter().position(|q| q.section == r.section).map(|k| names[k].clone());
        names.push(known.unwrap_or_else(|| match &r.section {
            Profile::Naca(code) => format!("NACA {code}"),
            Profile::Custom(_) => format!("{own} {}", i + 1),
        }));
    }
    names
}

/// The table as CSV, with a point as decimal separator.
pub fn to_csv(name: &str, p: &WingParams, metres: f32) -> String {
    let (rows, pf) = (rows(p, metres), crate::wing::planform(p));
    let area = pf.area * metres * metres;
    let mut out = format!(
        "# Kutta 3D, geometry of the wing {}, {}\n\
         # Lengths in metres. y runs along the wing from the root, offset is the leading edge behind that of the root before twisting\n\
         # Dihedral belongs to the panel from its row outward, twist turns about the quarter chord\n\
         # Projected area {area:.6} m2, span {:.5} m, aspect ratio {:.3}, mean aerodynamic chord {:.5} m, mean quarter-chord sweep {:.2} deg\n\
         station,y_m,chord_m,offset_m,dihedral_deg,twist_deg,section\n",
        name.replace(['\n', '\r'], " "),
        if p.both_sides { "right half, the left one is its mirror image" } else { "one side" },
        pf.span * metres, pf.span * pf.span / pf.area, pf.mac * metres, pf.sweep_deg,
    );
    let last = p.breaks.len() + 1;
    for (r, section) in rows.iter().zip(section_names(&rows, "own section")) {
        let station = match r.station {
            Some(0) => "root".to_string(),
            Some(k) if k == last => "tip".into(),
            Some(k) => k.to_string(),
            None => "winglet".into(),
        };
        let _ = writeln!(out, "{station},{:.6},{:.6},{:.6},{:.4},{:.4},{section}", r.y, r.chord, r.offset, r.dihedral_deg, r.twist_deg);
    }
    out
}

fn escaped(text: &str) -> String {
    text.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;")
}

/// The wing as the main wing of a plane. `sections` are the names of `section_names`, under which XFLR5 has to
/// know the outlines already.
pub fn to_xml(name: &str, p: &WingParams, metres: f32, sections: &[String]) -> String {
    let (name, rows) = (escaped(name), rows(p, metres));
    let length = rows[rows.len() - 1].y;
    let mut out = format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!DOCTYPE explane>\n<explane version=\"1.0\">\n\
         <Units>\n<length_unit_to_meter>1</length_unit_to_meter>\n<mass_unit_to_kg>1</mass_unit_to_kg>\n</Units>\n\
         <Plane>\n<Name>{name}</Name>\n<Description></Description>\n<has_body>false</has_body>\n\
         <wing>\n<name>{name}</name>\n<Type>MAINWING</Type>\n<Position>0,0,0</Position>\n<Tilt_angle>0</Tilt_angle>\n\
         <Symetric>true</Symetric>\n<isFin>false</isFin>\n<isDoubleFin>false</isDoubleFin>\n<isSymFin>false</isSymFin>\n<Sections>\n"
    );
    for (i, (r, section)) in rows.iter().zip(sections).enumerate() {
        let share = rows.get(i + 1).map_or(0.0, |n| (n.y - r.y) / length);
        let strips = (24.0 * share).round().max(3.0);
        let spacing = if i + 2 >= rows.len() { "-SINE" } else { "UNIFORM" };
        let section = escaped(section);
        let _ = writeln!(
            out,
            "<Section>\n<y_position>{:.6}</y_position>\n<Chord>{:.6}</Chord>\n<xOffset>{:.6}</xOffset>\n<Dihedral>{:.4}</Dihedral>\n<Twist>{:.4}</Twist>\n\
             <x_number_of_panels>13</x_number_of_panels>\n<x_panel_distribution>COSINE</x_panel_distribution>\n\
             <y_number_of_panels>{strips}</y_number_of_panels>\n<y_panel_distribution>{spacing}</y_panel_distribution>\n\
             <Left_Side_FoilName>{section}</Left_Side_FoilName>\n<Right_Side_FoilName>{section}</Right_Side_FoilName>\n</Section>",
            r.y, r.chord, r.offset, r.dihedral_deg, r.twist_deg
        );
    }
    out + "</Sections>\n</wing>\n</Plane>\n</explane>\n"
}

/// What a plane file holds, scaled so that the root chord of its main wing is one unit.
#[derive(Debug)]
pub struct Plane {
    pub name: String,
    pub objects: Vec<Object>,
    /// Metres per unit.
    pub metres: f32,
    /// Breaks left out because a wing takes no more than `MAX_BREAKS`, or no shorter panels.
    pub dropped: usize,
}

/// Contents of every element with this name, whatever its capitals. The format needs no attributes.
fn elements<'a>(xml: &'a str, name: &str) -> Vec<&'a str> {
    let tag = |at: usize, open: &str| {
        let rest = xml[at..].strip_prefix(open)?;
        let found = rest.get(..name.len())?;
        let end = rest[name.len()..].find('>')?;
        let blank = rest[name.len()..][..end].chars().next().is_none_or(char::is_whitespace);
        (found.eq_ignore_ascii_case(name) && blank).then_some(at + open.len() + name.len() + end + 1)
    };
    let mut out = vec![];
    let mut start = None;
    for (at, _) in xml.match_indices('<') {
        match start {
            None => start = tag(at, "<"),
            Some(from) if tag(at, "</").is_some() => {
                out.push(&xml[from..at]);
                start = None;
            }
            _ => {}
        }
    }
    out
}

fn text(xml: &str, name: &str) -> String {
    let raw = elements(xml, name).first().map_or("", |s| s.trim());
    raw.replace("&lt;", "<").replace("&gt;", ">").replace("&quot;", "\"").replace("&apos;", "'").replace("&amp;", "&")
}

fn number(xml: &str, name: &str) -> Result<f32, String> {
    text(xml, name).parse().ok().filter(|v: &f32| v.is_finite()).ok_or_else(|| format!("plane: no number in {name}"))
}

/// Read a plane. `section` finds an outline by its name. Errors that a user can mend begin with "plane: ".
pub fn from_xml(xml: &str, section: &dyn Fn(&str) -> Option<Profile>) -> Result<Plane, String> {
    let wings = elements(xml, "wing");
    if elements(xml, "explane").is_empty() || wings.is_empty() {
        return Err("plane: no wing".into());
    }
    let unit = number(xml, "length_unit_to_meter").ok().filter(|u| *u > 0.0).unwrap_or(1.0);
    let main = wings.iter().find(|w| text(w, "Type") == "MAINWING").unwrap_or(&wings[0]);
    let root = number(elements(main, "Section").first().ok_or("plane: no wing")?, "Chord")?;
    if !(root > 0.0) {
        return Err("plane: section without chord".into());
    }
    let mut dropped = 0;
    let mut objects = vec![];
    for w in &wings {
        let (mut o, less) = wing(w, 1.0 / root, section)?;
        dropped += less;
        if o.name.is_empty() {
            o.name = "wing".into();
        }
        objects.push(o);
    }
    // The first element of this name belongs to the plane.
    let name = text(xml, "Name");
    Ok(Plane { name: if name.is_empty() { "plane".into() } else { name }, objects, metres: root * unit, dropped })
}

/// A station as the file gives it.
struct Given {
    y: f32,
    chord: f32,
    offset: f32,
    dihedral: f32,
    twist: f32,
    section: Profile,
}

fn wing(xml: &str, k: f32, section: &dyn Fn(&str) -> Option<Profile>) -> Result<(Object, usize), String> {
    let mut s: Vec<Given> = vec![];
    for x in elements(xml, "Section") {
        let foil = text(x, "Right_Side_FoilName");
        let foil = if foil.is_empty() { text(x, "Left_Side_FoilName") } else { foil };
        s.push(Given {
            y: number(x, "y_position")? * k,
            chord: number(x, "Chord")? * k,
            offset: number(x, "xOffset")? * k,
            dihedral: number(x, "Dihedral")?,
            twist: number(x, "Twist")?,
            section: section(&foil).ok_or_else(|| format!("plane: section {foil}"))?,
        });
    }
    if s.len() < 2 {
        return Err("plane: no wing".into());
    }
    if s[0].y.abs() > 1e-4 {
        return Err("plane: root away from the middle".into());
    }
    if s.iter().any(|g| !(g.chord > 1e-4)) {
        return Err("plane: section without chord".into());
    }
    if s.windows(2).any(|w| !(w[1].y - w[0].y > 1e-5)) {
        return Err("wing: panel without length".into());
    }
    let mut p = WingParams { controls: vec![], ..Default::default() };
    let n = s.len();
    if n > 2 && s[n - 2].dihedral.abs() > STEEPEST {
        let end = s.pop().expect("more than two");
        p.winglet = end.y - s[n - 2].y;
        p.winglet_cant_deg = s[n - 2].dihedral;
    }
    let last = s.len() - 1;
    if s[..last].iter().any(|g| g.dihedral.abs() > STEEPEST) {
        return Err("plane: steep panel".into());
    }
    // Along z, and the quarter points.
    let mut z = vec![0.0];
    for w in s.windows(2) {
        z.push(z[z.len() - 1] + (w[1].y - w[0].y) * w[0].dihedral.to_radians().cos());
    }
    let quarter: Vec<f32> = s.iter().map(|g| g.offset + 0.25 * g.chord).collect();
    let (semi, c0, twist) = (z[last], s[0].chord, s[0].twist);
    let sweep = |a: usize, b: usize| ((quarter[b] - quarter[a]) / (z[b] - z[a])).atan().to_degrees();
    // Keep the stations that shape the wing most.
    let mut kept: Vec<usize> = (0..=last).collect();
    let steep = |a: usize, b: usize| (s[a].dihedral - s[b].dihedral).abs().to_radians();
    while let Some(i) = (1..kept.len() - 1)
        .map(|i| {
            let (a, b, c) = (kept[i - 1], kept[i], kept[i + 1]);
            let t = (z[b] - z[a]) / (z[c] - z[a]);
            let on = |f: &dyn Fn(usize) -> f32| (f(b) - f(a) - (f(c) - f(a)) * t).abs();
            let bend = steep(a, b) * (z[b] - z[a]).min(z[c] - z[b]);
            let own = if s[b].section == s[a].section && s[b].section == s[c].section { 0.0 } else { 0.02 * s[b].chord };
            let short = (z[b] - z[a]).min(z[c] - z[b]) < MIN_PANEL * semi;
            let change = on(&|i| s[i].chord) + on(&|i| quarter[i]) + on(&|i| s[i].twist.to_radians() * s[i].chord) + bend + own;
            (i, if short { -1.0 } else { change })
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .filter(|(_, change)| *change < 0.0 || kept.len() > MAX_BREAKS + 2)
        .map(|(i, _)| i)
    {
        kept.remove(i);
    }
    // The height of what lies between two kept stations.
    let rise = |a: usize, b: usize| (a..b).map(|i| (z[i + 1] - z[i]) * s[i].dihedral.to_radians().tan()).sum::<f32>();
    let dihedral = |a: usize, b: usize| if b == a + 1 { s[a].dihedral } else { (rise(a, b) / (z[b] - z[a])).atan().to_degrees() };
    let upright = text(xml, "isFin").eq_ignore_ascii_case("true");
    p.both_sides = !upright;
    p.span = if upright { semi } else { 2.0 * semi };
    p.chord = c0;
    p.taper = s[last].chord / c0;
    p.twist_deg = s[last].twist - twist;
    p.root = s[0].section.clone();
    p.tip = Some(s[last].section.clone()).filter(|t| *t != p.root);
    (p.sweep_deg, p.dihedral_deg) = (sweep(0, kept[1]), dihedral(0, kept[1]));
    for w in kept[1..].windows(2) {
        let (g, at) = (&s[w[0]], z[w[0]] / semi);
        p.breaks.push(Break {
            at,
            chord: g.chord / c0,
            sweep_deg: sweep(w[0], w[1]),
            dihedral_deg: dihedral(w[0], w[1]),
            twist_deg: g.twist - twist,
            section: Some(g.section.clone()),
        });
    }
    p.check()?;
    if p.sweep_deg.abs() > 75.0 || p.breaks.iter().any(|b| b.sweep_deg.abs() > 75.0) {
        return Err("plane: steep sweep".into());
    }
    let mut o = Object::new(&text(xml, "name"), Shape::Wing(p));
    let place: Vec<f32> = text(xml, "Position").split(',').filter_map(|v| v.trim().parse().ok()).collect();
    let [x, y, up] = place[..] else { return Err("plane: no number in Position".into()) };
    let incidence = twist + number(xml, "Tilt_angle").unwrap_or(0.0);
    // The origin of a wing is the quarter point of its root; turning up is negative about z.
    o.base = Pose { pos: vec3(x * k + 0.25 * c0, up * k, y * k), rot: Vec3::ZERO, scale: 1.0 };
    if upright {
        o.base.rot.x = -90.0;
    } else {
        o.base.rot.z = -incidence;
    }
    Ok((o, last + 1 - kept.len()))
}

/// A section by the name that it has in a plane file, if the name says it all.
pub fn section_by_name(name: &str) -> Option<Profile> {
    let code = name.trim().to_ascii_uppercase();
    let code = code.strip_prefix("NACA")?.trim().to_string();
    profile::naca_problem(&code).is_none().then_some(Profile::Naca(code))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{presets, wing};

    fn main_wing(preset: &str) -> WingParams {
        let scene = presets::get(preset).unwrap();
        scene.objects.iter().find_map(|o| if let Shape::Wing(p) = &o.shape { Some(p.clone()) } else { None }).unwrap()
    }

    /// Out and in again: every station, angle and section comes back.
    #[test]
    fn plane_files_read_back() {
        let mut own = main_wing("airliner");
        own.tip = Some(Profile::Custom(Profile::Naca("4410".into()).nodes()));
        own.breaks.push(Break { at: 0.7, chord: 0.4, sweep_deg: 30.0, dihedral_deg: 12.0, twist_deg: -2.0, section: None });
        for (p, metres) in [(main_wing("wing"), 0.2), (main_wing("airliner"), 6.4), (main_wing("sailplane"), 1.25), (own, 0.3)] {
            let rows = rows(&p, metres);
            let names = section_names(&rows, "own & <drawn>");
            let xml = to_xml("Wing <1> & more", &p, metres, &names);
            let find = |name: &str| section_by_name(name).or_else(|| names.iter().position(|n| n == name).map(|i| rows[i].section.clone()));
            let plane = from_xml(&xml, &find).unwrap();
            assert_eq!((plane.name.as_str(), plane.objects.len(), plane.dropped), ("Wing <1> & more", 1, 0));
            assert!((plane.metres / (p.chord * metres) - 1.0).abs() < 1e-4);
            let Shape::Wing(q) = &plane.objects[0].shape else { panic!() };
            assert!(plane.objects[0].base.pos.distance(vec3(0.25, 0.0, 0.0)) < 1e-4 && plane.objects[0].base.rot == Vec3::ZERO);
            assert_eq!(q.breaks.len(), p.breaks.len());
            let close = |a: f32, b: f32, what: &str| assert!((a - b).abs() < 2e-3, "{what}: {a} {b}");
            close(q.span, p.span / p.chord, "span");
            close(q.taper, p.taper, "taper");
            close(q.twist_deg, p.twist_deg, "twist");
            close(q.winglet, p.winglet / p.chord, "winglet");
            if p.winglet > 0.0 {
                close(q.winglet_cant_deg, p.winglet_cant_deg, "cant");
            }
            for k in 0..=p.breaks.len() {
                (0..2).for_each(|i| assert!((q.angles(k)[i] - p.angles(k)[i]).abs() < 0.02, "{:?} {:?}", q.angles(k), p.angles(k)));
            }
            for (i, (a, b)) in q.breaks.iter().zip(&p.breaks).enumerate() {
                close(a.at, b.at, "at");
                close(a.chord, b.chord, "chord");
                close(a.twist_deg, b.twist_deg, "twist");
                assert_eq!(a.section, Some(p.section_of_break(i)));
            }
            assert_eq!((&q.root, q.tip.as_ref().unwrap_or(&q.root)), (&p.root, p.tip.as_ref().unwrap_or(&p.root)));
            let (a, b) = (wing::planform(q), wing::planform(&p));
            close(a.area, b.area / p.chord / p.chord, "area");
            close(a.mac, b.mac / p.chord, "mac");
            // The table has the same numbers.
            let csv = to_csv("x", &p, metres);
            let lines: Vec<Vec<&str>> = csv.lines().filter(|l| !l.starts_with('#')).skip(1).map(|l| l.split(',').collect()).collect();
            assert_eq!(lines.len(), rows.len());
            assert!(lines.iter().zip(&rows).all(|(l, r)| l.len() == 7 && (l[2].parse::<f32>().unwrap() - r.chord).abs() < 1e-5));
        }
    }

    /// One that XFLR5 has read: root 1 m, tip 0.6 m, 4.8 m span, quarter line swept by 10 degrees.
    #[test]
    fn a_file_that_xflr5_has_read() {
        let xml = include_str!("../tests/data/plane_taper2412.xml");
        let plane = from_xml(xml, &section_by_name).unwrap();
        let Shape::Wing(p) = &plane.objects[0].shape else { panic!() };
        assert!((p.span - 4.8).abs() < 1e-5 && (p.taper - 0.6).abs() < 1e-5 && (p.sweep_deg - 10.0).abs() < 1e-2 && p.breaks.is_empty());
        assert_eq!(p.root, Profile::Naca("2412".into()));
        // And the numbers that we would write are those of that file.
        let own = rows(&WingParams::default(), 1.0);
        assert!((own[1].offset - 0.52318).abs() < 1e-5 && own[1].y == 2.4 && own[1].chord == 0.6);
    }

    #[test]
    fn an_airplane_with_a_tail_and_many_sections() {
        let section = |y: f32, c: f32, x: f32, d: f32, t: f32| {
            format!("<Section><y_position>{y}</y_position><Chord>{c}</Chord><xOffset>{x}</xOffset><Dihedral>{d}</Dihedral><Twist>{t}</Twist><Left_Side_FoilName>NACA 0012</Left_Side_FoilName><Right_Side_FoilName>NACA 0012</Right_Side_FoilName></Section>")
        };
        let wing = |name: &str, kind: &str, at: &str, tilt: f32, fin: bool, s: &[String]| {
            format!("<wing><Name>{name}</Name><Type>{kind}</Type><Position>{at}</Position><Tilt_angle>{tilt}</Tilt_angle><isFin>{fin}</isFin><Sections>{}</Sections></wing>", s.concat())
        };
        // An ellipse in twelve panels.
        let many: Vec<String> = (0..=12).map(|i| {
            let y = i as f32 / 12.0;
            let c = 200.0 * (1.0 - 0.99 * y * y).sqrt();
            section(1500.0 * y, c, 0.25 * (200.0 - c), 3.0, 2.0)
        }).collect();
        let file = |wings: &[String]| format!("<explane version=\"1.0\"><Units><length_unit_to_meter>0.001</length_unit_to_meter></Units><Plane><Name>Test</Name>{}</Plane></explane>", wings.concat());
        let main = wing("Main", "MAINWING", "0,0,0", 1.0, false, &many);
        let fin = wing("Fin", "FIN", "800, 0, 20", 0.0, true, &[section(0.0, 150.0, 0.0, 0.0, 0.0), section(200.0, 90.0, 60.0, 0.0, 0.0)]);
        let plane = from_xml(&file(&[main.clone(), fin]), &section_by_name).unwrap();
        assert_eq!((plane.objects.len(), plane.dropped, plane.name.as_str()), (2, 5, "Test"));
        assert!((plane.metres - 0.2).abs() < 1e-6);
        let [w, f] = &plane.objects[..] else { panic!() };
        let (Shape::Wing(p), Shape::Wing(q)) = (&w.shape, &f.shape) else { panic!() };
        assert!(p.breaks.len() == MAX_BREAKS && w.base.rot.z == -3.0 && p.twist_deg == 0.0 && (p.dihedral_deg - 3.0).abs() < 1e-3);
        // The few panels left cover the area of the many: half an ellipse of 1.5 m by 0.2 m on each side.
        let area = wing::planform(p).area * 0.04;
        assert!((area / (std::f32::consts::PI * 0.2 * 1.5 / 2.0) - 1.0).abs() < 0.03, "{area}");
        assert!(!q.both_sides && f.base.rot.x == -90.0 && (f.base.pos.x - (4.0 + 0.1875)).abs() < 1e-5 && (f.base.pos.y - 0.1).abs() < 1e-6 && q.span == 1.0);
        let refused = |s: &[String]| from_xml(&file(&[wing("Main", "MAINWING", "0,0,0", 0.0, false, s)]), &section_by_name).unwrap_err();
        let (a, b) = (section(0.0, 200.0, 0.0, 0.0, 0.0), section(900.0, 100.0, 0.0, 0.0, 0.0));
        assert_eq!(refused(&[a.clone(), b.clone(), b.clone()]), "wing: panel without length");
        assert_eq!(refused(&[a.clone(), section(900.0, 0.0, 0.0, 0.0, 0.0)]), "plane: section without chord");
        assert_eq!(refused(&[section(0.0, 200.0, 0.0, 60.0, 0.0), b.clone()]), "plane: steep panel");
        assert_eq!(refused(&[a, b.replace("NACA 0012", "Clark Y")]), "plane: section Clark Y");
        assert_eq!(from_xml("<x/>", &section_by_name).unwrap_err(), "plane: no wing");
    }
}
