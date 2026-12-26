//! Reading and writing files, with messages a user can act on.

use crate::{
    flow::{
        engine,
        tape::{self, Tape},
    },
    project::setup::{self, Extras, Setup},
    text::Message,
};
use k3d_geom::{
    afoil, exchange, mesh,
    profile::{self, Node, Profile},
    scene::{Object, Scene, Shape},
    svg,
    wing::WingParams,
};
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
    sync::Arc,
};

pub const OPEN_EXTENSIONS: [&str; 15] = ["k3d", "step", "stp", "stl", "obj", "glb", "gltf", "3mf", "ply", "off", "svg", "dat", "afoil", "xml", tape::EXTENSION];

/// Files that only their own CAD program reads, or that would take a whole CAD kernel.
const OF_CAD_PROGRAMS: [&str; 22] = [
    "sldprt", "sldasm", "slddrw", "ipt", "iam", "f3d", "f3z", "prt", "asm", "catpart", "catproduct", "cgr", "par", "psm", "x_t", "x_b", "sat", "igs", "iges", "3dm", "fcstd", "jt",
];

pub fn extension(path: &Path) -> String {
    path.extension().and_then(|e| e.to_str()).unwrap_or_default().to_ascii_lowercase()
}

/// Files that hold a whole scene; the others hold objects to add to one.
pub fn is_scene(path: &Path) -> bool {
    matches!(extension(path).as_str(), "k3d" | "afoil" | tape::EXTENSION)
}

fn cannot_read(path: &Path, detail: impl std::fmt::Display) -> Message {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let (tr, en) = cause(path, &detail.to_string());
    Message::new(format!("{name} okunamadı: {tr}"), format!("Could not read {name}: {en}"))
}

/// For a file on which a library gave up without a word.
pub(crate) fn damaged(path: &Path) -> Message {
    cannot_read(path, "unexpected data")
}

/// Why a file could not be read, in both languages. The libraries report in English, about bytes
/// and tokens; what they say stands behind only where no better reason is known.
fn cause(path: &Path, detail: &str) -> (String, String) {
    let known = |tr: &str, en: &str| (tr.to_string(), en.to_string());
    let extension = extension(path);
    match fs::metadata(path) {
        Err(e) if e.kind() == std::io::ErrorKind::PermissionDenied => return known("dosyaya erişim izni yok.", "access was denied."),
        Err(_) => return known("dosya bulunamadı.", "there is no such file."),
        Ok(m) if m.is_dir() => return known("bu bir klasör.", "this is a folder."),
        Ok(m) if m.len() == 0 => return known("dosya boş.", "the file is empty."),
        Ok(_) => {}
    }
    match detail {
        "no triangles in file" => known(
            "içinde üçgen yok. Nokta bulutu ya da çizgi değil, yüzeyi olan bir model gerekir.",
            "it holds no triangles. A model with a surface is needed, not points or lines.",
        ),
        "corrupt geometry" => known("geometrisi bozuk, bazı noktaların koordinatı geçersiz.", "its geometry is damaged, some points have invalid coordinates."),
        "not a valid STL file" => known("STL biçiminde değil ya da yarım kalmış.", "it is not an STL file, or it was cut short."),
        "not a STEP file" => known("STEP biçiminde değil.", "it is not a STEP file."),
        "STEP: no solids" => known(
            "içinde katı model ya da yüzey yok. CAD programında çizimi değil, parçayı ya da montajı STEP olarak kaydedin.",
            "it holds no solid and no surfaces. Save the part or the assembly as STEP, not a drawing.",
        ),
        "STEP: too many triangles" => known("model çok büyük. Vida gibi küçük parçaları çıkarıp yeniden kaydedin.", "the model is too large. Leave out small parts such as screws and save it again."),
        _ if detail.starts_with("STEP: ") => known(
            &format!("yüzeylerin çoğu çözülemedi ({detail}). Aynı modeli STL olarak kaydedip deneyin."),
            &format!("most of its faces could not be read ({detail}). Try the same model saved as STL."),
        ),
        "recording: cut short" => known("kayıt yarım kalmış.", "the recording was cut short."),
        "recording: memory" => known("bilgisayarın belleğine sığmıyor.", "it does not fit into the memory of the computer."),
        _ if detail.starts_with("recording: ") => known("bozuk ya da bir Kutta 3D kaydı değil.", "it is damaged or not a recording of Kutta 3D."),
        "glTF: no scene" => known("içinde sahne yok.", "it holds no scene."),
        "SVG has no drawable outlines" => known("içinde çizilebilir bir dış hat yok.", "it holds no outline that can be drawn."),
        "wing: panel without length" => known(
            "bir kanadın iki kesiti aynı yerde. Kesitler kökten uca sırayla durmalı, aralarında en az yarım açıklığın %1'i olmalı.",
            "two stations of a wing lie at the same place. They have to follow each other from root to tip, at least 1% of the half span apart.",
        ),
        "wing: station without chord" => known("kanadın bir kesitinde veter sıfır ya da geçersiz.", "a station of a wing has no chord or an invalid number."),
        "wing: too many breaks" => known("bir kanatta 6'dan çok ara kesit var.", "a wing has more than 6 breaks."),
        "plane: no wing" => known("içinde kanat yok. XFLR5'ten dışa aktarılmış bir uçak XML'i gerekir.", "it holds no wing. The XML of a plane as exported by XFLR5 is needed."),
        "plane: section without chord" => known("bir kesitte veter sıfır.", "one of the sections has no chord."),
        "plane: steep panel" => known(
            "bir bölümün dihedrali 45 dereceden büyük. Yalnız en dıştaki bölüm bu kadar dik olabilir, uç kanatçığı olarak.",
            "a panel has more than 45 degrees of dihedral. Only the outermost one may be that steep, as a winglet.",
        ),
        "plane: steep sweep" => known("bir bölümün ok açısı 75 dereceden büyük.", "a panel is swept by more than 75 degrees."),
        "plane: root away from the middle" => known("kanat ortadan (y = 0) başlamıyor.", "the wing does not begin in the middle (y = 0)."),
        _ if detail.starts_with("plane: section ") => {
            let name = &detail["plane: section ".len()..];
            known(
                &format!("“{name}” kesiti bulunamadı. {name}.dat dosyasını bu dosyanın yanına koyun."),
                &format!("the section “{name}” is not known. Put {name}.dat beside this file."),
            )
        }
        _ if detail.starts_with("plane: no number") => known(&format!("bir sayı eksik ({detail})."), &format!("a number is missing ({detail}).")),
        _ if detail.starts_with("scene version") => known("daha yeni bir Kutta 3D sürümüyle kaydedilmiş.", "it was saved by a newer version of Kutta 3D."),
        // glTF keeps its numbers in a file of its own.
        _ if extension == "gltf" && detail.contains("os error") => known(
            "yanında durması gereken .bin veya resim dosyası eksik.",
            "the .bin or picture file that belongs beside it is missing.",
        ),
        _ => {
            let (tr, en) = match extension.as_str() {
                "k3d" => ("bozuk ya da bir Kutta 3D sahnesi değil", "it is damaged or not a Kutta 3D scene"),
                "afoil" => ("bozuk ya da eski kutta sahnesi değil", "it is damaged or not a scene of the 2D kutta"),
                "svg" => ("bozuk ya da SVG değil", "it is damaged or not an SVG"),
                "glb" | "gltf" => ("bozuk ya da glTF değil", "it is damaged or not glTF"),
                "obj" => ("bozuk ya da OBJ değil", "it is damaged or not an OBJ"),
                "xml" => ("bozuk ya da bir uçak XML'i değil", "it is damaged or not the XML of a plane"),
                _ => ("bozuk ya da bu türde değil", "it is damaged or of another kind"),
            };
            (format!("{tr} ({detail})."), format!("{en} ({detail})."))
        }
    }
}

/// Write to a temporary file in the same folder first, so that a failure never damages the old one.
pub fn write_atomically(path: &Path, content: &[u8]) -> std::io::Result<()> {
    write_atomically_with(path, |file| file.write_all(content))
}

/// The same for content that is written piece by piece.
pub(crate) fn write_atomically_with(path: &Path, content: impl FnOnce(&mut fs::File) -> std::io::Result<()>) -> std::io::Result<()> {
    let mut temporary = path.as_os_str().to_owned();
    temporary.push(format!(".{}.tmp", std::process::id()));
    let temporary = PathBuf::from(temporary);
    let write = || -> std::io::Result<()> {
        let mut file = fs::File::create(&temporary)?;
        content(&mut file)?;
        file.sync_all()?;
        drop(file);
        fs::rename(&temporary, path)
    };
    write().inspect_err(|_| {
        let _ = fs::remove_file(&temporary);
    })
}

pub fn save(scene: &Scene, extras: &Extras, path: &Path) -> Result<(), Message> {
    let json = extras.append_to(scene.to_json());
    // JSON has no infinity: such a number is written as null and could never be read again.
    if Scene::from_json(&json).is_err() || Extras::from_json(&json).setup.is_some() != extras.setup.is_some() {
        return Err(Message::new(
            "Kaydedilmedi: sahnede geçersiz bir sayı var. Son değişikliği geri alın.",
            "Not saved: the scene contains an invalid number. Undo the last change.",
        ));
    }
    write_atomically(path, json.as_bytes()).map_err(cannot_save)
}

pub fn cannot_save(detail: impl std::fmt::Display) -> Message {
    Message::with_detail("Kaydedilemedi", "Could not save", detail)
}

/// Any supported file as a scene, with what else a scene file holds.
pub fn open(path: &Path) -> Result<(Scene, Extras), Message> {
    if extension(path) == tape::EXTENSION {
        let (tape, extras) = Tape::load(path).map_err(|e| cannot_read(path, e))?;
        return Ok(((*tape.about.scene).clone(), Extras { tape: Some(Arc::new(tape)), ..extras }));
    }
    if extension(path) == "xml" {
        let (scene, metres, note) = load_plane(path)?;
        // The size comes with the file.
        let real_chord = scene.reference().chord * metres;
        let setup = Setup { real_chord, alpha: engine::default_alpha(&scene), ..Default::default() };
        return Ok((scene, Extras { setup: Some(setup), note, ..Default::default() }));
    }
    let scene = load(path)?;
    let text = (extension(path) == OPEN_EXTENSIONS[0]).then(|| fs::read_to_string(path).ok()).flatten();
    let extras = text.map_or_else(Extras::default, |t| Extras::from_json(&t));
    Ok((setup::complete(scene, &extras), extras))
}

/// Any supported file as a scene.
pub(crate) fn load(path: &Path) -> Result<Scene, Message> {
    let fail = |e: String| cannot_read(path, e);
    let name = path.file_stem().unwrap_or_default().to_string_lossy().to_string();
    let objects = match extension(path).as_str() {
        "k3d" => return Scene::load(path).map_err(fail),
        "afoil" => return afoil::load(path).map_err(fail),
        "svg" => svg::import(&fs::read(path).map_err(|e| cannot_read(path, e))?, &name).map_err(fail)?,
        "dat" => {
            let shape = Shape::Prism { profile: load_profile(path)?, chord: 1.0, width: 1.0, round: 0.0 };
            vec![Object::new(&name, shape)]
        }
        "xml" => return Ok(load_plane(path)?.0),
        extension if mesh::EXTENSIONS.contains(&extension) => vec![Object::import_model(&name, path).map_err(fail)?],
        other if OF_CAD_PROGRAMS.contains(&other) => {
            return Err(Message::new(
                format!(".{other} dosyası doğrudan açılamaz. CAD programında Farklı kaydet ile STEP (.step) olarak kaydedip onu açın; STL de olur."),
                format!("A .{other} file cannot be opened directly. In the CAD program save it as STEP (.step) and open that; STL will do as well."),
            ));
        }
        other => {
            return Err(Message::new(
                format!(".{other} dosyaları desteklenmiyor. Açılabilenler: {}", OPEN_EXTENSIONS.join(", ")),
                format!(".{other} files are not supported. These are: {}", OPEN_EXTENSIONS.join(", ")),
            ));
        }
    };
    Ok(Scene { name, objects, ..Default::default() })
}

/// A plane of XFLR5, the metres of one unit and what was left out. Its sections are NACA codes or `.dat` files beside it.
fn load_plane(path: &Path) -> Result<(Scene, f32, Option<Message>), Message> {
    let text = fs::read(path).map_err(|e| cannot_read(path, e))?;
    let find = |name: &str| {
        exchange::section_by_name(name).or_else(|| {
            let files = fs::read_dir(path.parent()?).ok()?.flatten().map(|f| f.path()).filter(|p| extension(p) == "dat");
            // By the name in the file, which is the one that XFLR5 uses, or that of the file.
            let same = |p: &PathBuf| {
                let stem = p.file_stem().unwrap_or_default().to_string_lossy() == name;
                stem || fs::read(p).is_ok_and(|b| String::from_utf8_lossy(&b).lines().next().is_some_and(|l| l.trim() == name))
            };
            load_profile(&files.into_iter().find(same)?).ok()
        })
    };
    let plane = exchange::from_xml(&String::from_utf8_lossy(&text), &find).map_err(|e| cannot_read(path, e))?;
    let note = (plane.dropped > 0).then(|| {
        Message::new(
            format!("Bir kanat en çok 6 ara kesit alır; biçimi en az değiştiren {} kesit atlandı.", plane.dropped),
            format!("A wing takes at most 6 breaks; the {} stations that shape it least were left out.", plane.dropped),
        )
    });
    Ok((Scene { name: plane.name, objects: plane.objects, ..Default::default() }, plane.metres, note))
}

/// A name in the folder that is not taken yet: nobody was asked whether to overwrite.
pub(crate) fn free_path(folder: &Path, name: &str) -> PathBuf {
    let (stem, extension) = name.rsplit_once('.').unwrap_or((name, "txt"));
    let numbered = (2..).map(|n| folder.join(format!("{stem} ({n}).{extension}")));
    std::iter::once(folder.join(name)).chain(numbered).find(|p| !p.exists()).unwrap_or_else(|| folder.join(name))
}

/// The wing as a table (`.csv`) or as a plane of XFLR5 (`.xml`), whose sections go beside it as `.dat` files
/// under names that are still free. `metres` is the length of one unit.
pub fn save_wing(path: &Path, name: &str, wing: &WingParams, metres: f32) -> Result<Message, Message> {
    if extension(path) != "xml" {
        write_atomically(path, exchange::to_csv(name, wing, metres).as_bytes()).map_err(cannot_save)?;
        return Ok(Message::new("Kanat tablosu yazıldı.", "The table of the wing was written."));
    }
    let rows = exchange::rows(wing, metres);
    let sections = exchange::section_names(&rows, path.file_stem().unwrap_or_default().to_string_lossy().as_ref());
    write_atomically(path, exchange::to_xml(name, wing, metres, &sections).as_bytes()).map_err(cannot_save)?;
    let folder = path.parent().unwrap_or(Path::new("."));
    for (i, (row, section)) in rows.iter().zip(&sections).enumerate() {
        if sections[..i].contains(section) {
            continue;
        }
        let content = profile::to_dat(&row.section, section);
        let file = folder.join(format!("{section}.dat"));
        if fs::read_to_string(&file).is_ok_and(|old| old == content) {
            continue;
        }
        write_atomically(&free_path(folder, &format!("{section}.dat")), content.as_bytes()).map_err(cannot_save)?;
    }
    Ok(Message::new(
        "XFLR5 dosyası yazıldı. XFLR5'te önce yanındaki .dat kesitlerini açın, sonra XML'i içe aktarın. Kumanda yüzeyleri bu biçime girmez.",
        "The XFLR5 file was written. In XFLR5 open the .dat sections beside it first, then import the XML. Control surfaces have no place in this format.",
    ))
}

/// One closed outline from a `.dat` or `.svg` file.
pub fn load_profile(path: &Path) -> Result<Profile, Message> {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let no_outline = || {
        Message::new(
            format!("{name} içinde kesit yok: her satırda bir noktanın x ve y değeri olmalı, en az üç nokta."),
            format!("{name} holds no section: every line needs the x and y of a point, at least three of them."),
        )
    };
    let bytes = fs::read(path).map_err(|e| cannot_read(path, e))?;
    let mut points = match extension(path).as_str() {
        _ if bytes.is_empty() => return Err(cannot_read(path, "")),
        "dat" => profile::parse_dat(&String::from_utf8_lossy(&bytes)).ok_or_else(no_outline)?,
        "svg" => svg::outlines(&bytes).map_err(|e| cannot_read(path, e))?.into_iter().next().ok_or_else(no_outline)?,
        _ => return Err(no_outline()),
    };
    // Some collections give per cent of the chord, or millimetres.
    let (low, high) = points.iter().fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p.x), b.max(p.x)));
    let width = high - low;
    if !(0.5..=1.5).contains(&width) && width > 1e-6 {
        points.iter_mut().for_each(|p| *p = glam::Vec2::new(p.x - low, p.y) / width);
    }
    Ok(Profile::Custom(points.iter().map(|p| Node::corner(p.x, p.y)).collect()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::setup::Setup;
    use crate::{project::camera_path::CameraKey, text::Lang};
    use k3d_geom::presets;

    fn data(name: &str) -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../geom/tests/data").join(name)
    }

    #[test]
    fn save_and_load_round_trip() {
        let path = std::env::temp_dir().join(format!("kutta3d-test-{}.k3d", std::process::id()));
        let scene = presets::get("airliner").unwrap();
        let camera = CameraKey::of(&k3d_render::Camera::default(), 0.0);
        let setup = Setup {
            alpha: 3.7, beta: -2.0, re: 2.5e5, inlet_speed: 0.06, turbulence: 0.3, margin: Some(1.4), clearance: 0.1,
            real_chord: 1.2, real_speed: 33.3, ncrit: 11.0, trip: 0.3, stability: true, mass: 412.5, cg: 31.0,
            power: crate::analysis::wing::flight::Power { on: false, battery_wh: 740.0, usable: 70.0, efficiency: 55.0, watts: 2400.0, propeller: 0.55, electronics: 12.0 },
            camera_path: vec![camera, CameraKey { t: 2.5, yaw: 40.1, ..camera }],
        };
        let extras = Extras { setup: Some(setup), camera: Some(camera), analysis: Some(crate::project::setup::Page::Span), note: None, tape: None };
        let save = |scene: &Scene, path: &Path| super::save(scene, &extras, path);
        save(&scene, &path).unwrap();
        save(&scene, &path).unwrap(); // overwrites
        assert_eq!(open(&path).unwrap(), (scene.clone(), extras.clone()));
        // An invalid number leaves the good file alone.
        let mut broken = scene.clone();
        broken.objects[0].base.pos.x = f32::INFINITY;
        assert!(save(&broken, &path).is_err());
        let wild = Extras { setup: Some(Setup { re: f32::NAN, ..Default::default() }), ..Default::default() };
        assert!(super::save(&scene, &wild, &path).is_err());
        assert_eq!(load(&path).unwrap(), scene);
        // So does a target that cannot be replaced, and no temporary file stays behind.
        let folder = path.with_extension("folder");
        fs::create_dir_all(folder.join("scene.k3d/occupied")).unwrap();
        assert!(save(&scene, &folder.join("scene.k3d")).is_err());
        assert_eq!(fs::read_dir(&folder).unwrap().count(), 1);
        fs::remove_dir_all(&folder).unwrap();
        fs::remove_file(&path).unwrap();
        assert!(save(&scene, Path::new("no/such/folder/x.k3d")).is_err());
    }

    /// To a folder and back: the airplane file with its drawn section, and the table.
    #[test]
    fn wings_go_to_xflr5_and_come_back() {
        let folder = std::env::temp_dir().join(format!("kutta3d-plane-{}", std::process::id()));
        fs::create_dir_all(&folder).unwrap();
        let Shape::Wing(mut p) = presets::get("airliner").unwrap().objects.remove(1).shape else { panic!() };
        let drawn = Profile::Custom(Profile::Naca("4410".into()).nodes());
        p.breaks[0].section = Some(drawn.clone());
        let path = folder.join("jet.xml");
        save_wing(&path, "wing", &p, 6.0).unwrap();
        save_wing(&path, "wing", &p, 6.0).unwrap(); // the sections are there already
        let mut names: Vec<String> = fs::read_dir(&folder).unwrap().map(|f| f.unwrap().file_name().to_string_lossy().into()).collect();
        names.sort();
        assert_eq!(names, ["NACA 2410.dat", "NACA 2414.dat", "jet 2.dat", "jet.xml"]);
        let (scene, extras) = open(&path).unwrap();
        let mac = k3d_geom::wing::planform(&p).mac * 6.0;
        assert!((extras.setup.unwrap().real_chord / mac - 1.0).abs() < 1e-3);
        let Shape::Wing(q) = &scene.objects[0].shape else { panic!() };
        assert!((q.span * q.span / k3d_geom::wing::planform(q).area - 9.26).abs() < 0.05 && q.breaks.len() == 1);
        // The drawn section comes back as the line through its points.
        let Some(Profile::Custom(nodes)) = &q.breaks[0].section else { panic!() };
        assert!(nodes.len() > 20 && Some(&drawn) != q.breaks[0].section.as_ref());
        fs::remove_file(folder.join("jet 2.dat")).unwrap();
        let e = open(&path).unwrap_err();
        assert!(e.text(Lang::Turkish).contains("jet 2.dat") && e.text(Lang::English).contains("jet 2.dat"), "{e:?}");
        let table = folder.join("jet.csv");
        save_wing(&table, "wing", &p, 6.0).unwrap();
        assert!(fs::read_to_string(&table).unwrap().lines().count() == 5 + 4);
        fs::remove_dir_all(&folder).unwrap();
    }

    #[test]
    fn imports_the_files_of_the_original() {
        for name in ["car.afoil", "flap.afoil", "neko.afoil", "car.svg", "open_airplane_profile.svg"] {
            let scene = load(&data(name)).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            assert!(!scene.objects.is_empty(), "{name}");
        }
        assert!(load_profile(&data("car.svg")).is_ok());
        assert!(load(Path::new("x.docx")).is_err() && load(Path::new("missing.stl")).is_err());
    }

    /// A scene from version 0.1, without any of the later fields, and one that has unknown ones.
    #[test]
    fn scenes_of_the_first_version_open_as_before() {
        let scene = presets::get("flap_demo").unwrap();
        let old = scene.to_json();
        assert!(!old.contains("setup") && !old.contains("camera"));
        let path = std::env::temp_dir().join(format!("kutta3d-old-{}.k3d", std::process::id()));
        fs::write(&path, &old).unwrap();
        assert_eq!(open(&path).unwrap(), (scene.clone(), Extras::default()));
        // The other way round: the old program reads `Scene` alone and skips what it does not know.
        let new = Extras { setup: Some(Setup::default()), ..Default::default() }.append_to(old.clone());
        assert_eq!(Scene::from_json(&new).unwrap(), scene);
        assert_eq!(serde_json::from_str::<serde_json::Value>(&new).unwrap()["version"], 1);
        assert_eq!(Extras::default().append_to(old.clone()), old);
        fs::remove_file(&path).unwrap();
    }

    /// The propeller that the wind turned in versions 0.1 to 0.3 opens as one that pulls, and is saved as such.
    #[test]
    fn the_old_propeller_opens_as_one_that_pulls() {
        let path = std::env::temp_dir().join(format!("kutta3d-propeller-{}.k3d", std::process::id()));
        let old = r#"{"version":1,"name":"propeller","objects":[{"name":"propeller","shape":{"Propeller":{"diameter":2.0,"blades":3,"chord":0.22,"pitch_deg":22.0,"hub":0.32}},"spin":0.5}],"loop_len":2.0,"setup":{"real_chord":0.3,"real_speed":12.0}}"#;
        fs::write(&path, old).unwrap();
        let (scene, extras) = open(&path).unwrap();
        let Shape::Rotor(p) = &scene.objects[0].shape else { panic!() };
        assert!(p.rpm > 500.0 && scene.objects[0].spin == 0.0 && scene.loop_len == 0.0 && scene.is_led_by_rotor());
        save(&scene, &extras, &path).unwrap();
        assert_eq!(open(&path).unwrap(), (scene, extras));
        fs::remove_file(&path).unwrap();
    }

    #[test]
    fn broken_files_give_their_reason_in_both_languages() {
        let folder = std::env::temp_dir().join(format!("kutta3d-broken-{}", std::process::id()));
        fs::create_dir_all(&folder).unwrap();
        let gltf = r#"{"asset":{"version":"2.0"},"scenes":[{"nodes":[0]}],"scene":0,"nodes":[{"mesh":0}],"buffers":[{"uri":"gone.bin","byteLength":36}],"bufferViews":[{"buffer":0,"byteLength":36}],"accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","min":[0,0,0],"max":[1,1,0]}],"meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}]}"#;
        for (name, content, tr, en) in [
            ("empty.stl", "", "dosya boş", "file is empty"),
            ("empty.dat", "", "dosya boş", "file is empty"),
            ("none.stl", "solid x\nendsolid x\n", "üçgen yok", "no triangles"),
            ("broken.glb", "not a model", "bozuk ya da glTF", "damaged or not glTF"),
            ("no_bin.gltf", gltf, ".bin", ".bin"),
            ("scene.k3d", "{\"objects\": 3}", "Kutta 3D sahnesi değil", "not a Kutta 3D scene"),
            ("newer.k3d", "{\"version\": 7}", "daha yeni", "newer version"),
            ("wing.k3d", r#"{"objects":[{"shape":{"Wing":{"breaks":[{"at":0.5},{"at":0.5}]}}}]}"#, "aynı yerde", "same place"),
            ("plane.xml", "<explane><Plane></Plane></explane>", "kanat yok", "no wing"),
            ("text.dat", "no numbers here\n", "en az üç nokta", "at least three"),
            ("missing.obj", "", "bulunamadı", "no such file"),
        ] {
            let path = folder.join(name);
            if name != "missing.obj" {
                fs::write(&path, content).unwrap();
            }
            let e = load(&path).unwrap_err();
            let (a, b) = (e.text(Lang::Turkish), e.text(Lang::English));
            println!("{a}\n{b}");
            assert!(a.contains(tr) && b.contains(en) && a.contains(name) && b.contains(name), "{a} | {b}");
        }
        fs::remove_dir_all(&folder).unwrap();
    }
}
