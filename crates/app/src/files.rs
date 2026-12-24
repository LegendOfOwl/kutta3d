//! Reading and writing files, with messages a user can act on.

use crate::{i18n::Message, metrics::Metrics, setup::Extras};
use k3d_geom::{
    afoil,
    profile::{self, Node, Profile},
    scene::{Object, Scene, Shape},
    svg,
};
use std::{
    fs,
    io::Write,
    path::{Path, PathBuf},
};

pub const OPEN_EXTENSIONS: [&str; 8] = ["k3d", "afoil", "svg", "dat", "stl", "obj", "glb", "gltf"];

pub fn extension(path: &Path) -> String {
    path.extension().and_then(|e| e.to_str()).unwrap_or_default().to_ascii_lowercase()
}

/// Files that hold a whole scene; the others hold objects to add to one.
pub fn is_scene(path: &Path) -> bool {
    matches!(extension(path).as_str(), "k3d" | "afoil")
}

fn cannot_read(path: &Path, detail: impl std::fmt::Display) -> Message {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    let (tr, en) = cause(path, &detail.to_string());
    Message::new(format!("{name} okunamadı: {tr}"), format!("Could not read {name}: {en}"))
}

/// For a file on which a library gave up without a word.
pub fn damaged(path: &Path) -> Message {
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
        "glTF: no scene" => known("içinde sahne yok.", "it holds no scene."),
        "SVG has no drawable outlines" => known("içinde çizilebilir bir dış hat yok.", "it holds no outline that can be drawn."),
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
                _ => ("bozuk ya da bu türde değil", "it is damaged or of another kind"),
            };
            (format!("{tr} ({detail})."), format!("{en} ({detail})."))
        }
    }
}

/// Write to a temporary file in the same folder first, so that a failure never damages the old one.
pub fn write_atomically(path: &Path, content: &[u8]) -> std::io::Result<()> {
    let mut temporary = path.as_os_str().to_owned();
    temporary.push(format!(".{}.tmp", std::process::id()));
    let temporary = PathBuf::from(temporary);
    let write = || -> std::io::Result<()> {
        let mut file = fs::File::create(&temporary)?;
        file.write_all(content)?;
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
    let scene = load(path)?;
    let text = (extension(path) == OPEN_EXTENSIONS[0]).then(|| fs::read_to_string(path).ok()).flatten();
    Ok((scene, text.map_or_else(Extras::default, |t| Extras::from_json(&t))))
}

/// Any supported file as a scene.
pub fn load(path: &Path) -> Result<Scene, Message> {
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
        "stl" | "obj" | "glb" | "gltf" => vec![Object::import_model(&name, path).map_err(fail)?],
        other => {
            return Err(Message::new(
                format!(".{other} dosyaları desteklenmiyor. Açılabilenler: {}", OPEN_EXTENSIONS.join(", ")),
                format!(".{other} files are not supported. These are: {}", OPEN_EXTENSIONS.join(", ")),
            ));
        }
    };
    Ok(Scene { name, objects, ..Default::default() })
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

/// The polar of the flow simulation as CSV; the comment lines say how far to trust it.
pub fn polar_csv(metrics: &Metrics, re: f32, cells_per_chord: f32) -> String {
    let mut out = format!(
        "# Kutta 3D, Re {re:.0}, {cells_per_chord:.0} cells per chord\n# Source of all columns: flow simulation. CD is qualitative at this resolution\nalpha_deg,CL_simulation,CD_simulation,Cm_simulation\n"
    );
    for (alpha, p) in &metrics.polar {
        out.push_str(&format!("{alpha},{:.4},{:.4},{:.4}\n", p.cl, p.cd, p.cm));
    }
    out
}

pub fn history_csv(metrics: &Metrics) -> String {
    let mut out = String::from("# Source of all columns: flow simulation. CD is qualitative\nchord_passages,CL_simulation,CD_simulation\n");
    for [time, cl, cd] in &metrics.history {
        out.push_str(&format!("{time:.3},{cl:.4},{cd:.4}\n"));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{camera_path::CameraKey, i18n::Lang, setup::Setup};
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
            camera_path: vec![camera, CameraKey { t: 2.5, yaw: 40.1, ..camera }],
        };
        let extras = Extras { setup: Some(setup), camera: Some(camera), analysis: Some(crate::panels::analysis::Page::Span) };
        let save = |scene: &Scene, path: &Path| super::save(scene, &extras, path);
        save(&scene, &path).unwrap();
        save(&scene, &path).unwrap(); // overwrites
        assert_eq!(open(&path).unwrap(), (scene.clone(), extras.clone()));
        // An invalid number leaves the good file alone.
        let mut broken = scene.clone();
        broken.objects[0].base.pos.x = f32::INFINITY;
        assert!(save(&broken, &path).is_err());
        let wild = Extras { setup: Some(Setup { re: f32::NAN, ..Default::default() }), camera: None, analysis: None };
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
        let new = Extras { setup: Some(Setup::default()), camera: None, analysis: None }.append_to(old.clone());
        assert_eq!(Scene::from_json(&new).unwrap(), scene);
        assert_eq!(serde_json::from_str::<serde_json::Value>(&new).unwrap()["version"], 1);
        assert_eq!(Extras::default().append_to(old.clone()), old);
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
