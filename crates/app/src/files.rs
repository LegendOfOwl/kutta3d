//! Reading and writing files, with messages a user can act on.

use crate::{i18n::Message, metrics::Metrics};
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

pub const OPEN_EXTENSIONS: [&str; 7] = ["k3d", "afoil", "svg", "dat", "stl", "obj", "glb"];

pub fn extension(path: &Path) -> String {
    path.extension().and_then(|e| e.to_str()).unwrap_or_default().to_ascii_lowercase()
}

/// Files that hold a whole scene; the others hold objects to add to one.
pub fn is_scene(path: &Path) -> bool {
    matches!(extension(path).as_str(), "k3d" | "afoil")
}

fn cannot_read(path: &Path, detail: impl std::fmt::Display) -> Message {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    Message::new(format!("{name} okunamadı: {detail}"), format!("Could not read {name}: {detail}"))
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

pub fn save(scene: &Scene, path: &Path) -> Result<(), Message> {
    let json = scene.to_json();
    // JSON has no infinity: such a number is written as null and could never be read again.
    if Scene::from_json(&json).is_err() {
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
        "stl" | "obj" | "glb" => vec![Object::import_model(&name, path).map_err(fail)?],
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
    let no_outline = || Message::new("Dosyada kapalı bir kesit yok.", "The file has no closed outline.");
    let bytes = fs::read(path).map_err(|e| cannot_read(path, e))?;
    let points = match extension(path).as_str() {
        "dat" => profile::parse_dat(&String::from_utf8_lossy(&bytes)).ok_or_else(no_outline)?,
        "svg" => svg::outlines(&bytes).map_err(|e| cannot_read(path, e))?.into_iter().next().ok_or_else(no_outline)?,
        _ => return Err(no_outline()),
    };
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
    use k3d_geom::presets;

    fn data(name: &str) -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../geom/tests/data").join(name)
    }

    #[test]
    fn save_and_load_round_trip() {
        let path = std::env::temp_dir().join(format!("kutta3d-test-{}.k3d", std::process::id()));
        let scene = presets::get("airliner").unwrap();
        save(&scene, &path).unwrap();
        save(&scene, &path).unwrap(); // overwrites
        assert_eq!(load(&path).unwrap(), scene);
        // An invalid number leaves the good file alone.
        let mut broken = scene.clone();
        broken.objects[0].base.pos.x = f32::INFINITY;
        assert!(save(&broken, &path).is_err());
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
}
