//! What the program remembers between runs: language, window, grid resolution, layers. A small JSON
//! file in the user's configuration folder. Anything missing or unreadable falls back to defaults.

use crate::project::files;
use k3d_render::ViewSettings;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use serde_json::{Value, json};
use std::path::{Path, PathBuf};

/// What the first start found out about the graphics card, see tuning.rs.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
pub struct Measured {
    /// Another card is measured again.
    pub card: String,
    pub million_cells: u32,
    pub sharpness: f32,
}

#[derive(Clone, Default, PartialEq, Debug)]
pub struct Settings {
    pub english: Option<bool>,
    /// Only when the user chose a resolution.
    pub million_cells: Option<u32>,
    pub measured: Option<Measured>,
    /// Size in window points when neither maximized nor full screen.
    pub window: Option<[f32; 2]>,
    pub maximized: bool,
    /// Layers for blunt bodies and for wings.
    pub looks: [Option<ViewSettings>; 2],
    /// Files opened or saved last, the newest first.
    pub recent: Vec<PathBuf>,
    /// Headings that the user left open.
    pub open: Vec<String>,
}

/// So many files are remembered.
const RECENT: usize = 8;

/// Put a file in front of the others.
pub fn note_recent(recent: &mut Vec<PathBuf>, path: &Path) {
    let path = std::path::absolute(path).unwrap_or_else(|_| path.to_owned());
    recent.retain(|p| *p != path);
    recent.insert(0, path);
    recent.truncate(RECENT);
}

impl Settings {
    pub fn load() -> Self {
        settings_file().map(|path| Self::read(&path)).unwrap_or_default()
    }

    /// Failure is reported on the console only: the user is closing the window.
    pub fn save(&self) {
        let Some(path) = settings_file() else { return };
        if let Err(e) = self.write(&path) {
            eprintln!("could not save the settings: {e}");
        }
    }

    fn read(path: &Path) -> Self {
        let text = std::fs::read_to_string(path).unwrap_or_default();
        let all: Value = serde_json::from_str(&text).unwrap_or_default();
        // Field by field, so that one that a newer or older version wrote differently costs only itself.
        fn field<T: DeserializeOwned>(all: &Value, name: &str) -> Option<T> {
            serde_json::from_value(all.get(name)?.clone()).ok()
        }
        let size_is_sane = |size: &[f32; 2]| size.iter().all(|n| (100.0..=16384.0).contains(n));
        Settings {
            english: field(&all, "english"),
            million_cells: field(&all, "million_cells"),
            measured: field(&all, "measured").filter(|m: &Measured| (0.3..=1.0).contains(&m.sharpness)),
            window: field(&all, "window").filter(size_is_sane),
            maximized: field(&all, "maximized").unwrap_or(false),
            looks: ["body_layers_3", "wing_layers_3"].map(|name| field(&all, name).filter(is_finite)),
            recent: field(&all, "recent").map(|r: Vec<PathBuf>| r.into_iter().take(RECENT).collect()).unwrap_or_default(),
            open: field(&all, "open").unwrap_or_default(),
        }
    }

    fn write(&self, path: &Path) -> std::io::Result<()> {
        if let Some(folder) = path.parent() {
            std::fs::create_dir_all(folder)?;
        }
        let all = json!({
            "english": self.english,
            "million_cells": self.million_cells,
            "measured": self.measured,
            "window": self.window,
            "maximized": self.maximized,
            // Renamed when the defaults changed, so that the old ones do not stick.
            "body_layers_3": self.looks[0],
            "wing_layers_3": self.looks[1],
            // A path that is no text is not worth a failure.
            "recent": self.recent.iter().filter_map(|p| p.to_str()).collect::<Vec<_>>(),
            "open": self.open,
        });
        files::write_atomically(path, format!("{all:#}").as_bytes())
    }
}

/// JSON has no infinity: a value too large for f32 becomes null on the way back and is refused.
fn is_finite(view: &ViewSettings) -> bool {
    serde_json::to_value(view).and_then(serde_json::from_value::<ViewSettings>).is_ok()
}

fn settings_file() -> Option<PathBuf> {
    let folder = |variable: &str| std::env::var_os(variable).filter(|v| !v.is_empty()).map(PathBuf::from);
    let config = if cfg!(windows) {
        folder("APPDATA")
    } else if cfg!(target_os = "macos") {
        folder("HOME").map(|home| home.join("Library/Application Support"))
    } else {
        folder("XDG_CONFIG_HOME").or_else(|| Some(folder("HOME")?.join(".config")))
    };
    Some(config?.join("kutta3d").join("settings.json"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_and_damage() {
        let folder = std::env::temp_dir().join(format!("kutta3d-settings-{}", std::process::id()));
        let path = folder.join("new folder").join("settings.json");
        assert_eq!(Settings::read(&path), Settings::default());

        let mut view = ViewSettings::default();
        view.streamlines.on = true;
        let settings = Settings {
            english: Some(true),
            million_cells: Some(8),
            measured: Some(Measured { card: "A card (vulkan)".into(), million_cells: 1, sharpness: 0.5 }),
            window: Some([1300.0, 800.0]),
            maximized: true,
            looks: [None, Some(view)],
            recent: vec![folder.join("uçak.k3d")],
            open: vec!["tunnel".into()],
        };
        settings.write(&path).unwrap();
        settings.write(&path).unwrap(); // overwrites
        assert_eq!(Settings::read(&path), settings);

        // A damaged field costs only itself, a damaged file everything.
        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::write(&path, text.replace("\"million_cells\": 8", "\"million_cells\": \"many\"")).unwrap();
        assert_eq!(Settings::read(&path), Settings { million_cells: None, ..settings.clone() });
        std::fs::write(&path, text.replace("\"exposure\": 1.0", "\"exposure\": 1e300")).unwrap();
        assert_eq!(Settings::read(&path).looks, [None, None]);
        std::fs::write(&path, text.replace("1300.0", "-3.0")).unwrap();
        assert_eq!(Settings::read(&path).window, None);
        for broken in ["", "{", "[1, 2]", "null", &text[..text.len() / 2]] {
            std::fs::write(&path, broken).unwrap();
            assert_eq!(Settings::read(&path), Settings::default());
        }
        std::fs::remove_dir_all(&folder).unwrap();
    }

    #[test]
    fn the_newest_file_comes_first_and_once() {
        let mut recent = vec![];
        let folder = std::env::temp_dir();
        for i in 0..12 {
            note_recent(&mut recent, &folder.join(format!("{}.k3d", i % 10)));
        }
        assert_eq!(recent.len(), RECENT);
        assert_eq!(recent[..3], ["1.k3d", "0.k3d", "9.k3d"].map(|n| folder.join(n)));
    }

    #[test]
    fn layers_saved_before_there_were_palettes_still_load() {
        let mut old = serde_json::to_value(ViewSettings { palette: k3d_render::Palette::RedBlue, ..Default::default() }).unwrap();
        assert_eq!(serde_json::from_value::<ViewSettings>(old.clone()).unwrap().palette, k3d_render::Palette::RedBlue);
        old.as_object_mut().unwrap().remove("palette").unwrap();
        old.as_object_mut().unwrap().remove("air_grid").unwrap();
        old.as_object_mut().unwrap().remove("drops").unwrap();
        assert_eq!(serde_json::from_value::<ViewSettings>(old).unwrap(), ViewSettings::default());
    }
}
