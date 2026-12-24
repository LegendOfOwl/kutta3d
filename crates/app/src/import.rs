//! Files dropped on the window or chosen in a dialog. Large models take their time to read, so
//! that happens on a thread of its own; where they go is decided when they are there.

use crate::{
    actions::Edit,
    app::{Replace, Studio},
    files,
    i18n::Message,
    section_editor::Section,
    setup::Extras,
};
use glam::Vec3;
use k3d_geom::{
    presets,
    profile::Profile,
    scene::{Object, Scene, Shape},
    wing::WingParams,
};
use std::{
    path::{Path, PathBuf},
    sync::{Arc, mpsc},
};

#[derive(Clone, Copy, PartialEq)]
pub enum How {
    /// Whatever suits the file and the scene.
    Open,
    /// As the design that the scene is compared with.
    Beside,
    /// Always as another object.
    Add,
    /// In place of the scene; the question about unsaved changes has been answered.
    Replace,
}

pub struct Import {
    path: PathBuf,
    how: How,
    result: mpsc::Receiver<Result<(Scene, Extras), Message>>,
}

/// Nobody has touched the objects yet, so nothing is lost with them.
fn is_untouched_preset(scene: &Scene, file: Option<&Path>) -> bool {
    file.is_none() && presets::get(&scene.name).is_some_and(|p| p == *scene)
}

/// Move new objects next to the model along the span, clear of it. On a moving belt they stand at
/// the same height.
fn put_beside(scene: &Scene, objects: &mut Vec<Object>) {
    let new = Scene { objects: std::mem::take(objects), ..Default::default() };
    let bounds = (scene.bounds(), new.bounds());
    *objects = new.objects;
    let (Some((lo, hi)), Some((a, b))) = bounds else { return };
    let gap = 0.1 * (hi.z - lo.z).max(b.z - a.z);
    let by = Vec3::new(0.0, if scene.ground { lo.y - a.y } else { 0.0 }, hi.z + gap - a.z);
    for o in objects {
        o.base.pos += by;
        o.keys.iter_mut().for_each(|k| k.pose.pos += by);
    }
}

/// Whether an outline for the root is also one for the tip: they were the same until now.
fn same_at_the_tip(wing: &WingParams) -> bool {
    wing.tip.as_ref().is_none_or(|t| *t == wing.root)
}

/// Use an outline as the section of a wing. Returns whether the tip got it too.
fn give_section(wing: &mut WingParams, section: Option<Section>, outline: Profile) -> bool {
    match section {
        Some(Section::Tip) => wing.tip = Some(outline),
        Some(Section::Break(i)) if i < wing.breaks.len() => wing.breaks[i].section = Some(outline),
        None if same_at_the_tip(wing) => {
            wing.tip = None;
            wing.root = outline;
            return true;
        }
        _ => {
            // An unset tip follows the root, which is not what an open root editor promises.
            wing.root = outline;
        }
    }
    false
}

impl Studio {
    /// Open a scene, use an outline as a wing section, or bring in a model.
    pub fn import(&mut self, path: PathBuf) {
        self.import_as(path, How::Open);
    }

    pub fn import_as(&mut self, path: PathBuf, how: How) {
        if files::is_scene(&path) && !matches!(how, How::Replace | How::Beside) {
            return self.replace_scene(Replace::File(path));
        }
        let wing = matches!(self.selected_object().map(|o| &o.shape), Some(Shape::Wing(_) | Shape::Rotor(_)));
        if how == How::Open && wing && files::extension(&path) == "dat" {
            return self.import_section(&path);
        }
        let (sender, result) = mpsc::channel();
        let file = path.clone();
        std::thread::spawn(move || {
            let work = std::panic::catch_unwind(|| files::open(&file));
            let _ = sender.send(work.unwrap_or_else(|_| Err(files::damaged(&file))));
        });
        self.imports.push_back(Import { path, how, result });
    }

    pub fn is_importing(&self) -> bool {
        !self.imports.is_empty()
    }

    /// Take over the files that have been read, in the order in which they came.
    pub fn finish_imports(&mut self) {
        while let Some(first) = self.imports.front() {
            let result = match first.result.try_recv() {
                Ok(result) => result,
                Err(mpsc::TryRecvError::Empty) => return,
                Err(mpsc::TryRecvError::Disconnected) => Err(files::damaged(&first.path)),
            };
            let Some(Import { path, how, .. }) = self.imports.pop_front() else { return };
            match result {
                Ok((scene, mut extras)) => {
                    let note = extras.note.take();
                    self.take_in(scene, extras, &path, how);
                    if let Some(note) = note {
                        self.show_message(note);
                    }
                }
                Err(e) => self.show_message(e),
            }
        }
    }

    fn take_in(&mut self, scene: Scene, extras: Extras, path: &Path, how: How) {
        if how == How::Replace {
            let native = files::extension(path) == files::OPEN_EXTENSIONS[0];
            return self.load_scene(scene, native.then(|| path.to_owned()), &extras);
        }
        if how == How::Beside {
            // Its angle and air are those of A.
            return self.compare_with(Some(Arc::new(scene)));
        }
        let name = scene.name.clone();
        if how == How::Open && is_untouched_preset(self.scene(), self.file.as_deref()) {
            self.load_scene(scene, None, &extras);
            return self.show_message(Message::new(
                format!("{name}, değiştirilmemiş hazır sahnenin yerine açıldı."),
                format!("{name} was opened in place of the unchanged preset."),
            ));
        }
        let mut objects = scene.objects;
        put_beside(self.scene(), &mut objects);
        self.add_objects(objects);
        self.show_message(Message::new(
            format!("{name}, öteki nesnelerin yanına eklendi."),
            format!("{name} was added beside the other objects."),
        ));
    }

    /// A `.dat` file for the selected wing: one step of undo.
    fn import_section(&mut self, path: &Path) {
        let Some(index) = self.selected else { return };
        let outline = match files::load_profile(path) {
            Ok(outline) => outline,
            Err(e) => return self.show_message(e),
        };
        let name = path.file_name().unwrap_or_default().to_string_lossy();
        if let Shape::Rotor(_) = self.scene().objects[index].shape {
            self.set_section(Section::Root, outline);
            return self.show_message(Message::new(
                format!("{name} palın kesiti oldu. Geri almak için Ctrl+Z."),
                format!("{name} is now the section of the blade. Ctrl+Z takes it back."),
            ));
        }
        let open = self.chosen_section();
        let mut both = false;
        self.edit(Edit::Shape, |s| {
            if let Shape::Wing(wing) = &mut s.objects[index].shape {
                both = give_section(wing, open, outline.clone());
            }
        });
        if let Some(editor) = &mut self.section_editor {
            editor.reload(&outline);
        }
        self.select(Some(index));
        let (tr, en) = match open {
            _ if both => ("kanadın kök ve uç kesiti oldu", "is now the section of the wing at root and tip"),
            Some(Section::Tip) => ("kanadın uç kesiti oldu", "is now the section at the tip"),
            Some(Section::Break(_)) => ("seçili ara kesit oldu", "is now the section at the chosen break"),
            _ => ("kanadın kök kesiti oldu, uç değişmedi", "is now the section at the root, the tip is as before"),
        };
        self.show_message(Message::new(format!("{name} {tr}. Geri almak için Ctrl+Z."), format!("{name} {en}. Ctrl+Z takes it back.")));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> Vec<Object> {
        vec![Object::new("model", Shape::Ellipsoid { size: Vec3::new(3.0, 1.0, 2.0) })]
    }

    #[test]
    fn only_an_untouched_preset_gives_way() {
        for name in presets::NAMES {
            assert!(is_untouched_preset(&presets::get(name).unwrap(), None), "{name}");
        }
        let mut scene = presets::get("wing").unwrap();
        assert!(!is_untouched_preset(&scene, Some(Path::new("mine.k3d"))));
        scene.objects[0].ctl[0] = 5.0;
        assert!(!is_untouched_preset(&scene, None));
        // A model file that happens to be called like a preset.
        assert!(!is_untouched_preset(&Scene { name: "car".into(), objects: model(), ..Default::default() }, None));
    }

    #[test]
    fn a_model_lands_beside_the_others() {
        for name in ["wing", "car", "airliner"] {
            let mut scene = presets::get(name).unwrap();
            for _ in 0..2 {
                let (_, hi) = scene.bounds().unwrap();
                let mut objects = model();
                put_beside(&scene, &mut objects);
                let (a, _) = Scene { objects: objects.clone(), ..Default::default() }.bounds().unwrap();
                assert!(a.z > hi.z && a.z < hi.z + 1.0, "{name}: {} {}", a.z, hi.z);
                assert!(!scene.ground || (a.y - scene.bounds().unwrap().0.y).abs() < 1e-4);
                scene.objects.extend(objects);
            }
        }
    }

    #[test]
    fn an_outline_becomes_the_section() {
        let new = Profile::Naca("4412".into());
        let old = WingParams::default();
        let mut wing = old.clone();
        assert!(give_section(&mut wing, None, new.clone()) && wing.root == new && wing.tip.is_none());
        let mut wing = WingParams { tip: Some(old.root.clone()), ..old.clone() };
        assert!(give_section(&mut wing, None, new.clone()) && wing.root == new && wing.tip.is_none());
        let other = Some(Profile::Naca("0012".into()));
        let mut wing = WingParams { tip: other.clone(), ..old.clone() };
        assert!(!give_section(&mut wing, None, new.clone()) && wing.root == new && wing.tip == other);
        let mut wing = old.clone();
        assert!(!give_section(&mut wing, Some(Section::Tip), new.clone()) && wing.root == old.root && wing.tip == Some(new));
    }
}
