//! Files dropped on the window or chosen in a dialog, and where they go when they have been read.

use crate::{
    areas,
    shell::app::{Replace, Studio},
};
use k3d_core::{
    project::{
        files,
        import::{self, Reading},
        settings,
        setup::Extras,
    },
    text::Message,
};
use k3d_geom::scene::Scene;
use std::{
    path::{Path, PathBuf},
    sync::Arc,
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
    file: Reading,
    how: How,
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
        if files::extension(&path) == "eng" && self.scene().is_led_by_rocket() {
            return areas::take_motor(self, &path);
        }
        let has_place = self.selected_object().is_some_and(|o| areas::takes_outline(&o.shape));
        if how == How::Open && has_place && files::extension(&path) == "dat" {
            return self.import_section(&path);
        }
        self.imports.push_back(Import { file: Reading::start(path), how });
    }

    pub fn is_importing(&self) -> bool {
        !self.imports.is_empty()
    }

    /// Take over the files that have been read, in the order in which they came.
    pub fn finish_imports(&mut self) {
        while let Some(first) = self.imports.front() {
            let Some(result) = first.file.finished() else { return };
            let Some(Import { file: Reading { path, .. }, how }) = self.imports.pop_front() else { return };
            match result {
                Ok((scene, mut extras)) => {
                    settings::note_recent(&mut self.recent, &path);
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
        if how == How::Open && import::is_untouched_preset(self.scene(), self.file.as_deref()) {
            self.load_scene(scene, None, &extras);
            return self.show_message(Message::new(
                format!("{name}, değiştirilmemiş hazır sahnenin yerine açıldı."),
                format!("{name} was opened in place of the unchanged preset."),
            ));
        }
        (self.panels.start, self.panels.shock) = (false, false);
        let mut objects = scene.objects;
        import::put_beside(self.scene(), &mut objects);
        self.add_objects(objects);
        self.show_message(Message::new(
            format!("{name}, öteki nesnelerin yanına eklendi."),
            format!("{name} was added beside the other objects."),
        ));
    }

    /// A `.dat` file for the selected object: one step of undo.
    fn import_section(&mut self, path: &Path) {
        let Some(index) = self.selected else { return };
        let outline = match files::load_profile(path) {
            Ok(outline) => outline,
            Err(e) => return self.show_message(e),
        };
        let name = path.file_name().unwrap_or_default().to_string_lossy();
        let message = areas::take_outline(self, index, outline, &name);
        self.show_message(message);
    }
}
