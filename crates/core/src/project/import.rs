//! Files that come into a scene. Large models take their time to read, so that happens on a thread of its
//! own; where they go is decided when they are there.

use crate::{
    project::{files, section::Section, setup::Extras},
    text::Message,
};
use glam::Vec3;
use k3d_geom::{
    presets,
    profile::Profile,
    scene::{Object, Scene},
    wing::WingParams,
};
use std::{
    path::{Path, PathBuf},
    sync::mpsc,
};

/// A file on its way in.
pub struct Reading {
    pub path: PathBuf,
    result: mpsc::Receiver<Result<(Scene, Extras), Message>>,
}

impl Reading {
    pub fn start(path: PathBuf) -> Self {
        let (sender, result) = mpsc::channel();
        let file = path.clone();
        std::thread::spawn(move || {
            let work = std::panic::catch_unwind(|| files::open(&file));
            let _ = sender.send(work.unwrap_or_else(|_| Err(files::damaged(&file))));
        });
        Reading { path, result }
    }

    /// None while it is being read.
    pub fn finished(&self) -> Option<Result<(Scene, Extras), Message>> {
        match self.result.try_recv() {
            Ok(result) => Some(result),
            Err(mpsc::TryRecvError::Empty) => None,
            Err(mpsc::TryRecvError::Disconnected) => Some(Err(files::damaged(&self.path))),
        }
    }
}

/// Nobody has touched the objects yet, so nothing is lost with them.
pub fn is_untouched_preset(scene: &Scene, file: Option<&Path>) -> bool {
    file.is_none() && presets::get(&scene.name).is_some_and(|p| p == *scene)
}

/// Move new objects next to the model along the span, clear of it. On a moving belt they stand at
/// the same height.
pub fn put_beside(scene: &Scene, objects: &mut Vec<Object>) {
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
pub fn give_section(wing: &mut WingParams, section: Option<Section>, outline: Profile) -> bool {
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

#[cfg(test)]
mod tests {
    use super::*;
    use k3d_geom::scene::Shape;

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
