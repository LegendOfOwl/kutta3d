//! Undo and redo by snapshots of the whole scene and its setup. They share memory until edited.

use crate::project::setup::Setup;
use k3d_geom::scene::Scene;
use std::sync::Arc;

const MAX_UNDO: usize = 100;

#[derive(Clone)]
struct Snapshot {
    scene: Arc<Scene>,
    setup: Arc<Setup>,
    beside: Option<Arc<Scene>>,
}

/// Equal files. The design beside is not part of one.
impl PartialEq for Snapshot {
    fn eq(&self, o: &Self) -> bool {
        self.setup == o.setup && (Arc::ptr_eq(&self.scene, &o.scene) || self.scene == o.scene)
    }
}

pub struct History {
    pub scene: Arc<Scene>,
    pub setup: Arc<Setup>,
    /// The frozen design B of a comparison. Undo and redo cover it as well.
    pub beside: Option<Arc<Scene>>,
    saved: Snapshot,
    undo: Vec<Snapshot>,
    redo: Vec<Snapshot>,
    /// The last edit came from a drag that is still going on.
    dragging: bool,
}

impl History {
    pub fn new(scene: Arc<Scene>, setup: Setup) -> Self {
        let setup = Arc::new(setup);
        let saved = Snapshot { scene: scene.clone(), setup: setup.clone(), beside: None };
        History { scene, setup, beside: None, saved, undo: vec![], redo: vec![], dragging: false }
    }

    fn now(&self) -> Snapshot {
        Snapshot { scene: self.scene.clone(), setup: self.setup.clone(), beside: self.beside.clone() }
    }

    pub fn is_dirty(&self) -> bool {
        self.saved != self.now()
    }

    /// Only the attitude differs from what was saved or loaded.
    pub fn only_turned(&self) -> bool {
        let same = Setup { alpha: self.saved.setup.alpha, beta: self.saved.setup.beta, ..(*self.setup).clone() };
        same == *self.saved.setup && (Arc::ptr_eq(&self.scene, &self.saved.scene) || self.scene == self.saved.scene)
    }

    pub fn mark_saved(&mut self) {
        self.saved = self.now();
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    /// Change the scene. All edits of one drag become a single undo step.
    pub fn edit(&mut self, during_drag: bool, change: impl FnOnce(&mut Scene)) {
        self.step(during_drag);
        change(Arc::make_mut(&mut self.scene));
    }

    /// The same for the setup, which has changed already.
    pub fn record(&mut self, during_drag: bool, setup: Setup) {
        self.step(during_drag);
        self.setup = Arc::new(setup);
    }

    /// Freeze another design beside the scene, or none.
    pub fn set_beside(&mut self, design: Option<Arc<Scene>>) {
        self.step(false);
        self.beside = design;
    }

    /// The scene and the design beside it change places. Returns false without one.
    pub fn swap(&mut self) -> bool {
        let Some(design) = self.beside.clone() else { return false };
        self.step(false);
        self.beside = Some(std::mem::replace(&mut self.scene, design));
        true
    }

    fn step(&mut self, during_drag: bool) {
        if !(self.dragging && during_drag) {
            self.undo.push(self.now());
            if self.undo.len() > MAX_UNDO {
                self.undo.remove(0);
            }
        }
        self.dragging = during_drag;
        self.redo.clear();
    }

    /// Something other than the user changed the setup: no undo step, nothing to save.
    pub fn adopt(&mut self, setup: Setup) {
        let was_saved = !self.is_dirty();
        self.setup = Arc::new(setup);
        if was_saved {
            self.mark_saved();
        }
    }

    pub fn end_drag(&mut self) {
        self.dragging = false;
    }

    /// Returns false when there is nothing to undo.
    pub fn undo(&mut self) -> bool {
        self.dragging = false;
        let Some(earlier) = self.undo.pop() else { return false };
        self.redo.push(self.now());
        (self.scene, self.setup, self.beside) = (earlier.scene, earlier.setup, earlier.beside);
        true
    }

    pub fn redo(&mut self) -> bool {
        self.dragging = false;
        let Some(later) = self.redo.pop() else { return false };
        self.undo.push(self.now());
        (self.scene, self.setup, self.beside) = (later.scene, later.setup, later.beside);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn history() -> History {
        History::new(Default::default(), Setup::default())
    }

    #[test]
    fn one_drag_is_one_step() {
        let mut h = history();
        for x in 1..8 {
            h.edit(true, |s| s.loop_len = x as f32);
        }
        h.end_drag();
        h.edit(false, |s| s.ground = true);
        assert!(h.is_dirty());
        assert!(h.undo() && h.scene.loop_len == 7.0 && !h.scene.ground);
        assert!(h.undo() && !h.is_dirty());
        assert!(!h.undo());
        assert!(h.redo() && h.scene.loop_len == 7.0);
        h.mark_saved();
        assert!(!h.is_dirty());
        h.edit(false, |s| s.loop_len = 1.0);
        assert!(!h.can_redo());
    }

    #[test]
    fn two_drags_are_two_steps() {
        let mut h = history();
        h.edit(true, |s| s.loop_len = 1.0);
        h.end_drag();
        h.edit(true, |s| s.loop_len = 2.0);
        assert!(h.undo() && h.scene.loop_len == 1.0);
    }

    /// Freezing, replacing and dropping B are steps of undo, but nothing to save.
    #[test]
    fn the_design_beside_is_part_of_it() {
        let mut h = history();
        let length = |h: &History| h.beside.as_ref().map(|b| b.loop_len);
        h.set_beside(Some(h.scene.clone()));
        assert!(!h.is_dirty() && length(&h) == Some(0.0));
        h.edit(false, |s| s.loop_len = 3.0);
        assert!(h.is_dirty() && length(&h) == Some(0.0) && h.scene.loop_len == 3.0);
        h.set_beside(Some(h.scene.clone()));
        h.set_beside(None);
        assert!(h.undo() && length(&h) == Some(3.0));
        assert!(h.undo() && length(&h) == Some(0.0) && h.scene.loop_len == 3.0);
        assert!(h.undo() && h.scene.loop_len == 0.0 && length(&h) == Some(0.0) && !h.is_dirty());
        assert!(h.undo() && h.beside.is_none() && !h.undo());
        assert!(h.redo() && h.redo() && h.redo() && length(&h) == Some(3.0) && h.redo() && h.beside.is_none());
        // Swapped twice is as before, and each time is one step.
        assert!(!h.swap() && h.undo() && h.undo() && h.swap());
        assert!(h.scene.loop_len == 0.0 && length(&h) == Some(3.0) && !h.is_dirty());
        assert!(h.undo() && h.scene.loop_len == 3.0 && length(&h) == Some(0.0) && h.redo() && h.swap());
        h.edit(false, |s| s.loop_len = 5.0);
        assert!(h.scene.loop_len == 5.0 && length(&h) == Some(0.0) && h.undo() && h.scene.loop_len == 3.0);
    }

    #[test]
    fn the_angle_is_part_of_it() {
        let mut h = history();
        let at = |alpha: f32| Setup { alpha, ..Default::default() };
        for a in 1..=9 {
            h.record(true, at(a as f32));
        }
        h.end_drag();
        assert!(h.is_dirty() && h.only_turned());
        let scene = h.scene.clone();
        h.record(true, at(12.0));
        h.end_drag();
        h.edit(false, |s| s.ground = true);
        assert!(h.is_dirty() && !h.only_turned() && h.undo() && h.setup.alpha == 12.0 && !h.scene.ground);
        // Undoing an angle leaves the very scene in place, so nothing is built again.
        assert!(h.undo() && h.setup.alpha == 9.0 && Arc::ptr_eq(&h.scene, &scene));
        assert!(h.undo() && h.setup.alpha == 0.0 && !h.is_dirty() && !h.undo());
        assert!(h.redo() && h.redo() && h.redo() && h.scene.ground && h.setup.alpha == 12.0);
        // What a demo leaves behind is not the user's work.
        let mut h = history();
        h.adopt(at(3.0));
        assert!(!h.is_dirty() && !h.can_undo());
        h.record(false, at(4.0));
        h.adopt(at(5.0));
        assert!(h.is_dirty());
    }
}
