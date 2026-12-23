//! Undo and redo by whole-scene snapshots. Snapshots share memory until they are edited.

use k3d_geom::scene::Scene;
use std::sync::Arc;

const MAX_UNDO: usize = 100;

pub struct History {
    pub scene: Arc<Scene>,
    saved: Arc<Scene>,
    undo: Vec<Arc<Scene>>,
    redo: Vec<Arc<Scene>>,
    /// The last edit came from a drag that is still going on.
    dragging: bool,
}

impl History {
    pub fn new(scene: Arc<Scene>) -> Self {
        History { scene: scene.clone(), saved: scene, undo: vec![], redo: vec![], dragging: false }
    }

    pub fn is_dirty(&self) -> bool {
        !Arc::ptr_eq(&self.saved, &self.scene) && self.saved != self.scene
    }

    pub fn mark_saved(&mut self) {
        self.saved = self.scene.clone();
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    /// Change the scene. All edits of one drag become a single undo step.
    pub fn edit(&mut self, during_drag: bool, change: impl FnOnce(&mut Scene)) {
        if !(self.dragging && during_drag) {
            self.undo.push(self.scene.clone());
            if self.undo.len() > MAX_UNDO {
                self.undo.remove(0);
            }
        }
        self.dragging = during_drag;
        self.redo.clear();
        change(Arc::make_mut(&mut self.scene));
    }

    pub fn end_drag(&mut self) {
        self.dragging = false;
    }

    /// Returns false when there is nothing to undo.
    pub fn undo(&mut self) -> bool {
        self.dragging = false;
        let Some(earlier) = self.undo.pop() else { return false };
        self.redo.push(std::mem::replace(&mut self.scene, earlier));
        true
    }

    pub fn redo(&mut self) -> bool {
        self.dragging = false;
        let Some(later) = self.redo.pop() else { return false };
        self.undo.push(std::mem::replace(&mut self.scene, later));
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_drag_is_one_step() {
        let mut h = History::new(Default::default());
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
        let mut h = History::new(Default::default());
        h.edit(true, |s| s.loop_len = 1.0);
        h.end_drag();
        h.edit(true, |s| s.loop_len = 2.0);
        assert!(h.undo() && h.scene.loop_len == 1.0);
    }
}
