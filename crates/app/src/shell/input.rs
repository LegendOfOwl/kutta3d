//! Keyboard shortcuts.

use crate::{
    panels::section_editor,
    shell::{
        app::Studio,
        gizmo::Tool,
        import::How,
        timeline,
    },
};
use eframe::egui::*;
use k3d_core::flow::engine::{Deck, Playing};
use k3d_render::Field;
use std::f32::consts::FRAC_PI_2;

/// Just short of straight down, where the camera still has an up direction.
const TOP_VIEW_PITCH: f32 = 1.553;

impl Studio {
    /// Take key presses out of the input unless someone is typing. Otherwise egui would also
    /// use Tab to move the focus and the arrows to move whatever slider was clicked last.
    pub fn take_shortcut_keys(&mut self, ctx: &Context, input: &mut RawInput) {
        self.pressed_keys.clear();
        if ctx.text_edit_focused() || self.guarded.is_some() {
            return;
        }
        input.events.retain(|event| {
            let Event::Key { key, pressed: true, modifiers, .. } = event else { return true };
            self.pressed_keys.push((*key, *modifiers));
            // Escape also closes menus.
            *key == Key::Escape
        });
    }

    pub fn handle_shortcuts(&mut self) {
        for (key, modifiers) in std::mem::take(&mut self.pressed_keys) {
            let ctrl = modifiers.command || modifiers.ctrl;
            let covered = self.panels.start || self.panels.shock;
            if !ctrl && crate::areas::fast_shortcut(self, key) {
                continue;
            }
            if covered && !(ctrl && matches!(key, Key::O | Key::N) || matches!(key, Key::F11 | Key::Escape)) {
                continue;
            }
            if modifiers.command || modifiers.ctrl {
                self.file_shortcut(key, modifiers.shift);
            } else if covered || !self.flow_shortcut(key) {
                self.view_shortcut(key);
            }
        }
    }

    fn file_shortcut(&mut self, key: Key, shift: bool) {
        match key {
            // These would end a recording without a question.
            Key::Z | Key::Y | Key::D if !self.engine.is_live() => {}
            Key::Z if shift => self.redo(),
            Key::Z => self.undo(),
            Key::Y => self.redo(),
            Key::S => {
                self.save(shift);
            }
            Key::O => self.open_dialog(How::Open),
            Key::N => self.panels.start = true,
            Key::D => {
                if let Some(index) = self.selected {
                    self.duplicate_object(index);
                }
            }
            _ => {}
        }
    }

    /// Returns whether the key was used.
    fn flow_shortcut(&mut self, key: Key) -> bool {
        if !self.engine.is_live() {
            return self.tape_shortcut(key);
        }
        match key {
            Key::Space => self.playback.running ^= true,
            Key::N => {
                self.playback.running = false;
                self.playback.single_step = true;
            }
            Key::Period => self.engine.reset(),
            Key::ArrowUp | Key::ArrowRight => self.choose_alpha(self.engine.alpha.round() + 1.0),
            Key::ArrowDown | Key::ArrowLeft => self.choose_alpha(self.engine.alpha.round() - 1.0),
            Key::OpenBracket => self.set_speed(self.engine.speed - 0.005),
            Key::CloseBracket => self.set_speed(self.engine.speed + 0.005),
            Key::Tab => self.next_naca(),
            Key::L => self.engine.playing ^= true,
            Key::Delete => self.delete_selection(),
            _ => return false,
        }
        true
    }

    /// Keys that would change the flow do nothing while it is recorded, and move through a recording that plays.
    fn tape_shortcut(&mut self, key: Key) -> bool {
        let to = |p: &mut Playing, by: f32| p.at = (p.at + by).clamp(0.0, p.tape.seconds());
        match (key, &mut self.engine.deck) {
            (Key::Space, Deck::Playing(p)) => p.running ^= true,
            (Key::Period, Deck::Playing(p)) => p.at = 0.0,
            (Key::ArrowLeft, Deck::Playing(p)) => to(p, -1.0),
            (Key::ArrowRight, Deck::Playing(p)) => to(p, 1.0),
            (Key::Escape, Deck::Taking(_)) => {}
            (Key::B, _) => return false,
            (Key::Q, Deck::Playing(p)) if p.tape.has_cloud() => return false,
            (Key::Space | Key::N | Key::Period | Key::ArrowUp | Key::ArrowDown | Key::ArrowLeft | Key::ArrowRight, _) => {}
            (Key::OpenBracket | Key::CloseBracket | Key::Tab | Key::L | Key::Delete | Key::C | Key::W | Key::E | Key::R, _) => {}
            (Key::V | Key::S | Key::H | Key::P | Key::D | Key::Q, _) => {}
            _ => return false,
        }
        true
    }

    fn view_shortcut(&mut self, key: Key) {
        let view = &mut self.engine.view;
        match key {
            Key::V => cycle_slice(&mut view.slices.z),
            Key::S => view.streamlines.on ^= true,
            Key::H => view.air_grid.on ^= true,
            Key::P => view.drops.on ^= true,
            Key::B => view.smoke.on ^= true,
            Key::D => view.dye.on ^= true,
            Key::A => self.panels.analysis ^= true,
            Key::C => self.toggle_comparison(),
            Key::Q => view.vortices.on ^= true,
            Key::G => {
                let on = view.post.bloom == 0.0;
                self.set_glow(on);
            }
            Key::W => self.tool = Tool::Move,
            Key::E => self.tool = Tool::Rotate,
            Key::R => self.tool = Tool::Scale,
            Key::F => self.frame_models(),
            Key::Num1 => self.look_from(0.0, 0.0),
            Key::Num3 => self.look_from(FRAC_PI_2, 0.0),
            Key::Num7 => self.look_from(0.0, TOP_VIEW_PITCH),
            Key::F1 => self.panels.help ^= true,
            Key::F11 => self.toggle_fullscreen(),
            Key::Escape if self.panels.start => self.panels.start = false,
            Key::Escape if self.panels.shock => self.panels.start = true,
            Key::Escape => {
                if self.aiming {
                    self.aiming = false;
                } else if self.panels.help || self.panels.hidden {
                    self.panels.help = false;
                    self.panels.hidden = false;
                } else {
                    self.tool = Tool::Select;
                }
            }
            _ => {}
        }
    }

    fn look_from(&mut self, yaw: f32, pitch: f32) {
        self.engine.camera.yaw = yaw;
        self.engine.camera.pitch = pitch;
        self.frame_models();
    }

    /// The most specific thing that is selected: an outline node, a key, then the object.
    fn delete_selection(&mut self) {
        if self.section_editor.is_some() {
            section_editor::delete_selected_node(self);
        } else if self.panels.timeline && timeline::has_key_at_playhead(self) {
            timeline::delete_key(self);
        } else if let Some(index) = self.selected {
            self.remove_object(index);
        }
    }
}

/// Off, speed, pressure, vorticity, helicity, Q, off.
fn cycle_slice(slice: &mut k3d_render::Slice) {
    let next = match (slice.on, slice.field) {
        (false, _) => Some(Field::Speed),
        (true, Field::Speed) => Some(Field::Cp),
        (true, Field::Cp) => Some(Field::Vorticity),
        (true, Field::Vorticity) => Some(Field::Helicity),
        (true, Field::Helicity) => Some(Field::Q),
        (true, _) => None,
    };
    slice.on = next.is_some();
    slice.field = next.unwrap_or(slice.field);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_slice_key_goes_through_all_quantities_once() {
        let mut slice = k3d_render::Slice::default();
        let mut seen = vec![];
        loop {
            cycle_slice(&mut slice);
            if !slice.on {
                break;
            }
            seen.push(slice.field);
        }
        assert_eq!(seen, [Field::Speed, Field::Cp, Field::Vorticity, Field::Helicity, Field::Q]);
    }
}
