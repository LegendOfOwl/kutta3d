//! The animation timeline: one row per object, keys to drag, a playhead to scrub.

use crate::{actions::Edit, app::Studio, theme};
use eframe::egui::*;
use k3d_geom::scene::{Key, Object, Pose, Scene};

/// Keys and the playhead snap to this many per second.
const SNAPS_PER_SECOND: f32 = 20.0;
/// Two keys closer than this are the same key, as in the scene model.
const SAME_KEY: f32 = 1e-3;
const NAME_WIDTH: f32 = 120.0;
const RULER_HEIGHT: f32 = 24.0;
const ROW_HEIGHT: f32 = 24.0;
const KEY_RADIUS: f32 = 5.5;
const FIRST_LOOP_SECONDS: f32 = 4.0;

#[derive(Default)]
pub struct TimelineState {
    /// Editing a pose between keys creates a key there.
    pub auto_key: bool,
    /// Object and current time of the key being dragged.
    dragged: Option<(usize, f32)>,
    clipboard: Option<(Pose, Vec<f32>)>,
}

impl TimelineState {
    pub fn cancel_drag(&mut self) {
        self.dragged = None;
    }
}

// ---- keys ----

pub fn snap(time: f32, length: f32) -> f32 {
    ((time * SNAPS_PER_SECOND).round() / SNAPS_PER_SECOND).clamp(0.0, length)
}

fn key_at(object: &Object, time: f32) -> Option<&Key> {
    object.keys.iter().find(|k| (k.t - time).abs() < SAME_KEY)
}

pub fn has_key(object: &Object, time: f32) -> bool {
    key_at(object, time).is_some()
}

/// Keys need a loop to play in.
pub fn ensure_loop(scene: &mut Scene) {
    if scene.loop_len <= 0.0 {
        scene.loop_len = FIRST_LOOP_SECONDS;
    }
}

/// Stop at a round time near the playhead and return it.
pub fn stop_for_new_key(app: &mut Studio) -> f32 {
    app.engine.playing = false;
    let length = app.scene().loop_len;
    let time = snap(app.engine.playhead, if length > 0.0 { length } else { f32::MAX });
    app.engine.playhead = time;
    time
}

/// Between keys a pose is interpolated and cannot be edited, unless auto-key makes a new key.
pub fn can_edit_pose(object: &Object, time: f32, auto_key: bool) -> bool {
    object.keys.is_empty() || auto_key || has_key(object, time)
}

/// Write a pose to the key at `time`, to a new key, or to the rest pose, in that order.
pub fn edit_pose(object: &mut Object, time: f32, auto_key: bool, pose: Pose, ctl: Vec<f32>) {
    if let Some(key) = object.keys.iter_mut().find(|k| (k.t - time).abs() < SAME_KEY) {
        key.pose = pose;
        key.ctl = ctl;
    } else if auto_key {
        object.set_key(Key { t: time, pose, ctl, smooth: true });
    } else if object.keys.is_empty() {
        object.base = pose;
        object.ctl = ctl;
    }
}

/// Move a key in time. Refuses to land on another key.
fn move_key(object: &mut Object, from: f32, to: f32) -> bool {
    if has_key(object, to) {
        return false;
    }
    let Some(mut key) = key_at(object, from).cloned() else { return false };
    object.delete_key(from);
    key.t = to;
    object.set_key(key);
    true
}

pub fn has_key_at_playhead(app: &Studio) -> bool {
    app.selected_object().is_some_and(|o| has_key(o, app.engine.playhead))
}

pub fn delete_key(app: &mut Studio) {
    let (time, Some(index)) = (app.engine.playhead, app.selected) else { return };
    if has_key_at_playhead(app) {
        app.timeline.cancel_drag();
        app.edit(Edit::Pose, |s| {
            let object = &mut s.objects[index];
            // The last key becomes the rest pose, so the object does not jump.
            if let [last] = &object.keys[..] {
                (object.base, object.ctl) = (last.pose, last.ctl.clone());
            }
            object.delete_key(time);
        });
    }
}

fn add_key(app: &mut Studio) {
    let Some(index) = app.selected else { return };
    let time = stop_for_new_key(app);
    app.edit(Edit::Pose, |s| {
        ensure_loop(s);
        let object = &mut s.objects[index];
        let (pose, ctl) = object.pose_at(time);
        object.set_key(Key { t: time, pose, ctl, smooth: true });
    });
}

fn set_playhead(app: &mut Studio, time: f32) {
    app.engine.playing = false;
    if app.engine.playhead != time {
        app.engine.playhead = time;
        app.engine.pose_jumped();
    }
}

// ---- panel ----

pub fn show(app: &mut Studio, ui: &mut Ui) {
    controls(app, ui);
    ui.add_space(2.0);
    ScrollArea::vertical().id_salt("timeline rows").auto_shrink([false, false]).show(ui, |ui| tracks(app, ui));
}

fn controls(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    ui.horizontal_wrapped(|ui| {
        theme::heading(ui, l.t("Zaman çizelgesi", "Timeline"));
        theme::gap(ui);
        let animated = app.scene().loop_len > 0.0;
        let label = if app.engine.playing && animated { l.t("Duraklat", "Pause") } else { l.t("Oynat", "Play") };
        if theme::button_if(ui, animated, label).on_hover_text("L").clicked() {
            app.engine.playing ^= true;
            app.playback.running |= app.engine.playing;
        }
        ui.monospace(app.lang.digits(format!("{:5.2} s", app.engine.playhead)));
        theme::gap(ui);
        key_controls(app, ui);
        theme::gap(ui);
        pose_clipboard(app, ui);
        theme::gap(ui);
        loop_length(app, ui);
    });
}

fn key_controls(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let help = l.t("Şimdiki duruşu oynatma çizgisinin olduğu ana yaz", "Store the current pose at the playhead");
    if theme::button_if(ui, app.selected.is_some(), l.t("Anahtar ekle", "Add key")).on_hover_text(help).clicked() {
        add_key(app);
    }
    let time = app.engine.playhead;
    let on_key = has_key_at_playhead(app);
    if theme::button_if(ui, on_key, l.t("Anahtarı sil", "Delete key")).on_hover_text("Delete").clicked() {
        delete_key(app);
    }
    let mut smooth = app.selected_object().and_then(|o| key_at(o, time)).is_some_and(|k| k.smooth);
    let toggle = Checkbox::new(&mut smooth, l.t("Yumuşak", "Smooth"));
    let help = l.t("Sonraki anahtara yumuşak geçiş", "Ease toward the next key");
    let toggled = ui.add_enabled(on_key, toggle).on_hover_text(help);
    theme::mark(ui, l.t("Yumuşak", "Smooth"), toggled.rect);
    if toggled.changed()
        && let Some(index) = app.selected
    {
        app.edit(Edit::Pose, |s| {
            for key in s.objects[index].keys.iter_mut().filter(|k| (k.t - time).abs() < SAME_KEY) {
                key.smooth = smooth;
            }
        });
    }
    theme::checkbox(ui, &mut app.timeline.auto_key, l.t("Otomatik anahtar", "Auto-key")).on_hover_text(l.t(
        "Anahtarlar arasında yapılan her değişiklik yeni bir anahtar oluşturur.",
        "Every change between keys creates a new key.",
    ));
}

fn pose_clipboard(app: &mut Studio, ui: &mut Ui) {
    let l = app.lang;
    let selected = app.selected.is_some();
    let help = l.t("Duruşu kopyala", "Copy the pose");
    if theme::button_if(ui, selected, l.t("Kopyala", "Copy")).on_hover_text(help).clicked() {
        app.timeline.clipboard = app.selected_object().map(|o| o.pose_at(app.engine.playhead));
    }
    let can_paste = selected && app.timeline.clipboard.is_some();
    if theme::button_if(ui, can_paste, l.t("Yapıştır", "Paste")).clicked()
        && let Some((pose, ctl)) = app.timeline.clipboard.clone()
    {
        app.set_pose(pose, ctl);
    }
}

fn loop_length(app: &mut Studio, ui: &mut Ui) {
    let mut length = app.scene().loop_len;
    ui.label(app.lang.t("Döngü", "Loop"));
    let field = DragValue::new(&mut length).range(0.0..=600.0).speed(0.05).fixed_decimals(1).suffix(" s").custom_parser(theme::parse_number);
    if ui.add(field.update_while_editing(false)).changed() {
        app.engine.playhead = app.engine.playhead.min(length);
        app.edit(Edit::Pose, |s| s.loop_len = length);
        // Also when the worker was busy and the edit is not on screen yet.
        app.engine.pose_jumped();
    }
}

/// Converts between time and x on screen.
#[derive(Clone, Copy)]
struct TimeAxis {
    left: f32,
    width: f32,
    seconds: f32,
}

impl TimeAxis {
    fn x(self, time: f32) -> f32 {
        self.left + time / self.seconds * self.width
    }

    fn time(self, x: f32) -> f32 {
        (x - self.left) / self.width * self.seconds
    }

    /// Distance of labelled ticks: 1, 2 or 5 times a power of ten, at least 60 points apart.
    fn tick(self) -> f32 {
        let least = 60.0 / self.width * self.seconds;
        let decade = 10f32.powf(least.log10().floor());
        [1.0, 2.0, 5.0, 10.0].into_iter().map(|m| m * decade).find(|t| *t >= least).unwrap_or(least)
    }
}

fn tracks(app: &mut Studio, ui: &mut Ui) {
    // Keeps the objects readable while `app` changes; an edit makes a new scene.
    let scene = app.history.scene.clone();
    let objects = &scene.objects;
    let last_key = objects.iter().flat_map(|o| o.keys.iter().map(|k| k.t)).fold(0.0, f32::max);
    let seconds = app.scene().loop_len.max(last_key).max(1.0);
    let size = vec2(ui.available_width(), RULER_HEIGHT + ROW_HEIGHT * objects.len() as f32);
    let (rect, response) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let axis = TimeAxis { left: rect.left() + NAME_WIDTH, width: rect.width() - NAME_WIDTH - 14.0, seconds };
    let row_y = |row: usize| rect.top() + RULER_HEIGHT + ROW_HEIGHT * (row as f32 + 0.5);

    interact(app, ui, &response, axis, objects, &row_y);
    draw_rows(app, ui, rect, objects, &row_y);
    draw_ruler(ui, rect, axis);
    draw_keys(app, ui, axis, objects, &row_y);
    let x = axis.x(app.engine.playhead);
    let ruler = rect.top() + RULER_HEIGHT;
    ui.painter().vline(x, ruler - 5.0..=rect.bottom(), Stroke::new(1.5, theme::ACCENT));
    let head = vec![pos2(x - 5.0, ruler - 6.0), pos2(x + 5.0, ruler - 6.0), pos2(x, ruler)];
    ui.painter().add(Shape::convex_polygon(head, theme::ACCENT, Stroke::NONE));
    theme::mark(ui, "playhead", Rect::from_center_size(pos2(x, rect.top() + 6.0), Vec2::ZERO));
}

fn interact(
    app: &mut Studio,
    ui: &Ui,
    response: &Response,
    axis: TimeAxis,
    objects: &[Object],
    row_y: &impl Fn(usize) -> f32,
) {
    let key_under = |p: Pos2| {
        objects.iter().enumerate().find_map(|(row, object)| {
            let near = |k: &&Key| pos2(axis.x(k.t), row_y(row)).distance(p) < KEY_RADIUS + 4.0;
            object.keys.iter().find(near).map(|k| (row, k.t))
        })
    };
    let Some(pointer) = response.interact_pointer_pos() else {
        app.timeline.dragged = None;
        return;
    };
    let pressed_at = ui.input(|i| i.pointer.press_origin()).unwrap_or(pointer);
    if response.drag_started() || response.clicked() {
        let row = (0..objects.len()).find(|row| (row_y(*row) - pressed_at.y).abs() <= ROW_HEIGHT * 0.5);
        if let Some(row) = row {
            app.select(Some(row));
        }
        let key = key_under(pressed_at);
        if response.drag_started() {
            app.timeline.dragged = key;
        }
        if let Some((_, time)) = key {
            set_playhead(app, time);
            return;
        }
    }
    let in_track = pressed_at.x >= axis.left - 6.0;
    if !(in_track && (response.dragged() || response.clicked())) {
        return;
    }
    let time = snap(axis.time(pointer.x), axis.seconds);
    if let Some((row, from)) = app.timeline.dragged {
        let can_move = objects.get(row).is_some_and(|o| has_key(o, from) && !has_key(o, time));
        if from != time && can_move {
            app.edit(Edit::Pose, |s| {
                move_key(&mut s.objects[row], from, time);
            });
            app.timeline.dragged = Some((row, time));
            set_playhead(app, time);
        }
    } else {
        set_playhead(app, time);
    }
}

fn draw_rows(app: &Studio, ui: &Ui, rect: Rect, objects: &[Object], row_y: &impl Fn(usize) -> f32) {
    let painter = ui.painter();
    for (row, object) in objects.iter().enumerate() {
        let y = row_y(row);
        let band = Rect::from_x_y_ranges(rect.x_range(), y - ROW_HEIGHT * 0.5..=y + ROW_HEIGHT * 0.5);
        let selected = app.selected == Some(row);
        if selected {
            painter.rect_filled(band, 3.0, ui.visuals().faint_bg_color);
        }
        painter.hline(rect.left() + NAME_WIDTH..=rect.right() - 14.0, y, Stroke::new(1.0, theme::RULE));
        let color = if selected { theme::TEXT } else { theme::MUTED };
        let name = app.lang.name(&object.name);
        let mut job = text::LayoutJob::simple_singleline(name.into(), FontId::proportional(13.0), color);
        job.wrap = text::TextWrapping::truncate_at_width(NAME_WIDTH - 18.0);
        let galley = painter.layout_job(job);
        painter.galley(pos2(rect.left() + 6.0, y - galley.size().y * 0.5), galley, color);
    }
}

fn draw_ruler(ui: &Ui, rect: Rect, axis: TimeAxis) {
    let painter = ui.painter();
    let tick = axis.tick();
    let decimals = usize::from(tick < 1.0) + usize::from(tick < 0.1);
    let count = (axis.seconds / tick + 1e-3) as usize;
    for i in 0..=count {
        let time = i as f32 * tick;
        let x = axis.x(time);
        painter.vline(x, rect.top() + RULER_HEIGHT - 5.0..=rect.bottom(), Stroke::new(1.0, theme::RULE));
        let place = pos2(x, rect.top() + RULER_HEIGHT - 8.0);
        painter.text(place, Align2::CENTER_BOTTOM, theme::digits(ui.ctx(), format!("{time:.decimals$}")), FontId::monospace(11.0), theme::MUTED);
    }
}

fn draw_keys(app: &Studio, ui: &Ui, axis: TimeAxis, objects: &[Object], row_y: &impl Fn(usize) -> f32) {
    for (row, object) in objects.iter().enumerate() {
        let selected = app.selected == Some(row);
        for (i, key) in object.keys.iter().enumerate() {
            let c = pos2(axis.x(key.t), row_y(row));
            let at_playhead = selected && (key.t - app.engine.playhead).abs() < SAME_KEY;
            let color = match (at_playhead, selected) {
                (true, _) => theme::ACCENT,
                (_, true) => theme::TEXT,
                _ => theme::MUTED,
            };
            let r = KEY_RADIUS;
            let diamond = vec![c - vec2(0.0, r), c + vec2(r, 0.0), c + vec2(0.0, r), c - vec2(r, 0.0)];
            ui.painter().add(Shape::convex_polygon(diamond, color, Stroke::new(2.0, theme::PANEL)));
            theme::mark(ui, &format!("key {row} {i}"), Rect::from_center_size(c, Vec2::ZERO));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn snapping() {
        assert_eq!(snap(0.527, 4.0), 0.55);
        assert_eq!(snap(5.0, 4.0), 4.0);
        assert_eq!(snap(-1.0, 4.0), 0.0);
    }

    #[test]
    fn pose_goes_to_key_new_key_or_rest_pose() {
        let big = Pose { scale: 2.0, ..Default::default() };
        let mut o = Object::default();
        edit_pose(&mut o, 1.0, false, big, vec![]);
        assert!(o.base == big && o.keys.is_empty());
        o.set_key(Key::default());
        assert!(!can_edit_pose(&o, 1.0, false));
        assert!(can_edit_pose(&o, 1.0, true) && can_edit_pose(&o, 0.0, false));
        edit_pose(&mut o, 1.0, true, big, vec![]);
        assert!(o.keys.len() == 2 && o.keys[1].pose == big);
        edit_pose(&mut o, 0.0, false, big, vec![3.0]);
        assert!(o.keys.len() == 2 && o.keys[0].ctl == [3.0]);
    }

    #[test]
    fn keys_move_but_never_merge() {
        let mut o = Object::default();
        for t in [0.0, 1.0, 2.0] {
            o.set_key(Key { t, ..Default::default() });
        }
        assert!(move_key(&mut o, 1.0, 2.5));
        assert!(!move_key(&mut o, 2.5, 0.0));
        assert_eq!(o.keys.iter().map(|k| k.t).collect::<Vec<_>>(), [0.0, 2.0, 2.5]);
    }

    #[test]
    fn ruler_ticks_are_round() {
        let axis = |seconds| TimeAxis { left: 0.0, width: 900.0, seconds }.tick();
        assert!((axis(1.0) - 0.1).abs() < 1e-6);
        assert!((axis(6.0) - 0.5).abs() < 1e-6);
        assert!((axis(100.0) - 10.0).abs() < 1e-5);
    }
}
