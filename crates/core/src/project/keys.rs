//! The keys of the animation: which pose an edit goes to, and how keys come, move and go.

use k3d_geom::scene::{Key, Object, Pose, Scene};

/// Keys and the playhead snap to this many per second.
const SNAPS_PER_SECOND: f32 = 20.0;
/// Two keys closer than this are the same key, as in the scene model.
pub const SAME_KEY: f32 = 1e-3;
const FIRST_LOOP_SECONDS: f32 = 4.0;

pub fn snap(time: f32, length: f32) -> f32 {
    ((time * SNAPS_PER_SECOND).round() / SNAPS_PER_SECOND).clamp(0.0, length)
}

pub fn key_at(object: &Object, time: f32) -> Option<&Key> {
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
pub fn move_key(object: &mut Object, from: f32, to: f32) -> bool {
    if has_key(object, to) {
        return false;
    }
    let Some(mut key) = key_at(object, from).cloned() else { return false };
    object.delete_key(from);
    key.t = to;
    object.set_key(key);
    true
}

/// Take away the key at `time`.
pub fn delete(object: &mut Object, time: f32) {
    // The last key becomes the rest pose, so the object does not jump.
    if let [last] = &object.keys[..] {
        (object.base, object.ctl) = (last.pose, last.ctl.clone());
    }
    object.delete_key(time);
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
}
