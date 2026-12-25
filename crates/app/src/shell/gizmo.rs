//! Move, rotate and scale handles for the selected object. Drawn with constant size on
//! screen; the math works on camera rays, so the handle stays under the cursor.

use crate::shell::{app::Studio, theme};
use eframe::egui::*;
use glam::{EulerRot, Mat4, Quat, Vec2 as Point, Vec3};
use k3d_geom::scene::{Pose, attitude};
use k3d_render::Camera;
use std::f32::consts::{PI, TAU};

#[derive(Clone, Copy, PartialEq, Default, Debug)]
pub enum Tool {
    #[default]
    Select,
    Move,
    Rotate,
    Scale,
}

const AXES: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];
const AXIS_NAMES: [&str; 3] = ["X", "Y", "Z"];
const ARM_POINTS: f32 = 78.0;
const RING_POINTS: f32 = 60.0;
const RING_SEGMENTS: usize = 64;
const HIT_DISTANCE: f32 = 9.0;
/// Steps while Ctrl is held.
const MOVE_SNAP: f32 = 0.05;
const ROTATE_SNAP_DEG: f32 = 5.0;
const SCALE_SNAP: f32 = 0.05;

/// The picture on screen: converts between window points, rays and the model.
#[derive(Clone, Copy)]
pub struct Projection {
    pub camera: Camera,
    pub rect: Rect,
}

impl Projection {
    pub fn to_screen(self, p: Vec3) -> Option<Pos2> {
        let ndc = self.camera.project(p, self.rect.aspect_ratio())?;
        Some(self.rect.center() + vec2(ndc.x * self.rect.width(), -ndc.y * self.rect.height()) * 0.5)
    }

    /// Origin and direction of the ray under a window position.
    pub fn ray(self, p: Pos2) -> (Vec3, Vec3) {
        let d = p - self.rect.center();
        let ndc = Point::new(2.0 * d.x / self.rect.width(), -2.0 * d.y / self.rect.height());
        self.camera.ray(ndc, self.rect.aspect_ratio())
    }

    /// World length of one window point at `p`.
    fn point_size(self, p: Vec3) -> f32 {
        self.camera.pixel_size(p, self.rect.height())
    }
}

/// A drag in progress. Everything is measured from its start, so nothing drifts.
#[derive(Clone, Debug)]
pub struct GizmoDrag {
    tool: Tool,
    object: usize,
    pub axis: usize,
    /// Model to world at the start. The pivot follows a moving wing, which would feed back.
    frame: Mat4,
    start: Pose,
    deflections: Vec<f32>,
    /// Position along the axis, angle about it, or distance on screen at the start.
    grabbed_at: f32,
    /// Last angle and whole turns, to follow a rotation beyond 180 degrees.
    last_angle: f32,
    turned: f32,
}

/// Where along the line `origin + s * axis` the ray passes closest, if that is a clear answer.
pub fn closest_on_axis(ray: (Vec3, Vec3), origin: Vec3, axis: Vec3) -> Option<f32> {
    let (eye, dir) = ray;
    let w = eye - origin;
    let b = dir.dot(axis);
    let denominator = 1.0 - b * b;
    // Looking almost along the axis (within 8 degrees), a point of the mouse is a large distance.
    if denominator < 0.02 {
        return None;
    }
    let in_front = b * w.dot(axis) - w.dot(dir) > 0.0;
    in_front.then(|| (w.dot(axis) - b * w.dot(dir)) / denominator)
}

/// Angle about `axis` of the point where the ray meets the ring's plane.
fn angle_on_ring(ray: (Vec3, Vec3), origin: Vec3, axis: Vec3) -> Option<f32> {
    let (eye, dir) = ray;
    let facing = dir.dot(axis);
    // Seen from the edge the ring is a line.
    if facing.abs() < 0.1 {
        return None;
    }
    let distance = (origin - eye).dot(axis) / facing;
    if distance <= 0.0 {
        return None;
    }
    let hit = eye + dir * distance - origin;
    let u = axis.any_orthonormal_vector();
    Some(hit.dot(axis.cross(u)).atan2(hit.dot(u)))
}

fn wrap_angle(a: f32) -> f32 {
    (a + PI).rem_euclid(TAU) - PI
}

fn snapped(value: f32, step: f32, on: bool) -> f32 {
    if on { (value / step).round() * step } else { value }
}

/// `start` turned by `angle` about a fixed axis, with Euler angles close to the old ones so that
/// interpolation between keys takes the short way.
fn rotated(start: &Pose, axis: Vec3, angle: f32) -> Vec3 {
    let r = start.rot * (PI / 180.0);
    let q = Quat::from_axis_angle(axis, angle) * Quat::from_euler(EulerRot::ZYX, r.z, r.y, r.x);
    let (z, y, x) = q.to_euler(EulerRot::ZYX);
    let near = |new: f32, old: f32| {
        let new = new.to_degrees();
        new + ((old - new) / 360.0).round() * 360.0
    };
    Vec3::new(near(x, start.rot.x), near(y, start.rot.y), near(z, start.rot.z))
}

impl GizmoDrag {
    /// Prepare to drag a handle, measured from `at` once `grab` was called.
    fn new(tool: Tool, object: usize, axis: usize, (start, deflections): (Pose, Vec<f32>), frame: Mat4) -> Self {
        GizmoDrag { tool, object, axis, frame, start, deflections, grabbed_at: 0.0, last_angle: 0.0, turned: 0.0 }
    }

    /// None when the handle cannot be used from this direction.
    fn grab(mut self, view: Projection, at: Pos2) -> Option<Self> {
        self.grabbed_at = self.measure(view, at)?;
        self.last_angle = self.grabbed_at;
        Some(self)
    }

    /// The quantity that the drag changes, for the cursor position `at`.
    fn measure(&self, view: Projection, at: Pos2) -> Option<f32> {
        let origin = self.frame.transform_point3(self.start.pos);
        let axis = self.frame.transform_vector3(AXES[self.axis]);
        match self.tool {
            Tool::Move => closest_on_axis(view.ray(at), origin, axis),
            Tool::Rotate => angle_on_ring(view.ray(at), origin, axis),
            Tool::Scale => view.to_screen(origin).map(|c| c.distance(at).max(4.0)),
            Tool::Select => None,
        }
    }

    /// The pose for the cursor position `at`, or None where the view gives no answer.
    fn pose_at(&mut self, view: Projection, at: Pos2, snap: bool) -> Option<Pose> {
        let now = self.measure(view, at)?;
        let mut pose = self.start;
        match self.tool {
            Tool::Move => {
                pose.pos[self.axis] = snapped(pose.pos[self.axis] + now - self.grabbed_at, MOVE_SNAP, snap);
            }
            Tool::Rotate => {
                self.turned += wrap_angle(now - self.last_angle);
                self.last_angle = now;
                let degrees = snapped(self.turned.to_degrees(), ROTATE_SNAP_DEG, snap);
                pose.rot = rotated(&self.start, AXES[self.axis], degrees.to_radians());
            }
            Tool::Scale => {
                let scale = self.start.scale * now / self.grabbed_at.max(4.0);
                pose.scale = snapped(scale, SCALE_SNAP, snap).clamp(0.05, 20.0);
            }
            Tool::Select => return None,
        }
        Some(pose)
    }
}

/// Screen paths of the three handles.
fn handle_paths(tool: Tool, view: Projection, frame: Mat4, origin: Vec3) -> [Vec<Pos2>; 3] {
    let size = view.point_size(origin);
    AXES.map(|axis| {
        let axis = frame.transform_vector3(axis);
        if tool == Tool::Rotate {
            let u = axis.any_orthonormal_vector();
            let v = axis.cross(u);
            (0..=RING_SEGMENTS)
                .filter_map(|i| {
                    let (s, c) = (TAU * i as f32 / RING_SEGMENTS as f32).sin_cos();
                    view.to_screen(origin + (u * c + v * s) * size * RING_POINTS)
                })
                .collect()
        } else {
            [origin, origin + axis * size * ARM_POINTS].into_iter().filter_map(|p| view.to_screen(p)).collect()
        }
    })
}

fn distance_to_path(path: &[Pos2], p: Pos2) -> f32 {
    path.windows(2)
        .map(|w| {
            let edge = w[1] - w[0];
            let t = ((p - w[0]).dot(edge) / edge.length_sq().max(1e-6)).clamp(0.0, 1.0);
            (w[0] + edge * t).distance(p)
        })
        .fold(f32::MAX, f32::min)
}

fn nearest_handle(paths: &[Vec<Pos2>; 3], p: Pos2) -> Option<usize> {
    let (axis, distance) =
        paths.iter().map(|path| distance_to_path(path, p)).enumerate().min_by(|a, b| a.1.total_cmp(&b.1))?;
    (distance < HIT_DISTANCE).then_some(axis)
}

/// Draw the handles and apply drags. Returns whether the gizmo owns the pointer.
pub fn show(app: &mut Studio, ui: &Ui, response: &Response, view: Projection) -> bool {
    // The button can come up without a pointer position, and shortcuts work during a drag.
    let held = ui.input(|i| i.pointer.primary_down());
    let (tool, selected) = (app.tool, app.selected);
    app.gizmo_drag = app.gizmo_drag.take().filter(|d| held && d.tool == tool && Some(d.object) == selected);
    if app.tool == Tool::Select {
        return false;
    }
    let time = app.engine.playhead;
    let (Some(object), Some(state)) = (app.selected, app.selected_object().map(|o| o.pose_at(time))) else {
        return false;
    };
    let pose = state.0;
    let frame = attitude(app.engine.alpha, app.engine.beta, app.engine.pivot);
    let origin = frame.transform_point3(pose.pos);
    let paths = handle_paths(app.tool, view, frame, origin);
    // A handle that cannot be used from here leaves the mouse to the camera.
    let grab = |at: Pos2| {
        let axis = nearest_handle(&paths, at)?;
        GizmoDrag::new(tool, object, axis, state.clone(), frame).grab(view, at)
    };
    let hovered = response.hover_pos().and_then(grab).map(|d| d.axis);

    if response.drag_started_by(PointerButton::Primary)
        && let Some(at) = ui.input(|i| i.pointer.press_origin())
        && let Some(drag) = grab(at)
    {
        app.engine.playing = false;
        app.gizmo_drag = Some(drag);
    }
    let active = app.gizmo_drag.as_ref().map(|d| d.axis);
    draw(ui, app.tool, &paths, active.or(hovered));

    if let Some(mut drag) = app.gizmo_drag.take() {
        if response.dragged_by(PointerButton::Primary)
            && let Some(at) = response.interact_pointer_pos()
        {
            let snap = ui.input(|i| i.modifiers.ctrl);
            let new = drag.pose_at(view, at, snap);
            if let Some(new) = new.filter(|new| *new != pose) {
                app.set_pose(new, drag.deflections.clone());
            }
            show_value(ui, app, &drag, at);
        }
        app.gizmo_drag = Some(drag);
        return true;
    }
    hovered.is_some()
}

fn draw(ui: &Ui, tool: Tool, paths: &[Vec<Pos2>; 3], highlighted: Option<usize>) {
    let painter = ui.painter();
    for (axis, path) in paths.iter().enumerate() {
        let on = highlighted == Some(axis);
        let color = if on { theme::TEXT } else { theme::AXES[axis] };
        let width = if on { 3.0 } else { 2.0 };
        painter.add(Shape::line(path.clone(), Stroke::new(width, color)));
        let (Some(&start), Some(&end)) = (path.first(), path.last()) else { continue };
        if tool == Tool::Rotate {
            theme::mark(ui, &format!("gizmo {}", AXIS_NAMES[axis]), Rect::from_center_size(start, Vec2::ZERO));
            continue;
        }
        theme::mark(ui, &format!("gizmo {}", AXIS_NAMES[axis]), Rect::from_center_size(end, Vec2::ZERO));
        let direction = (end - start).normalized();
        if tool == Tool::Scale {
            painter.rect_filled(Rect::from_center_size(end, Vec2::splat(9.0)), 1.0, color);
        } else {
            let side = direction.rot90() * 5.0;
            let tip = end + direction * 11.0;
            painter.add(Shape::convex_polygon(vec![tip, end + side, end - side], color, Stroke::NONE));
        }
        let font = FontId::monospace(13.0);
        painter.text(end + direction * 21.0, Align2::CENTER_CENTER, AXIS_NAMES[axis], font, color);
    }
}

/// The value being changed, next to the cursor.
fn show_value(ui: &Ui, app: &Studio, drag: &GizmoDrag, at: Pos2) {
    let Some((pose, _)) = app.selected_object().map(|o| o.pose_at(app.engine.playhead)) else { return };
    let text = match drag.tool {
        Tool::Move => format!("{} {:+.2}", AXIS_NAMES[drag.axis].to_lowercase(), pose.pos[drag.axis]),
        Tool::Rotate => format!("{:+.1}°", drag.turned.to_degrees()),
        _ => format!("× {:.2}", pose.scale),
    };
    let painter = ui.painter();
    let galley = painter.layout_no_wrap(app.lang.digits(text), FontId::monospace(13.0), theme::TEXT);
    let place = Rect::from_min_size(at + vec2(16.0, 14.0), galley.size()).expand2(vec2(6.0, 3.0));
    painter.rect_filled(place, 3.0, theme::PANEL);
    painter.galley(place.min + vec2(6.0, 3.0), galley, theme::TEXT);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn view() -> Projection {
        let camera = Camera { target: Vec3::ZERO, yaw: 0.5, pitch: 0.3, dist: 8.0, fov_deg: 35.0, roll: 0.0 };
        Projection { camera, rect: Rect::from_min_size(pos2(100.0, 50.0), vec2(1000.0, 700.0)) }
    }

    fn drag(tool: Tool, axis: usize, from: Pos2) -> GizmoDrag {
        let start = (Pose::default(), vec![]);
        GizmoDrag::new(tool, 0, axis, start, Mat4::IDENTITY).grab(view(), from).unwrap()
    }

    #[test]
    fn screen_and_ray_agree() {
        let p = Vec3::new(0.4, -0.3, 0.7);
        let (eye, dir) = view().ray(view().to_screen(p).unwrap());
        assert!((eye + dir * (p - eye).dot(dir)).distance(p) < 1e-3);
    }

    #[test]
    fn move_keeps_the_grabbed_point_under_the_cursor() {
        for (axis, direction) in AXES.into_iter().enumerate() {
            let grab = view().to_screen(direction * 0.5).unwrap();
            let target = view().to_screen(direction * 1.75).unwrap();
            let pose = drag(Tool::Move, axis, grab).pose_at(view(), target, false).unwrap();
            assert!(pose.pos.distance(direction * 1.25) < 1e-2, "{axis}: {}", pose.pos);
        }
    }

    #[test]
    fn rotate_follows_the_cursor_past_half_a_turn() {
        let on_ring = |a: f32| view().to_screen(Vec3::new(a.cos(), a.sin(), 0.0)).unwrap();
        let mut d = drag(Tool::Rotate, 2, on_ring(0.0));
        let mut pose = Pose::default();
        for i in 1..=25 {
            pose = d.pose_at(view(), on_ring(i as f32 * 0.16), false).unwrap();
        }
        assert!((d.turned - 4.0).abs() < 1e-2, "{}", d.turned);
        let turned = pose.matrix().transform_vector3(Vec3::X);
        assert!(turned.distance(Vec3::new(4f32.cos(), 4f32.sin(), 0.0)) < 1e-2);
    }

    #[test]
    fn handles_seen_end_on_cannot_be_grabbed() {
        // Looking along z, as with key 1.
        let side = Projection { camera: Camera { yaw: 0.0, pitch: 0.0, ..view().camera }, ..view() };
        let at = side.rect.center() + vec2(4.0, 3.0);
        let grab = |tool, axis| {
            GizmoDrag::new(tool, 0, axis, (Pose::default(), vec![]), Mat4::IDENTITY).grab(side, at).is_some()
        };
        assert_eq!([0, 1, 2].map(|axis| grab(Tool::Move, axis)), [true, true, false]);
        assert_eq!([0, 1, 2].map(|axis| grab(Tool::Rotate, axis)), [false, false, true]);
        // Nothing behind the camera counts.
        let behind = (Vec3::ZERO, Vec3::new(0.6, 0.0, 0.8));
        assert_eq!(closest_on_axis(behind, -Vec3::Z * 5.0, Vec3::X), None);
        assert_eq!(angle_on_ring(behind, -Vec3::Z * 5.0, Vec3::Z), None);
    }

    #[test]
    fn scale_is_the_ratio_of_distances() {
        let c = view().to_screen(Vec3::ZERO).unwrap();
        let mut d = drag(Tool::Scale, 0, c + vec2(80.0, 0.0));
        let pose = d.pose_at(view(), c + vec2(121.0, 0.0), true).unwrap();
        assert!((pose.scale - 1.5).abs() < 1e-5, "{}", pose.scale); // 1.5125 snapped
    }

    #[test]
    fn euler_angles_stay_close_to_the_old_ones() {
        let start = Pose { rot: Vec3::new(0.0, 0.0, 170.0), ..Default::default() };
        let r = rotated(&start, Vec3::Z, 20f32.to_radians());
        assert!(r.distance(Vec3::new(0.0, 0.0, 190.0)) < 1e-2, "{r}");
    }
}
