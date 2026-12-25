//! Which source the large drag number and L/D come from: the fast analysis for wings in attached
//! flow, the flow simulation for everything else.

use crate::analysis::{
    origin::Origin,
    wing::{Report, bodies::is_counted},
};
use k3d_geom::scene::{Scene, Shape};
use std::{
    sync::Arc,
    time::{Duration, Instant},
};

/// While the analysis works on a change its last numbers stay, but not for ever.
const HOLD: Duration = Duration::from_millis(2500);
/// The analysis has to stay usable this long before its numbers come back.
const RETURN: Duration = Duration::from_millis(400);

/// What the fast analysis can say about the model on screen.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Standing {
    /// Nothing: no wing, no result, or one of another model.
    #[default]
    Absent,
    /// The model moves; the analysis knows only its position at rest.
    Moving,
    /// Near the ground, which the analysis leaves out.
    Ground,
    /// In the slipstream of a propeller, likewise.
    Washed,
    Stalled,
    /// Calculated as a symmetric wing although it is not.
    Tilted,
    /// Good for the wings, but some other body is not counted.
    Bodies,
    Good,
}

/// The model as it is on screen.
pub(crate) struct Present<'a> {
    pub(crate) scene: &'a Arc<Scene>,
    pub(crate) alpha: f32,
    pub(crate) beta: f32,
    /// Of the real airplane.
    pub(crate) re: f32,
    pub(crate) playhead: f32,
    pub(crate) playing: bool,
    /// The forces follow a motion, or a control surface is held from outside.
    pub(crate) moving: bool,
}

/// How a report stands to the model on screen, and whether it lags behind it.
pub(crate) fn judge(report: Option<&Report>, now: &Present) -> (Standing, bool) {
    let Some(r) = report.filter(|r| r.now.is_some()) else { return (Standing::Absent, false) };
    let (q, scene) = (&r.request, now.scene);
    if q.scene.name != scene.name || q.scene.objects.len() != scene.objects.len() {
        return (Standing::Absent, false);
    }
    let same_scene = Arc::ptr_eq(&q.scene, scene) || q.scene == *scene;
    let same_pose = |o: &k3d_geom::scene::Object| o.keys.is_empty() || o.pose_at(q.playhead) == o.pose_at(now.playhead);
    let posed = now.playing || scene.objects.iter().all(same_pose);
    let late = !same_scene || !posed || (q.alpha, q.beta, q.settings.re()) != (now.alpha, now.beta, now.re);
    let seen = || scene.objects.iter().filter(|o| o.visible);
    let standing = if now.moving || seen().any(|o| o.spin != 0.0 && matches!(o.shape, Shape::Wing(_))) {
        Standing::Moving
    } else if scene.ground {
        Standing::Ground
    } else if scene.main_rotor().is_some() {
        Standing::Washed
    } else if r.is_stalled() {
        Standing::Stalled
    } else if r.tilted {
        Standing::Tilted
    } else if r.ignores_bodies || seen().any(|o| !is_counted(o, now.playhead)) {
        Standing::Bodies
    } else {
        Standing::Good
    };
    (standing, late)
}

/// The choice, slow enough not to flicker while the model is being changed.
#[derive(Default)]
pub struct Readout {
    /// Drag and L/D are those of the fast analysis.
    pub fast: bool,
    pub standing: Standing,
    pub late: bool,
    /// To notice a new one.
    report: Origin<Report>,
    late_since: Option<Instant>,
    good_since: Option<Instant>,
}

impl Readout {
    pub(crate) fn follow(&mut self, report: Option<&Arc<Report>>, present: &Present, now: Instant) {
        let (standing, late) = judge(report.map(|r| &**r), present);
        let from = Origin::of(report);
        let is_new = self.report != from;
        self.report = from;
        self.choose(standing, late, is_new, now);
    }

    fn choose(&mut self, standing: Standing, late: bool, is_new: bool, now: Instant) {
        (self.standing, self.late) = (standing, late);
        // During a long drag new results keep coming, each a little behind.
        if !late || is_new {
            self.late_since = None;
        }
        let held = !late || now - *self.late_since.get_or_insert(now) <= HOLD;
        if standing != Standing::Good || !held {
            (self.fast, self.good_since) = (false, None);
        } else if !self.fast {
            if late {
                self.good_since = None;
            } else {
                self.fast = now - *self.good_since.get_or_insert(now) >= RETURN;
            }
        }
    }

    /// Whether the choice may change without anything else happening.
    pub fn is_waiting(&self) -> bool {
        self.late || (self.good_since.is_some() && !self.fast)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::analysis::wing::{Request, Settings, report_for};
    use k3d_geom::{presets, scene::Object};

    fn present(scene: &Arc<Scene>, alpha: f32) -> Present<'_> {
        Present { scene, alpha, beta: 0.0, re: Settings::default().re(), playhead: 0.0, playing: false, moving: false }
    }

    fn report(scene: &Arc<Scene>, alpha: f32) -> Option<Report> {
        report_for(Request { scene: scene.clone(), playhead: 0.0, alpha, beta: 0.0, settings: Settings::default() }).ok()
    }

    fn standing(scene: Scene, alpha: f32) -> Standing {
        let scene = Arc::new(scene);
        let (standing, late) = judge(report(&scene, alpha).as_ref(), &present(&scene, alpha));
        assert!(!late);
        standing
    }

    #[test]
    fn only_attached_wings_alone_take_the_fast_drag() {
        let preset = |name| presets::get(name).unwrap();
        assert_eq!(standing(preset("wing"), 4.0), Standing::Good);
        assert_eq!(standing(preset("winglet"), 4.0), Standing::Good);
        assert_eq!(standing(preset("wing"), 20.0), Standing::Stalled);
        // The skin of fuselage and pods is counted, a box is not.
        assert_eq!(standing(preset("airliner"), 3.0), Standing::Good);
        let mut with_box = preset("airliner");
        with_box.objects.push(Object::new("box", Shape::Box { size: glam::Vec3::splat(0.2) }));
        assert_eq!(standing(with_box, 3.0), Standing::Bodies);
        assert_eq!(standing(preset("propeller_wing"), 4.0), Standing::Washed);
        for name in ["car", "sphere", "propeller", "helicopter"] {
            assert_eq!(standing(preset(name), 0.0), Standing::Absent, "{name}");
        }
        let mut wing = preset("wing");
        wing.ground = true;
        assert_eq!(standing(wing.clone(), 4.0), Standing::Ground);
        wing.ground = false;
        wing.objects[0].base.rot.x = 20.0;
        assert_eq!(standing(wing, 4.0), Standing::Tilted);
        // A body that is hidden does not count.
        let mut hidden = preset("wing");
        hidden.objects.push(Object::new("box", Shape::Box { size: glam::Vec3::splat(0.2) }));
        assert_eq!(standing(hidden.clone(), 4.0), Standing::Bodies);
        hidden.objects[1].visible = false;
        assert_eq!(standing(hidden, 4.0), Standing::Good);
    }

    #[test]
    fn what_changed_since_the_report() {
        let scene = Arc::new(presets::get("wing").unwrap());
        let r = report(&scene, 4.0);
        let judge = |p: &Present| judge(r.as_ref(), p);
        assert_eq!(judge(&present(&scene, 5.0)), (Standing::Good, true));
        assert_eq!(judge(&Present { moving: true, ..present(&scene, 4.0) }).0, Standing::Moving);
        let mut edited = (*scene).clone();
        edited.objects[0].ctl[0] = 5.0;
        assert_eq!(judge(&present(&Arc::new(edited), 4.0)), (Standing::Good, true));
        // Numbers of a wing never stand beside a car.
        assert_eq!(judge(&present(&Arc::new(presets::get("car").unwrap()), 4.0)).0, Standing::Absent);
    }

    #[test]
    fn the_choice_does_not_flicker() {
        let start = Instant::now();
        let at = |ms: u64| start + Duration::from_millis(ms);
        let mut r = Readout::default();
        let good = Standing::Good;
        r.choose(good, false, true, at(0));
        assert!(!r.fast && r.is_waiting());
        r.choose(good, false, false, at(500));
        assert!(r.fast && !r.is_waiting());
        // A drag of ten seconds, with an answer every half second that is already old.
        for ms in (600..10_600).step_by(20) {
            r.choose(good, true, ms % 500 == 0, at(ms));
            assert!(r.fast, "{ms}");
        }
        // An analysis that never answers loses its place.
        r.choose(good, true, false, at(14_000));
        assert!(!r.fast);
        // Back and forth over the stall angle: one change, not many.
        r.choose(good, false, true, at(15_000));
        r.choose(good, false, false, at(15_500));
        assert!(r.fast);
        let mut changes = 0;
        for i in 0..40 {
            let before = r.fast;
            r.choose(if i % 2 == 0 { Standing::Stalled } else { good }, false, true, at(16_000 + i * 200));
            changes += usize::from(before != r.fast);
        }
        assert_eq!(changes, 1);
    }
}
