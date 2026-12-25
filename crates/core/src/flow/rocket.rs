//! The rocket as it flies in the tunnel: its fast analysis at the state of the engine, and the places of its two
//! centres in the picture.

use crate::{analysis::rocket::RocketReport, flow::engine::Engine};
use k3d_aero::rocket::Verdict;

/// For the design of this flow.
pub fn report_of(e: &Engine) -> Option<RocketReport> {
    RocketReport::of(&e.scene, e.real[0], e.real[1], e.alpha, e.beta)
}

/// Which mark is which.
#[derive(Clone, Copy, PartialEq)]
pub enum Mark {
    Pressure,
    Gravity,
}

/// Places of the two centres on the rocket of this flow, in the picture's world, as far as they are known.
pub fn marks(e: &Engine) -> Option<(Vec<(Mark, glam::Vec3, f64)>, Option<Verdict>)> {
    let r = report_of(e)?;
    let part = e.parts.iter().position(|p| p.object == r.object)?;
    let world = *e.world.get(part)?;
    let at = |x: f64| world.transform_point3(r.on_axis(x));
    let known = [(Mark::Gravity, Some(r.gravity)), (Mark::Pressure, r.centre())];
    Some((known.into_iter().filter_map(|(mark, x)| Some((mark, at(x?), x?))).collect(), r.verdict()))
}
