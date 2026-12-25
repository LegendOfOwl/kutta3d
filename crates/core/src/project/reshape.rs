//! Changes of a whole section by a few numbers: flap, thickness, camber, trailing edge, a blend
//! with another section. All of them start from the section as it was when the group was opened,
//! so they neither add up nor lose accuracy, and the neutral setting gives that very section back.

use glam::Vec2;
use k3d_aero::foil::Foil;
use k3d_geom::profile::{self, Profile};

/// Largest distance of the new nodes from the calculated outline, in chords.
pub(crate) const TOLERANCE: f32 = 2e-4;
/// An outline that thickness and mean line describe worse than this is no wing section.
const NOT_A_SECTION: f64 = 0.01;

#[derive(Clone, PartialEq, Debug, Default)]
pub struct Change {
    /// Degrees, trailing edge down positive, and the hinge as x/c.
    pub flap: f32,
    pub hinge: f32,
    /// Factors.
    pub thickness: f32,
    pub camber: f32,
    /// Trailing edge gap, per cent of the chord.
    pub gap: f32,
    /// NACA code of the other section and its share, per cent.
    pub other: String,
    pub share: f32,
}

/// The section that the changes start from.
pub struct Base {
    pub profile: Profile,
    foil: Foil,
    nose: [f64; 2],
    chord: f64,
}

fn to_points(path: &[Vec2]) -> Vec<[f64; 2]> {
    path.iter().map(|p| [f64::from(p.x), f64::from(p.y)]).collect()
}

/// Largest distance of the points of `a` from the line through `b`.
fn deviation(a: &[[f64; 2]], b: &[[f64; 2]]) -> f64 {
    let to_edge = |p: &[f64; 2], w: &[[f64; 2]]| {
        let (d, q) = ([w[1][0] - w[0][0], w[1][1] - w[0][1]], [p[0] - w[0][0], p[1] - w[0][1]]);
        let t = ((q[0] * d[0] + q[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-20)).clamp(0.0, 1.0);
        (q[0] - t * d[0]).hypot(q[1] - t * d[1])
    };
    a.iter().map(|p| b.windows(2).map(|w| to_edge(p, w)).fold(f64::MAX, f64::min)).fold(0.0, f64::max)
}

impl Base {
    /// Err when the outline is not that of a wing section.
    pub fn new(profile: &Profile) -> Result<Base, String> {
        let (foil, nose, chord) = Foil::placed(&to_points(&profile::open_path(profile)))?;
        let same = foil.scaled(1.0, 1.0)?;
        let off = deviation(foil.outline(), same.outline()).max(deviation(same.outline(), foil.outline()));
        if off > NOT_A_SECTION {
            return Err(format!("not a wing section: off by {off:.3} chords"));
        }
        Ok(Base { profile: profile.clone(), foil, nose, chord })
    }

    /// Settings that change nothing.
    pub fn neutral(&self) -> Change {
        Change {
            flap: 0.0,
            hinge: 0.75,
            thickness: 1.0,
            camber: 1.0,
            gap: self.foil.facts().te_gap as f32 * 100.0,
            other: "0012".into(),
            share: 0.0,
        }
    }

    /// The calculated outline, still in chords of the base.
    fn foil(&self, c: &Change) -> Result<Foil, String> {
        let neutral = self.neutral();
        let mut foil = self.foil.clone();
        if c.share > 0.0 {
            foil = foil.blended(&Foil::naca(&c.other)?, f64::from(c.share) / 100.0)?;
        }
        if (c.thickness, c.camber) != (1.0, 1.0) {
            foil = foil.scaled(f64::from(c.thickness), f64::from(c.camber))?;
        }
        if c.gap != neutral.gap {
            foil = foil.with_te_gap(f64::from(c.gap) / 100.0, 0.3)?;
        }
        foil.with_flap(f64::from(c.hinge), 0.5, f64::from(c.flap))
    }

    pub fn apply(&self, c: &Change) -> Result<Profile, String> {
        let neutral = self.neutral();
        if (Change { hinge: neutral.hinge, other: neutral.other.clone(), ..c.clone() }) == neutral {
            return Ok(self.profile.clone());
        }
        let foil = self.foil(c)?;
        let path: Vec<Vec2> = foil.outline().iter().map(|p| self.place(*p)).collect();
        Ok(Profile::Custom(profile::fit(&path, TOLERANCE * self.chord as f32)))
    }

    /// From chords of the base back to where it was.
    fn place(&self, p: [f64; 2]) -> Vec2 {
        Vec2::new((self.nose[0] + p[0] * self.chord) as f32, (self.nose[1] + p[1] * self.chord) as f32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base(code: &str) -> Base {
        Base::new(&Profile::Naca(code.into())).unwrap()
    }

    fn facts(p: &Profile) -> k3d_aero::foil::Facts {
        Foil::new(&to_points(&profile::open_path(p))).unwrap().facts()
    }

    #[test]
    fn neutral_settings_give_the_section_back() {
        let b = base("2412");
        let other = Change { hinge: 0.6, other: "4412".into(), ..b.neutral() };
        assert_eq!(b.apply(&b.neutral()).unwrap(), Profile::Naca("2412".into()));
        assert_eq!(b.apply(&other).unwrap(), Profile::Naca("2412".into()));
    }

    #[test]
    fn new_nodes_are_within_a_tenth_of_a_per_cent() {
        let mut worst = (0.0f64, String::new());
        let mut most = 0;
        for code in ["0008", "2412", "4412", "23012"] {
            let b = base(code);
            let n = || b.neutral();
            let changes = [
                Change { flap: 10.0, ..n() },
                Change { flap: 30.0, hinge: 0.7, ..n() },
                Change { flap: -15.0, hinge: 0.85, ..n() },
                Change { thickness: 0.6, camber: 1.5, ..n() },
                Change { thickness: 1.6, camber: 0.0, ..n() },
                Change { gap: 1.0, ..n() },
                Change { share: 50.0, other: "4418".into(), ..n() },
                Change { flap: 20.0, thickness: 1.2, camber: 1.3, gap: 0.5, share: 30.0, ..n() },
            ];
            for c in &changes {
                let Profile::Custom(nodes) = b.apply(c).unwrap() else { panic!() };
                let goal: Vec<[f64; 2]> = to_points(&b.foil(c).unwrap().outline().iter().map(|p| b.place(*p)).collect::<Vec<_>>());
                let got = to_points(&profile::open_path(&Profile::Custom(nodes.clone())));
                let off = deviation(&got, &goal).max(deviation(&goal, &got));
                if off > worst.0 {
                    worst = (off, format!("{code} {c:?}"));
                }
                most = most.max(nodes.len());
            }
        }
        println!("largest error {:.4} % of the chord ({}), up to {most} nodes", worst.0 * 100.0, worst.1);
        assert!(worst.0 < 1e-3 && most <= profile::MAX_FITTED, "{worst:?} {most}");
    }

    #[test]
    fn every_setting_does_what_it_says() {
        let b = base("2412");
        let old = facts(&b.profile);
        let get = |c: Change| facts(&b.apply(&c).unwrap());
        let f = get(Change { thickness: 1.25, ..b.neutral() });
        assert!((f.thickness / old.thickness - 1.25).abs() < 0.01 && (f.camber - old.camber).abs() < 5e-4, "{f:?}");
        let f = get(Change { camber: 2.0, ..b.neutral() });
        assert!((f.camber / old.camber - 2.0).abs() < 0.03 && (f.thickness - old.thickness).abs() < 5e-4, "{f:?}");
        let f = get(Change { gap: 1.0, ..b.neutral() });
        assert!((f.te_gap - 0.01).abs() < 3e-4 && (f.thickness - old.thickness).abs() < 1e-3, "{f:?}");
        let f = get(Change { share: 100.0, other: "0012".into(), ..b.neutral() });
        assert!(f.camber.abs() < 1e-3 && (f.thickness - 0.12).abs() < 1e-3, "{f:?}");
        // The tail goes down by what the angle and the length of the flap say.
        let tail = |p: &Profile| profile::open_path(p)[0].y;
        let down = tail(&b.profile) - tail(&b.apply(&Change { flap: 20.0, ..b.neutral() }).unwrap());
        assert!((down - 0.25 * 20f32.to_radians().sin()).abs() < 0.005, "{down}");
    }

    #[test]
    fn a_section_stays_where_it_was() {
        // Half as large and moved, as the piece behind a cut is.
        let small: Vec<_> = Profile::Naca("4412".into()).nodes().into_iter()
            .map(|n| profile::Node { p: n.p * 0.5 + Vec2::new(0.6, -0.1), h: n.h * 0.5 })
            .collect();
        let b = Base::new(&Profile::Custom(small)).unwrap();
        let path = profile::open_path(&b.apply(&Change { thickness: 1.1, ..b.neutral() }).unwrap());
        assert!((path[0] - Vec2::new(1.1, -0.1)).length() < 2e-3, "{}", path[0]);
        let nose = path.iter().map(|p| p.x).fold(f32::MAX, f32::min);
        assert!((nose - 0.6).abs() < 2e-3, "{nose}");
    }

    #[test]
    fn nonsense_is_refused() {
        let b = base("2412");
        assert!(b.apply(&Change { share: 40.0, other: "24".into(), ..b.neutral() }).is_err());
        let step = [(1.0, 0.0), (1.0, 0.5), (0.5, 0.5), (0.5, 0.9), (0.4, 0.9), (0.4, 0.5), (0.0, 0.5), (0.0, 0.0), (0.5, -0.01)];
        let nodes = step.map(|(x, y)| profile::Node::corner(x, y)).to_vec();
        assert!(Base::new(&Profile::Custom(nodes)).is_err());
    }

    #[test]
    fn a_flap_adds_lift_to_the_fast_analysis_of_the_wing() {
        use crate::analysis::wing::{Request, Settings, report_for};
        let lift = |profile: Profile| {
            let mut scene = k3d_geom::presets::get("wing").unwrap();
            crate::project::section::set_profile(&mut scene.objects[0].shape, crate::project::section::Section::Root, profile);
            let q = Request { scene: std::sync::Arc::new(scene), playhead: 0.0, alpha: 2.0, beta: 0.0, settings: Settings::at_re(1e6) };
            report_for(q).unwrap().now.unwrap().coef
        };
        let b = base("2412");
        let (plain, flap) = (lift(b.profile.clone()), lift(b.apply(&Change { flap: 8.0, ..b.neutral() }).unwrap()));
        println!("{plain:?}\n{flap:?}");
        assert!(flap.cl > plain.cl + 0.2 && flap.cm < plain.cm - 0.05);
    }
}
