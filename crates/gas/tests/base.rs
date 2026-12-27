//! Behind a blunt cylinder at Mach 2.46: coarse and short. Need a graphics card.

#[path = "../examples/base/case.rs"]
mod case;
#[path = "../examples/base/measure.rs"]
mod measure;

use k3d_gas::les::SUMS;

/// Whether the wake breaks up in all directions and the base feels it, not how well: 40 cells per diameter give a bubble that is too long.
#[test]
#[ignore = "needs a graphics card"]
fn the_wake_of_a_blunt_cylinder_is_turbulent() {
    let case = case::Case { cells: 40.0, block: 10.0, until: 80.0, ..Default::default() };
    let mut les = case.flow(&k3d_sim::gpu::headless().unwrap());
    let mut seen = measure::Measured::new(les.space.clone(), case.mach);
    let mut helped = 0;
    assert!(case.run(&mut les, &mut seen, 280.0, |_, b, _| helped += b.helped.faces + b.helped.cells));
    seen.report();
    let (wake, motion) = (seen.wake(), seen.motion(2));
    assert_eq!(helped, 0);
    assert!((-0.12..-0.06).contains(&wake.base), "{wake:?}");
    assert!((2.0..4.5).contains(&wake.still) && (0.1..0.4).contains(&wake.back[0]), "{wake:?}");
    assert!(motion.fine() > 0.4 && motion.shares[0] < 0.2, "{:?}", motion.shares);
    // Nothing of it stands still on the cells, and the file gives back what was written.
    assert!(motion.cross < 0.03, "{}", motion.cross);
    assert_eq!(seen.means().len() % (SUMS + 1), 0);
    let mut again = measure::Measured::new(les.space.clone(), case.mach);
    again.load(&seen.save());
    assert_eq!(again.wake(), wake);
    println!("base now {:.4}", seen.base_now(&les.advance(les.time + 0.01, 0, &seen.slices)));
}

/// The base meets the side in an edge: every one of its faces must be shut.
#[test]
#[ignore = "needs a graphics card"]
fn a_blunt_base_is_tight() {
    for (cells, shift) in [(40.0, [0.0; 2]), (40.0, [0.19, -0.31]), (60.0, [0.19, -0.31])] {
        let case = case::Case { cells, shift, ..Default::default() };
        let mut les = case.flow(&k3d_sim::gpu::headless().unwrap());
        while les.time < 8.0 * case.unit() {
            les.advance(8.0 * case.unit(), 0, &[]);
        }
        let lost = les.budget();
        let (mut base, mut side) = (0.0, 0.0);
        for (i, l) in lost.iter().enumerate() {
            let x = les.space.centre(les.space.cell(i))[0];
            *if x > 0.0 { &mut base } else { &mut side } += f64::from(l[0]) / (std::f64::consts::PI * case.mach);
        }
        println!("{cells} cells, shift {shift:?}: {:+.4}% of the mass on its front into the base, {:+.4}% into the side", 100.0 * base, 100.0 * side);
        assert!(base.abs() < 1e-3, "{base}");
    }
}
