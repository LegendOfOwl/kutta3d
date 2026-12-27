# What is still open

Version 0.9 is the last one planned. These are the ideas and the known faults at that point, for whoever goes on.

## Ideas

- **Turbulent flow faster than sound (`crates/gas/src/les`):** skip blocks that no disturbance has reached, work out each flux once instead of twice, local time steps.
  Perhaps two to three times faster; not tried. Other bodies than rockets. Numbers for a rocket at an angle.
- **Noses of rockets:** von Karman and other shapes of low drag; fins that begin on the nose, which `Rocket` refuses now.
- **Flight of a rocket:** wind, the way down under a parachute, stages.
- **Flight of an airplane:** choosing a motor by its Kv, resistance and the pitch of the propeller.
- **More checks against measurements:** rockets with fins cut from flat sheet, a car (DrivAer), a whole aircraft with a tail, a small rocket with a motor of today;
  the turbulent flow against an independent solver such as SU2.
- **Free vortex wakes** for propellers and for a tail behind a wing.
- **Fewer cells where nothing happens:** the subsonic solver is limited by the memory of the card, so nested grids would gain more than a faster kernel.

## Known faults

- The turbulent flow leaves the bubble behind a blunt base too long (Mach 2.46, cylinder: 3.0 radii at 120 cells across, measured 2.65). The cause is not known.
- The wake of a sphere at high Reynolds numbers is too narrow and too calm; its drag reads 0.64 where the experiment has 0.47.
- The drag of a wing in the simulation is about twice too high. The program takes that number from the fast analysis instead.
- In the live supersonic slice faint lines fall back from the upper and lower edge, and the wake of the rocket has a little negative entropy.
- Through DirectX 12 the Intel graphics tried here gives no forces; the program uses Vulkan there.

## Never tried

AMD and Intel Arc cards, a real Linux desktop, STEP files written by SolidWorks.
