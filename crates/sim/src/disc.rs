//! Actuator discs: a propeller or rotor as the force that its blades, averaged over a turn,
//! put on the air. The force comes from outside (blade elements); the flow answers with the
//! slipstream. See disc.wgsl for how it enters the collision.
//!
//! Directions. `axis` is the way the rotor pulls: forward for a tractor propeller, up for a
//! helicopter. A positive axial load blows the air the other way, along `-axis`; a negative one
//! brakes it, as a wind turbine does. The blades turn counter-clockwise seen from the tip of
//! `axis` looking back at the disc (right-handed about `axis`), or clockwise with `clockwise`.
//! A positive tangential load drags the air along with the blades, as a driven rotor does.
//! Azimuth counts from `aft` in the direction of rotation, so 90 degrees is the advancing side
//! when `aft` points downwind. These are the conventions of the blade element module.
//!
//! Loads are forces per area of disc, divided by the dynamic pressure q = rho U^2 / 2 of the
//! wind in the tunnel. The mean axial one is the thrust coefficient `C = T / (q A)`; with the
//! usual propeller numbers that is `8 CT / (pi J^2)`.
//!
//! Speed. Far behind the disc the air moves at `U sqrt(1 + C)`, and that must stay below
//! `WAKE_MAX`: at the usual inlet speed of 0.08 up to C = 3. For more, lower the inlet speed to
//! `Disc::inlet_speed`; a flow time of the slipstream then takes as many steps as before.
//! Hover is the limit of a slow climb: in units of the induced speed of hover a wind of 0.1 or
//! 0.2 changes the thrust and power little (1.05 and 1.11 in place of 1 through the disc), and
//! the solver is steady there. What is measured in units of the wind then grows large.
//!
//! Coupling with blade elements. One way: their loads, `DiscTable::from_blades`, and nothing
//! back. Both ways: every tenth of `radius / speed`, take `DiscLoad::bands` (leave out the
//! outermost, where the smeared rim reads low), subtract the speed that the blade elements
//! induce in free air, `induced`, and give them the rest as their wind; move the load by 0.1
//! to 0.3 of the way to the new one. In free air that leaves the blade elements alone, and
//! only what bodies and other rotors do to the inflow comes back.

use glam::{Vec3, Vec3Swizzles, vec2};
use k3d_geom::types::Domain;
use std::f32::consts::{PI, TAU};

/// Discs that can act at the same time.
pub const MAX_DISCS: usize = 4;
/// Resolution of the load table on the GPU, and of the report.
pub(crate) const RINGS: usize = 32;
pub(crate) const SECTORS: usize = 36;
pub const BANDS: usize = 8;
/// Sums per disc: five for every band, then the force.
pub(crate) const SUMS: usize = 5 * BANDS + 3;

/// Fastest slipstream that a disc may blow by momentum theory, cells per step. In empty air the
/// results do not change up to 0.24 (`validate discmach`); a body in the slipstream speeds the
/// air up by as much again, and at 0.35 the limiter of the solver cuts in.
pub const WAKE_MAX: f32 = 0.16;

#[derive(Clone, Debug, PartialEq)]
pub struct Disc {
    /// World units, like the radii.
    pub centre: Vec3,
    /// The way the rotor pulls; any length.
    pub axis: Vec3,
    /// Azimuth zero; only its part within the disc counts. Downwind for a rotor in forward flight.
    pub aft: Vec3,
    pub clockwise: bool,
    pub radius: f32,
    /// No force within this radius.
    pub hub: f32,
    /// Width at half height over which the force is smeared along the axis, in cells: 2 to 6;
    /// 3 is good. It reaches twice as far, half as wide at the rim.
    pub thickness: f32,
    pub load: DiscTable,
}

/// Force per area over the dynamic pressure, `[axial, tangential]`, at the middles of rings of
/// equal width from hub to tip and at equally spaced azimuths from zero on.
#[derive(Clone, Debug, PartialEq)]
pub struct DiscTable {
    rings: usize,
    sectors: usize,
    values: Vec<[f32; 2]>,
}

impl DiscTable {
    pub fn uniform(axial: f32, tangential: f32) -> DiscTable {
        DiscTable { rings: 1, sectors: 1, values: vec![[axial, tangential]] }
    }

    /// `load(x, azimuth)` with x from 0 at the hub to 1 at the tip and the azimuth in degrees.
    /// 32 rings and 36 sectors are what the GPU works with; one sector if nothing depends on it.
    pub fn from_fn(rings: usize, sectors: usize, load: impl Fn(f32, f32) -> [f32; 2]) -> DiscTable {
        let (rings, sectors) = (rings.max(1), sectors.max(1));
        let at = |k: usize| load(((k / sectors) as f32 + 0.5) / rings as f32, (k % sectors) as f32 * 360.0 / sectors as f32);
        DiscTable { rings, sectors, values: (0..rings * sectors).map(at).collect() }
    }

    /// From blade elements in axial flow: rows of radius, thrust and torque per length of radius,
    /// all blades together, by rising radius, in any one system of units with `q` the dynamic
    /// pressure of the wind. This is what `Ring::r * R`, `Ring::thrust` and `Ring::torque` hold.
    pub fn from_blades(hub: f32, radius: f32, q: f32, rows: &[[f32; 3]]) -> DiscTable {
        Self::from_fn(RINGS, 1, |x, _| {
            let r = hub + x * (radius - hub);
            let k = rows.partition_point(|v| v[0] < r);
            // Nothing beyond the first and last row, where the blade ends.
            if rows.is_empty() || (k == 0 && r < 0.5 * rows[0][0]) {
                return [0.0; 2];
            }
            let (a, b) = (rows[k.saturating_sub(1)], rows[k.min(rows.len() - 1)]);
            let t = if b[0] > a[0] { ((r - a[0]) / (b[0] - a[0])).clamp(0.0, 1.0) } else { 0.0 };
            let mix = |i: usize| a[i] + t * (b[i] - a[i]);
            [mix(1) / (TAU * r * q), mix(2) / (TAU * r * r * q)]
        })
    }

    /// Bilinear, as on the GPU. `turn` is the azimuth in turns.
    fn at(&self, x: f32, turn: f32) -> [f32; 2] {
        let ring = (x * self.rings as f32 - 0.5).clamp(0.0, self.rings as f32 - 1.0);
        let sector = turn.rem_euclid(1.0) * self.sectors as f32;
        let (i, j) = (ring as usize, sector as usize);
        let (f, g) = (ring - i as f32, sector - j as f32);
        let v = |i: usize, j: usize| self.values[i.min(self.rings - 1) * self.sectors + j % self.sectors];
        let (a, b, c, d) = (v(i, j), v(i, j + 1), v(i + 1, j), v(i + 1, j + 1));
        std::array::from_fn(|k| (a[k] * (1.0 - g) + b[k] * g) * (1.0 - f) + (c[k] * (1.0 - g) + d[k] * g) * f)
    }

    fn words(&self) -> impl Iterator<Item = [f32; 2]> + '_ {
        (0..RINGS * SECTORS).map(|k| self.at(((k / SECTORS) as f32 + 0.5) / RINGS as f32, (k % SECTORS) as f32 / SECTORS as f32))
    }
}

/// What a disc did, at the end of a batch. Forces are divided by the dynamic pressure of the
/// wind like all loads (areas; torques are volumes), speeds by that of the wind. A disc centred
/// on the mirror plane counts with its other half; any other only for itself.
#[derive(Clone, Debug, Default)]
pub struct DiscLoad {
    /// Force on the rotor along its axis that the cells really put on the air, and the torque
    /// that its shaft gives.
    pub thrust: f32,
    pub torque: f32,
    /// The whole force on the rotor, opposite to that on the air. It is in no `PartLoad`.
    pub force: Vec3,
    /// The thrust that the load table holds.
    pub asked: f32,
    /// Share of the load that the speed limit lets through, 1 while nothing is limited.
    pub share: f32,
    /// Mean speed of the air through the disc along `-axis`, the wind's part included, and around
    /// it with the rotation. In free air momentum theory says 1 + a, C = 4 a (1 + a).
    pub through: f32,
    pub around: f32,
    /// Share of the disc that lies in air and not within a body or outside the tunnel.
    pub covered: f32,
    /// The same from hub to tip, in bands of equal width.
    pub bands: [DiscBand; BANDS],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DiscBand {
    /// Mean radius, world units.
    pub r: f32,
    pub through: f32,
    pub around: f32,
    pub thrust: f32,
    pub torque: f32,
}

/// Speed that a disc adds to the wind at its place, by momentum theory (Glauert), over the wind
/// speed: `c` is the thrust over q A, `through` and `across` the wind along the blowing direction
/// and in the plane of the disc. Negative for a braking disc.
pub fn induced(c: f32, through: f32, across: f32) -> f32 {
    let push = |v: f64| v * ((through as f64 + v).powi(2) + (across as f64).powi(2)).sqrt();
    let want = 0.25 * c as f64;
    // Beyond a = -1/2 a braking disc has no steady wake; the limit stands in.
    let (mut lo, mut hi) = if c >= 0.0 { (0.0, 1.0 + want.sqrt() + (through as f64).abs()) } else { (-0.5, 0.0) };
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        if push(mid) < want { lo = mid } else { hi = mid }
    }
    (0.5 * (lo + hi)) as f32
}

impl Disc {
    /// A propeller blowing downwind, uniformly loaded without swirl.
    pub fn uniform(centre: Vec3, radius: f32, c: f32) -> Disc {
        Disc { centre, axis: Vec3::NEG_X, aft: Vec3::X, clockwise: false, radius, hub: 0.0, thickness: 3.0, load: DiscTable::uniform(c, 0.0) }
    }

    /// Axis, azimuth 0 and azimuth 90 degrees.
    pub(crate) fn frame(&self) -> [Vec3; 3] {
        let n = self.axis.normalize();
        let aft = (self.aft - n * self.aft.dot(n)).try_normalize().filter(|a| self.aft.normalize_or_zero().dot(*a) > 1e-3);
        let aft = aft.unwrap_or_else(|| n.any_orthonormal_vector());
        [n, aft, if self.clockwise { aft.cross(n) } else { n.cross(aft) }]
    }

    fn valid(&self) -> bool {
        let numbers = [self.radius, self.hub, self.thickness].iter().chain(self.load.values.iter().flatten()).all(|v| v.is_finite());
        numbers && self.centre.is_finite() && self.aft.is_finite() && self.axis.is_finite() && self.axis.length() > 1e-6 && self.radius > 0.0 && self.hub < 0.95 * self.radius
    }

    /// Thrust and torque of the load table over q: an area and a volume.
    pub fn asked(&self) -> [f32; 2] {
        let hub = self.hub.max(0.0);
        let (n, da) = (4 * RINGS, (self.radius - hub) / (4 * RINGS) as f32);
        let mut sum = [0.0; 2];
        for i in 0..n {
            let r = hub + (i as f32 + 0.5) * da;
            for j in 0..SECTORS {
                let l = self.load.at((i as f32 + 0.5) / n as f32, j as f32 / SECTORS as f32);
                let area = TAU * r * da / SECTORS as f32;
                sum[0] += l[0] * area;
                sum[1] += l[1] * area * r;
            }
        }
        sum
    }

    /// Fastest air that the disc makes far behind it, over the speed of the wind: every ring by
    /// itself after momentum theory, with its swirl.
    pub fn wake_speed(&self) -> f32 {
        let [n, _, _] = self.frame();
        let through = -n.x;
        let across = n.yz().length();
        let ring = |i: usize| {
            let mut mean = [0.0f32; 2];
            for j in 0..SECTORS {
                let l = self.load.at((i as f32 + 0.5) / RINGS as f32, j as f32 / SECTORS as f32);
                (0..2).for_each(|k| mean[k] += l[k] / SECTORS as f32);
            }
            let v = induced(mean[0], through, across);
            let around = 0.5 * mean[1] / (vec2(through + v, across).length()).max(0.1);
            ((Vec3::X - 2.0 * v * n).length_squared() + around * around).sqrt()
        };
        (0..RINGS).map(ring).fold(1.0, f32::max)
    }

    /// Fastest `SimParams::u` at which the whole load can act.
    pub fn inlet_speed(&self) -> f32 {
        if self.valid() { WAKE_MAX / self.wake_speed() } else { WAKE_MAX }
    }

    /// Why this disc cannot act as asked in a tunnel at inlet speed `u`, for the user. The
    /// solver leaves out an impossible disc and holds a load back that is too large.
    pub fn check(&self, d: &Domain, u: f32) -> Result<(), String> {
        if !self.valid() {
            return Err("the rotor disc needs an axis, a radius and finite loads".into());
        }
        let cells = self.radius / d.dx;
        if cells < 6.0 {
            return Err(format!("the rotor disc is only {cells:.1} cells in radius; it needs 6, better 12"));
        }
        if d.symmetric && self.centre.z.abs() < self.radius && self.asked()[1] != 0.0 {
            return Err("a rotor with swirl on the plane of symmetry needs the whole tunnel, not half of it".into());
        }
        let most = self.inlet_speed();
        if u > 1.001 * most {
            let share = self.share(u);
            return Err(format!(
                "the slipstream would be {:.1} times as fast as the wind, too fast for the grid: lower the inlet speed from {u:.3} to {most:.3}, or only {:.0} % of the thrust acts",
                self.wake_speed(), 100.0 * share
            ));
        }
        Ok(())
    }

    /// Share of the load at which the slipstream stays within `WAKE_MAX`.
    pub(crate) fn share(&self, u: f32) -> f32 {
        self.share_below(WAKE_MAX / u)
    }

    pub(crate) fn share_below(&self, most: f32) -> f32 {
        if self.wake_speed() <= most {
            return 1.0;
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..14 {
            let mid = 0.5 * (lo + hi);
            let scaled = Disc { load: DiscTable { values: self.load.values.iter().map(|v| v.map(|x| x * mid)).collect(), ..self.load.clone() }, ..self.clone() };
            if scaled.wake_speed() <= most { lo = mid } else { hi = mid }
        }
        lo
    }
}

/// As `Disc` in disc.wgsl.
#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct GpuDisc {
    centre: Vec3,
    radius: f32,
    axis: Vec3,
    hub: f32,
    aft: Vec3,
    reach: f32,
    side: Vec3,
    edge: f32,
    hub_edge: f32,
    share: f32,
    flow_scale: f32,
    push_scale: f32,
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub(crate) struct GpuDiscs {
    lo: [i32; 3],
    /// 0 when none of them can act.
    pub(crate) count: i32,
    hi: [i32; 3],
    pad: i32,
    disc: [GpuDisc; MAX_DISCS],
}

/// Turns the sums of one batch back into a `DiscLoad`.
#[derive(Clone, Debug)]
pub(crate) struct Reader {
    flow: f64,
    push: f64,
    share: f32,
    asked: f32,
    /// Hub, radius (world) and cell size.
    size: [f32; 3],
    /// 2 for a disc of which the mirror plane shows half.
    twice: f64,
}

/// Uniform, load table and readers of the discs that can act.
pub(crate) fn pack(discs: &[Disc], d: &Domain, u: f32, wake: f32, shift: Vec3) -> (GpuDiscs, Vec<[f32; 2]>, Vec<Reader>) {
    let mut g: GpuDiscs = bytemuck::Zeroable::zeroed();
    let (mut table, mut readers) = (vec![], vec![]);
    let (mut lo, mut hi) = (Vec3::INFINITY, Vec3::NEG_INFINITY);
    for (k, disc) in discs.iter().enumerate() {
        let on = disc.valid() && disc.radius >= 2.0 * d.dx;
        let radius = if on { disc.radius / d.dx } else { 1.0 };
        let hub = if on { disc.hub.max(0.0) / d.dx } else { 0.0 };
        let reach = if disc.thickness.is_finite() { disc.thickness.clamp(2.0, 12.0) } else { 3.0 };
        let edge = (0.5 * reach).min(0.5 * radius);
        let [axis, aft, side] = if on { disc.frame() } else { [Vec3::X, Vec3::Y, Vec3::Z] };
        let centre = d.to_cell(disc.centre + shift);
        let area = PI * (radius + edge).powi(2);
        let share = if on { disc.share_below(wake / u) } else { 0.0 };
        let q = 0.5 * u * u;
        let most = if on { disc.load.values.iter().map(|v| v[0].hypot(v[1])).fold(0.0, f32::max) } else { 0.0 };
        // Room for two steps in 31 bits, whatever the size of the disc; speeds stay below 0.35.
        let flow_scale = 2f32.powi(30) / (2.5 * area);
        let push_scale = flow_scale / (q * share * most).max(1e-9);
        g.disc[k] = GpuDisc {
            centre, radius, axis, hub, aft, reach, side, edge,
            hub_edge: edge.min(0.5 * hub).max(1e-3),
            share: q * share,
            flow_scale,
            push_scale,
        };
        if on {
            let half = (Vec3::ONE - axis * axis).max(Vec3::ZERO).map(f32::sqrt) * (radius + edge) + axis.abs() * reach;
            (lo, hi) = (lo.min(centre - half), hi.max(centre + half));
            table.extend(disc.load.words());
        } else {
            table.extend([[0.0; 2]; RINGS * SECTORS]);
        }
        readers.push(Reader {
            flow: 1.0 / flow_scale as f64,
            push: 1.0 / (push_scale as f64 * q as f64),
            share,
            asked: if on { disc.asked()[0] } else { 0.0 },
            size: [hub * d.dx, radius * d.dx, d.dx],
            twice: if d.symmetric && disc.centre.z.abs() < 0.25 * d.dx { 2.0 } else { 1.0 },
        });
    }
    if lo.cmple(hi).all() {
        g.lo = lo.floor().as_ivec3().to_array();
        g.hi = hi.ceil().as_ivec3().to_array();
        g.count = discs.len() as i32;
    }
    (g, table, readers)
}

impl Reader {
    /// `u` is the inlet speed, `samples` the steps that were added up.
    pub(crate) fn read(&self, v: &[i32], u: f32, samples: f64, symmetric: bool) -> DiscLoad {
        let [hub, radius, dx] = self.size;
        let (area, k) = ((dx * dx) as f64, self.twice / samples);
        let flow = |i: usize| v[i] as f64 * self.flow;
        let push = |i: usize| (v[i] as f64 * self.push * area * k) as f32;
        let mut sum = [0f64; 3];
        let bands = std::array::from_fn(|b| {
            let at = 5 * b;
            let w = flow(at).max(1e-30);
            (0..3).for_each(|i| sum[i] += flow(at + i));
            let speed = |i: usize| if v[at] > 0 { (flow(at + i) / w / u as f64) as f32 } else { 0.0 };
            DiscBand {
                r: hub + (b as f32 + 0.5) / BANDS as f32 * (radius - hub),
                through: speed(1),
                around: speed(2),
                thrust: push(at + 3),
                torque: push(at + 4) * radius,
            }
        });
        let at = 5 * BANDS;
        let force = -Vec3::new(push(at), push(at + 1), push(at + 2));
        let mean = |i: usize| if sum[0] > 0.0 { (sum[i] / sum[0] / u as f64) as f32 } else { 0.0 };
        DiscLoad {
            thrust: bands.iter().map(|b: &DiscBand| b.thrust).sum(),
            torque: bands.iter().map(|b| b.torque).sum(),
            force: if symmetric && self.twice > 1.0 { force.with_z(0.0) } else { force },
            asked: self.asked,
            share: self.share,
            through: mean(1),
            around: mean(2),
            covered: (sum[0] * area * k / (PI * (radius * radius - hub * hub)) as f64) as f32,
            bands,
        }
    }
}

impl DiscLoad {
    /// Mean with the step before.
    pub(crate) fn average(&mut self, before: &DiscLoad) {
        let mix = |a: &mut f32, b: f32| *a = 0.5 * (*a + b);
        mix(&mut self.thrust, before.thrust);
        mix(&mut self.torque, before.torque);
        mix(&mut self.through, before.through);
        mix(&mut self.around, before.around);
        self.force = 0.5 * (self.force + before.force);
        for (a, b) in self.bands.iter_mut().zip(&before.bands) {
            mix(&mut a.through, b.through);
            mix(&mut a.around, b.around);
            mix(&mut a.thrust, b.thrust);
            mix(&mut a.torque, b.torque);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn induced_speed_follows_momentum_theory() {
        for a in [0.05f32, 0.5, 2.0, -0.1, -0.3] {
            assert!((induced(4.0 * a * (1.0 + a), 1.0, 0.0) - a).abs() < 1e-5);
        }
        // Hover: v = vh, whatever the wind across is while it is small.
        assert!((induced(4.0, 0.0, 0.0) - 1.0).abs() < 1e-5);
        // Fast forward flight: v = C V / 4.
        assert!((induced(0.04, 0.0, 1.0) - 0.01).abs() < 1e-5);
    }

    #[test]
    fn the_advancing_side_is_at_ninety_degrees() {
        // A helicopter from the side: up is y, the wind blows along x.
        let mut d = Disc { axis: Vec3::Y, ..Disc::uniform(Vec3::ZERO, 1.0, 1.0) };
        for clockwise in [false, true] {
            d.clockwise = clockwise;
            let [n, aft, side] = d.frame();
            assert_eq!((n, aft), (Vec3::Y, Vec3::X));
            // The way the blade over `side` moves: from azimuth 90 on to 180, against `aft`.
            let spin = if clockwise { -n } else { n };
            assert!((spin.cross(side) + Vec3::X).length() < 1e-6);
            assert_eq!(side.z, if clockwise { 1.0 } else { -1.0 });
        }
        // Azimuth zero along the axis means nothing; any direction in the disc will do.
        let [n, aft, side] = Disc::uniform(Vec3::ZERO, 1.0, 1.0).frame();
        assert!(n.dot(aft).abs() < 1e-6 && n.cross(aft).distance(side) < 1e-6);
    }

    #[test]
    fn blade_loads_keep_thrust_and_torque() {
        // Newtons and metres: loads per metre rising along the blade and falling at the tip.
        let (hub, radius, q) = (0.12f32, 0.6f32, 245.0f32);
        let shape = |x: f32| x * x * (1.0 - x.powi(8));
        let rows: Vec<[f32; 3]> = (0..60).map(|i| { let x = (i as f32 + 0.5) / 60.0; [hub + x * (radius - hub), 90.0 * shape(x), 7.0 * shape(x)] }).collect();
        let dr = (radius - hub) / 60.0;
        let want = [1, 2].map(|k| rows.iter().map(|r| r[k]).sum::<f32>() * dr / q);
        let disc = Disc { hub, load: DiscTable::from_blades(hub, radius, q, &rows), ..Disc::uniform(Vec3::ZERO, radius, 0.0) };
        let got = disc.asked();
        for k in 0..2 {
            assert!((got[k] / want[k] - 1.0).abs() < 0.005, "{got:?} {want:?}");
        }
        assert!(DiscTable::from_blades(0.0, 1.0, 1.0, &[]).words().all(|v| v == [0.0; 2]));
    }

    #[test]
    fn a_load_too_strong_is_held_back_with_a_reason() {
        let d = Domain { n: [64; 3], dx: 0.05, origin: Vec3::ZERO, symmetric: true, ground: false, ref_len: 1.0 };
        let disc = Disc::uniform(Vec3::ZERO, 0.5, 8.0);
        assert!((disc.wake_speed() - 3.0).abs() < 1e-4 && (disc.inlet_speed() - WAKE_MAX / 3.0).abs() < 1e-5);
        assert!(disc.check(&d, disc.inlet_speed()).is_ok() && disc.share(0.05) == 1.0);
        // At 0.08 the slipstream may be twice as fast as the wind: C = 3 of the 8.
        assert!((disc.share(0.08) - 3.0 / 8.0).abs() < 1e-3);
        assert!(disc.check(&d, 0.08).unwrap_err().contains("0.053"));
        let turning = Disc { load: DiscTable::uniform(1.0, 0.1), ..disc.clone() };
        assert!(turning.check(&d, 0.05).unwrap_err().contains("symmetry"));
        assert!(Disc { radius: 0.2, ..disc }.check(&d, 0.05).unwrap_err().contains("4.0 cells"));
    }

    /// The way disc.wgsl folds the force into the collision, against Guo's own formula.
    #[test]
    fn the_force_enters_as_guo_wants() {
        use crate::lattice::{C, M2, equilibrium, reconstruct, weight};
        let sum = |f: &[f64; 19], g: &dyn Fn(usize) -> f64| (0..19).map(|i| f[i] * g(i)).sum::<f64>();
        let c = |i: usize, a: usize| C[i][a] as f64;
        let second = |f: &[f64; 19]| -> [f64; 6] { M2.map(|(a, b)| sum(f, &|i| c(i, a) * c(i, b))) };
        let (tau, force) = (0.53, [0.004, -0.002, 0.003]);
        let mut f = equilibrium(1.02, [0.09, 0.03, -0.05]);
        (0..19).for_each(|i| f[i] += weight(i) * 0.01 * ((i * 7 % 5) as f64 - 2.0));
        let drho = sum(&f, &|_| 1.0);
        let rho = 1.0 + drho;
        let bare: [f64; 3] = std::array::from_fn(|a| sum(&f, &|i| c(i, a)));

        // As in the shader.
        let s = second(&f);
        let p: [f64; 6] = std::array::from_fn(|k| {
            let (a, b) = M2[k];
            let own = s[k] - bare[a] * bare[b] / rho - if a == b { drho / 3.0 } else { 0.0 };
            let quarter = force[a] * force[b] / (4.0 * rho);
            (own + quarter) * (1.0 - 1.0 / tau) - quarter
        });
        let ours = reconstruct(drho, std::array::from_fn(|a| bare[a] + force[a]), p);

        // f + (feq - f) / tau + (1 - 1 / (2 tau)) w (3 (c - u) + 9 (c.u) c).F at u = (bare + F / 2) / rho.
        let u: [f64; 3] = std::array::from_fn(|a| (bare[a] + 0.5 * force[a]) / rho);
        let feq = equilibrium(rho, u);
        let guo: [f64; 19] = std::array::from_fn(|i| {
            let cu: f64 = (0..3).map(|a| c(i, a) * u[a]).sum();
            let push: f64 = (0..3).map(|a| (3.0 * (c(i, a) - u[a]) + 9.0 * cu * c(i, a)) * force[a]).sum();
            f[i] + (feq[i] - f[i]) / tau + (1.0 - 0.5 / tau) * weight(i) * push
        });
        assert!((sum(&ours, &|_| 1.0) - sum(&guo, &|_| 1.0)).abs() < 1e-15);
        for a in 0..3 {
            assert!((sum(&ours, &|i| c(i, a)) - sum(&guo, &|i| c(i, a))).abs() < 1e-15);
            assert!((sum(&ours, &|i| c(i, a)) - bare[a] - force[a]).abs() < 1e-15);
        }
        for (x, y) in second(&ours).into_iter().zip(second(&guo)) {
            assert!((x - y).abs() < 1e-14, "{x} {y}");
        }
    }
}
