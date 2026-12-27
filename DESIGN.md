# Kutta 3D: design contract

A real-time 3D wind tunnel for the desktop (Rust, wgpu 30, eframe/egui 0.38), the 3D
successor of github.com/crgimenes/kutta (2D, Go, MIT; its license is in LICENSE-kutta).
Priority: *balanced*. It must look great and run in real time, and its forces are checked
against known cases, with deviations reported honestly. Never claim it is validated CFD.

Machine: Windows 11, RTX 4080 Laptop (12 GB) plus an Intel iGPU, i7-13650HX, 16 GB RAM.
UI language: Turkish on Turkish systems, English elsewhere, switchable. Code and comments: English.

## Workspace

| crate | path | role | may depend on |
|---|---|---|---|
| `k3d-geom` | crates/geom | sections, lofts, mesh import, SDF baking, scene model, file formats | aero (only the shapes of a blade and a rocket) |
| `k3d-aero` | crates/aero | fast classical analysis: section solver, lifting line, vortex lattice, stability, rotors, rockets | - |
| `k3d-sim` | crates/sim | GPU lattice-Boltzmann solver, loads, `validate` example | geom |
| `k3d-gas` | crates/gas | flow faster than sound on the GPU, a slice or a round body, and its picture | - (aero and sim only for tests) |
| `k3d-render` | crates/render | offscreen 3D renderer | geom (sim only as a dev-dependency for the `shots` example) |
| `k3d-core` | crates/core | everything of the program that is not interface: engine, reports, scene files, undo, films, settings | geom, aero, sim, gas, render; never egui or eframe |
| `kutta3d` | crates/app | window, panels, input; shows what core knows and passes on what the user does | all |

### Where to find what

`core` calculates, reads and writes; `app` shows. If something would make sense without a window, it belongs to `core`. Check: `cargo tree -p k3d-core` lists no egui.

| folder | holds |
|---|---|
| `core/src/flow` | the simulated flow: `engine` (one frame, loads, rotors in the flow, trust, recording in `engine/tape/`), `tape` (what a recording holds), `pair` (two flows), `builder`, `metrics`, `tuning`, `gpu`, `headless` (`--shot`) |
| `core/src/analysis` | the fast analysis of the scene: `wing`, `rotor`, `rocket`, their drawing on the wing (`lattice`), `readout`, `compare` |
| `core/src/project` | `setup`, `history`, `files`, `import`, `export`, `section`, `reshape`, `objects`, `keys`, `camera_path`, `film`, `settings` |
| `core/src/text.rs`, `colours.rs` | both languages and numbers in words; colours that picture and window share |
| `app/src/shell` | the window and its state (`app`), `actions`, `input`, `viewport`, `gizmo`, `timeline`, `compare`, `script`, `remote`, `theme`, `plots` |
| `app/src/panels` | the panels for any kind of model, and the editor for the outline of a section |
| `app/src/areas` | the interface of one subject only: `wing`, `rotor`, `rocket`; `mod.rs` alone knows which there are |

Shell and panels never ask what a scene is about: they call a function of `areas/mod.rs`, which passes the question to the area that has the answer (the areas are
private modules, so nothing else can reach them). A new subject in `app` costs a file in `areas/`, a place in `Subject` and a line in those functions of `areas/mod.rs` in which
it differs from other bodies; two plots of its own also need their names in `shell::app::Plot`, a page of its own one in `project::setup::Page`, tables of its own in `project::export::Table`.

Directions: `app` uses `core`, never the other way round. Inside `core` `project` may use `flow`, `flow` may use `analysis`; not back, except in tests. The areas do not call
each other. In `core` an item is `pub` only when `app` uses it, else `pub(crate)`. The names of files below without a crate are those of `core/src` or `app/src`.

Each crate has one owner at a time. Do not edit another crate; if its contract blocks you,
say so in your report. `crates/geom/src/types.rs` (Domain, Sdf, Part) is frozen.
Use the `wgpu` crate directly in sim and render (same 30.0.2 that eframe re-exports).
API sources are in `~/.cargo/registry/src/*/` : read them, do not guess wgpu 30 / egui 0.38
signatures. No new dependencies without a strong reason. No network access is needed.

World frame: x downstream, y up, z span. The wind always blows along +x; angle of attack
rotates the model. One world unit is normally the root chord.

## k3d-geom

Existing: `profile.rs` (NACA 4/5, Bezier nodes, cut, .dat), `mesh.rs` (TriMesh, loft, prism,
primitives, STL/OBJ/GLB loader), `types.rs`. To write: `wing.rs`, `sdf.rs`, `scene.rs`,
`afoil.rs`, `svg.rs`, `presets.rs`, `exchange.rs`.

### scene.rs (serde, JSON, extension `.k3d`)

```rust
pub struct Scene { pub version: u32, pub name: String, pub objects: Vec<Object>, pub loop_len: f32 /*s*/, pub ground: bool }
pub struct Object { pub name: String, pub shape: Shape, pub color: [f32;3], pub visible: bool,
    pub base: Pose, pub keys: Vec<Key>, pub ctl: Vec<f32> /*live deflection, deg, one per control*/,
    pub spin: f32 /*revolutions per second of animation time about the object's local x axis*/ }
pub struct Pose { pub pos: Vec3, pub rot: Vec3 /*Euler degrees*/, pub scale: f32 }
pub struct Key { pub t: f32, pub pose: Pose, pub ctl: Vec<f32>, pub smooth: bool }
pub enum Shape {
    Wing(WingParams),
    Prism { profile: Profile, chord: f32, width: f32, round: f32 },
    Ellipsoid { size: Vec3 }, Cylinder { d: f32, len: f32 }, Box { size: Vec3 },
    Fuselage { length: f32, diameter: f32, nose: f32, tail: f32 },
    Rotor(RotorParams) /*alias "Propeller": files of 0.1 to 0.3*/,
    Rocket(RocketParams),
    Model { path: String, mesh: EmbeddedMesh /*compact, so scenes are self-contained*/, size: f32, up_z: bool, shell: bool },
}
```

* `Object::pose_at(t) -> (Pose, Vec<f32>)`: with no keys, `base` and `ctl`; else interpolate the
  keys (component-wise, clamped at both ends, smoothstep when the left key is `smooth`).
  `set_key`, `delete_key`, sorted insert, replace within 1e-3 s.
* `Scene::build(vox: f32) -> Vec<Part>`-style baking split in two: `Object::build_meshes()`
  gives rigid pieces (`Piece { name, mesh, hinge: Option<Hinge { origin, axis, control, sign }> }`),
  then SDFs are baked per piece. `sdf_vox` is in world units; divide by object scale.
* `Scene::transforms(t, alpha_deg, beta_deg, pivot) -> Vec<Mat4>`: world_from_part, one per
  part, in `build` order. world = AoA/sideslip rotation about `pivot` * object pose * spin *
  hinge deflection. Positive alpha is nose up (trailing edge down). Positive deflection is
  trailing edge down.
* `Scene::is_symmetric(t range, beta)`: true only if mirroring z leaves everything unchanged
  (no beta, no z offset, no x/y rotation, no antisymmetric control in use, no Model/Propeller).
* `Scene::reference() -> RefValues { area, chord, span, aspect, is_wing }` for coefficients:
  planform area and mean aerodynamic chord of the main wing if there is one, else frontal area
  and length.
* `Scene::auto_domain(alpha range, budget_cells, margin, symmetric, ground, ref) -> Domain`:
  bounds over the whole loop and the given alpha; L = max(x extent, y extent) (>= ref chord),
  m = max(0.5 L, 1.2 * max(y extent, min(z extent, L))) * margin; upstream 1.2 L (min m),
  downstream 2.8 L * margin, sides and top m; dx = cbrt(volume/budget); n rounded to multiples of 4,
  max 1024 per axis. With `ground`, the floor sits just under the lowest point
  (clearance parameter, default 0.12 * body height).

### wing.rs

```rust
pub struct WingParams { root: Profile, tip: Option<Profile>, span, chord, taper, sweep_deg /*quarter chord*/,
  twist_deg /*tip relative to root, negative = washout*/, dihedral_deg, winglet: f32 /*height, 0=off*/,
  winglet_cant_deg, controls: Vec<Control>, both_sides: bool, breaks: Vec<Break> /*0..6, root outward; not written when empty*/ }
pub struct Break { at: f32 /*share of the semi-span*/, chord: f32 /*over the root chord*/, sweep_deg, dihedral_deg /*of the panel from here outward*/,
  twist_deg /*relative to the root*/, section: Option<Profile> /*None: the blend of its neighbours*/ }
pub struct Control { name, hinge: f32 /*x/c*/, s0: f32, s1: f32 /*semi-span fractions*/, anti: bool /*aileron*/ }
```
Local origin: root quarter chord. Watertight loft, one ring list from the left tip to the right tip.
Rounded tips (a few shrinking stations). Winglet: stations continue along a blended arc.
A control region truncates the main wing at the hinge by clamping ring points beyond the hinge
to the hinge line (same point count, so the loft stays watertight; duplicate stations at s0/s1
form the step faces). The control surface itself is a separate loft of the section aft of the
hinge with a semicircular nose centred on the hinge axis, radius = half the local thickness, so
wing and flap always overlap and stay sealed at any deflection. Left and right are separate pieces.

Breaks: sweep and dihedral of the wing are those of the first panel, taper, twist and `tip` those of the tip. `sane` leaves out every break that changes
nothing, so mesh, lattice, polars and flow of a wing with idle breaks are those of the wing without them, to the last bit (tests on CPU and GPU);
a wing without any takes the very formulas of 0.3. Everything else asks `Builder` (`place`, `section`, `stations`, `sections`, `Skin`) and never the parameters.
Section planes stay upright through all panels, so each ring lies in a plane of its own z and neighbouring skins cannot meet, whatever the dihedral (+-45 degrees);
the price is a wing that is thinner across a steep panel, by the cosine. Every loft has a ring at every break. A control whose hinge line bends by more than
half a degree at a break is parted there into pieces with one index ("flap R", "flap R 2"), which count for `MAX_PARTS`.
`check` refuses panels shorter than 1 % of the semi-span; `Scene::from_json` calls it. `Station::kink` tells the lattice that a strip has to end there.

### exchange.rs

A wing as rows (y along the wing, chord, leading edge offset, dihedral, twist, section): CSV, and the plane XML of XFLR5 in both directions. Field names come from
files that we wrote and XFLR5 read, their meaning from its published guidelines: lengths along the flat wing, twist about the quarter chord. A winglet is one steep
panel there; on the way back a last panel of more than 45 degrees becomes the winglet. Root twist and tilt become the attitude of the object. More than six breaks
are thinned out, least shape first, and the user is told. Scene units: root chord of the main wing = 1, the real size goes into `Setup::real_chord`.

### sdf.rs

`bake(mesh, vox, shell: Option<f32>) -> Sdf`. Band 5 voxels, padding of band+1 around the mesh,
capped at 24 M voxels (coarsen vox if needed). Unsigned distance: subdivide triangles to
<= 8 voxel edges, splat exact point-triangle distance into voxels within the band, in parallel
(rayon, z slabs). Sign: signed crossing count along x, y and z columns (jittered sample
positions), inside if the winding is non-zero on at least 2 of 3 axes; plain parity if the mesh is
not consistently wound (`open_edge_fraction` > 0.02). `shell: Some(t)` instead gives |d| - t for
open meshes. Must bake a wing at ~100x40x500 voxels in under ~150 ms in release.

### afoil.rs, svg.rs, presets.rs

* `.afoil` import (s-expressions of the 2D original): objects with shape/handles/pivot/keys/
  naca/dat/svg, 1 chord = 144 cells there; becomes Prism objects with keys converted.
* SVG import: every filled subpath a Prism (usvg), scaled to unit length, y flipped.
* Presets: `wing` (default: NACA 2412, AR 6, taper 0.6, sweep 10, flap + aileron), `delta`, `winglet`,
  `airliner` (fuselage, wing with a kink, tail), `sailplane` (three panels), `car` (Prism from a side silhouette, ground on),
  `sphere`, `cylinder`, `propeller`, `rocket`, `neko` (the cat), `flap_demo` (animated).

* `rotor.rs`: `RotorParams` (kind, diameter, blades, chord at 75 %, pitch or twist, rpm; taper, section, root cut-out; mass and the assumptions about
  a helicopter). `blade(metres)` makes the `k3d_aero::rotor::Rotor`, and `mesh()` lofts the very same `Rotor::at`, so what is seen is what is
  calculated. The rotor pulls along -x (propeller) or +y (helicopter) of its object and turns right-handed about that axis. `Shape::is_solid` is
  false for it alone: its part has a distance field without extent, which the solver leaves out. `Scene::is_led_by_rotor`: without a wing the
  diameter is the reference length, and the reference area is the frontal area of the solid bodies. A rotor always needs the whole tunnel, because swirl
  has no mirror image. Fields of the old wind-driven propeller become pitch, chord and root; its `rpm` stays 0 until `adopt` in `core/src/analysis/rotor.rs` knows the real speed.

* `rocket.rs`: `RocketParams` (nose, body, tail cone, fins; mass and centre of gravity, which therefore take part in undo, files and comparisons). `rocket(metres)`
  makes the `k3d_aero::rocket::Rocket`, `mesh()` draws the very same outline. The body and every fin are closed shells of their own that overlap, as
  hub and blades do. `check` names what is impossible; `Scene::from_json` refuses such a file, `mesh` draws the nearest possible one.
  For the walls of the flow `Scene::build` bakes another mesh, with fins of at least `FIN_CELLS` = 1.5 cells and at half the usual sample distance: thinner ones let
  the air through between the cells. `Scene::is_led_by_rocket` (no wing, no rotor): reference length is the whole length, reference area the frontal area of the body
  without fins, the pivot is the middle of the axis, and the free space of the box goes by 1.5 diameters (`Extent::room`) instead of the length.
  `Scene::lead_length` is the length that a rotor or a rocket gives to `Setup::real_chord`.

## k3d-sim

D3Q19 on the GPU, all WGSL (generate the per-direction code from Rust so it is unrolled).

* **Storage**: two SoA buffers of `f_i - w_i` (f16 scaled by 32768 where the GPU has `SHADER_F16`, else f32; forces agree to 0.5 %, speed x1.7) (`i*N + c`), pull scheme: buffers hold
  post-collision values; a step pulls, applies walls, collides, writes. `geo: array<u32>` packs
  the signed distance in cells (f16 in the low 16 bits, positive in fluid, clamped at +-8) and the part id (high 16 bits; bit 31 marks a blunt edge or plate thinner than a cell, where slip stops).
* **Geometry pass** (`geo.wgsl`): clear to +8, then for each visible part one dispatch over its
  world AABB: transform the cell centre into the part frame, sample its SDF trilinearly from one
  shared atlas buffer, scale to cells, keep the minimum. Runs whenever transforms change.
* **Walls**: interpolated bounce-back (Bouzidi) with q = phi_f/(phi_f - phi_s), clamped to
  [0.05, 1]. For incoming direction i at fluid cell x (wall toward opp(i)), with f~ post-collision:
  q < 0.5: f_i = 2q f~_opp(x) + (1-2q) f~_opp(x + c_i); q >= 0.5: f_i = f~_opp(x)/(2q) + (2q-1)/(2q) f~_i(x).
  Moving walls add 6 w_i (c_i . u_w) for q < 0.5 and that divided by 2q otherwise. Wall velocity
  comes from per-part matrices W = (I - M_prev * M_cur^-1) / (dx * steps) (affine), clamped to |u| <= 0.12.
  Fall back to q = 0.5 when x + c_i is solid. Skip the neighbour search when phi > 1.75.
  Solid cells store equilibrium at (rho = 1, u_wall), so newly uncovered cells start sane.
* **Collision**: recursive-regularized BGK. Second-order neq moments Pi_ab from the pulled
  populations; third-order ones by recursion: a_xxy = 2 ux Pxy + uy Pxx, a_yzz = 2 uz Pyz + uy Pzz,
  a_xzz = 2 uz Pxz + ux Pzz, a_xyy = 2 uy Pxy + ux Pyy, a_yyz = 2 uy Pyz + uz Pyy, a_xxz = 2 ux Pxz + uz Pxx.
  With A = equilibrium moment + (1 - 1/tau) * neq moment, reconstruct
  f_i - w_i = w_i { drho + 3 c.j + 4.5 H2:A2 + 4.5 [ 3(Hxxy+Hyzz)(Axxy+Ayzz) + (Hxxy-Hyzz)(Axxy-Ayzz)
  + 3(Hxzz+Hxyy)(Axzz+Axyy) + (Hxzz-Hxyy)(Axzz-Axyy) + 3(Hyyz+Hxxz)(Ayyz+Axxz) + (Hyyz-Hxxz)(Ayyz-Axxz) ] },
  H_xxy = (cx^2 - 1/3) cy and so on, equilibrium A_xxy = rho ux^2 uy. A CPU unit test must check that
  this conserves mass and momentum and reproduces the second-order moments.
  Smagorinsky LES: tau_eff = (tau + sqrt(tau^2 + 18 sqrt(2) Cs^2 |Pi|/rho))/2, |Pi| = sqrt(Pi_ab Pi_ab), Cs = 0.12.
  Beyond 2..6 cells from a body Cs^2 becomes max(0.17 Cs^2, |F|^1.5 (1 - F) / 22), F = Q / E (coherent structure model), read from
  the derived texture of the last batch, so plain shear is not damped. The first batch of a flow takes it as zero (`Params::begun`).
  Clamp |u| <= 0.35 and rho in [0.5, 2] as a safety net.
  `Options::isotropic` (on): D3Q19 has no fourth-order isotropy left for its ghost moments, which pulls a round jet into a star of four points within two
  diameters. A small term in the equilibrium (`lattice::ghost`) takes the preference for the axes out. It must not touch the non-equilibrium part, or the
  flow blows up. It costs nothing and moves most checks by less than 1.5 %. The laminar sphere at Re 1e5, mean of six places within a cell (`validate
  position`): 24 cells 0.455 -> 0.443, 32 cells 0.490 -> 0.483, expected 0.47; at the one place of `validate bluff` 0.457 -> 0.429 and 0.504 -> 0.496.
* **Actuator discs** (`disc.rs`, `disc.wgsl`, `Solver::set_discs`, at most 4): thrust and swirl as a body force after Guo, spread over 3 cells, from a table of
  32 rings and 36 sectors in units of the dynamic pressure of the wind. The shaders are compiled at `prepare_discs`, seconds with DirectX, so the
  worker calls it; without a disc the step shader is the old text. The slipstream must stay below `WAKE_MAX` = 0.16 cells per step: C = 3 at an inlet
  speed of 0.08, else the wind has to be slower. Down to 0.02 of the induced speed the solver is steady.
* **Measuring speed** (`SimParams::unit`): textures, shear and `Loads` are over this speed instead of that of the wind. Near hover the wind goes to nothing and
  everything over it would be enormous. The loads of discs, `DiscLoad` and `re` stay with the wind. It scales the outputs only (a test compares the states bit for bit).
* **Oncoming turbulence** (`SimParams::turbulence`, app default 1 %): 32 frozen divergence-free plane waves, 0.15..1.2 reference lengths,
  at least 7 cells, imposed on all fixed boundary cells and in the initial state; phases advance every step through a dynamic uniform.
* **Boundaries**: inlet, top and sides pinned to equilibrium (rho 1, U); outlet zero-gradient
  with a viscosity sponge over the last ~8 % of the length; `symmetric`: specular reflection at
  z = 0; `ground`: half-way bounce-back at y = 0 with belt speed U.
* **Wall cells**: the viscosity floor there is the linear stability limit |u| / 8, twice that only where the wall does not slip
  (blunt edges, behind a laminar separation). What it costs is total pressure at thin noses, about 0.5 / N in CD for N cells per chord.
  `laminar` replaces the turbulent wall law by a Thwaites layer (`layer.wgsl`) that separates at lambda < -0.09 and never comes back:
  for smooth round bodies below their drag crisis, not for wings. `wander` moves all bodies within one cell so that a mean over whole
  periods does not depend on where the nose lies between the cells. `PartLoad.pressure` is the pressure share of the force.
  In the app `Scene::is_laminar` decides about the first (`Scene::surface`: Auto, Turbulent, Laminar) from the shapes and the effective Re; it takes
  8 bytes per cell, and without room for them in the budget the walls stay turbulent, which the panel says. `wander` (8) is on only during a
  polar sweep: `Metrics` then takes the mean over exactly the last period and is settled after one. It costs no measurable speed, but the cells
  that the walls uncover make the surface pressure blotchy (frame to frame jumps, p99.5: 2 -> 11 of 255), so it is off otherwise. Readings at
  rest are not mixed into a swept curve.
* **Loads**: momentum exchange on every wall link in the last substep of a batch, corrected for
  moving walls and with the ambient pressure removed, accumulated with fixed-point i32 atomics into
  [part][z cell] bins (force, moment about a reference point, reversed-flow count, wet count) plus a
  NaN/clamp counter. Read back asynchronously through a small ring of staging buffers; the UI thread
  never blocks. A NaN resets the flow by itself and is reported.
* **Skin friction** (`friction.wgsl`, `SimParams::friction` and `shear`): after the last substep one pass evaluates in every wall cell the
  shear that the wall law or the laminar layer assumes there. It only reads the flow (a test compares the states bit for bit). Area of the
  wall in a cell: sum of 6 w c over the links that end in the body, times the normal. `friction` adds the force up (`PartLoad::friction`);
  `shear` also keeps tau_w / q as a running mean (1.5 reference lengths of wind, a quarter of its age in a young flow, 0.2 while a body moves) with a weight, 8 bytes per cell.
  The weight fades out for cells that nearly touch the wall or end the band, or the steps of the grid show as rings. Behind a laminar
  separation the turbulent law stands in. Never take friction from `force - pressure`: on thin noses that is mostly numerical viscosity.
* **Drag the second way**, `pressure + friction`, was compared with the momentum exchange and not adopted (expected | exchange | second):
  wing AR 6 without induced drag, 24 / 32 / 44 cells .013-.019 | .043 .038 .035 | .018 .015 .022, but -.045 to +.065 at single angles;
  sphere Re 100 1.09 | 1.13 | 1.06; Re 300 .66 | .67-.68 | .61-.64; laminar Re 1e5 .47 | .43 .50 | .24 .34; turbulent Re 1e6 .15 |
  .10 .08 | -.02 -.02; cube 1.05 | .89 | .83; cylinder 1.34 | 1.37 | 1.31. Better for the mean of wings, worse for every blunt body at high Re.
* **Outputs** (written only in the last substep): `macro_tex` rgba16float (nx, ny, nz):
  xyz = u/U, w = Cp = (rho-1)/3 / (0.5 U^2), zero velocity inside solids; `derived_tex` rgba16float:
  xyz = vorticity * ref_len / U, w = Q-criterion * (ref_len/U)^2, zeroed within ~1 cell of walls.

```rust
pub struct SimParams { pub u: f32 /*lattice inlet speed, 0.02..0.12*/, pub re: f32 /*on ref_len*/, pub cs: f32, pub wall_model: bool,
  pub turbulence: f32 /*rms per component over u*/, pub coherent: bool }
impl Solver {
  pub fn new(dev: &wgpu::Device, q: &wgpu::Queue, d: Domain, p: SimParams) -> Solver;
  pub fn memory_bytes(d: &Domain) -> u64;                 // for budgeting before allocation
  pub fn required_limits(adapter: &wgpu::Adapter) -> wgpu::Limits;  // and required_features
  pub fn domain(&self) -> &Domain;  pub fn params(&self) -> SimParams;  pub fn set_params(&mut self, SimParams);
  pub fn set_parts(&mut self, parts: &[Arc<Sdf>]);         // flow is kept
  pub fn set_transforms(&mut self, world: &[Mat4], visible: &[bool], teleport: bool); // teleport: no wall velocity
  pub fn set_moment_ref(&mut self, p: Vec3);
  pub fn reset(&mut self);
  pub fn encode(&mut self, enc: &mut wgpu::CommandEncoder, steps: u32);  // geometry + steps + outputs; steps may be 0 (geometry/outputs only)
  pub fn after_submit(&mut self); /* kept for callers, does nothing: the encoder starts the readback */  pub fn poll(&mut self) -> Option<Loads>;      // newest finished result
  pub fn macro_view(&self) -> &wgpu::TextureView; pub fn derived_view(&self) -> &wgpu::TextureView; pub fn geo_buffer(&self) -> &wgpu::Buffer;
  pub fn steps_done(&self) -> u64;  pub fn effective_re(&self) -> f32; // after the minimum-viscosity clamp
}
pub struct Loads { pub step: u64, pub parts: Vec<PartLoad>, pub span: Vec<Vec3>, pub gpu_ms: Option<f32>, pub unstable: bool }
pub struct PartLoad { pub force: Vec3, pub moment: Vec3, pub reversed: f32, pub wet: f32 }
```
Forces are divided by the dynamic pressure, so `force` is an area in world units^2: CL = force.y / S.
`moment` likewise in units^3, about the moment reference. With `symmetric` the solver returns totals
for the *full* model (x, y doubled, z cancelled). `span[k]` is force per unit span at z cell k, all parts.

Validation (`cargo run --release -p k3d-sim --example validate`): Taylor-Green decay vs. analytic
viscosity; sphere Cd at Re 100 (1.09) and 300 (0.66), with confinement stated; circular cylinder
Strouhal number at Re ~200 in a thin span; wing CL slope against lifting-line theory
(a = 2 pi AR/(AR+2)) at AR 6; mirrored vs. full domain agreement; MLUPS. Prints a table with
expected, measured and deviation. Whole run under ~60 s, cases selectable by argument.

## k3d-render

Offscreen HDR renderer, output Rgba8 texture shown by egui (check in egui-wgpu which format and
gamma convention `register_native_texture` expects).

```rust
impl Renderer {
  pub fn new(dev, queue) -> Renderer;
  pub fn resize(&mut self, w: u32, h: u32) -> bool;      // true if output view changed
  pub fn output(&self) -> &wgpu::TextureView; pub fn output_texture(&self) -> &wgpu::Texture;
  pub fn set_parts(&mut self, parts: &[Part]);
  pub fn bind_fields(&mut self, f: &Fields);             // after a new solver or new textures
  pub fn render(&mut self, enc: &mut wgpu::CommandEncoder, f: &Frame);
}
/// Everything the renderer reads from the solver, so render does not depend on sim outside its examples.
pub struct Fields<'a> { pub domain: Domain, pub macro_view: &'a wgpu::TextureView, pub derived_view: &'a wgpu::TextureView,
   pub geo: &'a wgpu::Buffer /*array<u32>, x + nx*(y + ny*z): pack2x16float(phi_cells, _) low half; part id in the high 16 bits*/ }
pub struct Frame<'a> { pub camera: Camera, pub view: &'a ViewSettings, pub world: &'a [Mat4], pub visible: &'a [bool],
   pub drops: DropMotion, pub selected: Option<usize> /*object*/, pub flow_cells: f32 /*steps*U this frame*/, pub time: f32, pub arrows: &'a [Arrow] }
pub struct Camera { pub target: Vec3, pub yaw: f32, pub pitch: f32, pub dist: f32, pub fov_deg: f32 }  // + eye(), view_proj(aspect), ray(ndc, aspect), project()
pub struct Arrow { pub from: Vec3, pub to: Vec3, pub color: [f32;3] }
```
`ViewSettings` (Clone, PartialEq, Serialize, Deserialize, Default) holds every toggle below.

| file of `render/src` | holds |
|---|---|
| `lib.rs` | what goes in (`Fields`, `Frame`, `Overlay`) and `Renderer`; `render` is the list of what happens for one picture |
| `gpu.rs` | bind group layouts, the making of pipelines (`Maker`, `Draw`), render targets; `globals.rs` the uniform block |
| `smoke.rs`, `dye.rs`, `oil.rs`, `air.rs`, `drops.rs` | one layer each: smoke (and where the streamlines start), dye and its ports, friction lines, grid of air, particles with weight |
| `tape.rs`, `tape_cloud.rs` | recordings: moments of smoke lines and wall pressure, moments of the volume smoke |
| `shocks.rs` | shocks of flows faster than sound, in a box of their own |
| `mean.rs`, `vortices.rs` | the averaged flow with the streamlines; vortices as surface, vapour or smoke with their light |
| `bodies.rs`, `studio.rs`, `overlay.rs`, `post.rs` | bodies and selection; room, rake and slice planes; arrows and analysis graphics; bloom and tone mapping |
| `view.rs`, `palette.rs`, `camera.rs` | settings, colours, camera |

A layer has the same parts everywhere: `Pipes::new` makes its pipelines, `Layer` holds clock, plan, buffers and bind groups, `prepare` brings it to a picture and
returns a `Work` (on or off, how far to advance), `uniforms` fills its place in `Globals`, `compute` and `draw` go into the passes that `lib.rs` opens. These are
plain structs, no trait. `Moment` says once for all what a picture is about: box, lengths, how far the wind moved. The order in `Renderer::prepare` counts: the grid
of air before the mean flow (which averages longer for it), drops before the graphics that show their path; the uniforms only when all clocks have been advanced.

Layers: (1) dark studio background, tunnel box outline, fine floor grid; (2) bodies, lit
physically plausibly, soft contact shading, coloured neutral / surface Cp / near-wall speed;
selection outline; (3) slice planes on x, y, z, each with position, field (speed, Cp, vorticity
magnitude, streamwise vorticity, spanwise vorticity) and opacity, cut out exactly at the body; (4) smoke: GPU
particles (up to 1 M, default 300 k) advected with RK2 through `macro_tex`, emitted from a rake
(position, height, width, count of filaments) or the whole inlet, drawn as velocity-stretched soft
streaks, tinted white or by speed; (5) streamlines: seeds on the same rake, integrated on the GPU, drawn as
camera-facing lit ribbons coloured by speed; (6) vortices: ray-marched Q-criterion
isosurface (threshold slider), translucent, coloured by streamwise vorticity sign, and a
vorticity-fog mode; (7) force arrows; (8) bloom, tone mapping, mild vignette.
When the domain is symmetric, mirror everything to z < 0 (sample at |z| and flip w and the
matching vorticity components) so the user always sees the full model and flow.
Materials: `TriMesh::mat` holds one index per triangle into `materials` (sRGB colour, roughness, metalness), filled by the GLB and OBJ loaders;
textures count with their mean colour, clear glass as dark. `EmbeddedMesh` stores the indices as runs, both fields are left out for one material
and default when missing, so files work in both directions. `Object::own_colors` chooses between them and `color`; a surface field covers both.
The vertex (24 bytes: position, snorm16 normal and metalness, unorm8 colour and roughness) carries the material. `finish` in `scene.wgsl` adds
a split-sum reflection of a computed studio (dark floor, pale walls, two rows of lamps along x) to the diffuse light of before.
Colours: `palette.rs` defines every palette once (ramps for speed, pressure, signed and unsigned vorticity, plus the
colours of streamlines and of the two senses of rotation). The shaders get the chosen one as uniforms (`ramp`, `tint`, `mist` in
`common.wgsl`), legends and overlays through `field_color(palette, ..)`; a test compares both. `ViewSettings::palette` is one
choice for all models. Zero of a signed value is always the middle of its ramp. `Classic` follows the 2D original: speed 051040-1070c0-20c0a0-d0e030-ff3020 over 0..2U (Cp:
blue 206cff - white eceef2 - red ff442a over +-1.5; vorticity: blue 3090ff - near black - orange ff6030).
Skin friction: `Fields::shear` holds the wall shear of the solver, `shear_at` in `common.wgsl` its mean around a surface point, leaving out the
cells of the other side of thin bodies. `BodyColor::Friction` paints it on a ramp of its own (`friction_color`): up from grey along the wind,
blue against it; the scale ends at `friction_range(re)`. `Body::friction_lines` draws `oil.wgsl`: 5000 short lines from the ports of the dye,
traced along the shear and held on the wall. The dye shows where the air above the wall goes, the lines only what the wall feels.
The dye layer releases passive grains just off the part meshes and carries them with the real velocity field (`dye.wgsl`);
nothing is added to the flow for display. Vortex surfaces are cubic B-spline smoothed Q at two levels.
The default is `VortexMode::Smoke`: a passive density on the solver grid (`cloud.wgsl`, MacCormack with a limiter), fed in the wall layer,
carried every 1.2 cells of flow and shifted by the remainder when shown. `Vapour` shows |vorticity| instead. Both are marched in
`volume.wgsl` and lit through `light.wgsl` (half resolution: optical depth to the key light, sky visibility). `cs_show` puts the density of
either mode into `show.w`. Smoke costs 3 rgba16f textures (24 bytes per cell), allocated only while it is shown.
Streamlines are traced through a running average of the velocity (`mean.wgsl`, 0.7 reference lengths of wind), because lines through one
instant of a turbulent wake are kinked and jump. Colour: pale at wind speed, blue slower, amber faster.
Grid of air (`AirGrid`, `air.wgsl`, `air_draw.wgsl`, off by default): one upright sheet, one level sheet or both, made of material points.
Columns are released together every `spacing` reference lengths of wind (timelines), rows at fixed heights (streak lines), so the undisturbed
mesh is square. The points form a ring by age, as in the smoke lines, and move with RK2 by `flow_cells`, so pause, slow motion and film mode
keep them in step. They follow the running mean of `mean.wgsl` (1.5 reference lengths of wind; 0.3 while a body moves; updated once per cell of flow):
a line remembers every gust, and at 1 % turbulence the instantaneous field crumples the mesh upstream of the body already. Without turbulence both agree. About two points per cell of flow grid (160 000 at most), one in `sub` rows and columns is drawn, the rest shape the curves.
Links through a body are cut (`phi_at` along the link); a mesh stretched 2.2 to 5.5 times or crumpled fades out. A new layout is filled in through the frozen
current field. Colour `stream_map`, drawn out 1.5 times. Ignored GPU tests: `air_grid_stays_square_in_a_uniform_stream`, `upper_air_arrives_first`.
Slice fields (`Field`): `Helicity` = u.w / (|u| |w|) with the velocity in the tunnel frame, faded in between `HELICITY_FLOOR` = 1 and 2 U / ref_len of
vorticity (1 % turbulence has 0.2 to 0.3, whose direction is noise) and out where the air is slower than 0.02 to 0.08 U; `Q` with the scale ending at the Q of a solid rotation of
`vorticity_range`. Helicity as a colour of the vortex layer was tried and left out: its sign differs from the rotation about the wind in 1 to 6 % of the
vorticity (wing 8 and 18 degrees, sphere, car; `catch helicity`).
Particles with weight (`drops.rs`, `drops.wgsl`, `drops_draw.wgsl`, `ViewSettings::drops`): one-way coupled points with Schiller-Naumann drag and gravity.
`Frame::drops` (`DropMotion`) holds the whole physics in units of wind and world: way to take on the speed of the air, Reynolds number at slip U, gravity, fall.
The app makes it from kind, size and the real chord and speed (`Engine::real`). Every step solves the equation exactly for constant air (exponential), so any
Stokes number is stable; steps are at most 1.6 cells, 0.35 near walls. Outside the box the air is the free stream, so rain may start above it.
480 000 slots (96 000 in economy) are released one after the other from a window across the undisturbed flight, at scrambled Sobol points: constant flux per
area without bias, and far less noise than random points. One in 16 starts from a wider window and is drawn; only the others are counted. A hit is where the
trilinear wall distance crosses zero, or where its gradient turns round in something thinner than a cell.
Total catch = hits / particles whose undisturbed line meets the same geometry, counted when they are due. Local catch (`BodyColor::Catch`, 8 bytes per cell,
only while shown): hits and, from up to a million surface samples, area, both binned one cell off the wall along the normal and read with a quadratic B-spline;
their ratio needs no correction for curvature or grid. Counts halve after 40 reference lengths of wind and start anew when bodies, flow or particles change;
after a move the particles are released again once the body rests. `Renderer::follow` flies one particle and one weightless grain, a point per cell of flow; the
path is drawn as strokes. Counts and path are read back without waiting, like the loads. Off, the layer holds nothing.
Checks: `cargo run --release -p k3d-render --example catch`, ignored GPU tests in `drops.rs` (straight flight, cosine on a sphere).
Rotors (`Frame::spinners`, `Frame::wind`): blades are no walls, so nothing is painted on them, and their turning restarts neither the averages of the flow nor
the counts of the rain. Smoke leaves the tips over the arc that they swept since the last carry (`blade_smoke` in `common.wgsl`), dye the blades themselves.
`wind` is the speed of the undisturbed air in the unit of the fields; colours that mean "faster or slower than the wind" compare with it. Rain needs a
wind and is off near hover.
In film mode `Engine::lead` hands the fraction of a solver step to what the flow carries, so lines pass evenly at any pace.
Film mode (`crates/core/src/project/film.rs`): a JSON plan of shots (camera keys, tracks over time, cuts of layer settings), rendered with a fixed
flow step per frame and piped to ffmpeg. The camera panel writes such a plan and starts a second process.
Recordings (`tape.rs`, `tape*.wgsl`): `start_tape` and `take_shot` gather a moment after a picture has been encoded: every node of the smoke lines
as three times 16 bits across the box, and the pressure in the cells up to 3.1 cells off a wall as one byte (Cp -1.6..1.6, a little beyond the colours).
The list of those cells is made once for a body at rest and anew whenever the walls have moved. `play` puts back what lies between two moments: nodes
move in a straight line between them, one that left the rake in between comes from its place there, and their speed for the colours is the way they made.
The pressure goes into the solver's own texture, so bodies are drawn as always; the next step of the solver writes it anew. The rest of the renderer
does not know whether the smoke is live.
The volume smoke of a recording (`tape_cloud.rs`, `tape_cloud*.wgsl`) is `show` itself, its density and the sense of rotation, at the full resolution of
the grid: clean air is left out in blocks of 4 x 4 x 4 cells, a block takes 11 words (number, range, 4 bits per cell between its ends, 4 bits of sense
per eighth). `cs_fill_cloud` unpacks a moment into a texture of its own and wipes the blocks of the one that was there. `cs_play_cloud` writes `show` from
two of them: both move with the wind towards the time in between, because blended in place everything would be there twice (moments lie 1 to 9 cells apart), and
the moment whose smoke would come off a wall counts less, or a veil shows before every nose. Light and march are those of the live smoke. Were a
recording to take more than 1 GB for it, the moments after the first few are taken at half resolution (a helicopter, a wing far beyond stall for 20 s).
Measured (picture against that of the flow, mean difference of 255, wing at 16 degrees, 8 M cells): 8 bits per cell 0.07, these blocks 0.08 with
the full sense of rotation, half resolution 0.6 to 1.0. Without the shift a rocket (8 cells between two moments) is off by 1.2, with it by 0.3; the
local velocity in place of the wind is no better. With everything, 30 M cells: 0.1 to 0.3 for wings and rockets, 0.2 to 0.5 for a sphere, 0.2 to 0.8 for a helicopter.
While a recording is made the smoke is carried with every picture but gathered and lit only for the moments and every fourth picture (`smoke_rests`).
Frame cost target: < 5 ms at 1600x900 on the RTX 4080 with everything on except fog.
A `shots` example runs solver + renderer headlessly and writes PNGs; it is how the look is checked.

* `Scene::pivot()`: quarter point of the main wing's mean chord, else the middle of the bounds; with a single spinning body or
  propeller that point is moved onto its axis, because blades make the bounds lopsided and thrust would show up as Cm.
* `Scene::bounds()` for placing objects: quick, imported meshes count with their own box.
* `profile::to_dat` writes a section in Selig order; `parse_dat` gives the very same points back. `profile::naca_problem` says why a code is refused.

## k3d-gas

The live page (a slice or a round body): `lib.rs` with `euler.wgsl` (the flow), `outline.rs` (the body), `picture.rs` with `picture.wgsl`; the program around it is described under k3d-aero.

`les/` is turbulent flow faster than sound in three directions, implicit LES, calculated first and looked at afterwards. `core/src/flow/fast` records it, `app/src/areas/shock/turbulent` is its screen.

| file | holds |
|---|---|
| `les/setup.rs` | what a caller chooses: `Scheme`, `Wind`, `Layer`; the oncoming wall layer and its eddies |
| `les/body.rs` | `Body`: a distance function, or a `Mesh` of triangles with parts; what lies in it and where the way between two centres meets its skin |
| `les/space.rs` | cells of changing width, weights of the face states on them, the walls that a body makes between them |
| `les/fit.rs` | `Fit`: cells for a body of triangles, a Mach number and a budget, or the reason why none fit |
| `les/card.rs` | buffers and pipelines |
| `les/readout.rs` | what comes back: the flow, sums for means, save and load |
| `les/sample.rs` | the flow on even cells in textures: velocity and pressure, rotation and lost pressure (`Sampler`), shocks (`Shocks`) |
| `les/mod.rs` | `Les`: the steps in time, submissions sized by the measured time of a step |
| `les/shaders/` | joined to one program in `card.rs`: `state` (bindings, access to cells, edges), `flux` (face states, HLLC and HLL), `shocks` (where the limiter works), `step` (a stage, the longest step), `body` (what lies behind a wall), `noise`, `means`, `budget` (mass through walls and edges, pressure on the walls) |
| `examples/base/` | the blunt cylinder of Herrin and Dutton: `case` (cells, body, run), `measure` (base pressure, bubble, waves around the axis), `pictures` (files for numpy), `main` (command line) |

| `examples/body/` | bodies of triangles (NACA RM-10, the rocket of the program): `shape`, `loads` (pressure drag by parts, friction of a plate by van Driest), `main` |

`mod.rs` uses `card` and `readout`, `card` uses `setup` and `space`; `setup` uses `space`; nothing goes back except that `readout` adds to `Card` and `Les`. In the example `main` uses the others and `case` uses `measure`;
`tests/base.rs` takes `case` and `measure` from there. `tests/les.rs` holds the exact answers, `tests/walls.rs` plates thinner than a cell, `tests/mesh.rs` triangles against distances and loads; all run their flows with `tests/flow`.

Walls: a wall belongs to a free cell and one of its six sides, wherever the way to the next centre meets the body, even if that centre is free again. Its normal is that of the skin at the
meeting point, and behind it stand the images of the cell and of the one before it. Never one image per cell of the body: at the rim of a base it served two walls and 1 to 2% of the wind
blew out of the base, and a plate thinner than a cell carried half its load (`Les::budget` finds such leaks).
A slanted skin still takes in a little through its steps: 3 to 4% of the mass on the front of a cone at 32 cells per radius, 0.8% for a sphere at 30 and 0.3% at 60.

Triangles: the lines of centres are cut with the triangles themselves, so no fin is too thin; closed parts may overlap (surfaces are counted along the line), and where a hole leads one
axis astray the other two outvote it. Loads are the pressure in the cell times the side of the cell, not the momentum of the flux: the little air that a slanted skin takes in made a cone's drag a fifth too small.

What the numbers are worth, only what was measured (cells: per diameter; minutes on an RTX 4080 Laptop). Finer cells help the first two rows; the base pressure they move without settling it:

| quantity | where | error | against | cells, minutes |
|---|---|---|---|---|
| pressure on a pointed nose, wave drag | cones, Mach 2 to 5 | -0.4 to -2.9% | exact | 64 at the end, under 1 |
| pressure in front of a blunt nose | sphere, Mach 2 to 5 | -1 to -3%, -0.3% at 120 cells | exact | 60, under 1 |
| pressure on plates and fins | plate at 5 degrees, Mach 2, from half a cell to 1.5 cells thick | up to 2% under it, 8% above | exact | 40 per chord, under 1 |
| pressure drag of a slender body without base | RM-10 alone, Mach 1.6 | -11% (0.043 for 0.048) | tunnel | 40, 1 |
| pressure of body and fins + van Driest friction, without base | RM-10, Mach 1.6 to 2.5 | +4 and -2% (tunnel), -4 to +18% (flight) | Report 1160, whose own tests differ by 10% | 40, 2 |
| base pressure, wall layer given | cylinder, Mach 2.46 | -17, -8, +1, +7% at 60, 80, 100, 120 cells: not settled | Herrin and Dutton | 4, 11, 14, 19 |
| the same | Mach 1.5, 2, 3, 4 at 80 cells | +6, -12, -24, -25%; Mach 3 at 120 cells -11%, Mach 4 at 100 -18% | NACA TN 3819 | 5 to 18 |
| base pressure of a whole body | RM-10, Mach 1.6 to 2.5 | -39 to -51% of flight with friction on, 0 to +53% with it off; 64 cells as 40 | Report 1160 | 40 to 64, 2 to 9 |
| length of the bubble behind a base | cylinder, Mach 2.46 | +40, +28, +19, +14% at 60, 80, 100, 120 cells | Herrin and Dutton | as above |

So: picture always; pressure of nose, body and fins as a number; base pressure and with it the total drag of a blunt body never as a result of this solver, a table of measurements is better.
Not measured at all: Mach below 1.5, angles of attack of whole bodies, separation from a round skin, side forces (at angle 0 the fins of the RM-10 give up to 0.014 where there should be none).

Tried and left off: `Wind::viscosity` (friction of a turbulent layer on the walls). It thickens the layer ahead of the base as it should and makes the bubble behind it no shorter. Along the RM-10 it grows a layer as thick as that of a plate (momentum thickness 15 to 20% more), and the suction of the base falls to between a quarter and a half, below the measured one.

## k3d-aero

Classical aerodynamics on the CPU, independent of the flow simulation. Written from published theory only: XFOIL and
XFLR5 are GPL, so none of their code, text or icons may enter this project. Their results are used as reference data.

* `foil`: linear-vorticity panels coupled with two-equation integral boundary layers and e^N transition, solved together
  by Newton. `solve`, `inviscid`, `polar`, `polars`, `at_cl`, text polar read and write, section edits (flap, scale, gap, blend).
* `wing`: `Airplane` made of `Surface`s with `Station`s; nonlinear `lifting_line`, `vortex_lattice` (drag in the Trefftz
  plane, profile drag from section polars), `neutral_point`, `trim`, `stability`.
* `rotor`: sections at all angles from polars of `foil`, blade elements with momentum theory in axial flow (`axial`, after Ning), a rotor in edgewise flow
  with flapping blades and its trim (`forward`, Glauert and Drees), power over speed of a helicopter (`helicopter`). Checked against NACA and NASA reports in the
  example `rotor_compare`; its numbers from the propeller database of the University of Illinois have no licence and are not in the repository, the example skips them.
* `rocket`: finned rockets up to Mach 5 (`MAX_MACH`) and 10 degrees (`MAX_ANGLE`); beyond them it returns `Problem` or None, never a number. Below `SUBSONIC` (0.8)
  and above `SUPERSONIC` (1.2) the parts have methods of their own; `up_to_sound` and `rise` lead from one to the other.
  `normal`: slopes and centres of nose, tail cone and fins after Barrowman and Barrowman (1966) with Prandtl's rule for the fins, and the crossflow lift of the
  body after Allen and Jorgensen (NASA TR R-474). Of the interference only the gain of the fins, 1 + r / (s + r), is counted. The lift that the fins leave on
  the body (NACA Report 1307) would raise the slope of the Arcas from 9.8 to 12.8, measured about 10 near zero angle, and move the centre back, the
  dangerous way. The factor for six fins (half the gain) is that of R. Nakka's appendix B; five lie between.
  `drag`: chapter 4 of Barrowman's thesis (NASA TM-2001-209983). Two changes: his corrections with K fit the value at Mach 1 but
  lower the one at rest; here the curve goes through both. Equation 4-50 has a misprint (0.29 for 0.029), and 3-96 lacks a pi / 4, so it is not used.
  Below Mach 1 there is no curve for elliptic noses, they count as ogives. `Edges`: a sheet with a round front and a square back, sharp at both ends, or a wedge (for a
  measured rocket, not offered in the window). Sharp fins near Mach 1: 4 t^(5/3), the factor set after the Arcas.
  `wave`: tables for noses and tail cones faster than sound, from `crates/gas/tests/waves.rs` (half an hour on a card), cones exact. Do not edit them by hand.
  Faster than sound the lift of the fins is the exact linear one of a rectangle and of a triangle, mixed by taper; the tube behind the nose lifts too
  (`Part::Tube`, fitted to the tables of NACA Report 1328). What the fins leave on the body is still not counted: the slope is 10 to 25% low, the centre a little too far forward.
  `flight`: a point mass with the 1976 atmosphere, Runge-Kutta, on a rail and then along its own path. `fly` takes any drag, `Rocket::launch` that of the shape;
  the jet takes its part of the base away while the motor burns. A launch takes one or two milliseconds. `Motor::read`: RASP files.
  `Verdict::of` takes the Mach number: between 0.6 and 1.2 it asks for up to 0.8 calibres more (`allowance`), because the Arcas lost that much there.
  `tests/rocket.rs` holds theory, limits, the Arcas (NASA TN D-4013 and D-4014, read from their figures; works of the US government) and the Basic Finner (DREV TM-9703);
  `tests/flight.rs` the closed formulas and the Super Loki Dart (NASA CR-61238); `--nocapture` prints the tables.
  Nothing comes from OpenRocket or RASAero.
* In the program: `analysis/wing/` runs on a worker thread, converts the scene to an `Airplane` and caches section polars;
  `panels/analysis.rs` is the frame of the window (key A), `areas/wing/analysis.rs` its pages about wings.
* Faster than sound: a page in place of the tunnel (`Panels::shock`, `areas/shock.rs`), with a flow of its own (`k3d_gas::Gas`); the tunnel rests meanwhile.
  `core/analysis/supersonic.rs` has the bodies as outlines (`Case`), measures the flow (`measure`) and sets the exact answer beside it
  (`aero/src/supersonic.rs`). In `euler.wgsl` a cell inside the body is the mirror image of the flow outside, found with the distance of every cell from the
  outline, so any closed outline will do. Shocks: where neighbours differ by more than 1.8 in pressure, HLL takes the place of HLLC, else the bow shock of a
  sphere buckles on the axis; both sides of a face must decide alike, therefore a pass of its own. A tip thinner than seven cells looks blunt to the grid:
  `Outline::push` takes the pressure from further back there. Wedge and cone end in a shoulder, or a detached shock would run ahead for ever.
  Steps per frame follow the card (`Flow::advance`); one that manages fewer than 12 gets half the cells each way.
  Shade `Entropy`: (s - s ahead)/R on a logarithmic scale from 1e-4 (rounding stays under 1e-5 ahead of the body) to a shock across the flow; what is further below zero
  is an error and violet. The legend gives it as lost total pressure, 1 - exp(-s). `entropy_behind_shocks` in `gas/tests/exact.rs` holds values and colours.
  Which faint lines are real: `core/tests/lines.rs` (five minutes on a card; `Method`, hidden, switches the slopes and the fluxes, the usual shader stays as it is).
  Real: the fan at a shoulder, the shocks and fans of tail cone and base, both shocks behind a sphere (their place moves with the wake, which friction would decide in real
  air), and the pale line from the end of an ogive, where the slope of the pressure jumps. Made by the calculation: the line that falls back from where a shock meets the
  upper or lower edge (as strong on every grid, 9% of the shock at a wedge of 12 degrees and Mach 2, but gone with more air above: the edge copies the air straight below it),
  the second line behind a sharp tip or a sharp end, the band of entropy on the skin after it and the dark wake of a section (the cells see a blunt tip; all of it goes with
  the cells, and changes when the body moves by half a cell), and the stripes behind the shock of a cone, under 0.1% of the pressure ahead. The fluxes and `STRONG` change only
  how strong the second line at a sharp end is; first order smears every weak line, real or not.
* Bodies: `aero/src/body.rs` has the drag and the moment of one (`push`: couple of a slender body slice by slice; the lattice gives the wind at every slice and `Lattice::leads`
  says where a wing passes through, there the body adds nothing), `analysis/wing/bodies.rs` finds those of the scene (`is_counted`: fuselages and long ellipsoids along the
  wind), measures their skin on the mesh and leaves out what lies inside another body. `Coefficients::cdb`, part of `cd`; `readout` calls a scene complete
  when every visible object is counted.
* Flight: `aero/src/performance.rs` turns pairs of CL and CD at one weight (`Level`) and a `Drive` into glide, climb, endurance and range, and is cheap enough
  for the thread of the window. `analysis/wing/flight.rs` makes the pairs on a thread: `Analysis::FixedLift`, every angle at its own speed, polars at ten
  Reynolds numbers (`Cache::fine`) because 1 to 6 times the slowest speed is a wide range. `Settings::power` belongs to the setup of the scene; the other
  analyses set it to its default before they compare questions, so that a new battery starts nothing anew.
* One measure over a range: `analysis/wing/sweep.rs` flies the scene again for every value on a thread with polars of its own and tells after each;
  `areas/wing/sweep.rs` is the page. All designs keep the metres per scene unit of the present one, so the mean chord in metres follows the shape (with a
  fixed mean chord a change of taper would secretly resize the wing). They carry one load: what the present wing carries at its best glide, kept after a
  design was taken, or every answer would ask for a longer wing. Between whole degrees two parabolas in CL are blended; the finer angles only find the stall.
* On the wing: `analysis/lattice.rs` turns a report into `k3d_render::Overlay` (sheet of panels, fills, strokes; world units),
  `Renderer::set_overlay` keeps it until the next one. Switches: `ViewSettings::lattice`. Places come from `geom::wing::Skin`
  (span share, x/c, side of the loft) and the matrices of the drawn parts, never from the lattice's own corners, so a late
  report cannot leave the wing; totals and balance points are hidden until the report fits the scene. Panels are matched by
  `Lattice::rows` and `strip_edges`. Colours: Cp above minus Cp below on the scale of the pressure legend, doubled as needed.
  Span lift and induced drag use the circulation of a strip, not its `cl`: the outermost strip also holds the pull on the tip edge.
* Section polars exist for every section that is given (`geom::wing::sections`), each at five Reynolds numbers; between two of them the polars are blended
  like the outline. Those that are missing are calculated at the same time.
* Skin friction on the wing (`Lattice::friction`, `Settings::friction`): `analysis/wing/friction.rs` solves the sections of up to nine strips per half at their
  own Re and lift with `foil::at_cl` and interpolates between them; `lattice.rs` lays the result over both sides with the transition line.
* The bar under the coefficients (`panels/measure.rs`, `breakdown`; the shares of the fast analysis in `areas/wing/measure.rs`) divides the drag that stands large above it: friction, form and induced drag for
  the fast analysis; friction by the wall law and all the rest for the simulation.
* Signs: positive `beta` in the scene is nose toward +z, in `Flight` wind from +z; `analysis/wing/mod.rs` turns it round and moves the
  main wing to z = 0, where the lattice mirrors.
* `analysis/readout.rs` decides where the large CD and L/D of the measurement panel come from: the fast analysis for a scene of
  wings only, at rest, symmetric, away from the ground, not stalled and with a current report; the simulation otherwise. The last report is held for
  2.5 s while a new one is made, and the analysis comes back after 0.4 s of being usable, so the source does not flicker.
  Trim beyond the first stall gives a reason (`TrimProblem`), no numbers. Up to four reports are kept for comparison (`Analysis::keep`);
  they are pale lines on the wing page and extra rows with a `curve` column in the wing polar CSV.
  CL, Cm, the plots and the CSV files of the measurement panel are always those of the simulation, and say so.
* `project/export/` writes the tables (CSV, and the polar text of XFOIL and XFLR5, which some readers take apart by line and column).
* `Shape::Windmill` is the propeller of versions 0.1 to 0.3, back for its picture: walls that turn (`Object::spin`), tip speed at most about 1.35 times the wind, no thrust. `Shape::Rotor` is the one that
  is calculated. Old files with a `Propeller` still become a `Rotor`.
* Model files: `geom/src/mesh.rs` (`load`, `EXTENSIONS`), `formats.rs` (STL, PLY, OFF, 3MF) and `step/` (AP203/214/242). `part21` notes where the entities stand and reads
  one when asked; `curve` and `surface` give points and parameters; `face` unrolls the edges in the parameters of the surface, cuts bands and caps open and fills them with a
  constrained Delaunay triangulation (`spade`); `mod` finds the parts, their places and colours. Neighbouring faces share the points of an edge, so the shell is closed.
  Chords stay within 4e-4 of the size of the model, at least 12 to a turn. Checked against foxtrot on 39 files (NIST, assemblies): volumes agree, it also reads the four on which that one stops,
  and the CRM aircraft of NASA (265 MB, 38 041 faces) takes 2 s with 13 faces left out. Not read: IGES, tessellated STEP, the files of single CAD programs.
* `project/reshape.rs` changes a whole section (flap, thickness, camber, trailing edge, blend) from the outline it had when the
  group was opened, and `profile::fit` turns the result into nodes: least squares for the handles, more nodes until the
  outline is within 0.02 % of the chord (0.052 % measured at worst, between nodes beside a flap hinge). Custom sections go to the analysis
  through `profile::open_path`, which finds a blunt trailing edge.
* Checks: examples `foil_compare` and `wing_compare` against `validation/xflr5`. XFLR5's lifting line ignores sweep, so
  it is no reference for swept wings.
* `foil::polar` walks outwards from zero lift. A bubble at the trailing edge can leave a gap of two degrees without a solution far below stall, and
  Newton can settle on a second, false solution there with lift that drops. So a branch ends only after four failures and four degrees, and within five degrees of the
  first solution a drop of the lift by more than 0.1 is refused.

## Checking a change against the state before it

`python validation/regression/compare.py` builds the last commit and the files on disk, puts both through the same work (pictures without a
window, scenes of earlier versions, the interface driven by scripts, films) and compares pictures, numbers and saved files byte for byte. `--quick` takes two
minutes, `--only rocket` one subject; a tag, a commit or a program file as first argument compares with that. The old program runs again
wherever a difference shows up, so that what it cannot repeat itself is called "unsteady" and not a change. Through Vulkan an NVIDIA card (driver 621.47) now and then rounds
differently for some seconds: the same solver steps on the same data then end in other last digits. The same work through DirectX 12 (149 repeats)
and on an Intel card (35) was equal to the bit, so where the old program wanders, DirectX 12 settles it. A tidying step may leave no
"DIFFERENT"; after a change on purpose the pictures of the differences show whether anything else moved. The numbers depend on the graphics card, so
nothing is stored. Scripts wait with `ready` until all is built and calculated; fixed times made slow starts look like changes.

Without a graphics card GitHub checks every push (`.github/workflows/check.yml`, Windows and Linux): no clippy warning, all tests that need no
card, and one picture drawn by software. What clippy may not complain about stands in the root `Cargo.toml`. The same by hand, with the
tests on the card, which GitHub cannot run:

    cargo clippy --release --workspace --all-targets -- -D warnings
    cargo test --release --workspace
    cargo test --release --workspace -- --ignored --test-threads=1

## The program (core and app)

* Central 3D viewport: orbit (left drag on empty space), pan (right/middle drag), zoom (wheel), F frames
  the model, 1/3/7 axis views. Click selects an object; gizmo W move, E rotate, R scale.
* The interface shows little at first. `panels/start.rs` asks what to look at; it covers everything while `Panels::start` is set, and the flow stands
  still behind it. It comes at a start without `--preset`, `--scene`, `--script` or `--open`, from the logo and with Ctrl+N. `areas::starts` says what is on it,
  and a test sees that every preset can be reached.
* Left: angle and speed, the few fields one changes most, then headings (`theme::fold`): more shape, controls, position, scene, tunnel, view. Right: CL, CD,
  L/D, state and one curve (`areas::main_chart`), everything else below "Details". `Studio::open` holds the open headings and is remembered with the
  settings, like the last files (`Settings::recent`). A new control goes below a heading unless most people need it every time.
* Recording the flow (`flow/tape.rs` what a recording holds and its file; `flow/engine/tape/`: `recorder.rs`, `player.rs`, `estimate.rs` time and size
  before it is made, `mod.rs` what they share: which is at work, the layers, the way back; `panels/tape.rs` only shows and asks).
  `Engine::deck` says where the picture comes from. While `Taking`, the engine chooses the steps itself: the flow settles for as long as the smoke lives
  (1.3 lengths of the tunnel, at least 5 chord passages), then a moment is taken 30 times per second of the recording, however long the steps take. A
  second is one chord passage, or a second of the scene's own animation. While `Playing` the solver rests; it only follows walls that move. Whatever
  changes the flow ends both, and leaving gives back the layers and the cells of before. `Tape` needs nothing of the solver but the box, so a
  recorder for another solver can fill it. The volume smoke is recorded too if it is shown when the recording begins; the question before it says so.
  The smoke lines always are. Playback begins with those of the two that the live flow showed, with the lines if it showed neither.
  Its size depends on how much of the tunnel the smoke fills (30 M cells: rocket 2 %, wing at 4 degrees 4 %, at 40 degrees 15 %, helicopter 25 %), so while the question is
  open the blocks of the live smoke are counted now and then (`watch_smoke`), without fetching them. A file (`.k3rec`: the JSON of the scene, that of the recording, then plain words) opens like a scene, with the very box it was made in.
  Version 2 has the volume smoke of every moment behind its other words; a recording without it is still written as version 1. `Tape::load` checks all that a file
  says before anything of it reaches the player or the card. `Air` keeps the wind of the tunnel, which near a strong rotor is not that of the scene.
* Recording flow faster than sound (`flow/fast/`: `setup` body, refusals, cells, boxes and levels; `cost` time and size beforehand; `run` the solver in portions of a tenth of a
  second; `stage` body and flow for the renderer; `show` a recording without its solver; `result` pushes on the parts and what the file says; `desk` which of all that goes on, and the
  way back when a recording is given up). `areas/shock/turbulent/` shows it (`controls`, `player`, `numbers`), `panels/player.rs` is the bar that both kinds of recordings share, and
  `examples/fast.rs` makes and shows them without a window. A `Tape` like any other, of two boxes: a narrow one with
  the cells of the solver for smoke, lines and wall pressure, and a wide, coarser one for the shocks. A second is two diameters of wind, after the wind has gone once along the body and 14 diameters
  more. The smoke is not carried: it is the air that lost pressure for good (entropy over that of the wind), which shows the eddies as fine as the solver has them; smoke that seeps from the walls, as in the
  tunnel, made white boards behind the fins. A shock is a change of density from cell to cell where the air is squeezed; not per length, or it would fade where the cells are wide.
  `render/shocks.rs` marches through them as veils. A plane through the middle was tried in their place: it reads well from the side only.
  Rocket at Mach 2, 19.5 M cells, 40 per diameter: 10 s of recording take 2 min 20 s and 820 MB (shocks 390, lines 320, smoke 115), playing 110 to 170 pictures a second at 1600x900 (RTX 4080 Laptop).
  In the file `Tape::about.fast` holds Mach number, angle, level and pushes, always as version 3; a recording of the tunnel has none and keeps versions 1 to 3.
  Drag of the parts of the ready rocket at angle 0, recording (fast analysis): body 0.082 at every level (0.083) at Mach 2, 0.075 (0.076) at Mach 3; fins at Mach 2 0.174 `Draft`,
  0.266 `Normal`, 0.242 `Fine` (0.230), at Mach 3 0.123, 0.180 and 0.198 (0.216). The fins are 1.2, 1.8 and 2.4 cells thick there with blunt edges; below 1.7 cells no number is shown for them, whatever the level
  (`Fast::doubt_of_fins`). The base is never shown from here.
* Over the picture: one bar at the bottom with pause and the common layers, the others in its menu; colour scales at the top right.
* Bottom: timeline (scrub, keys, drag keys, copy/paste pose, loop length, play), and the section editor
  as a mode: pen, drag nodes and handles, insert/delete, auto-smooth, cut into two parts, NACA/.dat/SVG load.
* Wings with breaks (`areas/wing/stations.rs`): a table with a row per station takes the place of the sliders for taper, sweep, twist and dihedral; span and chord
  then scale the whole wing. An edit in the table keeps all other stations at their lengths (that of the root chord or the tip changes the shares of the
  others). `Studio::station` is the chosen row; the picture marks its section line, an open section editor follows it, handles at the leading edge move breaks along the span.
* Undo/redo by snapshots of scene and `Setup`. File: new, open, save, save as, import model, export CSV, screenshot.
* `project/setup.rs`: `Setup` holds what belongs to a scene besides its objects (alpha, beta, tunnel Re, inlet speed, turbulence, margin,
  clearance, real chord and speed, Ncrit, trip, mass, CG, camera path). The controls change engine and analysis directly;
  `Studio::note_setup` compares once per frame and records a step of undo, one per drag or typed number. A sweep borrows the angle, UDP and
  the demo are adopted without a step. In the file they are extra fields behind those of `Scene` (`Extras`: setup, camera, page of the
  analysis window). `version` stays 1: 0.1 skips the fields, and a file without them opens as before.
* Two Reynolds numbers, one rule: everything of the simulation is at `Engine::effective_re()` (the one asked for, or the highest that the
  grid resolves), everything of the fast analysis at `analysis::wing::Settings::re()` = real speed * mean chord / 1.5e-5 m2/s. Nothing is
  calculated back from the other. But a tunnel that is at the real number follows it when speed or chord are changed (`measure::linked`). The default real aircraft (0.15 m, 10 m/s) has the Re at which the tunnel starts.
* `flow/metrics.rs`, steadiness: after the time that a change needs, the newest 6 passages (at first half of the time since the change) are
  split into halves. A change of CL or CD from half to half beyond the limits, and beyond what chance does in a swaying flow, keeps the
  verdict open; then the scatter decides between `Steady` and `Fluctuating`. After a verdict only a new change opens it again. The limits
  were set on recorded loads (`crates/core/tests/data/flow`: wing at 6, 16 and 40 degrees, after a sweep, sphere, car; made by `record_histories`).
  In a sweep the average over whole periods of the wander decides, as before. `FlowState` has hysteresis (0.28/0.20 and 0.08/0.05).
* Below 32 cells per chord (24 along other bodies) the simulated CD and L/D are not shown.
* `Tunnel::margin` is None until the user chooses: 1 with a wing or for a rocket, 1.3 for a rotor without one, 2 for the rest.
* `project/import.rs`, `shell/import.rs`: files are read on a thread of their own, vertices for the picture are made by the builder's worker. A model replaces an
  untouched preset, else it lands beside the others; a `.dat` for the selected wing becomes its section.
* Two designs side by side (`flow/pair.rs`, `analysis/compare.rs`, `shell/compare.rs`, key C). A is the scene that is edited, B a frozen `Scene` in `History::beside`; the undo history decides
  whether there is a comparison, so freezing, replacing, swapping and ending are steps of undo. B is not part of the file and never makes it dirty.
  `Pair` holds the second `Engine` (`Engine::twin`, sharing the compiled shaders of the renderer) and knows nothing of the window; films use it too
  (`Shot::beside`, a file or a preset). `Pair::follow` runs once per frame: `Engine::mirror` copies camera, layers and the state of the air; ground
  and surface flow of the scene count as air. Both have the same Reynolds number, each on its own mean chord.
  One box for both: A chooses it from the union of both extents (`Scene::auto_domain_beside`) and B takes it over, so cells, placement and time
  step are the same. Neither flow steps until both have it, and when their step counts differ the one ahead starts anew. The walls are baked at
  exactly the same distance (`BakeCache::exact`), and `Engine::shift` moves B by less than a cell so that the noses (`Scene::nose`) lie alike
  between the cells; on the ground both touch the belt. Equal designs give equal flows, forces and pictures to the last bit (ignored GPU test).
  `tuning::common` picks the cells: the same for both, no more than now, at most 1.5 times as many in all, half of the memory budget each; a card
  that would need over 20 ms for two steps of both is refused with the reason. The old tunnel returns at the end. Each picture draws half of the dye and smoke points.
  The panel compares only within one source: the fast analysis if it knows both, else the simulation. Differences below the
  fluctuation of the two are "unclear", the simulated drag of wings is left out, and a wing against another body gets no difference, because their
  reference areas are of different kinds. A full memory or a refused tunnel ends the comparison; a lost device still ends the program, because the window hangs on it.
* Rockets (`analysis/rocket.rs`, `areas/rocket/`; `flight.rs` there is the page about the flight, `flown` keeps the last two flights).
  Motor and rail are `RocketParams::launch`, in metres and kilograms of the real one, so they take part in undo, files and comparisons but not in the mesh.
  `areas/shock/slice.rs`: `own` lets the supersonic page follow the rocket of the scene (`Case::of_rocket`), without fins, as the flow there is round.
  `RocketReport::of` takes microseconds and is made anew wherever it is needed, so nothing is kept or late.
  `summary` takes the place of the coefficients in the measurement panel. Large numbers and the verdict are at zero angle, the centre of pressure at the present one;
  the simulation gives normal force and centre in a small table beside them, never a drag. Fields are in centimetres; the ranges of the sliders follow each other, so that no
  impossible rocket can be made with them; a value that another change left outside its range is shown as it is. With the centre of gravity outside the
  body there is no margin. A new length changes `Setup::real_chord` with it in one step of undo, as for rotors. `Engine::cells_across` counts
  cells per diameter there. No sweep of angles: at 160 cells along the body one angle takes a minute.
  `flow/engine/checks.rs`: `a_rocket_against_the_fast_analysis` prints the comparison with the flow (`KUTTA3D_MEASURE="5 4 0 1;8 4 0 1"`).
* Rotors (`analysis/rotor.rs`, `flow/engine/rotors.rs`, `areas/rotor/`). `Engine::rotors` holds the reports, so that films and pictures without a window have them too; its thread starts with the
  first rotor. A `Job` is one rotor with its real size, speed and angle to the wind; polars are cached per section and Reynolds number (1.8^k), so sliders are
  followed live (about 6 ms for a propeller with its curve, 35 ms for a helicopter). A propeller is calculated in axial flow; a helicopter in hover likewise,
  else trimmed to its weight with the disc as it stands in the scene. The blades' angles are never entered.
  The coupling goes one way: thrust and torque become a `DiscTable`; what the flow does to the inflow is not given back. A wing half a chord behind the disc changes
  the inflow little, and everything about the rotor on screen comes from the analysis anyway. The solver's own `DiscLoad` is used by checks only.
  `Pace`: the inlet speed that the slipstream allows (in steps of 5 %, so that a small change leaves the flow alone) and the measuring speed, the wind up to a slipstream
  of twice the wind, else half the slipstream. In hover the tunnel keeps `CALM` = 0.1 of the induced speed as wind, along the axis of a propeller, across a
  level rotor. Passages, averages, Reynolds number and colours all use the measuring speed; the picture then says V₀ instead of U. A braking disc acts with at most C = -0.8.
  The first loads are waited for before the flow starts; later ones come while it runs. `turn_blades` turns the blades with the slow motion of the
  flow, limited to a ninth of the way to the next blade per picture. Two compared flows wait until both have their loads and share wind and pace (`Pair::follow`).
  A moving object moves its disc, but its own speed is not added to the wind.
  Lengths in the inspector are metres. Where a rotor leads the scene its real diameter is `Setup::real_chord`, so a new diameter changes both in one step of undo.
* Numbers on screen follow the language (`Lang::digits`, `Lang::percent`, `theme::digits`; fields through egui's number formatter): decimal
  comma and %12 in Turkish, point and 12% in English. Fields accept both. Files always get a point.
* Flow: Re (log slider), inlet speed, quality (cell budget 1/3/6/12 M), margin, ground, symmetry auto/off,
  steps per frame auto (targets 60 fps from the measured GPU time) or fixed. Space pause, N step, . reset.
* Geometry is rebuilt on a worker thread, newest request wins; the UI never stalls.
* CLI: `--scene file`, `--preset name`, `--fullscreen`, `--hide-ui`, `--udp addr` (the original's
  text protocol: AOA, SPD, CTRL, GLOW, STREAMLINES, PARTICLES, MODE, DEMO), `--shot out.png --seconds n`.
