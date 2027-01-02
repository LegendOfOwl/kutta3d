# Kutta 3D

![Partially Successful](https://img.shields.io/badge/Partially%20Successful-FACC15?style=for-the-badge)

A real-time 3D wind tunnel for the desktop. Build a wing or drop in a model, turn the angle of attack and watch the air.
Rebuilt from scratch in Rust and wgpu, inspired by the 2D [kutta](https://github.com/crgimenes/kutta) by Cesar Gimenes.

[Türkçe](README.tr.md)

![A grid of air bending over a wing](docs/hava-izgarasi.jpg)

[![Watch the video](media/poster-v4-play.jpg)](media/kutta3d-promo-v4-small.mp4)

*The bending grid is not an effect: the lines are carried by the simulated flow. The part that passes over the top reaches the trailing edge first.*

> **This is not validated CFD.** It is a tool for learning and for the first steps of a design. It shows the shape of the flow
> well; how far each number can be trusted is measured [below](#how-far-to-trust-the-numbers). Do not base a real aircraft on it.

**State of the project:** an experiment that has reached its end with version 0.9. No further versions are planned; what is still open stands in
[docs/IDEAS.md](docs/IDEAS.md). The licence is MIT: take it further if you like.

## Download

From the [releases page](https://github.com/LegendOfOwl/kutta3d/releases):

| File | For |
|---|---|
| `...-windows-x64-setup.exe` | installing on Windows, no administrator rights needed |
| `...-windows-x64-portable.zip` | running without installing |
| `...-linux-x64.tar.gz` | Linux: unpack and run `./kutta3d`, or install with `./install.sh` |

The Windows program is not signed, so Windows may warn at the first start: choose "More info" and "Run anyway".
The interface is in English and Turkish. It follows the system; the button at the top right switches.

It needs a graphics card with Vulkan or DirectX 12. Speed depends on the card; fewer cells under "Tunnel" keep it fluid on
weaker ones. As an example, an RTX 4080 Laptop reaches 63-70 fps with 8 million cells and smoke. See
[what was tested](#tested-on).

From source, with [Rust](https://rustup.rs) installed:

```
cargo run --release -p kutta3d
```

## What it does

- **Wings:** NACA 4/5-digit sections, span, taper, sweep, twist, dihedral, winglets, flaps and ailerons. "Add break" splits a wing
  into panels (up to seven), each with its own chord, sweep, dihedral, twist and section, in a table from root to tip; the breaks can also be
  dragged along the span in the picture. The airliner and the sailplane are built that way.
- **Start screen:** wings and aircraft, propellers and helicopters, rockets, or any other body. You choose what to look at, and only its settings
  appear; what one needs less often stands below headings that stay open once you opened them.
- **Your own models:** STEP from any CAD program (solids, assemblies and colours), STL, 3MF, PLY, OFF, OBJ and GLB/glTF with their
  material colours, SVG outlines and `.dat` sections. Files that only their own program reads, such as SolidWorks `.sldprt`, have to be saved as STEP there. Drop the file on the
  window: a model takes the place of an unchanged preset, or else stands beside the other objects; a `.dat` becomes the section of
  the selected wing.
- **Pictures of the flow:** shaded smoke shed from the surfaces, a bending grid of air, streamlines, surface dye, section planes,
  surface pressure, skin friction with friction lines (the "oil flow" picture) and force arrows, in three colour schemes (one is safe for colour-blind viewers).
  Section planes show speed, pressure, vorticity, helicity (how much the air turns about its own way) or the Q-criterion (where rotation outweighs strain).
- **Rain and dust (key P):** rain, cloud droplets, sand or snow that do not follow the air exactly, with real drag and gravity for the real size and
  speed you enter. "Catch" on the surface shows where they strike (cloud droplets: where a wing would ice up), the measurement panel how many.
  "Follow a particle" draws the way of one beside that of weightless air, with speed and pressure along it.
- **Propellers and helicopter rotors:** diameter, blades, chord, pitch or twist, and rotation. Blade elements give thrust, power, efficiency
  and, for a helicopter of the mass you enter, the power over speed; the program finds the blade angles by itself. The flow gets that thrust
  and swirl as a disc, so you see the slipstream speed up, contract and turn, and what it does to a wing behind it.
  The "windmilling propeller" is another thing: its blades are walls that turn in the flow, so their wake and tip vortices are simulated, but slowly and without thrust.
- **Rockets up to Mach 5:** nose, body, boat tail and three to six fins, with the mass and the centre of gravity that you enter.
  Whether it is stable, by how many calibres, where the centre of pressure lies and what the drag is made of comes from the method of Barrowman and
  changes while you drag; both centres are marked on the rocket. The flow shows it coasting, with the motor off, as slow air without shocks.
- **Flight of a rocket (in the Analysis window):** choose a motor, or drop its thrust curve on the window (`.eng`, as [thrustcurve.org](https://www.thrustcurve.org) has them), and see
  how high and how fast the rocket goes, how fast it leaves the rail and whether it stays stable all the way, also past the speed of sound. "Show its shock waves"
  puts its body into the supersonic flow at the top speed. Still air; no wind, stages or parachute.
- **Supersonic, Mach 1.2 to 5:** wedge, cone, sphere, the body of your rocket and a wing section, with their shocks live while you drag the speed or the shape.
  A flow of its own beside the tunnel, a slice or a round body, without friction; the exact answer stands below every number that has one.
  Colours show the shocks, Mach number, pressure, temperature or entropy, the last as the total pressure that the air has lost in its shocks.
- **Supersonic in 3D, Mach 1.5 to 5:** the whole rocket with its fins in turbulent flow, up to 10° to the wind. Not live: it is worked out first, about 40 seconds
  for a draft and 2.5 to 7 minutes for the finer levels on an RTX 4080 Laptop (you are told time and size beforehand and can stop at any time), then played like any recording,
  with shocks, the smoke of the wake and the pressure on the surface. The large drag number is that of the fast analysis; the recording adds the pressure drag of nose and body
  (good to about 10%) and, except in a draft, of the fins (10 to 20%). At an angle it is a picture only. Rockets only so far, and no friction in this flow.
- **Compare two designs (key C):** freezes the present design as B and shows its flow beside the one you go on editing, with the same
  wind, angle, camera and cells; the differences stand in the measurement panel, each from one source.
- **Fast analysis (key A):** CL, CD, L/D, Cm, polars, span loading and stability of wings within seconds, from classical methods, shown
  as plots and in 3D on the wing. This is where to look for numbers. "Keep this curve" compares the polars of up to four wings.
- **Flight (in the Analysis window):** enter the mass and see glide ratio, least sink and slowest speed; with an electric motor, a battery and a propeller also
  endurance, range, climb and top speed, each with the speed at which it is reached.
- **Change a measure (in the Analysis window):** span, taper, twist or sweep over a range, everything else as it is. Shows the glide ratio and
  what it costs, bending at the root and the slowest speed with the same load; a click takes the chosen wing over. The weight of a larger wing is
  not counted.
- **Section editor:** nodes and Bézier handles, flap, thickness, camber, trailing edge gap and blending with another section; saves `.dat`.
- **Timeline:** key frames for objects and control surfaces; the motion is part of the simulation.
- **Export:** polars and span loading as CSV, section polars also in the text format of XFOIL and XFLR5.
  A wing goes out as a CSV table or as a plane of XFLR5 (XML with its `.dat` sections), and such a plane opens here; flaps are not part of that
  format. We checked the files by reading them back and against a plane that XFLR5 had read, not by opening a wing with breaks in XFLR5 itself.
- **Camera path and video** at 1080p60 (needs `ffmpeg`).
- **Recording:** the flow is worked out on a fine grid, which takes minutes, and then plays without a hitch, also slowly and back and forth, with a free
  camera. It holds the smoke if that is on when you record, the smoke lines, the pressure on the surface and the lift over time; the other layers belong to the live flow. It can be kept as a file (`.k3rec`) or made into a video.
- **Scene files (`.k3d`)** keep the angles, Reynolds number, real size and speed, mass, centre of gravity and camera path with the
  objects, and undo covers all of them.

![The start screen: wings, propellers, rockets or any other body, and a place for your own file](docs/baslangic.jpg)

![A recording of the flow over a stalling wing, with the time line below and the lift over time on the right](docs/kayit.jpg)

![A sphere faster than sound, with the shock ahead of it and the measured numbers beside the known ones](docs/supersonik.jpg)

![Air bending around a sphere](docs/kure.jpg)

![Skin friction lines on a sphere; blue marks flow running backwards behind the separation](docs/surtunme.jpg)

![Comparing wings in the analysis window](docs/analiz.jpg)

![Endurance, range and climb of a small electric airplane](docs/ucus.jpg)

![The wing with another span: what it gains and what it costs](docs/olcu.jpg)

![The fast analysis drawn on an airliner](docs/hizli-hesap.jpg)

![A propeller in front of a wing, with the suction of the washed part in deeper blue, and a helicopter in forward flight](docs/rotor.jpg)

![The windmilling propeller: blades that turn in the flow, with the wake they leave](docs/donen-pervane.jpg)

![A model rocket with its centre of pressure and centre of gravity, and the stability margin on the right](docs/roket.jpg)

![The flight of a rocket: height, speed, drag over the Mach number and stability margin with a chosen motor](docs/roket-ucus.jpg)

![The same rocket at its top speed, Mach 1.6: shock at the nose, expansion and second shock behind the base](docs/roket-sok.jpg)

![A whole rocket at Mach 2 in turbulent flow: shocks of nose and fins, the wake as smoke, the pressure on the surface](docs/roket-3b.jpg)

![A sailplane of three panels, with the table of its stations](docs/planor.jpg)

![Two designs side by side: the same wing without and with winglets](docs/karsilastirma.jpg)

![Rain on a car; the bright places catch most of it](docs/yagmur.jpg)

![An imported aircraft model](docs/ucak.jpg)

## Keys

| Key | | Key | |
|---|---|---|---|
| Space | pause / resume | W / E / R | move / rotate / scale |
| N | single step while paused | F | frame the model |
| . | reset the flow | 1 / 3 / 7 | side / rear / top view |
| Arrows | angle of attack | V | quantity on the section plane |
| [ ] | wind speed | Q / H / P / S / B / D | smoke / air grid / rain and dust / streamlines / smoke lines / dye |
| Tab | next NACA section | L | play the animation |
| A / C | analysis window / compare two designs | F1 / F11 | help / full screen |

While a recording plays, Space pauses it, the left and right arrows jump by a second and . goes back to its beginning.

Mouse: left button turns, right button pans, wheel zooms. Command line: `kutta3d --help`.

## How far to trust the numbers

There are two separate calculations, and every number on screen says which one it comes from.

Each has its own Reynolds number, and both are written. Everything from the simulation is at that of the **tunnel**; the grid resolves
up to about 330 000 for the default wing. Everything from the fast analysis is at that of the **real aircraft**: the mean chord and
speed you enter, in air at sea level. The program starts with a model airplane for which both are 100 000 (0.15 m, 10 m/s). Where they
differ, the Reynolds number stands beside the large numbers, and one button brings the tunnel to the real one, or to the highest that
the grid resolves.

### Fast analysis

Sections: panel method with integral boundary layers. Wings: lifting line and vortex lattice. Compared with XFLR5 6.61, which is
another program of the same kind and not an experiment:

| Comparison | Difference |
|---|---|
| Sections, -4° to 10°, Re 1e5-3e6 (962 points) | CL 0.004, CD 2.0% (rms) |
| Sections, -8° to 18° (1673 points) | CL 0.019, CD 5.0% (rms) |
| Lifting line, six wings, using XFLR5's section polars | CL within 0.0035, CD within 0.00025 |
| Vortex lattice, rectangular NACA 2412 wing, 5° | CL 0.526 / 0.524, CD 0.0219 / 0.0214 |

Sections compared with wind tunnel measurements, drag at the same lift, about twelve points of each measured curve:

| Case | Lift slope | Drag |
|---|---|---|
| NACA 0012, Re 6e6, tripped layers (Ladson, NASA TM 4074), -4° to 14° | 7% high | 4% (rms) |
| E387 and SD2030, Re 2e5 to 5e5 (UIUC), five curves | 1-7% high | 7-11% (rms), nearly always too low, 29% at worst |
| E387, Re 1e5 (UIUC) | 9% high | 25% (rms), 20% too low on average, 40% at worst |

So the calculated drag is on the optimistic side, more so the smaller and slower the wing is. Whole wings were not compared with measurements.

Fuselages, booms and pods: friction of a turbulent layer on the skin, raised for the thickness (Hoerner), and the flow across an inclined body. Their moment
is that of a slender body (Munk) in the flow that the wing leaves at every slice; it takes stability away in pitch and yaw. The little lift of the body itself is counted (0.1% of the whole for the ready-made glider, 0.8% for the airliner), what it does to that of the wing is not. Only bodies that end in a slender tail and lie along the wind are counted; for an
imported model or a box the program says that something is missing. Compared with the variable-density tunnel of the NACA:

| Case | Drag |
|---|---|
| Two fuselage forms of fineness 5, a pointed and a blunt one, Re 5e6 to 26e6 on the length (TN 614) | 9% low to 1% high |
| The same, Re 1.35e6 and 2.85e6, where a part of the layer was laminar | 3 to 27% high |
| Round fuselage of fineness 5.9, at 0 to 12° / at 16° (TR 540) | 7% low to 2% high / 13% high |

| Case (TR 540) | Measured | Here |
|---|---|---|
| Neutral point moved forward by the round fuselage, wing 0 / 0.25 / 0.75 chords behind its quarter point, per cent of the chord | 3.0 / 4.4 / 5.7 | 3.4 / 4.6 / 5.9 |
| The same, wing 0.25 / 0.64 chords ahead of it, near the nose | 1.5 / 0.2 | 3.3 / 2.5 |
| Moment of the fuselage alone at 4° / 8° / 16° | 0.016 / 0.028 / 0.038 | 0.020 / 0.037 / 0.064 |

So the calculated margin is on the careful side. The ready-made glider loses 4% of its chord to its fuselage and boom, the airliner 12%.

What a fuselage adds to a wing through its middle was 7 to 24% less in the same tunnel than its drag alone, as each hides a part of the other; the program
adds all of it. Gaps, antennas and landing gear are not in it. The ready-made glider comes to a best L/D of 42 with its fuselage, 50 without.

Supersonic: the Euler equations by finite volumes (MUSCL, HLLC and HLL fluxes) on square cells. Compared with exact answers (NACA Report 1135, Taylor and
Maccoll), 384 to 640 cells high:

| Case | Difference |
|---|---|
| Wedges and cones, Mach 1.5 to 5, half angle 5 to 20°: angle of the shock / pressure coefficient on the skin | within 0.3° / 0.3% |
| Sphere, Mach 1.5 to 5: pressure in front | within 1% |
| Sphere: distance of the shock, against the formula of Billig | 1% nearer to 10% further |
| Double wedge, four cases, Mach 1.6 to 3: wave drag / lift | within 2% / 7% |

Without friction there is no boundary layer, no real wake and no drag of a base, so it gives a rocket the drag of its nose and tail only; the total stands beside it from the fast analysis.
Entropy behind four wedge shocks is within 0.8% of the exact value, behind the shock ahead of a sphere within 1.6%. Not every faint line in the picture is a wave: at Mach 2 the one that
falls back from where a shock leaves the picture at the top or bottom, a second one at sharp tips and the fine stripes of a cone come from the calculation.

Flight performance: at every speed the angle that carries the weight, with the Reynolds number of that speed; the propeller is an ideal disc (momentum theory)
times an efficiency that you enter. Still air at sea level, without trim drag, landing gear and take-off, so take it as the upper limit. The arithmetic is tested against
the closed formulas of a parabolic polar; no real flight was compared. The ready-made glider of 15 m and 350 kg glides 42 to 1 at 100 km/h and sinks 0.61 m/s
at least. The top speed assumes that the pitch of the propeller is enough for it.

Propellers and rotors: blade elements with momentum theory, forward flight after Glauert and Drees. Compared with measurements:

| Case | Thrust | Power or torque |
|---|---|---|
| Propeller of NACA Report 640, 10 ft, entered with its few numbers here, advance ratio 0.2 to 0.6 | 12% high to 2% low | 4% high to 9% low |
| Hover, slender blades (NACA TN 626, chord over radius 0.07) | 15-26% high | 1-20% high |
| Hover, NACA TN 2474, solidity 0.05 | within 9% | |
| Hover, short wide blades (Caradonna and Tung, chord over radius 1/6) | 30-44% high | |
| H-34 rotor in fast forward flight (NASA TN D-4632), at the measured thrust | blade angle within 0.5° (rms) | |

So take thrust as good to about 10% in forward flight, 15 to 25% too high in hover, and more than that for short wide blades; the program says so from a chord of 1/8 of the radius on. Near the end of
the thrust curve the differences are larger. Weak: the vortex ring state, retreating blade stall (the warning comes late), blades below Re 50 000.
Drag area, tail rotor power and engine power of a helicopter are assumptions that you can change. Ground effect is not in the numbers.

Rockets: slender bodies and thin fins after Barrowman (1966, 1967), lift of the body at an angle after Allen and Jorgensen. Compared with the Arcas
sounding rocket in the tunnel ([NASA TN D-4013](https://ntrs.nasa.gov/citations/19670020050)), a short model of 18.2 and a long one of 23.8 diameters:

| Case | Measured | Here |
|---|---|---|
| Centre of pressure within 2°, per cent of the length, Mach 0.6, short / long | 74.7 / 76.7 | 76.8 / 77.4 (0.4 / 0.2 calibres too far back) |
| The same at Mach 0.8 | 71.0 / 75.6 | 77.4 / 78.1 (1.2 / 0.6 calibres too far back) |
| Normal force at 4° and Mach 0.6, short / long | 0.92 / 0.87 | 0.78 / 0.82 |
| The same at 8° | 2.20 / 2.20 | 1.75 / 1.92 |
| Body without fins at 8°, short / long | 0.48 / 0.53 | 0.49 / 0.65 |
| Drag at 0° without the base, Mach 0.6, short / long | 0.298 / 0.347 | 0.250 / 0.301 |
| The same at Mach 0.8 | 0.332 / 0.372 | 0.244 / 0.295 |
| The same at Mach 1.0 | 0.688 / 0.725 | 0.613 / 0.661 |
| The same at Mach 1.2 | 0.595 / 0.622 | 0.577 / 0.624 |
| The same, Mach 1.5 to 4.6 ([TN D-4014](https://ntrs.nasa.gov/citations/19670020031)) | 0.491 to 0.181 / 0.451 to 0.210 | 5% low to 8% high |
| Centre of pressure, Mach 1.2 to 4.6 | | 0.3 to 2 calibres too far forward, the safe side |

The measured values are read from printed curves. So keep a reserve in the margin, more of it near Mach 0.8. At Mach 0.6 and 4° to 8° the real centre
lay 0.5 to 1.7 calibres further back than calculated, on the safe side; near Mach 0.8 that holds at 8° only. Above Mach 0.6 the verdict asks for up to 0.8 calibres
more, a precaution after this one rocket. For the launch enter the centre of gravity with the full motor: it lies further back. The drag at the base was not compared, because the tunnel held the model there. The surface counts as
painted and turbulent all along, so a small, smooth rocket has less drag. The fins of the Arcas are sharp and sit on small anchors, which the calculation does not know. Above Mach 5 and 10° the program shows no numbers. That one calibre is enough and more
than two are many is a rule of thumb, not theory.

The Basic Finner, a cone with a tube and four square wedge fins, was shot through a hall ([DREV TM-9703](https://archive.org/details/DTIC_ADA636861)). There the base counts as well:

| Mach | 1.08 | 1.29 | 1.83 | 2.38 | 2.72 | 3.15 | 3.73 | 4.30 |
|---|---|---|---|---|---|---|---|---|
| Drag coefficient, measured | 0.863 | 0.731 | 0.585 | 0.484 | 0.435 | 0.373 | 0.309 | 0.271 |
| Here | 0.847 | 0.737 | 0.549 | 0.422 | 0.374 | 0.328 | 0.272 | 0.231 |
| Centre of pressure in diameters from the tip, measured / here | 8.35 / 8.26 | 8.29 / 8.19 | 7.87 / 7.66 | 7.30 / 7.25 | 7.19 / 7.03 | 6.93 / 6.80 | 6.65 / 6.53 | 6.51 / 6.32 |

Faster than sound the drag of noses and tail cones comes from tables that the live supersonic flow filled in; it gives cones their exact drag within 2%. Friction, fins and
base follow Barrowman's thesis, the lift of the fins linear theory, that of the tube behind the nose a fit to measurements (NACA Report 1328). Up to Mach 1.05, from Mach 0.8 to 0.9 on
depending on the fins, they are joined as free flights of finned bodies show it ([NASA TR R-100](https://ntrs.nasa.gov/citations/19630004995)); there the drag is the least certain. Against 36 of those bodies it
comes out 10 to 20% too high on average between Mach 0.8 and 1.2, single ones up to twice as high at Mach 0.9 (28 of them served to choose how the two are joined; the 8 others
are off by 39% at Mach 0.9, 24% at 0.95 and 18% at 1.0, root mean square); against the Arcas between 23% too low and 26% too high.

The flight itself: against the Super Loki Dart, which radar followed up to 113 km ([final report](https://ntrs.nasa.gov/citations/19680026183)). With the drag of the report the program
finds 113.6 km where the report has 113.4; with the drag of this program and a shape read from a picture 118.6 km. Not compared: a small rocket with a motor of today.
A real flight usually stays lower than the calculated one, because wind turns it and rails, lugs and paint cost something.

Sections are weakest at deep stall below Re 2e5. Not compared: aircraft with a tail, stability, the lattice on swept wings.

### Flow simulation

A D3Q19 lattice-Boltzmann solver on the GPU. No constant was tuned to match a result.

| Case | Expected | Measured |
|---|---|---|
| Cylinder shedding frequency (Strouhal), Re 200 | 0.197 | 0.198 |
| Rectangular wing, CL slope per radian, 24 / 32 / 44 cells per chord | 4.53 | 4.02 / 4.08 / 4.49 |
| Same wing, drag other than induced | 0.013-0.019 | 0.043 / 0.038 / 0.035 |
| Sphere drag, Re 1e5, laminar boundary layer, 24 / 32 cells across, mean of six places on the grid | 0.47 | 0.44 / 0.48 |
| Sphere drag, Re 1e6, turbulent boundary layer | 0.15 | 0.08-0.10 |
| Cube drag, Re 1e5 | 1.05 | 0.89 |
| Skin friction of a plate, 1000 Cf at Re_x 6e5, turbulent (Schultz-Grunow), 48 / 96 cells | 3.98 | 3.92 / 4.12 |
| The same at Re_x 600, laminar and resolved (Blasius), 48 / 96 cells | 27.1 | 28.1 / 29.7 |
| The same at Re_x 6e4 with the laminar option, 48 / 96 cells | 2.71 | 0.73 / -0.07 |
| Air behind a propeller disc, speed over the wind, for a thrust of 0.2 / 1 / 3 times the dynamic pressure on the disc (momentum theory) | 1.10 / 1.41 / 2.00 | 1.09 / 1.40 / 1.99 |

Rain and dust: share of the particles flying towards a body that strikes it, for K = Stokes number on the radius. The reference is the exact
potential flow with the same drag law, integrated separately on the processor with the inlet as near as in the tunnel; beside it the usual fits to the curves of Langmuir and
Blodgett (1946). Measured with 26 cells across the cylinder and 32 across the sphere, in the simulated flow at Re 1e5:

| K | 0.35 | 0.6 | 1 | 2 | 5 | 20 |
|---|---|---|---|---|---|---|
| Cylinder, reference | 0.103 | 0.243 | 0.395 | 0.595 | 0.796 | 0.941 |
| Cylinder, Langmuir-Blodgett | 0.093 | 0.216 | 0.380 | 0.560 | 0.761 | 0.927 |
| Cylinder, measured | 0.097 | 0.240 | 0.397 | 0.601 | 0.800 | 0.942 |
| Sphere, reference | 0.144 | 0.298 | 0.458 | 0.655 | 0.834 | 0.954 |
| Sphere, Langmuir-Blodgett | 0.170 | 0.298 | 0.444 | 0.640 | 0.826 | 0.952 |
| Sphere, measured | 0.125 | 0.280 | 0.443 | 0.644 | 0.829 | 0.953 |

- **Rain and dust:** a drop of 1 mm falls at 3.82 m/s in still air (measured in nature: 4.03). Near K = 0.2, where hardly anything strikes, the catch is a
  guess (cylinder 0.026 instead of 0.014). Thin noses are coarser: the default wing at 4° catches 20-22% of cloud droplets with 20 to 47 cells per chord,
  with no experiment to compare. Particles count as points, do not splash off or freeze, and the ice does not change the shape.
- **Lift** is a fair estimate from about 32 cells per chord. The slopes in the table were measured in a narrow tunnel whose walls should add about 9%, so in
  free air they are 9% (44 cells) to 19% (24 cells) too low.
- **Drag** of wings comes out about twice too high, because the thin nose is not resolved. For wings in attached flow the program
  therefore shows the drag of the fast analysis.
- **Skin friction** of the simulation comes from its wall law. It depends on how high the first cell lies above the wall: at one
  position it can be 30% off where the mean of four is within 10%. The laminar option is for round bodies only; on a flat plate
  its layer separates by mistake. On wings the friction of the fast analysis is the better one.
- The laminar sphere agrees partly because two errors cancel: too little pressure drag, too much friction. The table was measured in
  a wide tunnel. In the program the walls are nearer and raise the value, so scenes without a wing get twice the free space of a wing:
  the sphere then reads 0.62-0.68 (0.74 with the space of a wing) and the preset cylinder 1.07-1.14 (1.45). The number of cells and the
  speed stay the same, with fewer cells along the body (37 instead of 65 for the sphere).
- **More cells or a recording** mend the picture, not every number. With 8, 20 and 30 million cells the ready sphere read 0.61 / 0.65 / 0.69
  (experiment 0.47) and a cube 1.02 / 0.94 / 0.98 (1.05), one run each. The panel says so beside such a drag.
- **Stall** is qualitative. At 40° the lift goes on falling for about 20 chord passages, and "Measurement settled" waits for that; a flow
  that sways by itself gets an average with its spread instead.
- **Coarse models:** a whole airliner has 16 cells per chord at 8 million cells. Below 32 cells per chord (24 along other bodies) the
  program does not show the simulated CD and L/D and says why.
- **Rockets:** the fins are thinner than the cells, so in the flow they get at least 1.5 cells of thickness (the picture keeps the true ones). With 5 and 8 million
  cells, 10 and 12 across the body, the preset has a normal force up to a quarter above the fast analysis at 4° and up to 11% above it at 8°, and a centre of
  pressure 0.2 to 0.7 calibres further forward; the turbulence of the air moves the force by up to 0.2. The simulated drag is 3 to 5 times too high (0.43 instead of 0.27 for the body
  without fins), so the panel does not write it.
- **Propellers and rotors:** the blades are drawn, not simulated. The flow gets the calculated thrust and swirl spread over the disc, so there are no
  single blades or tip vortices in it (the spirals of smoke leave the drawn blade tips), and what a body does to the inflow of the rotor is not
  given back to the blades. In the program the slipstream was within 2% of the speed that belongs to the thrust on screen. The rotor needs a
  radius of 6 cells, better 12. In hover the tunnel keeps a light wind of a tenth of the induced speed, because the solver needs one; colours and
  coefficients then refer to the speed of the air that the rotor moves. A rotor that nearly stops the wind acts with a part of its drag only.

Repeat the checks with `cargo run --release -p k3d-sim --example validate`, `cargo run --release -p k3d-render --example catch` and `cargo run --release -p k3d-aero --example foil_compare` (`rotor_compare` for rotors).

## Tested on

Windows 11 with an NVIDIA RTX 4080 Laptop (Vulkan and DirectX 12) and Intel UHD Graphics (Vulkan only: through DirectX 12 the
Intel driver gave wrong results, so the program does not use it there). Without a usable graphics card the program runs on the
processor, at about 2 fps. **AMD cards, Intel Arc and macOS have not been tested.** The Linux build is made and tried by GitHub
Actions with a software renderer, not yet on a real Linux desktop. Reports are welcome; please add the output of
`kutta3d --list-gpus`.

On the first start the program measures the card and picks a resolution that suits it. You can change it on the left, under "Tunnel".

## Code

| Folder | |
|---|---|
| `crates/geom` | sections, wing lofting, model import, signed distance fields, scene files |
| `crates/sim` | the lattice-Boltzmann solver |
| `crates/aero` | the fast analysis |
| `crates/gas` | the flow faster than sound |
| `crates/render` | offscreen 3D renderer |
| `crates/core` | the program without its window: engine, reports, files, undo, films |
| `crates/app` | window, editor, timeline |

Details are in [DESIGN.md](DESIGN.md). Tests: `cargo test --release` (some need a graphics card).

## Licence

[MIT](LICENSE). The original kutta is MIT licensed as well (Copyright (c) 2026 Cesar Gimenes, [LICENSE-kutta](LICENSE-kutta)).
The aircraft in the pictures is the NASA Common Research Model with a fin added by us; the car is
[DrivAerML](https://huggingface.co/datasets/neashton/drivaerml) (Ashton et al., CC BY-SA 4.0, simplified). Neither is part of this
repository. The numbers in `validation/xflr5` were produced with XFLR5 6.61; no code was taken from it. The measured rotors in
`crates/aero/examples/rotor_data` are from reports of NACA and NASA, named there. The STEP reader triangulates faces the way
[foxtrot](https://github.com/Formlabs/foxtrot) by Matt Keeter does, written anew; its test file is a model of NIST.
