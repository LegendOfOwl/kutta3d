# Kutta 3D

A real-time 3D wind tunnel for the desktop. Build a wing or drop in a model, turn the angle of attack and watch the air.
Rebuilt from scratch in Rust and wgpu, inspired by the 2D [kutta](https://github.com/crgimenes/kutta) by Cesar Gimenes.

[Türkçe](README.tr.md)

![A grid of air bending over a wing](docs/hava-izgarasi.jpg)

[![Watch the video](media/poster-v4-play.jpg)](media/kutta3d-promo-v4-small.mp4)

*The bending grid is not an effect: the lines are carried by the simulated flow. The part that passes over the top reaches the trailing edge first.*

> **This is not validated CFD.** It is a tool for learning and for the first steps of a design. It shows the shape of the flow
> well; how far each number can be trusted is measured [below](#how-far-to-trust-the-numbers). Do not base a real aircraft on it.

## Download

From the [releases page](https://github.com/LegendOfOwl/kutta3d/releases):

| File | For |
|---|---|
| `...-windows-x64-setup.exe` | installing on Windows, no administrator rights needed |
| `...-windows-x64-portable.zip` | running without installing |
| `...-linux-x64.tar.gz` | Linux: unpack and run `./kutta3d`, or install with `./install.sh` |

The Windows program is not signed, so Windows may warn at the first start: choose "More info" and "Run anyway".
The interface is in English and Turkish. It follows the system; the button at the top right switches.

It needs a graphics card with Vulkan or DirectX 12. Speed depends on the card; fewer cells in the Tunnel tab keep it fluid on
weaker ones. As an example, an RTX 4080 Laptop reaches 63-70 fps with 8 million cells and smoke. See
[what was tested](#tested-on).

From source, with [Rust](https://rustup.rs) installed:

```
cargo run --release -p kutta3d
```

## What it does

- **Wings:** NACA 4/5-digit sections, span, taper, sweep, twist, dihedral, winglets, flaps and ailerons.
- **Your own models:** STL, OBJ and GLB/glTF with their material colours, SVG outlines and `.dat` sections. Drop the file on the window.
- **Pictures of the flow:** shaded smoke shed from the surfaces, a bending grid of air, streamlines, surface dye, section planes,
  surface pressure and force arrows, in three colour schemes (one is safe for colour-blind viewers).
- **Fast analysis (key A):** CL, CD, L/D, Cm, polars, span loading and stability of wings within seconds, from classical methods, shown
  as plots and in 3D on the wing. This is where to look for numbers.
- **Section editor:** nodes and Bézier handles, flap, thickness, camber, trailing edge gap and blending with another section.
- **Timeline:** key frames for objects and control surfaces; the motion is part of the simulation.
- **Export:** polars and span loading as CSV, section polars also in the text format of XFOIL and XFLR5.
- **Camera path and video** at 1080p60 (needs `ffmpeg`).

![Air bending around a sphere](docs/kure.jpg)

![The fast analysis drawn on an airliner](docs/hizli-hesap.jpg)

![An imported aircraft model](docs/ucak.jpg)

## Keys

| Key | | Key | |
|---|---|---|---|
| Space | pause / resume | W / E / R | move / rotate / scale |
| N | single step while paused | F | frame the model |
| . | reset the flow | 1 / 3 / 7 | side / rear / top view |
| Arrows | angle of attack | V | quantity on the section plane |
| [ ] | wind speed | Q / H / S / B / D | smoke / air grid / streamlines / smoke lines / dye |
| Tab | next NACA section | L | play the animation |
| A | analysis window | F1 / F11 | help / full screen |

Mouse: left button turns, right button pans, wheel zooms. Command line: `kutta3d --help`.

## How far to trust the numbers

There are two separate calculations, and every number on screen says which one it comes from.

### Fast analysis

Sections: panel method with integral boundary layers. Wings: lifting line and vortex lattice. Compared with XFLR5 6.61, which is
another program of the same kind and not an experiment:

| Comparison | Difference |
|---|---|
| Sections, -4° to 10°, Re 1e5-3e6 (962 points) | CL 0.004, CD 2.0 % (rms) |
| Sections, -8° to 18° (1673 points) | CL 0.019, CD 5.0 % (rms) |
| Lifting line, six wings, using XFLR5's section polars | CL within 0.0035, CD within 0.00025 |
| Vortex lattice, rectangular NACA 2412 wing, 5° | CL 0.526 / 0.524, CD 0.0219 / 0.0214 |

Weakest at deep stall below Re 2e5. Not compared: aircraft with a tail, stability, the lattice on swept wings. Fuselages are not counted.

### Flow simulation

A D3Q19 lattice-Boltzmann solver on the GPU. No constant was tuned to match a result.

| Case | Expected | Measured |
|---|---|---|
| Cylinder shedding frequency (Strouhal), Re 200 | 0.197 | 0.199 |
| Rectangular wing, CL slope per radian, 24 / 32 / 44 cells per chord | 4.53 | 4.02 / 4.09 / 4.51 |
| Same wing, drag other than induced | 0.013-0.019 | 0.043 / 0.038 / 0.035 |
| Sphere drag, Re 1e5, laminar boundary layer | 0.47 | 0.46-0.51 |
| Sphere drag, Re 1e6, turbulent boundary layer | 0.15 | 0.08-0.10 |
| Cube drag, Re 1e5 | 1.05 | 0.90 |

- **Lift** is a fair estimate from about 32 cells per chord.
- **Drag** of wings comes out about twice too high, because the thin nose is not resolved. For wings in attached flow the program
  therefore shows the drag of the fast analysis.
- The laminar sphere agrees partly because two errors cancel: too little pressure drag, too much friction.
- **Stall** and coarse models, such as a whole airliner, are qualitative.

Repeat the checks with `cargo run --release -p k3d-sim --example validate` and `cargo run --release -p k3d-aero --example foil_compare`.

## Tested on

Windows 11 with an NVIDIA RTX 4080 Laptop (Vulkan and DirectX 12) and Intel UHD Graphics (Vulkan only: through DirectX 12 the
Intel driver gave wrong results, so the program does not use it there). Without a usable graphics card the program runs on the
processor, at about 2 fps. **AMD cards, Intel Arc and macOS have not been tested.** The Linux build is made and tried by GitHub
Actions with a software renderer, not yet on a real Linux desktop. Reports are welcome; please add the output of
`kutta3d --list-gpus`.

On the first start the program measures the card and picks a resolution that suits it. You can change it in the Tunnel tab.

## Code

| Folder | |
|---|---|
| `crates/geom` | sections, wing lofting, model import, signed distance fields, scene files |
| `crates/sim` | the lattice-Boltzmann solver |
| `crates/aero` | the fast analysis |
| `crates/render` | offscreen 3D renderer |
| `crates/app` | window, editor, timeline |

Details are in [DESIGN.md](DESIGN.md). Tests: `cargo test --release` (some need a graphics card).

## Licence

[MIT](LICENSE). The original kutta is MIT licensed as well (Copyright (c) 2026 Cesar Gimenes, [LICENSE-kutta](LICENSE-kutta)).
The aircraft in the pictures is the NASA Common Research Model with a fin added by us; the car is
[DrivAerML](https://huggingface.co/datasets/neashton/drivaerml) (Ashton et al., CC BY-SA 4.0, simplified). Neither is part of this
repository. The numbers in `validation/xflr5` were produced with XFLR5 6.61; no code was taken from it.
