<div align="center">

# Mobi

**An open-source, low-cost biped humanoid that uses your phone as its face**

Mobi = **MO**bile-phone **BI**ped · 20 degrees of freedom · 39 cm · 3D-printed · no soldering

<img src="docs/media/v2/walk_hero.gif" width="440" alt="Mobi v2 walking and turning in simulation, driven by its exported walking policy">

[Design philosophy](#design-philosophy) · [Sketch to robot](#from-sketch-to-robot) · [3D model](#3d-model) · [Walking](#walking) · [Build it](#build-it) · [Getting started](#getting-started)

</div>

> **Status, December 2026 — second generation (v2), everything virtual.** Parametric CAD with an assembly check, a MuJoCo
> simulation built from that CAD, a walking policy trained with reinforcement learning, and firmware tested on the PC
> against the simulation and compiled for the robot's board. Nothing has been printed, bought or assembled yet; the
> servos have not been measured. The first test prints and the physical build are the next stage. The first generation
> is kept as it was — see [Previous generation (v1)](#previous-generation-v1).

<!-- Generated parts of this page (3D preview, walking results, media under docs/media/v2): python -m cad.v2.readme_media -->

## Design philosophy

Mobi is a research platform for human–robot interaction. Put a phone on its head: a conversation AI decides what to say
and do, and the body expresses it — it looks at you, gestures with its arms and walks.

### Why a phone?

- **The face is a screen you already own.** Eyes, expressions and gaze are drawn on a high-resolution display.
- **Eyes, ears and a voice come with it.** The phone's camera, microphones and speaker let Mobi see, listen and talk,
  and the phone app connects to the conversation AI over the internet.
- **No wires to the robot.** The phone sticks to the head with a MagSafe-compatible magnet ring and rests on a small
  ledge; it talks to the robot over Bluetooth LE. There is no cable to break in a fall. The head is drawn around a
  phone of 167 × 82 × 12 mm in its case, 280 g.
- **Balance stays on the robot.** Sensor reading, the walking policy and the servo commands run on the robot's own
  microcontroller in one 50 Hz cycle. The phone sends only short commands (mode, walk, look), so radio delay never
  enters the balance loop.

### Why low cost?

- **The expensive parts are already in your pocket.** The phone brings the display, cameras, computing and connection,
  so the robot itself needs only servos, a controller, a battery and printed parts.
- **Printed on a hobby printer.** 30 PLA pieces from 19 designs, about 368 g and 40 hours of printing (slicer
  estimates), each fitting a 240 × 190 × 200 mm bed. No machining and no molds.
- **Plug-together electronics, no soldering.** An Arduino UNO Q, a servo driver board made for it (three servo ports,
  an IMU, a power switch and a charging jack) and an 8.4 V battery pack with a plug. No custom circuit board.
- **One small servo and one screw.** 20 FEETECH HD-1910-C001 bus servos of 22.5 g each, and one kind of screw
  (M2 × 5 countersunk self-tapping, about 250).

The parts list is in the [assembly manual](hardware/assembly/v2/manual.md), section 0 (in Korean). A priced bill of
materials for v2 is not written yet.

### Specifications (v2)

| | |
| --- | --- |
| Height | 390 mm, sole to the top of the phone (CAD) |
| Weight | about 1.3 kg with a 280 g phone (simulation mass model: 1,319 g) |
| Degrees of freedom | 20 — legs 6 × 2, arms 3 × 2, neck 2 |
| Servos | FEETECH HD-1910-C001 × 20 — serial bus, metal gears, output shaft on both sides |
| Controller | Arduino UNO Q — its microcontroller (STM32U585) runs the whole control core, walking policy included, at 50 Hz; its Linux side only bridges Bluetooth LE to the phone |
| Servo driver board | Luwu Dynamics Robot Driver Board for Arduino UNO Q (V1.1) — three servo ports, 6-axis IMU, power switch, charging jack |
| Battery | 8.4 V pack of two 18650 cells (3,500 mAh) with a plug, charged through the driver board |
| Phone link | Bluetooth LE; the phone has no electrical connection to the robot |
| Printed parts | 19 designs, 30 pieces, PLA, about 368 g, about 40 h |

### What changed from v1

| | v1 (first generation) | v2 |
| --- | --- | --- |
| Size | 43 cm, about 2.7 kg | 39 cm, about 1.3 kg |
| Servos | DYNAMIXEL — XL430 × 16, XC430 × 2, XM430 × 2 | FEETECH HD-1910-C001 × 20 |
| Controller | OpenCR 1.0 + XIAO ESP32S3 (Bluetooth LE bridge) | Arduino UNO Q + Luwu servo driver board |
| Power | three 18650 cells in series, hand-soldered perfboard hub | two-cell 8.4 V pack with a plug, no soldering |
| Legs | servos chained one after another, printed mechanical stops and guards | hip and ankle servo pairs in one block each, every joint held from both sides, no stops or guards |
| Body | open skeleton, no covers | rounded shell with the shoulder-pitch, hip-yaw and neck-pan servos inside; dark grey with mint accents |
| Printed parts | 27 parts, about 690 g, about 72 h | 30 pieces, about 368 g, about 40 h |
| Walking | policy trained on a rocker foot plate | new policy trained on the v2 CAD shapes, flat foot |

Why: an expert who looked at the v1 CAD doubted that the printed robot could walk, and the DYNAMIXEL servos had long lead times.
v2 is a new, smaller design in the size class of microban (see [related projects](#related-projects)); the reasoning is in
the [v2 plan](docs/reports/v2_plan.md) (in Korean).

## From sketch to robot

| <img src="docs/media/evolution/1_concept.jpg" width="130" alt="concept sketch"> | <img src="docs/media/v2/evolution/2_sizing.jpg" width="130" alt="sizing box model"> | <img src="docs/media/v2/evolution/3_first_cad.jpg" width="130" alt="first v2 CAD draft"> | <img src="docs/media/v2/evolution/4_cad.jpg" width="130" alt="v2 CAD"> | <img src="docs/media/v2/evolution/5_simulation.jpg" width="130" alt="walking in simulation"> | **Real robot**<br>not built yet —<br>photos will go here |
| :---: | :---: | :---: | :---: | :---: | :---: |
| Concept sketch¹ | Sizing:<br>box model in<br>simulation | First CAD:<br>servos inside<br>the body | CAD:<br>rounded shell | Walking in<br>simulation | Next stage |

¹ The concept images were generated by the author with Nano Banana Pro, Google's image-generation AI
([hardware/refs](hardware/refs/README.md)). They set the proportions, the colors and the look; every dimension comes
from the parameter file ([`params/v2.yaml`](params/v2.yaml)).

<img src="docs/media/v2/views.png" alt="Mobi v2 CAD: front, front-left, side and back-left views">

## 3D model

<div align="center"><img src="docs/media/v2/turn.gif" width="300" alt="Mobi v2 CAD turning around"></div>

Drag to rotate, scroll to zoom. This preview is the outside of the v2 CAD at the zero pose with every part simplified
to its convex hull, so hollows and holes are closed; servos and the phone are plain boxes, cylinders and plates in the
CAD itself. The print-ready files (STL in print orientation and STEP for every printed part) will be in
[`hardware/exports/v2`](hardware/exports/v2/README.md) — they are published with the release.

<!-- 3d-preview:begin -->
```stl
solid mobi
facet normal -0.52 0.71 -0.48
outer loop
vertex -57 19 176
vertex -51 25 178
vertex -54 18 172
endloop
endfacet
facet normal -0.67 0.74 0
outer loop
vertex -56 22 270
vertex -55 23 180
vertex -62 16 216
endloop
endfacet
facet normal 0.37 -0.93 -0.01
outer loop
vertex -11 -28 270
vertex -23 -33 220
vertex -10 -27 224
endloop
endfacet
facet normal 0.91 0.05 0.41
outer loop
vertex 49 20 274
vertex 47 19 278
vertex 48 17 276
endloop
endfacet
facet normal 0.25 -0.87 0.44
outer loop
vertex -23 -33 272
vertex -19 -31 274
vertex -28 -31 278
endloop
endfacet
facet normal 0.38 -0.89 0.24
outer loop
vertex -11 -28 270
vertex -19 -31 274
vertex -23 -33 272
endloop
endfacet
facet normal -0.69 0.72 -0.01
outer loop
vertex -61 17 178
vertex -62 16 216
vertex -55 23 180
endloop
endfacet
facet normal -0.74 0.66 0.16
outer loop
vertex -63 13 278
vertex -56 22 274
vertex -62 16 270
endloop
endfacet
facet normal -0.53 0.72 0.45
outer loop
vertex -55 20 278
vertex -41 31 278
vertex -56 22 274
endloop
endfacet
facet normal -0.59 0.67 0.44
outer loop
vertex -55 20 278
vertex -56 22 274
vertex -63 13 278
endloop
endfacet
facet normal -0.05 1 -0.02
outer loop
vertex 16 61 178
vertex 17 62 216
vertex 20 61 180
endloop
endfacet
facet normal -0.28 0.96 -0.01
outer loop
vertex 8 59 180
vertex 17 62 216
vertex 16 61 178
endloop
endfacet
facet normal -0.3 0.95 0
outer loop
vertex 9 60 270
vertex 17 62 216
vertex 8 59 180
endloop
endfacet
facet normal -0.37 0.82 0.45
outer loop
vertex 10 58 278
vertex 9 60 274
vertex -8 50 278
endloop
endfacet
facet normal -0.25 0.87 0.44
outer loop
vertex 10 58 278
vertex 18 60 278
vertex 9 60 274
endloop
endfacet
facet normal -0.18 0.96 0.2
outer loop
vertex 17 62 270
vertex 9 60 274
vertex 20 61 276
endloop
endfacet
facet normal -0.19 0.93 0.3
outer loop
vertex 9 60 274
vertex 18 60 278
vertex 20 61 276
endloop
endfacet
facet normal 0.91 -0.24 0.33
outer loop
vertex 49 15 272
vertex 48 17 276
vertex 48 13 272
endloop
endfacet
facet normal 0.96 -0.06 0.27
outer loop
vertex 49 20 274
vertex 48 17 276
vertex 49 15 272
endloop
endfacet
facet normal 0.89 0.44 -0.1
outer loop
vertex 41 29 176
vertex 46 25 200
vertex 44 24 180
endloop
endfacet
facet normal -0.65 -0.53 0.55
outer loop
vertex -44 -29 276
vertex -40 -31 278
vertex -48 -22 278
endloop
endfacet
facet normal -0.65 -0.63 0.44
outer loop
vertex -42 -32 274
vertex -40 -31 278
vertex -44 -29 276
endloop
endfacet
facet normal -0.5 -0.76 0.41
outer loop
vertex -39 -33 276
vertex -40 -31 278
vertex -42 -32 274
endloop
endfacet
facet normal -0.69 -0.35 0.64
outer loop
vertex -48 -22 278
vertex -64 11 278
vertex -63 4 276
endloop
endfacet
facet normal -0.88 -0.3 0.37
outer loop
vertex -63 4 276
vertex -64 11 278
vertex -65 8 274
endloop
endfacet
facet normal 0.28 -0.82 0.51
outer loop
vertex -28 -31 278
vertex -19 -31 274
vertex -18 -28 278
endloop
endfacet
facet normal 0.63 0.41 0.66
outer loop
vertex 24 59 278
vertex 43 30 278
vertex 28 56 276
endloop
endfacet
facet normal 0.65 0.63 0.44
outer loop
vertex 28 56 276
vertex 26 60 274
vertex 24 59 278
endloop
endfacet
facet normal 0.78 0.29 0.55
outer loop
vertex 47 23 276
vertex 43 30 278
vertex 47 19 278
endloop
endfacet
facet normal 0.87 0.25 0.44
outer loop
vertex 47 23 276
vertex 47 19 278
vertex 49 20 274
endloop
endfacet
facet normal -0.43 -0.86 0.27
outer loop
vertex -38 -35 272
vertex -39 -33 276
vertex -42 -32 274
endloop
endfacet
facet normal -0.24 -0.91 0.33
outer loop
vertex -35 -35 272
vertex -39 -33 276
vertex -38 -35 272
endloop
endfacet
facet normal -0.84 0.54 -0.02
outer loop
vertex -62 16 216
vertex -61 17 178
vertex -63 13 180
endloop
endfacet
facet normal -0.35 0.8 -0.48
outer loop
vertex 12 59 176
vertex 11 56 172
vertex 4 57 178
endloop
endfacet
facet normal 0.5 0.76 0.41
outer loop
vertex 24 59 278
vertex 26 60 274
vertex 23 61 276
endloop
endfacet
facet normal 0.14 -0.95 -0.27
outer loop
vertex -33 -32 196
vertex -35 -31 192
vertex -33 -27 180
endloop
endfacet
facet normal 0.17 -0.83 -0.53
outer loop
vertex -33 -27 180
vertex -38 -23 172
vertex -25 -20 172
endloop
endfacet
facet normal -0.09 -0.9 -0.42
outer loop
vertex -39 -28 184
vertex -38 -23 172
vertex -33 -27 180
endloop
endfacet
facet normal 0 -0.96 -0.3
outer loop
vertex -33 -27 180
vertex -35 -31 192
vertex -39 -28 184
endloop
endfacet
facet normal 0.35 -0.87 -0.33
outer loop
vertex -19 -24 184
vertex -23 -24 180
vertex -10 -19 180
endloop
endfacet
facet normal 0.91 0.41 -0.1
outer loop
vertex 48 22 204
vertex 44 24 180
vertex 46 25 200
endloop
endfacet
facet normal -0.21 -0.79 0.58
outer loop
vertex -40 -31 278
vertex -39 -33 276
vertex -34 -33 278
endloop
endfacet
facet normal -0.14 -0.9 0.42
outer loop
vertex -34 -33 278
vertex -39 -33 276
vertex -35 -35 272
endloop
endfacet
facet normal 0.73 -0.43 0.53
outer loop
vertex 48 13 272
vertex 48 17 276
vertex 44 12 278
endloop
endfacet
facet normal 0.69 -0.34 0.64
outer loop
vertex 44 12 278
vertex 48 17 276
vertex 47 19 278
endloop
endfacet
facet normal 0.02 -0.98 -0.19
outer loop
vertex -35 -31 192
vertex -33 -32 196
vertex -39 -33 202
endloop
endfacet
facet normal -0.34 -0.94 -0.06
outer loop
vertex -35 -35 220
vertex -38 -35 224
vertex -39 -33 202
endloop
endfacet
facet normal -0.37 -0.93 -0.06
outer loop
vertex -39 -33 202
vertex -38 -35 224
vertex -42 -32 208
endloop
endfacet
facet normal -0.25 -0.94 -0.23
outer loop
vertex -42 -28 184
vertex -39 -28 184
vertex -39 -33 202
endloop
endfacet
facet normal -0.54 -0.83 -0.15
outer loop
vertex -39 -33 202
vertex -42 -32 208
vertex -42 -28 184
endloop
endfacet
facet normal -0.13 -0.96 -0.24
outer loop
vertex -39 -33 202
vertex -39 -28 184
vertex -35 -31 192
endloop
endfacet
facet normal 0.85 -0.23 -0.47
outer loop
vertex 40 27 172
vertex 44 24 180
vertex 39 21 172
endloop
endfacet
facet normal 0.9 0.26 -0.34
outer loop
vertex 41 29 176
vertex 44 24 180
vertex 40 27 172
endloop
endfacet
facet normal 0.06 0.96 -0.27
outer loop
vertex 18 60 176
vertex 16 61 178
vertex 20 61 180
endloop
endfacet
facet normal -0.86 0.43 -0.27
outer loop
vertex -61 14 176
vertex -63 13 180
vertex -61 17 178
endloop
endfacet
facet normal 0.39 -0.92 -0.06
outer loop
vertex -8 -26 220
vertex -10 -27 224
vertex -23 -33 220
endloop
endfacet
facet normal 0.39 -0.92 -0.08
outer loop
vertex -23 -33 220
vertex -19 -31 214
vertex -8 -26 220
endloop
endfacet
facet normal 0.33 -0.89 -0.31
outer loop
vertex -18 -25 190
vertex -23 -24 180
vertex -19 -24 184
endloop
endfacet
facet normal 0.38 -0.88 -0.3
outer loop
vertex -18 -25 190
vertex -10 -19 180
vertex -6 -21 192
endloop
endfacet
facet normal 0.36 -0.88 -0.31
outer loop
vertex -19 -24 184
vertex -10 -19 180
vertex -18 -25 190
endloop
endfacet
facet normal -0.23 -0.85 -0.47
outer loop
vertex -43 -21 172
vertex -38 -23 172
vertex -43 -26 180
endloop
endfacet
facet normal -0.14 -0.9 -0.42
outer loop
vertex -38 -23 172
vertex -39 -28 184
vertex -43 -26 180
endloop
endfacet
facet normal -0.24 -0.91 -0.33
outer loop
vertex -43 -26 180
vertex -39 -28 184
vertex -42 -28 184
endloop
endfacet
facet normal -0.68 -0.65 -0.34
outer loop
vertex -43 -26 180
vertex -46 -21 176
vertex -43 -21 172
endloop
endfacet
facet normal 0.99 -0.14 -0.06
outer loop
vertex 49 20 208
vertex 49 15 224
vertex 48 17 202
endloop
endfacet
facet normal 0.98 -0.18 -0.06
outer loop
vertex 49 15 224
vertex 48 13 220
vertex 48 17 202
endloop
endfacet
facet normal 0.38 -0.79 0.47
outer loop
vertex -7 -24 276
vertex -18 -28 278
vertex -19 -31 274
endloop
endfacet
facet normal -0.81 -0.58 -0.1
outer loop
vertex -45 -27 200
vertex -43 -26 180
vertex -43 -30 204
endloop
endfacet
facet normal -0.83 -0.55 -0.1
outer loop
vertex -46 -21 176
vertex -43 -26 180
vertex -45 -27 200
endloop
endfacet
facet normal 0.43 -0.88 -0.2
outer loop
vertex -5 -23 202
vertex -11 -26 204
vertex -6 -21 192
endloop
endfacet
facet normal 0.39 -0.89 -0.22
outer loop
vertex -6 -21 192
vertex -11 -26 204
vertex -13 -25 196
endloop
endfacet
facet normal 0.38 -0.89 -0.24
outer loop
vertex -13 -25 196
vertex -18 -25 190
vertex -6 -21 192
endloop
endfacet
facet normal 0.99 0.06 -0.15
outer loop
vertex 49 20 208
vertex 48 17 202
vertex 45 22 184
endloop
endfacet
facet normal 0.63 -0.56 -0.53
outer loop
vertex 39 21 172
vertex 40 15 180
vertex 30 12 172
endloop
endfacet
facet normal 0.57 -0.72 -0.39
outer loop
vertex 32 8 180
vertex 21 -1 180
vertex 23 5 172
endloop
endfacet
facet normal 0.84 -0.33 -0.42
outer loop
vertex 39 21 172
vertex 44 24 180
vertex 44 20 184
endloop
endfacet
facet normal 0.83 -0.38 -0.42
outer loop
vertex 44 20 184
vertex 40 15 180
vertex 39 21 172
endloop
endfacet
facet normal 0.91 -0.24 -0.33
outer loop
vertex 44 24 180
vertex 45 22 184
vertex 44 20 184
endloop
endfacet
facet normal 0.83 -0.48 -0.3
outer loop
vertex 44 20 184
vertex 44 15 192
vertex 40 15 180
endloop
endfacet
facet normal 0.94 -0.25 -0.23
outer loop
vertex 44 20 184
vertex 45 22 184
vertex 48 17 202
endloop
endfacet
facet normal 0.9 -0.37 -0.24
outer loop
vertex 48 17 202
vertex 44 15 192
vertex 44 20 184
endloop
endfacet
facet normal 0.52 -0.59 0.62
outer loop
vertex 32 1 278
vertex 31 -2 276
vertex 39 8 278
endloop
endfacet
facet normal 0.39 -0.87 0.29
outer loop
vertex -6 -25 272
vertex -19 -31 274
vertex -11 -28 270
endloop
endfacet
facet normal 0.39 -0.8 0.45
outer loop
vertex -6 -25 272
vertex -7 -24 276
vertex -19 -31 274
endloop
endfacet
facet normal 0.2 -0.96 -0.17
outer loop
vertex -29 -34 214
vertex -33 -32 196
vertex -26 -30 196
endloop
endfacet
facet normal 0.36 -0.9 -0.23
outer loop
vertex -18 -25 190
vertex -13 -25 196
vertex -26 -30 196
endloop
endfacet
facet normal 0.36 -0.91 -0.21
outer loop
vertex -26 -30 196
vertex -13 -25 196
vertex -11 -26 204
endloop
endfacet
facet normal 0.19 -0.94 -0.27
outer loop
vertex -26 -30 196
vertex -33 -32 196
vertex -33 -27 180
endloop
endfacet
facet normal 0.31 -0.9 -0.3
outer loop
vertex -33 -27 180
vertex -23 -24 180
vertex -26 -30 196
endloop
endfacet
facet normal 0.31 -0.9 -0.3
outer loop
vertex -23 -24 180
vertex -18 -25 190
vertex -26 -30 196
endloop
endfacet
facet normal 0.63 -0.61 0.48
outer loop
vertex 40 3 272
vertex 39 8 278
vertex 36 1 274
endloop
endfacet
facet normal 0.57 -0.62 0.55
outer loop
vertex 36 1 274
vertex 39 8 278
vertex 31 -2 276
endloop
endfacet
facet normal 0.56 -0.78 0.29
outer loop
vertex 31 -2 276
vertex 25 -7 272
vertex 36 1 274
endloop
endfacet
facet normal 0.27 -0.95 -0.16
outer loop
vertex -29 -34 214
vertex -26 -30 196
vertex -25 -32 208
endloop
endfacet
facet normal 0.55 -0.81 -0.2
outer loop
vertex 22 -7 202
vertex 21 -5 192
vertex 28 -4 204
endloop
endfacet
facet normal 0.63 -0.72 -0.3
outer loop
vertex 39 8 196
vertex 32 8 180
vertex 40 15 180
endloop
endfacet
facet normal 0.6 -0.79 -0.08
outer loop
vertex 27 -6 220
vertex 36 1 214
vertex 40 3 220
endloop
endfacet
facet normal 0.76 -0.6 -0.27
outer loop
vertex 40 15 180
vertex 44 15 192
vertex 44 12 196
endloop
endfacet
facet normal 0.72 -0.64 -0.27
outer loop
vertex 44 12 196
vertex 39 8 196
vertex 40 15 180
endloop
endfacet
facet normal 0.74 -0.65 -0.17
outer loop
vertex 44 8 214
vertex 39 8 196
vertex 44 12 196
endloop
endfacet
facet normal 0.84 -0.5 -0.19
outer loop
vertex 44 12 196
vertex 44 15 192
vertex 48 17 202
endloop
endfacet
facet normal 0.62 -0.72 -0.3
outer loop
vertex 32 8 180
vertex 39 8 196
vertex 31 3 190
endloop
endfacet
facet normal 0.57 -0.77 -0.3
outer loop
vertex 31 3 190
vertex 21 -5 192
vertex 21 -1 180
endloop
endfacet
facet normal 0.69 -0.71 -0.16
outer loop
vertex 40 6 208
vertex 39 8 196
vertex 44 8 214
endloop
endfacet
facet normal 0.6 -0.8 -0.06
outer loop
vertex 29 -5 224
vertex 27 -6 220
vertex 40 3 220
endloop
endfacet
facet normal 0.58 -0.74 -0.33
outer loop
vertex 21 -1 180
vertex 32 8 180
vertex 30 4 184
endloop
endfacet
facet normal 0.58 -0.75 -0.31
outer loop
vertex 30 4 184
vertex 31 3 190
vertex 21 -1 180
endloop
endfacet
facet normal 0.6 -0.73 -0.31
outer loop
vertex 32 8 180
vertex 31 3 190
vertex 30 4 184
endloop
endfacet
facet normal 0.58 -0.79 -0.22
outer loop
vertex 28 -4 204
vertex 21 -5 192
vertex 28 -1 196
endloop
endfacet
facet normal 0.59 -0.77 -0.24
outer loop
vertex 21 -5 192
vertex 31 3 190
vertex 28 -1 196
endloop
endfacet
facet normal 0.6 -0.77 -0.21
outer loop
vertex 28 -1 196
vertex 39 8 196
vertex 28 -4 204
endloop
endfacet
facet normal 0.6 -0.77 -0.23
outer loop
vertex 28 -1 196
vertex 31 3 190
vertex 39 8 196
endloop
endfacet
facet normal 0.2 -0.98 0
outer loop
vertex -35 -35 220
vertex -29 -34 214
vertex -23 -33 272
endloop
endfacet
facet normal 0.2 -0.98 0
outer loop
vertex -23 -33 272
vertex -35 -35 272
vertex -35 -35 220
endloop
endfacet
facet normal 0.2 -0.98 0
outer loop
vertex -23 -33 272
vertex -29 -34 214
vertex -23 -33 220
endloop
endfacet
facet normal 0.35 -0.94 0
outer loop
vertex -23 -33 272
vertex -23 -33 220
vertex -11 -28 270
endloop
endfacet
facet normal -0.42 0.72 -0.55
outer loop
vertex -51 25 178
vertex 4 57 178
vertex 11 56 172
endloop
endfacet
facet normal -0.42 0.72 -0.55
outer loop
vertex -54 18 172
vertex -51 25 178
vertex 11 56 172
endloop
endfacet
facet normal -0.6 0.73 -0.31
outer loop
vertex -55 23 180
vertex -51 25 178
vertex -61 17 178
endloop
endfacet
facet normal -0.6 0.73 -0.31
outer loop
vertex -51 25 178
vertex -57 19 176
vertex -61 17 178
endloop
endfacet
facet normal -0.7 0.72 0
outer loop
vertex -62 16 270
vertex -56 22 274
vertex -56 22 270
endloop
endfacet
facet normal -0.7 0.72 0
outer loop
vertex -56 22 270
vertex -62 16 216
vertex -62 16 270
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -8 50 278
vertex 9 60 274
vertex 9 60 270
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 9 60 270
vertex -55 23 180
vertex -56 22 270
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 9 60 270
vertex -41 31 278
vertex -8 50 278
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 9 60 270
vertex -51 25 178
vertex -55 23 180
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -56 22 270
vertex -56 22 274
vertex 9 60 270
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 8 59 180
vertex 4 57 178
vertex 9 60 270
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 9 60 270
vertex 4 57 178
vertex -51 25 178
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -56 22 274
vertex -41 31 278
vertex 9 60 270
endloop
endfacet
facet normal -0.28 0.96 0
outer loop
vertex 17 62 270
vertex 17 62 216
vertex 9 60 270
endloop
endfacet
facet normal -0.28 0.96 0
outer loop
vertex 9 60 270
vertex 9 60 274
vertex 17 62 270
endloop
endfacet
facet normal -0.77 -0.45 -0.45
outer loop
vertex -46 -21 176
vertex -60 8 172
vertex -43 -21 172
endloop
endfacet
facet normal -0.77 -0.45 -0.45
outer loop
vertex -46 -21 176
vertex -62 7 176
vertex -60 8 172
endloop
endfacet
facet normal 1 0.06 0
outer loop
vertex 49 15 272
vertex 49 20 208
vertex 49 20 274
endloop
endfacet
facet normal 1 0.06 0
outer loop
vertex 49 15 272
vertex 49 15 224
vertex 49 20 208
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -65 8 204
vertex -65 8 274
vertex -63 13 180
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -63 13 180
vertex -64 11 278
vertex -63 13 278
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -63 13 180
vertex -64 11 180
vertex -65 8 204
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -63 13 278
vertex -62 16 270
vertex -63 13 180
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -65 8 274
vertex -64 11 278
vertex -63 13 180
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -63 13 180
vertex -62 16 270
vertex -62 16 216
endloop
endfacet
facet normal -0.33 0.89 -0.31
outer loop
vertex 12 59 176
vertex 4 57 178
vertex 8 59 180
endloop
endfacet
facet normal -0.33 0.89 -0.31
outer loop
vertex 8 59 180
vertex 16 61 178
vertex 12 59 176
endloop
endfacet
facet normal 0.21 0.79 0.58
outer loop
vertex 23 61 276
vertex 18 60 278
vertex 24 59 278
endloop
endfacet
facet normal 0.21 0.79 0.58
outer loop
vertex 23 61 276
vertex 20 61 276
vertex 18 60 278
endloop
endfacet
facet normal 0.29 -0.85 -0.44
outer loop
vertex -23 -24 180
vertex -25 -20 172
vertex -16 -17 172
endloop
endfacet
facet normal 0.29 -0.85 -0.44
outer loop
vertex -33 -27 180
vertex -25 -20 172
vertex -23 -24 180
endloop
endfacet
facet normal 0.34 -0.85 -0.39
outer loop
vertex -10 -19 180
vertex -23 -24 180
vertex -16 -17 172
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 49 15 224
vertex 49 15 272
vertex 48 13 220
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 48 13 220
vertex 49 15 272
vertex 48 13 272
endloop
endfacet
facet normal 0.45 -0.77 -0.45
outer loop
vertex -16 -17 172
vertex 23 5 172
vertex 21 -1 180
endloop
endfacet
facet normal 0.45 -0.77 -0.45
outer loop
vertex 21 -1 180
vertex -10 -19 180
vertex -16 -17 172
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 23 61 180
vertex 17 62 216
vertex 17 62 270
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 23 61 180
vertex 23 61 276
vertex 26 60 274
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 23 61 180
vertex 26 60 274
vertex 26 60 204
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 17 62 270
vertex 20 61 276
vertex 23 61 180
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 20 61 180
vertex 17 62 216
vertex 23 61 180
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 20 61 276
vertex 23 61 276
vertex 23 61 180
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 26 60 204
vertex 26 60 274
vertex 48 22 204
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 26 60 274
vertex 28 56 276
vertex 48 22 204
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 20 274
vertex 49 20 208
vertex 48 22 204
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 48 22 204
vertex 47 23 276
vertex 49 20 274
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 48 22 204
vertex 28 56 200
vertex 26 60 204
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 48 22 204
vertex 28 56 276
vertex 43 30 278
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 43 30 278
vertex 47 23 276
vertex 48 22 204
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 46 25 200
vertex 28 56 200
vertex 48 22 204
endloop
endfacet
facet normal 0.18 -0.9 0.39
outer loop
vertex -35 -35 272
vertex -23 -33 272
vertex -34 -33 278
endloop
endfacet
facet normal 0.18 -0.9 0.39
outer loop
vertex -34 -33 278
vertex -23 -33 272
vertex -28 -31 278
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -35 -35 220
vertex -35 -35 272
vertex -38 -35 224
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -35 -35 272
vertex -38 -35 272
vertex -38 -35 224
endloop
endfacet
facet normal -0.55 -0.83 0
outer loop
vertex -38 -35 224
vertex -38 -35 272
vertex -42 -32 274
endloop
endfacet
facet normal -0.55 -0.83 0
outer loop
vertex -42 -32 274
vertex -42 -32 208
vertex -38 -35 224
endloop
endfacet
facet normal 0.06 -0.99 -0.15
outer loop
vertex -39 -33 202
vertex -29 -34 214
vertex -35 -35 220
endloop
endfacet
facet normal 0.06 -0.99 -0.15
outer loop
vertex -39 -33 202
vertex -33 -32 196
vertex -29 -34 214
endloop
endfacet
facet normal -0.63 0.56 -0.53
outer loop
vertex -61 14 176
vertex -61 17 178
vertex -57 19 176
endloop
endfacet
facet normal -0.63 0.56 -0.53
outer loop
vertex -54 18 172
vertex -59 14 172
vertex -61 14 176
endloop
endfacet
facet normal -0.63 0.56 -0.53
outer loop
vertex -61 14 176
vertex -57 19 176
vertex -54 18 172
endloop
endfacet
facet normal 0.4 -0.91 -0.11
outer loop
vertex -4 -24 216
vertex -8 -26 220
vertex -11 -26 204
endloop
endfacet
facet normal 0.4 -0.91 -0.11
outer loop
vertex -11 -26 204
vertex -8 -26 220
vertex -19 -31 214
endloop
endfacet
facet normal -0.71 -0.69 -0.12
outer loop
vertex -42 -32 208
vertex -43 -30 204
vertex -43 -26 180
endloop
endfacet
facet normal -0.71 -0.69 -0.12
outer loop
vertex -42 -28 184
vertex -42 -32 208
vertex -43 -26 180
endloop
endfacet
facet normal 0.86 0.5 -0.08
outer loop
vertex 25 57 176
vertex 28 56 200
vertex 46 25 200
endloop
endfacet
facet normal 0.86 0.5 -0.08
outer loop
vertex 25 57 176
vertex 46 25 200
vertex 41 29 176
endloop
endfacet
facet normal 0.82 0.56 -0.08
outer loop
vertex 25 57 176
vertex 23 61 180
vertex 26 60 204
endloop
endfacet
facet normal 0.82 0.56 -0.08
outer loop
vertex 26 60 204
vertex 28 56 200
vertex 25 57 176
endloop
endfacet
facet normal 0.77 0.45 -0.45
outer loop
vertex 25 57 176
vertex 40 27 172
vertex 23 56 172
endloop
endfacet
facet normal 0.77 0.45 -0.45
outer loop
vertex 41 29 176
vertex 40 27 172
vertex 25 57 176
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 32 1 278
vertex -18 -28 278
vertex -7 -24 276
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -7 -24 276
vertex 31 -2 276
vertex 32 1 278
endloop
endfacet
facet normal 0.5 0.76 -0.41
outer loop
vertex 23 61 180
vertex 25 57 176
vertex 21 60 176
endloop
endfacet
facet normal 0.5 0.76 -0.41
outer loop
vertex 21 60 176
vertex 25 57 176
vertex 23 56 172
endloop
endfacet
facet normal 0.24 0.91 -0.33
outer loop
vertex 20 61 180
vertex 23 61 180
vertex 21 60 176
endloop
endfacet
facet normal 0.24 0.91 -0.33
outer loop
vertex 21 60 176
vertex 18 60 176
vertex 20 61 180
endloop
endfacet
facet normal -0.17 0.83 -0.53
outer loop
vertex 18 58 172
vertex 12 59 176
vertex 16 61 178
endloop
endfacet
facet normal -0.17 0.83 -0.53
outer loop
vertex 11 56 172
vertex 12 59 176
vertex 18 58 172
endloop
endfacet
facet normal -0.17 0.83 -0.53
outer loop
vertex 16 61 178
vertex 18 60 176
vertex 18 58 172
endloop
endfacet
facet normal 0.21 0.79 -0.58
outer loop
vertex 18 58 172
vertex 21 60 176
vertex 23 56 172
endloop
endfacet
facet normal 0.21 0.79 -0.58
outer loop
vertex 18 60 176
vertex 21 60 176
vertex 18 58 172
endloop
endfacet
facet normal -0.91 -0.05 -0.41
outer loop
vertex -60 8 172
vertex -62 7 176
vertex -62 12 176
endloop
endfacet
facet normal -0.91 -0.05 -0.41
outer loop
vertex -62 12 176
vertex -62 7 176
vertex -64 11 180
endloop
endfacet
facet normal -0.91 0.24 -0.33
outer loop
vertex -64 11 180
vertex -63 13 180
vertex -62 12 176
endloop
endfacet
facet normal -0.91 0.24 -0.33
outer loop
vertex -63 13 180
vertex -61 14 176
vertex -62 12 176
endloop
endfacet
facet normal -0.79 0.21 -0.58
outer loop
vertex -62 12 176
vertex -59 14 172
vertex -60 8 172
endloop
endfacet
facet normal -0.79 0.21 -0.58
outer loop
vertex -62 12 176
vertex -61 14 176
vertex -59 14 172
endloop
endfacet
facet normal 0.95 0.27 -0.12
outer loop
vertex 45 22 184
vertex 48 22 204
vertex 49 20 208
endloop
endfacet
facet normal 0.95 0.27 -0.12
outer loop
vertex 44 24 180
vertex 48 22 204
vertex 45 22 184
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -54 18 172
vertex 11 56 172
vertex 30 12 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 30 12 172
vertex -38 -23 172
vertex -43 -21 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -16 -17 172
vertex -25 -20 172
vertex 30 12 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 11 56 172
vertex 18 58 172
vertex 30 12 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -43 -21 172
vertex -60 8 172
vertex 30 12 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 30 12 172
vertex -59 14 172
vertex -54 18 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 30 12 172
vertex 23 5 172
vertex -16 -17 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 30 12 172
vertex 40 27 172
vertex 39 21 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -60 8 172
vertex -59 14 172
vertex 30 12 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 30 12 172
vertex -25 -20 172
vertex -38 -23 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 23 56 172
vertex 40 27 172
vertex 30 12 172
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 30 12 172
vertex 18 58 172
vertex 23 56 172
endloop
endfacet
facet normal 0.59 -0.67 -0.44
outer loop
vertex 23 5 172
vertex 30 12 172
vertex 32 8 180
endloop
endfacet
facet normal 0.59 -0.67 -0.44
outer loop
vertex 32 8 180
vertex 30 12 172
vertex 40 15 180
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 39 8 278
vertex 43 30 278
vertex 24 59 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -28 -31 278
vertex -18 -28 278
vertex 39 8 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 39 8 278
vertex -18 -28 278
vertex 32 1 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 24 59 278
vertex 18 60 278
vertex 39 8 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -63 13 278
vertex -64 11 278
vertex 39 8 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -8 50 278
vertex -41 31 278
vertex 39 8 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 39 8 278
vertex -55 20 278
vertex -63 13 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -48 -22 278
vertex -40 -31 278
vertex 39 8 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 39 8 278
vertex -64 11 278
vertex -48 -22 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 39 8 278
vertex 10 58 278
vertex -8 50 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 47 19 278
vertex 43 30 278
vertex 39 8 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -41 31 278
vertex -55 20 278
vertex 39 8 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 18 60 278
vertex 10 58 278
vertex 39 8 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 39 8 278
vertex -34 -33 278
vertex -28 -31 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -40 -31 278
vertex -34 -33 278
vertex 39 8 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 39 8 278
vertex 44 12 278
vertex 47 19 278
endloop
endfacet
facet normal 0.66 -0.59 0.47
outer loop
vertex 39 8 278
vertex 40 3 272
vertex 48 13 272
endloop
endfacet
facet normal 0.66 -0.59 0.47
outer loop
vertex 48 13 272
vertex 44 12 278
vertex 39 8 278
endloop
endfacet
facet normal 0.45 -0.77 0.45
outer loop
vertex 31 -2 276
vertex -7 -24 276
vertex -6 -25 272
endloop
endfacet
facet normal 0.45 -0.77 0.45
outer loop
vertex -6 -25 272
vertex 25 -7 272
vertex 31 -2 276
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -63 4 200
vertex -65 8 274
vertex -65 8 204
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -63 4 200
vertex -63 4 276
vertex -65 8 274
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -42 -32 274
vertex -44 -29 276
vertex -63 4 200
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -63 4 200
vertex -42 -32 208
vertex -42 -32 274
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -63 4 200
vertex -44 -29 276
vertex -48 -22 278
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -48 -22 278
vertex -63 4 276
vertex -63 4 200
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -63 4 200
vertex -43 -30 204
vertex -42 -32 208
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -63 4 200
vertex -45 -27 200
vertex -43 -30 204
endloop
endfacet
facet normal -0.9 -0.43 -0.08
outer loop
vertex -65 8 204
vertex -64 11 180
vertex -63 4 200
endloop
endfacet
facet normal -0.9 -0.43 -0.08
outer loop
vertex -64 11 180
vertex -62 7 176
vertex -63 4 200
endloop
endfacet
facet normal -0.86 -0.5 -0.08
outer loop
vertex -62 7 176
vertex -46 -21 176
vertex -63 4 200
endloop
endfacet
facet normal -0.86 -0.5 -0.08
outer loop
vertex -46 -21 176
vertex -45 -27 200
vertex -63 4 200
endloop
endfacet
facet normal 0.75 -0.66 0
outer loop
vertex 40 3 220
vertex 48 13 220
vertex 48 13 272
endloop
endfacet
facet normal 0.75 -0.66 0
outer loop
vertex 44 8 214
vertex 48 13 220
vertex 40 3 220
endloop
endfacet
facet normal 0.75 -0.66 0
outer loop
vertex 48 13 272
vertex 40 3 272
vertex 40 3 220
endloop
endfacet
facet normal 0.47 -0.82 -0.32
outer loop
vertex -10 -19 180
vertex 21 -1 180
vertex 21 -5 192
endloop
endfacet
facet normal 0.47 -0.82 -0.32
outer loop
vertex -6 -21 192
vertex -10 -19 180
vertex 21 -5 192
endloop
endfacet
facet normal 0.58 -0.79 0.22
outer loop
vertex 29 -5 270
vertex 40 3 272
vertex 36 1 274
endloop
endfacet
facet normal 0.58 -0.79 0.22
outer loop
vertex 36 1 274
vertex 25 -7 272
vertex 29 -5 270
endloop
endfacet
facet normal 0.32 -0.94 -0.13
outer loop
vertex -23 -33 220
vertex -29 -34 214
vertex -25 -32 208
endloop
endfacet
facet normal 0.32 -0.94 -0.13
outer loop
vertex -25 -32 208
vertex -19 -31 214
vertex -23 -33 220
endloop
endfacet
facet normal 0.35 -0.92 -0.16
outer loop
vertex -25 -32 208
vertex -11 -26 204
vertex -19 -31 214
endloop
endfacet
facet normal 0.35 -0.92 -0.16
outer loop
vertex -25 -32 208
vertex -26 -30 196
vertex -11 -26 204
endloop
endfacet
facet normal 0.45 -0.88 -0.14
outer loop
vertex -4 -24 216
vertex -11 -26 204
vertex 1 -21 214
endloop
endfacet
facet normal 0.45 -0.88 -0.14
outer loop
vertex -11 -26 204
vertex -5 -23 202
vertex 1 -21 214
endloop
endfacet
facet normal 0.49 -0.85 -0.2
outer loop
vertex -6 -21 192
vertex 21 -5 192
vertex 22 -7 202
endloop
endfacet
facet normal 0.49 -0.85 -0.2
outer loop
vertex 22 -7 202
vertex -5 -23 202
vertex -6 -21 192
endloop
endfacet
facet normal 0.49 -0.85 -0.16
outer loop
vertex 18 -11 214
vertex 1 -21 214
vertex 22 -7 202
endloop
endfacet
facet normal 0.49 -0.85 -0.16
outer loop
vertex 22 -7 202
vertex 1 -21 214
vertex -5 -23 202
endloop
endfacet
facet normal 0.83 -0.54 -0.15
outer loop
vertex 44 12 196
vertex 48 13 220
vertex 44 8 214
endloop
endfacet
facet normal 0.83 -0.54 -0.15
outer loop
vertex 44 12 196
vertex 48 17 202
vertex 48 13 220
endloop
endfacet
facet normal 0.65 -0.74 -0.13
outer loop
vertex 44 8 214
vertex 40 3 220
vertex 40 6 208
endloop
endfacet
facet normal 0.65 -0.74 -0.13
outer loop
vertex 40 3 220
vertex 36 1 214
vertex 40 6 208
endloop
endfacet
facet normal 0.63 -0.76 -0.16
outer loop
vertex 40 6 208
vertex 36 1 214
vertex 28 -4 204
endloop
endfacet
facet normal 0.63 -0.76 -0.16
outer loop
vertex 28 -4 204
vertex 39 8 196
vertex 40 6 208
endloop
endfacet
facet normal 0.62 -0.79 0
outer loop
vertex 29 -5 224
vertex 40 3 272
vertex 29 -5 270
endloop
endfacet
facet normal 0.62 -0.79 0
outer loop
vertex 29 -5 224
vertex 40 3 220
vertex 40 3 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 29 -5 270
vertex 25 -7 272
vertex 23 -8 216
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -10 -27 224
vertex -8 -26 220
vertex 23 -8 216
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -11 -28 270
vertex -10 -27 224
vertex 23 -8 216
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 23 -8 216
vertex 29 -5 224
vertex 29 -5 270
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 23 -8 216
vertex -8 -26 220
vertex -4 -24 216
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 23 -8 216
vertex -6 -25 272
vertex -11 -28 270
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 25 -7 272
vertex -6 -25 272
vertex 23 -8 216
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -4 -24 216
vertex 1 -21 214
vertex 23 -8 216
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 23 -8 216
vertex 1 -21 214
vertex 18 -11 214
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 27 -6 220
vertex 29 -5 224
vertex 23 -8 216
endloop
endfacet
facet normal 0.54 -0.83 -0.14
outer loop
vertex 18 -11 214
vertex 22 -7 202
vertex 23 -8 216
endloop
endfacet
facet normal 0.54 -0.83 -0.14
outer loop
vertex 23 -8 216
vertex 22 -7 202
vertex 28 -4 204
endloop
endfacet
facet normal 0.59 -0.8 -0.11
outer loop
vertex 28 -4 204
vertex 36 1 214
vertex 23 -8 216
endloop
endfacet
facet normal 0.59 -0.8 -0.11
outer loop
vertex 36 1 214
vertex 27 -6 220
vertex 23 -8 216
endloop
endfacet
facet normal 0.05 -0.86 -0.51
outer loop
vertex -34 -33 278
vertex -14 -28 272
vertex -10 -27 272
endloop
endfacet
facet normal -0.41 0.77 0.49
outer loop
vertex -22 37 286
vertex 11 56 284
vertex -8 50 278
endloop
endfacet
facet normal -0.47 0.86 -0.22
outer loop
vertex -8 50 278
vertex 17 62 272
vertex -56 22 272
endloop
endfacet
facet normal -0.11 -0.41 -0.9
outer loop
vertex -38 -30 276
vertex -14 -28 272
vertex -35 -31 276
endloop
endfacet
facet normal -0.01 -0.76 -0.65
outer loop
vertex -14 -28 272
vertex -34 -33 278
vertex -35 -31 276
endloop
endfacet
facet normal -0.39 0.59 0.71
outer loop
vertex -22 37 286
vertex -54 18 284
vertex -53 17 286
endloop
endfacet
facet normal -0.46 0.74 0.5
outer loop
vertex -41 31 278
vertex -54 18 284
vertex -22 37 286
endloop
endfacet
facet normal 0.22 0.04 -0.98
outer loop
vertex 31 -2 272
vertex 18 60 272
vertex 45 18 276
endloop
endfacet
facet normal -0.32 0.63 0.71
outer loop
vertex 12 55 286
vertex 11 56 284
vertex -22 37 286
endloop
endfacet
facet normal -0.15 -0.16 -0.98
outer loop
vertex -61 14 272
vertex -14 -28 272
vertex -38 -30 276
endloop
endfacet
facet normal -0.6 -0.38 -0.71
outer loop
vertex -40 -31 278
vertex -61 14 272
vertex -38 -30 276
endloop
endfacet
facet normal -0.56 0.79 0.26
outer loop
vertex -54 21 280
vertex -41 31 278
vertex -56 22 272
endloop
endfacet
facet normal -0.5 0.75 0.42
outer loop
vertex -54 18 284
vertex -41 31 278
vertex -54 21 280
endloop
endfacet
facet normal -0.52 0.26 0.81
outer loop
vertex -57 10 286
vertex -53 17 286
vertex -59 11 284
endloop
endfacet
facet normal 0.5 0.76 0.41
outer loop
vertex 24 59 278
vertex 21 60 280
vertex 25 57 280
endloop
endfacet
facet normal 0.33 0.5 0.8
outer loop
vertex 20 54 286
vertex 24 54 284
vertex 20 57 284
endloop
endfacet
facet normal 0.21 0.79 0.58
outer loop
vertex 20 57 284
vertex 21 60 280
vertex 18 60 280
endloop
endfacet
facet normal 0.04 0.58 0.81
outer loop
vertex 20 57 284
vertex 12 55 286
vertex 20 54 286
endloop
endfacet
facet normal -0.41 0.81 0.43
outer loop
vertex 9 57 280
vertex -8 50 278
vertex 11 56 284
endloop
endfacet
facet normal -0.41 0.89 0.18
outer loop
vertex 9 57 280
vertex 16 61 276
vertex -8 50 278
endloop
endfacet
facet normal -0.44 0.9 0
outer loop
vertex 17 62 272
vertex -8 50 278
vertex 17 62 274
endloop
endfacet
facet normal -0.42 0.9 0.08
outer loop
vertex -8 50 278
vertex 16 61 276
vertex 17 62 274
endloop
endfacet
facet normal -0.19 0.93 0.3
outer loop
vertex 17 62 274
vertex 16 61 276
vertex 18 60 280
endloop
endfacet
facet normal 0.25 0.94 0.23
outer loop
vertex 18 60 280
vertex 21 60 280
vertex 17 62 274
endloop
endfacet
facet normal 0.44 0.9 0
outer loop
vertex 24 59 278
vertex 17 62 272
vertex 17 62 274
endloop
endfacet
facet normal 0.36 0.92 0.15
outer loop
vertex 17 62 274
vertex 21 60 280
vertex 24 59 278
endloop
endfacet
facet normal -0.11 -0.72 0.68
outer loop
vertex -33 -27 284
vertex -38 -30 280
vertex -34 -33 278
endloop
endfacet
facet normal 0.3 -0.76 0.58
outer loop
vertex -23 -28 280
vertex -18 -28 278
vertex -19 -24 284
endloop
endfacet
facet normal -0.59 0.76 0.27
outer loop
vertex -61 17 276
vertex -54 21 280
vertex -56 22 272
endloop
endfacet
facet normal 0.28 -0.82 0.51
outer loop
vertex -18 -28 278
vertex -23 -28 280
vertex -28 -31 278
endloop
endfacet
facet normal 0.2 -0.98 0
outer loop
vertex -28 -31 278
vertex -34 -33 278
vertex -10 -27 272
endloop
endfacet
facet normal 0.21 -0.73 0.65
outer loop
vertex -27 -26 284
vertex -23 -28 280
vertex -19 -24 284
endloop
endfacet
facet normal 0.19 -0.75 0.64
outer loop
vertex -27 -26 284
vertex -28 -31 278
vertex -23 -28 280
endloop
endfacet
facet normal -0.6 -0.04 0.8
outer loop
vertex -57 10 286
vertex -59 11 284
vertex -59 6 284
endloop
endfacet
facet normal -0.83 -0.17 0.53
outer loop
vertex -64 11 278
vertex -62 7 280
vertex -59 6 284
endloop
endfacet
facet normal -0.8 -0.05 0.6
outer loop
vertex -59 6 284
vertex -59 11 284
vertex -64 11 278
endloop
endfacet
facet normal 0.63 0.33 -0.71
outer loop
vertex 45 18 276
vertex 18 60 272
vertex 47 19 278
endloop
endfacet
facet normal -0.7 0.72 0
outer loop
vertex -56 22 272
vertex -62 16 272
vertex -62 16 274
endloop
endfacet
facet normal -0.65 0.74 0.19
outer loop
vertex -62 16 274
vertex -61 17 276
vertex -56 22 272
endloop
endfacet
facet normal 0.19 -0.56 0.81
outer loop
vertex -19 -24 284
vertex -16 -20 286
vertex -26 -23 286
endloop
endfacet
facet normal 0.17 -0.61 0.77
outer loop
vertex -26 -23 286
vertex -27 -26 284
vertex -19 -24 284
endloop
endfacet
facet normal 0.39 -0.44 0.81
outer loop
vertex 25 4 286
vertex 30 4 284
vertex 33 11 286
endloop
endfacet
facet normal 0.32 -0.75 0.58
outer loop
vertex -19 -24 284
vertex -18 -28 278
vertex -4 -17 284
endloop
endfacet
facet normal 0.24 -0.58 0.78
outer loop
vertex -4 -17 284
vertex -16 -20 286
vertex -19 -24 284
endloop
endfacet
facet normal 0.69 -0.4 0.6
outer loop
vertex 45 18 280
vertex 40 15 284
vertex 44 12 278
endloop
endfacet
facet normal 0.78 -0.39 0.49
outer loop
vertex 44 12 278
vertex 47 19 278
vertex 45 18 280
endloop
endfacet
facet normal 0.76 -0.5 -0.41
outer loop
vertex 29 -5 272
vertex 31 -2 272
vertex 44 12 278
endloop
endfacet
facet normal 0.74 -0.66 0.1
outer loop
vertex 44 12 278
vertex 39 8 278
vertex 29 -5 272
endloop
endfacet
facet normal 0.72 -0.4 -0.57
outer loop
vertex 44 12 278
vertex 31 -2 272
vertex 45 18 276
endloop
endfacet
facet normal 0.78 -0.39 -0.49
outer loop
vertex 45 18 276
vertex 47 19 278
vertex 44 12 278
endloop
endfacet
facet normal 0.53 -0.55 0.65
outer loop
vertex 30 4 284
vertex 36 6 280
vertex 36 10 284
endloop
endfacet
facet normal 0.44 -0.46 0.77
outer loop
vertex 33 11 286
vertex 30 4 284
vertex 36 10 284
endloop
endfacet
facet normal 0.79 -0.21 0.58
outer loop
vertex 45 18 280
vertex 47 19 278
vertex 46 21 280
endloop
endfacet
facet normal 0.33 -0.76 0.55
outer loop
vertex -12 -27 276
vertex -4 -17 284
vertex -18 -28 278
endloop
endfacet
facet normal 0.38 -0.5 0.78
outer loop
vertex 30 4 284
vertex 25 4 286
vertex 17 -5 284
endloop
endfacet
facet normal 0.63 -0.5 0.6
outer loop
vertex 40 10 280
vertex 44 12 278
vertex 40 15 284
endloop
endfacet
facet normal 0.62 -0.68 0.4
outer loop
vertex 39 8 278
vertex 36 6 280
vertex 29 -3 276
endloop
endfacet
facet normal 0.64 -0.68 0.35
outer loop
vertex 29 -5 272
vertex 39 8 278
vertex 29 -3 276
endloop
endfacet
facet normal -0.45 0.77 0.45
outer loop
vertex -22 37 286
vertex -8 50 278
vertex -41 31 278
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -41 31 278
vertex -8 50 278
vertex -56 22 272
endloop
endfacet
facet normal -0.21 -0.79 -0.58
outer loop
vertex -40 -31 278
vertex -35 -31 276
vertex -34 -33 278
endloop
endfacet
facet normal -0.21 -0.79 -0.58
outer loop
vertex -38 -30 276
vertex -35 -31 276
vertex -40 -31 278
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -64 11 278
vertex -40 -31 278
vertex -62 7 280
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -62 7 280
vertex -40 -31 278
vertex -41 -29 280
endloop
endfacet
facet normal -0.62 0.41 0.67
outer loop
vertex -54 18 284
vertex -61 14 280
vertex -59 11 284
endloop
endfacet
facet normal -0.62 0.41 0.67
outer loop
vertex -59 11 284
vertex -53 17 286
vertex -54 18 284
endloop
endfacet
facet normal 0.46 0.69 0.56
outer loop
vertex 24 54 284
vertex 25 57 280
vertex 20 57 284
endloop
endfacet
facet normal 0.46 0.69 0.56
outer loop
vertex 20 57 284
vertex 25 57 280
vertex 21 60 280
endloop
endfacet
facet normal -0.04 0.74 0.67
outer loop
vertex 11 56 284
vertex 12 55 286
vertex 20 57 284
endloop
endfacet
facet normal -0.04 0.74 0.67
outer loop
vertex 20 57 284
vertex 18 60 280
vertex 11 56 284
endloop
endfacet
facet normal -0.3 0.88 0.37
outer loop
vertex 11 56 284
vertex 18 60 280
vertex 9 57 280
endloop
endfacet
facet normal -0.3 0.88 0.37
outer loop
vertex 18 60 280
vertex 16 61 276
vertex 9 57 280
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -14 -28 272
vertex -61 14 272
vertex -62 16 272
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -56 22 272
vertex 17 62 272
vertex -62 16 272
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -10 -27 272
vertex -14 -28 272
vertex -62 16 272
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 17 62 272
vertex 18 60 272
vertex -62 16 272
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -62 16 272
vertex 29 -5 272
vertex -10 -27 272
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 18 60 272
vertex 31 -2 272
vertex -62 16 272
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -62 16 272
vertex 31 -2 272
vertex 29 -5 272
endloop
endfacet
facet normal -0.72 -0.42 -0.55
outer loop
vertex -62 16 272
vertex -40 -31 278
vertex -64 11 278
endloop
endfacet
facet normal -0.72 -0.42 -0.55
outer loop
vertex -61 14 272
vertex -40 -31 278
vertex -62 16 272
endloop
endfacet
facet normal -0.21 -0.79 0.58
outer loop
vertex -38 -30 280
vertex -40 -31 278
vertex -34 -33 278
endloop
endfacet
facet normal -0.21 -0.79 0.58
outer loop
vertex -41 -29 280
vertex -40 -31 278
vertex -38 -30 280
endloop
endfacet
facet normal -0.61 0.7 0.37
outer loop
vertex -61 17 276
vertex -61 14 280
vertex -54 18 284
endloop
endfacet
facet normal -0.61 0.7 0.37
outer loop
vertex -54 18 284
vertex -54 21 280
vertex -61 17 276
endloop
endfacet
facet normal -0.79 0.21 0.58
outer loop
vertex -63 13 278
vertex -59 11 284
vertex -61 14 280
endloop
endfacet
facet normal -0.79 0.21 0.58
outer loop
vertex -64 11 278
vertex -59 11 284
vertex -63 13 278
endloop
endfacet
facet normal 0.15 -0.75 0.64
outer loop
vertex -34 -33 278
vertex -28 -31 278
vertex -27 -26 284
endloop
endfacet
facet normal 0.15 -0.75 0.64
outer loop
vertex -27 -26 284
vertex -33 -27 284
vertex -34 -33 278
endloop
endfacet
facet normal -0.15 -0.56 0.82
outer loop
vertex -41 -25 284
vertex -32 -24 286
vertex -38 -23 286
endloop
endfacet
facet normal -0.15 -0.56 0.82
outer loop
vertex -33 -27 284
vertex -32 -24 286
vertex -41 -25 284
endloop
endfacet
facet normal -0.18 -0.66 0.73
outer loop
vertex -41 -29 280
vertex -38 -30 280
vertex -41 -25 284
endloop
endfacet
facet normal -0.18 -0.66 0.73
outer loop
vertex -38 -30 280
vertex -33 -27 284
vertex -41 -25 284
endloop
endfacet
facet normal -0.39 -0.22 0.89
outer loop
vertex -38 -23 286
vertex -57 10 286
vertex -59 6 284
endloop
endfacet
facet normal -0.39 -0.22 0.89
outer loop
vertex -59 6 284
vertex -41 -25 284
vertex -38 -23 286
endloop
endfacet
facet normal -0.77 -0.45 0.45
outer loop
vertex -59 6 284
vertex -62 7 280
vertex -41 -29 280
endloop
endfacet
facet normal -0.77 -0.45 0.45
outer loop
vertex -41 -29 280
vertex -41 -25 284
vertex -59 6 284
endloop
endfacet
facet normal 0.72 0.42 -0.55
outer loop
vertex 47 19 278
vertex 18 60 272
vertex 17 62 272
endloop
endfacet
facet normal 0.72 0.42 -0.55
outer loop
vertex 47 19 278
vertex 17 62 272
vertex 24 59 278
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -62 16 274
vertex -62 16 272
vertex -64 11 278
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -64 11 278
vertex -63 13 278
vertex -62 16 274
endloop
endfacet
facet normal -0.71 0.63 0.3
outer loop
vertex -61 14 280
vertex -61 17 276
vertex -62 16 274
endloop
endfacet
facet normal -0.71 0.63 0.3
outer loop
vertex -62 16 274
vertex -63 13 278
vertex -61 14 280
endloop
endfacet
facet normal 0.12 -0.61 0.78
outer loop
vertex -26 -23 286
vertex -32 -24 286
vertex -33 -27 284
endloop
endfacet
facet normal 0.12 -0.61 0.78
outer loop
vertex -33 -27 284
vertex -27 -26 284
vertex -26 -23 286
endloop
endfacet
facet normal 0.39 0.22 0.89
outer loop
vertex 20 54 286
vertex 39 21 286
vertex 42 23 284
endloop
endfacet
facet normal 0.39 0.22 0.89
outer loop
vertex 42 23 284
vertex 24 54 284
vertex 20 54 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 37 16 286
vertex -57 10 286
vertex -38 -23 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -22 37 286
vertex -53 17 286
vertex 37 16 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 37 16 286
vertex 12 55 286
vertex -22 37 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -38 -23 286
vertex -32 -24 286
vertex 37 16 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 37 16 286
vertex -53 17 286
vertex -57 10 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 20 54 286
vertex 12 55 286
vertex 37 16 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -16 -20 286
vertex 25 4 286
vertex 37 16 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 37 16 286
vertex 39 21 286
vertex 20 54 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 37 16 286
vertex -26 -23 286
vertex -16 -20 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 37 16 286
vertex 25 4 286
vertex 33 11 286
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -32 -24 286
vertex -26 -23 286
vertex 37 16 286
endloop
endfacet
facet normal 0.56 -0.15 0.82
outer loop
vertex 37 16 286
vertex 42 23 284
vertex 39 21 286
endloop
endfacet
facet normal 0.56 -0.15 0.82
outer loop
vertex 40 15 284
vertex 42 23 284
vertex 37 16 286
endloop
endfacet
facet normal 0.46 -0.41 0.78
outer loop
vertex 36 10 284
vertex 37 16 286
vertex 33 11 286
endloop
endfacet
facet normal 0.46 -0.41 0.78
outer loop
vertex 40 15 284
vertex 37 16 286
vertex 36 10 284
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 24 59 278
vertex 25 57 280
vertex 46 21 280
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 46 21 280
vertex 47 19 278
vertex 24 59 278
endloop
endfacet
facet normal 0.77 0.45 0.45
outer loop
vertex 46 21 280
vertex 25 57 280
vertex 24 54 284
endloop
endfacet
facet normal 0.77 0.45 0.45
outer loop
vertex 24 54 284
vertex 42 23 284
vertex 46 21 280
endloop
endfacet
facet normal 0.66 -0.18 0.73
outer loop
vertex 46 21 280
vertex 42 23 284
vertex 40 15 284
endloop
endfacet
facet normal 0.66 -0.18 0.73
outer loop
vertex 46 21 280
vertex 40 15 284
vertex 45 18 280
endloop
endfacet
facet normal 0.3 -0.88 0.37
outer loop
vertex -18 -28 278
vertex -28 -31 278
vertex -12 -27 276
endloop
endfacet
facet normal 0.3 -0.88 0.37
outer loop
vertex -12 -27 276
vertex -28 -31 278
vertex -10 -27 272
endloop
endfacet
facet normal 0.22 -0.39 0.89
outer loop
vertex 17 -5 284
vertex 25 4 286
vertex -16 -20 286
endloop
endfacet
facet normal 0.22 -0.39 0.89
outer loop
vertex -16 -20 286
vertex -4 -17 284
vertex 17 -5 284
endloop
endfacet
facet normal 0.59 -0.52 0.62
outer loop
vertex 40 15 284
vertex 36 10 284
vertex 40 10 280
endloop
endfacet
facet normal 0.59 -0.52 0.62
outer loop
vertex 40 10 280
vertex 36 10 284
vertex 36 6 280
endloop
endfacet
facet normal 0.63 -0.56 0.53
outer loop
vertex 40 10 280
vertex 36 6 280
vertex 39 8 278
endloop
endfacet
facet normal 0.63 -0.56 0.53
outer loop
vertex 39 8 278
vertex 44 12 278
vertex 40 10 280
endloop
endfacet
facet normal 0.5 -0.66 0.56
outer loop
vertex 30 4 284
vertex 17 -5 284
vertex 29 -3 276
endloop
endfacet
facet normal 0.5 -0.66 0.56
outer loop
vertex 29 -3 276
vertex 36 6 280
vertex 30 4 284
endloop
endfacet
facet normal 0.45 -0.77 0.45
outer loop
vertex -10 -27 272
vertex 29 -5 272
vertex 29 -3 276
endloop
endfacet
facet normal 0.45 -0.77 0.45
outer loop
vertex 29 -3 276
vertex -12 -27 276
vertex -10 -27 272
endloop
endfacet
facet normal 0.45 -0.77 0.45
outer loop
vertex -4 -17 284
vertex -12 -27 276
vertex 29 -3 276
endloop
endfacet
facet normal 0.45 -0.77 0.45
outer loop
vertex 29 -3 276
vertex 17 -5 284
vertex -4 -17 284
endloop
endfacet
facet normal -0.56 0.15 -0.82
outer loop
vertex 8 -17 238
vertex 6 -14 240
vertex 9 -15 238
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 9 -15 238
vertex 11 -15 238
vertex 8 -17 238
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 9 -15 238
vertex 6 -14 240
vertex 9 -12 240
endloop
endfacet
facet normal 0.56 0.63 -0.53
outer loop
vertex 15 -11 248
vertex 11 -15 238
vertex 9 -12 240
endloop
endfacet
facet normal 0.15 0.56 -0.82
outer loop
vertex 9 -12 240
vertex 11 -15 238
vertex 9 -15 238
endloop
endfacet
facet normal -0.91 0.24 -0.33
outer loop
vertex 2 -16 248
vertex 6 -14 240
vertex 2 -19 248
endloop
endfacet
facet normal -0.74 -0.43 -0.51
outer loop
vertex 2 -19 248
vertex 8 -17 238
vertex 3 -20 248
endloop
endfacet
facet normal -0.83 -0.17 -0.53
outer loop
vertex 6 -14 240
vertex 8 -17 238
vertex 2 -19 248
endloop
endfacet
facet normal 0.74 0.43 -0.51
outer loop
vertex 16 -12 248
vertex 11 -15 238
vertex 15 -11 248
endloop
endfacet
facet normal 0.24 0.91 -0.33
outer loop
vertex 15 -11 248
vertex 9 -12 240
vertex 13 -10 248
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 3 -20 248
vertex 8 -17 238
vertex 3 -20 252
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 11 -15 238
vertex 16 -12 248
vertex 3 -20 252
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 3 -20 252
vertex 8 -17 238
vertex 11 -15 238
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 3 -20 252
vertex 16 -12 248
vertex 16 -12 252
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 16 -12 252
vertex 16 -12 248
vertex 15 -11 252
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 15 -11 252
vertex 16 -12 248
vertex 15 -11 248
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 -10 248
vertex 6 -14 240
vertex 2 -16 248
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 2 -16 248
vertex 2 -16 252
vertex 13 -10 248
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 -10 248
vertex 9 -12 240
vertex 6 -14 240
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 2 -16 252
vertex 13 -10 252
vertex 13 -10 248
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 13 -10 252
vertex 15 -11 252
vertex 13 -10 248
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 13 -10 248
vertex 15 -11 252
vertex 15 -11 248
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 2 -19 252
vertex 2 -16 252
vertex 2 -16 248
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 2 -16 248
vertex 2 -19 248
vertex 2 -19 252
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 3 -20 248
vertex 3 -20 252
vertex 2 -19 252
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 2 -19 252
vertex 2 -19 248
vertex 3 -20 248
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 2 -19 252
vertex 13 -10 252
vertex 2 -16 252
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 2 -19 252
vertex 3 -20 252
vertex 16 -12 252
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 16 -12 252
vertex 15 -11 252
vertex 2 -19 252
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 2 -19 252
vertex 15 -11 252
vertex 13 -10 252
endloop
endfacet
facet normal -0.92 -0.36 -0.15
outer loop
vertex 0 48 170
vertex 4 50 144
vertex 1 46 168
endloop
endfacet
facet normal -0.82 -0.56 -0.15
outer loop
vertex 15 22 168
vertex 21 20 144
vertex 17 18 170
endloop
endfacet
facet normal 0.41 0.62 0.67
outer loop
vertex 19 59 172
vertex 23 56 172
vertex 21 60 170
endloop
endfacet
facet normal 0.77 0.62 -0.15
outer loop
vertex 22 58 168
vertex 18 58 144
vertex 21 60 170
endloop
endfacet
facet normal 0.89 0.43 -0.15
outer loop
vertex 36 34 168
vertex 38 30 170
vertex 35 28 144
endloop
endfacet
facet normal 0.74 0.04 0.67
outer loop
vertex 38 30 170
vertex 36 34 172
vertex 36 29 172
endloop
endfacet
facet normal -0.41 -0.62 0.67
outer loop
vertex 19 19 172
vertex 15 22 172
vertex 17 18 170
endloop
endfacet
facet normal -0.74 -0.04 0.67
outer loop
vertex 2 44 172
vertex 2 49 172
vertex 0 48 170
endloop
endfacet
facet normal -0.85 -0.49 -0.16
outer loop
vertex 15 22 168
vertex 1 46 168
vertex 4 50 144
endloop
endfacet
facet normal -0.85 -0.49 -0.16
outer loop
vertex 4 50 144
vertex 21 20 144
vertex 15 22 168
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 19 59 172
vertex 4 50 144
vertex 0 48 170
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 0 48 170
vertex 2 49 172
vertex 19 59 172
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 19 59 172
vertex 14 56 140
vertex 7 52 140
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 7 52 140
vertex 4 50 144
vertex 19 59 172
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 21 60 170
vertex 18 58 144
vertex 19 59 172
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 18 58 144
vertex 14 56 140
vertex 19 59 172
endloop
endfacet
facet normal 0.85 0.49 -0.16
outer loop
vertex 35 28 144
vertex 18 58 144
vertex 36 34 168
endloop
endfacet
facet normal 0.85 0.49 -0.16
outer loop
vertex 18 58 144
vertex 22 58 168
vertex 36 34 168
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 38 30 170
vertex 36 34 168
vertex 36 34 172
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 21 60 170
vertex 23 56 172
vertex 36 34 172
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 36 34 172
vertex 22 58 168
vertex 21 60 170
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 36 34 172
vertex 36 34 168
vertex 22 58 168
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex 24 22 140
vertex 4 50 144
vertex 7 52 140
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex 24 22 140
vertex 21 20 144
vertex 4 50 144
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 7 52 140
vertex 14 56 140
vertex 31 26 140
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 31 26 140
vertex 24 22 140
vertex 7 52 140
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 31 26 140
vertex 14 56 140
vertex 18 58 144
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 31 26 140
vertex 18 58 144
vertex 35 28 144
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 35 28 144
vertex 38 30 170
vertex 19 19 172
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 17 18 170
vertex 21 20 144
vertex 19 19 172
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 38 30 170
vertex 36 29 172
vertex 19 19 172
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 19 19 172
vertex 31 26 140
vertex 35 28 144
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 21 20 144
vertex 24 22 140
vertex 19 19 172
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 24 22 140
vertex 31 26 140
vertex 19 19 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 2 44 172
vertex 19 59 172
vertex 2 49 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 23 56 172
vertex 19 59 172
vertex 2 44 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 2 44 172
vertex 36 34 172
vertex 23 56 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 15 22 172
vertex 19 19 172
vertex 2 44 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 2 44 172
vertex 19 19 172
vertex 36 29 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 2 44 172
vertex 36 29 172
vertex 36 34 172
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 0 48 170
vertex 1 46 168
vertex 2 44 172
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 2 44 172
vertex 15 22 168
vertex 17 18 170
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 1 46 168
vertex 15 22 168
vertex 2 44 172
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 17 18 170
vertex 15 22 172
vertex 2 44 172
endloop
endfacet
facet normal -0.92 -0.36 -0.15
outer loop
vertex -62 12 170
vertex -59 14 144
vertex -61 10 168
endloop
endfacet
facet normal -0.82 -0.56 -0.15
outer loop
vertex -47 -14 168
vertex -42 -16 144
vertex -45 -18 170
endloop
endfacet
facet normal 0.41 0.62 0.67
outer loop
vertex -43 23 172
vertex -39 20 172
vertex -41 24 170
endloop
endfacet
facet normal 0.77 0.62 -0.15
outer loop
vertex -40 22 168
vertex -45 22 144
vertex -41 24 170
endloop
endfacet
facet normal 0.89 0.43 -0.15
outer loop
vertex -26 -2 168
vertex -24 -6 170
vertex -28 -8 144
endloop
endfacet
facet normal 0.74 0.04 0.67
outer loop
vertex -24 -6 170
vertex -26 -2 172
vertex -26 -7 172
endloop
endfacet
facet normal -0.41 -0.62 0.67
outer loop
vertex -43 -17 172
vertex -47 -14 172
vertex -45 -18 170
endloop
endfacet
facet normal -0.74 -0.04 0.67
outer loop
vertex -60 8 172
vertex -60 13 172
vertex -62 12 170
endloop
endfacet
facet normal -0.85 -0.49 -0.16
outer loop
vertex -47 -14 168
vertex -61 10 168
vertex -59 14 144
endloop
endfacet
facet normal -0.85 -0.49 -0.16
outer loop
vertex -59 14 144
vertex -42 -16 144
vertex -47 -14 168
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -43 23 172
vertex -59 14 144
vertex -62 12 170
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -62 12 170
vertex -60 13 172
vertex -43 23 172
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -43 23 172
vertex -48 20 140
vertex -55 16 140
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -55 16 140
vertex -59 14 144
vertex -43 23 172
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -41 24 170
vertex -45 22 144
vertex -43 23 172
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -45 22 144
vertex -48 20 140
vertex -43 23 172
endloop
endfacet
facet normal 0.85 0.49 -0.16
outer loop
vertex -28 -8 144
vertex -45 22 144
vertex -26 -2 168
endloop
endfacet
facet normal 0.85 0.49 -0.16
outer loop
vertex -45 22 144
vertex -40 22 168
vertex -26 -2 168
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -24 -6 170
vertex -26 -2 168
vertex -26 -2 172
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -41 24 170
vertex -39 20 172
vertex -26 -2 172
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -26 -2 172
vertex -40 22 168
vertex -41 24 170
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -26 -2 172
vertex -26 -2 168
vertex -40 22 168
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -38 -14 140
vertex -59 14 144
vertex -55 16 140
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -38 -14 140
vertex -42 -16 144
vertex -59 14 144
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -55 16 140
vertex -48 20 140
vertex -31 -10 140
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -31 -10 140
vertex -38 -14 140
vertex -55 16 140
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex -31 -10 140
vertex -48 20 140
vertex -45 22 144
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex -31 -10 140
vertex -45 22 144
vertex -28 -8 144
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -28 -8 144
vertex -24 -6 170
vertex -43 -17 172
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -45 -18 170
vertex -42 -16 144
vertex -43 -17 172
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -24 -6 170
vertex -26 -7 172
vertex -43 -17 172
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -43 -17 172
vertex -31 -10 140
vertex -28 -8 144
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -42 -16 144
vertex -38 -14 140
vertex -43 -17 172
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -38 -14 140
vertex -31 -10 140
vertex -43 -17 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -60 8 172
vertex -43 23 172
vertex -60 13 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -39 20 172
vertex -43 23 172
vertex -60 8 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -60 8 172
vertex -26 -2 172
vertex -39 20 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -47 -14 172
vertex -43 -17 172
vertex -60 8 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -60 8 172
vertex -43 -17 172
vertex -26 -7 172
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -60 8 172
vertex -26 -7 172
vertex -26 -2 172
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -62 12 170
vertex -61 10 168
vertex -60 8 172
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -60 8 172
vertex -47 -14 168
vertex -45 -18 170
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -61 10 168
vertex -47 -14 168
vertex -60 8 172
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -45 -18 170
vertex -47 -14 172
vertex -60 8 172
endloop
endfacet
facet normal 0.17 -0.57 0.8
outer loop
vertex 27 1 134
vertex 48 13 138
vertex 23 5 138
endloop
endfacet
facet normal -0.21 -0.79 0.58
outer loop
vertex 27 1 134
vertex 23 5 138
vertex 25 1 134
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 26 55 138
vertex 49 15 122
vertex 26 55 122
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 138
vertex 49 15 122
vertex 26 55 138
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 3 47 122
vertex 2 41 122
vertex 2 41 138
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 2 41 138
vertex 3 47 138
vertex 3 47 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 3 47 122
vertex 20 57 122
vertex 48 13 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 48 13 122
vertex 2 41 122
vertex 3 47 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 27 1 122
vertex 25 1 122
vertex 48 13 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 48 13 122
vertex 20 57 122
vertex 26 55 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 26 55 122
vertex 49 15 122
vertex 48 13 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 48 13 122
vertex 25 1 122
vertex 2 41 122
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 20 57 138
vertex 20 57 122
vertex 3 47 122
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 3 47 122
vertex 3 47 138
vertex 20 57 138
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 26 55 122
vertex 20 57 122
vertex 20 57 138
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 20 57 138
vertex 26 55 138
vertex 26 55 122
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 48 13 138
vertex 49 15 122
vertex 49 15 138
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 48 13 138
vertex 48 13 122
vertex 49 15 122
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 27 1 122
vertex 48 13 122
vertex 48 13 138
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 48 13 138
vertex 27 1 134
vertex 27 1 122
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 49 15 138
vertex 26 55 138
vertex 23 5 138
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 3 47 138
vertex 2 41 138
vertex 23 5 138
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 23 5 138
vertex 20 57 138
vertex 3 47 138
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 23 5 138
vertex 48 13 138
vertex 49 15 138
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 26 55 138
vertex 20 57 138
vertex 23 5 138
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 2 41 122
vertex 25 1 122
vertex 25 1 134
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 25 1 134
vertex 2 41 138
vertex 2 41 122
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 25 1 134
vertex 23 5 138
vertex 2 41 138
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 25 1 134
vertex 25 1 122
vertex 27 1 122
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 27 1 122
vertex 27 1 134
vertex 25 1 134
endloop
endfacet
facet normal 0.41 -0.44 0.8
outer loop
vertex -16 -17 138
vertex -35 -35 138
vertex -14 -23 134
endloop
endfacet
facet normal 0.79 -0.21 0.58
outer loop
vertex -16 -17 138
vertex -14 -23 134
vertex -14 -21 134
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -59 11 122
vertex -61 5 122
vertex -61 5 138
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -61 5 138
vertex -59 11 138
vertex -59 11 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -59 11 122
vertex -42 21 122
vertex -14 -23 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -14 -23 122
vertex -61 5 122
vertex -59 11 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -35 -35 122
vertex -38 -35 122
vertex -14 -23 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -14 -23 122
vertex -42 21 122
vertex -37 19 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -37 19 122
vertex -14 -21 122
vertex -14 -23 122
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -14 -23 122
vertex -38 -35 122
vertex -61 5 122
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -42 21 138
vertex -42 21 122
vertex -59 11 122
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -59 11 122
vertex -59 11 138
vertex -42 21 138
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -37 19 122
vertex -42 21 122
vertex -42 21 138
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -42 21 138
vertex -37 19 138
vertex -37 19 122
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -16 -17 138
vertex -37 19 138
vertex -38 -35 138
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -59 11 138
vertex -61 5 138
vertex -38 -35 138
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -38 -35 138
vertex -35 -35 138
vertex -16 -17 138
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -38 -35 138
vertex -42 21 138
vertex -59 11 138
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -37 19 138
vertex -42 21 138
vertex -38 -35 138
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -38 -35 138
vertex -38 -35 122
vertex -35 -35 122
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -35 -35 122
vertex -35 -35 138
vertex -38 -35 138
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -61 5 122
vertex -38 -35 122
vertex -38 -35 138
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -38 -35 138
vertex -61 5 138
vertex -61 5 122
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -35 -35 122
vertex -14 -23 122
vertex -14 -23 134
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -14 -23 134
vertex -35 -35 138
vertex -35 -35 122
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 134
vertex -14 -21 122
vertex -37 19 122
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -37 19 122
vertex -37 19 138
vertex -14 -21 134
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 134
vertex -37 19 138
vertex -16 -17 138
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -14 -21 134
vertex -14 -23 122
vertex -14 -21 122
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -14 -21 134
vertex -14 -23 134
vertex -14 -23 122
endloop
endfacet
facet normal -0.62 0.78 -0.08
outer loop
vertex 6 49 142
vertex 4 45 124
vertex 5 48 146
endloop
endfacet
facet normal -0.45 0.89 -0.1
outer loop
vertex 21 55 124
vertex 13 53 140
vertex 17 55 142
endloop
endfacet
facet normal -0.54 0.84 -0.1
outer loop
vertex 4 45 124
vertex 6 49 142
vertex 10 51 140
endloop
endfacet
facet normal 0.36 -0.93 -0.08
outer loop
vertex 19 24 146
vertex 16 24 124
vertex 20 25 142
endloop
endfacet
facet normal 0.45 -0.89 -0.1
outer loop
vertex 16 24 124
vertex 24 27 140
vertex 20 25 142
endloop
endfacet
facet normal 0.54 -0.84 -0.1
outer loop
vertex 27 29 140
vertex 33 34 124
vertex 31 31 142
endloop
endfacet
facet normal -0.36 0.93 -0.08
outer loop
vertex 21 55 124
vertex 17 55 142
vertex 19 56 146
endloop
endfacet
facet normal -0.74 0.66 0.16
outer loop
vertex 4 45 158
vertex 6 49 154
vertex 5 48 150
endloop
endfacet
facet normal -0.2 0.97 0.16
outer loop
vertex 19 56 150
vertex 17 55 154
vertex 21 55 158
endloop
endfacet
facet normal -0.6 0.73 0.31
outer loop
vertex 10 51 156
vertex 6 49 154
vertex 4 45 158
endloop
endfacet
facet normal 0.6 -0.73 0.31
outer loop
vertex 33 34 158
vertex 27 29 156
vertex 31 31 154
endloop
endfacet
facet normal 0.74 -0.66 0.16
outer loop
vertex 31 31 154
vertex 33 32 150
vertex 33 34 158
endloop
endfacet
facet normal 0.62 -0.78 -0.08
outer loop
vertex 31 31 142
vertex 33 34 124
vertex 33 32 146
endloop
endfacet
facet normal 0.2 -0.97 0.16
outer loop
vertex 19 24 150
vertex 20 25 154
vertex 16 24 158
endloop
endfacet
facet normal 0.33 -0.89 0.31
outer loop
vertex 16 24 158
vertex 20 25 154
vertex 24 27 156
endloop
endfacet
facet normal -0.33 0.89 0.31
outer loop
vertex 21 55 158
vertex 17 55 154
vertex 13 53 156
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 16 24 158
vertex 33 34 158
vertex 21 55 158
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 21 55 158
vertex 4 45 158
vertex 16 24 158
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 4 45 124
vertex 16 24 124
vertex 16 24 158
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 16 24 158
vertex 4 45 158
vertex 4 45 124
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 21 55 158
vertex 33 34 158
vertex 33 34 124
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 21 55 124
vertex 21 55 158
vertex 33 34 124
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 33 34 124
vertex 16 24 124
vertex 4 45 124
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 33 34 124
vertex 4 45 124
vertex 21 55 124
endloop
endfacet
facet normal -0.5 0.86 -0.12
outer loop
vertex 21 55 124
vertex 4 45 124
vertex 10 51 140
endloop
endfacet
facet normal -0.5 0.86 -0.12
outer loop
vertex 10 51 140
vertex 13 53 140
vertex 21 55 124
endloop
endfacet
facet normal 0.5 -0.86 -0.12
outer loop
vertex 16 24 124
vertex 33 34 124
vertex 27 29 140
endloop
endfacet
facet normal 0.5 -0.86 -0.12
outer loop
vertex 27 29 140
vertex 24 27 140
vertex 16 24 124
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 4 45 124
vertex 4 45 158
vertex 5 48 150
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 5 48 146
vertex 4 45 124
vertex 5 48 150
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 19 56 150
vertex 21 55 158
vertex 21 55 124
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 21 55 124
vertex 19 56 146
vertex 19 56 150
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 33 32 146
vertex 33 34 124
vertex 33 34 158
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 33 34 158
vertex 33 32 150
vertex 33 32 146
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 19 24 150
vertex 16 24 158
vertex 16 24 124
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 19 24 150
vertex 16 24 124
vertex 19 24 146
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 31 31 142
vertex 33 32 146
vertex 24 27 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 24 27 156
vertex 31 31 154
vertex 27 29 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 19 24 146
vertex 20 25 142
vertex 24 27 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 24 27 156
vertex 20 25 142
vertex 24 27 140
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 24 27 156
vertex 27 29 140
vertex 31 31 142
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 24 27 156
vertex 19 24 150
vertex 19 24 146
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 24 27 140
vertex 27 29 140
vertex 24 27 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 33 32 150
vertex 31 31 154
vertex 24 27 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 24 27 156
vertex 33 32 146
vertex 33 32 150
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 20 25 154
vertex 19 24 150
vertex 24 27 156
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 33 34 158
vertex 16 24 158
vertex 24 27 156
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 24 27 156
vertex 27 29 156
vertex 33 34 158
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 5 48 146
vertex 5 48 150
vertex 13 53 156
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 53 156
vertex 6 49 142
vertex 5 48 146
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 53 156
vertex 10 51 140
vertex 6 49 142
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 53 156
vertex 19 56 150
vertex 19 56 146
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 53 156
vertex 17 55 142
vertex 13 53 140
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 53 140
vertex 10 51 140
vertex 13 53 156
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 17 55 154
vertex 19 56 150
vertex 13 53 156
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 53 156
vertex 19 56 146
vertex 17 55 142
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 53 156
vertex 5 48 150
vertex 6 49 154
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 6 49 154
vertex 10 51 156
vertex 13 53 156
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 13 53 156
vertex 4 45 158
vertex 21 55 158
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 13 53 156
vertex 10 51 156
vertex 4 45 158
endloop
endfacet
facet normal -0.62 0.78 -0.08
outer loop
vertex -56 13 142
vertex -58 9 124
vertex -58 12 146
endloop
endfacet
facet normal -0.45 0.89 -0.1
outer loop
vertex -41 19 124
vertex -49 17 140
vertex -45 19 142
endloop
endfacet
facet normal -0.54 0.84 -0.1
outer loop
vertex -58 9 124
vertex -56 13 142
vertex -52 15 140
endloop
endfacet
facet normal 0.36 -0.93 -0.08
outer loop
vertex -44 -12 146
vertex -46 -12 124
vertex -42 -11 142
endloop
endfacet
facet normal 0.45 -0.89 -0.1
outer loop
vertex -46 -12 124
vertex -38 -9 140
vertex -42 -11 142
endloop
endfacet
facet normal 0.54 -0.84 -0.1
outer loop
vertex -35 -7 140
vertex -29 -2 124
vertex -31 -5 142
endloop
endfacet
facet normal -0.36 0.93 -0.08
outer loop
vertex -41 19 124
vertex -45 19 142
vertex -44 20 146
endloop
endfacet
facet normal -0.74 0.66 0.16
outer loop
vertex -58 9 158
vertex -56 13 154
vertex -58 12 150
endloop
endfacet
facet normal -0.2 0.97 0.16
outer loop
vertex -44 20 150
vertex -45 19 154
vertex -41 19 158
endloop
endfacet
facet normal -0.6 0.73 0.31
outer loop
vertex -52 15 156
vertex -56 13 154
vertex -58 9 158
endloop
endfacet
facet normal 0.6 -0.73 0.31
outer loop
vertex -29 -2 158
vertex -35 -7 156
vertex -31 -5 154
endloop
endfacet
facet normal 0.74 -0.66 0.16
outer loop
vertex -31 -5 154
vertex -30 -4 150
vertex -29 -2 158
endloop
endfacet
facet normal 0.62 -0.78 -0.08
outer loop
vertex -31 -5 142
vertex -29 -2 124
vertex -30 -4 146
endloop
endfacet
facet normal 0.2 -0.97 0.16
outer loop
vertex -44 -12 150
vertex -42 -11 154
vertex -46 -12 158
endloop
endfacet
facet normal 0.33 -0.89 0.31
outer loop
vertex -46 -12 158
vertex -42 -11 154
vertex -38 -9 156
endloop
endfacet
facet normal -0.33 0.89 0.31
outer loop
vertex -41 19 158
vertex -45 19 154
vertex -49 17 156
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -46 -12 158
vertex -29 -2 158
vertex -41 19 158
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -41 19 158
vertex -58 9 158
vertex -46 -12 158
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -58 9 124
vertex -46 -12 124
vertex -46 -12 158
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -46 -12 158
vertex -58 9 158
vertex -58 9 124
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -41 19 158
vertex -29 -2 158
vertex -29 -2 124
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -41 19 124
vertex -41 19 158
vertex -29 -2 124
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -29 -2 124
vertex -46 -12 124
vertex -58 9 124
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -29 -2 124
vertex -58 9 124
vertex -41 19 124
endloop
endfacet
facet normal -0.5 0.86 -0.12
outer loop
vertex -41 19 124
vertex -58 9 124
vertex -52 15 140
endloop
endfacet
facet normal -0.5 0.86 -0.12
outer loop
vertex -52 15 140
vertex -49 17 140
vertex -41 19 124
endloop
endfacet
facet normal 0.5 -0.86 -0.12
outer loop
vertex -46 -12 124
vertex -29 -2 124
vertex -35 -7 140
endloop
endfacet
facet normal 0.5 -0.86 -0.12
outer loop
vertex -35 -7 140
vertex -38 -9 140
vertex -46 -12 124
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -58 9 124
vertex -58 9 158
vertex -58 12 150
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -58 12 146
vertex -58 9 124
vertex -58 12 150
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -44 20 150
vertex -41 19 158
vertex -41 19 124
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -41 19 124
vertex -44 20 146
vertex -44 20 150
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -30 -4 146
vertex -29 -2 124
vertex -29 -2 158
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -29 -2 158
vertex -30 -4 150
vertex -30 -4 146
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -44 -12 150
vertex -46 -12 158
vertex -46 -12 124
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -44 -12 150
vertex -46 -12 124
vertex -44 -12 146
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -31 -5 142
vertex -30 -4 146
vertex -38 -9 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -38 -9 156
vertex -31 -5 154
vertex -35 -7 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -44 -12 146
vertex -42 -11 142
vertex -38 -9 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -38 -9 156
vertex -42 -11 142
vertex -38 -9 140
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -38 -9 156
vertex -35 -7 140
vertex -31 -5 142
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -38 -9 156
vertex -44 -12 150
vertex -44 -12 146
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -38 -9 140
vertex -35 -7 140
vertex -38 -9 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -30 -4 150
vertex -31 -5 154
vertex -38 -9 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -38 -9 156
vertex -30 -4 146
vertex -30 -4 150
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -42 -11 154
vertex -44 -12 150
vertex -38 -9 156
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -29 -2 158
vertex -46 -12 158
vertex -38 -9 156
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -38 -9 156
vertex -35 -7 156
vertex -29 -2 158
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -58 12 146
vertex -58 12 150
vertex -49 17 156
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -49 17 156
vertex -56 13 142
vertex -58 12 146
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -49 17 156
vertex -52 15 140
vertex -56 13 142
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -49 17 156
vertex -44 20 150
vertex -44 20 146
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -49 17 156
vertex -45 19 142
vertex -49 17 140
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -49 17 140
vertex -52 15 140
vertex -49 17 156
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -45 19 154
vertex -44 20 150
vertex -49 17 156
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -49 17 156
vertex -44 20 146
vertex -45 19 142
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -49 17 156
vertex -58 12 150
vertex -56 13 154
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -56 13 154
vertex -52 15 156
vertex -49 17 156
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -49 17 156
vertex -58 9 158
vertex -41 19 158
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -49 17 156
vertex -52 15 156
vertex -58 9 158
endloop
endfacet
facet normal -0.93 -0.36 -0.08
outer loop
vertex 18 14 142
vertex 17 15 146
vertex 17 18 124
endloop
endfacet
facet normal 0.66 0.74 0.16
outer loop
vertex 41 29 150
vertex 38 30 158
vertex 42 28 154
endloop
endfacet
facet normal -0.89 -0.33 0.31
outer loop
vertex 18 14 154
vertex 20 10 156
vertex 17 18 158
endloop
endfacet
facet normal 0.73 0.6 0.31
outer loop
vertex 42 28 154
vertex 38 30 158
vertex 44 24 156
endloop
endfacet
facet normal 0.78 0.62 -0.08
outer loop
vertex 42 28 142
vertex 38 30 124
vertex 41 29 146
endloop
endfacet
facet normal 0.84 0.54 -0.1
outer loop
vertex 42 28 142
vertex 44 24 140
vertex 38 30 124
endloop
endfacet
facet normal -0.97 -0.2 0.16
outer loop
vertex 17 15 150
vertex 18 14 154
vertex 17 18 158
endloop
endfacet
facet normal 0.89 0.33 0.31
outer loop
vertex 48 17 154
vertex 46 21 156
vertex 48 13 158
endloop
endfacet
facet normal 0.97 0.2 0.16
outer loop
vertex 48 13 158
vertex 49 15 150
vertex 48 17 154
endloop
endfacet
facet normal -0.73 -0.6 0.31
outer loop
vertex 22 7 156
vertex 24 3 154
vertex 27 1 158
endloop
endfacet
facet normal -0.66 -0.74 0.16
outer loop
vertex 27 1 158
vertex 24 3 154
vertex 25 1 150
endloop
endfacet
facet normal -0.78 -0.62 -0.08
outer loop
vertex 27 1 124
vertex 25 1 146
vertex 24 3 142
endloop
endfacet
facet normal -0.84 -0.54 -0.1
outer loop
vertex 24 3 142
vertex 22 7 140
vertex 27 1 124
endloop
endfacet
facet normal -0.89 -0.45 -0.1
outer loop
vertex 20 10 140
vertex 18 14 142
vertex 17 18 124
endloop
endfacet
facet normal 0.89 0.45 -0.1
outer loop
vertex 46 21 140
vertex 48 17 142
vertex 48 13 124
endloop
endfacet
facet normal 0.93 0.36 -0.08
outer loop
vertex 48 13 124
vertex 48 17 142
vertex 49 15 146
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 38 30 158
vertex 38 30 124
vertex 17 18 124
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 17 18 124
vertex 17 18 158
vertex 38 30 158
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 17 18 158
vertex 27 1 158
vertex 38 30 158
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 38 30 158
vertex 27 1 158
vertex 48 13 158
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 48 13 158
vertex 27 1 158
vertex 48 13 124
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 48 13 124
vertex 27 1 158
vertex 27 1 124
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 17 18 124
vertex 38 30 124
vertex 48 13 124
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 48 13 124
vertex 27 1 124
vertex 17 18 124
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 38 30 124
vertex 38 30 158
vertex 41 29 150
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 41 29 146
vertex 38 30 124
vertex 41 29 150
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 44 24 156
vertex 38 30 158
vertex 48 13 158
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 48 13 158
vertex 46 21 156
vertex 44 24 156
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 17 15 150
vertex 17 18 158
vertex 17 18 124
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 17 18 124
vertex 17 15 146
vertex 17 15 150
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex 22 7 156
vertex 27 1 158
vertex 17 18 158
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex 17 18 158
vertex 20 10 156
vertex 22 7 156
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 27 1 124
vertex 27 1 158
vertex 25 1 150
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 25 1 150
vertex 25 1 146
vertex 27 1 124
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 140
vertex 24 3 142
vertex 25 1 146
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 17 15 146
vertex 18 14 142
vertex 20 10 140
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 156
vertex 18 14 154
vertex 20 10 140
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 140
vertex 17 15 150
vertex 17 15 146
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 18 14 154
vertex 17 15 150
vertex 20 10 140
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 140
vertex 22 7 156
vertex 20 10 156
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 25 1 146
vertex 25 1 150
vertex 20 10 140
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 24 3 154
vertex 22 7 156
vertex 20 10 140
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 140
vertex 25 1 150
vertex 24 3 154
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 22 7 140
vertex 24 3 142
vertex 20 10 140
endloop
endfacet
facet normal -0.86 -0.5 -0.12
outer loop
vertex 17 18 124
vertex 27 1 124
vertex 20 10 140
endloop
endfacet
facet normal -0.86 -0.5 -0.12
outer loop
vertex 27 1 124
vertex 22 7 140
vertex 20 10 140
endloop
endfacet
facet normal 0.86 0.5 -0.12
outer loop
vertex 46 21 140
vertex 48 13 124
vertex 38 30 124
endloop
endfacet
facet normal 0.86 0.5 -0.12
outer loop
vertex 38 30 124
vertex 44 24 140
vertex 46 21 140
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 41 29 146
vertex 41 29 150
vertex 49 15 146
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 146
vertex 41 29 150
vertex 42 28 154
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 146
vertex 42 28 142
vertex 41 29 146
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 42 28 154
vertex 44 24 156
vertex 49 15 146
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 146
vertex 44 24 156
vertex 46 21 156
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 46 21 156
vertex 48 17 154
vertex 49 15 146
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 44 24 140
vertex 42 28 142
vertex 49 15 146
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 146
vertex 48 17 154
vertex 49 15 150
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 146
vertex 46 21 140
vertex 44 24 140
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 48 17 142
vertex 46 21 140
vertex 49 15 146
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 48 13 158
vertex 48 13 124
vertex 49 15 146
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 49 15 146
vertex 49 15 150
vertex 48 13 158
endloop
endfacet
facet normal -0.93 -0.36 -0.08
outer loop
vertex -45 -22 142
vertex -46 -21 146
vertex -45 -18 124
endloop
endfacet
facet normal 0.66 0.74 0.16
outer loop
vertex -22 -7 150
vertex -24 -6 158
vertex -21 -8 154
endloop
endfacet
facet normal -0.89 -0.33 0.31
outer loop
vertex -45 -22 154
vertex -43 -26 156
vertex -45 -18 158
endloop
endfacet
facet normal 0.73 0.6 0.31
outer loop
vertex -21 -8 154
vertex -24 -6 158
vertex -19 -12 156
endloop
endfacet
facet normal 0.78 0.62 -0.08
outer loop
vertex -21 -8 142
vertex -24 -6 124
vertex -22 -7 146
endloop
endfacet
facet normal 0.84 0.54 -0.1
outer loop
vertex -21 -8 142
vertex -19 -12 140
vertex -24 -6 124
endloop
endfacet
facet normal -0.97 -0.2 0.16
outer loop
vertex -46 -21 150
vertex -45 -22 154
vertex -45 -18 158
endloop
endfacet
facet normal 0.89 0.33 0.31
outer loop
vertex -15 -19 154
vertex -17 -15 156
vertex -14 -23 158
endloop
endfacet
facet normal 0.97 0.2 0.16
outer loop
vertex -14 -23 158
vertex -14 -21 150
vertex -15 -19 154
endloop
endfacet
facet normal -0.73 -0.6 0.31
outer loop
vertex -41 -29 156
vertex -39 -33 154
vertex -35 -35 158
endloop
endfacet
facet normal -0.66 -0.74 0.16
outer loop
vertex -35 -35 158
vertex -39 -33 154
vertex -38 -35 150
endloop
endfacet
facet normal -0.78 -0.62 -0.08
outer loop
vertex -35 -35 124
vertex -38 -35 146
vertex -39 -33 142
endloop
endfacet
facet normal -0.84 -0.54 -0.1
outer loop
vertex -39 -33 142
vertex -41 -29 140
vertex -35 -35 124
endloop
endfacet
facet normal -0.89 -0.45 -0.1
outer loop
vertex -43 -26 140
vertex -45 -22 142
vertex -45 -18 124
endloop
endfacet
facet normal 0.89 0.45 -0.1
outer loop
vertex -17 -15 140
vertex -15 -19 142
vertex -14 -23 124
endloop
endfacet
facet normal 0.93 0.36 -0.08
outer loop
vertex -14 -23 124
vertex -15 -19 142
vertex -14 -21 146
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -24 -6 158
vertex -24 -6 124
vertex -45 -18 124
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -45 -18 124
vertex -45 -18 158
vertex -24 -6 158
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -45 -18 158
vertex -35 -35 158
vertex -24 -6 158
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -24 -6 158
vertex -35 -35 158
vertex -14 -23 158
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -14 -23 158
vertex -35 -35 158
vertex -14 -23 124
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -14 -23 124
vertex -35 -35 158
vertex -35 -35 124
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -45 -18 124
vertex -24 -6 124
vertex -14 -23 124
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -14 -23 124
vertex -35 -35 124
vertex -45 -18 124
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -24 -6 124
vertex -24 -6 158
vertex -22 -7 150
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -22 -7 146
vertex -24 -6 124
vertex -22 -7 150
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex -19 -12 156
vertex -24 -6 158
vertex -14 -23 158
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex -14 -23 158
vertex -17 -15 156
vertex -19 -12 156
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -46 -21 150
vertex -45 -18 158
vertex -45 -18 124
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -45 -18 124
vertex -46 -21 146
vertex -46 -21 150
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -41 -29 156
vertex -35 -35 158
vertex -45 -18 158
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -45 -18 158
vertex -43 -26 156
vertex -41 -29 156
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -35 -35 124
vertex -35 -35 158
vertex -38 -35 150
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -38 -35 150
vertex -38 -35 146
vertex -35 -35 124
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 140
vertex -39 -33 142
vertex -38 -35 146
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -46 -21 146
vertex -45 -22 142
vertex -43 -26 140
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 156
vertex -45 -22 154
vertex -43 -26 140
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 140
vertex -46 -21 150
vertex -46 -21 146
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -45 -22 154
vertex -46 -21 150
vertex -43 -26 140
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 140
vertex -41 -29 156
vertex -43 -26 156
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -38 -35 146
vertex -38 -35 150
vertex -43 -26 140
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -39 -33 154
vertex -41 -29 156
vertex -43 -26 140
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 140
vertex -38 -35 150
vertex -39 -33 154
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -41 -29 140
vertex -39 -33 142
vertex -43 -26 140
endloop
endfacet
facet normal -0.86 -0.5 -0.12
outer loop
vertex -45 -18 124
vertex -35 -35 124
vertex -43 -26 140
endloop
endfacet
facet normal -0.86 -0.5 -0.12
outer loop
vertex -35 -35 124
vertex -41 -29 140
vertex -43 -26 140
endloop
endfacet
facet normal 0.86 0.5 -0.12
outer loop
vertex -17 -15 140
vertex -14 -23 124
vertex -24 -6 124
endloop
endfacet
facet normal 0.86 0.5 -0.12
outer loop
vertex -24 -6 124
vertex -19 -12 140
vertex -17 -15 140
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -22 -7 146
vertex -22 -7 150
vertex -14 -21 146
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 146
vertex -22 -7 150
vertex -21 -8 154
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 146
vertex -21 -8 142
vertex -22 -7 146
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -21 -8 154
vertex -19 -12 156
vertex -14 -21 146
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 146
vertex -19 -12 156
vertex -17 -15 156
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -17 -15 156
vertex -15 -19 154
vertex -14 -21 146
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -19 -12 140
vertex -21 -8 142
vertex -14 -21 146
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 146
vertex -15 -19 154
vertex -14 -21 150
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 146
vertex -17 -15 140
vertex -19 -12 140
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -15 -19 142
vertex -17 -15 140
vertex -14 -21 146
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -14 -23 158
vertex -14 -23 124
vertex -14 -21 146
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -14 -21 146
vertex -14 -21 150
vertex -14 -23 158
endloop
endfacet
facet normal -0.55 -0.45 -0.7
outer loop
vertex 27 -6 80
vertex 21 4 78
vertex 29 -5 78
endloop
endfacet
facet normal 0.67 0.25 -0.7
outer loop
vertex 49 20 78
vertex 55 10 80
vertex 53 9 78
endloop
endfacet
facet normal -0.5 0.87 -0.03
outer loop
vertex 43 30 82
vertex 15 14 82
vertex 14 16 148
endloop
endfacet
facet normal -0.5 0.87 -0.03
outer loop
vertex 14 16 148
vertex 42 32 148
vertex 43 30 82
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 17 11 78
vertex 15 14 82
vertex 45 27 78
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 15 14 82
vertex 43 30 82
vertex 45 27 78
endloop
endfacet
facet normal 0.48 -0.84 0.26
outer loop
vertex 23 0 152
vertex 27 -6 122
vertex 51 16 152
endloop
endfacet
facet normal 0.48 -0.84 0.26
outer loop
vertex 51 16 152
vertex 27 -6 122
vertex 55 10 122
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 21 4 156
vertex 51 16 152
vertex 49 20 156
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 23 0 152
vertex 51 16 152
vertex 21 4 156
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 14 16 148
vertex 15 14 82
vertex 15 14 152
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 15 14 152
vertex 21 4 78
vertex 27 -6 80
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 23 0 152
vertex 21 4 156
vertex 15 14 152
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 15 14 152
vertex 15 14 82
vertex 17 11 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 17 11 78
vertex 21 4 78
vertex 15 14 152
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 27 -6 80
vertex 27 -6 122
vertex 15 14 152
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 15 14 152
vertex 27 -6 122
vertex 23 0 152
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 15 14 152
vertex 21 4 156
vertex 17 11 156
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 45 27 156
vertex 21 4 156
vertex 49 20 156
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 17 11 156
vertex 21 4 156
vertex 45 27 156
endloop
endfacet
facet normal -0.45 0.77 0.45
outer loop
vertex 43 30 152
vertex 42 32 148
vertex 14 16 148
endloop
endfacet
facet normal -0.45 0.77 0.45
outer loop
vertex 14 16 148
vertex 15 14 152
vertex 43 30 152
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 43 30 152
vertex 51 16 152
vertex 55 10 122
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 43 30 152
vertex 43 30 82
vertex 42 32 148
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 43 30 152
vertex 55 10 80
vertex 49 20 78
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 20 78
vertex 45 27 78
vertex 43 30 152
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 55 10 122
vertex 55 10 80
vertex 43 30 152
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 43 30 152
vertex 45 27 78
vertex 43 30 82
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 20 156
vertex 51 16 152
vertex 43 30 152
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 43 30 152
vertex 45 27 156
vertex 49 20 156
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 17 11 156
vertex 45 27 156
vertex 43 30 152
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 43 30 152
vertex 15 14 152
vertex 17 11 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 53 9 78
vertex 27 -6 122
vertex 27 -6 80
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 53 9 78
vertex 55 10 80
vertex 55 10 122
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 55 10 122
vertex 27 -6 122
vertex 53 9 78
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 27 -6 80
vertex 29 -5 78
vertex 53 9 78
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 53 9 78
vertex 21 4 78
vertex 17 11 78
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 53 9 78
vertex 45 27 78
vertex 49 20 78
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 53 9 78
vertex 29 -5 78
vertex 21 4 78
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 17 11 78
vertex 45 27 78
vertex 53 9 78
endloop
endfacet
facet normal -0.55 -0.45 -0.7
outer loop
vertex -36 -42 80
vertex -42 -32 78
vertex -34 -41 78
endloop
endfacet
facet normal 0.67 0.25 -0.7
outer loop
vertex -14 -16 78
vertex -8 -26 80
vertex -10 -27 78
endloop
endfacet
facet normal -0.5 0.87 -0.03
outer loop
vertex -20 -6 82
vertex -48 -22 82
vertex -49 -20 148
endloop
endfacet
facet normal -0.5 0.87 -0.03
outer loop
vertex -49 -20 148
vertex -21 -4 148
vertex -20 -6 82
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex -46 -25 78
vertex -48 -22 82
vertex -18 -9 78
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex -48 -22 82
vertex -20 -6 82
vertex -18 -9 78
endloop
endfacet
facet normal 0.48 -0.84 0.26
outer loop
vertex -40 -36 152
vertex -36 -42 122
vertex -12 -20 152
endloop
endfacet
facet normal 0.48 -0.84 0.26
outer loop
vertex -12 -20 152
vertex -36 -42 122
vertex -8 -26 122
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -42 -32 156
vertex -12 -20 152
vertex -14 -16 156
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -40 -36 152
vertex -12 -20 152
vertex -42 -32 156
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -49 -20 148
vertex -48 -22 82
vertex -48 -22 152
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -48 -22 152
vertex -42 -32 78
vertex -36 -42 80
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -40 -36 152
vertex -42 -32 156
vertex -48 -22 152
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -48 -22 152
vertex -48 -22 82
vertex -46 -25 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -46 -25 78
vertex -42 -32 78
vertex -48 -22 152
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -36 -42 80
vertex -36 -42 122
vertex -48 -22 152
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -48 -22 152
vertex -36 -42 122
vertex -40 -36 152
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -48 -22 152
vertex -42 -32 156
vertex -46 -25 156
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -18 -9 156
vertex -42 -32 156
vertex -14 -16 156
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -46 -25 156
vertex -42 -32 156
vertex -18 -9 156
endloop
endfacet
facet normal -0.45 0.77 0.45
outer loop
vertex -20 -6 152
vertex -21 -4 148
vertex -49 -20 148
endloop
endfacet
facet normal -0.45 0.77 0.45
outer loop
vertex -49 -20 148
vertex -48 -22 152
vertex -20 -6 152
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -20 -6 152
vertex -12 -20 152
vertex -8 -26 122
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -20 -6 152
vertex -20 -6 82
vertex -21 -4 148
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -20 -6 152
vertex -8 -26 80
vertex -14 -16 78
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -16 78
vertex -18 -9 78
vertex -20 -6 152
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -8 -26 122
vertex -8 -26 80
vertex -20 -6 152
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -20 -6 152
vertex -18 -9 78
vertex -20 -6 82
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -16 156
vertex -12 -20 152
vertex -20 -6 152
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -20 -6 152
vertex -18 -9 156
vertex -14 -16 156
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -46 -25 156
vertex -18 -9 156
vertex -20 -6 152
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -20 -6 152
vertex -48 -22 152
vertex -46 -25 156
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -10 -27 78
vertex -36 -42 122
vertex -36 -42 80
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -10 -27 78
vertex -8 -26 80
vertex -8 -26 122
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -8 -26 122
vertex -36 -42 122
vertex -10 -27 78
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -36 -42 80
vertex -34 -41 78
vertex -10 -27 78
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -10 -27 78
vertex -42 -32 78
vertex -46 -25 78
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -10 -27 78
vertex -18 -9 78
vertex -14 -16 78
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -10 -27 78
vertex -34 -41 78
vertex -42 -32 78
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -46 -25 78
vertex -18 -9 78
vertex -10 -27 78
endloop
endfacet
facet normal 0.26 0.97 -0.04
outer loop
vertex 42 32 60
vertex 43 30 20
vertex 39 33 60
endloop
endfacet
facet normal 0.44 -0.9 -0.07
outer loop
vertex 25 -3 54
vertex 24 -1 24
vertex 27 -2 52
endloop
endfacet
facet normal -0.26 -0.96 0.06
outer loop
vertex 25 -3 54
vertex 27 -2 76
vertex 24 -1 76
endloop
endfacet
facet normal -0.97 0.26 -0.04
outer loop
vertex 15 19 60
vertex 15 14 20
vertex 14 16 60
endloop
endfacet
facet normal 0.56 -0.83 -0.07
outer loop
vertex 52 15 24
vertex 53 13 54
vertex 51 12 52
endloop
endfacet
facet normal 0.96 -0.26 0.06
outer loop
vertex 51 12 76
vertex 53 13 54
vertex 52 15 76
endloop
endfacet
facet normal -0.5 0.86 -0.1
outer loop
vertex 43 30 20
vertex 15 14 20
vertex 39 33 60
endloop
endfacet
facet normal -0.5 0.86 -0.1
outer loop
vertex 39 33 60
vertex 15 14 20
vertex 15 19 60
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 15 19 60
vertex 15 19 76
vertex 39 33 60
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 39 33 60
vertex 15 19 76
vertex 39 33 76
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 17 11 16
vertex 15 14 20
vertex 45 27 16
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 45 27 16
vertex 15 14 20
vertex 43 30 20
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 21 4 16
vertex 45 27 16
vertex 49 20 16
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 17 11 16
vertex 45 27 16
vertex 21 4 16
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 42 32 76
vertex 39 33 60
vertex 39 33 76
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 42 32 60
vertex 39 33 60
vertex 42 32 76
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 14 16 60
vertex 15 19 76
vertex 15 19 60
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 14 16 60
vertex 14 16 76
vertex 15 19 76
endloop
endfacet
facet normal 0.5 -0.86 -0.07
outer loop
vertex 51 12 52
vertex 24 -1 24
vertex 52 15 24
endloop
endfacet
facet normal 0.5 -0.86 -0.07
outer loop
vertex 51 12 52
vertex 27 -2 52
vertex 24 -1 24
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 39 33 76
vertex 15 19 76
vertex 51 12 76
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 51 12 76
vertex 24 -1 76
vertex 27 -2 76
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 52 15 76
vertex 42 32 76
vertex 51 12 76
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 15 19 76
vertex 14 16 76
vertex 51 12 76
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 51 12 76
vertex 42 32 76
vertex 39 33 76
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 14 16 76
vertex 24 -1 76
vertex 51 12 76
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 25 -3 54
vertex 27 -2 52
vertex 51 12 76
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 51 12 76
vertex 27 -2 76
vertex 25 -3 54
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 27 -2 52
vertex 51 12 52
vertex 51 12 76
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 51 12 76
vertex 51 12 52
vertex 53 13 54
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 51 16 20
vertex 43 30 20
vertex 42 32 60
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 51 16 20
vertex 53 13 54
vertex 52 15 24
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 51 16 20
vertex 45 27 16
vertex 43 30 20
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 42 32 60
vertex 42 32 76
vertex 51 16 20
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 20 16
vertex 45 27 16
vertex 51 16 20
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 51 16 20
vertex 42 32 76
vertex 52 15 76
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 52 15 76
vertex 53 13 54
vertex 51 16 20
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 23 0 20
vertex 24 -1 24
vertex 25 -3 54
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 23 0 20
vertex 15 14 20
vertex 17 11 16
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 25 -3 54
vertex 24 -1 76
vertex 23 0 20
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 23 0 20
vertex 14 16 60
vertex 15 14 20
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 17 11 16
vertex 21 4 16
vertex 23 0 20
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 23 0 20
vertex 24 -1 76
vertex 14 16 76
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 14 16 76
vertex 14 16 60
vertex 23 0 20
endloop
endfacet
facet normal 0.45 -0.77 -0.45
outer loop
vertex 52 15 24
vertex 24 -1 24
vertex 23 0 20
endloop
endfacet
facet normal 0.45 -0.77 -0.45
outer loop
vertex 23 0 20
vertex 51 16 20
vertex 52 15 24
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex 23 0 20
vertex 21 4 16
vertex 49 20 16
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex 49 20 16
vertex 51 16 20
vertex 23 0 20
endloop
endfacet
facet normal 0.44 -0.9 -0.07
outer loop
vertex -38 -39 54
vertex -39 -37 24
vertex -36 -38 52
endloop
endfacet
facet normal -0.97 0.26 -0.04
outer loop
vertex -48 -22 20
vertex -49 -20 60
vertex -48 -17 60
endloop
endfacet
facet normal 0.26 0.97 -0.04
outer loop
vertex -21 -4 60
vertex -20 -6 20
vertex -24 -3 60
endloop
endfacet
facet normal -0.26 -0.96 0.06
outer loop
vertex -38 -39 54
vertex -36 -38 76
vertex -39 -37 76
endloop
endfacet
facet normal 0.56 -0.83 -0.07
outer loop
vertex -11 -21 24
vertex -10 -23 54
vertex -12 -24 52
endloop
endfacet
facet normal 0.96 -0.26 0.06
outer loop
vertex -12 -24 76
vertex -10 -23 54
vertex -11 -21 76
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -48 -17 60
vertex -48 -17 76
vertex -24 -3 60
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -24 -3 60
vertex -48 -17 76
vertex -24 -3 76
endloop
endfacet
facet normal -0.5 0.86 -0.1
outer loop
vertex -24 -3 60
vertex -48 -22 20
vertex -48 -17 60
endloop
endfacet
facet normal -0.5 0.86 -0.1
outer loop
vertex -20 -6 20
vertex -48 -22 20
vertex -24 -3 60
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -49 -20 76
vertex -48 -17 76
vertex -48 -17 60
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -48 -17 60
vertex -49 -20 60
vertex -49 -20 76
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -21 -4 76
vertex -24 -3 60
vertex -24 -3 76
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -21 -4 60
vertex -24 -3 60
vertex -21 -4 76
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex -46 -25 16
vertex -48 -22 20
vertex -18 -9 16
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex -18 -9 16
vertex -48 -22 20
vertex -20 -6 20
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -14 -16 16
vertex -42 -32 16
vertex -46 -25 16
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -46 -25 16
vertex -18 -9 16
vertex -14 -16 16
endloop
endfacet
facet normal 0.5 -0.86 -0.07
outer loop
vertex -12 -24 52
vertex -39 -37 24
vertex -11 -21 24
endloop
endfacet
facet normal 0.5 -0.86 -0.07
outer loop
vertex -12 -24 52
vertex -36 -38 52
vertex -39 -37 24
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -24 -3 76
vertex -48 -17 76
vertex -12 -24 76
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -49 -20 76
vertex -39 -37 76
vertex -12 -24 76
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -48 -17 76
vertex -49 -20 76
vertex -12 -24 76
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -11 -21 76
vertex -21 -4 76
vertex -12 -24 76
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -12 -24 76
vertex -21 -4 76
vertex -24 -3 76
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -12 -24 76
vertex -39 -37 76
vertex -36 -38 76
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -38 -39 54
vertex -36 -38 52
vertex -12 -24 76
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -12 -24 76
vertex -36 -38 76
vertex -38 -39 54
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -36 -38 52
vertex -12 -24 52
vertex -12 -24 76
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -12 -24 76
vertex -12 -24 52
vertex -10 -23 54
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -46 -25 16
vertex -42 -32 16
vertex -40 -36 20
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -40 -36 20
vertex -39 -37 24
vertex -38 -39 54
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -40 -36 20
vertex -48 -22 20
vertex -46 -25 16
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -49 -20 60
vertex -48 -22 20
vertex -40 -36 20
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -40 -36 20
vertex -49 -20 76
vertex -49 -20 60
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -40 -36 20
vertex -39 -37 76
vertex -49 -20 76
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -38 -39 54
vertex -39 -37 76
vertex -40 -36 20
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -12 -20 20
vertex -14 -16 16
vertex -18 -9 16
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -12 -20 20
vertex -20 -6 20
vertex -21 -4 60
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -12 -20 20
vertex -10 -23 54
vertex -11 -21 24
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -21 -4 60
vertex -21 -4 76
vertex -12 -20 20
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -12 -20 20
vertex -21 -4 76
vertex -11 -21 76
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -11 -21 76
vertex -10 -23 54
vertex -12 -20 20
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -12 -20 20
vertex -18 -9 16
vertex -20 -6 20
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex -42 -32 16
vertex -14 -16 16
vertex -12 -20 20
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex -12 -20 20
vertex -40 -36 20
vertex -42 -32 16
endloop
endfacet
facet normal 0.45 -0.77 -0.45
outer loop
vertex -11 -21 24
vertex -39 -37 24
vertex -12 -20 20
endloop
endfacet
facet normal 0.45 -0.77 -0.45
outer loop
vertex -39 -37 24
vertex -40 -36 20
vertex -12 -20 20
endloop
endfacet
facet normal -0.93 -0.36 -0.08
outer loop
vertex 18 14 80
vertex 17 15 84
vertex 17 18 62
endloop
endfacet
facet normal 0.66 0.74 0.16
outer loop
vertex 41 29 88
vertex 38 30 96
vertex 42 28 92
endloop
endfacet
facet normal -0.89 -0.33 0.31
outer loop
vertex 18 14 92
vertex 20 10 94
vertex 17 18 96
endloop
endfacet
facet normal 0.73 0.6 0.31
outer loop
vertex 42 28 92
vertex 38 30 96
vertex 44 24 94
endloop
endfacet
facet normal 0.78 0.62 -0.08
outer loop
vertex 42 28 80
vertex 38 30 62
vertex 41 29 84
endloop
endfacet
facet normal 0.84 0.54 -0.1
outer loop
vertex 42 28 80
vertex 44 24 78
vertex 38 30 62
endloop
endfacet
facet normal -0.97 -0.2 0.16
outer loop
vertex 17 15 88
vertex 18 14 92
vertex 17 18 96
endloop
endfacet
facet normal 0.89 0.33 0.31
outer loop
vertex 48 17 92
vertex 46 21 94
vertex 48 13 96
endloop
endfacet
facet normal 0.97 0.2 0.16
outer loop
vertex 48 13 96
vertex 49 15 88
vertex 48 17 92
endloop
endfacet
facet normal -0.73 -0.6 0.31
outer loop
vertex 22 7 94
vertex 24 3 92
vertex 27 1 96
endloop
endfacet
facet normal -0.66 -0.74 0.16
outer loop
vertex 27 1 96
vertex 24 3 92
vertex 25 1 88
endloop
endfacet
facet normal -0.78 -0.62 -0.08
outer loop
vertex 27 1 62
vertex 25 1 84
vertex 24 3 80
endloop
endfacet
facet normal -0.84 -0.54 -0.1
outer loop
vertex 24 3 80
vertex 22 7 78
vertex 27 1 62
endloop
endfacet
facet normal -0.89 -0.45 -0.1
outer loop
vertex 20 10 78
vertex 18 14 80
vertex 17 18 62
endloop
endfacet
facet normal 0.89 0.45 -0.1
outer loop
vertex 46 21 78
vertex 48 17 80
vertex 48 13 62
endloop
endfacet
facet normal 0.93 0.36 -0.08
outer loop
vertex 48 13 62
vertex 48 17 80
vertex 49 15 84
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 38 30 96
vertex 38 30 62
vertex 17 18 62
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 17 18 62
vertex 17 18 96
vertex 38 30 96
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 17 18 96
vertex 27 1 96
vertex 38 30 96
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 38 30 96
vertex 27 1 96
vertex 48 13 96
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 48 13 96
vertex 27 1 96
vertex 48 13 62
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 48 13 62
vertex 27 1 96
vertex 27 1 62
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 17 18 62
vertex 38 30 62
vertex 48 13 62
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 48 13 62
vertex 27 1 62
vertex 17 18 62
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 38 30 62
vertex 38 30 96
vertex 41 29 88
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 41 29 84
vertex 38 30 62
vertex 41 29 88
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 44 24 94
vertex 38 30 96
vertex 48 13 96
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 48 13 96
vertex 46 21 94
vertex 44 24 94
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 17 15 88
vertex 17 18 96
vertex 17 18 62
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 17 18 62
vertex 17 15 84
vertex 17 15 88
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex 22 7 94
vertex 27 1 96
vertex 17 18 96
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex 17 18 96
vertex 20 10 94
vertex 22 7 94
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 27 1 62
vertex 27 1 96
vertex 25 1 88
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 25 1 88
vertex 25 1 84
vertex 27 1 62
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 78
vertex 24 3 80
vertex 25 1 84
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 17 15 84
vertex 18 14 80
vertex 20 10 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 94
vertex 18 14 92
vertex 20 10 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 78
vertex 17 15 88
vertex 17 15 84
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 18 14 92
vertex 17 15 88
vertex 20 10 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 78
vertex 22 7 94
vertex 20 10 94
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 25 1 84
vertex 25 1 88
vertex 20 10 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 24 3 92
vertex 22 7 94
vertex 20 10 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 78
vertex 25 1 88
vertex 24 3 92
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 22 7 78
vertex 24 3 80
vertex 20 10 78
endloop
endfacet
facet normal -0.86 -0.5 -0.12
outer loop
vertex 17 18 62
vertex 27 1 62
vertex 20 10 78
endloop
endfacet
facet normal -0.86 -0.5 -0.12
outer loop
vertex 27 1 62
vertex 22 7 78
vertex 20 10 78
endloop
endfacet
facet normal 0.86 0.5 -0.12
outer loop
vertex 46 21 78
vertex 48 13 62
vertex 38 30 62
endloop
endfacet
facet normal 0.86 0.5 -0.12
outer loop
vertex 38 30 62
vertex 44 24 78
vertex 46 21 78
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 41 29 84
vertex 41 29 88
vertex 49 15 84
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 84
vertex 41 29 88
vertex 42 28 92
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 84
vertex 42 28 80
vertex 41 29 84
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 42 28 92
vertex 44 24 94
vertex 49 15 84
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 84
vertex 44 24 94
vertex 46 21 94
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 46 21 94
vertex 48 17 92
vertex 49 15 84
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 44 24 78
vertex 42 28 80
vertex 49 15 84
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 84
vertex 48 17 92
vertex 49 15 88
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 84
vertex 46 21 78
vertex 44 24 78
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 48 17 80
vertex 46 21 78
vertex 49 15 84
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 48 13 96
vertex 48 13 62
vertex 49 15 84
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 49 15 84
vertex 49 15 88
vertex 48 13 96
endloop
endfacet
facet normal -0.93 -0.36 -0.08
outer loop
vertex -45 -22 80
vertex -46 -21 84
vertex -45 -18 62
endloop
endfacet
facet normal 0.66 0.74 0.16
outer loop
vertex -22 -7 88
vertex -24 -6 96
vertex -21 -8 92
endloop
endfacet
facet normal -0.89 -0.33 0.31
outer loop
vertex -45 -22 92
vertex -43 -26 94
vertex -45 -18 96
endloop
endfacet
facet normal 0.73 0.6 0.31
outer loop
vertex -21 -8 92
vertex -24 -6 96
vertex -19 -12 94
endloop
endfacet
facet normal 0.78 0.62 -0.08
outer loop
vertex -21 -8 80
vertex -24 -6 62
vertex -22 -7 84
endloop
endfacet
facet normal 0.84 0.54 -0.1
outer loop
vertex -21 -8 80
vertex -19 -12 78
vertex -24 -6 62
endloop
endfacet
facet normal -0.97 -0.2 0.16
outer loop
vertex -46 -21 88
vertex -45 -22 92
vertex -45 -18 96
endloop
endfacet
facet normal 0.89 0.33 0.31
outer loop
vertex -15 -19 92
vertex -17 -15 94
vertex -14 -23 96
endloop
endfacet
facet normal 0.97 0.2 0.16
outer loop
vertex -14 -23 96
vertex -14 -21 88
vertex -15 -19 92
endloop
endfacet
facet normal -0.73 -0.6 0.31
outer loop
vertex -41 -29 94
vertex -39 -33 92
vertex -35 -35 96
endloop
endfacet
facet normal -0.66 -0.74 0.16
outer loop
vertex -35 -35 96
vertex -39 -33 92
vertex -38 -35 88
endloop
endfacet
facet normal -0.78 -0.62 -0.08
outer loop
vertex -35 -35 62
vertex -38 -35 84
vertex -39 -33 80
endloop
endfacet
facet normal -0.84 -0.54 -0.1
outer loop
vertex -39 -33 80
vertex -41 -29 78
vertex -35 -35 62
endloop
endfacet
facet normal -0.89 -0.45 -0.1
outer loop
vertex -43 -26 78
vertex -45 -22 80
vertex -45 -18 62
endloop
endfacet
facet normal 0.89 0.45 -0.1
outer loop
vertex -17 -15 78
vertex -15 -19 80
vertex -14 -23 62
endloop
endfacet
facet normal 0.93 0.36 -0.08
outer loop
vertex -14 -23 62
vertex -15 -19 80
vertex -14 -21 84
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -24 -6 96
vertex -24 -6 62
vertex -45 -18 62
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -45 -18 62
vertex -45 -18 96
vertex -24 -6 96
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -45 -18 96
vertex -35 -35 96
vertex -24 -6 96
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -24 -6 96
vertex -35 -35 96
vertex -14 -23 96
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -14 -23 96
vertex -35 -35 96
vertex -14 -23 62
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -14 -23 62
vertex -35 -35 96
vertex -35 -35 62
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -45 -18 62
vertex -24 -6 62
vertex -14 -23 62
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -14 -23 62
vertex -35 -35 62
vertex -45 -18 62
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -24 -6 62
vertex -24 -6 96
vertex -22 -7 88
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -22 -7 84
vertex -24 -6 62
vertex -22 -7 88
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex -19 -12 94
vertex -24 -6 96
vertex -14 -23 96
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex -14 -23 96
vertex -17 -15 94
vertex -19 -12 94
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -46 -21 88
vertex -45 -18 96
vertex -45 -18 62
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -45 -18 62
vertex -46 -21 84
vertex -46 -21 88
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -41 -29 94
vertex -35 -35 96
vertex -45 -18 96
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -45 -18 96
vertex -43 -26 94
vertex -41 -29 94
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -35 -35 62
vertex -35 -35 96
vertex -38 -35 88
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -38 -35 88
vertex -38 -35 84
vertex -35 -35 62
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 78
vertex -39 -33 80
vertex -38 -35 84
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -46 -21 84
vertex -45 -22 80
vertex -43 -26 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 94
vertex -45 -22 92
vertex -43 -26 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 78
vertex -46 -21 88
vertex -46 -21 84
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -45 -22 92
vertex -46 -21 88
vertex -43 -26 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 78
vertex -41 -29 94
vertex -43 -26 94
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -38 -35 84
vertex -38 -35 88
vertex -43 -26 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -39 -33 92
vertex -41 -29 94
vertex -43 -26 78
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 78
vertex -38 -35 88
vertex -39 -33 92
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -41 -29 78
vertex -39 -33 80
vertex -43 -26 78
endloop
endfacet
facet normal -0.86 -0.5 -0.12
outer loop
vertex -45 -18 62
vertex -35 -35 62
vertex -43 -26 78
endloop
endfacet
facet normal -0.86 -0.5 -0.12
outer loop
vertex -35 -35 62
vertex -41 -29 78
vertex -43 -26 78
endloop
endfacet
facet normal 0.86 0.5 -0.12
outer loop
vertex -17 -15 78
vertex -14 -23 62
vertex -24 -6 62
endloop
endfacet
facet normal 0.86 0.5 -0.12
outer loop
vertex -24 -6 62
vertex -19 -12 78
vertex -17 -15 78
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -22 -7 84
vertex -22 -7 88
vertex -14 -21 84
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 84
vertex -22 -7 88
vertex -21 -8 92
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 84
vertex -21 -8 80
vertex -22 -7 84
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -21 -8 92
vertex -19 -12 94
vertex -14 -21 84
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 84
vertex -19 -12 94
vertex -17 -15 94
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -17 -15 94
vertex -15 -19 92
vertex -14 -21 84
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -19 -12 78
vertex -21 -8 80
vertex -14 -21 84
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 84
vertex -15 -19 92
vertex -14 -21 88
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 84
vertex -17 -15 78
vertex -19 -12 78
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -15 -19 80
vertex -17 -15 78
vertex -14 -21 84
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -14 -23 96
vertex -14 -23 62
vertex -14 -21 84
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -14 -21 84
vertex -14 -21 88
vertex -14 -23 96
endloop
endfacet
facet normal 0.17 -0.57 -0.8
outer loop
vertex 23 5 34
vertex 48 13 34
vertex 27 1 38
endloop
endfacet
facet normal -0.21 -0.79 -0.58
outer loop
vertex 25 1 38
vertex 23 5 34
vertex 27 1 38
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 26 55 34
vertex 26 55 50
vertex 49 15 34
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 34
vertex 26 55 50
vertex 49 15 50
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 20 57 50
vertex 20 57 34
vertex 3 47 34
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 3 47 34
vertex 3 47 50
vertex 20 57 50
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 26 55 34
vertex 20 57 34
vertex 20 57 50
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 20 57 50
vertex 26 55 50
vertex 26 55 34
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 26 55 34
vertex 49 15 34
vertex 2 41 34
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 3 47 34
vertex 20 57 34
vertex 2 41 34
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 2 41 34
vertex 20 57 34
vertex 26 55 34
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 48 13 34
vertex 23 5 34
vertex 2 41 34
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 2 41 34
vertex 49 15 34
vertex 48 13 34
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 2 41 50
vertex 3 47 50
vertex 3 47 34
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 3 47 34
vertex 2 41 34
vertex 2 41 50
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 23 5 34
vertex 25 1 38
vertex 2 41 50
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 2 41 50
vertex 2 41 34
vertex 23 5 34
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 2 41 50
vertex 25 1 38
vertex 25 1 50
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 48 13 50
vertex 49 15 34
vertex 49 15 50
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 48 13 34
vertex 49 15 34
vertex 48 13 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 49 15 50
vertex 26 55 50
vertex 27 1 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 3 47 50
vertex 2 41 50
vertex 27 1 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 27 1 50
vertex 20 57 50
vertex 3 47 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 26 55 50
vertex 20 57 50
vertex 27 1 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 27 1 50
vertex 48 13 50
vertex 49 15 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 27 1 50
vertex 2 41 50
vertex 25 1 50
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 48 13 34
vertex 48 13 50
vertex 27 1 50
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 27 1 38
vertex 48 13 34
vertex 27 1 50
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 25 1 50
vertex 25 1 38
vertex 27 1 50
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 27 1 50
vertex 25 1 38
vertex 27 1 38
endloop
endfacet
facet normal 0.41 -0.44 -0.8
outer loop
vertex -35 -35 34
vertex -16 -17 34
vertex -14 -23 38
endloop
endfacet
facet normal 0.79 -0.21 -0.58
outer loop
vertex -14 -21 38
vertex -14 -23 38
vertex -16 -17 34
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -59 11 34
vertex -42 21 34
vertex -38 -35 34
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -38 -35 34
vertex -61 5 34
vertex -59 11 34
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -38 -35 34
vertex -16 -17 34
vertex -35 -35 34
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -38 -35 34
vertex -42 21 34
vertex -37 19 34
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -37 19 34
vertex -16 -17 34
vertex -38 -35 34
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -59 11 34
vertex -61 5 34
vertex -61 5 50
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -61 5 50
vertex -59 11 50
vertex -59 11 34
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -42 21 50
vertex -42 21 34
vertex -59 11 34
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -59 11 34
vertex -59 11 50
vertex -42 21 50
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -37 19 34
vertex -42 21 34
vertex -42 21 50
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -42 21 50
vertex -37 19 50
vertex -37 19 34
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 38
vertex -16 -17 34
vertex -37 19 34
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -37 19 34
vertex -37 19 50
vertex -14 -21 38
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 38
vertex -37 19 50
vertex -14 -21 50
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -14 -23 50
vertex -14 -21 38
vertex -14 -21 50
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -14 -23 38
vertex -14 -21 38
vertex -14 -23 50
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -14 -23 50
vertex -35 -35 50
vertex -35 -35 34
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -35 -35 34
vertex -14 -23 38
vertex -14 -23 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -14 -21 50
vertex -37 19 50
vertex -38 -35 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -59 11 50
vertex -61 5 50
vertex -38 -35 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -38 -35 50
vertex -42 21 50
vertex -59 11 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -38 -35 50
vertex -14 -23 50
vertex -14 -21 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -37 19 50
vertex -42 21 50
vertex -38 -35 50
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -35 -35 50
vertex -14 -23 50
vertex -38 -35 50
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -38 -35 50
vertex -38 -35 34
vertex -35 -35 34
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -35 -35 34
vertex -35 -35 50
vertex -38 -35 50
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -61 5 34
vertex -38 -35 34
vertex -38 -35 50
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -38 -35 50
vertex -61 5 50
vertex -61 5 34
endloop
endfacet
facet normal -0.97 -0.2 -0.16
outer loop
vertex 18 14 18
vertex 17 15 22
vertex 17 18 14
endloop
endfacet
facet normal 0.78 0.62 0.08
outer loop
vertex 41 29 26
vertex 38 30 48
vertex 42 28 30
endloop
endfacet
facet normal -0.89 -0.45 0.1
outer loop
vertex 18 14 30
vertex 20 10 32
vertex 17 18 48
endloop
endfacet
facet normal 0.66 0.74 -0.16
outer loop
vertex 42 28 18
vertex 38 30 14
vertex 41 29 22
endloop
endfacet
facet normal 0.73 0.6 -0.31
outer loop
vertex 42 28 18
vertex 44 24 16
vertex 38 30 14
endloop
endfacet
facet normal -0.93 -0.36 0.08
outer loop
vertex 17 15 26
vertex 18 14 30
vertex 17 18 48
endloop
endfacet
facet normal -0.84 -0.54 0.1
outer loop
vertex 22 7 32
vertex 24 3 30
vertex 27 1 48
endloop
endfacet
facet normal -0.78 -0.62 0.08
outer loop
vertex 27 1 48
vertex 24 3 30
vertex 25 1 26
endloop
endfacet
facet normal -0.73 -0.6 -0.31
outer loop
vertex 24 3 18
vertex 22 7 16
vertex 27 1 14
endloop
endfacet
facet normal -0.89 -0.33 -0.31
outer loop
vertex 20 10 16
vertex 18 14 18
vertex 17 18 14
endloop
endfacet
facet normal 0.89 0.33 -0.31
outer loop
vertex 46 21 16
vertex 48 17 18
vertex 48 13 14
endloop
endfacet
facet normal 0.97 0.2 -0.16
outer loop
vertex 48 13 14
vertex 48 17 18
vertex 49 15 22
endloop
endfacet
facet normal 0.93 0.36 0.08
outer loop
vertex 48 13 48
vertex 49 15 26
vertex 48 17 30
endloop
endfacet
facet normal 0.89 0.45 0.1
outer loop
vertex 48 17 30
vertex 46 21 32
vertex 48 13 48
endloop
endfacet
facet normal 0.84 0.54 0.1
outer loop
vertex 42 28 30
vertex 38 30 48
vertex 44 24 32
endloop
endfacet
facet normal -0.66 -0.74 -0.16
outer loop
vertex 25 1 22
vertex 24 3 18
vertex 27 1 14
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 38 30 48
vertex 38 30 14
vertex 17 18 14
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 17 18 14
vertex 17 18 48
vertex 38 30 48
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 17 18 48
vertex 27 1 48
vertex 38 30 48
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 38 30 48
vertex 27 1 48
vertex 48 13 48
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 48 13 48
vertex 27 1 48
vertex 48 13 14
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 48 13 14
vertex 27 1 48
vertex 27 1 14
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 17 18 14
vertex 38 30 14
vertex 48 13 14
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 48 13 14
vertex 27 1 14
vertex 17 18 14
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 38 30 14
vertex 38 30 48
vertex 41 29 26
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 41 29 22
vertex 38 30 14
vertex 41 29 26
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 17 15 26
vertex 17 18 48
vertex 17 18 14
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 17 18 14
vertex 17 15 22
vertex 17 15 26
endloop
endfacet
facet normal -0.86 -0.5 0.12
outer loop
vertex 22 7 32
vertex 27 1 48
vertex 17 18 48
endloop
endfacet
facet normal -0.86 -0.5 0.12
outer loop
vertex 17 18 48
vertex 20 10 32
vertex 22 7 32
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex 17 18 14
vertex 27 1 14
vertex 20 10 16
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex 27 1 14
vertex 22 7 16
vertex 20 10 16
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 46 21 16
vertex 48 13 14
vertex 38 30 14
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 38 30 14
vertex 44 24 16
vertex 46 21 16
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 48 13 48
vertex 48 13 14
vertex 49 15 22
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 49 15 22
vertex 49 15 26
vertex 48 13 48
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 41 29 22
vertex 41 29 26
vertex 44 24 32
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 44 24 32
vertex 41 29 26
vertex 42 28 30
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 44 24 32
vertex 42 28 18
vertex 41 29 22
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 44 24 16
vertex 42 28 18
vertex 44 24 32
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 44 24 32
vertex 48 17 30
vertex 49 15 26
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 44 24 32
vertex 46 21 16
vertex 44 24 16
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 49 15 26
vertex 49 15 22
vertex 44 24 32
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 48 17 18
vertex 46 21 16
vertex 44 24 32
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 44 24 32
vertex 49 15 22
vertex 48 17 18
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 46 21 32
vertex 48 17 30
vertex 44 24 32
endloop
endfacet
facet normal 0.86 0.5 0.12
outer loop
vertex 44 24 32
vertex 38 30 48
vertex 48 13 48
endloop
endfacet
facet normal 0.86 0.5 0.12
outer loop
vertex 48 13 48
vertex 46 21 32
vertex 44 24 32
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 27 1 14
vertex 27 1 48
vertex 25 1 22
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 27 1 48
vertex 25 1 26
vertex 25 1 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 18 14 18
vertex 20 10 16
vertex 25 1 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 17 15 22
vertex 18 14 18
vertex 25 1 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 20 10 32
vertex 18 14 30
vertex 25 1 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 25 1 22
vertex 17 15 26
vertex 17 15 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 18 14 30
vertex 17 15 26
vertex 25 1 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 25 1 22
vertex 22 7 32
vertex 20 10 32
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 24 3 30
vertex 22 7 32
vertex 25 1 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 25 1 22
vertex 25 1 26
vertex 24 3 30
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 22 7 16
vertex 24 3 18
vertex 25 1 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 25 1 22
vertex 20 10 16
vertex 22 7 16
endloop
endfacet
facet normal -0.97 -0.2 -0.16
outer loop
vertex -45 -22 18
vertex -46 -21 22
vertex -45 -18 14
endloop
endfacet
facet normal 0.78 0.62 0.08
outer loop
vertex -22 -7 26
vertex -24 -6 48
vertex -21 -8 30
endloop
endfacet
facet normal -0.89 -0.45 0.1
outer loop
vertex -45 -22 30
vertex -43 -26 32
vertex -45 -18 48
endloop
endfacet
facet normal 0.66 0.74 -0.16
outer loop
vertex -21 -8 18
vertex -24 -6 14
vertex -22 -7 22
endloop
endfacet
facet normal 0.73 0.6 -0.31
outer loop
vertex -21 -8 18
vertex -19 -12 16
vertex -24 -6 14
endloop
endfacet
facet normal -0.93 -0.36 0.08
outer loop
vertex -46 -21 26
vertex -45 -22 30
vertex -45 -18 48
endloop
endfacet
facet normal -0.84 -0.54 0.1
outer loop
vertex -41 -29 32
vertex -39 -33 30
vertex -35 -35 48
endloop
endfacet
facet normal -0.78 -0.62 0.08
outer loop
vertex -35 -35 48
vertex -39 -33 30
vertex -38 -35 26
endloop
endfacet
facet normal -0.73 -0.6 -0.31
outer loop
vertex -39 -33 18
vertex -41 -29 16
vertex -35 -35 14
endloop
endfacet
facet normal -0.89 -0.33 -0.31
outer loop
vertex -43 -26 16
vertex -45 -22 18
vertex -45 -18 14
endloop
endfacet
facet normal 0.89 0.33 -0.31
outer loop
vertex -17 -15 16
vertex -15 -19 18
vertex -14 -23 14
endloop
endfacet
facet normal 0.97 0.2 -0.16
outer loop
vertex -14 -23 14
vertex -15 -19 18
vertex -14 -21 22
endloop
endfacet
facet normal 0.93 0.36 0.08
outer loop
vertex -14 -23 48
vertex -14 -21 26
vertex -15 -19 30
endloop
endfacet
facet normal 0.89 0.45 0.1
outer loop
vertex -15 -19 30
vertex -17 -15 32
vertex -14 -23 48
endloop
endfacet
facet normal 0.84 0.54 0.1
outer loop
vertex -21 -8 30
vertex -24 -6 48
vertex -19 -12 32
endloop
endfacet
facet normal -0.66 -0.74 -0.16
outer loop
vertex -38 -35 22
vertex -39 -33 18
vertex -35 -35 14
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -24 -6 48
vertex -24 -6 14
vertex -45 -18 14
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -45 -18 14
vertex -45 -18 48
vertex -24 -6 48
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -45 -18 48
vertex -35 -35 48
vertex -24 -6 48
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -24 -6 48
vertex -35 -35 48
vertex -14 -23 48
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -14 -23 48
vertex -35 -35 48
vertex -14 -23 14
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -14 -23 14
vertex -35 -35 48
vertex -35 -35 14
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -45 -18 14
vertex -24 -6 14
vertex -14 -23 14
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -14 -23 14
vertex -35 -35 14
vertex -45 -18 14
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -24 -6 14
vertex -24 -6 48
vertex -22 -7 26
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -22 -7 22
vertex -24 -6 14
vertex -22 -7 26
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -46 -21 26
vertex -45 -18 48
vertex -45 -18 14
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -45 -18 14
vertex -46 -21 22
vertex -46 -21 26
endloop
endfacet
facet normal -0.86 -0.5 0.12
outer loop
vertex -41 -29 32
vertex -35 -35 48
vertex -45 -18 48
endloop
endfacet
facet normal -0.86 -0.5 0.12
outer loop
vertex -45 -18 48
vertex -43 -26 32
vertex -41 -29 32
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -45 -18 14
vertex -35 -35 14
vertex -43 -26 16
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -35 -35 14
vertex -41 -29 16
vertex -43 -26 16
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex -17 -15 16
vertex -14 -23 14
vertex -24 -6 14
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex -24 -6 14
vertex -19 -12 16
vertex -17 -15 16
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -14 -23 48
vertex -14 -23 14
vertex -14 -21 22
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -14 -21 22
vertex -14 -21 26
vertex -14 -23 48
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -22 -7 22
vertex -22 -7 26
vertex -19 -12 32
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -19 -12 32
vertex -22 -7 26
vertex -21 -8 30
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -19 -12 32
vertex -21 -8 18
vertex -22 -7 22
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -19 -12 16
vertex -21 -8 18
vertex -19 -12 32
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -19 -12 32
vertex -15 -19 30
vertex -14 -21 26
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -19 -12 32
vertex -17 -15 16
vertex -19 -12 16
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -14 -21 26
vertex -14 -21 22
vertex -19 -12 32
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -15 -19 18
vertex -17 -15 16
vertex -19 -12 32
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -19 -12 32
vertex -14 -21 22
vertex -15 -19 18
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -17 -15 32
vertex -15 -19 30
vertex -19 -12 32
endloop
endfacet
facet normal 0.86 0.5 0.12
outer loop
vertex -19 -12 32
vertex -24 -6 48
vertex -14 -23 48
endloop
endfacet
facet normal 0.86 0.5 0.12
outer loop
vertex -14 -23 48
vertex -17 -15 32
vertex -19 -12 32
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -35 -35 14
vertex -35 -35 48
vertex -38 -35 22
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -35 -35 48
vertex -38 -35 26
vertex -38 -35 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -45 -22 18
vertex -43 -26 16
vertex -38 -35 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -46 -21 22
vertex -45 -22 18
vertex -38 -35 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -43 -26 32
vertex -45 -22 30
vertex -38 -35 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -38 -35 22
vertex -46 -21 26
vertex -46 -21 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -45 -22 30
vertex -46 -21 26
vertex -38 -35 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -38 -35 22
vertex -41 -29 32
vertex -43 -26 32
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -39 -33 30
vertex -41 -29 32
vertex -38 -35 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -38 -35 22
vertex -38 -35 26
vertex -39 -33 30
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -41 -29 16
vertex -39 -33 18
vertex -38 -35 22
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -38 -35 22
vertex -43 -26 16
vertex -41 -29 16
endloop
endfacet
facet normal -0.74 0.66 -0.16
outer loop
vertex 6 49 18
vertex 4 45 14
vertex 5 48 22
endloop
endfacet
facet normal -0.54 0.84 0.1
outer loop
vertex 4 45 48
vertex 10 51 32
vertex 6 49 30
endloop
endfacet
facet normal -0.6 0.73 -0.31
outer loop
vertex 4 45 14
vertex 6 49 18
vertex 10 51 16
endloop
endfacet
facet normal -0.33 0.89 -0.31
outer loop
vertex 21 55 14
vertex 13 53 16
vertex 17 55 18
endloop
endfacet
facet normal -0.2 0.97 -0.16
outer loop
vertex 17 55 18
vertex 19 56 22
vertex 21 55 14
endloop
endfacet
facet normal -0.62 0.78 0.08
outer loop
vertex 4 45 48
vertex 6 49 30
vertex 5 48 26
endloop
endfacet
facet normal 0.45 -0.89 0.1
outer loop
vertex 20 25 30
vertex 24 27 32
vertex 16 24 48
endloop
endfacet
facet normal 0.74 -0.66 -0.16
outer loop
vertex 33 34 14
vertex 33 32 22
vertex 31 31 18
endloop
endfacet
facet normal 0.2 -0.97 -0.16
outer loop
vertex 19 24 22
vertex 16 24 14
vertex 20 25 18
endloop
endfacet
facet normal 0.33 -0.89 -0.31
outer loop
vertex 16 24 14
vertex 24 27 16
vertex 20 25 18
endloop
endfacet
facet normal -0.45 0.89 0.1
outer loop
vertex 21 55 48
vertex 17 55 30
vertex 13 53 32
endloop
endfacet
facet normal -0.36 0.93 0.08
outer loop
vertex 19 56 26
vertex 17 55 30
vertex 21 55 48
endloop
endfacet
facet normal 0.36 -0.93 0.08
outer loop
vertex 19 24 26
vertex 20 25 30
vertex 16 24 48
endloop
endfacet
facet normal 0.62 -0.78 0.08
outer loop
vertex 33 34 48
vertex 31 31 30
vertex 33 32 26
endloop
endfacet
facet normal 0.54 -0.84 0.1
outer loop
vertex 27 29 32
vertex 31 31 30
vertex 33 34 48
endloop
endfacet
facet normal 0.6 -0.73 -0.31
outer loop
vertex 33 34 14
vertex 31 31 18
vertex 27 29 16
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 33 34 14
vertex 21 55 48
vertex 33 34 48
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 21 55 14
vertex 21 55 48
vertex 33 34 14
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 33 34 48
vertex 21 55 48
vertex 16 24 48
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 16 24 48
vertex 21 55 48
vertex 4 45 48
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 21 55 14
vertex 33 34 14
vertex 16 24 14
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 16 24 14
vertex 4 45 14
vertex 21 55 14
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 16 24 14
vertex 16 24 48
vertex 4 45 48
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 4 45 48
vertex 4 45 14
vertex 16 24 14
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 21 55 14
vertex 4 45 14
vertex 10 51 16
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 10 51 16
vertex 13 53 16
vertex 21 55 14
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 5 48 26
vertex 4 45 14
vertex 4 45 48
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 5 48 22
vertex 4 45 14
vertex 5 48 26
endloop
endfacet
facet normal -0.5 0.86 0.12
outer loop
vertex 4 45 48
vertex 21 55 48
vertex 13 53 32
endloop
endfacet
facet normal -0.5 0.86 0.12
outer loop
vertex 13 53 32
vertex 10 51 32
vertex 4 45 48
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 19 56 26
vertex 6 49 18
vertex 5 48 22
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 53 16
vertex 10 51 16
vertex 19 56 26
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 5 48 22
vertex 5 48 26
vertex 19 56 26
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 19 56 26
vertex 17 55 18
vertex 13 53 16
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 19 56 26
vertex 6 49 30
vertex 10 51 32
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 19 56 26
vertex 10 51 16
vertex 6 49 18
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 19 56 22
vertex 17 55 18
vertex 19 56 26
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 10 51 32
vertex 13 53 32
vertex 19 56 26
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 19 56 26
vertex 5 48 26
vertex 6 49 30
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 19 56 26
vertex 13 53 32
vertex 17 55 30
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 19 56 26
vertex 21 55 48
vertex 21 55 14
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 21 55 14
vertex 19 56 22
vertex 19 56 26
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 16 24 48
vertex 16 24 14
vertex 19 24 26
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 19 24 26
vertex 16 24 14
vertex 19 24 22
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 33 32 26
vertex 33 34 14
vertex 33 34 48
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 33 32 26
vertex 33 32 22
vertex 33 34 14
endloop
endfacet
facet normal 0.5 -0.86 0.12
outer loop
vertex 33 34 48
vertex 16 24 48
vertex 27 29 32
endloop
endfacet
facet normal 0.5 -0.86 0.12
outer loop
vertex 16 24 48
vertex 24 27 32
vertex 27 29 32
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 19 24 22
vertex 20 25 18
vertex 27 29 16
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 27 29 16
vertex 31 31 18
vertex 33 32 22
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 27 29 16
vertex 19 24 26
vertex 19 24 22
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 24 27 32
vertex 20 25 30
vertex 27 29 16
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 33 32 22
vertex 33 32 26
vertex 27 29 16
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 27 29 16
vertex 27 29 32
vertex 24 27 32
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 27 29 16
vertex 20 25 18
vertex 24 27 16
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 20 25 30
vertex 19 24 26
vertex 27 29 16
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 27 29 16
vertex 33 32 26
vertex 31 31 30
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 31 31 30
vertex 27 29 32
vertex 27 29 16
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex 27 29 16
vertex 16 24 14
vertex 33 34 14
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex 27 29 16
vertex 24 27 16
vertex 16 24 14
endloop
endfacet
facet normal -0.74 0.66 -0.16
outer loop
vertex -56 13 18
vertex -58 9 14
vertex -58 12 22
endloop
endfacet
facet normal -0.54 0.84 0.1
outer loop
vertex -58 9 48
vertex -52 15 32
vertex -56 13 30
endloop
endfacet
facet normal -0.6 0.73 -0.31
outer loop
vertex -58 9 14
vertex -56 13 18
vertex -52 15 16
endloop
endfacet
facet normal -0.33 0.89 -0.31
outer loop
vertex -41 19 14
vertex -49 17 16
vertex -45 19 18
endloop
endfacet
facet normal -0.2 0.97 -0.16
outer loop
vertex -45 19 18
vertex -44 20 22
vertex -41 19 14
endloop
endfacet
facet normal -0.62 0.78 0.08
outer loop
vertex -58 9 48
vertex -56 13 30
vertex -58 12 26
endloop
endfacet
facet normal 0.45 -0.89 0.1
outer loop
vertex -42 -11 30
vertex -38 -9 32
vertex -46 -12 48
endloop
endfacet
facet normal 0.74 -0.66 -0.16
outer loop
vertex -29 -2 14
vertex -30 -4 22
vertex -31 -5 18
endloop
endfacet
facet normal 0.2 -0.97 -0.16
outer loop
vertex -44 -12 22
vertex -46 -12 14
vertex -42 -11 18
endloop
endfacet
facet normal 0.33 -0.89 -0.31
outer loop
vertex -46 -12 14
vertex -38 -9 16
vertex -42 -11 18
endloop
endfacet
facet normal -0.45 0.89 0.1
outer loop
vertex -41 19 48
vertex -45 19 30
vertex -49 17 32
endloop
endfacet
facet normal -0.36 0.93 0.08
outer loop
vertex -44 20 26
vertex -45 19 30
vertex -41 19 48
endloop
endfacet
facet normal 0.36 -0.93 0.08
outer loop
vertex -44 -12 26
vertex -42 -11 30
vertex -46 -12 48
endloop
endfacet
facet normal 0.62 -0.78 0.08
outer loop
vertex -29 -2 48
vertex -31 -5 30
vertex -30 -4 26
endloop
endfacet
facet normal 0.54 -0.84 0.1
outer loop
vertex -35 -7 32
vertex -31 -5 30
vertex -29 -2 48
endloop
endfacet
facet normal 0.6 -0.73 -0.31
outer loop
vertex -29 -2 14
vertex -31 -5 18
vertex -35 -7 16
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -29 -2 14
vertex -41 19 48
vertex -29 -2 48
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -41 19 14
vertex -41 19 48
vertex -29 -2 14
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -29 -2 48
vertex -41 19 48
vertex -46 -12 48
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -46 -12 48
vertex -41 19 48
vertex -58 9 48
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -41 19 14
vertex -29 -2 14
vertex -46 -12 14
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -46 -12 14
vertex -58 9 14
vertex -41 19 14
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -46 -12 14
vertex -46 -12 48
vertex -58 9 48
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -58 9 48
vertex -58 9 14
vertex -46 -12 14
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex -41 19 14
vertex -58 9 14
vertex -52 15 16
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex -52 15 16
vertex -49 17 16
vertex -41 19 14
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -58 12 26
vertex -58 9 14
vertex -58 9 48
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -58 12 22
vertex -58 9 14
vertex -58 12 26
endloop
endfacet
facet normal -0.5 0.86 0.12
outer loop
vertex -58 9 48
vertex -41 19 48
vertex -49 17 32
endloop
endfacet
facet normal -0.5 0.86 0.12
outer loop
vertex -49 17 32
vertex -52 15 32
vertex -58 9 48
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -44 20 26
vertex -56 13 18
vertex -58 12 22
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -49 17 16
vertex -52 15 16
vertex -44 20 26
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -58 12 22
vertex -58 12 26
vertex -44 20 26
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -44 20 26
vertex -45 19 18
vertex -49 17 16
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -44 20 26
vertex -56 13 30
vertex -52 15 32
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -44 20 26
vertex -52 15 16
vertex -56 13 18
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -44 20 22
vertex -45 19 18
vertex -44 20 26
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -52 15 32
vertex -49 17 32
vertex -44 20 26
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -44 20 26
vertex -58 12 26
vertex -56 13 30
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -44 20 26
vertex -49 17 32
vertex -45 19 30
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -44 20 26
vertex -41 19 48
vertex -41 19 14
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -41 19 14
vertex -44 20 22
vertex -44 20 26
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -46 -12 48
vertex -46 -12 14
vertex -44 -12 26
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -44 -12 26
vertex -46 -12 14
vertex -44 -12 22
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -30 -4 26
vertex -29 -2 14
vertex -29 -2 48
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -30 -4 26
vertex -30 -4 22
vertex -29 -2 14
endloop
endfacet
facet normal 0.5 -0.86 0.12
outer loop
vertex -29 -2 48
vertex -46 -12 48
vertex -35 -7 32
endloop
endfacet
facet normal 0.5 -0.86 0.12
outer loop
vertex -46 -12 48
vertex -38 -9 32
vertex -35 -7 32
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -44 -12 22
vertex -42 -11 18
vertex -35 -7 16
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -35 -7 16
vertex -31 -5 18
vertex -30 -4 22
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -35 -7 16
vertex -44 -12 26
vertex -44 -12 22
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -38 -9 32
vertex -42 -11 30
vertex -35 -7 16
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -30 -4 22
vertex -30 -4 26
vertex -35 -7 16
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -35 -7 16
vertex -35 -7 32
vertex -38 -9 32
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -35 -7 16
vertex -42 -11 18
vertex -38 -9 16
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -42 -11 30
vertex -44 -12 26
vertex -35 -7 16
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -35 -7 16
vertex -30 -4 26
vertex -31 -5 30
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -31 -5 30
vertex -35 -7 32
vertex -35 -7 16
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex -35 -7 16
vertex -46 -12 14
vertex -29 -2 14
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex -35 -7 16
vertex -38 -9 16
vertex -46 -12 14
endloop
endfacet
facet normal -0.3 0.93 0.21
outer loop
vertex 16 57 32
vertex 18 58 30
vertex 13 62 4
endloop
endfacet
facet normal -0.06 0.98 0.2
outer loop
vertex 19 63 4
vertex 18 58 30
vertex 24 63 4
endloop
endfacet
facet normal -0.2 0.96 0.19
outer loop
vertex 13 62 4
vertex 18 58 30
vertex 19 63 4
endloop
endfacet
facet normal 0.2 -0.97 -0.16
outer loop
vertex 50 -27 4
vertex 46 -28 0
vertex 52 -26 0
endloop
endfacet
facet normal -0.89 -0.18 0.42
outer loop
vertex 4 50 30
vertex -6 39 4
vertex -5 33 4
endloop
endfacet
facet normal -0.82 0.54 0.2
outer loop
vertex 4 50 30
vertex -2 51 4
vertex -4 47 4
endloop
endfacet
facet normal -0.93 0.25 0.26
outer loop
vertex -4 47 4
vertex -6 39 4
vertex 4 50 30
endloop
endfacet
facet normal -0.66 0.73 0.21
outer loop
vertex 5 51 32
vertex 2 56 4
vertex 4 50 30
endloop
endfacet
facet normal -0.73 0.65 0.19
outer loop
vertex 4 50 30
vertex 2 56 4
vertex -2 51 4
endloop
endfacet
facet normal 0.25 0.93 0.26
outer loop
vertex 24 63 4
vertex 18 58 30
vertex 32 61 4
endloop
endfacet
facet normal 0.6 0.68 0.42
outer loop
vertex 36 57 4
vertex 32 61 4
vertex 18 58 30
endloop
endfacet
facet normal 0.81 -0.54 -0.22
outer loop
vertex 64 -15 0
vertex 61 -21 4
vertex 59 -22 0
endloop
endfacet
facet normal 0.46 -0.22 0.86
outer loop
vertex 57 -10 10
vertex 62 -7 8
vertex 33 27 32
endloop
endfacet
facet normal 0.46 -0.23 0.86
outer loop
vertex 61 -17 6
vertex 62 -7 8
vertex 57 -10 10
endloop
endfacet
facet normal 0.74 0.25 0.62
outer loop
vertex 61 14 4
vertex 35 28 30
vertex 64 1 6
endloop
endfacet
facet normal 0.71 0.16 0.69
outer loop
vertex 64 1 6
vertex 35 28 30
vertex 33 27 32
endloop
endfacet
facet normal -0.49 -0.53 0.69
outer loop
vertex 29 -19 6
vertex 22 21 32
vertex 21 20 30
endloop
endfacet
facet normal -0.56 -0.63 0.53
outer loop
vertex 29 -19 6
vertex 27 -18 4
vertex 31 -22 4
endloop
endfacet
facet normal -0.59 -0.51 0.62
outer loop
vertex 21 20 30
vertex 20 -10 4
vertex 29 -19 6
endloop
endfacet
facet normal -0.59 -0.52 0.62
outer loop
vertex 20 -10 4
vertex 27 -18 4
vertex 29 -19 6
endloop
endfacet
facet normal -0.39 -0.92 -0.1
outer loop
vertex 31 -22 0
vertex 41 -26 0
vertex 38 -26 4
endloop
endfacet
facet normal -0.44 -0.9 0
outer loop
vertex 31 -22 4
vertex 31 -22 0
vertex 38 -26 4
endloop
endfacet
facet normal 0.4 -0.26 0.88
outer loop
vertex 54 -14 10
vertex 57 -10 10
vertex 33 27 32
endloop
endfacet
facet normal 0.03 -0.48 0.88
outer loop
vertex 43 -18 10
vertex 47 -18 10
vertex 22 21 32
endloop
endfacet
facet normal -0.04 -0.51 0.86
outer loop
vertex 22 21 32
vertex 38 -21 8
vertex 43 -18 10
endloop
endfacet
facet normal 0.75 0.25 0.62
outer loop
vertex 61 14 4
vertex 64 1 6
vertex 65 4 4
endloop
endfacet
facet normal -0.31 -0.55 0.77
outer loop
vertex 33 -21 6
vertex 38 -21 8
vertex 22 21 32
endloop
endfacet
facet normal -0.36 -0.55 0.75
outer loop
vertex 22 21 32
vertex 29 -19 6
vertex 33 -21 6
endloop
endfacet
facet normal -0.41 -0.62 0.67
outer loop
vertex 33 -21 6
vertex 29 -19 6
vertex 31 -22 4
endloop
endfacet
facet normal -0.34 -0.69 0.64
outer loop
vertex 31 -22 4
vertex 38 -26 4
vertex 33 -21 6
endloop
endfacet
facet normal -0.28 -0.65 0.71
outer loop
vertex 33 -21 6
vertex 38 -26 4
vertex 38 -21 8
endloop
endfacet
facet normal 0.06 -1 0
outer loop
vertex 46 -28 4
vertex 46 -28 0
vertex 50 -27 4
endloop
endfacet
facet normal -0.18 -0.66 0.73
outer loop
vertex 38 -21 8
vertex 38 -26 4
vertex 46 -28 4
endloop
endfacet
facet normal 0.83 0.17 0.53
outer loop
vertex 66 -2 4
vertex 65 4 4
vertex 64 1 6
endloop
endfacet
facet normal 0.67 -0.04 0.74
outer loop
vertex 62 -7 8
vertex 66 -7 4
vertex 64 -3 6
endloop
endfacet
facet normal 0.63 -0.01 0.77
outer loop
vertex 33 27 32
vertex 62 -7 8
vertex 64 -3 6
endloop
endfacet
facet normal 0.66 0.04 0.75
outer loop
vertex 64 -3 6
vertex 64 1 6
vertex 33 27 32
endloop
endfacet
facet normal 0.58 -0.23 0.78
outer loop
vertex 64 -15 4
vertex 62 -7 8
vertex 61 -17 6
endloop
endfacet
facet normal 0.66 -0.18 0.73
outer loop
vertex 64 -15 4
vertex 66 -7 4
vertex 62 -7 8
endloop
endfacet
facet normal 0.6 -0.3 0.74
outer loop
vertex 61 -17 6
vertex 61 -21 4
vertex 64 -15 4
endloop
endfacet
facet normal 0.9 -0.44 0
outer loop
vertex 61 -21 4
vertex 64 -15 0
vertex 64 -15 4
endloop
endfacet
facet normal 0.04 -0.6 0.8
outer loop
vertex 47 -25 6
vertex 46 -28 4
vertex 50 -27 4
endloop
endfacet
facet normal -0.03 -0.51 0.86
outer loop
vertex 47 -25 6
vertex 43 -18 10
vertex 38 -21 8
endloop
endfacet
facet normal -0.07 -0.58 0.81
outer loop
vertex 38 -21 8
vertex 46 -28 4
vertex 47 -25 6
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 2 56 0
vertex 2 56 4
vertex 13 62 0
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 13 62 0
vertex 2 56 4
vertex 13 62 4
endloop
endfacet
facet normal -0.49 0.85 0.21
outer loop
vertex 13 62 4
vertex 2 56 4
vertex 16 57 32
endloop
endfacet
facet normal -0.49 0.85 0.21
outer loop
vertex 16 57 32
vertex 2 56 4
vertex 5 51 32
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 18 58 30
vertex 16 57 32
vertex 35 28 30
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 35 28 30
vertex 16 57 32
vertex 33 27 32
endloop
endfacet
facet normal -0.75 0.66 0
outer loop
vertex -2 51 0
vertex 2 56 4
vertex 2 56 0
endloop
endfacet
facet normal -0.75 0.66 0
outer loop
vertex -2 51 4
vertex 2 56 4
vertex -2 51 0
endloop
endfacet
facet normal -0.83 0.55 0
outer loop
vertex -4 47 4
vertex -2 51 4
vertex -2 51 0
endloop
endfacet
facet normal -0.83 0.55 0
outer loop
vertex -2 51 0
vertex -4 47 0
vertex -4 47 4
endloop
endfacet
facet normal -0.98 -0.2 0
outer loop
vertex -6 39 0
vertex -5 33 0
vertex -5 33 4
endloop
endfacet
facet normal -0.98 -0.2 0
outer loop
vertex -5 33 4
vertex -6 39 4
vertex -6 39 0
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -4 47 4
vertex -4 47 0
vertex -6 39 0
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -6 39 0
vertex -6 39 4
vertex -4 47 4
endloop
endfacet
facet normal -0.74 -0.43 0.52
outer loop
vertex 20 -10 4
vertex 4 50 30
vertex -5 33 4
endloop
endfacet
facet normal -0.74 -0.43 0.52
outer loop
vertex 21 20 30
vertex 4 50 30
vertex 20 -10 4
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -5 33 0
vertex 20 -10 0
vertex 20 -10 4
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -5 33 4
vertex -5 33 0
vertex 20 -10 4
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 22 21 32
vertex 16 57 32
vertex 5 51 32
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 33 27 32
vertex 16 57 32
vertex 22 21 32
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex 22 21 32
vertex 4 50 30
vertex 21 20 30
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex 5 51 32
vertex 4 50 30
vertex 22 21 32
endloop
endfacet
facet normal -0.06 1 0
outer loop
vertex 24 63 4
vertex 24 63 0
vertex 19 63 0
endloop
endfacet
facet normal -0.06 1 0
outer loop
vertex 19 63 0
vertex 19 63 4
vertex 24 63 4
endloop
endfacet
facet normal -0.2 0.98 0
outer loop
vertex 19 63 0
vertex 13 62 0
vertex 13 62 4
endloop
endfacet
facet normal -0.2 0.98 0
outer loop
vertex 13 62 4
vertex 19 63 4
vertex 19 63 0
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 61 -21 4
vertex 52 -26 0
vertex 59 -22 0
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 50 -27 4
vertex 52 -26 0
vertex 61 -21 4
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 32 61 0
vertex 24 63 0
vertex 24 63 4
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 24 63 4
vertex 32 61 4
vertex 32 61 0
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 36 57 4
vertex 61 14 0
vertex 36 57 0
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 61 14 4
vertex 61 14 0
vertex 36 57 4
endloop
endfacet
facet normal 0.66 0.75 0
outer loop
vertex 36 57 0
vertex 32 61 0
vertex 36 57 4
endloop
endfacet
facet normal 0.66 0.75 0
outer loop
vertex 36 57 4
vertex 32 61 0
vertex 32 61 4
endloop
endfacet
facet normal 0.74 0.43 0.52
outer loop
vertex 18 58 30
vertex 35 28 30
vertex 36 57 4
endloop
endfacet
facet normal 0.74 0.43 0.52
outer loop
vertex 36 57 4
vertex 35 28 30
vertex 61 14 4
endloop
endfacet
facet normal -0.75 -0.66 0
outer loop
vertex 27 -18 0
vertex 20 -10 4
vertex 20 -10 0
endloop
endfacet
facet normal -0.75 -0.66 0
outer loop
vertex 27 -18 0
vertex 27 -18 4
vertex 20 -10 4
endloop
endfacet
facet normal -0.66 -0.75 0
outer loop
vertex 31 -22 4
vertex 27 -18 4
vertex 27 -18 0
endloop
endfacet
facet normal -0.66 -0.75 0
outer loop
vertex 27 -18 0
vertex 31 -22 0
vertex 31 -22 4
endloop
endfacet
facet normal 0.22 -0.37 0.9
outer loop
vertex 33 27 32
vertex 22 21 32
vertex 54 -14 10
endloop
endfacet
facet normal 0.22 -0.37 0.9
outer loop
vertex 22 21 32
vertex 47 -18 10
vertex 54 -14 10
endloop
endfacet
facet normal 0.95 0.32 0
outer loop
vertex 65 4 4
vertex 61 14 0
vertex 61 14 4
endloop
endfacet
facet normal 0.95 0.32 0
outer loop
vertex 65 4 4
vertex 65 4 0
vertex 61 14 0
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 46 -28 4
vertex 41 -26 0
vertex 46 -28 0
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 46 -28 4
vertex 38 -26 4
vertex 41 -26 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 66 -7 0
vertex 52 -26 0
vertex 46 -28 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 2 56 0
vertex 13 62 0
vertex 66 -7 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 46 -28 0
vertex 41 -26 0
vertex 66 -7 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 36 57 0
vertex 61 14 0
vertex 66 -7 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -5 33 0
vertex -6 39 0
vertex 66 -7 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 66 -7 0
vertex 32 61 0
vertex 36 57 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 66 -7 0
vertex -2 51 0
vertex 2 56 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 66 -7 0
vertex 20 -10 0
vertex -5 33 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 24 63 0
vertex 32 61 0
vertex 66 -7 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 66 -7 0
vertex 65 4 0
vertex 66 -2 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 59 -22 0
vertex 52 -26 0
vertex 66 -7 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 66 -7 0
vertex 19 63 0
vertex 24 63 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -4 47 0
vertex -2 51 0
vertex 66 -7 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 66 -7 0
vertex -6 39 0
vertex -4 47 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 66 -7 0
vertex 27 -18 0
vertex 20 -10 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 13 62 0
vertex 19 63 0
vertex 66 -7 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 61 14 0
vertex 65 4 0
vertex 66 -7 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 66 -7 0
vertex 41 -26 0
vertex 31 -22 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 66 -7 0
vertex 64 -15 0
vertex 59 -22 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 31 -22 0
vertex 27 -18 0
vertex 66 -7 0
endloop
endfacet
facet normal 0.98 0.2 0
outer loop
vertex 66 -2 0
vertex 65 4 0
vertex 66 -2 4
endloop
endfacet
facet normal 0.98 0.2 0
outer loop
vertex 65 4 0
vertex 65 4 4
vertex 66 -2 4
endloop
endfacet
facet normal 1 0.06 0
outer loop
vertex 66 -2 4
vertex 66 -7 0
vertex 66 -2 0
endloop
endfacet
facet normal 1 0.06 0
outer loop
vertex 66 -7 4
vertex 66 -7 0
vertex 66 -2 4
endloop
endfacet
facet normal 0.74 0.04 0.67
outer loop
vertex 66 -7 4
vertex 66 -2 4
vertex 64 -3 6
endloop
endfacet
facet normal 0.74 0.04 0.67
outer loop
vertex 64 -3 6
vertex 66 -2 4
vertex 64 1 6
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 64 -15 0
vertex 66 -7 0
vertex 64 -15 4
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 64 -15 4
vertex 66 -7 0
vertex 66 -7 4
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 50 -27 4
vertex 61 -21 4
vertex 56 -22 6
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 56 -22 6
vertex 53 -24 6
vertex 50 -27 4
endloop
endfacet
facet normal 0.03 -0.49 0.87
outer loop
vertex 47 -18 10
vertex 43 -18 10
vertex 49 -21 8
endloop
endfacet
facet normal 0.03 -0.49 0.87
outer loop
vertex 43 -18 10
vertex 47 -25 6
vertex 49 -21 8
endloop
endfacet
facet normal 0.11 -0.52 0.85
outer loop
vertex 50 -27 4
vertex 53 -24 6
vertex 49 -21 8
endloop
endfacet
facet normal 0.11 -0.52 0.85
outer loop
vertex 49 -21 8
vertex 47 -25 6
vertex 50 -27 4
endloop
endfacet
facet normal 0.22 -0.39 0.89
outer loop
vertex 56 -17 8
vertex 54 -14 10
vertex 47 -18 10
endloop
endfacet
facet normal 0.22 -0.39 0.89
outer loop
vertex 53 -24 6
vertex 56 -22 6
vertex 56 -17 8
endloop
endfacet
facet normal 0.22 -0.39 0.89
outer loop
vertex 47 -18 10
vertex 49 -21 8
vertex 56 -17 8
endloop
endfacet
facet normal 0.22 -0.39 0.89
outer loop
vertex 56 -17 8
vertex 49 -21 8
vertex 53 -24 6
endloop
endfacet
facet normal 0.41 -0.27 0.87
outer loop
vertex 61 -17 6
vertex 57 -10 10
vertex 56 -17 8
endloop
endfacet
facet normal 0.41 -0.27 0.87
outer loop
vertex 57 -10 10
vertex 54 -14 10
vertex 56 -17 8
endloop
endfacet
facet normal 0.4 -0.35 0.85
outer loop
vertex 56 -17 8
vertex 56 -22 6
vertex 61 -21 4
endloop
endfacet
facet normal 0.4 -0.35 0.85
outer loop
vertex 56 -17 8
vertex 61 -21 4
vertex 61 -17 6
endloop
endfacet
facet normal -0.89 -0.18 0.42
outer loop
vertex -59 14 30
vertex -69 3 4
vertex -67 -3 4
endloop
endfacet
facet normal -0.93 0.25 0.26
outer loop
vertex -67 11 4
vertex -69 3 4
vertex -59 14 30
endloop
endfacet
facet normal -0.82 0.54 0.2
outer loop
vertex -59 14 30
vertex -64 15 4
vertex -67 11 4
endloop
endfacet
facet normal -0.66 0.73 0.21
outer loop
vertex -60 20 4
vertex -59 14 30
vertex -57 15 32
endloop
endfacet
facet normal -0.73 0.65 0.19
outer loop
vertex -64 15 4
vertex -59 14 30
vertex -60 20 4
endloop
endfacet
facet normal -0.3 0.93 0.21
outer loop
vertex -46 21 32
vertex -45 22 30
vertex -49 26 4
endloop
endfacet
facet normal -0.06 0.98 0.2
outer loop
vertex -43 27 4
vertex -45 22 30
vertex -39 27 4
endloop
endfacet
facet normal -0.2 0.96 0.19
outer loop
vertex -49 26 4
vertex -45 22 30
vertex -43 27 4
endloop
endfacet
facet normal 0.06 -0.97 -0.22
outer loop
vertex -12 -63 4
vertex -19 -63 0
vertex -10 -62 0
endloop
endfacet
facet normal -0.06 -1 0
outer loop
vertex -19 -63 4
vertex -19 -63 0
vertex -12 -63 4
endloop
endfacet
facet normal 0.25 0.93 0.26
outer loop
vertex -39 27 4
vertex -45 22 30
vertex -31 25 4
endloop
endfacet
facet normal -0.59 -0.51 0.62
outer loop
vertex -33 -55 6
vertex -42 -16 30
vertex -42 -46 4
endloop
endfacet
facet normal -0.49 -0.53 0.69
outer loop
vertex -42 -16 30
vertex -33 -55 6
vertex -40 -15 32
endloop
endfacet
facet normal 0.6 0.68 0.42
outer loop
vertex -26 21 4
vertex -31 25 4
vertex -45 22 30
endloop
endfacet
facet normal 0.74 -0.66 -0.16
outer loop
vertex 1 -54 0
vertex -1 -57 4
vertex -3 -58 0
endloop
endfacet
facet normal 0.46 -0.22 0.86
outer loop
vertex -6 -46 10
vertex -1 -43 8
vertex -29 -9 32
endloop
endfacet
facet normal 0.46 -0.23 0.86
outer loop
vertex -2 -53 6
vertex -1 -43 8
vertex -6 -46 10
endloop
endfacet
facet normal 0.4 -0.26 0.88
outer loop
vertex -29 -9 32
vertex -8 -50 10
vertex -6 -46 10
endloop
endfacet
facet normal 0.71 0.16 0.69
outer loop
vertex 2 -35 6
vertex -28 -8 30
vertex -29 -9 32
endloop
endfacet
facet normal 0.74 0.25 0.62
outer loop
vertex -1 -22 4
vertex -28 -8 30
vertex 2 -35 6
endloop
endfacet
facet normal -0.59 -0.52 0.62
outer loop
vertex -36 -54 4
vertex -33 -55 6
vertex -42 -46 4
endloop
endfacet
facet normal 0.63 -0.01 0.77
outer loop
vertex -29 -9 32
vertex -1 -43 8
vertex 2 -39 6
endloop
endfacet
facet normal 0.66 0.04 0.75
outer loop
vertex 2 -39 6
vertex 2 -35 6
vertex -29 -9 32
endloop
endfacet
facet normal 0.7 -0.08 0.71
outer loop
vertex -1 -43 8
vertex 3 -46 4
vertex 2 -39 6
endloop
endfacet
facet normal 0.75 0.25 0.62
outer loop
vertex -1 -22 4
vertex 2 -35 6
vertex 2 -32 4
endloop
endfacet
facet normal -0.09 -0.62 0.78
outer loop
vertex -16 -61 6
vertex -25 -57 8
vertex -19 -63 4
endloop
endfacet
facet normal -0.04 -0.67 0.74
outer loop
vertex -16 -61 6
vertex -19 -63 4
vertex -12 -63 4
endloop
endfacet
facet normal 0.99 -0.12 -0.1
outer loop
vertex 4 -38 0
vertex 3 -46 4
vertex 2 -48 0
endloop
endfacet
facet normal 0.83 -0.55 0
outer loop
vertex -1 -57 4
vertex 1 -54 0
vertex 1 -54 4
endloop
endfacet
facet normal 0.5 -0.33 0.8
outer loop
vertex -2 -53 6
vertex -1 -57 4
vertex 1 -54 4
endloop
endfacet
facet normal 0.53 -0.23 0.81
outer loop
vertex 1 -54 4
vertex -1 -43 8
vertex -2 -53 6
endloop
endfacet
facet normal 0.66 -0.18 0.73
outer loop
vertex 1 -54 4
vertex 3 -46 4
vertex -1 -43 8
endloop
endfacet
facet normal 1 -0.06 0
outer loop
vertex 4 -38 4
vertex 3 -46 4
vertex 4 -38 0
endloop
endfacet
facet normal 0.77 -0.05 0.64
outer loop
vertex 4 -38 4
vertex 2 -39 6
vertex 3 -46 4
endloop
endfacet
facet normal 0.74 0.04 0.67
outer loop
vertex 2 -35 6
vertex 2 -39 6
vertex 4 -38 4
endloop
endfacet
facet normal 0.83 0.17 0.53
outer loop
vertex 4 -38 4
vertex 2 -32 4
vertex 2 -35 6
endloop
endfacet
facet normal -0.3 -0.6 0.74
outer loop
vertex -29 -57 6
vertex -27 -61 4
vertex -25 -57 8
endloop
endfacet
facet normal -0.36 -0.55 0.75
outer loop
vertex -29 -57 6
vertex -40 -15 32
vertex -33 -55 6
endloop
endfacet
facet normal -0.31 -0.55 0.77
outer loop
vertex -29 -57 6
vertex -25 -57 8
vertex -40 -15 32
endloop
endfacet
facet normal -0.56 -0.63 0.53
outer loop
vertex -33 -55 6
vertex -36 -54 4
vertex -31 -58 4
endloop
endfacet
facet normal -0.04 -0.51 0.86
outer loop
vertex -40 -15 32
vertex -25 -57 8
vertex -20 -54 10
endloop
endfacet
facet normal -0.03 -0.51 0.86
outer loop
vertex -25 -57 8
vertex -16 -61 6
vertex -20 -54 10
endloop
endfacet
facet normal 0.03 -0.48 0.88
outer loop
vertex -40 -15 32
vertex -20 -54 10
vertex -15 -54 10
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -67 -3 4
vertex -67 -3 0
vertex -42 -46 0
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -42 -46 0
vertex -42 -46 4
vertex -67 -3 4
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -60 20 0
vertex -60 20 4
vertex -49 26 0
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -49 26 0
vertex -60 20 4
vertex -49 26 4
endloop
endfacet
facet normal -0.49 0.85 0.21
outer loop
vertex -49 26 4
vertex -60 20 4
vertex -46 21 32
endloop
endfacet
facet normal -0.49 0.85 0.21
outer loop
vertex -46 21 32
vertex -60 20 4
vertex -57 15 32
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex -45 22 30
vertex -46 21 32
vertex -28 -8 30
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex -28 -8 30
vertex -46 21 32
vertex -29 -9 32
endloop
endfacet
facet normal -0.75 0.66 0
outer loop
vertex -64 15 0
vertex -60 20 4
vertex -60 20 0
endloop
endfacet
facet normal -0.75 0.66 0
outer loop
vertex -64 15 4
vertex -60 20 4
vertex -64 15 0
endloop
endfacet
facet normal -0.83 0.55 0
outer loop
vertex -67 11 4
vertex -64 15 4
vertex -64 15 0
endloop
endfacet
facet normal -0.83 0.55 0
outer loop
vertex -64 15 0
vertex -67 11 0
vertex -67 11 4
endloop
endfacet
facet normal -0.98 -0.2 0
outer loop
vertex -69 3 0
vertex -67 -3 0
vertex -67 -3 4
endloop
endfacet
facet normal -0.98 -0.2 0
outer loop
vertex -67 -3 4
vertex -69 3 4
vertex -69 3 0
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -67 11 4
vertex -67 11 0
vertex -69 3 0
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -69 3 0
vertex -69 3 4
vertex -67 11 4
endloop
endfacet
facet normal -0.74 -0.43 0.52
outer loop
vertex -67 -3 4
vertex -42 -46 4
vertex -42 -16 30
endloop
endfacet
facet normal -0.74 -0.43 0.52
outer loop
vertex -42 -16 30
vertex -59 14 30
vertex -67 -3 4
endloop
endfacet
facet normal -0.06 1 0
outer loop
vertex -39 27 4
vertex -39 27 0
vertex -43 27 0
endloop
endfacet
facet normal -0.06 1 0
outer loop
vertex -43 27 0
vertex -43 27 4
vertex -39 27 4
endloop
endfacet
facet normal -0.2 0.98 0
outer loop
vertex -43 27 0
vertex -49 26 0
vertex -49 26 4
endloop
endfacet
facet normal -0.2 0.98 0
outer loop
vertex -49 26 4
vertex -43 27 4
vertex -43 27 0
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -1 -57 4
vertex -10 -62 0
vertex -3 -58 0
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -12 -63 4
vertex -10 -62 0
vertex -1 -57 4
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -40 -15 32
vertex -46 21 32
vertex -57 15 32
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -29 -9 32
vertex -46 21 32
vertex -40 -15 32
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -59 14 30
vertex -42 -16 30
vertex -40 -15 32
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -57 15 32
vertex -59 14 30
vertex -40 -15 32
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -31 25 0
vertex -39 27 0
vertex -39 27 4
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -39 27 4
vertex -31 25 4
vertex -31 25 0
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -26 21 4
vertex -1 -22 0
vertex -26 21 0
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -1 -22 4
vertex -1 -22 0
vertex -26 21 4
endloop
endfacet
facet normal 0.66 0.75 0
outer loop
vertex -26 21 0
vertex -31 25 0
vertex -26 21 4
endloop
endfacet
facet normal 0.66 0.75 0
outer loop
vertex -26 21 4
vertex -31 25 0
vertex -31 25 4
endloop
endfacet
facet normal 0.74 0.43 0.52
outer loop
vertex -45 22 30
vertex -28 -8 30
vertex -26 21 4
endloop
endfacet
facet normal 0.74 0.43 0.52
outer loop
vertex -26 21 4
vertex -28 -8 30
vertex -1 -22 4
endloop
endfacet
facet normal 0.95 0.32 0
outer loop
vertex 2 -32 4
vertex 2 -32 0
vertex -1 -22 0
endloop
endfacet
facet normal 0.95 0.32 0
outer loop
vertex 2 -32 4
vertex -1 -22 0
vertex -1 -22 4
endloop
endfacet
facet normal -0.18 -0.66 0.73
outer loop
vertex -19 -63 4
vertex -25 -57 8
vertex -27 -61 4
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -12 -63 4
vertex -1 -57 4
vertex -6 -58 6
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -6 -58 6
vertex -9 -60 6
vertex -12 -63 4
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 1 -54 0
vertex 2 -48 0
vertex 1 -54 4
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 1 -54 4
vertex 2 -48 0
vertex 3 -46 4
endloop
endfacet
facet normal 0.98 0.2 0
outer loop
vertex 4 -38 0
vertex 2 -32 0
vertex 4 -38 4
endloop
endfacet
facet normal 0.98 0.2 0
outer loop
vertex 2 -32 0
vertex 2 -32 4
vertex 4 -38 4
endloop
endfacet
facet normal -0.75 -0.66 0
outer loop
vertex -42 -46 4
vertex -42 -46 0
vertex -36 -54 0
endloop
endfacet
facet normal -0.75 -0.66 0
outer loop
vertex -36 -54 0
vertex -36 -54 4
vertex -42 -46 4
endloop
endfacet
facet normal -0.66 -0.75 0
outer loop
vertex -31 -58 4
vertex -36 -54 0
vertex -31 -58 0
endloop
endfacet
facet normal -0.66 -0.75 0
outer loop
vertex -36 -54 4
vertex -36 -54 0
vertex -31 -58 4
endloop
endfacet
facet normal -0.41 -0.62 0.67
outer loop
vertex -27 -61 4
vertex -29 -57 6
vertex -31 -58 4
endloop
endfacet
facet normal -0.41 -0.62 0.67
outer loop
vertex -31 -58 4
vertex -29 -57 6
vertex -33 -55 6
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -61 0
vertex -10 -62 0
vertex -19 -63 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -60 20 0
vertex -49 26 0
vertex -27 -61 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -61 0
vertex 2 -32 0
vertex 4 -38 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -26 21 0
vertex -1 -22 0
vertex -27 -61 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -67 -3 0
vertex -69 3 0
vertex -27 -61 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -61 0
vertex -31 25 0
vertex -26 21 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -61 0
vertex -64 15 0
vertex -60 20 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -61 0
vertex -42 -46 0
vertex -67 -3 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -39 27 0
vertex -31 25 0
vertex -27 -61 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -3 -58 0
vertex -10 -62 0
vertex -27 -61 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -61 0
vertex -43 27 0
vertex -39 27 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -67 11 0
vertex -64 15 0
vertex -27 -61 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -61 0
vertex -69 3 0
vertex -67 11 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 4 -38 0
vertex 2 -48 0
vertex -27 -61 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -49 26 0
vertex -43 27 0
vertex -27 -61 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -1 -22 0
vertex 2 -32 0
vertex -27 -61 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -61 0
vertex 1 -54 0
vertex -3 -58 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -61 0
vertex -36 -54 0
vertex -42 -46 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -61 0
vertex 2 -48 0
vertex 1 -54 0
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -31 -58 0
vertex -36 -54 0
vertex -27 -61 0
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -19 -63 0
vertex -19 -63 4
vertex -27 -61 0
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -19 -63 4
vertex -27 -61 4
vertex -27 -61 0
endloop
endfacet
facet normal -0.55 -0.83 0
outer loop
vertex -27 -61 0
vertex -31 -58 4
vertex -31 -58 0
endloop
endfacet
facet normal -0.55 -0.83 0
outer loop
vertex -27 -61 4
vertex -31 -58 4
vertex -27 -61 0
endloop
endfacet
facet normal 0.41 -0.27 0.87
outer loop
vertex -2 -53 6
vertex -6 -46 10
vertex -6 -53 8
endloop
endfacet
facet normal 0.41 -0.27 0.87
outer loop
vertex -6 -53 8
vertex -6 -46 10
vertex -8 -50 10
endloop
endfacet
facet normal 0.4 -0.35 0.85
outer loop
vertex -6 -53 8
vertex -6 -58 6
vertex -1 -57 4
endloop
endfacet
facet normal 0.4 -0.35 0.85
outer loop
vertex -6 -53 8
vertex -1 -57 4
vertex -2 -53 6
endloop
endfacet
facet normal 0.11 -0.52 0.85
outer loop
vertex -12 -63 4
vertex -9 -60 6
vertex -13 -57 8
endloop
endfacet
facet normal 0.11 -0.52 0.85
outer loop
vertex -13 -57 8
vertex -16 -61 6
vertex -12 -63 4
endloop
endfacet
facet normal 0.03 -0.49 0.87
outer loop
vertex -16 -61 6
vertex -13 -57 8
vertex -15 -54 10
endloop
endfacet
facet normal 0.03 -0.49 0.87
outer loop
vertex -15 -54 10
vertex -20 -54 10
vertex -16 -61 6
endloop
endfacet
facet normal 0.22 -0.37 0.9
outer loop
vertex -29 -9 32
vertex -40 -15 32
vertex -15 -54 10
endloop
endfacet
facet normal 0.22 -0.37 0.9
outer loop
vertex -15 -54 10
vertex -8 -50 10
vertex -29 -9 32
endloop
endfacet
facet normal 0.22 -0.39 0.89
outer loop
vertex -9 -60 6
vertex -6 -58 6
vertex -15 -54 10
endloop
endfacet
facet normal 0.22 -0.39 0.89
outer loop
vertex -15 -54 10
vertex -6 -53 8
vertex -8 -50 10
endloop
endfacet
facet normal 0.22 -0.39 0.89
outer loop
vertex -6 -58 6
vertex -6 -53 8
vertex -15 -54 10
endloop
endfacet
facet normal 0.22 -0.39 0.89
outer loop
vertex -15 -54 10
vertex -13 -57 8
vertex -9 -60 6
endloop
endfacet
facet normal -0.62 0.41 -0.67
outer loop
vertex 41 48 254
vertex 37 41 254
vertex 35 44 258
endloop
endfacet
facet normal -0.41 0.27 -0.87
outer loop
vertex 48 52 252
vertex 37 41 254
vertex 41 48 254
endloop
endfacet
facet normal -0.62 0.41 0.67
outer loop
vertex 41 48 276
vertex 35 44 272
vertex 37 41 276
endloop
endfacet
facet normal -0.41 0.27 0.87
outer loop
vertex 41 48 276
vertex 37 41 276
vertex 48 52 278
endloop
endfacet
facet normal 0.04 -0.74 0.67
outer loop
vertex 51 16 272
vertex 57 20 276
vertex 49 20 276
endloop
endfacet
facet normal 0.03 -0.49 0.87
outer loop
vertex 49 20 276
vertex 57 20 276
vertex 64 24 278
endloop
endfacet
facet normal 0.04 -0.74 -0.67
outer loop
vertex 51 16 258
vertex 49 20 254
vertex 57 20 254
endloop
endfacet
facet normal 0.03 -0.49 -0.87
outer loop
vertex 57 20 254
vertex 49 20 254
vertex 64 24 252
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 62 60 272
vertex 78 32 258
vertex 62 60 258
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 78 32 272
vertex 78 32 258
vertex 62 60 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 48 52 278
vertex 54 55 278
vertex 57 57 276
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 57 57 276
vertex 62 60 272
vertex 62 60 258
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 35 44 258
vertex 35 44 272
vertex 57 57 276
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 57 57 276
vertex 41 48 276
vertex 48 52 278
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 57 57 276
vertex 41 48 254
vertex 35 44 258
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 57 57 276
vertex 54 55 252
vertex 48 52 252
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 62 60 258
vertex 57 57 254
vertex 57 57 276
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 48 52 252
vertex 41 48 254
vertex 57 57 276
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 35 44 272
vertex 41 48 276
vertex 57 57 276
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 57 57 276
vertex 57 57 254
vertex 54 55 252
endloop
endfacet
facet normal 0.48 0.28 -0.83
outer loop
vertex 62 60 258
vertex 78 32 258
vertex 73 29 254
endloop
endfacet
facet normal 0.48 0.28 -0.83
outer loop
vertex 73 29 254
vertex 57 57 254
vertex 62 60 258
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 49 20 254
vertex 35 44 272
vertex 35 44 258
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 35 44 258
vertex 37 41 254
vertex 49 20 254
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 51 16 258
vertex 51 16 272
vertex 49 20 254
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 37 41 276
vertex 35 44 272
vertex 49 20 254
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 49 20 254
vertex 49 20 276
vertex 37 41 276
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 49 20 254
vertex 51 16 272
vertex 49 20 276
endloop
endfacet
facet normal -0.11 -0.06 -0.99
outer loop
vertex 49 20 254
vertex 37 41 254
vertex 48 52 252
endloop
endfacet
facet normal -0.11 -0.06 -0.99
outer loop
vertex 48 52 252
vertex 64 24 252
vertex 49 20 254
endloop
endfacet
facet normal 0.48 0.28 0.83
outer loop
vertex 78 32 272
vertex 62 60 272
vertex 73 29 276
endloop
endfacet
facet normal 0.48 0.28 0.83
outer loop
vertex 62 60 272
vertex 57 57 276
vertex 73 29 276
endloop
endfacet
facet normal 0.39 0.22 0.89
outer loop
vertex 73 29 276
vertex 57 57 276
vertex 54 55 278
endloop
endfacet
facet normal 0.39 0.22 0.89
outer loop
vertex 54 55 278
vertex 70 27 278
vertex 73 29 276
endloop
endfacet
facet normal -0.11 -0.06 0.99
outer loop
vertex 37 41 276
vertex 49 20 276
vertex 64 24 278
endloop
endfacet
facet normal -0.11 -0.06 0.99
outer loop
vertex 48 52 278
vertex 37 41 276
vertex 64 24 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 64 24 278
vertex 54 55 278
vertex 48 52 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 64 24 278
vertex 70 27 278
vertex 54 55 278
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 48 52 252
vertex 54 55 252
vertex 70 27 252
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 70 27 252
vertex 64 24 252
vertex 48 52 252
endloop
endfacet
facet normal 0.39 0.22 -0.89
outer loop
vertex 54 55 252
vertex 57 57 254
vertex 70 27 252
endloop
endfacet
facet normal 0.39 0.22 -0.89
outer loop
vertex 57 57 254
vertex 73 29 254
vertex 70 27 252
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 57 20 254
vertex 78 32 258
vertex 78 32 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 64 24 252
vertex 70 27 252
vertex 57 20 254
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 57 20 254
vertex 51 16 272
vertex 51 16 258
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 57 20 254
vertex 73 29 254
vertex 78 32 258
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 57 20 276
vertex 51 16 272
vertex 57 20 254
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 78 32 272
vertex 73 29 276
vertex 57 20 254
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 70 27 278
vertex 64 24 278
vertex 57 20 254
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 57 20 254
vertex 73 29 276
vertex 70 27 278
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 57 20 254
vertex 64 24 278
vertex 57 20 276
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 57 20 254
vertex 70 27 252
vertex 73 29 254
endloop
endfacet
facet normal -0.04 0.74 -0.67
outer loop
vertex -56 -8 258
vertex -54 -11 254
vertex -62 -12 254
endloop
endfacet
facet normal 0.62 -0.41 0.67
outer loop
vertex -46 -40 276
vertex -40 -36 272
vertex -42 -32 276
endloop
endfacet
facet normal -0.04 0.74 0.67
outer loop
vertex -54 -11 276
vertex -56 -8 272
vertex -62 -12 276
endloop
endfacet
facet normal -0.03 0.49 -0.87
outer loop
vertex -69 -16 252
vertex -62 -12 254
vertex -54 -11 254
endloop
endfacet
facet normal 0.62 -0.41 -0.67
outer loop
vertex -46 -40 254
vertex -42 -32 254
vertex -40 -36 258
endloop
endfacet
facet normal 0.41 -0.27 0.87
outer loop
vertex -53 -44 278
vertex -46 -40 276
vertex -42 -32 276
endloop
endfacet
facet normal -0.03 0.49 0.87
outer loop
vertex -54 -11 276
vertex -62 -12 276
vertex -69 -16 278
endloop
endfacet
facet normal 0.41 -0.27 -0.87
outer loop
vertex -42 -32 254
vertex -46 -40 254
vertex -53 -44 252
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -67 -52 272
vertex -83 -24 272
vertex -83 -24 258
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -83 -24 258
vertex -67 -52 258
vertex -67 -52 272
endloop
endfacet
facet normal -0.48 -0.28 -0.83
outer loop
vertex -83 -24 258
vertex -78 -21 254
vertex -62 -49 254
endloop
endfacet
facet normal -0.48 -0.28 -0.83
outer loop
vertex -62 -49 254
vertex -67 -52 258
vertex -83 -24 258
endloop
endfacet
facet normal -0.39 -0.22 -0.89
outer loop
vertex -62 -49 254
vertex -78 -21 254
vertex -75 -19 252
endloop
endfacet
facet normal -0.39 -0.22 -0.89
outer loop
vertex -75 -19 252
vertex -59 -47 252
vertex -62 -49 254
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -42 -32 254
vertex -54 -11 254
vertex -56 -8 258
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -42 -32 276
vertex -40 -36 272
vertex -42 -32 254
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -42 -32 254
vertex -54 -11 276
vertex -42 -32 276
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -56 -8 258
vertex -56 -8 272
vertex -42 -32 254
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -42 -32 254
vertex -40 -36 272
vertex -40 -36 258
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -42 -32 254
vertex -56 -8 272
vertex -54 -11 276
endloop
endfacet
facet normal -0.39 -0.22 0.89
outer loop
vertex -75 -19 278
vertex -78 -21 276
vertex -62 -49 276
endloop
endfacet
facet normal -0.39 -0.22 0.89
outer loop
vertex -62 -49 276
vertex -59 -47 278
vertex -75 -19 278
endloop
endfacet
facet normal -0.48 -0.28 0.83
outer loop
vertex -62 -49 276
vertex -78 -21 276
vertex -83 -24 272
endloop
endfacet
facet normal -0.48 -0.28 0.83
outer loop
vertex -83 -24 272
vertex -67 -52 272
vertex -62 -49 276
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -69 -16 278
vertex -78 -21 276
vertex -75 -19 278
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -83 -24 258
vertex -83 -24 272
vertex -69 -16 278
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -69 -16 278
vertex -56 -8 272
vertex -56 -8 258
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -69 -16 278
vertex -78 -21 254
vertex -83 -24 258
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -75 -19 252
vertex -78 -21 254
vertex -69 -16 278
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -83 -24 272
vertex -78 -21 276
vertex -69 -16 278
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -56 -8 258
vertex -62 -12 254
vertex -69 -16 278
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -69 -16 278
vertex -69 -16 252
vertex -75 -19 252
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -69 -16 278
vertex -62 -12 276
vertex -56 -8 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -62 -12 254
vertex -69 -16 252
vertex -69 -16 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -75 -19 278
vertex -59 -47 278
vertex -69 -16 278
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -59 -47 278
vertex -53 -44 278
vertex -69 -16 278
endloop
endfacet
facet normal 0.11 0.06 0.99
outer loop
vertex -42 -32 276
vertex -54 -11 276
vertex -69 -16 278
endloop
endfacet
facet normal 0.11 0.06 0.99
outer loop
vertex -69 -16 278
vertex -53 -44 278
vertex -42 -32 276
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -53 -44 252
vertex -67 -52 272
vertex -67 -52 258
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -40 -36 258
vertex -40 -36 272
vertex -53 -44 252
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -53 -44 252
vertex -46 -40 254
vertex -40 -36 258
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -67 -52 258
vertex -62 -49 254
vertex -53 -44 252
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -59 -47 278
vertex -62 -49 276
vertex -53 -44 252
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -53 -44 252
vertex -62 -49 254
vertex -59 -47 252
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -53 -44 252
vertex -62 -49 276
vertex -67 -52 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -40 -36 272
vertex -46 -40 276
vertex -53 -44 252
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -53 -44 252
vertex -53 -44 278
vertex -59 -47 278
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -46 -40 276
vertex -53 -44 278
vertex -53 -44 252
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -53 -44 252
vertex -59 -47 252
vertex -75 -19 252
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -75 -19 252
vertex -69 -16 252
vertex -53 -44 252
endloop
endfacet
facet normal 0.11 0.06 -0.99
outer loop
vertex -54 -11 254
vertex -42 -32 254
vertex -53 -44 252
endloop
endfacet
facet normal 0.11 0.06 -0.99
outer loop
vertex -53 -44 252
vertex -69 -16 252
vertex -54 -11 254
endloop
endfacet
facet normal -0.83 -0.56 -0.03
outer loop
vertex 52 22 266
vertex 53 25 204
vertex 55 21 212
endloop
endfacet
facet normal -0.86 -0.51 -0.03
outer loop
vertex 46 32 262
vertex 48 33 198
vertex 52 22 266
endloop
endfacet
facet normal 0.87 0.5 -0.03
outer loop
vertex 80 38 262
vertex 72 47 198
vertex 74 48 262
endloop
endfacet
facet normal 0.87 0.48 -0.03
outer loop
vertex 76 40 202
vertex 72 47 198
vertex 80 38 262
endloop
endfacet
facet normal -0.86 -0.51 -0.03
outer loop
vertex 52 26 202
vertex 52 22 266
vertex 48 33 198
endloop
endfacet
facet normal -0.85 -0.53 -0.03
outer loop
vertex 53 25 204
vertex 52 22 266
vertex 52 26 202
endloop
endfacet
facet normal 0.83 0.17 -0.53
outer loop
vertex 75 38 200
vertex 72 47 198
vertex 76 40 202
endloop
endfacet
facet normal 0.6 0.04 -0.8
outer loop
vertex 75 38 200
vertex 72 43 198
vertex 72 47 198
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 46 32 262
vertex 52 22 266
vertex 46 32 268
endloop
endfacet
facet normal -0.77 -0.45 0.45
outer loop
vertex 48 33 272
vertex 46 32 268
vertex 55 24 276
endloop
endfacet
facet normal -0.77 -0.52 0.37
outer loop
vertex 55 24 276
vertex 46 32 268
vertex 52 22 266
endloop
endfacet
facet normal -0.06 -0.96 -0.27
outer loop
vertex 57 20 214
vertex 55 21 212
vertex 56 22 208
endloop
endfacet
facet normal -0.5 -0.76 -0.41
outer loop
vertex 53 25 204
vertex 52 26 202
vertex 54 26 200
endloop
endfacet
facet normal -0.56 -0.63 -0.53
outer loop
vertex 54 26 200
vertex 52 26 202
vertex 48 33 198
endloop
endfacet
facet normal 0.59 -0.81 0.04
outer loop
vertex 77 34 270
vertex 78 32 214
vertex 79 35 264
endloop
endfacet
facet normal 0.56 -0.83 0.04
outer loop
vertex 77 34 270
vertex 76 33 274
vertex 78 32 214
endloop
endfacet
facet normal 0.9 0.44 -0.04
outer loop
vertex 80 38 262
vertex 79 35 210
vertex 78 37 206
endloop
endfacet
facet normal 0.88 0.47 -0.04
outer loop
vertex 76 40 202
vertex 80 38 262
vertex 78 37 206
endloop
endfacet
facet normal 0.91 0.05 -0.41
outer loop
vertex 78 37 206
vertex 75 38 200
vertex 76 40 202
endloop
endfacet
facet normal -0.67 -0.25 0.7
outer loop
vertex 48 33 272
vertex 55 24 276
vertex 55 37 280
endloop
endfacet
facet normal 0.48 -0.87 0.03
outer loop
vertex 57 20 214
vertex 65 27 278
vertex 58 23 274
endloop
endfacet
facet normal 0.71 -0.63 -0.3
outer loop
vertex 77 34 208
vertex 79 35 210
vertex 78 32 214
endloop
endfacet
facet normal -0.33 -0.5 -0.8
outer loop
vertex 51 31 198
vertex 54 26 200
vertex 48 33 198
endloop
endfacet
facet normal 0.51 -0.86 0.03
outer loop
vertex 78 32 214
vertex 76 33 274
vertex 69 29 278
endloop
endfacet
facet normal 0.4 -0.91 0.04
outer loop
vertex 56 22 270
vertex 55 21 264
vertex 57 20 214
endloop
endfacet
facet normal 0.44 -0.9 0.04
outer loop
vertex 57 20 214
vertex 58 23 274
vertex 56 22 270
endloop
endfacet
facet normal -0.12 -0.97 0.2
outer loop
vertex 52 22 266
vertex 55 21 264
vertex 56 22 270
endloop
endfacet
facet normal -0.16 -0.95 0.25
outer loop
vertex 56 22 270
vertex 55 24 276
vertex 52 22 266
endloop
endfacet
facet normal -0.06 -0.96 0.27
outer loop
vertex 56 22 270
vertex 58 23 274
vertex 55 24 276
endloop
endfacet
facet normal 0.32 0.07 0.94
outer loop
vertex 73 34 278
vertex 65 43 280
vertex 68 31 280
endloop
endfacet
facet normal 0.54 -0.48 0.69
outer loop
vertex 68 31 280
vertex 69 29 278
vertex 73 34 278
endloop
endfacet
facet normal 0.63 -0.56 0.53
outer loop
vertex 73 34 278
vertex 69 29 278
vertex 76 33 274
endloop
endfacet
facet normal -0.22 -0.25 0.94
outer loop
vertex 59 26 278
vertex 64 29 280
vertex 55 37 280
endloop
endfacet
facet normal -0.35 -0.29 0.89
outer loop
vertex 59 26 278
vertex 55 37 280
vertex 55 24 276
endloop
endfacet
facet normal 0.15 -0.71 0.69
outer loop
vertex 65 27 278
vertex 64 29 280
vertex 59 26 278
endloop
endfacet
facet normal 0.79 -0.21 0.58
outer loop
vertex 76 36 274
vertex 73 34 278
vertex 76 33 274
endloop
endfacet
facet normal 0.87 0.38 0.31
outer loop
vertex 80 38 264
vertex 74 48 268
vertex 78 37 270
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 55 21 264
vertex 52 22 266
vertex 55 21 212
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 55 21 264
vertex 55 21 212
vertex 57 20 214
endloop
endfacet
facet normal -0.24 -0.91 -0.33
outer loop
vertex 54 26 200
vertex 56 22 208
vertex 55 21 212
endloop
endfacet
facet normal -0.24 -0.91 -0.33
outer loop
vertex 55 21 212
vertex 53 25 204
vertex 54 26 200
endloop
endfacet
facet normal 0.47 -0.82 -0.32
outer loop
vertex 57 20 214
vertex 56 22 208
vertex 77 34 208
endloop
endfacet
facet normal 0.47 -0.82 -0.32
outer loop
vertex 77 34 208
vertex 78 32 214
vertex 57 20 214
endloop
endfacet
facet normal 0.45 -0.77 -0.45
outer loop
vertex 56 22 208
vertex 54 26 200
vertex 77 34 208
endloop
endfacet
facet normal 0.45 -0.77 -0.45
outer loop
vertex 77 34 208
vertex 54 26 200
vertex 75 38 200
endloop
endfacet
facet normal 0.76 -0.5 -0.41
outer loop
vertex 75 38 200
vertex 78 37 206
vertex 77 34 208
endloop
endfacet
facet normal 0.76 -0.5 -0.41
outer loop
vertex 77 34 208
vertex 78 37 206
vertex 79 35 210
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 48 33 198
vertex 72 47 198
vertex 51 31 198
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 72 47 198
vertex 72 43 198
vertex 51 31 198
endloop
endfacet
facet normal 0.16 -0.27 -0.95
outer loop
vertex 75 38 200
vertex 54 26 200
vertex 51 31 198
endloop
endfacet
facet normal 0.16 -0.27 -0.95
outer loop
vertex 72 43 198
vertex 75 38 200
vertex 51 31 198
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 78 32 214
vertex 79 35 210
vertex 80 38 264
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 79 35 264
vertex 78 32 214
vertex 80 38 264
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 80 38 264
vertex 79 35 210
vertex 80 38 262
endloop
endfacet
facet normal 0.5 -0.87 0.03
outer loop
vertex 57 20 214
vertex 78 32 214
vertex 69 29 278
endloop
endfacet
facet normal 0.5 -0.87 0.03
outer loop
vertex 69 29 278
vertex 65 27 278
vertex 57 20 214
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 64 29 280
vertex 65 43 280
vertex 55 37 280
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 68 31 280
vertex 65 43 280
vertex 64 29 280
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 65 27 278
vertex 69 29 278
vertex 64 29 280
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 64 29 280
vertex 69 29 278
vertex 68 31 280
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 74 48 268
vertex 80 38 264
vertex 80 38 262
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 74 48 268
vertex 80 38 262
vertex 74 48 262
endloop
endfacet
facet normal 0.17 -0.83 0.53
outer loop
vertex 55 24 276
vertex 58 23 274
vertex 59 26 278
endloop
endfacet
facet normal 0.17 -0.83 0.53
outer loop
vertex 59 26 278
vertex 58 23 274
vertex 65 27 278
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 72 47 272
vertex 48 33 198
vertex 46 32 262
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 74 48 262
vertex 72 47 198
vertex 72 47 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 72 47 272
vertex 72 47 198
vertex 48 33 198
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 46 32 262
vertex 46 32 268
vertex 72 47 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 72 47 272
vertex 46 32 268
vertex 48 33 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 55 37 280
vertex 65 43 280
vertex 72 47 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 48 33 272
vertex 55 37 280
vertex 72 47 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 72 47 272
vertex 74 48 268
vertex 74 48 262
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 65 43 280
vertex 73 34 278
vertex 72 47 272
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 73 34 278
vertex 76 36 274
vertex 72 47 272
endloop
endfacet
facet normal 0.81 0.38 0.45
outer loop
vertex 74 48 268
vertex 72 47 272
vertex 78 37 270
endloop
endfacet
facet normal 0.81 0.38 0.45
outer loop
vertex 78 37 270
vertex 72 47 272
vertex 76 36 274
endloop
endfacet
facet normal 0.94 -0.25 0.23
outer loop
vertex 79 35 264
vertex 80 38 264
vertex 78 37 270
endloop
endfacet
facet normal 0.94 -0.25 0.23
outer loop
vertex 78 37 270
vertex 77 34 270
vertex 79 35 264
endloop
endfacet
facet normal 0.91 -0.24 0.33
outer loop
vertex 76 33 274
vertex 77 34 270
vertex 78 37 270
endloop
endfacet
facet normal 0.91 -0.24 0.33
outer loop
vertex 78 37 270
vertex 76 36 274
vertex 76 33 274
endloop
endfacet
facet normal -0.87 -0.5 -0.03
outer loop
vertex -79 -40 262
vertex -77 -39 198
vertex -73 -50 262
endloop
endfacet
facet normal 0.87 0.49 -0.03
outer loop
vertex -45 -34 266
vertex -53 -25 198
vertex -51 -24 262
endloop
endfacet
facet normal 0.87 0.49 -0.03
outer loop
vertex -49 -32 202
vertex -53 -25 198
vertex -45 -34 266
endloop
endfacet
facet normal -0.33 -0.5 -0.8
outer loop
vertex -73 -41 198
vertex -70 -46 200
vertex -77 -39 198
endloop
endfacet
facet normal 0.48 -0.87 0.03
outer loop
vertex -67 -52 214
vertex -60 -45 278
vertex -67 -49 274
endloop
endfacet
facet normal -0.86 -0.51 -0.03
outer loop
vertex -73 -46 202
vertex -73 -50 262
vertex -77 -39 198
endloop
endfacet
facet normal -0.56 -0.63 -0.53
outer loop
vertex -77 -39 198
vertex -70 -46 200
vertex -73 -46 202
endloop
endfacet
facet normal 0.86 -0.43 -0.27
outer loop
vertex -46 -40 214
vertex -47 -38 208
vertex -46 -37 212
endloop
endfacet
facet normal 0.4 -0.91 0.04
outer loop
vertex -68 -50 270
vertex -70 -51 264
vertex -67 -52 214
endloop
endfacet
facet normal 0.44 -0.9 0.04
outer loop
vertex -67 -52 214
vertex -67 -49 274
vertex -68 -50 270
endloop
endfacet
facet normal -0.83 -0.56 -0.04
outer loop
vertex -70 -51 210
vertex -73 -50 262
vertex -71 -49 206
endloop
endfacet
facet normal -0.85 -0.53 -0.04
outer loop
vertex -73 -50 262
vertex -73 -46 202
vertex -71 -49 206
endloop
endfacet
facet normal -0.5 -0.76 -0.41
outer loop
vertex -71 -49 206
vertex -73 -46 202
vertex -70 -46 200
endloop
endfacet
facet normal 0.19 -0.93 -0.3
outer loop
vertex -67 -52 214
vertex -70 -51 210
vertex -68 -50 208
endloop
endfacet
facet normal 0.6 0.04 -0.8
outer loop
vertex -49 -34 200
vertex -52 -29 198
vertex -53 -25 198
endloop
endfacet
facet normal 0.83 0.17 -0.53
outer loop
vertex -49 -34 200
vertex -53 -25 198
vertex -49 -32 202
endloop
endfacet
facet normal 0.59 -0.81 0.04
outer loop
vertex -47 -38 270
vertex -46 -40 214
vertex -46 -37 264
endloop
endfacet
facet normal 0.56 -0.83 0.04
outer loop
vertex -47 -38 270
vertex -49 -39 274
vertex -46 -40 214
endloop
endfacet
facet normal 0.9 -0.39 0.2
outer loop
vertex -46 -37 264
vertex -45 -34 266
vertex -47 -38 270
endloop
endfacet
facet normal 0.9 0.44 -0.03
outer loop
vertex -45 -34 266
vertex -46 -37 212
vertex -48 -33 204
endloop
endfacet
facet normal 0.88 0.47 -0.03
outer loop
vertex -49 -32 202
vertex -45 -34 266
vertex -48 -33 204
endloop
endfacet
facet normal 0.91 0.05 -0.41
outer loop
vertex -48 -33 204
vertex -49 -34 200
vertex -49 -32 202
endloop
endfacet
facet normal -0.76 -0.56 0.31
outer loop
vertex -71 -49 270
vertex -79 -40 268
vertex -73 -50 264
endloop
endfacet
facet normal 0.51 -0.86 0.03
outer loop
vertex -46 -40 214
vertex -49 -39 274
vertex -56 -43 278
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -51 -24 268
vertex -45 -34 266
vertex -51 -24 262
endloop
endfacet
facet normal -0.21 -0.79 0.58
outer loop
vertex -66 -46 278
vertex -69 -48 274
vertex -67 -49 274
endloop
endfacet
facet normal 0.17 -0.83 0.53
outer loop
vertex -66 -46 278
vertex -67 -49 274
vertex -60 -45 278
endloop
endfacet
facet normal 0.83 0.41 0.37
outer loop
vertex -45 -34 266
vertex -51 -24 268
vertex -48 -36 276
endloop
endfacet
facet normal 0.91 -0.33 0.25
outer loop
vertex -48 -36 276
vertex -47 -38 270
vertex -45 -34 266
endloop
endfacet
facet normal 0.86 -0.43 0.27
outer loop
vertex -49 -39 274
vertex -47 -38 270
vertex -48 -36 276
endloop
endfacet
facet normal -0.22 -0.25 0.94
outer loop
vertex -70 -35 280
vertex -66 -46 278
vertex -61 -43 280
endloop
endfacet
facet normal 0.15 -0.71 0.69
outer loop
vertex -61 -43 280
vertex -66 -46 278
vertex -60 -45 278
endloop
endfacet
facet normal 0.77 0.45 0.45
outer loop
vertex -53 -25 272
vertex -48 -36 276
vertex -51 -24 268
endloop
endfacet
facet normal 0.32 0.07 0.94
outer loop
vertex -52 -38 278
vertex -60 -29 280
vertex -57 -41 280
endloop
endfacet
facet normal 0.42 0.16 0.89
outer loop
vertex -52 -38 278
vertex -48 -36 276
vertex -60 -29 280
endloop
endfacet
facet normal 0.54 -0.48 0.69
outer loop
vertex -57 -41 280
vertex -56 -43 278
vertex -52 -38 278
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -67 -52 214
vertex -70 -51 264
vertex -73 -50 262
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -73 -50 262
vertex -70 -51 210
vertex -67 -52 214
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -73 -50 262
vertex -70 -51 264
vertex -73 -50 264
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -79 -40 268
vertex -73 -50 262
vertex -73 -50 264
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -79 -40 262
vertex -73 -50 262
vertex -79 -40 268
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -46 -37 212
vertex -45 -34 266
vertex -46 -37 264
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -46 -37 264
vertex -46 -40 214
vertex -46 -37 212
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -77 -39 198
vertex -53 -25 198
vertex -52 -29 198
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -52 -29 198
vertex -73 -41 198
vertex -77 -39 198
endloop
endfacet
facet normal 0.47 -0.82 -0.32
outer loop
vertex -68 -50 208
vertex -47 -38 208
vertex -46 -40 214
endloop
endfacet
facet normal 0.47 -0.82 -0.32
outer loop
vertex -68 -50 208
vertex -46 -40 214
vertex -67 -52 214
endloop
endfacet
facet normal 0.05 -0.91 -0.41
outer loop
vertex -68 -50 208
vertex -71 -49 206
vertex -70 -46 200
endloop
endfacet
facet normal 0.05 -0.91 -0.41
outer loop
vertex -70 -51 210
vertex -71 -49 206
vertex -68 -50 208
endloop
endfacet
facet normal 0.45 -0.77 -0.45
outer loop
vertex -47 -38 208
vertex -68 -50 208
vertex -49 -34 200
endloop
endfacet
facet normal 0.45 -0.77 -0.45
outer loop
vertex -49 -34 200
vertex -68 -50 208
vertex -70 -46 200
endloop
endfacet
facet normal 0.16 -0.27 -0.95
outer loop
vertex -73 -41 198
vertex -52 -29 198
vertex -49 -34 200
endloop
endfacet
facet normal 0.16 -0.27 -0.95
outer loop
vertex -70 -46 200
vertex -73 -41 198
vertex -49 -34 200
endloop
endfacet
facet normal 0.91 -0.24 -0.33
outer loop
vertex -47 -38 208
vertex -49 -34 200
vertex -48 -33 204
endloop
endfacet
facet normal 0.91 -0.24 -0.33
outer loop
vertex -48 -33 204
vertex -46 -37 212
vertex -47 -38 208
endloop
endfacet
facet normal -0.74 -0.51 0.45
outer loop
vertex -77 -39 272
vertex -79 -40 268
vertex -71 -49 270
endloop
endfacet
facet normal -0.74 -0.51 0.45
outer loop
vertex -71 -49 270
vertex -69 -48 274
vertex -77 -39 272
endloop
endfacet
facet normal -0.25 -0.94 0.23
outer loop
vertex -73 -50 264
vertex -70 -51 264
vertex -71 -49 270
endloop
endfacet
facet normal -0.25 -0.94 0.23
outer loop
vertex -70 -51 264
vertex -68 -50 270
vertex -71 -49 270
endloop
endfacet
facet normal -0.24 -0.91 0.33
outer loop
vertex -71 -49 270
vertex -68 -50 270
vertex -67 -49 274
endloop
endfacet
facet normal -0.24 -0.91 0.33
outer loop
vertex -67 -49 274
vertex -69 -48 274
vertex -71 -49 270
endloop
endfacet
facet normal 0.5 -0.87 0.03
outer loop
vertex -67 -52 214
vertex -46 -40 214
vertex -56 -43 278
endloop
endfacet
facet normal 0.5 -0.87 0.03
outer loop
vertex -56 -43 278
vertex -60 -45 278
vertex -67 -52 214
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -77 -39 272
vertex -69 -48 274
vertex -66 -46 278
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -66 -46 278
vertex -70 -35 280
vertex -77 -39 272
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -61 -43 280
vertex -60 -29 280
vertex -70 -35 280
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -57 -41 280
vertex -60 -29 280
vertex -61 -43 280
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -60 -45 278
vertex -56 -43 278
vertex -61 -43 280
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -61 -43 280
vertex -56 -43 278
vertex -57 -41 280
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -53 -25 272
vertex -77 -39 198
vertex -79 -40 262
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -51 -24 262
vertex -53 -25 198
vertex -53 -25 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -53 -25 272
vertex -53 -25 198
vertex -77 -39 198
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -79 -40 262
vertex -79 -40 268
vertex -53 -25 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -70 -35 280
vertex -60 -29 280
vertex -53 -25 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -53 -25 272
vertex -79 -40 268
vertex -77 -39 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -53 -25 272
vertex -51 -24 268
vertex -51 -24 262
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -77 -39 272
vertex -70 -35 280
vertex -53 -25 272
endloop
endfacet
facet normal 0.55 0.45 0.7
outer loop
vertex -60 -29 280
vertex -48 -36 276
vertex -53 -25 272
endloop
endfacet
facet normal 0.63 -0.56 0.53
outer loop
vertex -49 -39 274
vertex -48 -36 276
vertex -52 -38 278
endloop
endfacet
facet normal 0.63 -0.56 0.53
outer loop
vertex -52 -38 278
vertex -56 -43 278
vertex -49 -39 274
endloop
endfacet
facet normal -0.87 -0.49 -0.03
outer loop
vertex 46 32 262
vertex 40 43 266
vertex 48 33 198
endloop
endfacet
facet normal 0.83 0.56 -0.03
outer loop
vertex 68 59 266
vertex 66 58 206
vertex 65 59 210
endloop
endfacet
facet normal 0.85 0.53 -0.03
outer loop
vertex 68 54 202
vertex 66 58 206
vertex 68 59 266
endloop
endfacet
facet normal 0.86 0.51 -0.03
outer loop
vertex 68 59 266
vertex 72 47 198
vertex 68 54 202
endloop
endfacet
facet normal -0.56 0.83 0.04
outer loop
vertex 41 45 266
vertex 44 47 274
vertex 41 48 214
endloop
endfacet
facet normal -0.9 -0.44 -0.03
outer loop
vertex 43 42 204
vertex 40 43 266
vertex 41 45 212
endloop
endfacet
facet normal -0.88 -0.47 -0.03
outer loop
vertex 44 40 202
vertex 40 43 266
vertex 43 42 204
endloop
endfacet
facet normal -0.87 -0.49 -0.03
outer loop
vertex 44 40 202
vertex 48 33 198
vertex 40 43 266
endloop
endfacet
facet normal -0.19 0.93 -0.3
outer loop
vertex 62 60 214
vertex 65 59 210
vertex 63 58 208
endloop
endfacet
facet normal -0.86 0.43 -0.27
outer loop
vertex 42 46 208
vertex 41 45 212
vertex 41 48 214
endloop
endfacet
facet normal 0.86 0.51 -0.03
outer loop
vertex 74 48 262
vertex 72 47 198
vertex 68 59 266
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 68 59 266
vertex 74 48 268
vertex 74 48 262
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 46 32 268
vertex 40 43 266
vertex 46 32 262
endloop
endfacet
facet normal -0.91 -0.05 -0.41
outer loop
vertex 44 43 200
vertex 44 40 202
vertex 43 42 204
endloop
endfacet
facet normal -0.6 -0.04 -0.8
outer loop
vertex 47 38 198
vertex 48 33 198
vertex 44 43 200
endloop
endfacet
facet normal -0.83 -0.17 -0.53
outer loop
vertex 48 33 198
vertex 44 40 202
vertex 44 43 200
endloop
endfacet
facet normal -0.79 0.21 0.58
outer loop
vertex 44 47 274
vertex 43 45 274
vertex 47 47 278
endloop
endfacet
facet normal 0.33 0.5 -0.8
outer loop
vertex 72 47 198
vertex 68 50 198
vertex 65 55 200
endloop
endfacet
facet normal 0.56 0.63 -0.53
outer loop
vertex 65 55 200
vertex 68 54 202
vertex 72 47 198
endloop
endfacet
facet normal 0.5 0.76 -0.41
outer loop
vertex 66 58 206
vertex 68 54 202
vertex 65 55 200
endloop
endfacet
facet normal -0.44 0.9 0.04
outer loop
vertex 62 57 274
vertex 65 59 266
vertex 62 60 214
endloop
endfacet
facet normal -0.48 0.87 0.03
outer loop
vertex 62 60 214
vertex 55 53 278
vertex 62 57 274
endloop
endfacet
facet normal -0.63 0.56 0.53
outer loop
vertex 44 47 274
vertex 47 47 278
vertex 51 51 278
endloop
endfacet
facet normal -0.51 0.86 0.03
outer loop
vertex 41 48 214
vertex 44 47 274
vertex 51 51 278
endloop
endfacet
facet normal -0.15 0.71 0.69
outer loop
vertex 61 55 278
vertex 55 53 278
vertex 56 52 280
endloop
endfacet
facet normal -0.17 0.83 0.53
outer loop
vertex 61 55 278
vertex 62 57 274
vertex 55 53 278
endloop
endfacet
facet normal 0.22 0.25 0.94
outer loop
vertex 56 52 280
vertex 65 43 280
vertex 61 55 278
endloop
endfacet
facet normal -0.54 0.48 0.69
outer loop
vertex 52 50 280
vertex 51 51 278
vertex 47 47 278
endloop
endfacet
facet normal -0.32 -0.07 0.94
outer loop
vertex 52 50 280
vertex 47 47 278
vertex 55 37 280
endloop
endfacet
facet normal 0.21 0.79 0.58
outer loop
vertex 62 57 274
vertex 61 55 278
vertex 64 57 274
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 65 59 266
vertex 65 59 210
vertex 62 60 214
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 68 59 266
vertex 65 59 210
vertex 65 59 266
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 40 43 266
vertex 41 45 266
vertex 41 45 212
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 41 45 212
vertex 41 45 266
vertex 41 48 214
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 72 47 198
vertex 48 33 198
vertex 68 50 198
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 68 50 198
vertex 48 33 198
vertex 47 38 198
endloop
endfacet
facet normal -0.47 0.82 -0.32
outer loop
vertex 62 60 214
vertex 63 58 208
vertex 42 46 208
endloop
endfacet
facet normal -0.47 0.82 -0.32
outer loop
vertex 41 48 214
vertex 62 60 214
vertex 42 46 208
endloop
endfacet
facet normal -0.91 0.24 0.33
outer loop
vertex 43 45 274
vertex 41 45 266
vertex 40 43 266
endloop
endfacet
facet normal -0.91 0.24 0.33
outer loop
vertex 44 47 274
vertex 41 45 266
vertex 43 45 274
endloop
endfacet
facet normal -0.81 -0.38 0.45
outer loop
vertex 43 45 274
vertex 46 32 268
vertex 48 33 272
endloop
endfacet
facet normal -0.81 -0.38 0.45
outer loop
vertex 40 43 266
vertex 46 32 268
vertex 43 45 274
endloop
endfacet
facet normal -0.91 0.24 -0.33
outer loop
vertex 43 42 204
vertex 41 45 212
vertex 44 43 200
endloop
endfacet
facet normal -0.91 0.24 -0.33
outer loop
vertex 41 45 212
vertex 42 46 208
vertex 44 43 200
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex 47 47 278
vertex 48 33 272
vertex 55 37 280
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex 47 47 278
vertex 43 45 274
vertex 48 33 272
endloop
endfacet
facet normal -0.16 0.27 -0.95
outer loop
vertex 65 55 200
vertex 68 50 198
vertex 47 38 198
endloop
endfacet
facet normal -0.16 0.27 -0.95
outer loop
vertex 47 38 198
vertex 44 43 200
vertex 65 55 200
endloop
endfacet
facet normal -0.45 0.77 -0.45
outer loop
vertex 65 55 200
vertex 44 43 200
vertex 42 46 208
endloop
endfacet
facet normal -0.45 0.77 -0.45
outer loop
vertex 65 55 200
vertex 42 46 208
vertex 63 58 208
endloop
endfacet
facet normal -0.05 0.91 -0.41
outer loop
vertex 65 55 200
vertex 65 59 210
vertex 66 58 206
endloop
endfacet
facet normal -0.05 0.91 -0.41
outer loop
vertex 65 55 200
vertex 63 58 208
vertex 65 59 210
endloop
endfacet
facet normal -0.5 0.87 0.03
outer loop
vertex 51 51 278
vertex 62 60 214
vertex 41 48 214
endloop
endfacet
facet normal -0.5 0.87 0.03
outer loop
vertex 51 51 278
vertex 55 53 278
vertex 62 60 214
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 55 53 278
vertex 51 51 278
vertex 52 50 280
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 56 52 280
vertex 55 53 278
vertex 52 50 280
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 55 37 280
vertex 65 43 280
vertex 52 50 280
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 52 50 280
vertex 65 43 280
vertex 56 52 280
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 46 32 262
vertex 48 33 198
vertex 72 47 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 72 47 198
vertex 74 48 262
vertex 72 47 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 72 47 272
vertex 48 33 198
vertex 72 47 198
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 72 47 272
vertex 46 32 268
vertex 46 32 262
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 55 37 280
vertex 48 33 272
vertex 72 47 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 72 47 272
vertex 74 48 262
vertex 74 48 268
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 48 33 272
vertex 46 32 268
vertex 72 47 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 72 47 272
vertex 65 43 280
vertex 55 37 280
endloop
endfacet
facet normal 0.74 0.51 0.45
outer loop
vertex 64 57 274
vertex 72 47 272
vertex 74 48 268
endloop
endfacet
facet normal 0.74 0.51 0.45
outer loop
vertex 64 57 274
vertex 74 48 268
vertex 68 59 266
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 65 43 280
vertex 72 47 272
vertex 64 57 274
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 64 57 274
vertex 61 55 278
vertex 65 43 280
endloop
endfacet
facet normal 0.24 0.91 0.33
outer loop
vertex 68 59 266
vertex 65 59 266
vertex 64 57 274
endloop
endfacet
facet normal 0.24 0.91 0.33
outer loop
vertex 65 59 266
vertex 62 57 274
vertex 64 57 274
endloop
endfacet
facet normal -0.87 -0.49 -0.03
outer loop
vertex -85 -29 266
vertex -77 -39 198
vertex -79 -40 262
endloop
endfacet
facet normal -0.6 -0.04 -0.8
outer loop
vertex -77 -34 198
vertex -77 -39 198
vertex -80 -29 200
endloop
endfacet
facet normal 0.83 0.56 -0.03
outer loop
vertex -57 -13 266
vertex -58 -16 204
vertex -60 -13 212
endloop
endfacet
facet normal -0.56 0.83 0.04
outer loop
vertex -84 -27 266
vertex -81 -25 274
vertex -83 -24 214
endloop
endfacet
facet normal -0.9 -0.44 -0.03
outer loop
vertex -83 -28 206
vertex -85 -29 266
vertex -84 -27 210
endloop
endfacet
facet normal -0.91 -0.05 -0.41
outer loop
vertex -83 -28 206
vertex -80 -29 200
vertex -81 -32 202
endloop
endfacet
facet normal -0.83 -0.17 -0.53
outer loop
vertex -81 -32 202
vertex -80 -29 200
vertex -77 -39 198
endloop
endfacet
facet normal -0.88 -0.47 -0.03
outer loop
vertex -81 -32 202
vertex -85 -29 266
vertex -83 -28 206
endloop
endfacet
facet normal -0.87 -0.49 -0.03
outer loop
vertex -77 -39 198
vertex -85 -29 266
vertex -81 -32 202
endloop
endfacet
facet normal 0.06 0.96 -0.27
outer loop
vertex -62 -12 214
vertex -60 -13 212
vertex -61 -14 208
endloop
endfacet
facet normal 0.86 0.51 -0.03
outer loop
vertex -51 -24 262
vertex -53 -25 198
vertex -57 -13 266
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -57 -13 266
vertex -51 -24 268
vertex -51 -24 262
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -79 -40 268
vertex -85 -29 266
vertex -79 -40 262
endloop
endfacet
facet normal -0.71 0.63 -0.3
outer loop
vertex -82 -26 208
vertex -84 -27 210
vertex -83 -24 214
endloop
endfacet
facet normal 0.33 0.5 -0.8
outer loop
vertex -53 -25 198
vertex -56 -22 198
vertex -59 -17 200
endloop
endfacet
facet normal -0.79 0.21 0.58
outer loop
vertex -81 -25 274
vertex -81 -27 274
vertex -78 -25 278
endloop
endfacet
facet normal 0.5 0.76 -0.41
outer loop
vertex -57 -18 202
vertex -59 -17 200
vertex -58 -16 204
endloop
endfacet
facet normal 0.56 0.63 -0.53
outer loop
vertex -53 -25 198
vertex -59 -17 200
vertex -57 -18 202
endloop
endfacet
facet normal 0.85 0.53 -0.03
outer loop
vertex -57 -18 202
vertex -58 -16 204
vertex -57 -13 266
endloop
endfacet
facet normal 0.86 0.51 -0.03
outer loop
vertex -57 -13 266
vertex -53 -25 198
vertex -57 -18 202
endloop
endfacet
facet normal -0.63 0.56 0.53
outer loop
vertex -81 -25 274
vertex -78 -25 278
vertex -74 -21 278
endloop
endfacet
facet normal -0.51 0.86 0.03
outer loop
vertex -83 -24 214
vertex -81 -25 274
vertex -74 -21 278
endloop
endfacet
facet normal -0.44 0.9 0.04
outer loop
vertex -63 -15 274
vertex -60 -13 266
vertex -62 -12 214
endloop
endfacet
facet normal -0.48 0.87 0.03
outer loop
vertex -62 -12 214
vertex -70 -19 278
vertex -63 -15 274
endloop
endfacet
facet normal 0.22 0.25 0.94
outer loop
vertex -69 -20 280
vertex -60 -29 280
vertex -64 -17 278
endloop
endfacet
facet normal 0.21 0.79 0.58
outer loop
vertex -60 -15 274
vertex -63 -15 274
vertex -64 -17 278
endloop
endfacet
facet normal -0.15 0.71 0.69
outer loop
vertex -64 -17 278
vertex -70 -19 278
vertex -69 -20 280
endloop
endfacet
facet normal -0.17 0.83 0.53
outer loop
vertex -64 -17 278
vertex -63 -15 274
vertex -70 -19 278
endloop
endfacet
facet normal -0.54 0.48 0.69
outer loop
vertex -73 -22 280
vertex -74 -21 278
vertex -78 -25 278
endloop
endfacet
facet normal -0.32 -0.07 0.94
outer loop
vertex -73 -22 280
vertex -78 -25 278
vertex -70 -35 280
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -60 -13 266
vertex -60 -13 212
vertex -62 -12 214
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -57 -13 266
vertex -60 -13 212
vertex -60 -13 266
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -85 -29 266
vertex -84 -27 266
vertex -84 -27 210
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -84 -27 210
vertex -84 -27 266
vertex -83 -24 214
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -56 -22 198
vertex -53 -25 198
vertex -77 -39 198
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -56 -22 198
vertex -77 -39 198
vertex -77 -34 198
endloop
endfacet
facet normal -0.91 0.24 0.33
outer loop
vertex -81 -27 274
vertex -84 -27 266
vertex -85 -29 266
endloop
endfacet
facet normal -0.91 0.24 0.33
outer loop
vertex -81 -25 274
vertex -84 -27 266
vertex -81 -27 274
endloop
endfacet
facet normal -0.81 -0.38 0.45
outer loop
vertex -81 -27 274
vertex -79 -40 268
vertex -77 -39 272
endloop
endfacet
facet normal -0.81 -0.38 0.45
outer loop
vertex -85 -29 266
vertex -79 -40 268
vertex -81 -27 274
endloop
endfacet
facet normal -0.76 0.5 -0.41
outer loop
vertex -83 -28 206
vertex -84 -27 210
vertex -82 -26 208
endloop
endfacet
facet normal -0.76 0.5 -0.41
outer loop
vertex -82 -26 208
vertex -80 -29 200
vertex -83 -28 206
endloop
endfacet
facet normal -0.47 0.82 -0.32
outer loop
vertex -62 -12 214
vertex -61 -14 208
vertex -82 -26 208
endloop
endfacet
facet normal -0.47 0.82 -0.32
outer loop
vertex -83 -24 214
vertex -62 -12 214
vertex -82 -26 208
endloop
endfacet
facet normal -0.16 0.27 -0.95
outer loop
vertex -59 -17 200
vertex -56 -22 198
vertex -77 -34 198
endloop
endfacet
facet normal -0.16 0.27 -0.95
outer loop
vertex -77 -34 198
vertex -80 -29 200
vertex -59 -17 200
endloop
endfacet
facet normal 0.24 0.91 -0.33
outer loop
vertex -59 -17 200
vertex -61 -14 208
vertex -60 -13 212
endloop
endfacet
facet normal 0.24 0.91 -0.33
outer loop
vertex -59 -17 200
vertex -60 -13 212
vertex -58 -16 204
endloop
endfacet
facet normal -0.45 0.77 -0.45
outer loop
vertex -80 -29 200
vertex -82 -26 208
vertex -59 -17 200
endloop
endfacet
facet normal -0.45 0.77 -0.45
outer loop
vertex -59 -17 200
vertex -82 -26 208
vertex -61 -14 208
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -78 -25 278
vertex -77 -39 272
vertex -70 -35 280
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -78 -25 278
vertex -81 -27 274
vertex -77 -39 272
endloop
endfacet
facet normal -0.5 0.87 0.03
outer loop
vertex -74 -21 278
vertex -62 -12 214
vertex -83 -24 214
endloop
endfacet
facet normal -0.5 0.87 0.03
outer loop
vertex -74 -21 278
vertex -70 -19 278
vertex -62 -12 214
endloop
endfacet
facet normal 0.24 0.91 0.33
outer loop
vertex -57 -13 266
vertex -60 -13 266
vertex -63 -15 274
endloop
endfacet
facet normal 0.24 0.91 0.33
outer loop
vertex -63 -15 274
vertex -60 -15 274
vertex -57 -13 266
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -53 -25 198
vertex -51 -24 262
vertex -53 -25 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -53 -25 272
vertex -79 -40 268
vertex -79 -40 262
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -79 -40 262
vertex -77 -39 198
vertex -53 -25 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -77 -39 198
vertex -53 -25 198
vertex -53 -25 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -70 -35 280
vertex -77 -39 272
vertex -53 -25 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -53 -25 272
vertex -51 -24 262
vertex -51 -24 268
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -77 -39 272
vertex -79 -40 268
vertex -53 -25 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -53 -25 272
vertex -60 -29 280
vertex -70 -35 280
endloop
endfacet
facet normal 0.74 0.51 0.45
outer loop
vertex -57 -13 266
vertex -60 -15 274
vertex -53 -25 272
endloop
endfacet
facet normal 0.74 0.51 0.45
outer loop
vertex -53 -25 272
vertex -51 -24 268
vertex -57 -13 266
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex -53 -25 272
vertex -64 -17 278
vertex -60 -29 280
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex -60 -15 274
vertex -64 -17 278
vertex -53 -25 272
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -70 -19 278
vertex -74 -21 278
vertex -73 -22 280
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -69 -20 280
vertex -70 -19 278
vertex -73 -22 280
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -70 -35 280
vertex -60 -29 280
vertex -73 -22 280
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -73 -22 280
vertex -60 -29 280
vertex -69 -20 280
endloop
endfacet
facet normal -0.57 0.82 -0.08
outer loop
vertex 49 50 258
vertex 45 46 240
vertex 46 48 262
endloop
endfacet
facet normal -0.42 0.9 -0.08
outer loop
vertex 56 54 258
vertex 60 56 262
vertex 63 56 240
endloop
endfacet
facet normal 0.42 -0.9 -0.08
outer loop
vertex 60 24 262
vertex 57 25 240
vertex 63 26 258
endloop
endfacet
facet normal -0.68 0.7 0.24
outer loop
vertex 49 50 272
vertex 46 48 268
vertex 45 46 274
endloop
endfacet
facet normal -0.27 0.93 0.24
outer loop
vertex 60 56 268
vertex 56 54 272
vertex 63 56 274
endloop
endfacet
facet normal 0.57 -0.82 -0.08
outer loop
vertex 70 30 258
vertex 75 35 240
vertex 74 32 262
endloop
endfacet
facet normal 0.68 -0.7 0.24
outer loop
vertex 75 35 274
vertex 70 30 272
vertex 74 32 268
endloop
endfacet
facet normal 0.27 -0.93 0.24
outer loop
vertex 57 25 274
vertex 60 24 268
vertex 63 26 272
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 63 56 274
vertex 45 46 274
vertex 57 25 274
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 57 25 274
vertex 75 35 274
vertex 63 56 274
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 45 46 240
vertex 57 25 240
vertex 57 25 274
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 57 25 274
vertex 45 46 274
vertex 45 46 240
endloop
endfacet
facet normal -0.5 0.86 -0.11
outer loop
vertex 63 56 240
vertex 45 46 240
vertex 56 54 258
endloop
endfacet
facet normal -0.5 0.86 -0.11
outer loop
vertex 45 46 240
vertex 49 50 258
vertex 56 54 258
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 45 46 240
vertex 45 46 274
vertex 46 48 268
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 46 48 262
vertex 45 46 240
vertex 46 48 268
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 63 56 274
vertex 75 35 274
vertex 75 35 240
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 63 56 240
vertex 63 56 274
vertex 75 35 240
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 75 35 240
vertex 57 25 240
vertex 45 46 240
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 75 35 240
vertex 45 46 240
vertex 63 56 240
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 49 50 272
vertex 45 46 274
vertex 63 56 274
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 63 56 274
vertex 56 54 272
vertex 49 50 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 60 56 262
vertex 56 54 258
vertex 60 56 268
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 60 56 268
vertex 49 50 258
vertex 46 48 262
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 46 48 262
vertex 46 48 268
vertex 60 56 268
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 60 56 268
vertex 56 54 258
vertex 49 50 258
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 46 48 268
vertex 49 50 272
vertex 60 56 268
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 60 56 268
vertex 49 50 272
vertex 56 54 272
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 60 56 268
vertex 63 56 274
vertex 63 56 240
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 63 56 240
vertex 60 56 262
vertex 60 56 268
endloop
endfacet
facet normal 0.5 -0.86 -0.11
outer loop
vertex 57 25 240
vertex 75 35 240
vertex 70 30 258
endloop
endfacet
facet normal 0.5 -0.86 -0.11
outer loop
vertex 70 30 258
vertex 63 26 258
vertex 57 25 240
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 60 24 268
vertex 57 25 274
vertex 57 25 240
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 60 24 268
vertex 57 25 240
vertex 60 24 262
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 74 32 268
vertex 75 35 240
vertex 75 35 274
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 74 32 262
vertex 75 35 240
vertex 74 32 268
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 75 35 274
vertex 57 25 274
vertex 63 26 272
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 63 26 272
vertex 70 30 272
vertex 75 35 274
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 63 26 272
vertex 60 24 268
vertex 60 24 262
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 60 24 262
vertex 63 26 258
vertex 63 26 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 63 26 272
vertex 70 30 258
vertex 74 32 262
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 63 26 258
vertex 70 30 258
vertex 63 26 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 74 32 262
vertex 74 32 268
vertex 63 26 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 63 26 272
vertex 74 32 268
vertex 70 30 272
endloop
endfacet
facet normal -0.57 0.82 -0.08
outer loop
vertex -75 -22 258
vertex -80 -26 240
vertex -79 -24 262
endloop
endfacet
facet normal -0.42 0.9 -0.08
outer loop
vertex -68 -18 258
vertex -65 -16 262
vertex -62 -16 240
endloop
endfacet
facet normal 0.42 -0.9 -0.08
outer loop
vertex -65 -48 262
vertex -68 -47 240
vertex -61 -46 258
endloop
endfacet
facet normal -0.68 0.7 0.24
outer loop
vertex -75 -22 272
vertex -79 -24 268
vertex -80 -26 274
endloop
endfacet
facet normal -0.27 0.93 0.24
outer loop
vertex -65 -16 268
vertex -68 -18 272
vertex -62 -16 274
endloop
endfacet
facet normal 0.57 -0.82 -0.08
outer loop
vertex -54 -42 258
vertex -50 -37 240
vertex -51 -40 262
endloop
endfacet
facet normal 0.68 -0.7 0.24
outer loop
vertex -50 -37 274
vertex -54 -42 272
vertex -51 -40 268
endloop
endfacet
facet normal 0.27 -0.93 0.24
outer loop
vertex -68 -47 274
vertex -65 -48 268
vertex -61 -46 272
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -62 -16 274
vertex -80 -26 274
vertex -68 -47 274
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -68 -47 274
vertex -50 -37 274
vertex -62 -16 274
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -80 -26 240
vertex -68 -47 240
vertex -68 -47 274
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -68 -47 274
vertex -80 -26 274
vertex -80 -26 240
endloop
endfacet
facet normal -0.5 0.86 -0.11
outer loop
vertex -62 -16 240
vertex -80 -26 240
vertex -68 -18 258
endloop
endfacet
facet normal -0.5 0.86 -0.11
outer loop
vertex -80 -26 240
vertex -75 -22 258
vertex -68 -18 258
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -80 -26 240
vertex -80 -26 274
vertex -79 -24 268
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -79 -24 262
vertex -80 -26 240
vertex -79 -24 268
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -62 -16 274
vertex -50 -37 274
vertex -50 -37 240
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -62 -16 240
vertex -62 -16 274
vertex -50 -37 240
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -50 -37 240
vertex -68 -47 240
vertex -80 -26 240
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -50 -37 240
vertex -80 -26 240
vertex -62 -16 240
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -75 -22 272
vertex -80 -26 274
vertex -62 -16 274
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -62 -16 274
vertex -68 -18 272
vertex -75 -22 272
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -65 -16 262
vertex -68 -18 258
vertex -65 -16 268
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -65 -16 268
vertex -75 -22 258
vertex -79 -24 262
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -79 -24 262
vertex -79 -24 268
vertex -65 -16 268
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -65 -16 268
vertex -68 -18 258
vertex -75 -22 258
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -79 -24 268
vertex -75 -22 272
vertex -65 -16 268
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -65 -16 268
vertex -75 -22 272
vertex -68 -18 272
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -65 -16 268
vertex -62 -16 274
vertex -62 -16 240
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -62 -16 240
vertex -65 -16 262
vertex -65 -16 268
endloop
endfacet
facet normal 0.5 -0.86 -0.11
outer loop
vertex -68 -47 240
vertex -50 -37 240
vertex -54 -42 258
endloop
endfacet
facet normal 0.5 -0.86 -0.11
outer loop
vertex -54 -42 258
vertex -61 -46 258
vertex -68 -47 240
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -65 -48 268
vertex -68 -47 274
vertex -68 -47 240
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -65 -48 268
vertex -68 -47 240
vertex -65 -48 262
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -51 -40 268
vertex -50 -37 240
vertex -50 -37 274
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -51 -40 262
vertex -50 -37 240
vertex -51 -40 268
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -50 -37 274
vertex -68 -47 274
vertex -61 -46 272
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -61 -46 272
vertex -54 -42 272
vertex -50 -37 274
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -61 -46 272
vertex -65 -48 268
vertex -65 -48 262
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -65 -48 262
vertex -61 -46 258
vertex -61 -46 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -61 -46 272
vertex -54 -42 258
vertex -51 -40 262
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -61 -46 258
vertex -54 -42 258
vertex -61 -46 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -51 -40 262
vertex -51 -40 268
vertex -61 -46 272
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -61 -46 272
vertex -51 -40 268
vertex -54 -42 272
endloop
endfacet
facet normal 0.7 0.68 -0.24
outer loop
vertex 70 51 206
vertex 65 55 204
vertex 68 54 210
endloop
endfacet
facet normal -0.93 -0.27 -0.24
outer loop
vertex 46 37 206
vertex 44 40 210
vertex 44 43 204
endloop
endfacet
facet normal 0.9 0.42 0.08
outer loop
vertex 76 40 216
vertex 74 44 220
vertex 75 38 238
endloop
endfacet
facet normal 0.82 0.57 0.08
outer loop
vertex 68 54 216
vertex 65 55 238
vertex 70 51 220
endloop
endfacet
facet normal 0.93 0.27 -0.24
outer loop
vertex 76 40 210
vertex 75 38 204
vertex 74 44 206
endloop
endfacet
facet normal -0.7 -0.68 -0.24
outer loop
vertex 54 26 204
vertex 52 26 210
vertex 50 30 206
endloop
endfacet
facet normal -0.9 -0.42 0.08
outer loop
vertex 44 40 216
vertex 46 37 220
vertex 44 43 238
endloop
endfacet
facet normal -0.82 -0.57 0.08
outer loop
vertex 54 26 238
vertex 50 30 220
vertex 52 26 216
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 75 38 238
vertex 54 26 238
vertex 75 38 204
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 75 38 204
vertex 54 26 238
vertex 54 26 204
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 75 38 204
vertex 54 26 204
vertex 44 43 204
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 44 43 204
vertex 65 55 204
vertex 75 38 204
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 65 55 238
vertex 65 55 204
vertex 44 43 204
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 44 43 204
vertex 44 43 238
vertex 65 55 238
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 68 54 210
vertex 65 55 204
vertex 65 55 238
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 65 55 238
vertex 68 54 216
vertex 68 54 210
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 65 55 238
vertex 54 26 238
vertex 75 38 238
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 44 43 238
vertex 54 26 238
vertex 65 55 238
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 75 38 238
vertex 75 38 204
vertex 76 40 216
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 76 40 216
vertex 75 38 204
vertex 76 40 210
endloop
endfacet
facet normal 0.86 0.5 0.11
outer loop
vertex 70 51 220
vertex 65 55 238
vertex 75 38 238
endloop
endfacet
facet normal 0.86 0.5 0.11
outer loop
vertex 75 38 238
vertex 74 44 220
vertex 70 51 220
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 74 44 206
vertex 70 51 206
vertex 68 54 210
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 68 54 210
vertex 68 54 216
vertex 74 44 206
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 74 44 206
vertex 76 40 216
vertex 76 40 210
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 68 54 216
vertex 70 51 220
vertex 74 44 206
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 74 44 220
vertex 76 40 216
vertex 74 44 206
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 74 44 206
vertex 70 51 220
vertex 74 44 220
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 74 44 206
vertex 75 38 204
vertex 65 55 204
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 65 55 204
vertex 70 51 206
vertex 74 44 206
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex 44 43 204
vertex 54 26 204
vertex 50 30 206
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex 50 30 206
vertex 46 37 206
vertex 44 43 204
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 44 40 216
vertex 44 43 238
vertex 44 43 204
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 44 43 204
vertex 44 40 210
vertex 44 40 216
endloop
endfacet
facet normal -0.86 -0.5 0.11
outer loop
vertex 50 30 220
vertex 54 26 238
vertex 44 43 238
endloop
endfacet
facet normal -0.86 -0.5 0.11
outer loop
vertex 44 43 238
vertex 46 37 220
vertex 50 30 220
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 52 26 216
vertex 50 30 206
vertex 52 26 210
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 44 40 210
vertex 46 37 206
vertex 52 26 216
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 52 26 216
vertex 44 40 216
vertex 44 40 210
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 46 37 206
vertex 50 30 206
vertex 52 26 216
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 46 37 220
vertex 44 40 216
vertex 52 26 216
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 52 26 216
vertex 50 30 220
vertex 46 37 220
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 54 26 204
vertex 54 26 238
vertex 52 26 216
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 52 26 216
vertex 52 26 210
vertex 54 26 204
endloop
endfacet
facet normal 0.7 0.68 -0.24
outer loop
vertex -55 -21 206
vertex -59 -17 204
vertex -57 -18 210
endloop
endfacet
facet normal -0.93 -0.27 -0.24
outer loop
vertex -79 -35 206
vertex -81 -32 210
vertex -80 -29 204
endloop
endfacet
facet normal 0.9 0.42 0.08
outer loop
vertex -49 -32 216
vertex -51 -28 220
vertex -49 -34 238
endloop
endfacet
facet normal 0.82 0.57 0.08
outer loop
vertex -57 -18 216
vertex -59 -17 238
vertex -55 -21 220
endloop
endfacet
facet normal 0.93 0.27 -0.24
outer loop
vertex -49 -32 210
vertex -49 -34 204
vertex -51 -28 206
endloop
endfacet
facet normal -0.7 -0.68 -0.24
outer loop
vertex -70 -46 204
vertex -73 -46 210
vertex -75 -42 206
endloop
endfacet
facet normal -0.9 -0.42 0.08
outer loop
vertex -81 -32 216
vertex -79 -35 220
vertex -80 -29 238
endloop
endfacet
facet normal -0.82 -0.57 0.08
outer loop
vertex -70 -46 238
vertex -75 -42 220
vertex -73 -46 216
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -49 -34 238
vertex -70 -46 238
vertex -49 -34 204
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -49 -34 204
vertex -70 -46 238
vertex -70 -46 204
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -49 -34 204
vertex -70 -46 204
vertex -80 -29 204
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -80 -29 204
vertex -59 -17 204
vertex -49 -34 204
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -59 -17 238
vertex -59 -17 204
vertex -80 -29 204
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -80 -29 204
vertex -80 -29 238
vertex -59 -17 238
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -57 -18 210
vertex -59 -17 204
vertex -59 -17 238
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -59 -17 238
vertex -57 -18 216
vertex -57 -18 210
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -59 -17 238
vertex -70 -46 238
vertex -49 -34 238
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -80 -29 238
vertex -70 -46 238
vertex -59 -17 238
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -49 -34 238
vertex -49 -34 204
vertex -49 -32 216
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -49 -32 216
vertex -49 -34 204
vertex -49 -32 210
endloop
endfacet
facet normal 0.86 0.5 0.11
outer loop
vertex -55 -21 220
vertex -59 -17 238
vertex -49 -34 238
endloop
endfacet
facet normal 0.86 0.5 0.11
outer loop
vertex -49 -34 238
vertex -51 -28 220
vertex -55 -21 220
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -51 -28 206
vertex -55 -21 206
vertex -57 -18 210
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -57 -18 210
vertex -57 -18 216
vertex -51 -28 206
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -51 -28 206
vertex -49 -32 216
vertex -49 -32 210
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -57 -18 216
vertex -55 -21 220
vertex -51 -28 206
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -51 -28 220
vertex -49 -32 216
vertex -51 -28 206
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -51 -28 206
vertex -55 -21 220
vertex -51 -28 220
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex -51 -28 206
vertex -49 -34 204
vertex -59 -17 204
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex -59 -17 204
vertex -55 -21 206
vertex -51 -28 206
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -80 -29 204
vertex -70 -46 204
vertex -75 -42 206
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -75 -42 206
vertex -79 -35 206
vertex -80 -29 204
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -81 -32 216
vertex -80 -29 238
vertex -80 -29 204
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -80 -29 204
vertex -81 -32 210
vertex -81 -32 216
endloop
endfacet
facet normal -0.86 -0.5 0.11
outer loop
vertex -75 -42 220
vertex -70 -46 238
vertex -80 -29 238
endloop
endfacet
facet normal -0.86 -0.5 0.11
outer loop
vertex -80 -29 238
vertex -79 -35 220
vertex -75 -42 220
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -73 -46 216
vertex -75 -42 206
vertex -73 -46 210
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -81 -32 210
vertex -79 -35 206
vertex -73 -46 216
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -73 -46 216
vertex -81 -32 216
vertex -81 -32 210
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -79 -35 206
vertex -75 -42 206
vertex -73 -46 216
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -79 -35 220
vertex -81 -32 216
vertex -73 -46 216
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -73 -46 216
vertex -75 -42 220
vertex -79 -35 220
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -70 -46 204
vertex -70 -46 238
vertex -73 -46 216
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -73 -46 216
vertex -73 -46 210
vertex -70 -46 204
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 67 60 150
vertex 69 60 220
vertex 69 60 150
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 81 39 220
vertex 81 36 150
vertex 81 39 150
endloop
endfacet
facet normal 0.78 -0.62 0.02
outer loop
vertex 79 35 196
vertex 81 36 150
vertex 81 39 220
endloop
endfacet
facet normal 0.5 -0.86 0.08
outer loop
vertex 81 39 220
vertex 52 22 220
vertex 79 35 196
endloop
endfacet
facet normal -0.2 0.4 0.89
outer loop
vertex 73 53 226
vertex 71 56 224
vertex 45 39 226
endloop
endfacet
facet normal 0.49 -0.87 0.08
outer loop
vertex 55 21 194
vertex 79 35 196
vertex 52 22 220
endloop
endfacet
facet normal -0.5 0.86 0.08
outer loop
vertex 65 59 196
vertex 40 43 220
vertex 69 60 220
endloop
endfacet
facet normal -0.5 0.86 0.08
outer loop
vertex 41 45 194
vertex 40 43 220
vertex 65 59 196
endloop
endfacet
facet normal -0.15 0.99 0.02
outer loop
vertex 69 60 220
vertex 67 60 150
vertex 65 59 196
endloop
endfacet
facet normal 0.25 -0.37 0.89
outer loop
vertex 79 42 224
vertex 77 46 226
vertex 51 28 226
endloop
endfacet
facet normal -0.15 -0.56 0.82
outer loop
vertex 51 28 226
vertex 48 29 226
vertex 50 25 224
endloop
endfacet
facet normal -0.56 0.15 0.82
outer loop
vertex 45 39 226
vertex 42 39 224
vertex 44 36 226
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 52 22 150
vertex 40 43 150
vertex 41 45 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 52 22 150
vertex 81 36 150
vertex 55 21 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 69 60 150
vertex 81 39 150
vertex 52 22 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 41 45 150
vertex 67 60 150
vertex 52 22 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 52 22 150
vertex 67 60 150
vertex 69 60 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 52 22 150
vertex 81 39 150
vertex 81 36 150
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 41 45 150
vertex 40 43 150
vertex 40 43 220
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 40 43 220
vertex 41 45 194
vertex 41 45 150
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 40 43 220
vertex 71 56 224
vertex 69 60 220
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 45 39 226
vertex 71 56 224
vertex 40 43 220
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex 40 43 220
vertex 42 39 224
vertex 45 39 226
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 52 22 220
vertex 52 22 150
vertex 55 21 194
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 55 21 194
vertex 52 22 150
vertex 55 21 150
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 55 21 150
vertex 81 36 150
vertex 55 21 194
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 81 36 150
vertex 79 35 196
vertex 55 21 194
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 65 59 196
vertex 67 60 150
vertex 41 45 150
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 41 45 150
vertex 41 45 194
vertex 65 59 196
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 69 60 150
vertex 69 60 220
vertex 79 42 224
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 73 53 226
vertex 77 46 226
vertex 79 42 224
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 79 42 224
vertex 81 39 150
vertex 69 60 150
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 81 39 220
vertex 81 39 150
vertex 79 42 224
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 69 60 220
vertex 71 56 224
vertex 79 42 224
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 71 56 224
vertex 73 53 226
vertex 79 42 224
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 81 39 220
vertex 79 42 224
vertex 50 25 224
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 50 25 224
vertex 52 22 220
vertex 81 39 220
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex 50 25 224
vertex 79 42 224
vertex 51 28 226
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 40 43 150
vertex 52 22 150
vertex 44 36 226
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 44 36 226
vertex 52 22 150
vertex 52 22 220
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 44 36 226
vertex 40 43 220
vertex 40 43 150
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 42 39 224
vertex 40 43 220
vertex 44 36 226
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 52 22 220
vertex 50 25 224
vertex 44 36 226
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 44 36 226
vertex 50 25 224
vertex 48 29 226
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 51 28 226
vertex 77 46 226
vertex 44 36 226
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 44 36 226
vertex 77 46 226
vertex 73 53 226
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 44 36 226
vertex 73 53 226
vertex 45 39 226
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 44 36 226
vertex 48 29 226
vertex 51 28 226
endloop
endfacet
facet normal -0.25 0.37 0.89
outer loop
vertex -84 -34 224
vertex -82 -37 226
vertex -56 -19 226
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -86 -28 150
vertex -86 -30 150
vertex -86 -30 220
endloop
endfacet
facet normal -0.5 0.86 0.08
outer loop
vertex -84 -27 196
vertex -86 -30 220
vertex -57 -13 220
endloop
endfacet
facet normal -0.78 0.62 0.02
outer loop
vertex -86 -28 150
vertex -86 -30 220
vertex -84 -27 196
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -74 -51 220
vertex -74 -51 150
vertex -72 -52 150
endloop
endfacet
facet normal 0.15 -0.99 0.02
outer loop
vertex -72 -52 150
vertex -70 -51 196
vertex -74 -51 220
endloop
endfacet
facet normal -0.49 0.87 0.08
outer loop
vertex -60 -13 194
vertex -84 -27 196
vertex -57 -13 220
endloop
endfacet
facet normal 0.5 -0.86 0.08
outer loop
vertex -70 -51 196
vertex -46 -37 194
vertex -45 -34 220
endloop
endfacet
facet normal 0.2 -0.4 0.89
outer loop
vertex -50 -30 226
vertex -78 -44 226
vertex -76 -48 224
endloop
endfacet
facet normal 0.15 0.56 0.82
outer loop
vertex -56 -19 226
vertex -53 -20 226
vertex -55 -17 224
endloop
endfacet
facet normal 0.56 -0.15 0.82
outer loop
vertex -47 -31 224
vertex -49 -27 226
vertex -50 -30 226
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -74 -51 150
vertex -86 -30 150
vertex -86 -28 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -74 -51 150
vertex -46 -37 150
vertex -72 -52 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -86 -28 150
vertex -60 -13 150
vertex -74 -51 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -57 -13 150
vertex -45 -34 150
vertex -74 -51 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -74 -51 150
vertex -60 -13 150
vertex -57 -13 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -74 -51 150
vertex -45 -34 150
vertex -46 -37 150
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -72 -52 150
vertex -46 -37 150
vertex -46 -37 194
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -46 -37 194
vertex -70 -51 196
vertex -72 -52 150
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -57 -13 150
vertex -60 -13 150
vertex -60 -13 194
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -60 -13 194
vertex -57 -13 220
vertex -57 -13 150
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -60 -13 194
vertex -60 -13 150
vertex -86 -28 150
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -86 -28 150
vertex -84 -27 196
vertex -60 -13 194
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -46 -37 150
vertex -45 -34 150
vertex -45 -34 220
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -45 -34 220
vertex -46 -37 194
vertex -46 -37 150
endloop
endfacet
facet normal 0.5 -0.86 0.08
outer loop
vertex -45 -34 220
vertex -74 -51 220
vertex -70 -51 196
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -86 -30 150
vertex -74 -51 150
vertex -76 -48 224
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -84 -34 224
vertex -86 -30 220
vertex -76 -48 224
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -82 -37 226
vertex -84 -34 224
vertex -76 -48 224
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -76 -48 224
vertex -86 -30 220
vertex -86 -30 150
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -74 -51 150
vertex -74 -51 220
vertex -76 -48 224
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -76 -48 224
vertex -78 -44 226
vertex -82 -37 226
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -57 -13 220
vertex -86 -30 220
vertex -55 -17 224
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -55 -17 224
vertex -86 -30 220
vertex -84 -34 224
endloop
endfacet
facet normal -0.35 0.61 0.71
outer loop
vertex -55 -17 224
vertex -84 -34 224
vertex -56 -19 226
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -82 -37 226
vertex -78 -44 226
vertex -49 -27 226
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -56 -19 226
vertex -82 -37 226
vertex -49 -27 226
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -49 -27 226
vertex -53 -20 226
vertex -56 -19 226
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -49 -27 226
vertex -78 -44 226
vertex -50 -30 226
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -47 -31 224
vertex -76 -48 224
vertex -74 -51 220
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -74 -51 220
vertex -45 -34 220
vertex -47 -31 224
endloop
endfacet
facet normal 0.35 -0.61 0.71
outer loop
vertex -50 -30 226
vertex -76 -48 224
vertex -47 -31 224
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -47 -31 224
vertex -45 -34 150
vertex -57 -13 150
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -47 -31 224
vertex -45 -34 220
vertex -45 -34 150
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -57 -13 150
vertex -57 -13 220
vertex -47 -31 224
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -53 -20 226
vertex -49 -27 226
vertex -47 -31 224
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -57 -13 220
vertex -55 -17 224
vertex -47 -31 224
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -47 -31 224
vertex -55 -17 224
vertex -53 -20 226
endloop
endfacet
facet normal -0.74 0.58 -0.35
outer loop
vertex 41 45 148
vertex 50 46 130
vertex 48 45 132
endloop
endfacet
facet normal 0.21 0.79 -0.58
outer loop
vertex 64 54 130
vertex 69 53 130
vertex 66 51 126
endloop
endfacet
facet normal 0.13 -0.93 -0.35
outer loop
vertex 58 28 132
vertex 60 29 130
vertex 55 21 148
endloop
endfacet
facet normal 0.13 -0.4 -0.91
outer loop
vertex 59 30 128
vertex 58 35 126
vertex 68 38 126
endloop
endfacet
facet normal -0.11 -0.41 -0.9
outer loop
vertex 56 31 128
vertex 58 35 126
vertex 59 30 128
endloop
endfacet
facet normal -0.28 0.32 -0.91
outer loop
vertex 54 42 126
vertex 51 44 128
vertex 62 49 126
endloop
endfacet
facet normal -0.41 0.11 -0.9
outer loop
vertex 50 42 128
vertex 51 44 128
vertex 54 42 126
endloop
endfacet
facet normal 0.79 -0.21 -0.58
outer loop
vertex 75 42 130
vertex 74 37 130
vertex 72 40 126
endloop
endfacet
facet normal -0.49 0.85 -0.22
outer loop
vertex 50 46 130
vertex 67 60 148
vertex 64 54 130
endloop
endfacet
facet normal -0.49 0.85 -0.22
outer loop
vertex 41 45 148
vertex 67 60 148
vertex 50 46 130
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 67 60 150
vertex 67 60 148
vertex 41 45 148
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 41 45 148
vertex 41 45 150
vertex 67 60 150
endloop
endfacet
facet normal -0.88 0.24 -0.4
outer loop
vertex 46 40 132
vertex 40 43 148
vertex 48 45 132
endloop
endfacet
facet normal -0.88 0.24 -0.4
outer loop
vertex 48 45 132
vertex 40 43 148
vertex 41 45 148
endloop
endfacet
facet normal 0.24 0.9 -0.37
outer loop
vertex 64 54 130
vertex 67 60 148
vertex 69 53 130
endloop
endfacet
facet normal 0.24 0.9 -0.37
outer loop
vertex 69 53 130
vertex 67 60 148
vertex 69 60 148
endloop
endfacet
facet normal 0.85 0.49 -0.22
outer loop
vertex 69 60 148
vertex 81 39 148
vertex 69 53 130
endloop
endfacet
facet normal 0.85 0.49 -0.22
outer loop
vertex 69 53 130
vertex 81 39 148
vertex 75 42 130
endloop
endfacet
facet normal -0.84 -0.49 -0.24
outer loop
vertex 52 22 148
vertex 40 43 148
vertex 52 29 132
endloop
endfacet
facet normal -0.84 -0.49 -0.24
outer loop
vertex 52 29 132
vertex 40 43 148
vertex 46 40 132
endloop
endfacet
facet normal -0.79 0.21 -0.58
outer loop
vertex 46 40 132
vertex 48 45 132
vertex 51 44 128
endloop
endfacet
facet normal -0.79 0.21 -0.58
outer loop
vertex 51 44 128
vertex 48 45 132
vertex 50 46 130
endloop
endfacet
facet normal -0.79 0.21 -0.58
outer loop
vertex 51 44 128
vertex 50 42 128
vertex 46 40 132
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 66 51 126
vertex 50 46 130
vertex 64 54 130
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 66 51 126
vertex 51 44 128
vertex 50 46 130
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 62 49 126
vertex 51 44 128
vertex 66 51 126
endloop
endfacet
facet normal 0.9 -0.24 -0.37
outer loop
vertex 75 42 130
vertex 81 39 148
vertex 74 37 130
endloop
endfacet
facet normal 0.9 -0.24 -0.37
outer loop
vertex 74 37 130
vertex 81 39 148
vertex 81 36 148
endloop
endfacet
facet normal 0.49 -0.85 -0.22
outer loop
vertex 74 37 130
vertex 81 36 148
vertex 55 21 148
endloop
endfacet
facet normal 0.49 -0.85 -0.22
outer loop
vertex 55 21 148
vertex 60 29 130
vertex 74 37 130
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 55 21 148
vertex 81 36 148
vertex 81 36 150
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 81 36 150
vertex 55 21 150
vertex 55 21 148
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 40 43 150
vertex 41 45 150
vertex 41 45 148
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex 41 45 148
vertex 40 43 148
vertex 40 43 150
endloop
endfacet
facet normal -0.24 -0.88 -0.4
outer loop
vertex 52 22 148
vertex 52 29 132
vertex 58 28 132
endloop
endfacet
facet normal -0.24 -0.88 -0.4
outer loop
vertex 55 21 148
vertex 52 22 148
vertex 58 28 132
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex 46 40 132
vertex 50 42 128
vertex 56 31 128
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex 56 31 128
vertex 52 29 132
vertex 46 40 132
endloop
endfacet
facet normal -0.21 -0.79 -0.58
outer loop
vertex 59 30 128
vertex 60 29 130
vertex 56 31 128
endloop
endfacet
facet normal -0.21 -0.79 -0.58
outer loop
vertex 56 31 128
vertex 58 28 132
vertex 52 29 132
endloop
endfacet
facet normal -0.21 -0.79 -0.58
outer loop
vertex 60 29 130
vertex 58 28 132
vertex 56 31 128
endloop
endfacet
facet normal -0.39 -0.22 -0.89
outer loop
vertex 54 42 126
vertex 56 31 128
vertex 50 42 128
endloop
endfacet
facet normal -0.39 -0.22 -0.89
outer loop
vertex 58 35 126
vertex 56 31 128
vertex 54 42 126
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 62 49 126
vertex 66 51 126
vertex 72 40 126
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 72 40 126
vertex 54 42 126
vertex 62 49 126
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 72 40 126
vertex 68 38 126
vertex 58 35 126
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 58 35 126
vertex 54 42 126
vertex 72 40 126
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 72 40 126
vertex 69 53 130
vertex 75 42 130
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 72 40 126
vertex 66 51 126
vertex 69 53 130
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex 72 40 126
vertex 74 37 130
vertex 60 29 130
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex 72 40 126
vertex 60 29 130
vertex 59 30 128
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex 59 30 128
vertex 68 38 126
vertex 72 40 126
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 67 60 148
vertex 67 60 150
vertex 69 60 150
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex 69 60 148
vertex 67 60 148
vertex 69 60 150
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 55 21 148
vertex 55 21 150
vertex 52 22 150
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex 52 22 150
vertex 52 22 148
vertex 55 21 148
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 52 22 150
vertex 40 43 148
vertex 52 22 148
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex 52 22 150
vertex 40 43 150
vertex 40 43 148
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 81 39 150
vertex 67 60 150
vertex 41 45 150
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 41 45 150
vertex 40 43 150
vertex 81 39 150
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 55 21 150
vertex 81 36 150
vertex 81 39 150
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 81 39 150
vertex 69 60 150
vertex 67 60 150
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 81 39 150
vertex 52 22 150
vertex 55 21 150
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 40 43 150
vertex 52 22 150
vertex 81 39 150
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 81 36 148
vertex 81 39 148
vertex 81 39 150
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 81 39 150
vertex 81 36 150
vertex 81 36 148
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 81 39 150
vertex 81 39 148
vertex 69 60 148
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 69 60 148
vertex 69 60 150
vertex 81 39 150
endloop
endfacet
facet normal -0.13 0.93 -0.35
outer loop
vertex -65 -20 130
vertex -60 -13 148
vertex -63 -19 132
endloop
endfacet
facet normal 0.28 -0.32 -0.91
outer loop
vertex -67 -40 126
vertex -59 -33 126
vertex -56 -36 128
endloop
endfacet
facet normal 0.11 0.41 -0.9
outer loop
vertex -63 -26 126
vertex -64 -22 128
vertex -61 -22 128
endloop
endfacet
facet normal -0.13 0.4 -0.91
outer loop
vertex -73 -29 126
vertex -64 -22 128
vertex -63 -26 126
endloop
endfacet
facet normal 0.74 -0.58 -0.35
outer loop
vertex -53 -36 132
vertex -46 -37 148
vertex -55 -37 130
endloop
endfacet
facet normal 0.41 -0.11 -0.9
outer loop
vertex -55 -33 128
vertex -56 -36 128
vertex -59 -33 126
endloop
endfacet
facet normal -0.79 0.21 -0.58
outer loop
vertex -77 -31 126
vertex -80 -33 130
vertex -79 -28 130
endloop
endfacet
facet normal -0.9 0.24 -0.37
outer loop
vertex -79 -28 130
vertex -86 -30 148
vertex -86 -28 148
endloop
endfacet
facet normal -0.9 0.24 -0.37
outer loop
vertex -80 -33 130
vertex -86 -30 148
vertex -79 -28 130
endloop
endfacet
facet normal -0.49 0.85 -0.22
outer loop
vertex -86 -28 148
vertex -60 -13 148
vertex -79 -28 130
endloop
endfacet
facet normal -0.49 0.85 -0.22
outer loop
vertex -79 -28 130
vertex -60 -13 148
vertex -65 -20 130
endloop
endfacet
facet normal 0.24 0.88 -0.4
outer loop
vertex -57 -13 148
vertex -57 -20 132
vertex -63 -19 132
endloop
endfacet
facet normal 0.24 0.88 -0.4
outer loop
vertex -63 -19 132
vertex -60 -13 148
vertex -57 -13 148
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -86 -28 148
vertex -86 -30 148
vertex -86 -30 150
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -86 -30 150
vertex -86 -28 150
vertex -86 -28 148
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -45 -34 148
vertex -57 -13 150
vertex -45 -34 150
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -57 -13 148
vertex -57 -13 150
vertex -45 -34 148
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -74 -51 150
vertex -86 -30 150
vertex -74 -51 148
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -74 -51 148
vertex -86 -30 150
vertex -86 -30 148
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -74 -51 148
vertex -72 -52 150
vertex -74 -51 150
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -72 -52 148
vertex -72 -52 150
vertex -74 -51 148
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -74 -44 130
vertex -80 -33 130
vertex -77 -31 126
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -77 -31 126
vertex -71 -42 126
vertex -74 -44 130
endloop
endfacet
facet normal -0.21 -0.79 -0.58
outer loop
vertex -71 -42 126
vertex -69 -45 130
vertex -74 -44 130
endloop
endfacet
facet normal -0.85 -0.49 -0.22
outer loop
vertex -74 -44 130
vertex -86 -30 148
vertex -80 -33 130
endloop
endfacet
facet normal -0.85 -0.49 -0.22
outer loop
vertex -74 -44 130
vertex -74 -51 148
vertex -86 -30 148
endloop
endfacet
facet normal -0.24 -0.9 -0.37
outer loop
vertex -72 -52 148
vertex -74 -51 148
vertex -74 -44 130
endloop
endfacet
facet normal -0.24 -0.9 -0.37
outer loop
vertex -74 -44 130
vertex -69 -45 130
vertex -72 -52 148
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex -77 -31 126
vertex -79 -28 130
vertex -64 -22 128
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex -64 -22 128
vertex -79 -28 130
vertex -65 -20 130
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex -64 -22 128
vertex -73 -29 126
vertex -77 -31 126
endloop
endfacet
facet normal 0.21 0.79 -0.58
outer loop
vertex -64 -22 128
vertex -63 -19 132
vertex -57 -20 132
endloop
endfacet
facet normal 0.21 0.79 -0.58
outer loop
vertex -65 -20 130
vertex -63 -19 132
vertex -64 -22 128
endloop
endfacet
facet normal 0.21 0.79 -0.58
outer loop
vertex -57 -20 132
vertex -61 -22 128
vertex -64 -22 128
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -60 -13 150
vertex -60 -13 148
vertex -86 -28 148
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -86 -28 148
vertex -86 -28 150
vertex -60 -13 150
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -57 -13 148
vertex -60 -13 148
vertex -60 -13 150
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -60 -13 150
vertex -57 -13 150
vertex -57 -13 148
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -74 -51 150
vertex -72 -52 150
vertex -46 -37 150
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -46 -37 150
vertex -86 -30 150
vertex -74 -51 150
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -86 -28 150
vertex -86 -30 150
vertex -46 -37 150
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -45 -34 150
vertex -57 -13 150
vertex -46 -37 150
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -46 -37 150
vertex -60 -13 150
vertex -86 -28 150
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -57 -13 150
vertex -60 -13 150
vertex -46 -37 150
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -46 -37 150
vertex -45 -34 148
vertex -45 -34 150
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex -46 -37 148
vertex -45 -34 148
vertex -46 -37 150
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -46 -37 150
vertex -72 -52 150
vertex -72 -52 148
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -72 -52 148
vertex -46 -37 148
vertex -46 -37 150
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -77 -31 126
vertex -73 -29 126
vertex -63 -26 126
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -63 -26 126
vertex -71 -42 126
vertex -77 -31 126
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -63 -26 126
vertex -67 -40 126
vertex -71 -42 126
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -63 -26 126
vertex -59 -33 126
vertex -67 -40 126
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex -71 -42 126
vertex -67 -40 126
vertex -55 -37 130
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex -55 -37 130
vertex -69 -45 130
vertex -71 -42 126
endloop
endfacet
facet normal 0.35 -0.61 -0.71
outer loop
vertex -67 -40 126
vertex -56 -36 128
vertex -55 -37 130
endloop
endfacet
facet normal 0.49 -0.85 -0.22
outer loop
vertex -72 -52 148
vertex -69 -45 130
vertex -55 -37 130
endloop
endfacet
facet normal 0.49 -0.85 -0.22
outer loop
vertex -55 -37 130
vertex -46 -37 148
vertex -72 -52 148
endloop
endfacet
facet normal 0.84 0.49 -0.24
outer loop
vertex -51 -31 132
vertex -57 -20 132
vertex -57 -13 148
endloop
endfacet
facet normal 0.84 0.49 -0.24
outer loop
vertex -57 -13 148
vertex -45 -34 148
vertex -51 -31 132
endloop
endfacet
facet normal 0.88 -0.24 -0.4
outer loop
vertex -51 -31 132
vertex -45 -34 148
vertex -46 -37 148
endloop
endfacet
facet normal 0.88 -0.24 -0.4
outer loop
vertex -51 -31 132
vertex -46 -37 148
vertex -53 -36 132
endloop
endfacet
facet normal 0.79 -0.21 -0.58
outer loop
vertex -55 -33 128
vertex -55 -37 130
vertex -56 -36 128
endloop
endfacet
facet normal 0.79 -0.21 -0.58
outer loop
vertex -55 -33 128
vertex -51 -31 132
vertex -53 -36 132
endloop
endfacet
facet normal 0.79 -0.21 -0.58
outer loop
vertex -53 -36 132
vertex -55 -37 130
vertex -55 -33 128
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex -55 -33 128
vertex -61 -22 128
vertex -57 -20 132
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex -57 -20 132
vertex -51 -31 132
vertex -55 -33 128
endloop
endfacet
facet normal 0.39 0.22 -0.89
outer loop
vertex -59 -33 126
vertex -63 -26 126
vertex -55 -33 128
endloop
endfacet
facet normal 0.39 0.22 -0.89
outer loop
vertex -55 -33 128
vertex -63 -26 126
vertex -61 -22 128
endloop
endfacet
facet normal -0.01 0.25 -0.97
outer loop
vertex -10 25 286
vertex -14 48 292
vertex -6 26 286
endloop
endfacet
facet normal 0.9 0.43 0
outer loop
vertex 6 14 286
vertex -5 37 292
vertex -5 37 308
endloop
endfacet
facet normal 0.92 0.38 0.07
outer loop
vertex -5 37 308
vertex 5 16 290
vertex 6 14 286
endloop
endfacet
facet normal -0.21 0.14 -0.97
outer loop
vertex -35 36 292
vertex -17 21 286
vertex -19 18 286
endloop
endfacet
facet normal 0.51 -0.34 0.79
outer loop
vertex 4 8 290
vertex -6 35 308
vertex 2 5 290
endloop
endfacet
facet normal -0.54 -0.81 0.22
outer loop
vertex -16 4 290
vertex -15 2 286
vertex -12 1 290
endloop
endfacet
facet normal 0.04 -0.61 0.79
outer loop
vertex -27 23 308
vertex -9 0 290
vertex -5 1 290
endloop
endfacet
facet normal 0.97 0.06 0.22
outer loop
vertex 5 11 290
vertex 6 14 286
vertex 5 16 290
endloop
endfacet
facet normal 0.89 0.05 0.44
outer loop
vertex 5 11 290
vertex 5 16 290
vertex -5 37 308
endloop
endfacet
facet normal -0.49 -0.75 0.44
outer loop
vertex -16 4 290
vertex -12 1 290
vertex -30 23 308
endloop
endfacet
facet normal -0.79 -0.61 0.07
outer loop
vertex -30 23 308
vertex -15 2 286
vertex -16 4 290
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -35 36 292
vertex -35 36 308
vertex -14 48 292
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -35 36 308
vertex -14 48 308
vertex -14 48 292
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -11 48 308
vertex -14 48 292
vertex -14 48 308
endloop
endfacet
facet normal 0.26 0.97 0
outer loop
vertex -11 48 292
vertex -14 48 292
vertex -11 48 308
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -11 48 292
vertex -11 48 308
vertex -5 37 292
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -5 37 292
vertex -11 48 308
vertex -5 37 308
endloop
endfacet
facet normal -0.13 0.23 -0.96
outer loop
vertex -35 36 292
vertex -14 48 292
vertex -17 21 286
endloop
endfacet
facet normal -0.13 0.23 -0.96
outer loop
vertex -17 21 286
vertex -14 48 292
vertex -10 25 286
endloop
endfacet
facet normal 0.08 0.28 -0.96
outer loop
vertex -6 26 286
vertex -14 48 292
vertex -11 48 292
endloop
endfacet
facet normal 0.08 0.28 -0.96
outer loop
vertex -11 48 292
vertex 0 24 286
vertex -6 26 286
endloop
endfacet
facet normal 0.82 0.47 -0.32
outer loop
vertex -11 48 292
vertex -5 37 292
vertex 6 14 286
endloop
endfacet
facet normal 0.82 0.47 -0.32
outer loop
vertex 6 14 286
vertex 0 24 286
vertex -11 48 292
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -15 2 286
vertex -9 0 286
vertex -12 1 290
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -12 1 290
vertex -9 0 286
vertex -9 0 290
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -5 1 286
vertex 2 5 286
vertex -5 1 290
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 2 5 286
vertex 2 5 290
vertex -5 1 290
endloop
endfacet
facet normal 0.06 -1 0
outer loop
vertex -5 1 290
vertex -9 0 286
vertex -5 1 286
endloop
endfacet
facet normal 0.06 -1 0
outer loop
vertex -9 0 290
vertex -9 0 286
vertex -5 1 290
endloop
endfacet
facet normal 0.26 -0.45 0.86
outer loop
vertex -5 1 290
vertex -6 35 308
vertex -27 23 308
endloop
endfacet
facet normal 0.26 -0.45 0.86
outer loop
vertex 2 5 290
vertex -6 35 308
vertex -5 1 290
endloop
endfacet
facet normal 0.7 -0.19 0.69
outer loop
vertex -5 37 308
vertex -6 35 308
vertex 5 11 290
endloop
endfacet
facet normal 0.7 -0.19 0.69
outer loop
vertex -6 35 308
vertex 4 8 290
vertex 5 11 290
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -10 25 286
vertex -6 26 286
vertex 4 8 286
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 4 8 286
vertex -17 21 286
vertex -10 25 286
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 4 8 286
vertex -15 2 286
vertex -21 12 286
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 4 8 286
vertex 2 5 286
vertex -5 1 286
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 0 24 286
vertex 6 14 286
vertex 4 8 286
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -21 12 286
vertex -19 18 286
vertex 4 8 286
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 4 8 286
vertex -6 26 286
vertex 0 24 286
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -5 1 286
vertex -9 0 286
vertex 4 8 286
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 4 8 286
vertex -19 18 286
vertex -17 21 286
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 4 8 286
vertex -9 0 286
vertex -15 2 286
endloop
endfacet
facet normal 0.83 -0.55 0
outer loop
vertex 4 8 286
vertex 2 5 290
vertex 2 5 286
endloop
endfacet
facet normal 0.83 -0.55 0
outer loop
vertex 4 8 286
vertex 4 8 290
vertex 2 5 290
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 4 8 286
vertex 5 11 290
vertex 4 8 290
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 6 14 286
vertex 5 11 290
vertex 4 8 286
endloop
endfacet
facet normal -0.28 0.08 -0.96
outer loop
vertex -36 34 292
vertex -19 18 286
vertex -21 12 286
endloop
endfacet
facet normal -0.28 0.08 -0.96
outer loop
vertex -35 36 292
vertex -19 18 286
vertex -36 34 292
endloop
endfacet
facet normal -0.82 -0.47 -0.32
outer loop
vertex -21 12 286
vertex -15 2 286
vertex -30 23 292
endloop
endfacet
facet normal -0.82 -0.47 -0.32
outer loop
vertex -30 23 292
vertex -36 34 292
vertex -21 12 286
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -36 34 308
vertex -35 36 308
vertex -35 36 292
endloop
endfacet
facet normal -0.97 0.26 0
outer loop
vertex -35 36 292
vertex -36 34 292
vertex -36 34 308
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -30 23 308
vertex -14 48 308
vertex -35 36 308
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -30 23 308
vertex -11 48 308
vertex -14 48 308
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -5 37 308
vertex -11 48 308
vertex -30 23 308
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -30 23 308
vertex -6 35 308
vertex -5 37 308
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -27 23 308
vertex -6 35 308
vertex -30 23 308
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -35 36 308
vertex -36 34 308
vertex -30 23 308
endloop
endfacet
facet normal -0.19 -0.7 0.69
outer loop
vertex -30 23 308
vertex -12 1 290
vertex -9 0 290
endloop
endfacet
facet normal -0.19 -0.7 0.69
outer loop
vertex -30 23 308
vertex -9 0 290
vertex -27 23 308
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -30 23 308
vertex -36 34 308
vertex -36 34 292
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -36 34 292
vertex -30 23 292
vertex -30 23 308
endloop
endfacet
facet normal -0.83 -0.56 0
outer loop
vertex -30 23 308
vertex -30 23 292
vertex -15 2 286
endloop
endfacet
facet normal 0.82 0.56 0.15
outer loop
vertex -13 47 314
vertex 0 29 312
vertex -2 32 310
endloop
endfacet
facet normal 0.81 0.58 0.05
outer loop
vertex -2 32 310
vertex -3 34 306
vertex -13 47 314
endloop
endfacet
facet normal -0.91 -0.41 -0.05
outer loop
vertex -27 18 298
vertex -28 20 302
vertex -34 35 294
endloop
endfacet
facet normal -0.89 -0.43 -0.15
outer loop
vertex -34 35 294
vertex -25 15 296
vertex -27 18 298
endloop
endfacet
facet normal -0.89 -0.43 0.15
outer loop
vertex -27 18 310
vertex -25 15 312
vertex -34 35 314
endloop
endfacet
facet normal 0.81 0.58 -0.05
outer loop
vertex -2 32 298
vertex -13 47 294
vertex -3 34 302
endloop
endfacet
facet normal 0.82 0.56 -0.15
outer loop
vertex -2 32 298
vertex 0 29 296
vertex -13 47 294
endloop
endfacet
facet normal 0.97 0.2 -0.16
outer loop
vertex 5 20 302
vertex 4 17 294
vertex 4 22 298
endloop
endfacet
facet normal -0.91 -0.41 0.05
outer loop
vertex -28 20 306
vertex -27 18 310
vertex -34 35 314
endloop
endfacet
facet normal -0.66 -0.74 0.16
outer loop
vertex -21 8 310
vertex -20 6 306
vertex -17 5 314
endloop
endfacet
facet normal 0.97 0.2 0.16
outer loop
vertex 5 20 306
vertex 4 22 310
vertex 4 17 314
endloop
endfacet
facet normal 0.89 0.33 0.31
outer loop
vertex 4 17 314
vertex 4 22 310
vertex 2 25 312
endloop
endfacet
facet normal 0.89 0.33 -0.31
outer loop
vertex 2 25 296
vertex 4 22 298
vertex 4 17 294
endloop
endfacet
facet normal -0.73 -0.6 -0.31
outer loop
vertex -17 5 294
vertex -21 8 298
vertex -23 11 296
endloop
endfacet
facet normal -0.66 -0.74 -0.16
outer loop
vertex -20 6 302
vertex -21 8 298
vertex -17 5 294
endloop
endfacet
facet normal -0.73 -0.6 0.31
outer loop
vertex -23 11 312
vertex -21 8 310
vertex -17 5 314
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 4 17 314
vertex -17 5 314
vertex 4 17 294
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 4 17 294
vertex -17 5 314
vertex -17 5 294
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 4 17 294
vertex -17 5 294
vertex -34 35 294
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -34 35 294
vertex -13 47 294
vertex 4 17 294
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -13 47 314
vertex -13 47 294
vertex -34 35 294
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -34 35 294
vertex -34 35 314
vertex -13 47 314
endloop
endfacet
facet normal 0.8 0.6 0
outer loop
vertex -3 34 302
vertex -13 47 294
vertex -13 47 314
endloop
endfacet
facet normal 0.8 0.6 0
outer loop
vertex -13 47 314
vertex -3 34 306
vertex -3 34 302
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -13 47 314
vertex -17 5 314
vertex 4 17 314
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -34 35 314
vertex -17 5 314
vertex -13 47 314
endloop
endfacet
facet normal -0.92 -0.39 0
outer loop
vertex -28 20 306
vertex -34 35 314
vertex -34 35 294
endloop
endfacet
facet normal -0.92 -0.39 0
outer loop
vertex -34 35 294
vertex -28 20 302
vertex -28 20 306
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 4 17 314
vertex 4 17 294
vertex 5 20 306
endloop
endfacet
facet normal 0.97 -0.26 0
outer loop
vertex 5 20 306
vertex 4 17 294
vertex 5 20 302
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 2 25 312
vertex -13 47 314
vertex 4 17 314
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 0 29 312
vertex -13 47 314
vertex 2 25 312
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -3 34 302
vertex -3 34 306
vertex 2 25 296
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 5 20 302
vertex 4 22 298
vertex 2 25 296
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -2 32 310
vertex 0 29 312
vertex 2 25 296
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 2 25 296
vertex -3 34 306
vertex -2 32 310
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 2 25 296
vertex -2 32 298
vertex -3 34 302
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 2 25 296
vertex 5 20 306
vertex 5 20 302
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 0 29 296
vertex -2 32 298
vertex 2 25 296
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 0 29 312
vertex 2 25 312
vertex 2 25 296
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 4 22 310
vertex 5 20 306
vertex 2 25 296
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 2 25 296
vertex 2 25 312
vertex 4 22 310
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 2 25 296
vertex 4 17 294
vertex -13 47 294
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex -13 47 294
vertex 0 29 296
vertex 2 25 296
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -34 35 294
vertex -17 5 294
vertex -23 11 296
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -23 11 296
vertex -25 15 296
vertex -34 35 294
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -17 5 294
vertex -17 5 314
vertex -20 6 302
endloop
endfacet
facet normal -0.26 -0.97 0
outer loop
vertex -17 5 314
vertex -20 6 306
vertex -20 6 302
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -23 11 312
vertex -28 20 306
vertex -28 20 302
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -28 20 302
vertex -27 18 298
vertex -23 11 312
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -23 11 312
vertex -27 18 298
vertex -25 15 296
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -25 15 312
vertex -27 18 310
vertex -23 11 312
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -23 11 312
vertex -20 6 302
vertex -20 6 306
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -27 18 310
vertex -28 20 306
vertex -23 11 312
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -25 15 296
vertex -23 11 296
vertex -23 11 312
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -20 6 306
vertex -21 8 310
vertex -23 11 312
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -23 11 312
vertex -23 11 296
vertex -21 8 298
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -21 8 298
vertex -20 6 302
vertex -23 11 312
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -23 11 312
vertex -17 5 314
vertex -34 35 314
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -34 35 314
vertex -25 15 312
vertex -23 11 312
endloop
endfacet
facet normal -0.93 0.25 -0.26
outer loop
vertex -32 -8 322
vertex -27 -5 306
vertex -28 -11 306
endloop
endfacet
facet normal 0.88 -0.44 0.18
outer loop
vertex 25 20 360
vertex 22 18 372
vertex 29 6 308
endloop
endfacet
facet normal -0.06 -0.98 0.18
outer loop
vertex -27 -10 372
vertex -30 -12 360
vertex -20 -22 308
endloop
endfacet
facet normal 0.25 0.93 -0.26
outer loop
vertex 23 19 306
vertex 18 21 306
vertex 23 24 322
endloop
endfacet
facet normal 1 0.06 0.05
outer loop
vertex 28 11 308
vertex 25 20 360
vertex 29 6 308
endloop
endfacet
facet normal 0.3 -0.93 0.21
outer loop
vertex -27 -10 372
vertex -20 -22 308
vertex -22 -7 378
endloop
endfacet
facet normal -0.55 -0.83 0.05
outer loop
vertex -23 -19 308
vertex -20 -22 308
vertex -30 -12 360
endloop
endfacet
facet normal 0.43 -0.88 0.2
outer loop
vertex -11 -1 382
vertex -22 -7 378
vertex -16 -20 310
endloop
endfacet
facet normal 0.4 -0.89 0.2
outer loop
vertex -16 -20 310
vertex -22 -7 378
vertex -20 -22 308
endloop
endfacet
facet normal 0.66 -0.72 0.21
outer loop
vertex 29 6 308
vertex 22 18 372
vertex 17 15 378
endloop
endfacet
facet normal 0.57 -0.79 0.2
outer loop
vertex 17 15 378
vertex 25 4 310
vertex 29 6 308
endloop
endfacet
facet normal 0.55 -0.81 0.2
outer loop
vertex 17 15 378
vertex 6 9 382
vertex 25 4 310
endloop
endfacet
facet normal -0.82 -0.47 0.32
outer loop
vertex -27 -10 372
vertex -29 -6 372
vertex -32 -8 360
endloop
endfacet
facet normal -0.82 -0.47 0.32
outer loop
vertex -32 -8 360
vertex -30 -12 360
vertex -27 -10 372
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -30 -12 322
vertex -32 -8 360
vertex -32 -8 322
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -30 -12 360
vertex -32 -8 360
vertex -30 -12 322
endloop
endfacet
facet normal -0.86 -0.5 -0.12
outer loop
vertex -28 -11 306
vertex -23 -19 306
vertex -30 -12 322
endloop
endfacet
facet normal -0.86 -0.5 -0.12
outer loop
vertex -32 -8 322
vertex -28 -11 306
vertex -30 -12 322
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 23 19 306
vertex -28 -11 306
vertex -27 -5 306
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -20 -22 306
vertex -23 -19 306
vertex 23 19 306
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 23 19 306
vertex 29 6 306
vertex -20 -22 306
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 23 19 306
vertex -23 -19 306
vertex -28 -11 306
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 28 11 306
vertex 29 6 306
vertex 23 19 306
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 -5 306
vertex 18 21 306
vertex 23 19 306
endloop
endfacet
facet normal 0.86 0.5 -0.12
outer loop
vertex 28 11 306
vertex 23 19 306
vertex 25 20 322
endloop
endfacet
facet normal 0.86 0.5 -0.12
outer loop
vertex 25 20 322
vertex 23 19 306
vertex 23 24 322
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 23 24 360
vertex 25 20 322
vertex 23 24 322
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 25 20 360
vertex 25 20 322
vertex 23 24 360
endloop
endfacet
facet normal 0.82 0.47 0.32
outer loop
vertex 23 24 360
vertex 20 22 372
vertex 22 18 372
endloop
endfacet
facet normal 0.82 0.47 0.32
outer loop
vertex 22 18 372
vertex 25 20 360
vertex 23 24 360
endloop
endfacet
facet normal 1 0.06 0
outer loop
vertex 28 11 308
vertex 29 6 306
vertex 28 11 306
endloop
endfacet
facet normal 1 0.06 0
outer loop
vertex 29 6 308
vertex 29 6 306
vertex 28 11 308
endloop
endfacet
facet normal 0.95 0.32 0
outer loop
vertex 28 11 306
vertex 25 20 322
vertex 28 11 308
endloop
endfacet
facet normal 0.95 0.32 0
outer loop
vertex 28 11 308
vertex 25 20 322
vertex 25 20 360
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -22 -7 378
vertex -29 -6 372
vertex -27 -10 372
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -22 -7 378
vertex -24 -3 378
vertex -29 -6 372
endloop
endfacet
facet normal -0.27 -0.16 0.95
outer loop
vertex -13 3 382
vertex -24 -3 378
vertex -22 -7 378
endloop
endfacet
facet normal -0.27 -0.16 0.95
outer loop
vertex -22 -7 378
vertex -11 -1 382
vertex -13 3 382
endloop
endfacet
facet normal -0.75 -0.66 0
outer loop
vertex -30 -12 360
vertex -30 -12 322
vertex -23 -19 308
endloop
endfacet
facet normal -0.75 -0.66 0
outer loop
vertex -23 -19 308
vertex -30 -12 322
vertex -23 -19 306
endloop
endfacet
facet normal -0.55 -0.83 0
outer loop
vertex -23 -19 308
vertex -23 -19 306
vertex -20 -22 306
endloop
endfacet
facet normal -0.55 -0.83 0
outer loop
vertex -20 -22 306
vertex -20 -22 308
vertex -23 -19 308
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -20 -22 306
vertex 29 6 306
vertex -16 -20 310
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -16 -20 310
vertex 29 6 306
vertex 29 6 308
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -16 -20 310
vertex -20 -22 308
vertex -20 -22 306
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 29 6 308
vertex 25 4 310
vertex -16 -20 310
endloop
endfacet
facet normal 0.49 -0.85 0.19
outer loop
vertex -16 -20 310
vertex 6 9 382
vertex -11 -1 382
endloop
endfacet
facet normal 0.49 -0.85 0.19
outer loop
vertex 25 4 310
vertex 6 9 382
vertex -16 -20 310
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -13 3 382
vertex -11 -1 382
vertex 4 13 382
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -11 -1 382
vertex 6 9 382
vertex 4 13 382
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 23 24 322
vertex 18 21 306
vertex 15 19 378
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 15 19 378
vertex -27 -5 306
vertex -32 -8 322
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 15 19 378
vertex -24 -3 378
vertex -13 3 382
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -32 -8 322
vertex -32 -8 360
vertex 15 19 378
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 15 19 378
vertex 23 24 360
vertex 23 24 322
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 15 19 378
vertex 18 21 306
vertex -27 -5 306
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 15 19 378
vertex -32 -8 360
vertex -29 -6 372
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -29 -6 372
vertex -24 -3 378
vertex 15 19 378
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 20 22 372
vertex 23 24 360
vertex 15 19 378
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -13 3 382
vertex 4 13 382
vertex 15 19 378
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 22 18 372
vertex 20 22 372
vertex 15 19 378
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 15 19 378
vertex 17 15 378
vertex 22 18 372
endloop
endfacet
facet normal 0.27 0.16 0.95
outer loop
vertex 15 19 378
vertex 4 13 382
vertex 6 9 382
endloop
endfacet
facet normal 0.27 0.16 0.95
outer loop
vertex 6 9 382
vertex 17 15 378
vertex 15 19 378
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 9 16 316
vertex -18 0 342
vertex -18 0 316
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 9 16 342
vertex -18 0 342
vertex 9 16 316
endloop
endfacet
facet normal 0.49 -0.85 -0.16
outer loop
vertex -18 0 316
vertex -19 2 304
vertex 9 16 316
endloop
endfacet
facet normal 0.49 -0.85 -0.16
outer loop
vertex 9 16 316
vertex -19 2 304
vertex 8 18 304
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -29 19 300
vertex -29 19 308
vertex -2 35 308
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -2 35 308
vertex -2 35 300
vertex -29 19 300
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -28 17 312
vertex -29 19 308
vertex -29 19 300
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -18 0 316
vertex -18 0 342
vertex -28 17 312
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -29 19 300
vertex -27 15 296
vertex -28 17 312
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -28 17 312
vertex -19 2 304
vertex -18 0 316
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -28 17 312
vertex -18 0 342
vertex -19 2 342
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -28 17 312
vertex -27 15 296
vertex -22 7 296
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -22 7 296
vertex -19 2 304
vertex -28 17 312
endloop
endfacet
facet normal -0.45 0.77 0.45
outer loop
vertex -1 33 312
vertex -2 35 308
vertex -28 17 312
endloop
endfacet
facet normal -0.45 0.77 0.45
outer loop
vertex -28 17 312
vertex -2 35 308
vertex -29 19 308
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -19 2 342
vertex -18 0 342
vertex 8 18 342
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 8 18 342
vertex -18 0 342
vertex 9 16 342
endloop
endfacet
facet normal -0.43 0.74 0.51
outer loop
vertex 8 18 342
vertex -28 17 312
vertex -19 2 342
endloop
endfacet
facet normal -0.43 0.74 0.51
outer loop
vertex -1 33 312
vertex -28 17 312
vertex 8 18 342
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex 0 31 296
vertex -27 15 296
vertex -29 19 300
endloop
endfacet
facet normal -0.35 0.61 -0.71
outer loop
vertex -29 19 300
vertex -2 35 300
vertex 0 31 296
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -22 7 296
vertex -27 15 296
vertex 5 23 296
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -27 15 296
vertex 0 31 296
vertex 5 23 296
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 5 23 296
vertex 8 18 342
vertex 9 16 342
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 9 16 342
vertex 9 16 316
vertex 5 23 296
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -2 35 300
vertex -2 35 308
vertex 5 23 296
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 5 23 296
vertex 0 31 296
vertex -2 35 300
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 5 23 296
vertex 9 16 316
vertex 8 18 304
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 5 23 296
vertex -2 35 308
vertex -1 33 312
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex -1 33 312
vertex 8 18 342
vertex 5 23 296
endloop
endfacet
facet normal 0.4 -0.69 -0.6
outer loop
vertex 5 23 296
vertex -19 2 304
vertex -22 7 296
endloop
endfacet
facet normal 0.4 -0.69 -0.6
outer loop
vertex 8 18 304
vertex -19 2 304
vertex 5 23 296
endloop
endfacet
facet normal 0 0 1
outer loop
vertex 63 42 390
vertex -62 -44 390
vertex 69 32 390
endloop
endfacet
facet normal 0 0 1
outer loop
vertex -68 -34 390
vertex -62 -44 390
vertex 63 42 390
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -69 -48 384
vertex -75 -38 384
vertex -75 -38 314
endloop
endfacet
facet normal -0.87 -0.5 0
outer loop
vertex -75 -38 314
vertex -69 -48 314
vertex -69 -48 384
endloop
endfacet
facet normal -0.39 -0.22 0.89
outer loop
vertex -66 -46 388
vertex -62 -44 390
vertex -68 -34 390
endloop
endfacet
facet normal -0.39 -0.22 0.89
outer loop
vertex -68 -34 390
vertex -72 -36 388
vertex -66 -46 388
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -66 -46 388
vertex -72 -36 388
vertex -75 -38 384
endloop
endfacet
facet normal -0.61 -0.35 0.71
outer loop
vertex -75 -38 384
vertex -69 -48 384
vertex -66 -46 388
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 70 46 384
vertex 76 36 384
vertex 76 36 314
endloop
endfacet
facet normal 0.87 0.5 0
outer loop
vertex 70 46 384
vertex 76 36 314
vertex 70 46 314
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 73 34 310
vertex 67 44 310
vertex 70 46 314
endloop
endfacet
facet normal 0.61 0.35 -0.71
outer loop
vertex 70 46 314
vertex 76 36 314
vertex 73 34 310
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -75 -38 314
vertex -72 -36 310
vertex -66 -46 310
endloop
endfacet
facet normal -0.61 -0.35 -0.71
outer loop
vertex -66 -46 310
vertex -69 -48 314
vertex -75 -38 314
endloop
endfacet
facet normal -0.39 -0.22 -0.89
outer loop
vertex -66 -46 310
vertex -72 -36 310
vertex -68 -34 308
endloop
endfacet
facet normal -0.39 -0.22 -0.89
outer loop
vertex -68 -34 308
vertex -62 -44 308
vertex -66 -46 310
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 69 32 308
vertex -69 -48 384
vertex -69 -48 314
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -69 -48 314
vertex -66 -46 310
vertex 69 32 308
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 69 32 390
vertex -62 -44 390
vertex 69 32 308
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 69 32 308
vertex 73 34 310
vertex 76 36 314
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 76 36 314
vertex 76 36 384
vertex 69 32 308
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex -62 -44 390
vertex -66 -46 388
vertex 69 32 308
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 69 32 308
vertex -66 -46 388
vertex -69 -48 384
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 69 32 308
vertex 73 34 388
vertex 69 32 390
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 69 32 308
vertex -66 -46 310
vertex -62 -44 308
endloop
endfacet
facet normal 0.5 -0.87 0
outer loop
vertex 76 36 384
vertex 73 34 388
vertex 69 32 308
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex -68 -34 308
vertex 63 42 308
vertex 69 32 308
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 69 32 308
vertex -62 -44 308
vertex -68 -34 308
endloop
endfacet
facet normal 0.39 0.22 -0.89
outer loop
vertex 63 42 308
vertex 67 44 310
vertex 69 32 308
endloop
endfacet
facet normal 0.39 0.22 -0.89
outer loop
vertex 67 44 310
vertex 73 34 310
vertex 69 32 308
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -75 -38 314
vertex -75 -38 384
vertex 67 44 388
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 70 46 314
vertex 67 44 310
vertex 67 44 388
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 67 44 388
vertex -72 -36 310
vertex -75 -38 314
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 67 44 388
vertex -72 -36 388
vertex -68 -34 390
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -68 -34 390
vertex 63 42 390
vertex 67 44 388
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -68 -34 308
vertex -72 -36 310
vertex 67 44 388
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 67 44 388
vertex 63 42 308
vertex -68 -34 308
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex -75 -38 384
vertex -72 -36 388
vertex 67 44 388
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 67 44 388
vertex 67 44 310
vertex 63 42 308
endloop
endfacet
facet normal -0.5 0.87 0
outer loop
vertex 67 44 388
vertex 70 46 384
vertex 70 46 314
endloop
endfacet
facet normal 0.39 0.22 0.89
outer loop
vertex 67 44 388
vertex 63 42 390
vertex 69 32 390
endloop
endfacet
facet normal 0.39 0.22 0.89
outer loop
vertex 69 32 390
vertex 73 34 388
vertex 67 44 388
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 76 36 384
vertex 70 46 384
vertex 67 44 388
endloop
endfacet
facet normal 0.61 0.35 0.71
outer loop
vertex 67 44 388
vertex 73 34 388
vertex 76 36 384
endloop
endfacet
endsolid mobi
```
<!-- 3d-preview:end -->

## How it works

```mermaid
flowchart LR
    S["Conversation AI<br/>(server)"] -- "WebSocket<br/>speech, behavior" --> P["Phone app<br/>face · camera · voice"]
    P -- "Bluetooth LE<br/>short commands" --> L["UNO Q · Linux side<br/>Bluetooth bridge only"]
    L -- "RPC<br/>bytes" --> M["UNO Q · microcontroller<br/>control core, 50 Hz:<br/>walking policy · IMU · safety"]
    I["IMU<br/>(on the driver board)"] -- "I2C" --> M
    M -- "servo bus, 1 Mbps<br/>3 ports on the driver board" --> V["20 servos<br/>HD-1910"]
```

One 50 Hz cycle reads all 20 servos and the IMU, handles the phone's commands and the safety checks, runs the walking
policy for the 12 leg joints, moves the arms and neck, and writes all 20 servo targets. The Linux side passes the
phone's Bluetooth messages through and makes no decisions. The robot side (firmware, Bluetooth protocol, simulation) is
in this repository. The phone app and the conversation server are not.

## Walking

All results are from simulation (MuJoCo) — nothing has walked on hardware. The simulation model is built from the v2
CAD (collision shapes from the printed parts, the real foot outline), and the servo model is a published bench fit of
the same servo, not yet checked against our own servos.

<div align="center"><img src="docs/media/v2/walk_demo.gif" width="340" alt="Mobi v2 scripted demo in simulation: gestures, walking, turning, side step, a push"></div>

<!-- v2-walk:begin -->
The board's walking policy is `D_s3_e`, picked from 3 training runs of 6,000 iterations (3 of 3 passed all four criteria of the walking report; the pick fell least under strong pushes). The numbers below come from the training simulator (MuJoCo Warp, 512 runs per condition) at the end of the training curriculum, where every robot is drawn at random within: servo gear friction 0.6–1.2 ×, command delay 10–35 ms, battery 6.4–8.2 V, foot–floor friction 0.3–1.2, IMU mounted up to ±3° off, head (phone) mass 0.75–1.05 × the design value. A push changes the whole body's velocity at once by that amount in a random direction; a 0.3 m/s push is about 0.4 N·s on the 1.3 kg robot.

| Check — policy `D_s3_e` | Result |
| --- | --- |
| Walking speed at 0.1 · 0.2 · 0.3 · 0.4 m/s commands | 0.10 · 0.18 · 0.27 · 0.34 m/s |
| Falls after a push while walking at 0.2 m/s — pushes of 0.3 · 0.4 · 0.5 · 0.6 m/s | 0% · 2% · 15% · 44% |
| Falls after the same pushes while standing | 0% · 1% · 12% · 52% |
| Falls while the arms and head make random gestures (standing, walking, turning) | 0% |
| Leg servo torque at the hardest 1% of moments, share of the servo's limit | 66% |

- **The same exported policy on CPU** — NumPy for the network, CPU MuJoCo with the servo model (delay, motor curve, load-dependent friction), i.e. the computation the board does: 0.20 m/s at a 0.2 m/s command, 0.84 rad/s at a 0.8 rad/s turn, no falls; with the worst end of the training ranges (35 ms delay, 1.2 × friction, 6.4 V) plus a 2° IMU error, a 0.3 m/s push while walking made 0% fall.
- **Delay matters most.** With a 0.3 m/s push while walking (CPU, 32 runs each): 0% fell at 35 ms from sensor reading to servo command, 6% at 50 ms and 53% at 70 ms — so the firmware has to stay under 35 ms.
- **The IMU is required.** With the IMU inputs held at 'upright and still' the robot stands, but falls 2.3 s after it starts walking.
- The GIF: stand, arms and head gesturing → walk forward 0.25 m/s → turn left 0.8 rad/s → turn right 0.8 rad/s → side step 0.15 m/s → walk 0.2 m/s + sideways push 0.3 m/s → stand — commands as the phone app would send them, written in a script.
<!-- v2-walk:end -->

Details: [robustness and the current policy](docs/reports/v2_robust.md) and the earlier [walking report](docs/reports/v2_walk.md) (in Korean).

## Firmware in the loop

The v2 firmware core (C++11, no heap, no exceptions) is the code meant for the UNO Q's microcontroller. On the PC it is
built as a library and connected to a simulated servo bus that speaks the FEETECH protocol byte by byte, the CPU
physics and a simulated phone. Results from the [firmware README](software/firmware/v2/README.md) (in Korean):

- A 0.2 m/s walk command gives 0.204 m/s; a 0.3 m/s push while walking does not make it fall.
- A lost phone link brings it to a stand after 0.32 s; servos that stop answering switch the torque off after 0.24 s.
- One cycle, servo read to servo write, takes 12.0 ms in the simulation, assuming 8 ms for the policy — the real
  policy time is measured on the board at start-up.
- The microcontroller sketch compiles for the UNO Q at 67% of its program space, with the network weights stored in
  half precision.
- Servo power may arrive after the board has started (USB first, switch later): the core keeps looking for missing
  servos and accepts a stand command about one second after all 20 answer. It never switches the torque on by itself.
- Until the phone app exists, a command console on the board stands in for the phone (`stand`, `walk:0.1`, `off`);
  the same commands can be rehearsed against the simulation (see [getting started](#getting-started)).

The firmware has not run on a board. Register addresses and the bus protocol of the servo come from public sources and
are marked as unverified; gestures are in the Bluetooth protocol but the v2 firmware does not accept them yet.

## Build it

| Resource | What is in it |
| --- | --- |
| [Assembly manual (draft)](hardware/assembly/v2/manual.md) | parts to print and buy, servo IDs and preparation, assembly steps, cables, first power-on (in Korean) |
| [Test prints](hardware/assembly/v2/test_prints.md) | three small pieces to print first — servo fit, chest window, hand — and what to check (in Korean) |
| [3D files](hardware/exports/v2/README.md) | STL in print orientation and STEP for every printed part — published with the release |
| [Firmware](software/firmware/v2/README.md) | control core, the 50 Hz cycle, safety, tests (in Korean) |
| [Board programs](software/firmware/v2/board/README.md) | the UNO Q sketch and the Linux Bluetooth bridge, compiling and uploading, toolchain setup (in Korean) |
| [Servo bench scripts](software/bench/hd1910/README.md) | scripts to run the day the servos arrive: find, set IDs, center, check direction, measure, fit the model (in Korean) |
| [Design report](docs/reports/v2_style.md) | shape, assembly check, print settings and masses (in Korean) |

## Repository layout

v1 and v2 sit side by side: v2 has its own folders or files next to the v1 ones, and the Python module names say which is
which (`cad.v2…`, `sim.v2…`).

| Folder | v1 (first generation) | v2 |
| --- | --- | --- |
| [`hardware/`](hardware/README.md) — **build it** | `cad/`, `assembly/`, `exports/` | `cad/v2/`, `assembly/v2/`, `exports/v2/` (at release) |
| [`software/`](software/README.md) — **make it move** | `firmware/`, `sim/`, `bench/` | `firmware/v2/`, `sim/v2/`, `bench/hd1910/` |
| [`params/`](params) — every dimension and setting | `robot.yaml`, `walk.yaml` | `v2.yaml` |
| [`docs/`](docs/README.md) — **records** | stage reports, design spec | `reports/v2_*.md` |
| [`tests/`](tests) — pytest | `test_*.py` | `test_v2_*.py` |

Shared by both: the Bluetooth protocol ([`software/protocol`](software/protocol/README.md)), the decision log
([`docs/DECISIONS.md`](docs/DECISIONS.md)) and the concept images. Most detailed documents — reports, decision log and
assembly manual — are written in Korean.

## Getting started

```bash
uv venv .venv --python 3.12 && uv pip install --python .venv/bin/python -r requirements.txt
source env.sh                    # venv + module paths (hardware/, software/) + headless MuJoCo
python -m pytest -q tests/test_v2_*.py -m "not slow"
```

Common commands (run from the repository root after `source env.sh`):

```bash
python -m cad.v2.robot                                   # whole-robot CAD: part masses and a figure (~1 min)
python -m cad.v2.look                                    # renders and a turntable GIF → out/v2/look/
python -m cad.v2.export                                  # print files (STL in print orientation, STEP) → out/v2/export/
python -m sim.v2.cpu_walk software/sim/v2/policy --vx 0.2               # the exported policy walking on CPU MuJoCo
python -m sim.v2.demo software/sim/v2/policy --out demo.gif             # the scripted demo above
python -m sim.v2.fw.gen && python -m sim.v2.fw.build     # firmware headers + PC build
python -m pytest -q tests/test_v2_fw_*.py tests/test_v2_bench.py        # firmware and bench-script tests
bash software/firmware/v2/board/build.sh                 # compile the UNO Q sketch (needs arduino-cli + arduino:zephyr)
python -m bench.mobi_tool --sil stand wait:5 walk:0.1 wait:4 stop wait:2 off   # phone commands to the firmware in simulation
python -m bench.hd1910.fit --dry-run                     # the servo bench scripts against a simulated servo
python -m cad.v2.readme_media                            # this page's media and generated blocks
```

Training needs a separate reinforcement-learning environment (`.venv-rl`, mjlab) and a GPU:
`python -m sim.v2.batch --bodies D --seeds 1 2 3 --jobs 3 --profile e --tag e`. The full command list is in
[CLAUDE.md](CLAUDE.md) (in Korean).

## Roadmap

| Stage | What | Status |
| --- | --- | --- |
| A | Direction: smaller redesign, servo and board choice, v1 kept on its own branch | done |
| B | Sizing in simulation: leg length, servo, phone on the head | done (simulation) |
| C | Servo check: protocol, registers, torque, speed, friction | bench scripts ready (tested against a simulated servo); waiting for servos |
| D | Detailed CAD: shell, legs, arms, head, assembly check, assembly manual draft | done (virtual); test prints next |
| E | Walking policy trained on the CAD shapes, exported for the board | done (simulation) |
| F | Electronics and firmware: servo bus, IMU, state machine, board programs | done in the loop and compiled; not run on a board |
| G | Documents and publication | in progress |
| H | Print, buy, assemble, measure the servos, first steps | next |
| — | Gestures in the v2 firmware, phone app | planned / on hold |

## Related projects

| Project | What it is | How Mobi differs |
| --- | --- | --- |
| [PhoneBot](https://phonebot.dev) | A low-cost biped that uses a phone in its torso for sensing and computing | The phone is the face; arms for gestures; the walking policy runs on the robot's board |
| [Reachy Mini](https://huggingface.co/blog/reachy-mini) | A desktop robot for conversation | Walks and gestures with its arms |
| [LOOI](https://www.originofbots.com/robot/looi-tangiblefuture) | A wheeled desk robot with a phone as its face | A two-legged humanoid body |
| [Open Duck Mini](https://hackaday.com/2025/04/05/disneys-bipedal-bdx-series-droid-gets-the-diy-treatment) | An open-source DIY biped | Conversation and expression first |
| [microban](https://github.com/Rhoban/microban) | A small 3D-printed humanoid from the Rhoban team (University of Bordeaux) with 19 DYNAMIXEL servos and a reinforcement-learning walking policy | v2 took its size class and leg structure as ideas — hip and ankle servo pairs whose axes meet, joints held from both sides — and served as the yardstick in sizing. Mobi's CAD and code are drawn anew; no microban files are in this repository |
| [Microduck](https://github.com/pollen-robotics/microduck) | A 25 cm duck-shaped biped from Pollen Robotics that walks with learned policies | Its training settings for small bipeds were the starting point of v2's sizing runs |
| [XGO-Duck](https://github.com/LuwuDynamics/xgoduck_hardware) | Luwu Dynamics' version of Microduck with FEETECH servos and an Arduino UNO Q | v2 uses the same servo, board and driver board; its published servo model and register addresses are where v2's servo model and servo protocol start. Mobi is a humanoid with a phone face |
| LiKU (Torooc) · Kebbi Air (NUWA Robotics) | Social robots | Their arms — no narrow wrist, a hand as thick as the forearm — inspired the proportions of v2's sleeve-like forearm and mitten hand |

## Previous generation (v1)

The first design — DYNAMIXEL servos, OpenCR, 43 cm, about 2.7 kg, with its CAD, walking research and firmware in the
loop — is kept unchanged on branch `v1` and tag `v1.0-virtual`. Its files are also still in this tree (see
[repository layout](#repository-layout)); its stage reports are listed in [docs](docs/README.md).

## License

- Code — Python, C++, board sketches, shell, JavaScript, Kotlin, page templates and YAML settings: [MIT](LICENSE).
- Documents, images and 3D files (STL, STEP): [CC BY 4.0](LICENSE-CC-BY-4.0.txt). You may reuse and redistribute
  them with credit to Mobi and this repository.

Third-party material:

- Vendor files (ROBOTIS STEP files and drawings, Seeed and Pololu documents, a GrabCAD model, the FEETECH HD-1910-C001
  STEP file) are not included; `python -m cad.vendor fetch` downloads them ([vendor/README.md](vendor/README.md)).
- Bought parts of v2 — servos, Arduino UNO Q, the Luwu driver board, the LED board, battery and phone — appear in the
  CAD, the renders and the 3D preview only as plain boxes, cylinders and plates sized from the makers' drawings and
  3D files. No manufacturer model is included.
- v2's simulated servo uses the parameter values of the published HD-1910 bench fit `1910_m6.json` from
  [LuwuDynamics/xgoduck_rl](https://github.com/LuwuDynamics/xgoduck_rl) (Apache-2.0). Servo register addresses follow
  public sources listed in the [electronics notes](docs/reports/v2_electronics_notes.md) (in Korean).
- microban (CC BY-NC-SA 4.0 hardware, GPL v3 code) was used as a reference for ideas only. The yardstick model of the
  sizing study is built at run time from a local copy that is not redistributed; the only values from it in this
  repository are a few servo-model numbers of the DYNAMIXEL XL330 (torque constant, resistance, current limit), noted
  where they are used in `software/sim/v2/sizing.yaml`.
- The human-gait comparison in the v1 walking research uses Fukuchi, Fukuchi & Duarte (2018), PeerJ 6:e4640, figshare
  [10.6084/m9.figshare.5722711](https://doi.org/10.6084/m9.figshare.5722711) (CC BY 4.0). The data is downloaded, not
  included.
