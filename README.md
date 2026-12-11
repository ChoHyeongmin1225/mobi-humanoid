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

The parts list is in the [build guide](hardware/assembly/v2/Mobi_v2_build_guide.pdf), Hardware Reference — the bought parts,
cables and screws, and a drawing of every printed part. A priced bill of materials for v2 is not written yet.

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

The whole robot is on Onshape: the [Onshape assembly](https://cad.onshape.com/documents/d8810f08e0eb31b7235641ad/w/66ad431cab1215b068165b41/e/308ef7cd8bdab72b6a5e9dd3?renderMode=0&uiState=6b1c02b8a11d751588a6ba95) can be rotated, exploded and measured in
the browser, with every part named and colored. It is imported from a STEP export of the CAD, so it has no mates — the joints
do not move. The print-ready files (STL in print orientation and STEP for every printed part) are in
[`hardware/exports/v2`](hardware/exports/v2/README.md), with illustration models of the bought parts (servo, boards, battery)
in `stl/bought/`.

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
The board's walking policy is `D_s1_ez` (6,000 training iterations). It was trained before the legs were reinforced and then measured again on the reinforced legs: it passed all four criteria of the walking report there, and in the same CPU push tests (with and without 3° servo zero errors, and again with a fresh set of pushes) it fell less often than any of the 6 runs retrained on the new legs (all 6 of which passed the criteria too). The numbers below come from the training simulator (MuJoCo Warp, 512 runs per condition) at the end of the training curriculum, where every robot is drawn at random within: servo gear friction 0.6–1.2 ×, command delay 10–35 ms, battery 6.4–8.2 V, foot–floor friction 0.3–1.2, IMU mounted up to ±3° off, servo zero offsets up to ±2.9° per joint, head (phone) mass 0.75–1.05 × the design value. A push changes the whole body's velocity at once by that amount in a random direction; a 0.3 m/s push is about 0.4 N·s on the 1.3 kg robot.

| Check — policy `D_s1_ez` | Result |
| --- | --- |
| Walking speed at 0.1 · 0.2 · 0.3 · 0.4 m/s commands | 0.10 · 0.19 · 0.27 · 0.34 m/s |
| Falls after a push while walking at 0.2 m/s — pushes of 0.3 · 0.4 · 0.5 · 0.6 m/s | 0% · 2% · 15% · 47% |
| Falls after the same pushes while standing | 0% · 0% · 5% · 19% |
| Falls while the arms and head make random gestures (standing, walking, turning) | 0% |
| Leg servo torque at the hardest 1% of moments, share of the servo's limit | 64% |

- **The same exported policy on CPU** — NumPy for the network, CPU MuJoCo with the servo model (delay, motor curve, load-dependent friction), i.e. the computation the board does: 0.22 m/s at a 0.2 m/s command, 0.75 rad/s at a 0.8 rad/s turn, no falls; with the worst end of the training ranges (35 ms delay, 1.2 × friction, 6.4 V) plus a 2° IMU error, a 0.3 m/s push while walking made 0% fall.
- **Delay matters most.** With a 0.3 m/s push while walking (CPU, 32 runs each): 0% fell at 35 ms from sensor reading to servo command, 0% at 50 ms and 28% at 70 ms — so the firmware has to stay under 35 ms.
- **The IMU is required.** With the IMU inputs held at 'upright and still' the robot stands, but falls 1.4 s after it starts walking.
- The GIF: stand, arms and head gesturing → walk forward 0.25 m/s → turn left 0.8 rad/s → turn right 0.8 rad/s → side step 0.15 m/s → walk 0.2 m/s + sideways push 0.3 m/s → stand — commands as the phone app would send them, written in a script.
<!-- v2-walk:end -->

**Training.** The walking policy learns in 4,096 copies of Mobi at once, on one GPU (MuJoCo Warp, PPO). The clip shows the
whole batch, first before training (iteration 0) and then after 6,000 iterations — each copy with its own random walking
command, pushes, arm and head gestures, servo friction, battery voltage and IMU error, as in training. Full video:
[mp4, 18 s](docs/media/v2/train_4096.mp4).

<div align="center"><a href="docs/media/v2/train_4096.mp4"><img src="docs/media/v2/train_4096.gif" width="520" alt="4,096 copies of Mobi v2 simulated in parallel in one training run: before training they fall, after 6,000 iterations they walk"></a></div>

Details: [robustness and the current policy](docs/reports/v2_robust.md) and the earlier [walking report](docs/reports/v2_walk.md) (in Korean).

## Firmware in the loop

The v2 firmware core (C++11, no heap, no exceptions) is the code meant for the UNO Q's microcontroller. On the PC it is
built as a library and connected to a simulated servo bus that speaks the FEETECH protocol byte by byte, the CPU
physics and a simulated phone. The firmware tests, run with the board's current policy (numbers from
[`firmware.json`](docs/reports/v2_robust/firmware.json); the tests and the design are in the
[firmware README](software/firmware/v2/README.md), in Korean):

<!-- v2-fw:begin -->
- A 0.2 m/s walk command gives 0.217 m/s; a 0.3 m/s push while walking does not make it fall.
- A lost phone link brings it to a stand after 0.32 s; servos that stop answering switch the torque off after 0.25 s.
- One cycle, servo read to servo write, takes 12.0 ms in the simulation, assuming 8 ms for the policy — the real
  policy time is measured on the board at start-up.
- Servo power may arrive after the board has started (USB first, switch later): the core keeps looking for missing
  servos and accepts a stand command 1.1 s after their power comes on (re-zeroing the gyro included). It never switches the torque on by itself.
<!-- v2-fw:end -->
- The microcontroller sketch compiles for the UNO Q at 67% of its program space, with the network weights stored in
  half precision.
- Until the phone app exists, a command console on the board stands in for the phone (`stand`, `walk:0.1`, `off`);
  the same commands can be rehearsed against the simulation (see [getting started](#getting-started)).

The firmware has not run on a board. Register addresses and the bus protocol of the servo come from public sources and
are marked as unverified; gestures are in the Bluetooth protocol but the v2 firmware does not accept them yet.

## Build it

| Resource | What is in it |
| --- | --- |
| [Build guide (PDF)](hardware/assembly/v2/Mobi_v2_build_guide.pdf) | the step-by-step build guide in English: hardware reference with drawings of every printed part, servo preparation, one page per assembly step (insert, then fasten), wiring |
| [Assembly manual (draft)](hardware/assembly/v2/manual.md) | parts to print and buy, servo IDs and preparation, assembly steps, cables, first power-on (in Korean) |
| [Test prints](hardware/assembly/v2/test_prints.md) | three small pieces to print first — servo fit, chest window, hand — and what to check (in Korean) |
| [3D files](hardware/exports/v2/README.md) | STL in print orientation and STEP for every printed part |
| [Firmware](software/firmware/v2/README.md) | control core, the 50 Hz cycle, safety, tests (in Korean) |
| [Board programs](software/firmware/v2/board/README.md) | the UNO Q sketch and the Linux Bluetooth bridge, compiling and uploading, toolchain setup (in Korean) |
| [Servo bench scripts](software/bench/hd1910/README.md) | scripts to run the day the servos arrive: find, set IDs, center, check direction, measure, fit the model (in Korean) |
| [Design report](docs/reports/v2_style.md) | shape, assembly check, print settings and masses (in Korean) |

## Repository layout

v1 and v2 sit side by side: v2 has its own folders or files next to the v1 ones, and the Python module names say which is
which (`cad.v2…`, `sim.v2…`).

| Folder | v1 (first generation) | v2 |
| --- | --- | --- |
| [`hardware/`](hardware/README.md) — **build it** | `cad/`, `assembly/`, `exports/` | `cad/v2/`, `assembly/v2/`, `exports/v2/` |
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
| D | Detailed CAD: shell, legs, arms, head, assembly check, assembly manual draft | done (virtual), legs reinforced after a strength check; test prints next |
| E | Walking policy trained on the CAD shapes, exported for the board | done (simulation); a robustness pass added servo zero errors to training and checked joint backlash |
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
