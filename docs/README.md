# Records

The design spec, decisions and stage reports written while building Mobi. They are in Korean.

| File | What is in it |
| --- | --- |
| [`SPEC.md`](SPEC.md) | Design spec of v1 (v1.18). Not edited day to day — changes go to the decision log and the reports first. v2 has no spec yet; its plan and reports are below |
| [`DECISIONS.md`](DECISIONS.md) | The user's decisions (by date, v2 at the top) and the numbered decisions made along the way, newest first |
| [`reports/`](reports) | Stage reports and figures — table below |
| [`media/`](media) | Images and GIFs used by the top-level README — `media/v2/` from `python -m cad.v2.readme_media`; the v1 files from `python -m cad.readme_media` |

## v2 reports (second generation)

| Stage | What | Report |
| --- | --- | --- |
| Plan | Why a smaller redesign, comparison with microban, servo choice, stages A – H | [v2_plan](reports/v2_plan.md) |
| B Sizing | Leg length, servo and phone on the head, in simulation | [v2_sizing](reports/v2_sizing.md) |
| C · F Electronics notes | Servo connector and protocol, boards, battery, the no-soldering setup | [v2_electronics_notes](reports/v2_electronics_notes.md) |
| D Detailed CAD | Shape, arms and hands, chest light, assembly check, print masses, leg strength (6-8) | [v2_style](reports/v2_style.md) · [assembly manual draft](../hardware/assembly/v2/manual.md) |
| E Walking | Training on the CAD shapes, foot comparison, the first policy for the board, sensitivity | [v2_walk](reports/v2_walk.md) |
| E · D Robustness | Joint play, servo zero errors, wider servo randomization; leg strength check and reinforcement; retraining on the reinforced legs — **the policy now on the board** | [v2_robust](reports/v2_robust.md) · [v2_strength](reports/v2_strength.md) |
| F Firmware | Control core on the microcontroller, firmware in the loop, board programs (draft) | [v2_firmware](reports/v2_firmware.md) · [firmware README](../software/firmware/v2/README.md) |

## v1 stage reports

| Stage | What | Report |
| --- | --- | --- |
| 0 Setup | Repository, parameters, servo / phone / dummy-phone models | [stage0](reports/stage0.md) |
| 1 Skeleton | Joint frames, box model, board placement, static torque | [stage1](reports/stage1.md) |
| 2 · 2.1 Part CAD | Brackets, torso, arms, legs, feet, head; interference, print and self-collision checks | [2](reports/stage2.md) · [2.1](reports/stage21.md) |
| 3 – 3.7 Simulation | CAD mass model, servo model, torque and walking gates, skeleton design, fall reflex, mechanical stops and guards | [3](reports/stage3.md) · [3.4](reports/stage34.md) · [3.6](reports/stage36_recheck.md) · [3.7](reports/stage37.md) |
| 5-1 Design freeze | Screws, inserts, cables, power hub, assembly order | [stage51](reports/stage51.md) · [assembly manual](../hardware/assembly/README.md) |
| Bought-part outlines | OpenCR, battery pack, hub, XIAO, charger module | [bought_outline](reports/bought_outline.md) |
| Walking research W0 – W3 · G1 | Reinforcement-learning walking, hardware comparison, rocker foot plate, final policy | [W0](reports/walk_w0.md) · [W1](reports/walk_w1.md) · [W2](reports/walk_w2.md) · [W3](reports/walk_w3.md) · [foot plate](reports/walk_foot_plate.md) · [final policy](reports/walk_final.md) |
| 4-1 Firmware in the loop | Firmware core attached to MuJoCo, the policy for the board, safety behavior | [stage41](reports/stage41.md) |
| 4-3 Gestures and gaze | Six gestures, gaze, shutdown motion, digital twin | [stage43](reports/stage43.md) |

## Old paths

On 2026-12-02 the repository was split into `hardware/`, `software/` and `docs/`. Records written before that date use
the old paths and are left as they were.

| Old path | Current path |
| --- | --- |
| `cad/` | `hardware/cad/` |
| `docs/assembly/` | `hardware/assembly/` |
| `docs/power_board_candidate/` | `hardware/power_board_candidate/` |
| `refs/` | `hardware/refs/` |
| `firmware/` · `sim/` · `protocol/` · `app/` · `bench/` · `web/` | `software/firmware/` · `software/sim/` · … |
| `SPEC.md` | `docs/SPEC.md` |

`params/`, `tests/`, `docs/reports/`, `docs/DECISIONS.md`, `out/` and `vendor/` did not move.
