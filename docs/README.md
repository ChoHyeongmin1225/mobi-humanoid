# Records

The design spec, decisions and stage reports written while building Mobi. They are in Korean.

| File | What is in it |
| --- | --- |
| [`SPEC.md`](SPEC.md) | Design spec (v1.18). Not edited day to day — changes go to the decision log and the reports first |
| [`DECISIONS.md`](DECISIONS.md) | The user's decisions and the decisions made along the way (1 – 139), newest first |
| [`reports/`](reports) | Stage reports and figures — table below |
| [`media/`](media) | Images and GIFs used by the top-level README (`python -m cad.readme_media`) |

## Stage reports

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
