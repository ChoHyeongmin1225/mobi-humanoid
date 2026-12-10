# Software — make it move

The code that moves Mobi. So far all of it runs virtually — in MuJoCo simulation and as firmware built for the PC; it has
not been flashed to a board yet. The second generation (v2) has its own `v2/` folders next to the v1 ones.

## v2 (second generation)

| Folder | What is in it |
| --- | --- |
| [`firmware/v2/`](firmware/v2/README.md) | Firmware for the Arduino UNO Q — control core (`core/`, C++, walking policy included), generated headers (`gen/`), servo table (`servos.yaml`), servo registers (`hd1910.yaml`), board programs ([`board/`](firmware/v2/board/README.md): microcontroller sketch, Linux Bluetooth bridge) |
| [`sim/v2/`](sim/v2) | Simulation and walking for v2 — model built from the CAD (`skeleton`, `model_cad.json`), training (`train`, `batch`, `stage_*.yaml`), exported policy (`policy/`), the policy on CPU (`policy_net`, `cpu_walk`), checks (`sensitivity`, `gait`), demo GIF (`demo`), walking report (`walk_report`), firmware in the loop (`fw/`) |
| [`bench/hd1910/`](bench/hd1910/README.md) | Scripts to run the day the HD-1910 servos arrive — find, set IDs, center, check direction, measure, fit the servo model (all tried against a simulated servo) |
| [`protocol/`](protocol/README.md) | Phone ↔ robot Bluetooth LE protocol — shared with v1 |

Common commands, from the repository root after `source env.sh`:

```bash
python -m sim.v2.cpu_walk software/sim/v2/policy --vx 0.2               # the exported policy walking on CPU MuJoCo
python -m sim.v2.demo software/sim/v2/policy --out demo.gif             # scripted demo GIF
python -m sim.v2.fw.gen && python -m sim.v2.fw.build                    # firmware headers + PC build
python -m pytest -q tests/test_v2_fw_*.py tests/test_v2_bench.py        # firmware and bench-script tests
bash software/firmware/v2/board/build.sh                                # compile the UNO Q sketch (needs arduino-cli + arduino:zephyr)
python -m bench.hd1910.fit --dry-run                                    # bench scripts against a simulated servo
```

## v1 (first generation)

| Folder | What is in it |
| --- | --- |
| [`firmware/`](firmware/README.md) | Firmware — control core (`core/`, C++), generated headers (`gen/`), walking policy (`data/`), board sketches (`opencr/` for OpenCR, `ble_bridge/` for XIAO ESP32S3) |
| [`sim/`](sim/README.md) | Simulation (MuJoCo) — generated models (`mjcf/`), servo models and gates (`stage3/`), self-collision monitor (`collision/`), walking research and reinforcement learning (`walk/`), firmware in the loop (`sil/`), digital twin (`twin/`) |
| [`protocol/`](protocol/README.md) | Phone ↔ robot Bluetooth LE protocol (`ble.yaml`) and gesture list (`gestures.yaml`) — the firmware headers and app constants are generated from them |
| [`app/`](app/README.md) | Generated constants for the Android app (`gen/BleProtocol.kt`). The app itself is stage 6 |
| [`bench/`](bench/README.md) | Hardware bench tools — servo setup, bench tests (heat, speed, backlash), sending phone commands from a PC (`phone_tool`) |
| [`web/`](web) | Page templates — assembly and blueprint page, walking report, gesture report (built by `cad.blueprint`, `sim.walk.result_page`, `sim.twin.page`) |

## Common commands (v1)

Run from the repository root after `source env.sh`.

```bash
python -m sim.sil.gen && python -m sim.sil.build    # firmware headers + PC build (out/sil/libfw.so)
python -m bench.phone_tool --sil stand wait:5 walk:0.2 wait:5 stop    # phone commands to the firmware-driven simulation
python -m sim.sil.eval robust                       # 1,000 randomized runs through the firmware
bash software/firmware/build_sketches.sh            # compile both board sketches (needs the Arduino toolchain)
python -m sim.sil.gestures --quick                  # the six gestures through the firmware (monitor, torque, balance)
```

The reinforcement-learning environment (`.venv-rl`) and the Arduino toolchain (`vendor/tools/arduino`) are set up
separately when needed — see [CLAUDE.md](../CLAUDE.md) and [firmware/README.md](firmware/README.md) (in Korean).
