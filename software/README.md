# Software — make it move

The code that moves Mobi. So far all of it runs virtually — in MuJoCo simulation and as firmware built for the PC; it has
not been flashed to a board yet.

| Folder | What is in it |
| --- | --- |
| [`firmware/`](firmware/README.md) | Firmware — control core (`core/`, C++), generated headers (`gen/`), walking policy (`data/`), board sketches (`opencr/` for OpenCR, `ble_bridge/` for XIAO ESP32S3) |
| [`sim/`](sim/README.md) | Simulation (MuJoCo) — generated models (`mjcf/`), servo models and gates (`stage3/`), self-collision monitor (`collision/`), walking research and reinforcement learning (`walk/`), firmware in the loop (`sil/`), digital twin (`twin/`) |
| [`protocol/`](protocol/README.md) | Phone ↔ robot Bluetooth LE protocol (`ble.yaml`) and gesture list (`gestures.yaml`) — the firmware headers and app constants are generated from them |
| [`app/`](app/README.md) | Generated constants for the Android app (`gen/BleProtocol.kt`). The app itself is stage 6 |
| [`bench/`](bench/README.md) | Hardware bench tools — servo setup, bench tests (heat, speed, backlash), sending phone commands from a PC (`phone_tool`) |
| [`web/`](web) | Page templates — assembly and blueprint page, walking report, gesture report (built by `cad.blueprint`, `sim.walk.result_page`, `sim.twin.page`) |

## Common commands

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
