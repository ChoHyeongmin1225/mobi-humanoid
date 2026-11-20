# firmware

단계 4-1(펌웨어 SIL). 제어 코드는 하드웨어와 떼어 `core/`에 두고, PC에서 MuJoCo에 붙여 먼저 돌린다(`sim/sil` — `tests/test_sil_*.py`).

| 폴더 | 내용 |
| --- | --- |
| `core/` | 하드웨어와 뗀 펌웨어 코어(C++17, 힙·예외·OS 없음, float). `hal.h`(하드웨어와 맞닿는 곳) · `dxl2`(DYNAMIXEL Protocol 2.0) · `servo`(서보 층) · `imu`(기울기 필터) · `kin`·`estimator`(포획점 추정기) · `policy`(보행 정책) · `monitor`(자기 충돌 감시) · `proto`(폰 프레임) · `robot`(100 Hz 주기, 모드, 안전 동작) · `capi.cpp`(PC 시험용 C 인터페이스 — 보드에는 넣지 않는다) |
| `gen/` | 생성 헤더(`python -m sim.sil.gen`): 모델·정책 가중치·감시 모델·서보 표·설정·프로토콜. 손으로 고치지 않는다 |
| `data/` | 펌웨어에 넣은 보행 정책(`policy.npz`·`policy.json`). 바꾸려면 `python -m sim.sil.gen policy out/rl/<실행>` |
| `config.yaml` | 펌웨어 값 가운데 `params/robot.yaml`에 없는 것(주기, 하트비트, 배터리, 온도, 버튼, 넘어짐 반사의 나머지 값, 끄기 동작, 핀) |
| `opencr/` | OpenCR 1.0 스케치 — HAL만(서보 버스·IMU·UART·GPIO). `src/core`·`src/gen`은 위 폴더로 가는 링크 |
| `ble_bridge/` | XIAO ESP32S3 BLE 브리지 스케치(NimBLE-Arduino) |

프로토콜은 `protocol/ble.yaml`·`gestures.yaml` 한 곳에만 적는다(→ `gen/proto_gen.h`, 앱용 `app/gen/BleProtocol.kt`).

## PC에서(SIL)

```
python -m sim.sil.gen            # 생성 헤더
python -m sim.sil.build          # out/sil/libfw.so (g++)
python -m pytest -q tests/test_sil_core.py tests/test_sil_bus.py tests/test_sil_robot.py tests/test_servo_config.py
python -m sim.sil.falls          # 넘어짐 묶음 344번을 펌웨어로
python -m sim.sil.eval robust    # 무작위 1,000회를 펌웨어로
python -m bench.phone_tool --sil stand wait:5 walk:0.2 wait:5 stop     # 폰 대신 명령을 보내는 PC 시험 도구(실물은 --port /dev/ttyACM0)
python -m bench.servo_config --dry-run --joint l_knee                   # 서보 설정 스크립트
```

## 보드에 올리기(단계 5 — 아직 컴파일해 보지 않았다)

이 PC에는 ARM·ESP32 컴파일러가 없어 두 스케치는 **컴파일과 실물 확인을 하지 않았다**. 코어는 PC용(g++ `-Wall -Wextra -Werror`)으로만 빌드했다.

1. Arduino IDE에서 `opencr/opencr.ino`(보드: OpenCR Board)와 `ble_bridge/ble_bridge.ino`(보드: XIAO_ESP32S3, 라이브러리: NimBLE-Arduino)를 연다.
   `src/core`·`src/gen` 링크를 IDE가 따라가지 못하면 그 두 폴더를 스케치의 `src/` 아래에 복사한다(`capi.cpp`는 빼고).
2. 확인 목록(실물로만 답이 나오는 것):

| # | 확인할 것 | 어디 |
| --- | --- | --- |
| 1 | 두 스케치가 컴파일되는가(OpenCR: STM32F746, 정책 가중치 180 kB + 감시 표 40 kB가 플래시에 들어가는가) | Arduino IDE |
| 2 | IMU 원시값의 이름과 눈금(`gyroRaw`·`accRaw`, 16.4 LSB/(°/s)·16384 LSB/g) | `opencr.ino` |
| 3 | IMU 칩의 축이 기판(STEP) 축과 같은가 — 로봇을 앞으로 숙이면 STATE의 pitch가 +, 오른쪽으로 기울이면 roll이 +인지 | `opencr.ino`의 축 맞춤, `gen/model_data.h` IMU_MOUNT |
| 4 | 서보 버스 2 Mbps에서 20개 Sync Read 100 Hz 10분 오류 0(SPEC 11장) — 시간 넘김·CRC 수는 `Dxl2`의 `n_timeout`·`n_crc` | 서보 다 단 뒤 |
| 5 | 한 주기 계산 시간(정책 + 추정기 + 감시)이 5 ms 안인가 — PC에서는 정책 0.02 ms · 감시 0.06 ms | `Robot::loop` 앞뒤 `micros()` |
| 6 | GPIO 핀(`config.yaml` pins)과 실제 배선, OFF 핀 High에 스위치 모듈이 꺼지는 데 걸리는 시간 | 허브 납땜 뒤 |
| 7 | BLE: 폰이 MTU 247·2M PHY로 붙는가, 본딩한 폰만 받는가, GAZE 명령에서 목이 움직이기 시작할 때까지 50 ms 이하(SPEC 11장) | 앱 또는 PC 시험 도구 |
| 8 | 서보 설정 스크립트(`python -m bench.servo_config`)를 실물 서보 하나에 — 특히 통신 속도를 바꾼 직후의 다시 읽기 | U2D2 |
