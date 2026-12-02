# firmware

단계 4-1(펌웨어 SIL). 제어 코드는 하드웨어와 떼어 `core/`에 두고, PC에서 MuJoCo에 붙여 먼저 돌린다(`software/sim/sil` — `tests/test_sil_*.py`).

| 폴더 | 내용 |
| --- | --- |
| `core/` | 하드웨어와 뗀 펌웨어 코어(C++17, 힙·예외·OS 없음, float). `hal.h`(하드웨어와 맞닿는 곳) · `dxl2`(DYNAMIXEL Protocol 2.0) · `servo`(서보 층) · `imu`(기울기 필터) · `kin`·`estimator`(포획점 추정기) · `policy`(보행 정책) · `monitor`(자기 충돌 감시) · `proto`(폰 프레임) · `robot`(100 Hz 주기, 모드, 안전 동작) · `capi.cpp`(PC 시험용 C 인터페이스 — 보드에는 넣지 않는다) |
| `gen/` | 생성 헤더(`python -m sim.sil.gen`): 모델·정책 가중치·감시 모델·서보 표·설정·프로토콜. 손으로 고치지 않는다 |
| `data/` | 펌웨어에 넣은 보행 정책(`policy.npz`·`policy.json`). 바꾸려면 `python -m sim.sil.gen policy out/rl/<실행>` |
| `config.yaml` | 펌웨어 값 가운데 `params/robot.yaml`에 없는 것(주기, 하트비트, 배터리, 온도, 버튼, 핀). 넘어짐 반사의 나머지 값과 끄기 동작은 `params/robot.yaml` `safety`(v0.19)에 있다 |
| `opencr/` | OpenCR 1.0 스케치 — HAL만(서보 버스·IMU·UART·GPIO). `src/core`·`src/gen`은 위 폴더로 가는 링크 |
| `ble_bridge/` | XIAO ESP32S3 BLE 브리지 스케치(보드 패키지 esp32 4.0.0에 든 BLE 라이브러리 — NimBLE 기반, 따로 받을 라이브러리 없음). 광고 이름 `Mobi-<MAC 끝 4자리>` |
| `build_sketches.sh` | 두 스케치를 arduino-cli로 컴파일해 보는 스크립트(올리지는 않는다) |

프로토콜은 `software/protocol/ble.yaml`·`gestures.yaml` 한 곳에만 적는다(→ `gen/proto_gen.h`, 앱용 `software/app/gen/BleProtocol.kt`).

## PC에서(SIL)

```
python -m sim.sil.gen            # 생성 헤더
python -m sim.sil.build          # out/sil/libfw.so (g++)
python -m pytest -q tests/test_sil_core.py tests/test_sil_bus.py tests/test_sil_robot.py tests/test_servo_config.py
python -m sim.sil.falls          # 넘어짐 묶음 344번을 펌웨어로
python -m sim.sil.eval robust    # 무작위 1,000회를 펌웨어로
python -m sim.sil.gestures       # 몸짓 묶음(단계 4-3): 길·이름값·무작위 64벌 — `falls`는 몸짓 도중 넘어짐, `one bow 0 150`은 하나만
python -m sim.sil.gaze           # 시선: 고개 동작을 GAZE로, 몸짓과 겹칠 때, 걸으며, 늦음
python -m bench.phone_tool --sil stand wait:5 walk:0.2 wait:5 stop     # 폰 대신 명령을 보내는 PC 시험 도구(실물은 --port /dev/ttyACM0)
python -m bench.servo_config --dry-run --joint l_knee                   # 서보 설정 스크립트
```

## 몸짓 · 시선 · 끄기 동작(단계 4-3)

**몸짓(GESTURE)** — 동작은 `params/robot.yaml` gestures(자세 열쇠), 표는 `gen/gesture_data.h`, 재생기는 `core/robot.cpp`의 `Gesture`. 자세한 결과는 `docs/reports/stage43.md`.

| 무엇 | 약속 |
| --- | --- |
| 받는 때 | 팔·몸통을 쓰는 몸짓(wave·point·hug·bow·talk)은 **서서 버티는 동안에만**. 고개만 쓰는 몸짓(nod)은 앉아서도 걸으면서도(목이 시선을 따르는 동안이면) |
| `side` | 0 두 팔 · 1 오른팔 · 2 왼팔(오른팔의 것을 좌우로 뒤집는다). 팔을 안 쓰는 몸짓에서는 뜻이 없다 |
| `speed` | % — 50~150으로 자른다. 0은 100. 열쇠 사이의 시간이 그만큼 늘고 준다 |
| 끝 알림 | EVENT 7(GESTURE_DONE) `arg = id + (결과 << 8)` — 결과 0 끝까지 함 · 1 받지 않음 · 2 도중에 그만둠. 도는 동안 STATE flags의 5번 비트 |
| 받지 않는 때 | 모르는 번호, 다른 몸짓이 도는 중, 서 있지 않음(팔·몸통 몸짓), 폰 연결 끊김·폰 빠짐·과열·들려서 기움·끄는 중·넘어지는 중 |
| 그만두는 때 | STOP 0, 걷기·앉기·끄기 명령, 폰 연결 끊김, 폰 빠짐, 과열, 들려서 기움, 자기 충돌 감시가 목표를 버림 → 1초에 걸쳐 서기 자세로 돌아간 뒤 다음 일을 한다. STOP 1(자세 고정)·넘어짐은 그 자리에서 그만둔다 |
| 균형 | 열쇠마다 무게중심의 앞뒤 자리가 서기와 같게 발목·고관절 각을 같이 바꾼다(생성기가 이름값 모델로 풀어 표에 넣는다). 몸짓 동안 앞뒤 무게중심 추정은 멈춘다 |
| 넘어짐 반사 | 몸통을 숙이는 몸짓(인사) 동안에는 '빠르게 기울 때만'이라는 조건 없이 건다. 목 반사가 켜졌는데 넘어지지 않고 30° 안으로 0.5초 돌아오면 반사를 푼다 |
| 고개 | 몸짓이 정한 팬·틸트는 시선(GAZE)에 **더하는** 값이다. 시선의 상한(180°/s·3000°/s²)과는 따로라 겹치면 목 속도가 그 위로 간다(같은 축에서 282°/s까지 — 폰 하중·목 토크는 한도 안) |

**시선(GAZE)** — 속도 프로파일의 식을 바꿨다(`Gaze::step`, 파이썬 기준 `software/sim/sil/gaze.py profile_step`). 4-1의 식은 목표 크기에 따라(30.00° 같은 값) 목표에 멎지 않고 ±2.4°로 계속 오갔다.
새 식은 주기마다 '남은 거리 안에서 멈출 수 있는 가장 큰 속도'까지만 올린다 — 속도·가속이 늘 한도 안이고 멎은 뒤 움직이지 않는다.

**끄기 동작** — 자세 열쇠는 params `safety.shutdown_motion`. 4-3에서 두 가지를 고쳤다: 끄기 동작 동안 IMU 발목 보정에 한도(4°)를 둬 감시가 목표를 버리는 일을 없앴고,
끝부분을 '받친 두 팔을 옆으로 벌려 몸통을 내려놓기'로 바꿨다(팔을 거두는 순간 몸통이 떨어지던 것 — 폰 하중 3.8 N → 0.2 N). 앉기 3초 + 열쇠 16.5초 + 0.5초 = 20초 걸린다.

## 보드에 올리기(단계 5)

두 스케치는 **이 PC에서 컴파일까지 확인했다(2026-11-26). 보드에 올려 본 적은 없다.**

| 스케치 | 보드(FQBN) | 도구 | 결과 |
| --- | --- | --- | --- |
| `opencr/opencr.ino` | OpenCR Board (`OpenCR:OpenCR:OpenCR`) | 보드 패키지 OpenCR 1.5.3(gcc-arm 5.4, `-std=gnu++11`) | 프로그램 397,224바이트(768 KB의 50% — 단계 4-3의 몸짓 표·재생기를 넣은 뒤. 4-1은 393,472바이트), 정적 메모리 101 KB(RAM 251 KB). 우리 코드 경고 0, 배정밀도 계산 0(단정밀도 FPU만 쓴다) |
| `ble_bridge/ble_bridge.ino` | XIAO_ESP32S3 (`esp32:esp32:XIAO_ESP32S3`) | 보드 패키지 esp32 4.0.0 | 프로그램 624,768바이트(18%), 메모리 28 KB(8%). 우리 코드 경고 0 |

```
bash software/firmware/build_sketches.sh            # 둘 다(기록은 out/arduino/<스케치>.log)
bash software/firmware/build_sketches.sh opencr     # 하나만
```

**컴파일 도구 받기**(저장소에 넣지 않는다 — `vendor/tools/arduino`, 약 7.8 GB. ESP32 패키지가 모든 칩의 라이브러리를 같이 받아 크다):

```
A=$PWD/vendor/tools/arduino; mkdir -p $A/cli $A/data $A/downloads $A/user
curl -fsSL https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Linux_64bit.tar.gz | tar -xz -C $A/cli
export ARDUINO_DIRECTORIES_DATA=$A/data ARDUINO_DIRECTORIES_DOWNLOADS=$A/downloads ARDUINO_DIRECTORIES_USER=$A/user
URLS=https://raw.githubusercontent.com/ROBOTIS-GIT/OpenCR/master/arduino/opencr_release/package_opencr_index.json,https://espressif.github.io/arduino-esp32/package_esp32_index.json
$A/cli/arduino-cli core update-index --additional-urls $URLS
$A/cli/arduino-cli core install OpenCR:OpenCR esp32:esp32 --additional-urls $URLS
```

- OpenCR 패키지의 ARM 컴파일러(gcc-arm-none-eabi 5.4-2016q2, 93 MB)는 launchpad.net 주소가 시간 초과로 안 받아질 수 있다. 그때는 넘겨받는 주소
  (`https://launchpadlibrarian.net/268330503/gcc-arm-none-eabi-5_4-2016q2-20160622-linux.tar.bz2`)에서 직접 받아 SHA-256
  (`9910b6b5df12efe564dbb3856bf1599d4c16178a6f28bd8a23c9e5c3edc219e4` — 패키지 색인의 값)을 대조한 뒤 `$A/downloads/packages/`에 두고 다시 설치한다
  (이 PC에 받아 둔 사본: `vendor/tools/arduino/manual/`). 이 컴파일러는 32비트 프로그램이다(이 PC는 32비트 실행 환경이 있어 돈다).
- **NimBLE-Arduino(2.5.2)는 esp32 4.0.0에서 라이브러리 안이 컴파일되지 않는다**(2026-11-26 확인). 그래서 브리지는 보드 패키지에 든 BLE 라이브러리(`BLE.h`)로 썼다 —
  esp32 4.0.0 이상이 필요하고(3.x에는 이 라이브러리가 없다) 따로 받을 라이브러리는 없다.
- Mac의 Arduino IDE로도 같다: 보드 매니저에서 OpenCR(위 색인 주소 추가)과 esp32 4.0.0 이상을 깔고 스케치 폴더를 연다.
  `src/core`·`src/gen` 링크를 IDE가 따라가지 못하면 그 두 폴더를 스케치의 `src/` 아래에 복사한다(arduino-cli는 링크를 따라간다).

**컴파일하면서 보드 패키지의 코드에서 확인해 고친 것**(쓰기만 하고 컴파일하지 않았던 첫 판은 이 다섯이 틀려 있었다):

| 무엇 | 확인한 사실 | 고친 것 |
| --- | --- | --- |
| 서보 버스 방향 | OpenCR에는 방향 핀 이름이 없고 `drv_dxl_tx_enable()`로 돌린다. 쓰기는 기다리지 않는 방식이라 `flush()` 뒤에 돌려야 한다 | 보드 패키지의 DynamixelSDK 포트 코드와 같은 순서로 |
| IMU 눈금·주기 | 두 칩(MPU9250·ICM-20648) 모두 자이로 ±2000 °/s, 가속도계 ±2 g. `update()`는 `begin(hz)`의 주기로만 새 값을 낸다(기본 200 Hz). 칩 안 저역 통과는 자이로 41~51 Hz · 가속도계 50 Hz | `begin(1000)`으로 1 kHz, 서보 응답을 기다리는 동안에도 IMU를 모은다 |
| 자이로 영점 | `gyroRaw`는 영점을 빼지 않은 값이다(칩마다 몇 °/s — 기울기 추정이 몇 도 어긋난다. 평가에 넣은 치우침은 ±1.1 °/s). `gyroData`가 켤 때 잰 영점을 뺀 값 | `gyroData`를 쓴다. **켜고 1초쯤은 로봇을 가만히 둔다**(영점을 재는 동안) |
| USB 쓰기 | `Serial.write`는 PC가 읽지 않으면 100 ms까지 기다린다(제어 주기가 멈춘다) | 기다리지 않는 쓰기로, 자리가 없으면 그 프레임을 버린다 |
| BLE 라이브러리 | 위 — NimBLE-Arduino 2.x는 콜백 모양이 1.x와 다르고, esp32 4.0.0에서는 아예 컴파일되지 않는다 | 보드 패키지의 BLE 라이브러리로 옮겨 씀. 본딩한 폰만 받는 규칙은 암호화가 끝난 뒤 본딩 목록과 견주는 방식으로 |

확인 목록(실물로만 답이 나오는 것):

| # | 확인할 것 | 어디 |
| --- | --- | --- |
| 1 | IMU 칩의 축이 기판(STEP) 축과 같은가 — 로봇을 앞으로 숙이면 STATE의 pitch가 +, 오른쪽으로 기울이면 roll이 +인지 | `opencr.ino`의 `pollImu`, `gen/model_data.h` IMU_MOUNT |
| 2 | IMU 칩 안 저역 통과(41~51 Hz, 지연 몇 ms)를 그대로 두고 걷는가 — 시뮬의 IMU에는 이 지연이 없다 | 걸음 시험 |
| 3 | 서보 버스 2 Mbps에서 20개 Sync Read 100 Hz 10분 오류 0(SPEC 11장) — 시간 넘김·CRC 수는 `Dxl2`의 `n_timeout`·`n_crc` | 서보 다 단 뒤 |
| 4 | 한 주기 계산 시간(정책 + 추정기 + 감시)이 5 ms 안인가 — PC에서는 정책 0.03 ms · 감시 0.01~0.06 ms(보드는 수십 배 느리다. 버스에 3.2 ms를 쓰므로 주기 10 ms의 여유를 꼭 잰다) | `Robot::loop` 앞뒤 `micros()` |
| 5 | GPIO 핀(`config.yaml` pins)과 실제 배선, OFF 핀 High에 스위치 모듈이 꺼지는 데 걸리는 시간 | 허브 납땜 뒤 |
| 6 | BLE: 폰이 MTU 247·2M PHY로 붙는가, 처음 붙은 폰과 본딩하고 다른 폰은 끊는가, `unbond`로 지워지는가, GAZE 명령에서 목이 움직이기 시작할 때까지 50 ms 이하(SPEC 11장) | 앱 또는 PC 시험 도구 |
| 7 | 서보 설정 스크립트(`python -m bench.servo_config`)를 실물 서보 하나에 — 특히 통신 속도를 바꾼 직후의 다시 읽기 | U2D2 |
| 8 | PC 시험 도구(`python -m bench.phone_tool --port /dev/ttyACM0 …`)로 USB 시리얼 명령이 듣는가 | OpenCR USB |
| 9 | 몸짓 여섯을 속도 50·100·150%로: 자기 충돌 감시 알림(EVENT 9)이 없는가, 발바닥이 뜨지 않는가, 팔이 목표를 따라가는가(시뮬은 150%에서 서보 무부하 속도의 75%) | 서서, 시험용 폰으로 |
| 10 | 인사(몸통 25°)에서 실제 기울기 — 시뮬은 서보 처짐을 더해 30°(무작위 벌에서 가장 큰 값은 보고서에). 목 반사 각 45°까지의 여유 | 인사 |
| 11 | 고개가 목표에 멎은 뒤 떨지 않는가(30° 같은 값 포함), GAZE를 받은 뒤 목이 움직이기까지 — 시뮬에서 보드 쪽 몫은 32~47 ms | 시선 |
| 12 | 끄기 동작: 뒤로 넘어가 아래팔로 닿을 때와 내려놓을 때 폰이 받침에서 떨어지지 않는가(시뮬의 폰 하중 가운데 1.9 N · 최대 3.4 N), 어깨 서보·아래팔 상태 | 끄기, 시험용 폰 · 부드러운 바닥부터 |
