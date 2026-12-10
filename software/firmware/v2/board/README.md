# Mobi v2 보드 프로그램(단계 F 일감 9)

Arduino UNO Q + Luwu "Robot Driver Board for Arduino UNO Q" V1.1에 올리는 프로그램 둘. **실물로 확인한 것은 없다** — 컴파일까지만 했다(2026-12-10).

| 자리 | 무엇 |
| --- | --- |
| `mcu/` | 마이크로컨트롤러(STM32U585, Zephyr) 스케치 — 펌웨어 코어 전체(`../core` · `../gen`, 정책 포함)를 돌린다. 이 폴더의 파일은 HAL(`hal_unoq.h`) · IMU 드라이버(`qmi8658.*`) · 플래시 store(`store_flash.*`) · 스레드(`mcu.ino`)뿐 |
| `mcu/src/core` · `mcu/src/gen` | 복사본이 아니라 `software/firmware/v2/core` · `gen`으로 가는 링크(v1 opencr 스케치와 같은 방식 — 늘 같다) |
| `linux/bridge.py` | 리눅스 쪽 다리: 폰(BLE GATT, `software/protocol/ble.yaml` 그대로) ↔ 코어의 바이트 흐름(Bridge RPC). 판단은 하지 않는다 |
| `linux/mobi_console.py` | 명령 콘솔: 폰 없이 보드의 셸에서 서기 · 걷기 · 끄기(다리와 같은 라우터 길). 아래 '명령 콘솔' |
| `linux/mobi_proto.py` | 콘솔이 쓰는 규약(프레임 만들기 · 풀기) — 생성 파일(`python -m sim.v2.fw.gen`, 손으로 고치지 않는다), 파이썬 표준 모듈만 |
| `build.sh` | arduino-cli로 컴파일(`--dev` 개발 빌드, `--upload 포트`) |

## 크기 — 가중치를 반정밀도로 두어 들어간다(2026-12-10 결정: 정책은 마이크로컨트롤러에)

| 빌드 | 프로그램 | 칸(보드 패키지) | 정적 메모리 |
| --- | --- | --- | --- |
| `build.sh`(출시) | **534,272바이트(67%)** | 786,432 | 77,868 / 262,144(29%) |
| `build.sh --dev` | 537,200바이트(68%) | 786,432 | 79,048 / 262,144(30%) |
| (참고) 서보 다시 찾기 전의 판(2026-12-10 오전) | 533,080 · `--dev` 536,008 | | 77,136 · 78,316 |
| (참고) 단정밀도 가중치였던 9a 판 | 934,336바이트(118%) — 크기에서 멈췄다. 정적 링크로도 71,128바이트 넘쳤다 | | |

- 가중치 200,704개 × 2바이트 = 392 KB(IEEE 반정밀도 비트 `uint16_t` — `python -m sim.v2.fw.gen`), 편향 · 정규화 · 서기 자세는 단정밀도. 그 밖의 코드는 약 46 KB.
- 칸은 보드 패키지의 플래시 나눔이 정한다: 2 MB 가운데 Zephyr 펌웨어 768 KB · 부팅 그림 192 KB · **스케치 768 KB(0x08100000~)** · storage 256 KB
  (보드 패키지 `variants/arduino_uno_q_stm32u585xx/*.overlay`, `boards.txt`의 `unoq.upload.maximum_size=786432` — 2026-12-10의 upstream main도 같다).
- 반정밀도의 대가(`tests/test_v2_fw_policy.py`): 반올림 오차는 가중치 하나에 최대 2.4e-4(상대 2^-11). float32 정책과의 차는 무작위 관측 5,000개에서
  행동 7.7e-4 · 서보 목표 각 0.022°, CPU 물리에서 걷는 8초 동안 행동 2.3e-4 · 0.0066° — 서보 한 눈금(0.088°)보다 작다.
- 계산(`core/policy.cpp`): 가중치는 곱할 때 float로 푼다 — ARM FPU에서는 `VCVTB.F32.F16` 한 명령(인라인 어셈블리 — `-mfp16-format` 옵션이 필요 없다),
  PC에서는 비트 연산(65,536개 모든 값에서 numpy와 비트까지 같다). 합은 누적기 넷으로 나눈다(곱셈-덧셈이 앞 결과를 기다리지 않게 — 더하는 순서만 달라진다:
  반정밀도 기준과의 차 9.5e-6 → 5.8e-6). 안쪽 고리는 곱셈-덧셈 넷에 23명령(디스어셈블).

## 빌드 · 올리기

```
bash software/firmware/v2/board/build.sh                              # 출시 빌드
bash software/firmware/v2/board/build.sh --dev --upload /dev/ttyACM0  # 개발 빌드를 올린다(USB-C로 PC에 붙인 UNO Q)
```

- FQBN `arduino:zephyr:unoq`(보드 패키지 "Arduino UNO Q Board" `arduino:zephyr` 1.1.0, 컴파일러 arm-zephyr-eabi GCC 14.3.0, `-Os`), 라이브러리 Arduino_RouterBridge 0.4.4(+ Arduino_RPClite 0.3.1 · MsgPack 0.4.2).
  스케치는 기본이 '동적'(Zephyr llext로 적재) · 'Linux를 기다림' — 리눅스가 다 켜진 뒤에 시작한다.
- 올리기는 보드 패키지의 `remoteocd`가 리눅스 쪽을 거쳐 SWD로 쓴다(App Lab · Arduino IDE와 같은 길). 보드 안에서 App Lab으로 올려도 된다(스케치 폴더 = `mcu`).
- 결과 · 기록: `out/arduino/v2_mcu[_dev]/`, `out/arduino/v2_mcu[_dev].log`.

**컴파일 도구 받기**(저장소 밖 `vendor/tools/arduino` — v1 도구와 같은 자리, 추가 약 1 GB):

```
A=$PWD/vendor/tools/arduino
export ARDUINO_DIRECTORIES_DATA=$A/data ARDUINO_DIRECTORIES_DOWNLOADS=$A/downloads ARDUINO_DIRECTORIES_USER=$A/user
$A/cli/arduino-cli core update-index
$A/cli/arduino-cli core install arduino:zephyr@1.1.0          # 기본 색인에 있다(없으면 --additional-urls https://downloads.arduino.cc/packages/package_zephyr_index.json)
$A/cli/arduino-cli lib install Arduino_RouterBridge@0.4.4     # Arduino_RPClite · MsgPack 등이 같이 온다
```

## 마이크로컨트롤러 쪽의 짜임

| 스레드(우선순위, 작을수록 먼저) | 하는 일 |
| --- | --- |
| 제어(2) | 켤 때 정책을 20번 돌려 한 걸음의 시간을 잰다 → `Robot::loop()`를 50 Hz로. 다음 주기까지 잔다 |
| IMU(4) | 2 ms마다 QMI8658A를 읽어 새 값만 더한다 → 제어 주기가 '지난번 뒤의 평균'을 가져간다(`imu_read`) |
| 브리지 받기(5, 라이브러리) | 리눅스가 보낸 알림 `mobi_rx`의 바이트를 고리(`link_in`)에 넣기만 한다 |
| `loop()`(14) | 코어가 낸 바이트(`link_out`)를 128바이트씩 알림 `mobi_tx`로 보낸다. 5초마다 한 줄을 Monitor(`Serial`)에 찍는다 |

- 사이는 잠금 없는 바이트 고리(`ring.h`)와 IMU 합의 짧은 스핀락뿐이다. 제어 스레드는 Bridge · Serial을 부르지 않는다(리눅스가 늦어도 주기가 밀리지 않는다).
- Monitor 한 줄: `mobi pol_us avg/min/max … cycles … overruns … mode … servos missing 0x… imu n/err … link drop …`(개발 빌드는 `read->write avg/max`도).
  보는 법: 보드에서 `nc 127.0.0.1 7500`(라우터의 Monitor 중계), 또는 App Lab의 콘솔.
- 기울기 영점(개발 빌드): 로봇을 평평한 곳에 서기 자세로 붙든 채 `python3 bridge.py --zero-tilt` → 코어의 `dev_zero_tilt()`(끝나면 store에 남는다).
  **열린 규약 항목**: 지금은 개발 빌드의 RPC `mobi_zero_tilt`(리눅스에서만)뿐이다. 출시 빌드에서 폰 앱이 거는 길(ble.yaml의 메시지 — 예: SET_MODE의 정비 모드나
  새 메시지 + 안전 조건: 힘 없음 · 똑바로 · 가만히)은 아직 정하지 않았다.

## Zephyr 콘솔이 서보 버스(D0 · D1)에 쓴다 — 스케치로는 막지 못한다

보드 패키지의 Zephyr 펌웨어(적재기)가 `zephyr,console = &usart1` · `zephyr,shell-uart = &usart1`로 빌드되어 있고(`firmwares/zephyr-arduino_uno_q_stm32u585xx.dts`),
`CONFIG_UART_CONSOLE` · `CONFIG_EARLY_CONSOLE` · `CONFIG_BOOT_BANNER` · `CONFIG_LOG_BACKEND_UART`가 켜져 있다(`.config`). 켤 때의 글('Booting Zephyr OS build …',
적재기가 스케치를 부르기 전의 `printk` 세 줄)은 스케치가 돌기 전에 115200 bps로 나간다. 스케치에는 콘솔을 바꾸는 기호가 내보내져 있지 않다(`syms-dynamic.ld` —
`printk`만 있다) — **스케치나 빌드 설정으로는 막을 수 없다.** 그 뒤의 `printk` · 로그는 `Serial1.begin(1000000)` 뒤라 1 Mbps로 나간다.

- 해가 없다고 보는 까닭: 115200 bps의 0 비트는 8.7 µs로, 1 Mbps 수신기에는 시작 비트 + 7비트 이상의 0이 된다 → 받는 바이트는 0x00 · 0x80 꼴이고 0xFF가 나오지 않는다.
  서보는 머리 FF FF 없이는 명령을 받지 않는다. 1 Mbps로 나가는 뒤의 글은 ASCII라 0xFF가 없다. XGO-Duck도 같은 상태로 쓴다. → 확인 목록 4에서 로직 분석기로 본다.
- 막으려면 적재기를 다시 빌드해 굽는다(ArduinoCore-zephyr README '🛠️ Setup a Zephyr build environment' → 적재기 빌드 → `Burn Bootloader`). 바꿀 것:
  ```
  # variants/arduino_uno_q_stm32u585xx/arduino_uno_q_stm32u585xx.overlay 에 더한다
  / { chosen { /delete-property/ zephyr,console; /delete-property/ zephyr,shell-uart; }; };
  # variants/arduino_uno_q_stm32u585xx/arduino_uno_q_stm32u585xx.conf 에 더한다
  CONFIG_UART_CONSOLE=n
  CONFIG_EARLY_CONSOLE=n
  CONFIG_BOOT_BANNER=n
  CONFIG_LOG_BACKEND_UART=n
  ```
  (콘솔을 지우는 대신 `zephyr,console = &usart3;`로 D20 · D21 쪽 UART로 옮길 수도 있지만 그 핀은 IMU의 I2C(`Wire`)와 같아 쓰지 않는다.) 보드 패키지를 벗어나는 일이라
  이 판에서는 하지 않았다 — 확인 목록 4에서 문제가 보일 때만.

## 리눅스 쪽 다리(`linux/bridge.py`)

| 쪽 | 방법 |
| --- | --- |
| 마이크로컨트롤러 | `arduino-router`(보드 이미지의 서비스, `/var/run/arduino-router.sock`, MessagePack-RPC)에 붙어 `$/register mobi_tx` — 코어의 바이트를 받고, 폰 프레임은 틀(`AA 55 len … crc16`)을 씌워 알림 `[2, "mobi_rx", [bin]]`으로 보낸다. MessagePack은 파일 안의 작은 구현(모듈 필요 없음) |
| 폰 | BlueZ D-Bus: GATT 응용(서비스 1 · 특성 4 — cmd `write-without-response` + `encrypt-write`, state `notify`, event `indicate`, info `encrypt-read`), 광고(`peripheral`, 서비스 UUID, 이름 `Mobi-<MAC 끝 4자리>`), 짝짓기 대리자(`NoInputNoOutput` — Just Works) |
| 본딩 | v1처럼 처음 본딩한 폰을 `~/.local/state/mobi/bridge.json`에 기억하고 그 폰만 받는다. 다른 폰의 짝짓기는 거절, 10초 안에 본딩된 폰이 아니면 끊는다. `--unbond`로 지운다 |

필요한 것: `bluetoothd`(BlueZ), 파이썬 모듈 `dbus`(python3-dbus)와 `gi`(python3-gi). **보드 이미지에 이 둘이 있는지는 문서에서 찾지 못했다** — 없으면
`sudo apt install python3-dbus python3-gi`. 소켓은 `root:arduino-router` 0660이고 BlueZ GATT 등록은 D-Bus 정책상 보통 root가 한다 → 서비스로 root에서 돌린다:

```
# /etc/systemd/system/mobi-bridge.service
[Unit]
Description=Mobi BLE bridge
After=bluetooth.target arduino-router.service
Requires=arduino-router.service
[Service]
ExecStart=/usr/bin/python3 /home/arduino/mobi/bridge.py
Restart=always
RestartSec=2
[Install]
WantedBy=multi-user.target
```

배선 확인용: `python3 bridge.py --no-ble --heartbeat`(서비스를 멈춘 뒤 — `mobi_tx`는 한 손님만 맡는다)가 받은 STATE · EVENT · INFO를 16진수로 찍는다.
읽기 쉬운 말과 명령은 아래의 명령 콘솔이 한다.

## 명령 콘솔(`linux/mobi_console.py` — 폰 없이, 첫 시험의 주된 길)

폰 앱은 보류 중이다. 콘솔은 UNO Q의 리눅스 셸에서 돌고, 블루투스 없이 다리와 같은 길(라우터 소켓 → `mobi_rx` · `mobi_tx`)로 코어와 이야기한다.

**보드에 복사할 것**: `linux/`의 세 파일 `bridge.py` · `mobi_proto.py` · `mobi_console.py`를 한 폴더에(예: `/home/arduino/mobi/`). 저장소도, 파이썬 모듈 설치도 필요 없다
(표준 모듈만 — `tests/test_v2_mobi_tool.py`가 세 파일만 있는 폴더에서 `python -I`로 확인한다). `mobi_proto.py`는 `ble.yaml` 등에서 만든 것이라 규약을 바꾸면 `python -m sim.v2.fw.gen` 뒤에 다시 복사한다.

```
scp software/firmware/v2/board/linux/{bridge,mobi_proto,mobi_console}.py arduino@<보드>:/home/arduino/mobi/
python3 mobi_console.py                                              # 대화: 명령을 치고 Enter, 빈 줄 = 걷기 멈춤, Ctrl-C · Ctrl-D = 끝
python3 mobi_console.py stand wait:6 walk:0.1 wait:3 stop wait:2 off  # 대본(끝이 sit · off면 그 모드가 될 때까지 본다)
```

| 무엇 | 내용 |
| --- | --- |
| 명령 | `stand` · `sit` · `off` · `walk[:vx[:vy[:wz]]]`(걷기 모드 + 속도 m/s · rad/s) · `cmd:vx[:vy[:wz]]`(속도만) · `gaze:pan:tilt[:speed]` · `gesture:이름`(v2는 '받지 않음'으로 답한다) · `stop` · `wait:초` — v1 `bench/phone_tool`과 같은 말 |
| 저절로 | 살아 있음 5 Hz, 걷는 동안 걷기 명령 10 Hz. 시작하면 0.6초는 듣기만 하고(앞 연결의 순번을 코어가 잊게) 살아 있음을 보내 INFO를 기다린다 |
| 찍는 것 | 상태 한 줄/초 + 모드 · 표시가 바뀌면 바로(줄 앞 `*`, 뒤에 `(+넘어짐 −서보 오류)`): `[  5.75] *걷기 · 배터리 7.40 V · 롤 -0.2° 피치 -0.6° · 목 +0° +1° · 걷는 중 · 연결 · 가장 뜨거운 서보 15번(왼 고관절 요) 35 °C`. 사건은 말로: `사건: 넘어짐(앞으로) — 모든 서보의 힘을 뺐다 …`, 답하지 않는 서보는 0.3초 모아 한 줄(`사건: 서보 16개 답 없음 — 3, 6, … 번`) |
| 끝낼 때 | Ctrl-C · 터미널이 닫힘(SIGHUP) · SIGTERM · Ctrl-D · 대본 끝 → 걷기 0 + STOP을 보내고 살아 있음을 멈춘다. 코어는 0.5초 뒤 '연결 끊김'으로 걷기를 멈추고 **선 채로** 남는다(힘은 켜진 채). 힘을 빼는 것은 `off`(또는 스위치)뿐 — 콘솔이 끝에서 스스로 끄지 않는 것은, 끄면 앉은 뒤 0.6초 안에 뒤로 눕기 때문이다(사람이 받칠 준비가 된 때만) |
| 다리와 같이 | **같이 돌지 않는다.** 다리(`bridge.py` — BLE · `--no-ble`)와 콘솔은 둘 다 '명령 줄 잠금'(추상 유닉스 소켓 `mobi-link`)을 잡고, 잡혀 있으면 시작하지 않는다: 콘솔은 "BLE 다리 … 이미 돌고 있다"를 찍고 끝난다 → `sudo systemctl stop mobi-bridge` 뒤에 다시. 다리가 서비스(`Restart=always`)면 콘솔이 도는 동안 다리는 2초마다 시작하려다 멈추고, 콘솔이 끝나면 다시 붙는다(폰이 이어질 수 있다). 라우터가 `$/register mobi_tx`를 거절해도 콘솔은 시작하지 않는다. `bridge.py --zero-tilt`는 잠금 · `mobi_tx` 없이 RPC 하나만 부른다 |
| 권한 | 라우터 소켓은 `root:arduino-router` 0660 — 사용자가 그 묶음에 없으면 `sudo python3 mobi_console.py` |
| PC에서 연습 | 같은 명령 · 같은 줄을 시뮬로: `python -m bench.mobi_tool --sil stand wait:5 walk:0.1 wait:4 stop wait:2 off`(`--power-at 3` 서보 전원이 늦게, `--gif <파일>`). PC 블루투스로 폰 대신: `--ble [Mobi-XXXX]`(bleak 필요 — 실물로 해 본 적 없다. 다리는 처음 본딩한 기기만 받으니 PC가 먼저 본딩하면 폰은 `bridge.py --unbond` 뒤에) |

## 근거(2026-12-10에 읽은 공개 자료 — 사실만 옮겼고 코드는 새로 썼다)

| 사실 | 출처 |
| --- | --- |
| UNO Q의 D0 = PB7 = USART1_RX, D1 = PB6 = USART1_TX, 스케치에서 `Serial1`. I2C: `Wire` = PB11/PB10 = SDA D20 · SCL D21, `Wire1` = Qwiic(PD13 · PD12). MCU 2 MB 플래시 · 786 KB SRAM, Bluetooth 5.1(WCBN3536A) | UNO Q 사용 설명서 <https://docs.arduino.cc/tutorials/uno-q/user-manual/>(원문 <https://github.com/arduino/docs-content/blob/main/content/hardware/uno/boards/uno-q/tutorials/first-steps/user-manual/content.md> 'UART' · 'I2C' 절), <https://docs.arduino.cc/hardware/uno-q/> |
| 보드 패키지의 장치 나무: `serials = usart1, lpuart1, usart3`, 라우터 직렬 = `lpuart1`(MCU ↔ 리눅스), **usart1이 Zephyr 콘솔**(켤 때 글이 D0 · D1로 나간다), 플래시 나눔(스케치 768 KB · storage 256 KB) | <https://github.com/arduino/ArduinoCore-zephyr/blob/main/variants/arduino_uno_q_stm32u585xx/arduino_uno_q_stm32u585xx.overlay>, `boards.txt` |
| Serial 받기 · 보내기는 인터럽트 + 1,024바이트 고리, `flush()`는 마지막 비트까지 기다린다. `micros()` = 160 MHz 사이클 수. 메인 스레드 우선순위 14 | 보드 패키지 `cores/arduino/zephyrSerial.cpp` · `zephyrCommon.cpp`, `firmwares/*.config` |
| Bridge: `Bridge.begin()` · `provide(이름, 함수)`(받기 스레드에서 돈다 — 짧게, 그 안에서 Bridge · Serial 금지) · `provide_safe` · `call` · `notify`. 리눅스의 `arduino-router`가 `/dev/ttyHS1`을 115200 bps로 잡고 `/var/run/arduino-router.sock`에서 받는다(별 모양 MessagePack-RPC, `$/register`) | 사용 설명서 'Bridge — Remote Procedure Call' 절, <https://github.com/arduino/arduino-router>(README · `main.go` 플래그), 다른 언어 안내 <https://github.com/arduino/docs-content/blob/main/content/hardware/uno/boards/uno-q/tutorials/linux/routerbridge-multilanguage/content.md>, <https://github.com/arduino-libraries/Arduino_RouterBridge> |
| Bridge의 속도: **문서에 지연 · 처리량 수치는 없다.** 기본 115200 bps(바이트당 87 µs — STATE 한 통 약 40바이트 = 3.5 ms). XGO-Duck은 따로 만든 라우터로 2 Mbps까지 올려 쓴다 | 위 서비스 파일, <https://github.com/LuwuDynamics/xgoduck_runtime_arduino/blob/main/docs/technical_reference.md> |
| 구동 보드의 서보 버스: XGO-Duck 실행 코드는 `Serial1`(1 Mbps)에 방향 핀 없이 쓰고 읽으며(`sketch/scs_bus.h`), 되돌아온 자기 요청을 건너뛴다 → **방향은 보드가 스스로 바꾼다고 본다**(회로도 V1.1은 Altium 원본만 있어 직접 확인하지 못했다). 보드 부품: 74LVC1G125 · 126 | <https://github.com/LuwuDynamics/xgoduck_runtime_arduino>, `docs/reports/v2_electronics_notes.md` 9-2절 |
| 보드 패키지 1.0.0은 UART 하드웨어 FIFO를 끈 채 둔다 — XGO-Duck은 켠다. llext 적재기는 스케치에서 펌웨어 기호로 가는 짧은 분기(Thumb JUMP24)를 풀지 못한다(GCC 14가 `setup()` 끝을 꼬리 호출로 바꿀 때) | 같은 저장소 `sketch/uart_fifo.h`, `docs/technical_reference.md` 'Running' |
| IMU: QMI8658A, `Wire` 400 kHz, 주소 0x6A 다음 0x6B, WHO_AM_I = 0x05 | 같은 저장소 `sketch/qmi8658.h` · technical_reference 'First-time servo setup' 6 |
| QMI8658A 레지스터: CTRL1 0x02(비트 6 주소 자동 증가 · 비트 5 빅 엔디언), CTRL2 0x03 / CTRL3 0x04(비트 6:4 범위 · 3:0 출력 빈도 — 0100 = 448.4 Hz), CTRL5 0x06(저역 통과), CTRL7 0x08(비트 0 가속도계 · 1 자이로), STATUS0 0x2E, 가속도 0x35~0x3A · 자이로 0x3B~0x40(리틀 엔디언), RESET 0x60 ← 0xB0 → 0x4D = 0x80. 눈금: ±8 g = 4,096 LSB/g, ±1024 °/s = 32 LSB/(°/s). 켜는 시간 15 ms, 자이로 150 ms + 3/ODR | QST QMI8658A 데이터시트 Rev A <https://files.waveshare.com/upload/5/5f/QMI8658A_Datasheet_Rev_A.pdf>(표 7 · 8 · 22, 5.9절) |
| 옛 Luwu 보드(2026-10-02 전 파일로 만든 것)는 서보 단자 U3 · U4 · U5의 GND와 신호가 뒤바뀌어 있다 | <https://github.com/LuwuDynamics/xgoduck_hardware/blob/main/PCBA/archive/pre-V1.1/README.md> |
| 꺼져도 남는 값: 스케치가 쓸 수 있는 EEPROM 라이브러리는 보드 패키지에 없다. Zephyr flash_map API(`flash_area_open/read/write/erase`)가 스케치에 열려 있고 storage_partition은 아무도 쓰지 않는다. STM32U5 플래시는 16바이트 단위로 쓰고 쪽은 8 KB | 보드 패키지 `syms-dynamic.ld`(내보낸 기호), 위 장치 나무 |
| 리눅스 쪽 BLE: BlueZ D-Bus API(GattManager1 · GattCharacteristic1 · LEAdvertisingManager1 · Agent1) | <https://github.com/bluez/bluez/tree/master/doc> |

## 실물 확인 목록(차례대로 — 서보 하나 · 받친 로봇 · 전류 제한 전원부터)

| # | 확인할 것 | 어떻게 | 틀리면 고칠 곳 |
| --- | --- | --- | --- |
| 1 | 서보 단자의 핀 순서(신호 · 8.4 V · GND) | 전원을 끄고 멀티미터로 단자 → 서보 케이블 대조. 옛 보드는 신호와 GND가 바뀌어 있다 | 케이블(보드 쪽 끝만 바꾼다 — 위 출처) |
| 2 | 버스 방향이 저절로 바뀌는가 | 서보 하나를 꽂고 개발 빌드를 올려 Monitor의 `servos missing`이 그 서보를 빼고 나머지만 가리키는지. 로직 분석기로 D1 → 버스 → D0의 되돌아옴(코어 `Scs::n_echo`) | 방향 핀이 있으면 `board_config.h` `MOBI_BUS_DIR_PIN` |
| 3 | 1 Mbps에서 바이트를 놓치지 않는가(FIFO) | 20개를 꽂고 10분 — 코어의 `n_timeout` · `n_checksum`이 늘지 않는지, `servos missing 0x0` | `MOBI_BUS_FIFO`(끄고 견준다), `hal_unoq.h` `bus_read`의 잠드는 문턱(600 µs) |
| 4 | 켤 때 Zephyr 콘솔 글(115200 bps)이 D0 · D1 서보 버스로 나간다(위 절) | 로직 분석기로 켜는 순간 · 라우터를 다시 켠 순간의 D1과 1 Mbps로 해석한 바이트(0xFF가 없는지). 서보가 움직이거나 설정이 바뀌지 않는지 | 문제가 되면 위 절의 적재기 다시 빌드 |
| 5 | **정책 한 걸음의 시간**(지금은 어림 — 시뮬은 8 ms로 가정) | Monitor의 `pol_us avg/min/max`. 안쪽 고리는 곱셈-덧셈 하나에 약 6명령(누적기 넷, 기다림 없음) + 플래시 읽기 → 어림 6~10 ms(160 MHz, `-Os`) | 15 ms를 넘으면 주기를 넘긴다: `-O2`(`build.sh` build-property) → 그래도 넘치면 정책을 리눅스로. 잰 값은 `config.yaml` `sim.policy_ms`에 넣고 묶음 시험을 다시 |
| 5a | 반정밀도 변환이 IEEE 모양인가 | FPSCR의 AHP 비트(대체 반정밀도)가 0이어야 한다(Zephyr 기본). 켤 때 정책 출력이 PC 값과 같은지 — `measure_policy`의 입력(서기 자세 · 명령 0)으로 PC에서 낸 행동과 견준다 | AHP가 켜져 있으면 `policy.cpp`의 변환 앞에서 끈다 |
| 6 | 서보 읽기 → 목표 쓰기 시간, 주기 넘김 | 개발 빌드의 `read->write avg/max`, `overruns`가 0인지(시뮬 12.0 ms) | 위 5와 같다 |
| 7 | IMU가 보이는가(주소 · 버스) | Monitor `imu n/err` — n이 초당 약 450씩 늘어야 한다 | 주소는 `qmi8658.cpp` `cand`, 버스(D20 · D21이 아니라 A4 · A5라면 `Wire2`)는 같은 파일 |
| 8 | IMU 눈금 · 부호 | 보드를 평평히 두면 가속도 z ≈ +9.81, 90°/s로 돌리면 1.57 rad/s(STATE의 roll · pitch로도 보인다) | `qmi8658.cpp`의 `CTRL2` · `CTRL3`과 눈금 상수 |
| 9 | 칩 → 몸통 방향 | 조립한 로봇을 앞 · 옆으로 기울여 STATE roll · pitch의 부호 | `config.yaml` `imu.mount` → `python -m sim.v2.fw.gen` → 기울기 영점을 다시(`bridge.py --zero-tilt`, 개발 빌드) |
| 10 | store가 꺼져도 남는가 | 기울기 영점을 잡고 전원을 껐다 켠 뒤 영점 결과(코어 `zero_last`) · STATE 기울기 | `store_flash.*`(쪽 자리 `MOBI_STORE_PAGE`) |
| 11 | 스케치가 적재되는가(llext) | 올린 뒤 Monitor 줄이 나오는지. 나오지 않으면 `journalctl -u arduino-router`와 적재 오류(−8 ENOEXEC) | `setup()` 끝의 `nop`, `tests/test_v2_fw_board.py`의 짧은 분기 검사 |
| 12 | 라우터 연결 · 지연 | `python3 mobi_console.py`가 '이어짐'과 상태 줄을 찍는지(또는 `bridge.py --no-ble --heartbeat`로 STATE가 초당 25개). 폰 → 코어 → 폰 왕복(HEARTBEAT 보낸 때 → 다음 STATE)이 수 ms ~ 수십 ms인지 | 115200 bps로 모자라면 라우터 속도(서비스의 `--serial-baudrate`)와 `Bridge.begin(baud)`를 같이 |
| 13 | **라우터를 다시 켜면 MCU가 리셋된다**(XGO-Duck 문서) | 서 있는 로봇에서는 하지 않는다 — 받친 채 `systemctl restart arduino-router`로 확인만 | 운용 규칙(서비스 갱신은 앉힌 뒤) |
| 14 | BLE 다리 | `bridge.py`가 '광고 시작: Mobi-XXXX'. 폰(nRF Connect 등)으로 붙어 info를 읽으면 짝짓기 → state 알림 25 Hz · event 알림 확인. 다른 폰은 거절되는지 | python3-dbus · python3-gi 설치, D-Bus 권한(root 서비스) |
| 15 | MTU | JOINT_DEBUG(44바이트)를 보내려면 MTU가 48 이상이어야 한다 — 폰 앱이 MTU 247을 청하는지 | 앱 쪽(BlueZ는 서버 MTU를 스스로 맞춘다) |
| 16 | 'Linux를 기다림'으로 켜지는 시간 | 전원을 넣고 Monitor 첫 줄까지 몇 초인지. 그동안 서보는 힘이 없다 | 메뉴 `wait_linux_boot=no`(FQBN 뒤 `:wait_linux_boot=no`) — 그러면 제어가 먼저 돌고 다리는 나중에 붙는다 |
| 17 | 플래시 쓰기 동안 멈춤 | store 쓰기(켤 때 · 영점 · 정상 종료)와 170번마다의 쪽 지우기가 주기를 넘기지 않는지(`overruns`) | 쓰기를 주기 밖으로 미루는 것(코어 쪽 — 정할 것) |
| 18 | **서보 전원이 늦게 · 다시 들어올 때**(개발 중의 보통 순서 — USB-C로 UNO Q가 먼저 켜진 채 스위치를 켠다) | 로봇을 눕힌 채 USB-C로 보드를 켜고 콘솔을 띄운 뒤 스위치를 켠다: 다음 Monitor 줄(5초마다)의 `servos missing`이 0x0, 콘솔에서 '서보 오류'가 사라지고 1초 남짓 뒤 `stand`를 받는지(시뮬 64 ms · 1.06초). 스위치를 껐다 켜도 같은지(꺼질 때 '서보 20개 답 없음'). 전원이 들어오는 동안 서보의 답에 전압 오류 비트가 서는지(서면 '서보 오류'가 남는다), 서보가 켜진 뒤 답하기까지의 시간 | 서보가 늦게 깨면 `config.yaml servo_search`(빈도 · 한도). 오류 비트가 남으면 다시 찾을 때 지우는 것(코어 `Servos::adopt`) |
