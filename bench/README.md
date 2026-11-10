# 서보 벤치 시험(단계 3.1 대본, 단계 3.2에서 순서 바꿈)

시뮬의 서보 가정(전압 비례 스톨·무부하 속도, 연속 토크 = 스톨의 20%)을 책상 위 실측으로 고친다.
대본은 파이썬 3.9 이상 + `pyserial`만 쓴다(`pip install pyserial`). 맥·리눅스·윈도우 모두 된다.
처음에는 `--dry-run`(가짜 서보)으로 대본 흐름을 확인한다.

순서(단계 3.2 사용자 답 5·6): **먼저 1호기 XL430 무릎 발열**(1절). ST3215·ST3215-HS는 공개판용이라 서보를 산 뒤에 한다(2절, 대본 그대로).

## 1. 먼저: XL430 무릎 발열(1호기 R0)

무릎(XL430)이 R0 보행의 10초 RMS 토크를 계속 버티는지 본다. 이 결과로 '무릎을 XL430으로 두고 보행 시간을 제한'할지,
'무릎을 XM430으로 바꿀지(R1 W350·R2 W210)'를 정한다.

### 준비물

| 물건 | 메모 |
| --- | --- |
| XL430-W250-T 1개(무릎 대표) | 기본 ID 1, 57 600 bps, Protocol 2.0(Dynamixel Wizard로 확인) |
| U2D2 + U2D2 PHB 전원 허브(또는 OpenCR) | 대본은 U2D2의 USB 시리얼 포트로 말한다 |
| 직류 전원 11.1 V, 전류 한도 3 A | 정지 버티기의 발열은 전압이 아니라 토크(전류)로 정해진다 |
| 팔(혼에 고정하는 막대, 축에서 추까지 100 mm)과 추 500 g | 수평이면 약 0.50 N·m(팔 25 g·무게중심 50 mm 포함). 아래 토크가 모두 수평 위 17~62°에 든다 |
| 바이스·클램프, 수준기, 저울, 자, 실내 온도계 | 서보 몸통을 단단히. 팔 자체 질량·무게중심을 잰다 |

### 걸 토크(`bench/sim_ref.json` — 단계 3.2 R0 시뮬, 10.2 V 이름값)

| 순서 | 시험 | 토크 | 명령(포트·팔 값은 바꿔서) |
| --- | --- | --- | --- |
| ① | 정지 버티기: 게이트 걸음새(0.10 m/s, 무릎 40°, 0.5 s) 무릎 10초 RMS | 0.302 N·m | `python -m bench.heat --model xl430 --port <포트> --arm-mm 100 --mass-g 500 --arm-mass-g <g> --arm-com-mm <mm> --torque 0.302 --label knee_hold` |
| ② | 걸음처럼: 같은 걸음새, 같은 RMS·같은 평균 토크의 네모 파형 | 0.352 N·m, duty 0.73, 주기 1.0 s | `python -m bench.heat … --torque 0.352 --duty 0.73 --cycle-s 1.0 --label knee_walk` |
| ③ | (시간 되면) 정지 버티기: 무작위 64벌의 90% 값 | 0.450 N·m | `python -m bench.heat … --torque 0.450 --label knee_hold_p90` |
| ④ | (시간 되면) 서기: 서기 자세(무릎 30°) 무릎 | 0.241 N·m | `python -m bench.heat … --torque 0.241 --label knee_stand` |

- 시험 사이에는 서보가 실온으로 식을 때까지(30분쯤) 기다린다. 1차 온도 모델은 식은 상태에서 시작해야 맞는다.
- 대본은 60 °C나 15분에서 멈추고 토크를 끈다. 60 °C까지 못 가도 1차 온도 모델로 정상 온도와 연속 한도를 어림한다.
- 걸음처럼 모드는 매 순환 팔 각도를 읽어 실제로 걸린 RMS로 계산한다(팔이 오가는 동안 토크까지).
- 무릎 낮춘 걸음새(0.10 m/s 0.272 N·m, 0.08 m/s 0.234 N·m)는 따로 걸지 않아도 된다 — 아래 판단 표가 같은 모델로 시간을 낸다.

### 판단

`python -m bench.analyze` → `bench/results/summary.md`의 '무릎 판단 재료' 표. 시험마다 연속 한도 어림과,
R0 무릎 토크(게이트 걸음새·무릎 낮춘 걸음새 0.10·0.08 m/s·옆걸음 40 mm·서기·무작위 90%)를 계속 걸 때 실온에서 60 °C까지
걸리는 시간이 나온다.

- 연속 한도 어림 ≥ 보행 무릎 RMS → 무릎 XL430 그대로.
- 작으면 → 표의 '분'만큼 걷고 쉬는 보행 시간 제한, 또는 무릎 XM430. 사용자가 정한다.

## 2. 나중에: 공개판 ST3215·ST3215-HS(서보를 사면)

| 물건 | 메모 |
| --- | --- |
| ST3215(12 V 30 kg) 2개, ST3215-HS 2개 | 기본 ID 1, 1 Mbps |
| Waveshare Bus Servo Adapter (A) | USB-C 시리얼 + 서보 전원 입력(9~12.6 V). 방향 전환은 어댑터가 알아서 |
| 직류 전원 공급기 | 10.2 · 11.1 · 12.0 V로 바꿔 가며. 전류 한도 3 A |

| 순서 | 시험 | 명령 예(ST3215, ID 1) | 시뮬에 쓰는 곳 |
| --- | --- | --- | --- |
| 1 | 무부하 속도(전압 3개) | `python -m bench.speed --model sts3215 --port <포트> --what noload --label 10.2V` | 무부하 속도의 전압 비례 가정 |
| 2 | 부하 속도 | `python -m bench.speed --model sts3215 --port <포트> --what loaded --arm-mm 100 --mass-g 1000 --noload-rpm <1의 값> --label 10.2V` | 그 전압의 스톨(속도-토크 직선) |
| 3 | 위치 정확도 | `python -m bench.backlash --model sts3215 --port <포트> --what accuracy` | 서보 데드존 |
| 4 | 백래시(손) | `python -m bench.backlash … --what wiggle` | 감속안 백래시 |
| 5 | 백래시(추 둘) | `python -m bench.backlash … --what flip --arm-mm 100 --mass-g 600 --mass2-g 200` | 백래시와 서보 강성(시뮬 P 게인) |
| 6 | 발열 | `python -m bench.heat --model sts3215 --port <포트> --arm-mm 100 --mass-g 600 --torque 0.55 --label hiproll` | 연속 토크 비(`actuators.cont_frac`) |
| 7 | 걸음처럼 발열 | `python -m bench.heat … --torque 0.9 --duty 0.5 --cycle-s 0.8 --label hiproll_walk` | 같은 RMS에서 정지·주기 짐 비교 |

- 발열 토크는 그때의 C2 시뮬 값(단계 3.2 보고서 `docs/reports/stage32.md`의 C2 표)을 쓴다.
- 이 순서와 토크는 서보를 살 때 다시 정한다(사용자 답 6).

## 안전

- 추가 떨어질 수 있는 쪽에 손·발을 두지 않는다. 팔은 아래로 자유롭게 늘어질 공간이 있게.
- 모든 대본은 Ctrl-C·오류·끝에서 토크를 끈다. 발열 시험은 60 °C(서보 정지 온도, SPEC 7장)에서 멈춘다.
- 무부하 속도 시험은 서보가 계속 돈다 — 반드시 팔을 떼고.

## 공통

- 모든 결과는 `bench/results/`에 CSV(표본)와 JSON(요약)으로 남는다. 마지막에 `python -m bench.analyze`.
- 팔 자체 무게: `--arm-mass-g`, `--arm-com-mm`(혼 축에서 팔 무게중심까지). 추는 팔 끝 `--arm-mm`에 매단다.
- XL430은 `--model xl430`(기본 57 600 bps, 바꿨으면 `--baud`).
- 포트: 맥 `ls /dev/cu.*`(예: `/dev/cu.usbserial-…`, `/dev/cu.wchusbserial…`), 리눅스 `/dev/ttyUSB0`·`/dev/ttyACM0`.

## 결과 → 시뮬

`python -m bench.analyze`가 `bench/results/summary.md`에 표와 제안을 쓴다.

| 제안 | params 키 |
| --- | --- |
| 60 °C에서 버티는 연속 토크 ÷ 기준 전압 스톨 | `actuators.cont_frac`(지금 0.2, 모델별로 나눌 수 있게 바꾼다) |
| 전압별 무부하 rpm(비례 가정과의 차) | `actuators.<모델>.no_load_rpm`·`v_ref` |
| 부하 점으로 어림한 스톨 | `actuators.<모델>.stall` |
| 백래시, 서보 강성 | `stage3.options.B.gear.backlash_deg`, `actuators.p_gain` |

## 프로토콜 메모

| | Feetech STS(ST3215·HS) | Dynamixel 2.0(XL430) |
| --- | --- | --- |
| 패킷 | `FF FF ID LEN INST P… CHK`, CHK = ~(ID+LEN+INST+ΣP) | `FF FF FD 00 ID LEN_L LEN_H INST P… CRC_L CRC_H`(CRC-16 0x8005, 바이트 채우기) |
| 수 | 리틀 엔디언, 부호 비트(위치·속도 bit15, 하중 bit10) | 리틀 엔디언, 2의 보수 |
| 주요 주소 | 목표 위치 42, 토크 켬 40, 모드 33, 위치 56, 속도 58, 하중 60, 전압 62(0.1 V), 온도 63, 전류 69(6.5 mA) | 모드 11, 토크 켬 64, 목표 위치 116, 위치 132, 전압 144, 온도 146, 하중 126(0.1%) |
| 전류 | 읽을 수 있다 | XL430은 전류 센서가 없다(하중은 PWM 비율) |
