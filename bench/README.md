# 서보 벤치 시험(단계 3.1)

시뮬의 서보 가정(전압 비례 스톨·무부하 속도, 연속 토크 = 스톨의 20%, 감속 백래시 0.5°)을 책상 위 실측으로 고친다.
대본은 파이썬 3.9 이상 + `pyserial`만 쓴다(`pip install pyserial`). 맥·리눅스·윈도우 모두 된다.

## 준비물

| 물건 | 메모 |
| --- | --- |
| ST3215(12 V 30 kg) 2개, ST3215-HS 2개 | 사용자 구매. 기본 ID 1, 1 Mbps |
| Waveshare Bus Servo Adapter (A) | USB-C 시리얼 + 서보 전원 입력(9~12.6 V). 방향 전환은 어댑터가 알아서 |
| XL430(연구실에 있으면) + U2D2(또는 OpenCR) + 전원 | Protocol 2.0, 기본 57 600 bps |
| 직류 전원 공급기 | 10.2 · 11.1 · 12.0 V로 바꿔 가며. 전류 한도 3 A |
| 팔(혼에 고정하는 막대, 100 mm 안팎)과 추 | 추 무게 × 팔 길이로 토크를 건다. 팔 자체 질량·무게중심도 잰다 |
| 바이스·클램프, 수준기, 저울, 자 | 서보 몸통을 단단히 고정 |

## 안전

- 추가 떨어질 수 있는 쪽에 손·발을 두지 않는다. 팔은 아래로 자유롭게 늘어질 공간이 있게.
- 모든 대본은 Ctrl-C·오류·끝에서 토크를 끈다. 발열 시험은 60 °C(서보 정지 온도, SPEC 7장)에서 멈춘다.
- 무부하 속도 시험은 서보가 계속 돈다 — 반드시 팔을 떼고.
- 처음에는 `--dry-run`(가짜 서보)으로 대본 흐름을 확인한다.

## 시험과 순서

모든 결과는 `bench/results/`에 CSV(표본)와 JSON(요약)으로 남는다. 마지막에 `python -m bench.analyze`.

| 순서 | 시험 | 명령 예(ST3215, ID 1) | 시뮬에 쓰는 곳 |
| --- | --- | --- | --- |
| 1 | 무부하 속도(전압 3개) | `python -m bench.speed --model sts3215 --port <포트> --what noload --label 10.2V` | 무부하 속도의 전압 비례 가정 |
| 2 | 부하 속도 | `python -m bench.speed --model sts3215 --port <포트> --what loaded --arm-mm 100 --mass-g 1000 --noload-rpm <1의 값> --label 10.2V` | 그 전압의 스톨(속도-토크 직선) |
| 3 | 위치 정확도 | `python -m bench.backlash --model sts3215 --port <포트> --what accuracy` | 서보 데드존 |
| 4 | 백래시(손) | `python -m bench.backlash … --what wiggle` | 감속안 백래시 |
| 5 | 백래시(추 둘) | `python -m bench.backlash … --what flip --arm-mm 100 --mass-g 600 --mass2-g 200` | 백래시와 서보 강성(시뮬 P 게인) |
| 6 | 발열 | `python -m bench.heat --model sts3215 --port <포트> --arm-mm 100 --mass-g 600 --torque 0.55 --label hiproll` | 연속 토크 비(`actuators.cont_frac`) |
| 7 | 걸음처럼 발열 | `python -m bench.heat … --torque 0.9 --duty 0.5 --cycle-s 0.8 --label hiproll_walk` | 같은 RMS에서 정지·주기 짐 비교 |

- 발열 토크는 보고서 `docs/reports/stage31.md`의 '벤치에 걸 토크' 표(0.10 m/s 보행 10초 RMS)를 쓴다: 고관절 롤·무릎.
- 팔 자체 무게: `--arm-mass-g`, `--arm-com-mm`(혼 축에서 팔 무게중심까지). 추는 팔 끝 `--arm-mm`에 매단다.
- XL430은 `--model xl430 --baud 57600`(ID·속도는 Dynamixel Wizard로 확인).
- 포트: 맥 `ls /dev/cu.*`(예: `/dev/cu.usbserial-1420`, `/dev/cu.wchusbserial…`), 리눅스 `/dev/ttyUSB0`·`/dev/ttyACM0`.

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
