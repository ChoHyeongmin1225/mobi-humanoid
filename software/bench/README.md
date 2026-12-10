# 서보 벤치 시험(단계 3.1 대본, 3.2에서 순서, 3.3에서 받침·시험 시간·판단 한 줄, 3.4에서 XL430 강성·백래시)

시뮬의 서보 가정(전압 비례 스톨·무부하 속도, 연속 토크 = 스톨의 20%)을 책상 위 실측으로 고친다.
대본은 파이썬 3.9 이상 + `pyserial`만 쓴다(`pip install pyserial`). 맥·리눅스·윈도우 모두 된다.
처음에는 `--dry-run`(가짜 서보)으로 대본 흐름을 확인한다.

순서(단계 3.2 사용자 답 5·6): **먼저 1호기 XL430 무릎 발열**(1절). ST3215·ST3215-HS는 공개판용이라 서보를 산 뒤에 한다(2절, 대본 그대로).

## 1. 먼저: XL430 무릎 발열(1호기 R0, SPEC v1.4 10장 '서보 벤치')

무릎(XL430)의 연속 한도 C(실온 25 °C에서 정상 온도가 60 °C인 토크)를 재서, 사용자 답 1의 규칙으로 무릎을 정한다
(`python -m bench.analyze`가 한 줄로 낸다).

### 준비물

| 물건 | 메모 |
| --- | --- |
| XL430-W250-T 1개(무릎 대표) | 기본 ID 1, 57 600 bps, Protocol 2.0(Dynamixel Wizard로 확인) |
| 무릎 받침(출력물) `out/bench/knee_holder.stl` | `python -m cad.bench_holder`. 정강이 무릎 상자와 같은 판 3 mm·같은 나사 자리(옆면 M2.6×5 탭 4, 먼 끝면 4), 반대 옆판은 0.5 띄움. 손잡이 30 × 49.5 × 12. 손잡이 아래(−z)를 베드에, 서포트 없음, 채움 40% |
| 바이스 | **받침 손잡이만 문다.** 금속 바이스로 서보 몸통을 직접 물면 열이 빠져 연속 한도가 높게 나온다 |
| U2D2 + U2D2 PHB 전원 허브(없으면 OpenCR — 5-1 BOM의 '벤치' 줄) | 대본은 USB 시리얼 포트로 말한다 |
| 직류 전원 11.1 V, 전류 한도 3 A | 정지 버티기의 발열은 전압이 아니라 토크(전류)로 정해진다 |
| 팔(혼에 고정하는 막대, 축에서 추까지 100 mm)과 추 500 g·300 g | 500 g이면 수평 0.50 N·m(팔 25 g·무게중심 50 mm 포함), 300 g이면 0.31 N·m |
| 실내 온도계, 수준기, 저울, 자 | **실온을 시험마다 적는다**(`--ambient-c`) |

### 걸 토크(`software/bench/sim_ref.json` — 단계 3.4 R0 시뮬, 10.2 V, 서기 무릎 20°, 정지턱·외장 자리값 포함, 앞뒤 추정 켬·목표 0 mm·옆 쏠림 적분 켬)

| 순서 | 시험 | 토크 | 명령(포트·팔 값은 바꿔서) |
| --- | --- | --- | --- |
| ① | 정지 버티기: 게이트 걸음새(0.10 m/s, 무릎 40°) 판단 토크(무게중심 오차 0 예측 90%) | 0.346 N·m(추 500 g, 수평 위 47°) | `python -m bench.heat --model xl430 --port <포트> --ambient-c <실온> --arm-mm 100 --mass-g 500 --arm-mass-g <g> --arm-com-mm <mm> --torque 0.346 --label knee_hold` |
| ② | 걸음처럼: 같은 걸음새, 같은 RMS·같은 평균 토크의 네모 파형(이름값 기준) | 0.367 N·m, duty 0.71, 주기 1.0 s | `python -m bench.heat … --torque 0.367 --duty 0.71 --cycle-s 1.0 --label knee_walk` |
| ③ | (시간 되면) 정지 버티기: 무작위 64벌 그대로의 90% 값(무게중심 오차 포함) — 토크² 비례 가정의 두 번째 점 | 0.387 N·m(추 500 g, 수평 위 40°) | `python -m bench.heat … --torque 0.387 --label knee_hold_p90` |
| ④ | (시간 되면) 서기: 서기 자세(무릎 20°) 무릎 이름값 | 0.180 N·m(추 300 g, 수평 위 54°) | `python -m bench.heat … --mass-g 300 --torque 0.180 --label knee_stand` |

- 시험은 60 °C에 닿거나, 5분 지난 뒤 온도 상승이 분당 0.2 °C 아래로 줄 때까지(최대 40분) 간다 — 15분에서 끊지 않는다.
- 시험 사이에는 서보가 실온으로 식을 때까지(30분쯤) 기다린다. 1차 온도 모델은 식은 상태에서 시작해야 맞는다.
- 걸음처럼 모드는 매 순환 팔 각도를 읽어 실제로 걸린 RMS로 계산한다(팔이 오가는 동안 토크까지).

### 서보 강성·백래시(SPEC v1.5 7번 — 같은 받침, 단계 5에서 실측)

앞뒤 무게중심 추정은 발목 피치의 '보낸 목표 − 엔코더'로 하중을 읽는다(kp × 위치 오차). 그래서 시뮬의 서보 강성(`actuators.p_gain`)과
백래시(3.4 D는 ROBOTIS 표기값)를 실측으로 바꿔야 한다. 발열 시험과 같은 받침·팔·추를 쓰고, 발열 시험 전에(서보가 식은 상태로) 한다.

| 순서 | 시험 | 명령 | 고치는 값 |
| --- | --- | --- | --- |
| ⑤ | 위치 정확도(무부하, 목표 계단마다 엔코더) | `python -m bench.backlash --model xl430 --port <포트> --id 1 --what accuracy` | 서보 데드존(엔코더 0.088°) |
| ⑥ | 백래시(토크 끔, 팔 끝을 손으로 앞뒤로) | `python -m bench.backlash --model xl430 --port <포트> --id 1 --what wiggle` | 감속기 백래시 |
| ⑦ | 백래시·강성(팔 수평, 추 500 g → 200 g, 팔을 180° 돌려 반대쪽도) | `python -m bench.backlash --model xl430 --port <포트> --id 1 --what flip --arm-mm 100 --mass-g 500 --mass2-g 200 --arm-mass-g <g> --arm-com-mm <mm>` | Δ = 2τ/k + b에서 강성 k(→ `actuators.p_gain`)와 백래시 b |

- ⑦은 목표 − 엔코더 차 Δ를 두 토크에서 재서 k와 b를 푼다. 같은 XL430을 무릎 대표로 쓰고, 발목 피치도 같은 서보라 같은 값을 쓴다.
- 처음에는 `--dry-run`(가짜 서보)으로 대본 흐름만 본다(결과 폴더는 `BENCH_RESULTS`로 바꿀 수 있다).

### 판단(사용자 답 1, 2026-11-10)

`python -m bench.analyze` → `software/bench/results/summary.md` 맨 아래 한 줄: **C(정지 버티기 결과 가운데 가장 작은 값, 실온 25 °C 환산)**와
`sim_ref.json`의 판단 토크(게이트 걸음새 0.346, 무릎 낮춘 걸음새 0.324, 서기 0.192 N·m — 무작위 64벌을 무게중심 앞뒤 오차 0으로
맞춘 예측의 90% 값)로:

| C | 무릎 |
| --- | --- |
| C ≥ 게이트 걸음새(0.346) | XL430 + 게이트 걸음새(무릎 40°) |
| 무릎 낮춘 걸음새(0.324) ≤ C < 게이트 | XL430 + 무릎 낮춘 걸음새(35°). 버틴 수는 단계 4 균형 제어로 61/64 이상 |
| 그보다 작음 | ① 실온 25 °C에서 게이트 걸음새로 계속 걸을 때 60 °C까지 10분 이상, ② 걷기 20%·서기 80%(서기 무릎 20°)를 되풀이할 때 실온 30 °C에서도 정상 온도 60 °C 아래 — 둘 다 맞으면 XL430 + 펌웨어 온도 감시(EVENT 4)로 보행 시간 제한, 아니면 무릎을 바꾼다(후보 XC430-W240 → XM430-W210 → W350, 사용자가 고름) |

- 옆걸음은 짧게만 쓰므로 판단에 넣지 않는다. 조립 뒤 실측 무게중심으로 다시 계산한 무릎 RMS가 C를 넘으면 다시 본다.
- 판단 토크는 3.2(0.329·0.317) → 3.3(0.333·0.322, 추정 끔)에서 단계 3.4 1호기 설정(정지턱 다시·외장 자리값 50 g, 앞뒤 추정 켬·목표 0, 옆 쏠림 적분 켬)으로 다시 낸 값이다.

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
| 6 | 발열 | `python -m bench.heat --model sts3215 --port <포트> --arm-mm 100 --mass-g 600 --torque 0.55 --label hiproll` | 연속 토크 비(`actuation.continuous_frac`) |
| 7 | 걸음처럼 발열 | `python -m bench.heat … --torque 0.9 --duty 0.5 --cycle-s 0.8 --label hiproll_walk` | 같은 RMS에서 정지·주기 짐 비교 |

- 발열 토크는 그때의 C2 시뮬 값(지금은 단계 3.3 보고서 `docs/reports/stage33.md`의 C2 줄 — 1호기 결과가 바뀔 때마다 C2도 같이 돌린다)을 쓴다.
- 이 순서와 토크는 서보를 살 때 다시 정한다(사용자 답 6).

## 3. v2: FEETECH HD-1910(Mobi v2, 단계 F) — `bench/hd1910/`

v2 서보는 대본이 따로다: **[`hd1910/README.md`](hd1910/README.md)**(준비물 · 첫날 차례 · 판정 · 안전). 서보가 오기 전이라 가짜 서보로만 돌려 봤다(`tests/test_v2_bench.py`).

| 할 일 | 명령 |
| --- | --- |
| 찾기 · 레지스터 대조 · 번호 · 가운데 · 방향 · 설정 | `python -m bench.hd1910.scan` · `dump` · `setid` · `centre` · `direction` · `config` |
| 학습 모델의 값 재기(지연 · 무부하 속도 · 마찰 · 스톨 · 계단 응답 · 온도) | `python -m bench.hd1910.measure <시험>` |
| stage_e.yaml 제안 + 학습 범위 판정 | `python -m bench.hd1910.fit` |
| 하드웨어 없이 전부 | `python -m bench.hd1910.fit --dry-run` |

## 안전

- 추가 떨어질 수 있는 쪽에 손·발을 두지 않는다. 팔은 아래로 자유롭게 늘어질 공간이 있게.
- 모든 대본은 Ctrl-C·오류·끝에서 토크를 끈다. 발열 시험은 60 °C(서보 정지 온도, SPEC 7장)에서 멈춘다.
- 발열 시험 중 서보·받침이 뜨겁다(60 °C). 끝나고 바로 만지지 않는다.
- 무부하 속도 시험은 서보가 계속 돈다 — 반드시 팔을 떼고.

## 공통

- 모든 결과는 `software/bench/results/`에 CSV(표본)와 JSON(요약)으로 남는다. 마지막에 `python -m bench.analyze`.
- 팔 자체 무게: `--arm-mass-g`, `--arm-com-mm`(혼 축에서 팔 무게중심까지). 추는 팔 끝 `--arm-mm`에 매단다.
- XL430은 `--model xl430`(기본 57 600 bps, 바꿨으면 `--baud`).
- 포트: 맥 `ls /dev/cu.*`(예: `/dev/cu.usbserial-…`, `/dev/cu.wchusbserial…`), 리눅스 `/dev/ttyUSB0`·`/dev/ttyACM0`.

## 결과 → 시뮬

`python -m bench.analyze`가 `software/bench/results/summary.md`에 표와 제안을 쓴다.

| 제안 | params 키 |
| --- | --- |
| 60 °C에서 버티는 연속 토크 ÷ 기준 전압 스톨 | `actuation.continuous_frac`(지금 0.2, 모델별로 나눌 수 있게 바꾼다 — XC430은 `cont_ref_v`로 11.1 V 환산) |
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
