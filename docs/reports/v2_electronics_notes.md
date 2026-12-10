# v2 전장 조사 메모 — 2026-12-09

단계 C(모터 실물 확인)와 단계 F(전장·펌웨어)에 쓸 조사 결과다. 웹에서 찾은 것이고 실물로 확인한 것은 없다.
'확인 안 됨'이라고 적은 것은 실물이나 판매처에 물어야 한다.

## 1. 가장 먼저 알아야 할 것 둘

| | 내용 | 영향 |
| --- | --- | --- |
| 1 | **HD-1910의 커넥터는 2.0 mm 간격 3핀(AMP2.0-3P)이다.** FEETECH의 다른 버스 서보(5264, 2.5 mm)나 다이나믹셀(JST EH, 2.5 mm)과 다르고, PH 2.0과도 섞어 쓰면 안 된다 | FE-URT-2 같은 통신 어댑터나 서보 버스 보드에 바로 꽂히지 않는다. **AMP2.0 ↔ 5264 변환 케이블**이 따로 필요하다 |
| 2 | **기성 서보 버스 보드로는 서보 20개의 전류를 못 댄다.** 보드 허용 전류는 3~6 A인데 서보 하나가 7.4 V에서 스톨 2.0 A, 정격 0.9 A다 | 서보 전원은 배터리에서 따로 나눠 주고(전원 허브), 보드는 신호만 맡아야 한다. 납땜 없는 전원 허브는 아직 못 찾았다 |

## 2. 커넥터와 케이블

- 규격: AMP2.0-3P, 3핀, 2.0 mm. 딸린 전선은 150 ± 5 mm. 핀은 1 = 신호, 2 = 전원, 3 = GND라고 적은 곳이 있다([XGO-Duck BOM](https://github.com/LuwuDynamics/xgoduck_hardware/blob/master/docs/BOM.md)).
  다른 보드는 같은 소켓을 1 = GND, 3 = 신호로 적었다([Microduck-kissqy](https://github.com/kissqy/Microduck-kissqy/blob/main/hardware/AMP2.0-VERSION.en.md)). **가운데가 전원이라는 것만 일치한다 — 어느 끝이 1번인지는 확인 안 됨.**
- FEETECH 위키: AMP-3P는 PH 2.0과 "섞어 쓰면 안 된다"([위키](https://ftservo.github.io/ftservo-wiki/en/getting-started/#ttl-type-2)).
- 서보 한 개에 포트가 둘이다(이어 달기). 제조사 STEP에서 잰 접점 간격도 2.0 mm다.
- 맞는 보드 쪽 소켓: TE 292253-3(AMP CT, 4 A)([TE](https://www.te.com/en/product-292253-3.html)), CJT A2007WV-3P.
- 상자에 전선이 들어 있는지: 한 판매처는 "2.0 mm 3핀 전선이 딸려 온다"고 하고([armdojo](https://armdojo.com/blogs/guides/microduck-replica-bom-feetech-hd-1910-servos)), 다른 곳은 확인하라고 한다([microduck-robot.com](https://microduck-robot.com/shop/hd1910m/)). 확인 안 됨.
- FE-URT-2에는 맞지 않는다는 만든 사람의 기록이 있다. 'AMP2.0 → 5264' 케이블(25 cm, 약 3달러)을 판다([microduck-robot.com](https://microduck-robot.com/shop/amp5264/)). FE-URT-1은 확인 안 됨.

## 3. 통신 규약

- 공개된 레지스터 표가 없다. FEETECH 위키도 SDK 종류·기본 ID·통신 속도를 "정해지지 않음"이라고 적었고, 계열 쪽은 "당분간 HLS 표를 참고하라"고 한다([위키](https://ftservo.github.io/ftservo-wiki/en/products/models/hd-1910-c001/software/)).
- 제조사 제품 쪽: 모드 0 각도, 1 정속, 2 정전류. 44번 주소에 목표 토크를 쓰는 '일정한 힘' 출력, 전류 되읽기([FEETECH](https://www.feetechrc.com/510257)).
- 이 구성은 FEETECH SDK의 **HLSCL** 틀과 맞는다(모드 33, 목표 토크 44, 현재 전류 69)([HLSCL.h](https://github.com/ftservo/FTServo_Arduino/blob/main/src/HLSCL.h)). SMS_STS에서는 44가 다른 뜻이다.
- 기본값은 ID 1, 1 Mbit/s라고 적은 곳이 있다([XGO-Duck BOM](https://github.com/LuwuDynamics/xgoduck_hardware/blob/master/docs/BOM.md)).
- 실물 서보를 돌리는 커뮤니티 펌웨어가 그 배치를 1 Mbps로 쓴다(토크 켬 40, 목표 42, 한계 48, 게인 50·51, 전류 69~70). 전류 단위는 그쪽도 확인하지 못했다([Microduck-kissqy](https://github.com/kissqy/Microduck-kissqy/blob/main/microduck-hd1910/firmware/duck-control/src/hd1910.rs)).
- 확인 안 됨: 전류 1눈금 = 6.5 mA(HLS 표의 값), 출고 때 모드(0인지 4인지).
- Pollen의 Microduck 코드와 rustypot에는 HD-1910이 없다(XL330만).

## 4. XIAO ESP32S3에 서보 버스를 붙이는 보드

세 보드 모두 6~8.4 V에서 쓸 수 있고, 들어온 전원을 서보 포트로 그대로 넘기며, 반이중 방향 전환을 스스로 한다(회로도 기준).

| 보드 | 크기 | 값 | 전원 | 서보 포트 | XIAO |
| --- | --- | --- | --- | --- | --- |
| [Seeed Bus Servo Driver Board for XIAO](https://www.seeedstudio.com/Bus-Servo-Driver-Board-for-XIAO-p-6413.html) | 42 × 25 mm | 5.90달러 | 5~12 V 나사 단자 | 5264 하나, 다이오드 뒤 3 A | **바로 꽂힌다**(버스는 D6·D7, 5 V 강압이 XIAO에 전원을 준다) |
| [Waveshare Bus Servo Adapter (A)](https://www.waveshare.com/bus-servo-adapter-a.htm) | 42 × 33 mm | 4.99달러 | 표기 9~12.6 V, 설명서에는 "5~8.4 V도 된다" | 둘, 최대 6 A | 소켓 없음 — 전선 셋으로 잇는다 |
| [Waveshare Servo Driver with ESP32](https://www.waveshare.com/servo-driver-with-esp32.htm) | 65 × 30 mm | 15.99달러 | 6~12 V | 둘 | 자체 ESP32가 있어 XIAO를 대신한다. 최대 전류는 확인 안 됨 |

## 5. IMU

- [Adafruit LSM6DSOX](https://www.adafruit.com/product/4438): 25.6 × 17.8 × 4.6 mm, I2C·SPI, STEMMA QT, 11.95달러.
- [SparkFun BMI270](https://www.sparkfun.com/sparkfun-6dof-imu-breakout-bmi270-qwiic.html): 25.4 × 25.4 mm, I2C, Qwiic, 14.95달러.
- 걸리는 점: XIAO ESP32S3에는 Qwiic·Grove 소켓이 없다. 납땜 없이 가려면 Grove 받침 보드가 필요한데, 그러면 XIAO를 서보 보드에 꽂을 수 없다. → 전선 네 가닥은 납땜하는 것이 현실적이다.

## 6. 전원

- 18650 2개 직렬 홀더: DFRobot FIT0538 77.9 × 40.1 × 21.4 mm([DFRobot](https://www.dfrobot.com/product-1695.html)), SparkFun PRT-12900 74.5 × 40.8 × 17.7 mm. 몸통 배치 초안이 잡은 자리(77 × 40 × 21)와 맞는다.
- 충전: USB-C · 셀 균형 · 보호를 다 갖춘 작은 2셀 모듈은 찾지 못했다.
  [LaskaKit PD-IP2326](https://laskakit.cz/en/la123029)(50 × 30 mm)은 20 V PD 전원이 필요하고 균형·단락 보호가 없다.
  [Tindie BQ25886 보드](https://www.tindie.com/products/selftaught/2s-lithium-ion-battery-charge-board-18650-bq25880/)는 다 갖췄지만 105 × 90 mm로 크다.
  microban은 2셀 BMS 보드와 USB-C 충전 모듈을 따로 쓴다(Amazon 품목).

## 7. 열린 질문

| | 질문 | 누가 답하나 |
| --- | --- | --- |
| 1 | 커넥터의 어느 끝이 1번(신호)인가 | 실물 |
| 2 | 출고 펌웨어의 모드·게인·전류 단위, 44번 주소의 동작 | 실물(단계 C) |
| 3 | 상자에 전선이 들어 있는가, 변환 케이블의 핀 배치 | 판매처 |
| 4 | 서보 20개에 전원을 나눠 주는 방법 — 납땜 없는 AMP2.0 전원 허브가 있는가 | 단계 F(없으면 v1처럼 만능기판 허브) |
| 5 | 완충 8.4 V가 서보 최대 전압과 같다. Seeed 보드의 5 V 강압이 6.0 V에서도 버티는가 | 실물 |
| 6 | 2셀 충전 방법(모듈, 또는 셀을 빼서 충전기로) | 단계 F — 사용자 결정 |

## 8. 덧붙임(2026-12-09 저녁) — 실제로 잰 모터 모델이 공개돼 있다

- HD-1910을 시험대에서 재서 맞춘 모델(BAM m6)이 공개돼 있다: `LuwuDynamics/xgoduck_rl`의 `1910_m6.json`(Apache-2.0).
  HD-1910으로 Microduck을 따라 만든 여러 공개 프로젝트가 이 파일로 학습해 실물을 걷게 했다
  ([Microduck-kissqy](https://github.com/kissqy/Microduck-kissqy), [microduck_replication_feetech](https://github.com/thejerrycheng/microduck_replication_feetech)).
- 값: 토크 상수 0.624 N·m/A, 저항 4.91 Ω, 회전자 관성 0.00178, 기본 마찰 0.0158 + 0.0096 N·m, 부하에 비례하는 마찰 6.9%(모터 쪽) · 15.8%(바깥 힘 쪽).
  펌웨어 듀티 상한 0.97, 전류 제한 없음. 7.4 V에서 스톨 0.91 N·m, 무부하 11.5 rad/s(110 rpm)다.
- 크기 정하기에 쓴 값(제조사 표에서 환산: 토크 상한 0.98 N·m, 무부하 11.8 rad/s)과 가깝다. 학습한 정책을 이 값(토크 상한 0.85 N·m로 낮춤)으로 바꿔 평가해도
  같은 정도로 걷고 버텼다(`sizing.yaml`의 `HD1910_fit`, `V2_SERVO_AS`).
- 그쪽 설정은 펌웨어 P 게인 5(약 1.0 N·m/rad), 전압 7.4~8.0 V, 명령 지연 15~30 ms다. 본 학습(단계 E)에서는 이 모델을 그대로 넣는다.
- 받아 둔 참고 파일은 `vendor/reference/hd1910_refs/`에 있다(커밋하지 않음).

## 9. 두 참고 저장소로 다시 확인 — 납땜 없이 가는 길(2026-12-09 밤)

사용자 지시: 전원 분배와 충전은 참고 휴머노이드(microban)에서, 서보 정보와 연결은 XGO-Duck(HD-1910을 쓰는 Microduck 파생 —
<https://github.com/LuwuDynamics/xgoduck_hardware>)에서 확인한다. **납땜은 할 수 없다.**

### 9-1. microban은 납땜이 필요하다

| 자리 | microban의 방법 | 납땜 |
| --- | --- | --- |
| 서보 전원 · 신호 | 배터리 → XT30 → 윗덮개(스위치) → 케이블 → RPI Robot Hat(주문 제작 기판) → 서보 줄(이어 달기) | 기판은 주문 제작 |
| 줄 가르기 | 보드 가까이에서 1 → 2, 1 → 3 갈래 케이블을 직접 만든다 | **납땜** |
| 배터리 | 18650 홀더에 보호 회로(BMS)를 붙인다 | **납땜** |
| 충전 | USB-C 2셀 충전 모듈(약 38 × 18 mm 보드)을 XT30 · 스위치에 잇는다 | **납땜** |
| IMU | Hat 위에 있다(BMI088) | 없음 |

### 9-2. XGO-Duck은 모두 꽂기만 한다

Luwu Dynamics가 **완성된 보드를 판다**: Robot Driver Board for Arduino UNO Q, V1.1, 25달러(재고 있음, 결제 뒤 10일 안 발송).
Arduino UNO Q 위에 꽂는 보드다(68.55 × 53.38 mm). 회로 부품표(`PCBA/BOM/ArduinoUnoQV1.1.xlsx`)와 도면으로 확인한 것:

| 기능 | 부품 | 값 |
| --- | --- | --- |
| 서보 단자 | TE 292253-3(AMP 2.0 mm 3핀) **셋** | 접점 4 A. HD-1910 케이블이 그대로 꽂힌다 |
| 단자마다 보호 | 되돌이 퓨즈 3 A(유지 전류) + 220 µF + 과전압 다이오드(9 V) | 단자 하나가 서보 한 줄을 맡는다 |
| 배터리 단자 | XH2.54 2핀 | 2셀 배터리 팩의 XH 플러그를 꽂는다 |
| 전원 스위치 · 역접속 보호 | 슬라이드 스위치 + LM74502 + MOSFET(10 A) | 거꾸로 꽂아도 버티는 시험 영상이 있다 |
| 충전 단자 | DC 5.5 × 2.1 mm 잭 | 8.4 V 충전기를 꽂는다. **충전할 때는 스위치를 끈다** |
| 보드 전원 | 강압 TPS566238(6 A) → 5 V | UNO Q에 전원을 준다 |
| IMU | QMI8658A(6축) | I2C 0x6A · 0x6B |
| 반이중 통신 | 74LVC1G125 · 126 | UNO Q의 UART(D0 · D1)를 한 줄 버스로 |

- 배터리와 충전기도 판다: Battery(3,500 mAh, 3C) & Charger Bundle, 50달러. 팩은 18650 두 개를 묶은 8.4 V 팩(XH2.54 플러그), 충전기는 8.4 V 어댑터(DC 잭)다.
- Arduino UNO Q: 리눅스(쿼드코어, Wi-Fi 5 · Bluetooth 5.1) + STM32U585 마이크로컨트롤러, 68.58 × 53.34 mm, 2 GB판 약 45~55달러.
- XGO-Duck의 구조: 리눅스 쪽이 50 Hz로 정책을 돌리고, 마이크로컨트롤러가 100 Hz로 서보 버스(1 Mbps)와 IMU를 맡는다(`xgoduck_runtime_arduino`의 `docs/technical_reference.md`).
- 서보 15개 묶음 키트(400달러, UNO Q 빼고 전부)도 있지만 지금은 품절이다.

### 9-3. HD-1910의 명령 주소 — XGO-Duck 실행 코드가 실물에 쓰는 값

`xgoduck_runtime_arduino`의 `sketch/duck_config.h` · `scs_bus.h`. 통신 틀은 FEETECH SCS 계열(0xFF 0xFF ID 길이 명령 …)이다.

| 주소 | 뜻 | 비고 |
| --- | --- | --- |
| 0x05 (5) | ID | 출고값 1 |
| 0x13 (19) | 보호 조건 | 전압 0x01 · 과전류 0x08 · 과열 0x04 |
| 0x15 (21) · 22 | 저장되는 KP · KD | 그쪽 기본 KP 5 · KD 10. 쓰기 전에 0x37을 푼다 |
| 0x1C (28) | 보호 전류 | 1눈금 6.5 mA(308 = 2 A) |
| 40 | 토크 켬 | |
| 0x2A (42) | 목표 위치 | 0~4095, 가운데 2047 |
| 50 · 51 | 임시 KP · KD | |
| 0x37 (55) | 잠금 | |
| 0x38 (56) ~ | 현재 위치 · 속도 · 부하, 0x3E(62) 전압 | 속도 1눈금 = 50걸음/s, 전압 0.1 V |
| 명령 0x83 · 0x82 · 0x0B | 한꺼번에 쓰기 · 한꺼번에 읽기 · 가운데 맞추기 | |

- 통신 1 Mbps, 응답 기다림 6 ms. 일부 HD-1910은 쉬다가 읽을 때 머리 0xFF가 하나 더 있어야 답한다는 메모가 코드에 있다.
- 공급사 사양서(HD-1910-C001 A/0판, 2026-09-07 — `docs/BOM.md`): 7.4 V에서 무부하 0.088초/60°, 스톨 15 kgf·cm · 2.0 A, 정격 3.7 kgf·cm · 0.9 A.
  케이블은 AMP2.0-3P 150 mm, 핀 1 신호 · 2 전원 · 3 GND.

### 9-4. Mobi v2에 쓰는 안(제안 — 보드를 바꾸는 것이라 사용자 확인 필요)

| 항목 | 내용 |
| --- | --- |
| 구성 | Arduino UNO Q + Luwu 서보 구동 보드 + 8.4 V 배터리 팩 · 충전기 + HD-1910 20개 + AMP2.0 케이블. **납땜 없음** |
| 값(서보 빼고) | UNO Q 약 50 + 보드 25 + 배터리 · 충전기 50 = 약 125달러 |
| 배선 | 단자 셋: 왼다리 6 · 오른다리 6 · 상체 8. 상체는 한 줄로 잇는다 — 보드 → 왼어깨 → 왼팔 → (되돌아오는 케이블) → 목 → 머리 → (되돌아오는 케이블) → 오른어깨 → 오른팔(이 순서는 처음 제안이다. 뒤에 CAD에서 보드 → 목 → 왼팔 → 오른팔로 다시 정했다 — 조립 설명서 4절의 표가 맞다. 서보는 번호로 부르니 순서가 펌웨어에는 상관없다). 갈래 케이블이나 허브가 필요 없다 |
| 전류(어림) | 걸을 때 서보 약 2.8 A(학습 결과의 평균 토크에서) + UNO Q 약 1 A = 약 4 A. 보드의 배터리 단자(XH)는 3 A급이라 여유가 없다 — 판매처에 허용 전류를 묻거나 실물로 잰다 |
| 몸통 | UNO Q + 보드 묶음(약 69 × 54 × 30 mm)과 배터리 팩(약 70 × 38 × 19 mm)이 들어가야 해서 몸통이 약 30 mm 높아지거나 뒤로 깊어진다 |
| 소프트웨어 | 펌웨어가 ESP32 하나에서 '리눅스(정책 · 폰과의 BLE) + 마이크로컨트롤러(서보 · IMU · 안전)' 둘로 나뉜다 |

남은 확인: 보드의 허용 전류, 상체 한 줄 배선의 케이블 길이(150 mm로 닿는지), 배터리 팩의 정확한 크기.
