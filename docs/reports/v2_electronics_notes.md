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
