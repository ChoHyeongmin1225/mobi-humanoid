// UNO Q 마이크로컨트롤러 쪽 보드 값 — 실물로 확인하지 않은 값은 board/README.md의 확인 목록 번호를 적었다.
#pragma once
#include <stdint.h>

// 서보 버스: 헤더 D0(RX, PB7) · D1(TX, PB6) = USART1 = Serial1. 구동 보드의 74LVC1G125 · 126이 한 줄 버스로 바꾼다(확인 1 · 2)
#define MOBI_BUS_BAUD 1000000u
// 방향 핀: −1 = 구동 보드가 스스로 바꾼다(XGO-Duck 실행 코드가 방향 핀 없이 쓴다). 핀이 있다면 그 번호(보낼 때 HIGH) — 확인 2
#define MOBI_BUS_DIR_PIN (-1)
// 하드웨어 FIFO(8바이트)를 켠다 — 1 Mbps면 10 µs마다 한 바이트가 온다(확인 3)
#define MOBI_BUS_FIFO 1

// IMU: QMI8658A, Wire(I2C2 — SDA D20 = PB11, SCL D21 = PB10), 주소 0x6A를 먼저, 없으면 0x6B(확인 4)
#define MOBI_IMU_I2C_HZ 400000u
#define MOBI_IMU_POLL_US 2000u        // 읽는 간격(칩의 출력 448.4 Hz보다 조금 느리게 — 새 값만 모은다)

// 꺼져도 남는 값: storage_partition(256 KB, 0x081C0000~)의 마지막 8 KB 쪽 하나에 48바이트 기록을 이어 쓴다(확인 11)
#define MOBI_STORE_PAGE 8192u
#define MOBI_STORE_REC 48u

// 리눅스 쪽 다리와 주고받는 RPC 이름(board/linux/bridge.py와 같아야 한다 — 테스트가 대조)
#define MOBI_RPC_RX "mobi_rx"         // 리눅스 → 마이크로컨트롤러: 폰에서 온 바이트(바이너리 하나)
#define MOBI_RPC_TX "mobi_tx"         // 마이크로컨트롤러 → 리눅스: 코어가 낸 바이트
#define MOBI_RPC_ZERO "mobi_zero_tilt"  // 개발 빌드: 기울기 영점 잡기를 건다

// 스레드 우선순위(작을수록 먼저). 브리지 라이브러리의 받기 스레드는 5, loop()는 14(보드 패키지 값)
#define MOBI_PRIO_CONTROL 2
#define MOBI_PRIO_IMU 4
