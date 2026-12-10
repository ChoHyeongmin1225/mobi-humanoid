// 하드웨어와 맞닿는 곳(HAL) — 코어는 이 인터페이스만 쓴다. 실물은 보드 프로그램(UNO Q의 마이크로컨트롤러 쪽)이, PC 시험은 software/sim/v2/fw가 채운다.
// v1(software/firmware/core/hal.h)과 다른 점: 전원 버튼 · 끄기 핀 · 폰 감지 스위치가 없다(구동 보드의 밀기 스위치, 자석 받침).
#pragma once
#include <stdint.h>

namespace fw2 {

struct Hal {
  virtual uint32_t micros() = 0;  // 켜진 뒤 지난 시간(µs, 넘치면 0으로 돈다)

  // 서보 버스(반이중 TTL, 1 Mbps). write는 다 보낼 때까지, read는 timeout_us 안에 온 만큼(최대 n) — 받은 바이트 수
  virtual void bus_write(const uint8_t* p, uint16_t n) = 0;
  virtual uint16_t bus_read(uint8_t* p, uint16_t n, uint32_t timeout_us) = 0;

  // IMU(구동 보드의 QMI8658A): 지난번 부른 뒤로의 평균 — 각속도(rad/s)와 가속도계 값(m/s², 가만히 있으면 위쪽으로 +9.81), 보드 좌표. 새 값이 없으면 false
  virtual bool imu_read(float gyro[3], float accel[3]) = 0;

  // 리눅스 쪽(폰과의 블루투스 다리)과의 연결: 온 만큼 읽기(막지 않음), 쓰기
  virtual uint16_t link_read(uint8_t* p, uint16_t n) = 0;
  virtual void link_write(const uint8_t* p, uint16_t n) = 0;

  // 꺼져도 남는 값(IMU 영점 · 지난번이 정상 종료였는가): 통째로 읽기 · 쓰기. 읽을 것이 없으면 false
  virtual bool store_read(uint8_t* p, uint16_t n) = 0;
  virtual void store_write(const uint8_t* p, uint16_t n) = 0;

 protected:
  ~Hal() {}
};

}  // namespace fw2
