// 하드웨어와 맞닿는 곳(HAL) — 코어는 이 인터페이스만 쓴다. 실물은 firmware/opencr이, PC 시험(SIL)은 sim/sil이 채운다.
#pragma once
#include <stdint.h>

namespace fw {

struct Hal {
  virtual uint32_t micros() = 0;  // 켜진 뒤 지난 시간(µs, 넘치면 0으로 돈다)

  // 서보 버스(반이중 TTL). write는 다 보낼 때까지, read는 timeout_us 안에 온 만큼(최대 n) — 받은 바이트 수
  virtual void bus_write(const uint8_t* p, uint16_t n) = 0;
  virtual uint16_t bus_read(uint8_t* p, uint16_t n, uint32_t timeout_us) = 0;
  virtual void bus_baud(uint32_t bps) = 0;

  // IMU: 지난번 부른 뒤로의 평균 — 각속도(rad/s)와 가속도계 값(m/s², 가만히 있으면 위쪽으로 +9.81), 기판(STEP) 좌표. 새 값이 없으면 false
  virtual bool imu_read(float gyro[3], float accel[3]) = 0;

  // BLE 브리지(XIAO)와의 UART: 온 만큼 읽기(막지 않음), 쓰기
  virtual uint16_t link_read(uint8_t* p, uint16_t n) = 0;
  virtual void link_write(const uint8_t* p, uint16_t n) = 0;

  virtual bool phone_present() = 0;    // 폰 감지 스위치(닫힘 = 폰 있음)
  virtual bool power_button() = 0;     // 주 전원 버튼(SENSE가 Low = 눌림)
  virtual void power_off(bool high) = 0;  // 스위치 모듈 OFF 핀(High = 끄기)
  virtual uint8_t flag_get() = 0;      // 꺼져도 남는 표시 1바이트(지난번이 정상 종료였는가)
  virtual void flag_set(uint8_t v) = 0;
};

}  // namespace fw
