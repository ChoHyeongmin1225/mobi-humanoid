// DYNAMIXEL Protocol 2.0 패킷(머리 FF FF FD 00, ID, 길이 2, 명령, 매개변수, CRC-16 0x8005, 바이트 채우기)과 버스 주고받기.
#pragma once
#include "hal.h"

namespace fw {

enum : uint8_t { DXL_PING = 0x01, DXL_READ = 0x02, DXL_WRITE = 0x03, DXL_REBOOT = 0x08, DXL_STATUS = 0x55, DXL_SYNC_READ = 0x82, DXL_SYNC_WRITE = 0x83 };
enum : uint8_t { DXL_BROADCAST = 0xFE, DXL_ERR_ALERT = 0x80 };
enum { DXL_OK = 0, DXL_TIMEOUT = -1, DXL_BAD_CRC = -2, DXL_BAD_PACKET = -3, DXL_SERVO_ERROR = -4, DXL_TOO_LONG = -5 };
enum { DXL_MAX_PARAMS = 160 };

uint16_t dxl_crc16(uint16_t crc, const uint8_t* p, uint16_t n);
// 패킷 만들기 → 길이(out은 n + 14 + n/3 바이트 넘게). 채우기까지 한다
uint16_t dxl_build(uint8_t* out, uint8_t id, uint8_t inst, const uint8_t* params, uint16_t n);
// buf[0..len)에서 패킷 하나를 푼다 → DXL_OK면 id·inst·params(채우기를 뺀 것)·n, used = 쓴 바이트 수. 덜 왔으면 DXL_TIMEOUT
int dxl_parse(const uint8_t* buf, uint16_t len, uint8_t* id, uint8_t* inst, uint8_t* params, uint16_t* n, uint16_t* used);

struct Dxl2 {
  Hal& hal;
  uint32_t timeout_us = 1500;        // 상태 패킷 하나를 기다리는 시간
  uint32_t n_tx = 0, n_rx = 0, n_timeout = 0, n_crc = 0;   // 세어 둔 수(통신 품질 — 실물 기준: 100 Hz 10분 오류 0)
  explicit Dxl2(Hal& h) : hal(h) {}

  int ping(uint8_t id, uint16_t* model, uint8_t* fw_version);
  int read(uint8_t id, uint16_t addr, uint16_t len, uint8_t* out, uint8_t* err);
  int write(uint8_t id, uint16_t addr, const uint8_t* data, uint16_t len, uint8_t* err);
  int reboot(uint8_t id);
  // 여러 서보의 같은 주소에 한꺼번에 쓴다(답 없음). data = n × len 바이트
  int sync_write(uint16_t addr, uint16_t len, const uint8_t* ids, const uint8_t* data, uint8_t n);
  // 여러 서보의 같은 주소를 한꺼번에 읽는다. out = n × len, ok[i] = 그 서보가 답했는가, err[i] = 답의 오류 바이트
  int sync_read(uint16_t addr, uint16_t len, const uint8_t* ids, uint8_t n, uint8_t* out, uint8_t* ok, uint8_t* err);

 private:
  int send(uint8_t id, uint8_t inst, const uint8_t* params, uint16_t n);
  int recv_any(uint8_t* id, uint8_t* params, uint16_t* n, uint8_t* err);   // 누구의 것이든 상태 패킷 하나
  int recv(uint8_t want_id, uint8_t* params, uint16_t* n, uint8_t* err);
  void flush();   // 받는 쪽에 남은 바이트를 버린다
};

}  // namespace fw
