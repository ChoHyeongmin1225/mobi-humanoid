// 폰 ↔ 보드 프레임(SPEC 6장): [ver][type][seq u16][payload]. XIAO와의 UART에서는 앞에 0xAA 0x55와 길이(u8), 뒤에 CRC-16을 붙인다.
// 번호와 크기는 생성 헤더 gen/proto_gen.h(protocol/ble.yaml).
#pragma once
#include "../gen/proto_gen.h"
#include "hal.h"

namespace fw {

struct Frame {
  uint8_t type;
  uint16_t seq;
  uint8_t n;                          // payload 길이
  uint8_t payload[PROTO_MAX_FRAME];
};

// UART에 싣는 바이트로(→ 길이). out은 PROTO_MAX_FRAME + 12 바이트 넘게
uint16_t frame_pack(uint8_t* out, uint8_t type, uint16_t seq, const uint8_t* payload, uint8_t n);

struct Link {
  Hal& hal;
  uint8_t buf[2 * (PROTO_MAX_FRAME + 12)];
  uint16_t len = 0;
  uint16_t tx_seq = 0;
  bool have_seq = false;
  uint16_t last_seq = 0;
  uint32_t n_bad = 0, n_old = 0, n_rx = 0;   // CRC·형식이 틀린 것, 오래된 seq로 버린 것, 받은 것
  explicit Link(Hal& h) : hal(h) {}

  bool poll(Frame* f);                 // 온 바이트를 읽고 프레임 하나가 되면 true(더 없을 때까지 거듭 부른다)
  void send(uint8_t type, const uint8_t* payload, uint8_t n);
  void forget_seq() { have_seq = false; }   // 연결이 끊겼다 다시 이어지면 seq를 처음부터 받는다
};

inline void put_u16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)(v >> 8); }
inline uint16_t get_u16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline int16_t get_i16(const uint8_t* p) { return (int16_t)get_u16(p); }

}  // namespace fw
