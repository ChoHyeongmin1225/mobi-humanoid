// 폰과의 연결(v1 core/proto.* 그대로 옮김): 프레임 [ver][type][seq u16][payload]. 리눅스 쪽 다리와의 바이트 흐름(Hal::link_read · link_write)에서는
// 앞에 0xAA 0x55와 길이(u8), 뒤에 CRC-16을 붙인다. 번호 · 크기 · 칸 자리는 생성 헤더 gen/proto_gen.h(protocol/ble.yaml).
// 메시지 칸은 SI 단위로 푼다(m/s · rad/s · rad · V) — 선 위의 단위(mm/s · mrad/s · 0.01° · mV)는 여기서만 바꾼다.
#pragma once
#include "../gen/proto_gen.h"
#include "hal.h"

namespace fw2 {

enum { PROTO_MAX_PAYLOAD = PROTO_MAX_FRAME - 4,     // 프레임 머리(ver · type · seq) 뒤
       PROTO_MAX_WIRE = PROTO_MAX_FRAME + 5 };      // 동기 2 + 길이 1 + 프레임 + CRC 2

// CRC-16(다항식 0x8005, 반사 없음 — 서보 버스 DYNAMIXEL 2.0과 같은 식. v1은 dxl2의 것을 썼고 v2에는 dxl2가 없어 따로 둔다)
uint16_t proto_crc16(uint16_t crc, const uint8_t* p, uint16_t n);

struct Frame {
  uint8_t type;
  uint16_t seq;
  uint8_t n;                          // payload 길이
  uint8_t payload[PROTO_MAX_PAYLOAD];
};

// 선 위의 바이트로(→ 길이). out은 PROTO_MAX_WIRE 바이트 넘게, n은 PROTO_MAX_PAYLOAD까지
uint16_t frame_pack(uint8_t* out, uint8_t type, uint16_t seq, const uint8_t* payload, uint8_t n);

struct Link {
  Hal& hal;
  uint8_t buf[2 * PROTO_MAX_WIRE];
  uint16_t len = 0;
  uint16_t tx_seq = 0;
  bool have_seq = false;
  uint16_t last_seq = 0;
  uint32_t n_bad = 0, n_old = 0, n_rx = 0;   // CRC · 형식이 틀린 것(잘린 것 포함), 오래된 seq로 버린 것, 받은 것
  uint32_t n_skip = 0;                       // 프레임 밖에서 버린 바이트
  explicit Link(Hal& h) : hal(h) {}

  bool poll(Frame* f);                 // 온 바이트를 읽고 프레임 하나가 되면 true(더 없을 때까지 거듭 부른다)
  void send(uint8_t type, const uint8_t* payload, uint8_t n);
  void forget_seq() { have_seq = false; }   // 연결이 끊겼다 다시 이어지면 seq를 처음부터 받는다

 private:
  bool good_at(uint16_t i) const;      // i에서 온전한 프레임(동기 · 길이 · 판 · CRC)이 시작하는가
  void drop(uint16_t k);               // 앞의 k바이트를 버린다
};

inline void put_u16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)(v >> 8); }
inline uint16_t get_u16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline int16_t get_i16(const uint8_t* p) { return (int16_t)get_u16(p); }

// ---- 메시지(ble.yaml messages) — 칸은 SI 단위
// 폰 → 보드
struct MsgWalk { float vx, vy, wz; };                      // m/s · m/s · rad/s(선 위 mm/s · mm/s · mrad/s)
struct MsgGaze { float pan, tilt; uint8_t speed_dps; };    // 목 관절 각 rad(선 위 0.01°), °/s(0 = 기본 — 정하는 것은 받는 쪽)
struct MsgGesture { uint8_t id, side, speed; };            // gestures.yaml 번호, 0 두 팔 · 1 오른팔 · 2 왼팔, %(0 = 100)
struct MsgJointDebug { float q[MSG_JOINT_DEBUG_Q_N]; };    // rad(선 위 0.01°), 관절 순서 = 서보 ID
// 보드 → 폰
struct MsgState {
  uint8_t mode;                     // MODE_*
  uint16_t flags;                   // FLAG_*
  float batt_v;                     // V(선 위 mV)
  float roll, pitch, neck_pan, neck_tilt;   // rad(선 위 0.01°)
  uint8_t max_temp, max_temp_id;    // °C, 서보 ID
};
struct MsgEvent { uint8_t code; uint16_t arg; };
struct MsgInfo { uint8_t proto, fw_major, fw_minor, joints; uint16_t gesture_hash; };

// 쓰기: payload에 쓰고 길이(MSG_*_SIZE)를 돌려준다. 값이 선 위 형을 넘으면 끝 값으로 자른다
uint8_t encode_heartbeat(uint8_t* p);
uint8_t encode_set_mode(uint8_t* p, uint8_t mode);
uint8_t encode_walk(uint8_t* p, const MsgWalk& m);
uint8_t encode_gaze(uint8_t* p, const MsgGaze& m);
uint8_t encode_gesture(uint8_t* p, const MsgGesture& m);
uint8_t encode_stop(uint8_t* p, uint8_t level);
uint8_t encode_joint_debug(uint8_t* p, const MsgJointDebug& m);
uint8_t encode_state(uint8_t* p, const MsgState& m);
uint8_t encode_event(uint8_t* p, const MsgEvent& m);
uint8_t encode_info(uint8_t* p, const MsgInfo& m);

// 읽기: 프레임의 type이 맞고 payload가 모자라지 않으면 true(길면 뒤는 무시 — 나중에 칸을 더해도 읽힌다).
// GESTURE만 v1처럼 id만 있어도 받는다(side · speed는 0)
bool decode_heartbeat(const Frame& f);
bool decode_set_mode(const Frame& f, uint8_t* mode);
bool decode_walk(const Frame& f, MsgWalk* m);
bool decode_gaze(const Frame& f, MsgGaze* m);
bool decode_gesture(const Frame& f, MsgGesture* m);
bool decode_stop(const Frame& f, uint8_t* level);
bool decode_joint_debug(const Frame& f, MsgJointDebug* m);
bool decode_state(const Frame& f, MsgState* m);
bool decode_event(const Frame& f, MsgEvent* m);
bool decode_info(const Frame& f, MsgInfo* m);

// 보드가 보내는 셋은 바로 보내는 함수도 둔다
void send_state(Link& link, const MsgState& m);
void send_event(Link& link, const MsgEvent& m);
void send_info(Link& link, const MsgInfo& m);

}  // namespace fw2
