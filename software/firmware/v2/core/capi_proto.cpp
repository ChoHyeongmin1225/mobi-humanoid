#ifndef ARDUINO   // 보드 빌드에는 넣지 않는다
// PC 시험용 C 인터페이스(폰과의 연결만) — 파이썬(ctypes)이 바이트를 넣고 꺼내 가짜 폰(software/sim/v2/fw/phone.py)과 대조한다.
// 링크의 바이트 흐름은 여기 있는 고정 크기 버퍼: feed로 넣은 것을 link_read가 한 번에 chunk바이트까지(0 = 있는 만큼) 준다.
#include "proto.h"

using namespace fw2;

enum { BUF = 8192 };

// 링크 말고는 비어 있는 HAL
struct HalLink : Hal {
  uint8_t rx[BUF];
  uint16_t rx_len = 0, rx_pos = 0, chunk = 0;
  uint8_t tx[BUF];
  uint16_t tx_len = 0;
  uint32_t tx_lost = 0;
  uint32_t micros() override { return 0; }
  void bus_write(const uint8_t*, uint16_t) override {}
  uint16_t bus_read(uint8_t*, uint16_t, uint32_t) override { return 0; }
  bool imu_read(float*, float*) override { return false; }
  uint16_t link_read(uint8_t* p, uint16_t n) override {
    uint16_t k = (uint16_t)(rx_len - rx_pos);
    if (k > n) k = n;
    if (chunk && k > chunk) k = chunk;
    for (uint16_t i = 0; i < k; i++) p[i] = rx[rx_pos + i];
    rx_pos = (uint16_t)(rx_pos + k);
    if (rx_pos == rx_len) rx_pos = rx_len = 0;
    return k;
  }
  void link_write(const uint8_t* p, uint16_t n) override {
    for (uint16_t i = 0; i < n; i++) {
      if (tx_len < BUF) tx[tx_len++] = p[i];
      else tx_lost++;
    }
  }
  bool store_read(uint8_t*, uint16_t) override { return false; }
  void store_write(const uint8_t*, uint16_t) override {}
};
static HalLink g_hal;
static Link g_link(g_hal);
static Frame g_last;

static void send(uint8_t type, const uint8_t* p, uint8_t n) { g_link.send(type, p, n); }

extern "C" {

int fw2_proto_max_frame() { return PROTO_MAX_FRAME; }
int fw2_proto_crc16(const uint8_t* p, int n) { return proto_crc16(0, p, (uint16_t)n); }
int fw2_proto_pack(uint8_t* out, int type, int seq, const uint8_t* payload, int n) {
  return frame_pack(out, (uint8_t)type, (uint16_t)seq, payload, (uint8_t)n);
}

// 링크와 버퍼를 처음 상태로
void fw2_proto_reset() {
  g_hal.rx_len = g_hal.rx_pos = g_hal.chunk = 0;
  g_hal.tx_len = 0;
  g_hal.tx_lost = 0;
  g_link.len = 0;
  g_link.tx_seq = 0;
  g_link.have_seq = false;
  g_link.last_seq = 0;
  g_link.n_bad = g_link.n_old = g_link.n_rx = g_link.n_skip = 0;
}
void fw2_proto_set_chunk(int n) { g_hal.chunk = (uint16_t)n; }
void fw2_proto_set_tx_seq(int s) { g_link.tx_seq = (uint16_t)s; }
void fw2_proto_forget_seq() { g_link.forget_seq(); }

// 폰 → 코어 바이트를 넣는다(넣은 바이트 수 — 버퍼가 차면 덜 넣는다)
int fw2_proto_feed(const uint8_t* p, int n) {
  if (g_hal.rx_pos) {                                   // 앞을 비운다
    for (uint16_t i = g_hal.rx_pos; i < g_hal.rx_len; i++) g_hal.rx[i - g_hal.rx_pos] = g_hal.rx[i];
    g_hal.rx_len = (uint16_t)(g_hal.rx_len - g_hal.rx_pos);
    g_hal.rx_pos = 0;
  }
  int k = 0;
  while (k < n && g_hal.rx_len < BUF) g_hal.rx[g_hal.rx_len++] = p[k++];
  return k;
}

// 프레임 하나를 받으면 1(그 프레임은 아래 dec_*가 푼다)
int fw2_proto_poll(int* type, int* seq, uint8_t* payload, int* n) {
  Frame f;
  if (!g_link.poll(&f)) return 0;
  g_last = f;
  *type = f.type;
  *seq = f.seq;
  *n = f.n;
  for (int i = 0; i < f.n; i++) payload[i] = f.payload[i];
  return 1;
}

// 받은 것 · 깨진 것 · 오래된 seq · 버린 바이트 · 아직 읽지 않은 바이트 · 링크 버퍼에 남은 바이트 · 못 쓴 바이트
void fw2_proto_counts(uint32_t* out) {
  out[0] = g_link.n_rx;
  out[1] = g_link.n_bad;
  out[2] = g_link.n_old;
  out[3] = g_link.n_skip;
  out[4] = (uint32_t)(g_hal.rx_len - g_hal.rx_pos);
  out[5] = g_link.len;
  out[6] = g_hal.tx_lost;
}

// 코어 → 폰 바이트를 꺼낸다(꺼낸 바이트 수)
int fw2_proto_take(uint8_t* out, int cap) {
  int k = g_hal.tx_len < cap ? g_hal.tx_len : cap;
  for (int i = 0; i < k; i++) out[i] = g_hal.tx[i];
  for (int i = k; i < g_hal.tx_len; i++) g_hal.tx[i - k] = g_hal.tx[i];
  g_hal.tx_len = (uint16_t)(g_hal.tx_len - k);
  return k;
}

// 보내기(모든 메시지 — 칸은 SI 단위)
void fw2_proto_send_heartbeat() {
  uint8_t p[1];
  send(MSG_HEARTBEAT, p, encode_heartbeat(p));
}
void fw2_proto_send_set_mode(int mode) {
  uint8_t p[MSG_SET_MODE_SIZE];
  send(MSG_SET_MODE, p, encode_set_mode(p, (uint8_t)mode));
}
void fw2_proto_send_walk(float vx, float vy, float wz) {
  uint8_t p[MSG_WALK_SIZE];
  MsgWalk m = {vx, vy, wz};
  send(MSG_WALK, p, encode_walk(p, m));
}
void fw2_proto_send_gaze(float pan, float tilt, int speed_dps) {
  uint8_t p[MSG_GAZE_SIZE];
  MsgGaze m = {pan, tilt, (uint8_t)speed_dps};
  send(MSG_GAZE, p, encode_gaze(p, m));
}
void fw2_proto_send_gesture(int id, int side, int speed) {
  uint8_t p[MSG_GESTURE_SIZE];
  MsgGesture m = {(uint8_t)id, (uint8_t)side, (uint8_t)speed};
  send(MSG_GESTURE, p, encode_gesture(p, m));
}
void fw2_proto_send_stop(int level) {
  uint8_t p[MSG_STOP_SIZE];
  send(MSG_STOP, p, encode_stop(p, (uint8_t)level));
}
void fw2_proto_send_joint_debug(const float* q) {
  uint8_t p[MSG_JOINT_DEBUG_SIZE];
  MsgJointDebug m;
  for (int j = 0; j < MSG_JOINT_DEBUG_Q_N; j++) m.q[j] = q[j];
  send(MSG_JOINT_DEBUG, p, encode_joint_debug(p, m));
}
// ints = mode · flags · max_temp · max_temp_id, floats = batt_v · roll · pitch · neck_pan · neck_tilt
void fw2_proto_send_state(const int* ints, const float* floats) {
  MsgState m;
  m.mode = (uint8_t)ints[0];
  m.flags = (uint16_t)ints[1];
  m.max_temp = (uint8_t)ints[2];
  m.max_temp_id = (uint8_t)ints[3];
  m.batt_v = floats[0];
  m.roll = floats[1];
  m.pitch = floats[2];
  m.neck_pan = floats[3];
  m.neck_tilt = floats[4];
  send_state(g_link, m);
}
void fw2_proto_send_event(int code, int arg) {
  MsgEvent m = {(uint8_t)code, (uint16_t)arg};
  send_event(g_link, m);
}
void fw2_proto_send_info(int proto, int fw_major, int fw_minor, int joints, int gesture_hash) {
  MsgInfo m = {(uint8_t)proto, (uint8_t)fw_major, (uint8_t)fw_minor, (uint8_t)joints, (uint16_t)gesture_hash};
  send_info(g_link, m);
}

// 마지막으로 받은 프레임을 바꿔 넣는다(모자란 payload 시험용)
void fw2_proto_load(int type, const uint8_t* payload, int n) {
  g_last.type = (uint8_t)type;
  g_last.seq = 0;
  g_last.n = (uint8_t)(n < PROTO_MAX_PAYLOAD ? n : PROTO_MAX_PAYLOAD);
  for (int i = 0; i < g_last.n; i++) g_last.payload[i] = payload[i];
}

// 풀기(마지막으로 받은 프레임 — type이 다르거나 payload가 모자라면 0)
int fw2_proto_dec_heartbeat() { return decode_heartbeat(g_last); }
int fw2_proto_dec_set_mode(int* mode) {
  uint8_t v = 0;
  if (!decode_set_mode(g_last, &v)) return 0;
  *mode = v;
  return 1;
}
int fw2_proto_dec_walk(float* out) {
  MsgWalk m;
  if (!decode_walk(g_last, &m)) return 0;
  out[0] = m.vx;
  out[1] = m.vy;
  out[2] = m.wz;
  return 1;
}
int fw2_proto_dec_gaze(float* out, int* speed_dps) {
  MsgGaze m;
  if (!decode_gaze(g_last, &m)) return 0;
  out[0] = m.pan;
  out[1] = m.tilt;
  *speed_dps = m.speed_dps;
  return 1;
}
int fw2_proto_dec_gesture(int* out) {
  MsgGesture m;
  if (!decode_gesture(g_last, &m)) return 0;
  out[0] = m.id;
  out[1] = m.side;
  out[2] = m.speed;
  return 1;
}
int fw2_proto_dec_stop(int* level) {
  uint8_t v = 0;
  if (!decode_stop(g_last, &v)) return 0;
  *level = v;
  return 1;
}
int fw2_proto_dec_joint_debug(float* q) {
  MsgJointDebug m;
  if (!decode_joint_debug(g_last, &m)) return 0;
  for (int j = 0; j < MSG_JOINT_DEBUG_Q_N; j++) q[j] = m.q[j];
  return 1;
}
int fw2_proto_dec_state(int* ints, float* floats) {
  MsgState m;
  if (!decode_state(g_last, &m)) return 0;
  ints[0] = m.mode;
  ints[1] = m.flags;
  ints[2] = m.max_temp;
  ints[3] = m.max_temp_id;
  floats[0] = m.batt_v;
  floats[1] = m.roll;
  floats[2] = m.pitch;
  floats[3] = m.neck_pan;
  floats[4] = m.neck_tilt;
  return 1;
}
int fw2_proto_dec_event(int* out) {
  MsgEvent m;
  if (!decode_event(g_last, &m)) return 0;
  out[0] = m.code;
  out[1] = m.arg;
  return 1;
}
int fw2_proto_dec_info(int* out) {
  MsgInfo m;
  if (!decode_info(g_last, &m)) return 0;
  out[0] = m.proto;
  out[1] = m.fw_major;
  out[2] = m.fw_minor;
  out[3] = m.joints;
  out[4] = m.gesture_hash;
  return 1;
}

}  // extern "C"
#endif
