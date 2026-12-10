#include "proto.h"

#include <math.h>

namespace fw2 {

// 칸의 형이 이 파일이 아는 것과 같은지(ble.yaml을 바꾸면 여기서 멈춘다)
static_assert(MSG_HEARTBEAT_SIZE == 0 && MSG_SET_MODE_SIZE == 1 && MSG_STOP_SIZE == 1, "ble.yaml: HEARTBEAT · SET_MODE · STOP");
static_assert(MSG_WALK_SIZE == 6 && OFS_WALK_VY == OFS_WALK_VX + 2 && OFS_WALK_WZ == OFS_WALK_VY + 2, "ble.yaml: WALK");
static_assert(MSG_GAZE_SIZE == 5 && OFS_GAZE_TILT == OFS_GAZE_PAN + 2 && OFS_GAZE_SPEED == OFS_GAZE_TILT + 2, "ble.yaml: GAZE");
static_assert(MSG_GESTURE_SIZE == 3 && OFS_GESTURE_ID == 0, "ble.yaml: GESTURE");
static_assert(MSG_JOINT_DEBUG_SIZE == 2 * MSG_JOINT_DEBUG_Q_N, "ble.yaml: JOINT_DEBUG");
static_assert(MSG_STATE_SIZE == 15 && OFS_STATE_BATT_MV == OFS_STATE_FLAGS + 2 && OFS_STATE_PITCH == OFS_STATE_ROLL + 2 &&
                  OFS_STATE_NECK_TILT == OFS_STATE_NECK_PAN + 2 && OFS_STATE_MAX_TEMP_ID == OFS_STATE_MAX_TEMP + 1,
              "ble.yaml: STATE");
static_assert(MSG_EVENT_SIZE == 3 && MSG_INFO_SIZE == 6, "ble.yaml: EVENT · INFO");
static_assert(PROTO_MAX_FRAME <= 255 && PROTO_MAX_PAYLOAD >= MSG_JOINT_DEBUG_SIZE, "max_frame");

static const float RAD_TO_CDEG = 5729.5779513f;    // rad → 0.01°
static const float CDEG_TO_RAD = 1.745329252e-4f;

uint16_t proto_crc16(uint16_t crc, const uint8_t* p, uint16_t n) {
  for (uint16_t i = 0; i < n; i++) {
    crc ^= (uint16_t)p[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x8005) : (uint16_t)(crc << 1);
  }
  return crc;
}

uint16_t frame_pack(uint8_t* out, uint8_t type, uint16_t seq, const uint8_t* payload, uint8_t n) {
  out[0] = PROTO_SYNC0;
  out[1] = PROTO_SYNC1;
  out[2] = (uint8_t)(4 + n);
  out[3] = PROTO_VERSION;
  out[4] = type;
  put_u16(out + 5, seq);
  for (uint8_t i = 0; i < n; i++) out[7 + i] = payload[i];
  put_u16(out + 7 + n, proto_crc16(0, out + 3, (uint16_t)(4 + n)));
  return (uint16_t)(9 + n);
}

bool Link::good_at(uint16_t i) const {
  if (i + 3 > len || buf[i] != PROTO_SYNC0 || buf[i + 1] != PROTO_SYNC1) return false;
  const uint8_t fl = buf[i + 2];
  if (fl < 4 || fl > PROTO_MAX_FRAME || i + 5 + fl > len) return false;
  return buf[i + 3] == PROTO_VERSION && proto_crc16(0, buf + i + 3, fl) == get_u16(buf + i + 3 + fl);
}

void Link::drop(uint16_t k) {
  for (uint16_t j = k; j < len; j++) buf[j - k] = buf[j];
  len = (uint16_t)(len - k);
}

// v1과 다른 점: 깨진 프레임은 동기 바이트 하나만 버리고 다시 찾는다(v1은 길이만큼 통째로 버려 뒤 프레임의 머리까지 잃을 수 있었다).
// 덜 온 프레임 뒤에 온전한 프레임이 이미 있으면 앞의 것은 잘린 것으로 보고 버린다(다음 바이트가 올 때까지 기다리지 않는다)
bool Link::poll(Frame* f) {
  if (len < sizeof(buf)) len = (uint16_t)(len + hal.link_read(buf + len, (uint16_t)(sizeof(buf) - len)));
  for (;;) {
    uint16_t i = 0;
    while (i + 1 < len && !(buf[i] == PROTO_SYNC0 && buf[i + 1] == PROTO_SYNC1)) i++;
    if (i + 1 >= len) {                       // 동기 바이트가 없다 — 마지막 한 바이트가 0xAA면 남긴다
      const uint16_t keep = (len && buf[len - 1] == PROTO_SYNC0) ? 1 : 0;
      n_skip += (uint32_t)(len - keep);
      drop((uint16_t)(len - keep));
      return false;
    }
    if (i) {
      n_skip += i;
      drop(i);
    }
    if (len < 3) return false;
    const uint8_t fl = buf[2];
    if (fl < 4 || fl > PROTO_MAX_FRAME) {     // 길이가 말이 안 된다 — 동기 바이트를 버리고 다시 찾는다
      drop(1);
      n_bad++;
      continue;
    }
    const uint16_t total = (uint16_t)(3 + fl + 2);
    if (len < total) {                        // 덜 왔다 — 뒤에 온전한 프레임이 있으면 이것은 잘린 것
      uint16_t j = 2;
      while (j + 1 < len && !good_at(j)) j++;
      if (j + 1 >= len) return false;
      drop(j);
      n_bad++;
      continue;
    }
    if (!good_at(0)) {                        // CRC · 판이 틀렸다
      drop(1);
      n_bad++;
      continue;
    }
    Frame g;
    g.type = buf[4];
    g.seq = get_u16(buf + 5);
    g.n = (uint8_t)(fl - 4);
    for (uint8_t k = 0; k < g.n; k++) g.payload[k] = buf[7 + k];
    drop(total);
    if (have_seq && (int16_t)(g.seq - last_seq) <= 0) {   // 이미 본 것보다 오래된 seq
      n_old++;
      continue;
    }
    have_seq = true;
    last_seq = g.seq;
    n_rx++;
    *f = g;
    return true;
  }
}

void Link::send(uint8_t type, const uint8_t* payload, uint8_t n) {
  uint8_t out[PROTO_MAX_WIRE];
  if (n > PROTO_MAX_PAYLOAD) return;
  const uint16_t k = frame_pack(out, type, ++tx_seq, payload, n);
  hal.link_write(out, k);
}

// ---- 단위 바꾸기: 반올림, 형의 범위로 자름(NaN은 0)
static int16_t to_i16(float x) {
  if (!(x == x)) return 0;
  if (x >= 32767.0f) return 32767;
  if (x <= -32768.0f) return -32768;
  return (int16_t)lroundf(x);
}
static uint16_t to_u16(float x) {
  if (!(x == x) || x <= 0.0f) return 0;
  if (x >= 65535.0f) return 65535;
  return (uint16_t)lroundf(x);
}
static void put_i16(uint8_t* p, int16_t v) { put_u16(p, (uint16_t)v); }

static bool is(const Frame& f, uint8_t type, uint8_t size) { return f.type == type && f.n >= size; }

// ---- 폰 → 보드
uint8_t encode_heartbeat(uint8_t*) { return MSG_HEARTBEAT_SIZE; }

uint8_t encode_set_mode(uint8_t* p, uint8_t mode) {
  p[OFS_SET_MODE_MODE] = mode;
  return MSG_SET_MODE_SIZE;
}

uint8_t encode_walk(uint8_t* p, const MsgWalk& m) {
  put_i16(p + OFS_WALK_VX, to_i16(1000.0f * m.vx));
  put_i16(p + OFS_WALK_VY, to_i16(1000.0f * m.vy));
  put_i16(p + OFS_WALK_WZ, to_i16(1000.0f * m.wz));
  return MSG_WALK_SIZE;
}

uint8_t encode_gaze(uint8_t* p, const MsgGaze& m) {
  put_i16(p + OFS_GAZE_PAN, to_i16(RAD_TO_CDEG * m.pan));
  put_i16(p + OFS_GAZE_TILT, to_i16(RAD_TO_CDEG * m.tilt));
  p[OFS_GAZE_SPEED] = m.speed_dps;
  return MSG_GAZE_SIZE;
}

uint8_t encode_gesture(uint8_t* p, const MsgGesture& m) {
  p[OFS_GESTURE_ID] = m.id;
  p[OFS_GESTURE_SIDE] = m.side;
  p[OFS_GESTURE_SPEED] = m.speed;
  return MSG_GESTURE_SIZE;
}

uint8_t encode_stop(uint8_t* p, uint8_t level) {
  p[OFS_STOP_LEVEL] = level;
  return MSG_STOP_SIZE;
}

uint8_t encode_joint_debug(uint8_t* p, const MsgJointDebug& m) {
  for (int j = 0; j < MSG_JOINT_DEBUG_Q_N; j++) put_i16(p + OFS_JOINT_DEBUG_Q + 2 * j, to_i16(RAD_TO_CDEG * m.q[j]));
  return MSG_JOINT_DEBUG_SIZE;
}

bool decode_heartbeat(const Frame& f) { return is(f, MSG_HEARTBEAT, MSG_HEARTBEAT_SIZE); }

bool decode_set_mode(const Frame& f, uint8_t* mode) {
  if (!is(f, MSG_SET_MODE, MSG_SET_MODE_SIZE)) return false;
  *mode = f.payload[OFS_SET_MODE_MODE];
  return true;
}

bool decode_walk(const Frame& f, MsgWalk* m) {
  if (!is(f, MSG_WALK, MSG_WALK_SIZE)) return false;
  m->vx = 0.001f * get_i16(f.payload + OFS_WALK_VX);
  m->vy = 0.001f * get_i16(f.payload + OFS_WALK_VY);
  m->wz = 0.001f * get_i16(f.payload + OFS_WALK_WZ);
  return true;
}

bool decode_gaze(const Frame& f, MsgGaze* m) {
  if (!is(f, MSG_GAZE, MSG_GAZE_SIZE)) return false;
  m->pan = CDEG_TO_RAD * get_i16(f.payload + OFS_GAZE_PAN);
  m->tilt = CDEG_TO_RAD * get_i16(f.payload + OFS_GAZE_TILT);
  m->speed_dps = f.payload[OFS_GAZE_SPEED];
  return true;
}

bool decode_gesture(const Frame& f, MsgGesture* m) {
  if (!is(f, MSG_GESTURE, 1)) return false;
  m->id = f.payload[OFS_GESTURE_ID];
  m->side = f.n > OFS_GESTURE_SIDE ? f.payload[OFS_GESTURE_SIDE] : 0;
  m->speed = f.n > OFS_GESTURE_SPEED ? f.payload[OFS_GESTURE_SPEED] : 0;
  return true;
}

bool decode_stop(const Frame& f, uint8_t* level) {
  if (!is(f, MSG_STOP, MSG_STOP_SIZE)) return false;
  *level = f.payload[OFS_STOP_LEVEL];
  return true;
}

bool decode_joint_debug(const Frame& f, MsgJointDebug* m) {
  if (!is(f, MSG_JOINT_DEBUG, MSG_JOINT_DEBUG_SIZE)) return false;
  for (int j = 0; j < MSG_JOINT_DEBUG_Q_N; j++) m->q[j] = CDEG_TO_RAD * get_i16(f.payload + OFS_JOINT_DEBUG_Q + 2 * j);
  return true;
}

// ---- 보드 → 폰
uint8_t encode_state(uint8_t* p, const MsgState& m) {
  p[OFS_STATE_MODE] = m.mode;
  put_u16(p + OFS_STATE_FLAGS, m.flags);
  put_u16(p + OFS_STATE_BATT_MV, to_u16(1000.0f * m.batt_v));
  put_i16(p + OFS_STATE_ROLL, to_i16(RAD_TO_CDEG * m.roll));
  put_i16(p + OFS_STATE_PITCH, to_i16(RAD_TO_CDEG * m.pitch));
  put_i16(p + OFS_STATE_NECK_PAN, to_i16(RAD_TO_CDEG * m.neck_pan));
  put_i16(p + OFS_STATE_NECK_TILT, to_i16(RAD_TO_CDEG * m.neck_tilt));
  p[OFS_STATE_MAX_TEMP] = m.max_temp;
  p[OFS_STATE_MAX_TEMP_ID] = m.max_temp_id;
  return MSG_STATE_SIZE;
}

uint8_t encode_event(uint8_t* p, const MsgEvent& m) {
  p[OFS_EVENT_CODE] = m.code;
  put_u16(p + OFS_EVENT_ARG, m.arg);
  return MSG_EVENT_SIZE;
}

uint8_t encode_info(uint8_t* p, const MsgInfo& m) {
  p[OFS_INFO_PROTO] = m.proto;
  p[OFS_INFO_FW_MAJOR] = m.fw_major;
  p[OFS_INFO_FW_MINOR] = m.fw_minor;
  p[OFS_INFO_JOINTS] = m.joints;
  put_u16(p + OFS_INFO_GESTURE_HASH, m.gesture_hash);
  return MSG_INFO_SIZE;
}

bool decode_state(const Frame& f, MsgState* m) {
  if (!is(f, MSG_STATE, MSG_STATE_SIZE)) return false;
  m->mode = f.payload[OFS_STATE_MODE];
  m->flags = get_u16(f.payload + OFS_STATE_FLAGS);
  m->batt_v = 0.001f * get_u16(f.payload + OFS_STATE_BATT_MV);
  m->roll = CDEG_TO_RAD * get_i16(f.payload + OFS_STATE_ROLL);
  m->pitch = CDEG_TO_RAD * get_i16(f.payload + OFS_STATE_PITCH);
  m->neck_pan = CDEG_TO_RAD * get_i16(f.payload + OFS_STATE_NECK_PAN);
  m->neck_tilt = CDEG_TO_RAD * get_i16(f.payload + OFS_STATE_NECK_TILT);
  m->max_temp = f.payload[OFS_STATE_MAX_TEMP];
  m->max_temp_id = f.payload[OFS_STATE_MAX_TEMP_ID];
  return true;
}

bool decode_event(const Frame& f, MsgEvent* m) {
  if (!is(f, MSG_EVENT, MSG_EVENT_SIZE)) return false;
  m->code = f.payload[OFS_EVENT_CODE];
  m->arg = get_u16(f.payload + OFS_EVENT_ARG);
  return true;
}

bool decode_info(const Frame& f, MsgInfo* m) {
  if (!is(f, MSG_INFO, MSG_INFO_SIZE)) return false;
  m->proto = f.payload[OFS_INFO_PROTO];
  m->fw_major = f.payload[OFS_INFO_FW_MAJOR];
  m->fw_minor = f.payload[OFS_INFO_FW_MINOR];
  m->joints = f.payload[OFS_INFO_JOINTS];
  m->gesture_hash = get_u16(f.payload + OFS_INFO_GESTURE_HASH);
  return true;
}

void send_state(Link& link, const MsgState& m) {
  uint8_t p[MSG_STATE_SIZE];
  link.send(MSG_STATE, p, encode_state(p, m));
}

void send_event(Link& link, const MsgEvent& m) {
  uint8_t p[MSG_EVENT_SIZE];
  link.send(MSG_EVENT, p, encode_event(p, m));
}

void send_info(Link& link, const MsgInfo& m) {
  uint8_t p[MSG_INFO_SIZE];
  link.send(MSG_INFO, p, encode_info(p, m));
}

}  // namespace fw2
