#include "servo.h"

namespace fw {

static void put32(uint8_t* p, int32_t v) {
  const uint32_t u = (uint32_t)v;
  p[0] = (uint8_t)u; p[1] = (uint8_t)(u >> 8); p[2] = (uint8_t)(u >> 16); p[3] = (uint8_t)(u >> 24);
}
static int32_t get32(const uint8_t* p) { return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24)); }
static uint16_t get16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }

Servos::Servos(Dxl2& b) : bus(b) {
  for (int j = 0; j < FW_NJ; j++) {
    pos[j] = vel[j] = 0.0f;
    temp_c[j] = 0; volt_mv[j] = 0; hw_err[j] = 0; bad_item[j] = 0;
  }
}

int Servos::boot() {
  present = config_bad = fault = torque_on = 0;
  int good = 0;
  for (int j = 0; j < FW_NJ; j++) {
    const ServoRow& r = SERVO_TABLE[j];
    uint16_t model = 0;
    uint8_t fwv = 0;
    int rc = bus.ping(r.id, &model, &fwv);
    if (rc != DXL_OK) rc = bus.ping(r.id, &model, &fwv);   // 한 번 더
    if (rc != DXL_OK) continue;
    present |= 1u << j;
    // EEPROM 대조(SPEC 6장: ID·동작 모드·위치 제한·PWM 제한·전류 제한·통신 속도 — ID와 통신 속도는 답이 왔다는 것으로 맞다. + 모델·방향)
    uint8_t b[4], e = 0, bad = 0;
    if (model != r.model) bad = (uint8_t)X_MODEL + 1;   // 0번 주소와 '문제 없음'을 가르려고 +1
    if (!bad && (bus.read(r.id, X_DRIVE_MODE, 1, b, &e) != DXL_OK || (b[0] & 1) != r.reverse)) bad = X_DRIVE_MODE;
    if (!bad && (bus.read(r.id, X_OP_MODE, 1, b, &e) != DXL_OK || b[0] != r.op_mode)) bad = X_OP_MODE;
    if (!bad && (bus.read(r.id, X_PWM_LIMIT, 2, b, &e) != DXL_OK || get16(b) != r.pwm_limit)) bad = X_PWM_LIMIT;
    if (!bad && (bus.read(r.id, X_MAX_POS, 4, b, &e) != DXL_OK || get32(b) != r.max_pos)) bad = X_MAX_POS;
    if (!bad && (bus.read(r.id, X_MIN_POS, 4, b, &e) != DXL_OK || get32(b) != r.min_pos)) bad = X_MIN_POS;
    if (!bad && r.current_limit && (bus.read(r.id, X_CURRENT_LIMIT, 2, b, &e) != DXL_OK || get16(b) != r.current_limit)) bad = X_CURRENT_LIMIT;
    if (e & DXL_ERR_ALERT) fault |= 1u << j;
    if (bad) {
      config_bad |= 1u << j;
      bad_item[j] = bad;
      continue;
    }
    // 위치 이득(RAM — 켤 때마다 쓴다), 전류 기반 위치 모드는 Goal Current = 전류 제한
    uint8_t g[2];
    g[0] = (uint8_t)(SERVO_POS_D & 0xFF); g[1] = (uint8_t)(SERVO_POS_D >> 8); bus.write(r.id, X_POS_D, g, 2, &e);
    g[0] = (uint8_t)(SERVO_POS_I & 0xFF); g[1] = (uint8_t)(SERVO_POS_I >> 8); bus.write(r.id, X_POS_I, g, 2, &e);
    g[0] = (uint8_t)(SERVO_POS_P & 0xFF); g[1] = (uint8_t)(SERVO_POS_P >> 8); bus.write(r.id, X_POS_P, g, 2, &e);
    if (r.current_limit) {
      g[0] = (uint8_t)(r.current_limit & 0xFF); g[1] = (uint8_t)(r.current_limit >> 8);
      bus.write(r.id, X_GOAL_CURRENT, g, 2, &e);
    }
    if (!(fault & (1u << j))) good++;
  }
  return good;
}

int Servos::torque(uint32_t mask, bool on) {
  if (on) mask &= present & ~config_bad & ~fault;
  uint8_t ids[FW_NJ], data[FW_NJ], n = 0;
  for (int j = 0; j < FW_NJ; j++)
    if (mask & (1u << j)) {
      ids[n] = SERVO_TABLE[j].id;
      data[n++] = on ? 1 : 0;
    }
  if (!n) return DXL_OK;
  if (on) torque_on |= mask; else torque_on &= ~mask;
  return bus.sync_write(X_TORQUE, 1, ids, data, n);
}

int Servos::read_state() {
  uint8_t ids[FW_NJ], idx[FW_NJ], n = 0;
  for (int j = 0; j < FW_NJ; j++)
    if (present & (1u << j)) {
      ids[n] = SERVO_TABLE[j].id;
      idx[n++] = (uint8_t)j;
    }
  uint8_t out[FW_NJ * 8], ok[FW_NJ], err[FW_NJ];
  fresh = 0;
  if (!n) return DXL_TIMEOUT;
  const int rc = bus.sync_read(X_PRESENT_VEL, 8, ids, n, out, ok, err);
  for (uint8_t i = 0; i < n; i++) {
    const int j = idx[i];
    if (ok[i]) {
      vel[j] = (float)get32(out + 8 * i) * VEL_UNIT;
      pos[j] = tick_to_rad(get32(out + 8 * i + 4));
      fresh |= 1u << j;
    }
    if (err[i] & DXL_ERR_ALERT) fault |= 1u << j;
  }
  return rc;
}

int Servos::write_goal(const float* q, uint32_t mask) {
  mask &= torque_on;
  uint8_t ids[FW_NJ], data[FW_NJ * 4], n = 0;
  for (int j = 0; j < FW_NJ; j++)
    if (mask & (1u << j)) {
      const ServoRow& r = SERVO_TABLE[j];
      int32_t t = rad_to_tick(q[j]);
      if (t < r.min_pos) t = r.min_pos;
      if (t > r.max_pos) t = r.max_pos;
      ids[n] = r.id;
      put32(data + 4 * n, t);
      n++;
    }
  return n ? bus.sync_write(X_GOAL_POS, 4, ids, data, n) : DXL_OK;
}

int Servos::write_pwm(uint32_t mask, uint16_t pwm) {
  mask &= present;
  uint8_t ids[FW_NJ], data[FW_NJ * 2], n = 0;
  for (int j = 0; j < FW_NJ; j++)
    if (mask & (1u << j)) {
      ids[n] = SERVO_TABLE[j].id;
      data[2 * n] = (uint8_t)(pwm & 0xFF);
      data[2 * n + 1] = (uint8_t)(pwm >> 8);
      n++;
    }
  return n ? bus.sync_write(X_GOAL_PWM, 2, ids, data, n) : DXL_OK;
}

int Servos::write_profile(uint32_t mask, uint32_t v, uint32_t a) {
  mask &= present;
  uint8_t ids[FW_NJ], data[FW_NJ * 8], n = 0;
  for (int j = 0; j < FW_NJ; j++)
    if (mask & (1u << j)) {
      ids[n] = SERVO_TABLE[j].id;
      put32(data + 8 * n, (int32_t)a);       // 108 Profile Acceleration, 112 Profile Velocity가 이어져 있다
      put32(data + 8 * n + 4, (int32_t)v);
      n++;
    }
  return n ? bus.sync_write(X_PROF_ACC, 8, ids, data, n) : DXL_OK;
}

int Servos::read_health(int j) {
  if (j < 0 || j >= FW_NJ || !(present & (1u << j))) return DXL_TIMEOUT;
  const uint8_t id = SERVO_TABLE[j].id;
  uint8_t b[4], e = 0;
  const int rc = bus.read(id, X_PRESENT_VOLT, 3, b, &e);
  if (rc == DXL_OK) {
    volt_mv[j] = (uint16_t)(get16(b) * 100);
    temp_c[j] = b[2];
  }
  if (e & DXL_ERR_ALERT) {
    uint8_t h = 0, e2 = 0;
    if (bus.read(id, X_HW_ERROR, 1, &h, &e2) == DXL_OK) hw_err[j] = h;
    fault |= 1u << j;
  }
  return rc;
}

float Servos::battery_v() const {
  uint16_t v[FW_NJ];
  int n = 0;
  for (int j = 0; j < FW_NJ; j++)
    if (volt_mv[j]) {
      int k = n++;
      while (k > 0 && v[k - 1] > volt_mv[j]) { v[k] = v[k - 1]; k--; }
      v[k] = volt_mv[j];
    }
  return n ? 0.001f * (float)v[n / 2] : 0.0f;
}

}  // namespace fw
