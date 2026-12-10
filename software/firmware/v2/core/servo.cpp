#include "servo.h"

#include <math.h>

namespace fw2 {

static const uint32_t ALL = (SRV_NJ >= 32) ? 0xFFFFFFFFu : ((1u << SRV_NJ) - 1u);

int32_t servo_rad_to_steps(int j, float q) {
  const ServoRow& r = SRV_TABLE[j];
  return (int32_t)SRV_CENTRE + r.offset + (int32_t)lroundf((float)r.sign * q / SRV_RAD_PER_STEP);
}

float servo_steps_to_rad(int j, int32_t steps) {
  const ServoRow& r = SRV_TABLE[j];
  return (float)r.sign * (float)(steps - (int32_t)SRV_CENTRE - r.offset) * SRV_RAD_PER_STEP;
}

float servo_speed_to_rad(int j, int32_t count) {
  return (float)SRV_TABLE[j].sign * (float)(count * SRV_SPEED_STEPS_PER_COUNT) * SRV_RAD_PER_STEP;
}

float servo_clamp(int j, float q) {
  const ServoRow& r = SRV_TABLE[j];
  if (!(q >= r.lo)) return r.lo;   // NaN도 아래 끝으로
  return q > r.hi ? r.hi : q;
}

void Servos::clear() {
  present = missing = gain_bad = torque_on = fresh = fault = 0;
  health_next = search_next = 0;
  for (int j = 0; j < SRV_NJ; j++) {
    pos[j] = vel[j] = 0.0f;
    goal[j] = SRV_CENTRE + SRV_TABLE[j].offset;
    err[j] = volt_dv[j] = temp_c[j] = stale[j] = 0;
  }
}

void Servos::adopt(int j, uint8_t e) {
  const uint32_t bit = 1u << j;
  const ServoRow& r = SRV_TABLE[j];
  present |= bit;
  missing &= ~bit;
  stale[j] = 0;
  err[j] = e;
  if (e) fault |= bit; else fault &= ~bit;
  const ServoGroup& g = SRV_GROUPS[r.group];
  const uint8_t pd[2] = {g.kp, g.kd};   // 50 임시 KP, 51 임시 KD(이어져 있다) — 서보의 RAM이라 전원이 꺼지면 지워진다
  const int wr = bus.write(r.id, SCS_REG_KP_RAM, pd, 2, &e);
  if (wr != SCS_OK && wr != SCS_SERVO_ERROR) gain_bad |= bit; else gain_bad &= ~bit;
}

int Servos::boot() {
  present = missing = gain_bad = torque_on = fresh = fault = 0;
  int n = 0;
  for (int j = 0; j < SRV_NJ; j++) {
    uint8_t e = 0;
    const int rc = bus.ping(SRV_TABLE[j].id, &e);   // ping은 bus.retries만큼 다시 묻는다. ERR가 선 답도 '있음'
    if (rc != SCS_OK && rc != SCS_SERVO_ERROR) {
      missing |= 1u << j;
      continue;
    }
    n++;
    adopt(j, e);
  }
  return n;
}

int Servos::probe(int j) {
  if (j < 0 || j >= SRV_NJ || !(missing & (1u << j))) return SCS_BAD_ARG;
  uint8_t e = 0;
  const uint8_t keep = bus.retries;
  bus.retries = 0;                       // 한 번만 묻는다 — 주기 안에서 기다림을 하나로
  const int rc = bus.ping(SRV_TABLE[j].id, &e);
  bus.retries = keep;
  if (rc == SCS_OK || rc == SCS_SERVO_ERROR) adopt(j, e);
  return rc;
}

void Servos::drop(uint32_t mask) {
  mask &= present;
  present &= ~mask;
  missing |= mask;
  torque_on &= ~mask;
  fresh &= ~mask;
  for (int j = 0; j < SRV_NJ; j++)
    if (mask & (1u << j)) volt_dv[j] = temp_c[j] = err[j] = 0;
}

int Servos::torque(uint32_t mask, bool on) {
  mask &= present;
  uint8_t ids[SRV_NJ], data[SRV_NJ], n = 0;
  for (int j = 0; j < SRV_NJ; j++)
    if (mask & (1u << j)) {
      ids[n] = SRV_TABLE[j].id;
      data[n++] = on ? 1 : 0;
    }
  if (!n) return SCS_OK;
  if (on) torque_on |= mask; else torque_on &= ~mask;
  return bus.sync_write(SCS_REG_TORQUE, 1, ids, data, n);
}

int Servos::read_state() {
  uint8_t ids[SRV_NJ], idx[SRV_NJ], n = 0;
  for (int j = 0; j < SRV_NJ; j++)
    if (present & (1u << j)) {
      ids[n] = SRV_TABLE[j].id;
      idx[n++] = (uint8_t)j;
    }
  fresh = 0;
  if (!n) return 0;
  uint8_t out[SRV_NJ * SCS_BLOCK_STATE_LEN], ok[SRV_NJ];
  const int got = bus.sync_read(SCS_REG_POS, SCS_BLOCK_STATE_LEN, ids, n, out, ok);
  for (uint8_t i = 0; i < n; i++) {
    const int j = idx[i];
    if (!ok[i]) {
      if (stale[j] < 255) stale[j]++;
      continue;
    }
    const uint8_t* p = out + SCS_BLOCK_STATE_LEN * i;
    pos[j] = servo_steps_to_rad(j, scs_sm_decode(scs_get16(p), SCS_SIGN_POS));
    vel[j] = servo_speed_to_rad(j, scs_sm_decode(scs_get16(p + 2), SCS_SIGN_SPEED));
    err[j] = bus.last_err[ids[i]];
    if (err[j]) fault |= 1u << j;
    stale[j] = 0;
    fresh |= 1u << j;
  }
  return got;
}

int Servos::write_goal(const float* q, uint32_t mask) {
  mask &= present & ALL;
  uint8_t ids[SRV_NJ], data[SRV_NJ * SCS_BLOCK_GOAL_LEN], n = 0;
  for (int j = 0; j < SRV_NJ; j++)
    if (mask & (1u << j)) {
      int32_t s = servo_rad_to_steps(j, servo_clamp(j, q[j]));
      if (s < 0) s = 0;                                  // 한 바퀴 안(범위가 맞으면 닿지 않는다)
      if (s > SRV_STEPS_PER_REV - 1) s = SRV_STEPS_PER_REV - 1;
      goal[j] = s;
      uint8_t* p = data + SCS_BLOCK_GOAL_LEN * n;
      scs_put16(p, scs_sm_encode(s, SCS_SIGN_POS));
      for (int b = 2; b < SCS_BLOCK_GOAL_LEN; b++) p[b] = 0;   // 44 · 46 = 0(시간 · 속도 제한 없음)
      ids[n++] = SRV_TABLE[j].id;
    }
  return n ? bus.sync_write(SCS_REG_GOAL_POS, SCS_BLOCK_GOAL_LEN, ids, data, n) : SCS_OK;
}

int Servos::read_health(int j) {
  if (j < 0 || j >= SRV_NJ || !(present & (1u << j))) return SCS_BAD_ARG;
  uint8_t b[2], e = 0;
  const int rc = bus.read(SRV_TABLE[j].id, SCS_REG_VOLT, 2, b, &e);   // 62 전압, 63 온도
  if (rc == SCS_OK || rc == SCS_SERVO_ERROR) {
    volt_dv[j] = b[0];
    temp_c[j] = b[1];
    err[j] = e;
    if (e) fault |= 1u << j;
  }
  return rc;
}

int Servos::read_health_next() {
  if (!present) return -1;
  for (int k = 0; k < SRV_NJ; k++) {
    const int j = (health_next + k) % SRV_NJ;
    if (present & (1u << j)) {
      health_next = (uint8_t)((j + 1) % SRV_NJ);
      read_health(j);
      return j;
    }
  }
  return -1;
}

float Servos::battery_v() const {
  uint8_t v[SRV_NJ];
  int n = 0;
  for (int j = 0; j < SRV_NJ; j++)
    if (volt_dv[j]) {
      int k = n++;
      while (k > 0 && v[k - 1] > volt_dv[j]) { v[k] = v[k - 1]; k--; }
      v[k] = volt_dv[j];
    }
  return n ? 0.1f * (float)v[n / 2] : 0.0f;
}

}  // namespace fw2
