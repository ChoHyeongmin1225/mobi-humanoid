#ifndef ARDUINO   // 보드 빌드에는 넣지 않는다
// PC 시험용 C 인터페이스 — 파이썬(ctypes)이 서보 층(Servos)을 부른다. 버스 · 시계는 파이썬 함수(가짜 버스 software/sim/v2/fw/bus.py,
// CPU 물리와 잇는 것은 software/sim/v2/fw/plant_bus.py). capi_scs.cpp와 같은 꼴이고 이름만 fw2_servo_*.
#include "servo.h"

using namespace fw2;

extern "C" struct Fw2ServoHal {
  uint32_t (*micros)();
  void (*bus_write)(const uint8_t*, uint16_t);
  uint16_t (*bus_read)(uint8_t*, uint16_t, uint32_t);
};

namespace {

// 서보 버스 말고는 비어 있는 HAL
struct HalServo : Hal {
  Fw2ServoHal cb{};
  uint32_t micros() override { return cb.micros ? cb.micros() : 0; }
  void bus_write(const uint8_t* p, uint16_t n) override {
    if (cb.bus_write) cb.bus_write(p, n);
  }
  uint16_t bus_read(uint8_t* p, uint16_t n, uint32_t t) override { return cb.bus_read ? cb.bus_read(p, n, t) : 0; }
  bool imu_read(float*, float*) override { return false; }
  uint16_t link_read(uint8_t*, uint16_t) override { return 0; }
  void link_write(const uint8_t*, uint16_t) override {}
  bool store_read(uint8_t*, uint16_t) override { return false; }
  void store_write(const uint8_t*, uint16_t) override {}
};
HalServo g_hal;
Scs g_scs(g_hal);
Servos g_srv(g_scs);

}  // namespace

extern "C" {

void fw2_servo_hal_set(const Fw2ServoHal* cb) { g_hal.cb = *cb; }

// 설정: 통신 속도, 답 기다림(µs), 머리 앞 0xFF(0/1), 읽기 다시 묻기 횟수
void fw2_servo_config(uint32_t baud, uint32_t reply_timeout_us, int lead_ff, int retries) {
  g_scs.baud = baud ? baud : 1000000;
  g_scs.reply_timeout_us = reply_timeout_us;
  g_scs.lead_ff = lead_ff != 0;
  g_scs.retries = (uint8_t)(retries < 0 ? 0 : retries);
}

// 상태를 처음으로(새 Servos와 같게)
void fw2_servo_reset() { g_srv.clear(); }

int fw2_servo_boot() { return g_srv.boot(); }
int fw2_servo_torque(uint32_t mask, int on) { return g_srv.torque(mask, on != 0); }
// → 답한 수. pos · vel(관절 순서, rad · rad/s)에 지금 값(안 온 서보는 지난 값)
int fw2_servo_read_state(float* pos, float* vel) {
  const int n = g_srv.read_state();
  for (int j = 0; j < SRV_NJ; j++) {
    if (pos) pos[j] = g_srv.pos[j];
    if (vel) vel[j] = g_srv.vel[j];
  }
  return n;
}
int fw2_servo_write_goal(const float* q, uint32_t mask) { return g_srv.write_goal(q, mask); }
int fw2_servo_read_health(int j) { return g_srv.read_health(j); }
int fw2_servo_read_health_next() { return g_srv.read_health_next(); }
float fw2_servo_battery_v() { return g_srv.battery_v(); }

// 묶음: present · missing · gain_bad · torque_on · fresh · fault
void fw2_servo_masks(uint32_t out[6]) {
  out[0] = g_srv.present; out[1] = g_srv.missing; out[2] = g_srv.gain_bad;
  out[3] = g_srv.torque_on; out[4] = g_srv.fresh; out[5] = g_srv.fault;
}
// 관절 하나의 값: 마지막 목표(서보 값) · ERR · 전압(0.1 V) · 온도 · 잇단 놓침
void fw2_servo_joint(int j, int32_t* goal, uint8_t* err, uint8_t* volt_dv, uint8_t* temp_c, uint8_t* stale) {
  if (j < 0 || j >= SRV_NJ) return;
  *goal = g_srv.goal[j]; *err = g_srv.err[j]; *volt_dv = g_srv.volt_dv[j]; *temp_c = g_srv.temp_c[j]; *stale = g_srv.stale[j];
}

// 변환
int32_t fw2_servo_rad_to_steps(int j, float q) { return servo_rad_to_steps(j, q); }
float fw2_servo_steps_to_rad(int j, int32_t s) { return servo_steps_to_rad(j, s); }
float fw2_servo_speed_to_rad(int j, int32_t c) { return servo_speed_to_rad(j, c); }
float fw2_servo_clamp(int j, float q) { return servo_clamp(j, q); }

// 표(생성 헤더 대조용)
int fw2_servo_nj() { return SRV_NJ; }
int fw2_servo_row(int j, uint8_t* id, int8_t* sign, int16_t* offset, float* lo, float* hi, uint8_t* group) {
  if (j < 0 || j >= SRV_NJ) return -1;
  const ServoRow& r = SRV_TABLE[j];
  *id = r.id; *sign = r.sign; *offset = r.offset; *lo = r.lo; *hi = r.hi; *group = r.group;
  return 0;
}
int fw2_servo_gains(int g, uint8_t* kp, uint8_t* kd) {
  if (g < 0 || g >= SRV_NGROUPS) return -1;
  *kp = SRV_GROUPS[g].kp; *kd = SRV_GROUPS[g].kd;
  return 0;
}

// 버스 층의 세어 둔 수: 보냄 · 받음 · 답 없음 · 체크섬 · 남의 ID · 길이 이상 · 되돌아옴
void fw2_servo_counters(uint32_t out[7]) {
  out[0] = g_scs.n_tx; out[1] = g_scs.n_rx; out[2] = g_scs.n_timeout; out[3] = g_scs.n_checksum;
  out[4] = g_scs.n_wrong_id; out[5] = g_scs.n_bad; out[6] = g_scs.n_echo;
}
void fw2_servo_reset_counters() { g_scs.reset_counters(); }

}  // extern "C"
#endif
