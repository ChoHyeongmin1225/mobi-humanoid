#ifndef ARDUINO   // 보드 빌드에는 넣지 않는다
// PC 시험용 C 인터페이스(코어 전체) — 파이썬(ctypes)이 HAL을 채우고 Robot을 돌린다(software/sim/v2/fw/harness.py).
// 시계 · 서보 버스 · IMU · 폰 연결 · store는 모두 파이썬 함수다. 모듈 하나씩의 시험은 capi_*.cpp(이름이 겹치지 않게 fw2_robot_*).
#include <new>

#include "robot.h"

using namespace fw2;

extern "C" struct Fw2RobotHal {
  uint32_t (*micros)();
  void (*bus_write)(const uint8_t*, uint16_t);
  uint16_t (*bus_read)(uint8_t*, uint16_t, uint32_t);
  int (*imu_read)(float*, float*);
  uint16_t (*link_read)(uint8_t*, uint16_t);
  void (*link_write)(const uint8_t*, uint16_t);
  int (*store_read)(uint8_t*, uint16_t);
  void (*store_write)(const uint8_t*, uint16_t);
  void (*after_policy)();   // 개발 빌드: 정책 한 걸음 바로 뒤(계산 시간을 흘려 보낸다). 없어도 된다
};

namespace {

struct HalRobot : Hal {
  Fw2RobotHal cb{};
  uint32_t micros() override { return cb.micros ? cb.micros() : 0; }
  void bus_write(const uint8_t* p, uint16_t n) override {
    if (cb.bus_write) cb.bus_write(p, n);
  }
  uint16_t bus_read(uint8_t* p, uint16_t n, uint32_t t) override { return cb.bus_read ? cb.bus_read(p, n, t) : 0; }
  bool imu_read(float* g, float* a) override { return cb.imu_read ? cb.imu_read(g, a) != 0 : false; }
  uint16_t link_read(uint8_t* p, uint16_t n) override { return cb.link_read ? cb.link_read(p, n) : 0; }
  void link_write(const uint8_t* p, uint16_t n) override {
    if (cb.link_write) cb.link_write(p, n);
  }
  bool store_read(uint8_t* p, uint16_t n) override { return cb.store_read ? cb.store_read(p, n) != 0 : false; }
  void store_write(const uint8_t* p, uint16_t n) override {
    if (cb.store_write) cb.store_write(p, n);
  }
};
HalRobot g_hal;
alignas(Robot) uint8_t g_mem[sizeof(Robot)];
Robot* g_robot = nullptr;
uint32_t g_baud = 1000000, g_timeout = 6000;
int g_lead_ff = 1, g_retries = 1;

}  // namespace

extern "C" {

void fw2_robot_hal_set(const Fw2RobotHal* cb) { g_hal.cb = *cb; }

// 서보 버스 설정(다음 create부터): 통신 속도, 답 기다림(µs), 머리 앞 0xFF(0/1), 읽기 다시 묻기 횟수
void fw2_robot_bus_config(uint32_t baud, uint32_t reply_timeout_us, int lead_ff, int retries) {
  g_baud = baud ? baud : 1000000;
  g_timeout = reply_timeout_us;
  g_lead_ff = lead_ff;
  g_retries = retries < 0 ? 0 : retries;
}

// 새 Robot(켜기 전 상태)
void fw2_robot_create() {
  g_robot = new (g_mem) Robot(g_hal);
  g_robot->bus.baud = g_baud;
  g_robot->bus.reply_timeout_us = g_timeout;
  g_robot->bus.lead_ff = g_lead_ff != 0;
  g_robot->bus.retries = (uint8_t)g_retries;
#ifdef FW_DEV
  g_robot->dev.after_policy = g_hal.cb.after_policy;
#endif
}
void fw2_robot_begin() { g_robot->begin(); }
int fw2_robot_loop() { return g_robot->loop() ? 1 : 0; }
int fw2_robot_mode() { return g_robot->mode(); }
int fw2_robot_flags() { return g_robot->flags(); }
uint32_t fw2_robot_next_us() { return g_robot->started ? g_robot->t_next : 0; }
int fw2_robot_nj() { return SRV_NJ; }
int fw2_robot_nobs() { return POL_NOBS; }
float fw2_robot_cycle_hz() { return (float)CFG_CYCLE_HZ; }

#ifdef FW_DEV
void fw2_robot_zero_tilt() { g_robot->dev_zero_tilt(); }
// 발목 균형 되먹임의 세기를 바꿔 본다(config.yaml balance를 고르는 시험용)
void fw2_robot_set_balance(float kp, float kd) {
  g_robot->bal_kp = kp;
  g_robot->bal_kd = kd;
}
// 앉은 자세를 바꿔 본다(config.yaml sit_pose를 고르는 시험용): 고관절 피치 · 무릎 · 발목 피치(rad)
void fw2_robot_set_sit(float hip, float knee, float ankle) {
  g_robot->sit_q[0] = hip;
  g_robot->sit_q[1] = knee;
  g_robot->sit_q[2] = ankle;
}

// 살펴보기. u: 0 act, 1 want, 2 mode, 3 flags, 4 cycle, 5 overruns, 6 주기 시작(µs), 7 서보 읽기 시작, 8 목표 쓰기 끝, 9 이번 주기에 썼는가,
//   10 정책을 돌린 수, 11 자이로 영점 됨, 12 마지막 영점 결과(−1 없음), 13 IMU 영점 표시, 14 폰 연결, 15 답한 서보, 16 부팅 때 빠진 서보,
//   17 힘 켜진 서보, 18 답이 끊긴 서보, 19 오류 서보, 20 지금 다리 P, 21 넘어진 방향, 22 저전압 끄기, 23 BATT_LOW, 24 저전압 걷기 금지,
//   25 HOT, 26 지난번 정상 종료, 27 보낼 사건 수, 28 다음 주기 시각, 29 받은 프레임, 30 깨진 프레임, 31 켜짐
// f: 0~19 목표, 20~22 받은 명령, 23~25 정책에 넣은 명령, 26 롤, 27 피치, 28 기울기(rad), 29~31 중력 방향, 32~34 각속도, 35 배터리 V,
//   36 · 37 시선 지금, 38 · 39 시선 목표, 40~59 서보가 읽은 관절 각
void fw2_robot_dev(uint32_t* u, float* f) {
  Robot& r = *g_robot;
  u[0] = r.act; u[1] = r.want; u[2] = r.mode(); u[3] = r.flags(); u[4] = r.cycle; u[5] = r.overruns;
  u[6] = r.dev.t_cycle; u[7] = r.dev.t_read; u[8] = r.dev.t_write; u[9] = r.dev.wrote; u[10] = r.dev.n_policy;
  u[11] = r.gyro_ok; u[12] = (uint32_t)(r.zero_last + 1); u[13] = r.imu.have; u[14] = r.link_ok;
  u[15] = r.servos.present; u[16] = r.servos.missing; u[17] = r.servos.torque_on; u[18] = r.lost; u[19] = r.servos.fault;
  u[20] = r.leg_p; u[21] = r.fall_dir; u[22] = r.shutdown; u[23] = r.batt_low; u[24] = r.batt_nowalk; u[25] = r.hot;
  u[26] = r.last_clean; u[27] = r.ev_n; u[28] = r.t_next; u[29] = r.link.n_rx; u[30] = r.link.n_bad; u[31] = r.started;
  for (int j = 0; j < SRV_NJ; j++) f[j] = r.target[j];
  for (int k = 0; k < 3; k++) {
    f[20 + k] = r.cmd[k];
    f[23 + k] = r.cmd_used[k];
    f[29 + k] = r.imu.g[k];
    f[32 + k] = r.imu.w[k];
  }
  f[26] = r.imu.roll(); f[27] = r.imu.pitch(); f[28] = r.imu.tilt(); f[35] = r.servos.battery_v();
  f[36] = r.gaze.pos[0]; f[37] = r.gaze.pos[1]; f[38] = r.gaze.goal[0]; f[39] = r.gaze.goal[1];
  for (int j = 0; j < SRV_NJ; j++) f[40 + j] = r.servos.pos[j];
}

// 정책의 마지막 관측(정규화 전, POL_NOBS칸)
void fw2_robot_obs(float* out) {
  for (int i = 0; i < POL_NOBS; i++) out[i] = g_robot->pol.obs[i];
}
#endif

}  // extern "C"
#endif
