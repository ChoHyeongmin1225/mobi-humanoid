#ifndef ARDUINO   // 보드(아두이노) 빌드에는 넣지 않는다
// PC 시험(SIL)용 C 인터페이스 — 파이썬(ctypes)이 코어의 계산을 하나씩 불러 파이썬 기준 구현과 대조한다.
#include "estimator.h"
#include "kin.h"
#include "monitor.h"
#include <new>

#include "policy.h"
#include "robot.h"
#include "servo.h"

using namespace fw;

// PC 쪽(파이썬)이 채우는 HAL
extern "C" struct FwHalCallbacks {
  uint32_t (*micros)();
  void (*bus_write)(const uint8_t*, uint16_t);
  uint16_t (*bus_read)(uint8_t*, uint16_t, uint32_t);
  void (*bus_baud)(uint32_t);
  int (*imu_read)(float*, float*);
  uint16_t (*link_read)(uint8_t*, uint16_t);
  void (*link_write)(const uint8_t*, uint16_t);
  int (*phone_present)();
  int (*power_button)();
  void (*power_off)(int);
  uint8_t (*flag_get)();
  void (*flag_set)(uint8_t);
};

struct HalC : Hal {
  FwHalCallbacks cb{};
  uint32_t micros() override { return cb.micros(); }
  void bus_write(const uint8_t* p, uint16_t n) override { cb.bus_write(p, n); }
  uint16_t bus_read(uint8_t* p, uint16_t n, uint32_t t) override { return cb.bus_read(p, n, t); }
  void bus_baud(uint32_t b) override { cb.bus_baud(b); }
  bool imu_read(float g[3], float a[3]) override { return cb.imu_read(g, a) != 0; }
  uint16_t link_read(uint8_t* p, uint16_t n) override { return cb.link_read(p, n); }
  void link_write(const uint8_t* p, uint16_t n) override { cb.link_write(p, n); }
  bool phone_present() override { return cb.phone_present() != 0; }
  bool power_button() override { return cb.power_button() != 0; }
  void power_off(bool h) override { cb.power_off(h ? 1 : 0); }
  uint8_t flag_get() override { return cb.flag_get(); }
  void flag_set(uint8_t v) override { cb.flag_set(v); }
};
static HalC g_hal;
static Dxl2 g_bus(g_hal);
static Servos g_servos(g_bus);
alignas(Robot) static uint8_t g_robot_mem[sizeof(Robot)];
static Robot* g_robot = nullptr;

static Kin g_kin;
static CapEstimator g_est;
static WalkCtl g_walk;
static Monitor g_mon;

extern "C" {

int fw_nj() { return FW_NJ; }
const char* fw_joint_name(int i) { return (i >= 0 && i < FW_NJ) ? JOINT_NAME[i] : ""; }

// 정운동학: out = 무게중심 3, 무게중심 속도 3, 왼·오른 발바닥 기준점 3 + 3
void fw_kin(const float* q, const float* qd, float roll, float pitch, const float* gyro, float* out) {
  g_kin.update(q, qd, rot_rp(roll, pitch), {gyro[0], gyro[1], gyro[2]});
  const V3 c = g_kin.com, v = g_kin.vcom;
  out[0] = c.x; out[1] = c.y; out[2] = c.z; out[3] = v.x; out[4] = v.y; out[5] = v.z;
  for (int s = 0; s < 2; s++) {
    const V3 p = g_kin.point(EST_FOOT_BODY[s], {EST_SOLE_SITE[s][0], EST_SOLE_SITE[s][1], EST_SOLE_SITE[s][2]});
    out[6 + 3 * s] = p.x; out[7 + 3 * s] = p.y; out[8 + 3 * s] = p.z;
  }
}

void fw_est_reset(float dt) {
  g_est = CapEstimator();
  g_est.dt = dt;
}
void fw_est_set(float sigma, float sigma_v, float tau) {
  g_est.sigma = sigma; g_est.sigma_v = sigma_v; g_est.tau = tau;
}
// has_dv = 0이면 가속도계 없이. diag = 왼발 가중, 무게중심 속도 2
void fw_est_update(const float* q, float roll, float pitch, const float* gyro, int has_dv, const float* dv, float* cap, float* diag) {
  g_est.update(q, roll, pitch, gyro, has_dv ? dv : nullptr, cap);
  if (diag) { diag[0] = g_est.w_left; diag[1] = g_est.v[0]; diag[2] = g_est.v[1]; }
}

void fw_policy_act(const float* obs, float* act) { policy_act(obs, act); }
float fw_step_time(float v) { return step_time(v); }
void fw_walk_reset() { g_walk.reset(); }
// 정책 한 걸음: want(정책 관절의 목표)와 관절 20개 목표를 내고, accept != 0이면 그대로 받아들인다(감시 없이)
void fw_walk_step(const float* cmd, const float* gyro, const float* grav, const float* q, const float* qd, const float* cap, float* want, float* target, int accept) {
  g_walk.compute(cmd, gyro, grav, q, qd, cap, want);
  WalkCtl::expand(want, target);
  if (accept) g_walk.commit(cmd, want);
}
void fw_walk_commit(const float* cmd, const float* accepted) { g_walk.commit(cmd, accepted); }
void fw_walk_state(float* phase, float* T, float* obs) {
  *phase = g_walk.phase; *T = g_walk.T;
  if (obs) for (int i = 0; i < POL_NOBS; i++) obs[i] = g_walk.obs[i];
}

// 자기 충돌 감시: −1 통과, −2 범위 밖, 아니면 막는 감시 쌍 번호. tests[2] = 굵은·고운 분리축 검사 수
int fw_monitor_check(const float* q, uint32_t* tests) {
  const int r = g_mon.check(q);
  if (tests) { tests[0] = g_mon.coarse_tests; tests[1] = g_mon.fine_tests; }
  return r;
}

// ---- HAL·서보 통신
void fw_hal_set(const FwHalCallbacks* cb) { g_hal.cb = *cb; }
uint16_t fw_dxl_crc(const uint8_t* p, uint16_t n) { return dxl_crc16(0, p, n); }
uint16_t fw_dxl_build(uint8_t* out, uint8_t id, uint8_t inst, const uint8_t* params, uint16_t n) { return dxl_build(out, id, inst, params, n); }
int fw_dxl_parse(const uint8_t* buf, uint16_t len, uint8_t* id, uint8_t* inst, uint8_t* params, uint16_t* n, uint16_t* used) {
  return dxl_parse(buf, len, id, inst, params, n, used);
}
int fw_servos_boot() { return g_servos.boot(); }
int fw_servos_torque(uint32_t mask, int on) { return g_servos.torque(mask, on != 0); }
int fw_servos_read(float* pos, float* vel, uint32_t* fresh) {
  const int rc = g_servos.read_state();
  for (int j = 0; j < FW_NJ; j++) { pos[j] = g_servos.pos[j]; vel[j] = g_servos.vel[j]; }
  *fresh = g_servos.fresh;
  return rc;
}
int fw_servos_write_goal(const float* q, uint32_t mask) { return g_servos.write_goal(q, mask); }
int fw_servos_write_pwm(uint32_t mask, uint16_t pwm) { return g_servos.write_pwm(mask, pwm); }
int fw_servos_write_profile(uint32_t mask, uint32_t vel, uint32_t acc) { return g_servos.write_profile(mask, vel, acc); }
int fw_servos_read_health(int j) { return g_servos.read_health(j); }
// what: 0 답한 서보, 1 설정이 다른 서보, 2 오류를 알린 서보, 3 토크 켜진 서보
uint32_t fw_servos_mask(int what) { return what == 0 ? g_servos.present : what == 1 ? g_servos.config_bad : what == 2 ? g_servos.fault : g_servos.torque_on; }
void fw_servos_health(uint8_t* temp, uint16_t* volt_mv, uint8_t* hw_err, uint8_t* bad_item) {
  for (int j = 0; j < FW_NJ; j++) { temp[j] = g_servos.temp_c[j]; volt_mv[j] = g_servos.volt_mv[j]; hw_err[j] = g_servos.hw_err[j]; bad_item[j] = g_servos.bad_item[j]; }
}
float fw_servos_battery() { return g_servos.battery_v(); }
void fw_bus_counts(uint32_t* out) { out[0] = g_bus.n_tx; out[1] = g_bus.n_rx; out[2] = g_bus.n_timeout; out[3] = g_bus.n_crc; }

// ---- 로봇(맨 위)
void fw_robot_new() { g_robot = new (g_robot_mem) Robot(g_hal); }
int fw_robot_loop() { return g_robot->loop() ? 1 : 0; }
uint32_t fw_robot_next_us() { return g_robot->started ? g_robot->t_next : 0; }
// u: 0 act, 1 pose, 2 want, 3 mode, 4 flags, 5 cycle, 6 overruns, 7 감시가 버린 수, 8 감시 검사 수, 9 마지막 막은 쌍(+2), 10 반사 켜짐, 11 넘어진 방향,
//    12 답한 서보, 13 설정 다른 서보, 14 오류 서보, 15 토크 켜진 서보, 16 폰 연결, 17 끄는 중, 18 버스 보낸 수, 19 받은 수, 20 시간 넘김, 21 CRC 틀림, 22 프레임 받은 수, 23 틀린 프레임, 24 오래된 seq
// f: 0~19 목표, 20~23 포획점 4칸, 24·25 추정 무게중심 속도, 26 앞뒤 추정 b, 27 roll, 28 pitch, 29 cos(기울기), 30~32 중력 방향, 33 걸음 위상, 34~36 명령, 37 배터리 V, 38 디딘 발 가중,
//    39~41 몸통 각속도, 42 가속도계 크기, 43 지난 0.5초의 기우는 각속도 최대
//    44 몸짓의 몸통 숙임(rad).  u: 27 돌고 있는 몸짓 id(0 = 없음), 28 열쇠 번호, 29 그만두고 돌아가는 중, 30 side
void fw_robot_state(uint32_t* u, float* f) {
  Robot& r = *g_robot;
  u[0] = r.act; u[1] = r.pose; u[2] = r.want; u[3] = r.mode(); u[4] = r.flags(); u[5] = r.cycle; u[6] = r.overruns; u[7] = r.mon_blocked; u[8] = r.mon_checks;
  u[9] = (uint32_t)(r.mon_pair + 2); u[10] = r.reflex_on; u[11] = r.fall_dir; u[12] = r.servos.present; u[13] = r.servos.config_bad; u[14] = r.servos.fault;
  u[15] = r.servos.torque_on; u[16] = r.link_ok; u[17] = r.powering_off; u[18] = r.bus.n_tx; u[19] = r.bus.n_rx; u[20] = r.bus.n_timeout; u[21] = r.bus.n_crc;
  u[22] = r.link.n_rx; u[23] = r.link.n_bad; u[24] = r.link.n_old;
  u[25] = r.neck_relaxed; u[26] = r.tilted_slow;
  u[27] = r.gest.id; u[28] = r.gest.key; u[29] = r.gest.aborting; u[30] = r.gest.side;
  for (int j = 0; j < FW_NJ; j++) f[j] = r.target[j];
  for (int k = 0; k < 4; k++) f[20 + k] = r.cap[k];
  f[24] = r.est.v[0]; f[25] = r.est.v[1]; f[26] = r.cx.b; f[27] = r.imu.roll(); f[28] = r.imu.pitch(); f[29] = r.imu.cos_tilt();
  f[30] = r.imu.g.x; f[31] = r.imu.g.y; f[32] = r.imu.g.z; f[33] = r.walk.phase; f[34] = r.cmd[0]; f[35] = r.cmd[1]; f[36] = r.cmd[2];
  f[37] = r.servos.battery_v(); f[38] = r.est.w_left;
  f[39] = r.imu.w.x; f[40] = r.imu.w.y; f[41] = r.imu.w.z; f[42] = r.imu.fmag; f[43] = r.rate_peak;
  f[44] = r.gest.id ? r.gest.cur[GV_LEAN] : 0.0f;
}
// 프레임 만들기(폰 쪽 시험 도구가 같은 코드를 쓴다)
uint16_t fw_frame_pack(uint8_t* out, uint8_t type, uint16_t seq, const uint8_t* payload, uint8_t n) { return frame_pack(out, type, seq, payload, n); }

}  // extern "C"
#endif  // ARDUINO
