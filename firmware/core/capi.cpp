// PC 시험(SIL)용 C 인터페이스 — 파이썬(ctypes)이 코어의 계산을 하나씩 불러 파이썬 기준 구현과 대조한다.
#include "estimator.h"
#include "kin.h"
#include "monitor.h"
#include "policy.h"

using namespace fw;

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

}  // extern "C"
