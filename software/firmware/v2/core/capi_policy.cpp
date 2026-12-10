#ifndef ARDUINO   // 보드 빌드에는 넣지 않는다
// PC 시험용 C 인터페이스(걷기 정책만) — 파이썬(ctypes)이 불러 policy_net.Policy와 대조한다.
#include "policy.h"

using namespace fw2;

static WalkPolicy g_pol;

extern "C" {

int fw2_pol_nobs() { return POL_NOBS; }
int fw2_pol_nj() { return NJ; }
int fw2_pol_na() { return NA; }
int fw2_pol_ng() { return NG; }
int fw2_pol_macs() { return policy_macs(); }
const char* fw2_pol_run() { return POL_RUN; }
const char* fw2_pol_sha256() { return POL_NPZ_SHA256; }
const char* fw2_pol_joint_name(int i) { return (i >= 0 && i < NJ) ? JOINT_NAME[i] : ""; }
int fw2_pol_act_joint(int i) { return (i >= 0 && i < NA) ? POL_ACT_J[i] : -1; }
int fw2_pol_ges_joint(int i) { return (i >= 0 && i < NG) ? POL_GES_J[i] : -1; }

void fw2_pol_reset() { g_pol.reset(); }

// 반정밀도 비트 → float(가중치를 푸는 그 함수)
float fw2_pol_half(int h) { return half_to_float((uint16_t)h); }

// gesture가 NULL이면 서기 자세. out[NA] = 다리 목표 각
void fw2_pol_step(const float* gyro, const float* gravity, const float* q, const float* qd, const float* cmd, const float* gesture, float* out) {
  g_pol.step(gyro, gravity, q, qd, cmd, gesture, out);
}

// 직전 행동 · 마지막 관측을 꺼낸다
void fw2_pol_prev(float* out) {
  for (int i = 0; i < NA; i++) out[i] = g_pol.prev[i];
}
void fw2_pol_obs(float* out) {
  for (int i = 0; i < POL_NOBS; i++) out[i] = g_pol.obs[i];
}

}  // extern "C"
#endif
