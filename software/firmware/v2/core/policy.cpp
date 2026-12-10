#include "policy.h"

#include <math.h>
#include <stddef.h>

namespace fw2 {

// y = W x + b, W는 [n_out][n_in] 행 우선. elu면 음수 쪽에 expm1
static void dense(const float* W, const float* b, int n_out, int n_in, const float* x, float* y, bool elu) {
  for (int i = 0; i < n_out; i++) {
    const float* w = W + (size_t)i * n_in;
    float s = b[i];
    for (int j = 0; j < n_in; j++) s += w[j] * x[j];
    y[i] = (elu && s < 0.0f) ? expm1f(s) : s;
  }
}

int policy_macs() { return POL_MACS; }

void WalkPolicy::reset() {
  for (int i = 0; i < NA; i++) prev[i] = 0.0f;
  for (int i = 0; i < POL_NOBS; i++) obs[i] = 0.0f;
}

void WalkPolicy::step(const float gyro[3], const float gravity[3], const float q[NJ], const float qd[NJ], const float cmd[3],
                      const float gesture_target[NG], float target_out[NA]) {
  // 관측: 각속도 · 중력 방향 · (관절 각 − 서기 자세) · 관절 속도 · 직전 행동 · 명령 · (몸짓 목표 − 서기 자세)
  int k = 0;
  for (int i = 0; i < 3; i++) obs[k++] = gyro[i];
  for (int i = 0; i < 3; i++) obs[k++] = gravity[i];
  for (int j = 0; j < NJ; j++) obs[k++] = q[j] - POL_DEFAULT[j];
  for (int j = 0; j < NJ; j++) obs[k++] = qd[j];
  for (int i = 0; i < NA; i++) obs[k++] = prev[i];
  for (int i = 0; i < 3; i++) obs[k++] = cmd[i];
  for (int i = 0; i < NG; i++) obs[k++] = gesture_target ? gesture_target[i] - POL_DEFAULT[POL_GES_J[i]] : 0.0f;

  // 정규화 → 층 넷
  for (int i = 0; i < POL_NOBS; i++) h0[i] = (obs[i] - POL_MEAN[i]) * POL_INV_STD[i];
  dense(POL_W0[0], POL_B0, POL_H0, POL_NOBS, h0, h1, true);
  dense(POL_W1[0], POL_B1, POL_H1, POL_H0, h1, h0, true);
  dense(POL_W2[0], POL_B2, POL_H2, POL_H1, h0, h1, true);
  dense(POL_W3[0], POL_B3, NA, POL_H2, h1, prev, false);  // 행동은 바로 prev에(다음 주기의 직전 행동)

  for (int i = 0; i < NA; i++) target_out[i] = POL_DEFAULT[POL_ACT_J[i]] + POL_ACTION_SCALE * prev[i];
}

}  // namespace fw2
