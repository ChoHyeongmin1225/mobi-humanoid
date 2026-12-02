#include "policy.h"

namespace fw {

static void dense(const float* W, const float* b, int n_out, int n_in, const float* x, float* y, bool elu) {
  for (int i = 0; i < n_out; i++) {
    const float* w = W + (size_t)i * n_in;
    float s = b[i];
    for (int j = 0; j < n_in; j++) s += w[j] * x[j];
    y[i] = (elu && s < 0.0f) ? expm1f(s) : s;
  }
}

void policy_act(const float* obs, float* act) {
  float h0[POL_NOBS], h1[POL_HID], h2[POL_HID];
  for (int i = 0; i < POL_NOBS; i++) h0[i] = (obs[i] - POL_MEAN[i]) * POL_INV_STD[i];
  dense(POL_W0, POL_B0, POL_HID, POL_NOBS, h0, h1, true);
  dense(POL_W1, POL_B1, POL_HID, POL_HID, h1, h2, true);
  dense(POL_W2, POL_B2, POL_HID, POL_HID, h2, h1, true);
  dense(POL_W3, POL_B3, POL_NACT, POL_HID, h1, act, false);
}

float step_time(float v) {
  const float vv = v > 0.02f ? v : 0.02f;
  const float s = 0.5f * POL_HUMAN_A * powf(vv * vv / (9.81f * POL_LEG_M), POL_HUMAN_B) * POL_LEG_M;
  return clampf(s / vv, 0.2f, 0.6f);
}

void WalkCtl::reset() {
  for (int i = 0; i < POL_NACT; i++) a1[i] = a2[i] = 0.0f;
  for (int i = 0; i < POL_NAJ; i++) goal[i] = POL_DEFAULT[POL_AJ[i]];
  phase = 0.0f;
  stop_left = 0.0f;
  T = step_time(0.0f);
}

void WalkCtl::compute(const float* cmd, const float* gyro, const float* grav, const float* q, const float* qd, const float* cap, float* want) {
  int k = 0;
  for (int i = 0; i < 3; i++) obs[k++] = gyro[i];
  for (int i = 0; i < 3; i++) obs[k++] = grav[i];
  for (int i = 0; i < POL_NPJ; i++) obs[k++] = q[POL_PJ[i]] - POL_DEFAULT[POL_PJ[i]];
  for (int i = 0; i < POL_NPJ; i++) obs[k++] = 0.1f * qd[POL_PJ[i]];
  for (int i = 0; i < POL_NACT; i++) obs[k++] = a1[i];
  for (int i = 0; i < POL_NACT; i++) obs[k++] = a2[i];
  for (int i = 0; i < 3; i++) obs[k++] = cmd[i];
  const float p = 6.28318530718f * phase;
  obs[k++] = sinf(p);
  obs[k++] = cosf(p);
  for (int i = 0; i < 4; i++) obs[k++] = 10.0f * cap[i];
  float act[POL_NACT];
  policy_act(obs, act);
  for (int i = 0; i < POL_NAJ; i++) {
    const int j = POL_AJ[i];
    float w = POL_DEFAULT[j] + POL_ACTION_SCALE * act[i];
    w = clampf(w, goal[i] - POL_DMAX, goal[i] + POL_DMAX);   // 변화율 제한
    want[i] = clampf(w, JOINT_LO[j], JOINT_HI[j]);            // 명령 범위
  }
  for (int i = 0; i < POL_NACT; i++) {
    a2[i] = a1[i];
    a1[i] = act[i];
  }
}

void WalkCtl::commit(const float* cmd, const float* accepted) {
  for (int i = 0; i < POL_NAJ; i++) goal[i] = accepted[i];
  const float gs = sqrtf(cmd[0] * cmd[0] + cmd[1] * cmd[1]) + POL_WZ_ARM * fabsf(cmd[2]);  // 걸음 박자에 쓰는 속도
  bool stepping = gs > POL_STAND_CMD;
  if (POL_STOP_S > 0.0f) {   // 멈춤 걸음: 서기 명령이 온 뒤에도 이만큼은 걸음 박자를 이어 간다(제자리에서 발을 모은다)
    stop_left = stepping ? POL_STOP_S : (stop_left > POL_DT ? stop_left - POL_DT : 0.0f);
    stepping = stepping || stop_left > 0.0f;
  }
  if (stepping) {
    const float ps = 1.0f + POL_PERIOD_RANGE * tanhf(a1[POL_NAJ]);
    T = step_time(gs) * ps;
    phase += POL_DT / (2.0f * T);
    phase -= floorf(phase);
  }
}

void WalkCtl::expand(const float* want, float* target) {
  for (int j = 0; j < FW_NJ; j++) target[j] = POL_DEFAULT[j];
  for (int i = 0; i < POL_NAJ; i++) target[POL_AJ[i]] = want[i];
}

}  // namespace fw
