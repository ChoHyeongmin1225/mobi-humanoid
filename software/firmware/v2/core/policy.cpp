#include "policy.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

namespace fw2 {

// ARM FPU(Cortex-M4 · M7 · M33의 FPv4/FPv5)는 반정밀도 → 단정밀도 변환 명령(VCVTB)을 가진다. 컴파일러 옵션(-mfp16-format)과 상관없이 쓰려고 인라인 어셈블리로
#if defined(__arm__) && defined(__ARM_FP) && (__ARM_FP & 4) && defined(__ARM_ARCH_ISA_THUMB)
#define FW2_HALF_HW 1
#endif

static inline float h2f(uint16_t h) {
#ifdef FW2_HALF_HW
  const uint32_t u = h;
  float in, out;
  memcpy(&in, &u, sizeof(in));                         // 비트 그대로 S 레지스터로
  __asm__("vcvtb.f32.f16 %0, %1" : "=t"(out) : "t"(in));
  return out;
#else
  const uint32_t sign = (uint32_t)(h & 0x8000u) << 16;
  uint32_t e = (h >> 10) & 0x1Fu, m = h & 0x3FFu, u;
  if (e == 0x1Fu) {
    u = sign | 0x7F800000u | (m << 13);                // 무한대 · NaN
  } else if (e) {
    u = sign | ((e + 112u) << 23) | (m << 13);         // 정규 수: 지수 치우침 15 → 127
  } else if (m) {
    e = 113u;                                          // 비정규 수: 정규화한다
    while (!(m & 0x400u)) {
      m <<= 1;
      e--;
    }
    u = sign | (e << 23) | ((m & 0x3FFu) << 13);
  } else {
    u = sign;                                          // ±0
  }
  float f;
  memcpy(&f, &u, sizeof(f));
  return f;
#endif
}

float half_to_float(uint16_t h) { return h2f(h); }

// y = W x + b, W는 [n_out][n_in] 행 우선(반정밀도 비트). elu면 음수 쪽에 expm1.
// 합은 누적기 넷으로 나눠 더한다(j mod 4) — 곱셈-덧셈이 앞의 결과를 기다리지 않아 FPU가 쉬지 않는다. 더하는 순서만 달라진다
// (float32 반올림 차 — 기준과의 차는 tests/test_v2_fw_policy.py가 본다)
static void dense(const uint16_t* W, const float* b, int n_out, int n_in, const float* x, float* y, bool elu) {
  for (int i = 0; i < n_out; i++) {
    const uint16_t* w = W + (size_t)i * n_in;
    float s0 = b[i], s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
    int j = 0;
    for (; j + 4 <= n_in; j += 4) {
      s0 += h2f(w[j]) * x[j];
      s1 += h2f(w[j + 1]) * x[j + 1];
      s2 += h2f(w[j + 2]) * x[j + 2];
      s3 += h2f(w[j + 3]) * x[j + 3];
    }
    for (; j < n_in; j++) s0 += h2f(w[j]) * x[j];
    const float s = (s0 + s1) + (s2 + s3);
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
