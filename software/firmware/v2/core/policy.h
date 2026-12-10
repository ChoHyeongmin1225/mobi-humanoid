// 걷기 정책 실행 — software/sim/v2/policy_net.py(Policy(weights="float16").step)와 같은 계산.
// 관측 69칸 → 정규화 → 512 · 256 · 128(ELU) → 행동 12칸(다리). 가중치는 생성 헤더 gen/policy_data.h —
// 가중치만 IEEE 반정밀도 비트(uint16_t)로 두고 곱할 때 float로 푼다. 나머지 계산은 모두 float32.
#pragma once
#include "../gen/policy_data.h"

namespace fw2 {

// 한 번 돌 때의 곱셈-덧셈 수(층의 가중치 수 — 정규화는 빼고)
int policy_macs();

// IEEE 반정밀도 비트 → float(정확한 변환: 비정규 수 · 무한대 · NaN 포함). ARM FPU에서는 VCVTB 한 명령, 그 밖에서는 비트 연산
float half_to_float(uint16_t h);

struct WalkPolicy {
  float prev[POL_NA];      // 직전 행동(다음 관측에 들어간다)
  float obs[POL_NOBS];     // 마지막 관측(정규화 전 — 살펴보기용)
  float h0[POL_HMAX];      // 층 사이 값(512칸 둘을 번갈아 쓴다)
  float h1[POL_HMAX];

  WalkPolicy() { reset(); }
  void reset();  // 직전 행동을 0으로(서기에서 다시 걷기 시작할 때)

  // 한 주기(50 Hz). gyro: 몸통 각속도(rad/s, 몸통 좌표), gravity: 몸통 좌표의 중력 방향(길이 1),
  // q · qd: 관절 각 · 속도(관절 순서 — enum Joint), cmd: 앞 m/s · 옆 m/s · 돌기 rad/s,
  // gesture_target: 팔 · 목이 받는 목표 각(rad, POL_GES_J 순서 — nullptr이면 서기 자세)
  // → target_out: 다리 관절의 목표 각(rad, POL_ACT_J 순서) = 서기 자세 + 배율 × 행동
  void step(const float gyro[3], const float gravity[3], const float q[NJ], const float qd[NJ], const float cmd[3],
            const float gesture_target[NG], float target_out[NA]);
};

}  // namespace fw2
