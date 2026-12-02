// 보행 정책(작은 MLP)과 그 앞뒤 — sim/walk/policy.py(Runner.obs·step)·policy_net.py와 같은 계산.
// 관측 73칸 → 128 × 3 ELU → 행동 15칸(다리 12 + 어깨 피치 2의 목표, 걸음 주기 1). 가중치는 생성 헤더 gen/policy_data.h.
#pragma once
#include "../gen/model_data.h"
#include "../gen/policy_data.h"
#include "vec.h"

namespace fw {

// 관측(정규화 전) → 행동. obs[POL_NOBS], act[POL_NACT].
void policy_act(const float* obs, float* act);

// 속도 명령에서 걸음 시간(한 걸음 s) — 사람 걸음의 속도–보폭 관계를 다리 길이로 줄인 것.
float step_time(float v);

struct WalkCtl {
  float a1[POL_NACT], a2[POL_NACT];  // 지난 행동, 그 앞 행동
  float goal[POL_NAJ];               // 지난 위치 목표(변화율 제한의 기준)
  float phase;                       // 걸음 위상 0~1(두 걸음에 한 바퀴)
  float T;                           // 지금 걸음 시간(s)
  float stop_left;                   // 멈춤 걸음의 남은 시간(s)
  float obs[POL_NOBS];               // 마지막 관측(살펴보기용)

  WalkCtl() { reset(); }
  void reset();
  // cmd: 속도 명령(vx m/s, vy m/s, wz rad/s), gyro: 몸통 각속도, grav: 몸통 좌표에서 본 아래 방향(단위 벡터),
  // q·qd: 관절 각·각속도(펌웨어 관절 순서), cap: 포획점에서 두 발까지 4칸(m)
  // → want[POL_NAJ]: 정책이 다루는 관절의 새 목표(rad, 변화율 제한·명령 범위까지). 아직 goal에 넣지 않는다.
  void compute(const float* cmd, const float* gyro, const float* grav, const float* q, const float* qd, const float* cap, float* want);
  // 자기 충돌 감시를 지난 뒤 부른다: accepted = 실제로 보낸 목표(감시가 버렸으면 지난 goal 그대로).
  void commit(const float* cmd, const float* accepted);
  // 관절 20개의 목표로 펼친다(정책이 다루지 않는 관절은 기본 자세).
  static void expand(const float* want, float* target);
};

}  // namespace fw
