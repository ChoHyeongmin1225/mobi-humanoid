// 이름값 모델의 정운동학과 속도(관절 각·각속도 → 링크 자리·속도, 무게중심) — 생성 헤더 gen/model_data.h의 표로 돈다.
// 몸통(base_link) 원점을 0에 두고 몸통 자세만 준다. 모든 관절은 링크 원점을 지나는 축 하나(생성기가 확인한다).
#pragma once
#include "../gen/model_data.h"
#include "vec.h"

namespace fw {

struct Kin {
  V3 p[KIN_NB];  // 링크 원점(몸통 원점 기준, 몸이 보는 쪽 좌표)
  M3 R[KIN_NB];  // 링크 자세
  V3 w[KIN_NB];  // 링크 각속도
  V3 v[KIN_NB];  // 링크 원점 속도(몸통 원점이 멈춰 있다고 놓고)
  V3 com, vcom;  // 전신 무게중심과 그 속도

  // q·qd: 관절 각(rad)·각속도(rad/s), 펌웨어 관절 순서(서보 ID − 1). Rroot: 몸통 자세, w_body: 몸통 각속도(몸통 좌표).
  void update(const float* q, const float* qd, const M3& Rroot, V3 w_body);
  V3 point(int body, V3 local) const { return p[body] + mul(R[body], local); }           // 링크에 붙은 점의 자리
  V3 point_vel(int body, V3 world) const { return v[body] + cross(w[body], world - p[body]); }  // 그 점의 속도
};

}  // namespace fw
