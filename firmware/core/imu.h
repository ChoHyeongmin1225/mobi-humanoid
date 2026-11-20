// IMU 처리: 기판 좌표의 각속도·가속도계 값을 몸통 좌표로 돌리고(장착 행렬 IMU_MOUNT — CAD의 기판 자리), 기울기(중력 방향)를 고르고,
// 추정기가 쓸 수평 속도 변화를 쌓는다. 기울기는 자이로 적분을 가속도계가 가리키는 아래 방향으로 천천히 당기는 필터(시간 CFG_IMU_ATT_TAU).
#pragma once
#include "../gen/config_data.h"
#include "../gen/model_data.h"
#include "vec.h"

namespace fw {

struct ImuFilter {
  V3 g = {0, 0, -1};      // 몸통 좌표에서 본 아래 방향(단위 벡터). 위 방향 = −g
  V3 w = {0, 0, 0};       // 몸통 각속도(rad/s)
  float dv[2] = {0, 0};   // take_dv 뒤로 쌓인 수평 속도 변화(m/s, 몸이 보는 쪽 기준)
  float fmag = 9.81f;     // 가속도계 값의 크기(m/s²)
  bool ready = false;

  void reset();
  void update(const float* gyro_board, const float* accel_board, float dt);
  float roll() const { return atan2f(-g.y, -g.z); }
  float pitch() const { return asinf(clampf(g.x, -1.0f, 1.0f)); }
  float cos_tilt() const { return -g.z; }   // 몸통 위 방향과 세계 위 방향 사이 각의 코사인
  void take_dv(float* out) {
    out[0] = dv[0]; out[1] = dv[1];
    dv[0] = dv[1] = 0.0f;
  }
};

}  // namespace fw
