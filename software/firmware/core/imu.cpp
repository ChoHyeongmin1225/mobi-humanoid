#include "imu.h"

namespace fw {

static V3 mount(const float* v) {   // 기판(STEP) 좌표 → 몸통 좌표
  return {IMU_MOUNT[0] * v[0] + IMU_MOUNT[1] * v[1] + IMU_MOUNT[2] * v[2], IMU_MOUNT[3] * v[0] + IMU_MOUNT[4] * v[1] + IMU_MOUNT[5] * v[2],
          IMU_MOUNT[6] * v[0] + IMU_MOUNT[7] * v[1] + IMU_MOUNT[8] * v[2]};
}
static V3 unit(V3 v) {
  const float n = sqrtf(dot(v, v));
  return n > 1e-9f ? (1.0f / n) * v : V3{0, 0, -1};
}

void ImuFilter::reset() {
  g = {0, 0, -1};
  w = {0, 0, 0};
  dv[0] = dv[1] = 0.0f;
  ready = false;
}

void ImuFilter::update(const float* gyro_board, const float* accel_board, float dt) {
  w = mount(gyro_board);
  const V3 f = mount(accel_board);   // 가만히 있으면 위쪽으로 +9.81
  fmag = sqrtf(dot(f, f));
  if (!ready) {
    if (fmag > 1.0f) {
      g = unit(-1.0f * f);
      ready = true;
    }
    return;
  }
  g = unit(g + dt * cross(g, w));    // 몸통이 돌면 몸통에서 본 중력 방향은 반대로 돈다: dg/dt = g × ω
  if (fabsf(fmag - 9.81f) < CFG_IMU_ACCEL_GATE * 9.81f) g = unit(g + (dt / CFG_IMU_ATT_TAU) * (unit(-1.0f * f) - g));
  // 수평 속도 변화: 가속도계 값을 지금 기울기로 세우고 중력을 뺀다
  const V3 a = mul(rot_rp(roll(), pitch()), f);
  dv[0] += a.x * dt;
  dv[1] += a.y * dt;
}

}  // namespace fw
