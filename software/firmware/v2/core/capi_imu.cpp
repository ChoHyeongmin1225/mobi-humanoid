#ifndef ARDUINO   // 보드 빌드에는 넣지 않는다
// PC 시험용 C 인터페이스(IMU만) — 파이썬(ctypes)이 불러 CPU 물리(sim.v2.cpu_walk.Plant.imu_raw)의 값으로 시험한다.
#include "imu.h"

using namespace fw2;

static Imu g_imu;

extern "C" {

int fw2_imu_blob_size() { return IMU_BLOB_SIZE; }
void fw2_imu_init() { g_imu.init(); }
void fw2_imu_reset() { g_imu.reset(); }
int fw2_imu_set_mount(const float* m) { return g_imu.set_mount(m) ? 1 : 0; }
void fw2_imu_set_filter(float tau, float gate) {
  g_imu.tau = tau;
  g_imu.gate = gate;
}

// 한 주기. 보드 좌표의 자이로(rad/s) · 가속도계(m/s²)
void fw2_imu_update(const float* gyro, const float* accel, float dt) { g_imu.update(gyro, accel, dt); }

// w[3] · g[3](몸통 좌표), 나머지: [롤, 피치, 기운 각, 가속도계 크기, 준비됨]
void fw2_imu_out(float* w, float* g, float* extra) {
  for (int i = 0; i < 3; i++) {
    w[i] = g_imu.w[i];
    g[i] = g_imu.g[i];
  }
  extra[0] = g_imu.roll();
  extra[1] = g_imu.pitch();
  extra[2] = g_imu.tilt();
  extra[3] = g_imu.fmag;
  extra[4] = g_imu.ready ? 1.0f : 0.0f;
}

void fw2_imu_zero_begin() { g_imu.zero_begin(); }
int fw2_imu_zero_gyro() { return g_imu.zero_gyro(); }
int fw2_imu_zero_tilt() { return g_imu.zero_tilt(); }
void fw2_imu_clear_zero() { g_imu.clear_zero(); }

// [자이로 영점 3, 롤 보정, 피치 보정, 표시]
void fw2_imu_zero_values(float* out) {
  for (int i = 0; i < 3; i++) out[i] = g_imu.bias[i];
  out[3] = g_imu.roll0;
  out[4] = g_imu.pitch0;
  out[5] = (float)g_imu.have;
}

int fw2_imu_save(uint8_t* p, int n) { return g_imu.save(p, n); }
int fw2_imu_load(const uint8_t* p, int n) { return g_imu.load(p, n) ? 1 : 0; }

}  // extern "C"
#endif
