// 포획점 입력 추정기 — sim/walk/estimator.py(CapEstimator)를 그대로 옮긴 것. 정책 입력 '포획점에서 두 발까지'(4칸)를
// 서보 관절 각 + IMU(기울기·각속도·가속도계)만으로 낸다. 값의 뜻과 까닭은 파이썬 쪽 머리말.
#pragma once
#include "kin.h"

namespace fw {

struct CapEstimator {
  float dt = 0.02f;          // 부르는 주기(s)
  // 아래 값은 생성 헤더(EST_*)의 것으로 처음 채운다
  float om, sigma, sigma_v, tau;
  bool first = true;
  float q_prev[FW_NJ];
  float vi[2];               // IMU 자리의 속도(몸이 보는 쪽 기준)
  float v[2];                // 무게중심 속도
  float w_left = 0.5f;       // 디딘 발 가중(왼발) — 살펴보기용
  float foot_dz = 0.0f;      // 두 발바닥의 가장 낮은 점의 높이 차(왼 − 오른, m) — 두 발이 다 닿아 있는지 볼 때
  Kin kin;

  CapEstimator();
  void reset();
  // q: 관절 각(rad), roll·pitch: 몸통 기울기(rad), gyro: 몸통 각속도(rad/s, 몸통 좌표),
  // dv_imu: 지난 주기 동안 가속도계가 잰 IMU 자리의 수평 속도 변화 2칸(없으면 nullptr) → cap: 왼발 x·y, 오른발 x·y (m)
  void update(const float* q, float roll, float pitch, const float* gyro, const float* dv_imu, float* cap);
};

}  // namespace fw
