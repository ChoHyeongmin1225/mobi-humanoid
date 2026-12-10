// 생성 파일 — 손으로 고치지 않는다. `python -m sim.v2.fw.gen_servo`가 software/firmware/v2/servos.yaml에서 다시 만든다(tests/test_v2_fw_servo.py가 대조).
// 서보: FEETECH HD-1910-C001 — 실물 확인 전(verified: false)
#pragma once
#include <stdint.h>

#define SRV_NJ 20                  // 관절 수 = 정책의 관절 열거(gen/policy_data.h enum Joint)와 같은 순서
#define SRV_CENTRE 2048           // 관절 0의 서보 값(가운데 맞추기의 목표)
#define SRV_STEPS_PER_REV 4096
#define SRV_RAD_PER_STEP 0.00153398083f
#define SRV_SPEED_STEPS_PER_COUNT 50   // 현재 속도 1눈금 = 이만큼의 걸음/s
// 서보가 세는 방향의 가정(servos.yaml ccw_positive): 1 = 값이 느는 쪽이 출력축 +z(혼 쪽에서 보아 반시계). 확인 전 —
// 반대면 yaml에서 이 값 하나를 바꾸고 다시 만든다. 아래 표의 sign은 이 가정을 이미 곱한 값이다
#define SRV_CCW_POSITIVE 1

namespace fw2 {

// 위치 제어 묶음: 서보 안의 P · D(레지스터 50 · 51)
struct ServoGroup {
  uint8_t kp, kd;
};
#define SRV_NGROUPS 2
static const ServoGroup SRV_GROUPS[SRV_NGROUPS] = {
  {5, 10},   // 0 leg
  {16, 10},   // 1 arm_neck
};

// 관절마다: 서보 값 = SRV_CENTRE + offset + sign × 관절 각 ÷ SRV_RAD_PER_STEP. 목표 각은 [lo, hi](rad)로 자른다
struct ServoRow {
  uint8_t id;
  int8_t sign;     // dir × 가정(+1 / −1)
  int16_t offset;  // 걸음
  float lo, hi;    // rad
  uint8_t group;   // SRV_GROUPS 색인
};
static const ServoRow SRV_TABLE[SRV_NJ] = {
  {15, -1, 0, -0.663225114f, 0.663225114f, 0},   // 0 l_hip_yaw (축 z, 혼 자식 쪽, -38~38°)
  {16, 1, 0, -0.401425719f, 0.663225114f, 0},   // 1 l_hip_roll (축 x, 혼 부모 쪽, -23~38°)
  {17, 1, 0, -1.62315619f, 0.75049156f, 0},   // 2 l_hip_pitch (축 y, 혼 자식 쪽, -93~43°)
  {18, -1, 0, 0.0f, 1.40499008f, 0},   // 3 l_knee (축 y, 혼 부모 쪽, 0~80.5°)
  {19, -1, 0, -0.837758064f, 0.401425719f, 0},   // 4 l_ankle_pitch (축 y, 혼 부모 쪽, -48~23°)
  {20, -1, 0, -0.575958669f, 0.575958669f, 0},   // 5 l_ankle_roll (축 x, 혼 자식 쪽, -33~33°)
  {6, 1, 0, -2.49582076f, 1.53588974f, 1},   // 6 l_shoulder_pitch (축 y, 혼 자식 쪽, -143~88°)
  {7, -1, 0, 0.0f, 2.05948853f, 1},   // 7 l_shoulder_roll (축 x, 혼 부모 쪽, 0~118°)
  {8, 1, 0, -1.75405586f, 0.052359879f, 1},   // 8 l_elbow (축 y, 혼 자식 쪽, -100.5~3°)
  {9, -1, 0, -0.663225114f, 0.663225114f, 0},   // 9 r_hip_yaw (축 z, 혼 자식 쪽, -38~38°)
  {10, 1, 0, -0.663225114f, 0.401425719f, 0},   // 10 r_hip_roll (축 x, 혼 부모 쪽, -38~23°)
  {11, -1, 0, -1.62315619f, 0.75049156f, 0},   // 11 r_hip_pitch (축 y, 혼 자식 쪽, -93~43°)
  {12, 1, 0, 0.0f, 1.40499008f, 0},   // 12 r_knee (축 y, 혼 부모 쪽, 0~80.5°)
  {13, 1, 0, -0.837758064f, 0.401425719f, 0},   // 13 r_ankle_pitch (축 y, 혼 부모 쪽, -48~23°)
  {14, -1, 0, -0.575958669f, 0.575958669f, 0},   // 14 r_ankle_roll (축 x, 혼 자식 쪽, -33~33°)
  {3, -1, 0, -2.49582076f, 1.53588974f, 1},   // 15 r_shoulder_pitch (축 y, 혼 자식 쪽, -143~88°)
  {4, -1, 0, -2.05948853f, 0.0f, 1},   // 16 r_shoulder_roll (축 x, 혼 부모 쪽, -118~0°)
  {5, -1, 0, -1.75405586f, 0.052359879f, 1},   // 17 r_elbow (축 y, 혼 자식 쪽, -100.5~3°)
  {1, 1, 0, -1.53588974f, 1.53588974f, 1},   // 18 neck_pan (축 z, 혼 자식 쪽, -88~88°)
  {2, 1, 0, -0.837758064f, 0.314159274f, 1},   // 19 neck_tilt (축 y, 혼 자식 쪽, -48~18°)
};

}  // namespace fw2
