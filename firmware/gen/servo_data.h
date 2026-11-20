// 생성 파일 — 손으로 고치지 않는다. `python -m sim.sil.gen`이 다시 만든다(tests/test_sil_gen.py가 대조).
#pragma once
#include <stdint.h>
// 서보 설정 표(조립 설명서 2장과 같은 원본 — cad.docs51.servo_rows). 방향이 반대인 서보는 Drive Mode 0번 비트를 켜 두므로
// 위치 값은 모든 관절이 2048 + 관절 각 ÷ 0.088°다(스스로 정한 것 124).
struct ServoRow {
  uint8_t id;
  uint16_t model;         // Model Number(0): 1060 XL430-W250, 1080 XC430-W240, 1020 XM430-W350
  uint8_t reverse;        // Drive Mode(10) 0번 비트
  uint8_t op_mode;        // Operating Mode(11): 3 위치, 5 전류 기반 위치
  int32_t min_pos, max_pos;   // Min/Max Position Limit(52/48)
  uint16_t pwm_limit;     // PWM Limit(36)
  uint16_t current_limit; // Current Limit(38) — 0이면 그 항목이 없는 서보
};
#define SERVO_BAUD 2000000u
#define SERVO_BAUD_CODE 4
#define SERVO_RETURN_DELAY 10
#define SERVO_TEMP_LIMIT 72
#define SERVO_POS_D 4000
#define SERVO_POS_I 0
#define SERVO_POS_P 640
static const ServoRow SERVO_TABLE[] = {
  {1, 1060, 0, 3, 1025, 3071, 885, 0},   // neck_pan (XL430-W250-T)
  {2, 1060, 0, 3, 1480, 2275, 885, 0},   // neck_tilt (XL430-W250-T)
  {3, 1060, 1, 3, 3, 2730, 885, 0},   // r_shoulder_pitch (XL430-W250-T)
  {4, 1060, 0, 3, 230, 2105, 885, 0},   // r_shoulder_roll (XL430-W250-T)
  {5, 1060, 1, 3, 1821, 3184, 885, 0},   // r_elbow (XL430-W250-T)
  {6, 1060, 0, 3, 3, 2730, 885, 0},   // l_shoulder_pitch (XL430-W250-T)
  {7, 1060, 0, 3, 1991, 3866, 885, 0},   // l_shoulder_roll (XL430-W250-T)
  {8, 1060, 1, 3, 912, 2275, 885, 0},   // l_elbow (XL430-W250-T)
  {9, 1060, 1, 3, 1707, 2389, 885, 0},   // r_hip_yaw (XL430-W250-T)
  {10, 1020, 1, 5, 1537, 2275, 885, 328},   // r_hip_roll (XM430-W350-T)
  {11, 1060, 1, 3, 1025, 2332, 885, 0},   // r_hip_pitch (XL430-W250-T)
  {12, 1080, 0, 3, 2048, 3218, 885, 0},   // r_knee (XC430-W240-T)
  {13, 1060, 0, 3, 1559, 2503, 885, 0},   // r_ankle_pitch (XL430-W250-T)
  {14, 1060, 1, 3, 1707, 2389, 885, 0},   // r_ankle_roll (XL430-W250-T)
  {15, 1060, 1, 3, 1707, 2389, 885, 0},   // l_hip_yaw (XL430-W250-T)
  {16, 1020, 1, 5, 1821, 2559, 885, 328},   // l_hip_roll (XM430-W350-T)
  {17, 1060, 0, 3, 1025, 2332, 885, 0},   // l_hip_pitch (XL430-W250-T)
  {18, 1080, 1, 3, 2048, 3218, 885, 0},   // l_knee (XC430-W240-T)
  {19, 1060, 1, 3, 1559, 2503, 885, 0},   // l_ankle_pitch (XL430-W250-T)
  {20, 1060, 1, 3, 1707, 2389, 885, 0},   // l_ankle_roll (XL430-W250-T)
};
