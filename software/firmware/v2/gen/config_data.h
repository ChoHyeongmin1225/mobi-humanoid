// 생성 파일 — 손으로 고치지 않는다. `python -m sim.v2.fw.gen`이 software/firmware/v2/config.yaml에서 다시 만든다(tests/test_v2_fw_robot.py가 대조).
#pragma once
#include <stdint.h>

#define CFG_CYCLE_HZ 50   // 제어 주기(Hz)
#define CFG_CYCLE_US 20000u   // 한 주기(µs)
#define CFG_DT 0.0199999996f   // 한 주기(s)
#define CFG_STATE_DIV 2   // STATE 프레임: 이만큼의 주기마다
#define CFG_HEALTH_DIV 5   // 전압 · 온도: 이만큼의 주기마다 서보 하나
#define CFG_SEARCH_DIV 5   // 빠진 서보 다시 찾기: 이만큼의 주기마다(힘을 넣지 않은 동안만)
#define CFG_SEARCH_BUDGET_US 10000u   // 다시 찾기 한 번에 쓰는 버스 시간의 한도
#define CFG_HEARTBEAT_TIMEOUT_US 500000u   // 살아 있음 끊김
#define CFG_WALK_TIMEOUT_US 500000u   // WALK 명령 끊김
#define CFG_CMD_VX_MIN (-0.300000012f)   // 걷기 명령 한계(m/s · rad/s)
#define CFG_CMD_VX_MAX 0.349999994f
#define CFG_CMD_VY_MIN (-0.200000003f)
#define CFG_CMD_VY_MAX 0.200000003f
#define CFG_CMD_WZ_MIN (-1.0f)
#define CFG_CMD_WZ_MAX 1.0f
#define CFG_LEG_P 5   // 서보 P: 다리(정책이 맡을 때)
#define CFG_ARM_P 16   // 서보 P: 팔과 목
#define CFG_MOVE_P 16   // 서보 P: 자세를 옮길 때의 다리(일어서기 · 앉기)
#define CFG_D 10   // 서보 D
#define CFG_BATT_WARN_V 6.80000019f   // 배터리(V)
#define CFG_BATT_WALK_MIN_V 6.4000001f
#define CFG_BATT_CUT_V 6.0f
#define CFG_BATT_HOLD_S 2.0f   // 이만큼 이어서 낮아야 한다(s)
#define CFG_TEMP_LIMIT_C 60   // 서보 온도(°C)
#define CFG_TEMP_CLEAR_C 55
#define CFG_FALL_TILT 0.87266463f   // 넘어짐: 몸통 기울기(rad = 50.0°)
#define CFG_FALL_HOLD_S 0.0599999987f   // 넘어짐: 이만큼 이어지면(s)
#define CFG_RISE_S 3.0f   // 자세 이동(s)
#define CFG_SIT_S 3.0f
#define CFG_SETTLE_S 0.600000024f
#define CFG_STOP_S 1.0f   // 걷다가 앉을 때 먼저 명령 0으로 서 있는 시간(s)
#define CFG_SIT_HIP_PITCH (-1.0f)   // 앉은 자세(rad)
#define CFG_SIT_KNEE 1.35000002f
#define CFG_SIT_ANKLE_PITCH (-0.550000012f)
#define CFG_BAL_KP 1.0f   // 자세 이동 · 앉기 동안의 발목 균형 되먹임(rad/rad)
#define CFG_BAL_KD 0.0500000007f   // rad/(rad/s)
#define CFG_BAL_MAX 0.300000012f   // 더하는 발목 각의 한도(rad)
#define CFG_GAZE_V 3.14159274f   // 시선 속도 상한(rad/s)
#define CFG_GAZE_A 25.1327419f   // 시선 가속도(rad/s²)
#define CFG_IMU_TAU 1.0f   // 자세 필터
#define CFG_IMU_GATE 0.25f
#define CFG_GYRO_ZERO_S 1.0f   // 켤 때 자이로 영점(s)
#define CFG_SIM_POLICY_MS 8.0f   // PC 시험에서만: 정책 계산 시간(ms)

namespace fw2 {

// IMU 보드 → 몸통 회전(행 우선)
static const float CFG_IMU_MOUNT[9] = {
  1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f
};

}  // namespace fw2
