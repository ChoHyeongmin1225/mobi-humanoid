// 생성 파일 — 손으로 고치지 않는다. `python -m sim.sil.gen`이 다시 만든다(tests/test_sil_gen.py가 대조).
#pragma once
#include <stdint.h>
// 주기·시간(firmware/config.yaml)
#define CFG_CYCLE_US 10000u
#define CFG_POLICY_DIV 2
#define CFG_STATE_DIV 5
#define CFG_HEALTH_DIV 5
#define CFG_HEARTBEAT_TIMEOUT_US 500000u
#define CFG_WALK_TIMEOUT_US 500000u
#define CFG_BATT_WARN_MV 10200
#define CFG_BATT_CUT_MV 10000
#define CFG_BATT_HOLD_US 2000000u
#define CFG_TEMP_LIMIT_C 60
#define CFG_TEMP_CLEAR_C 55
#define CFG_BUTTON_IGNORE_US 2000000u
#define CFG_OFF_RETRY_US 500000u
#define CFG_IMU_ATT_TAU 1.0f
#define CFG_IMU_ACCEL_GATE 0.25f
#define CFG_SIT_S 3.0f
#define CFG_RISE_S 3.0f
#define CFG_WALK_TO_STAND_S 0.600000024f
#define CFG_STOP_SPEED 0.0500000007f
#define CFG_WALK_SETTLE_S 0.400000006f
#define CFG_MON_EVENT_GAP_US 500000u
// 넘어짐 반사의 나머지 값(params safety.fall.lift_inhibit·after_reflex — 단계 4-1에서 정함)
#define CFG_FALL_RATE_MIN 1.5f
#define CFG_FALL_RATE_N 50
#define CFG_LIFT_UPRIGHT_COS 0.866025388f
#define CFG_LIFT_UPRIGHT_S 0.5f
#define CFG_FALL_LEAN_MIN 0.0872664601f          // 몸짓으로 몸통을 이만큼 넘게 숙이고 있으면 각속도 조건 없이 건다
#define CFG_RELAX_REST_RATE 0.5f
#define CFG_RELAX_REST_S 0.300000012f
#define CFG_RELAX_MIN_US 500000u
#define CFG_RELAX_MAX_US 2500000u
#define PIN_POWER_OFF 50
#define PIN_BUTTON_SENSE 51
#define PIN_PHONE_SWITCH 52

// 관절 색인(서보 ID − 1)
#define J_NECK_PAN 0
#define J_NECK_TILT 1
#define J_R_SHOULDER_PITCH 2
#define J_R_SHOULDER_ROLL 3
#define J_R_ELBOW 4
#define J_L_SHOULDER_PITCH 5
#define J_L_SHOULDER_ROLL 6
#define J_L_ELBOW 7
#define J_R_HIP_YAW 8
#define J_R_HIP_ROLL 9
#define J_R_HIP_PITCH 10
#define J_R_KNEE 11
#define J_R_ANKLE_PITCH 12
#define J_R_ANKLE_ROLL 13
#define J_L_HIP_YAW 14
#define J_L_HIP_ROLL 15
#define J_L_HIP_PITCH 16
#define J_L_KNEE 17
#define J_L_ANKLE_PITCH 18
#define J_L_ANKLE_ROLL 19

// 넘어짐(params safety.fall): 몸통이 판정 각을 넘으면 정책 정지·몸 관절 Goal PWM, 목 반사는 그보다 먼저. 반사 자세는 앞·뒤·옆 순서
#define CFG_FALL_DETECT_COS 0.642787635f     // cos 50°
#define CFG_FALL_REFLEX_COS 0.707106769f     // cos 45°
#define CFG_FALL_BODY_PWM 100
#define CFG_PWM_FULL 885
#define CFG_FALL_CENTER 0.0872664601f
#define CFG_PAN_LIMIT 1.57079637f
// 팬 규칙: 0 = 적힌 값, 1 = 지금 돌린 쪽 끝(정면 근처면 잰 팬의 부호 쪽, 0이면 왼쪽), 2 = 위로 가는 옆
static const uint8_t REFLEX_PAN_RULE[3] = {
  1, 0, 2
};
static const float REFLEX_PAN[3] = {
  0.0f, 0.0f, 0.0f
};
static const float REFLEX_TILT[3] = {
  -0.87266463f, 0.34906584f, 0.0f
};

// 시선(params neck.gaze): 사다리꼴 속도 한계
#define CFG_GAZE_V 3.14159274f
#define CFG_GAZE_A 52.3598785f

// 자세(rad): 서기(= 정책의 기본 자세), 앉기(= 끄기 자세 params safety.shutdown_pose)
static const float POSE_STAND[20] = {
  0.0f, 0.0f, 0.0f, -0.17453292f, 0.0f, 0.0f, 0.17453292f, 0.0f,
  0.0f, 0.0f, -0.17453292f, 0.34906584f, -0.191986218f, 0.0f, 0.0f, 0.0f,
  -0.17453292f, 0.34906584f, -0.191986218f, 0.0f
};
static const float POSE_SIT[20] = {
  0.0f, 0.0f, 0.0f, -0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
  0.0f, 0.0f, -0.69813168f, 1.30899692f, -0.610865235f, 0.0f, 0.0f, 0.0f,
  -0.69813168f, 1.30899692f, -0.610865235f, 0.0f
};

// 끄기 동작의 자세 열쇠(params safety.shutdown_motion): 앉은 자세 다음에 차례로
#define SHUT_N 9
#define SHUT_INHIBIT_FROM 0
#define CFG_SHUT_SETTLE_S 0.5f
#define CFG_SHUT_FB_MAX 0.0698131695f          // 끄기 동작 동안 IMU 발목 보정의 한도(rad, 0 = 없음)
static const float SHUT_Q[SHUT_N][20] = {
  0.0f, 0.34906584f, 1.04719758f, -0.17453292f, 0.0f, 1.04719758f, 0.17453292f, -0.0f,
  0.0f, 0.0f, -0.69813168f, 1.30899692f, -0.610865235f, 0.0f, 0.0f, 0.0f,
  -0.69813168f, 1.30899692f, -0.610865235f, 0.0f, 0.0f, 0.34906584f, 1.04719758f, -0.17453292f,
  0.0f, 1.04719758f, 0.17453292f, -0.0f, 0.0f, 0.0f, -1.20427716f, 1.79768908f,
  -0.593411922f, 0.0f, 0.0f, 0.0f, -1.20427716f, 1.79768908f, -0.593411922f, 0.0f,
  0.0f, 0.34906584f, 1.04719758f, -0.17453292f, 0.0f, 1.04719758f, 0.17453292f, -0.0f,
  0.0f, 0.0f, -1.20427716f, 1.79768908f, -0.436332315f, 0.0f, 0.0f, 0.0f,
  -1.20427716f, 1.79768908f, -0.436332315f, 0.0f, 0.0f, 0.34906584f, 1.04719758f, -0.17453292f,
  0.0f, 1.04719758f, 0.17453292f, -0.0f, 0.0f, 0.0f, -1.20427716f, 1.79768908f,
  -0.261799395f, 0.0f, 0.0f, 0.0f, -1.20427716f, 1.79768908f, -0.261799395f, 0.0f,
  0.0f, 0.34906584f, 1.04719758f, -0.17453292f, 0.0f, 1.04719758f, 0.17453292f, -0.0f,
  0.0f, 0.0f, -0.52359879f, 1.04719758f, -0.17453292f, 0.0f, 0.0f, 0.0f,
  -0.52359879f, 1.04719758f, -0.17453292f, 0.0f, 0.0f, 0.34906584f, 1.04719758f, -0.610865235f,
  0.0f, 1.04719758f, 0.610865235f, -0.0f, 0.0f, 0.0f, -0.488692194f, 0.0f,
  0.0f, 0.0f, 0.0f, 0.0f, -0.488692194f, 0.0f, 0.0f, 0.0f,
  0.0f, 0.34906584f, 1.04719758f, -1.22173047f, 0.0f, 1.04719758f, 1.22173047f, -0.0f,
  0.0f, 0.0f, -0.17453292f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
  -0.17453292f, 0.0f, 0.0f, 0.0f, 0.0f, 0.34906584f, 0.69813168f, -1.39626336f,
  0.0f, 0.69813168f, 1.39626336f, -0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
  0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
  0.0f, 0.34906584f, 0.0f, -0.17453292f, 0.0f, 0.0f, 0.17453292f, -0.0f,
  0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
  0.0f, 0.0f, 0.0f, 0.0f
};
static const float SHUT_T[SHUT_N] = {
  1.0f, 2.0f, 1.5f, 1.5f, 3.0f, 2.0f, 2.5f, 1.5f,
  1.5f
};
static const uint8_t SHUT_FB[SHUT_N] = {
  1, 1, 0, 0, 0, 0, 0, 0, 0
};

// 서기 제어(sim/stage3/scenarios.py): IMU 발목 보정 이득, 앞뒤 무게중심 추정(params stage3.com_x_est)
#define CFG_IMU_KP 0.300000012f
#define CFG_IMU_KD 0.100000001f
#define CFG_IMU_HIP_KD 0.0f
#define CFG_CX_ENABLED 1
#define CFG_CX_KI 0.300000012f
#define CFG_CX_TAU 1.0f
#define CFG_CX_MAX 0.00800000038f
#define CFG_CX_TARGET 0.0f
#define CFG_CX_EVENT_S 3.0f
#define CFG_CX_MG 26.0969639f
#define CFG_CX_KP 6.28508091f              // 발목 피치 서보의 위치 이득(N·m/rad) — 하중 = 이득 × (목표 − 엔코더)
// 계획 무게중심을 앞으로 1 m 옮길 때의 관절 각 변화(rad/m), 이름값 로봇이 서 있을 때의 발목 피치 하중(목표 − 엔코더, rad: 왼·오른)
static const float CX_DQX[20] = {
  0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
  0.0f, 0.0f, 10.4384661f, -2.0579803f, -8.38048553f, 0.0f, 0.0f, 0.0f,
  10.4384661f, -2.0579803f, -8.38048553f, 0.0f
};
static const float CX_FF[2] = {
  0.00635633804f, 0.00644544931f
};
