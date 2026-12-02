// 서보 층 — 관절 단위(rad, rad/s)로 서보 20개를 다룬다. 통신은 드라이버 하나로 감싼다: 지금은 DYNAMIXEL X(Protocol 2.0),
// 공개판의 Feetech STS는 같은 함수 구성으로 붙인다(bench/servo_bus.py의 두 드라이버 기준 — SPEC 11장 4-1).
// 서보마다의 설정(ID·모델·방향·운전 모드·위치 한계·PWM 한계·전류 제한)은 생성 헤더 gen/servo_data.h(조립 설명서 2장의 표와 같은 원본).
#pragma once
#include "../gen/model_data.h"
#include "../gen/servo_data.h"
#include "dxl2.h"
#include "vec.h"

namespace fw {

// X 시리즈 제어 표(XL430·XC430·XM430 공통 주소)
enum : uint16_t {
  X_MODEL = 0, X_ID = 7, X_BAUD = 8, X_RETURN_DELAY = 9, X_DRIVE_MODE = 10, X_OP_MODE = 11, X_TEMP_LIMIT = 31, X_PWM_LIMIT = 36, X_CURRENT_LIMIT = 38,
  X_MAX_POS = 48, X_MIN_POS = 52, X_TORQUE = 64, X_HW_ERROR = 70, X_POS_D = 80, X_POS_I = 82, X_POS_P = 84, X_GOAL_PWM = 100, X_GOAL_CURRENT = 102,
  X_PROF_ACC = 108, X_PROF_VEL = 112, X_GOAL_POS = 116, X_PRESENT_VEL = 128, X_PRESENT_POS = 132, X_PRESENT_VOLT = 144, X_PRESENT_TEMP = 146
};

static const float TICK_RAD = 6.28318530718f / 4096.0f;   // 위치 1칸(0.088°)
static const float VEL_UNIT = 0.229f * 6.28318530718f / 60.0f;  // 속도 1칸(0.229 rpm → rad/s)

inline int32_t rad_to_tick(float q) { return (int32_t)lroundf(2048.0f + q / TICK_RAD); }
inline float tick_to_rad(int32_t t) { return (float)(t - 2048) * TICK_RAD; }

struct Servos {
  Dxl2& bus;
  uint32_t present = 0;      // 부팅 때 답한 서보(비트 = 관절 색인)
  uint32_t config_bad = 0;   // EEPROM이 표와 다른 서보 — 토크를 켜지 않는다(SPEC 6장)
  uint32_t fault = 0;        // 하드웨어 오류를 알린 서보
  uint32_t torque_on = 0;    // 지금 토크가 켜진 서보
  uint32_t fresh = 0;        // 마지막 read_state에서 값이 온 서보
  float pos[FW_NJ], vel[FW_NJ];
  uint8_t temp_c[FW_NJ];
  uint16_t volt_mv[FW_NJ];
  uint8_t hw_err[FW_NJ];
  uint8_t bad_item[FW_NJ];   // config_bad인 서보에서 처음 어긋난 항목의 주소(보고용)

  explicit Servos(Dxl2& b);
  // 부팅: 20개를 부르고(ping) 모델·EEPROM을 표와 대조하고, 위치 이득(RAM)을 쓴다. 토크는 켜지 않는다. → 문제 없는 서보 수
  int boot();
  int torque(uint32_t mask, bool on);           // config_bad·fault인 서보는 켜지 않는다
  int read_state();                             // 현재 속도·위치 한꺼번에(Sync Read 128, 8바이트)
  int write_goal(const float* q, uint32_t mask);   // 목표 위치 한꺼번에(Sync Write 116) — 표의 위치 한계로 자른다
  int write_pwm(uint32_t mask, uint16_t pwm);   // Goal PWM(0~885) — 넘어진 뒤 몸 관절 100, 보통 885
  int write_profile(uint32_t mask, uint32_t vel, uint32_t acc);   // Profile Velocity·Acceleration(0 = 서보 최대)
  int read_health(int j);                       // 한 서보의 전압·온도(1 Hz로 돌아가며), 알림 비트가 서 있으면 하드웨어 오류도
  float battery_v() const;                      // 서보가 잰 입력 전압의 가운데 값(V) — 아직 읽은 것이 없으면 0
};

}  // namespace fw
