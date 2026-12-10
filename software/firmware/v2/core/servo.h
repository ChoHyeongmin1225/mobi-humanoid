// 서보 층 — 서보 20개를 관절 단위(rad, rad/s)로 다룬다. 통신은 서보 버스 층(scs.h — FEETECH 규약) 위에서.
// 관절마다의 번호 · 방향 · 영점 · 범위 · P/D 묶음은 생성 헤더 gen/servo_data.h(원본 software/firmware/v2/servos.yaml — 실물 확인 전).
// 관절 색인은 정책의 관절 열거(gen/policy_data.h enum Joint)와 같은 순서다. v1 core/servo.*의 구성을 옮겼다.
#pragma once
#include "../gen/servo_data.h"
#include "scs.h"

namespace fw2 {

// 관절 각 ↔ 서보 값(방향 · 영점 포함). 값은 반올림, 0~4095로 자르지 않는다
int32_t servo_rad_to_steps(int j, float q);
float servo_steps_to_rad(int j, int32_t steps);
float servo_speed_to_rad(int j, int32_t count);   // 현재 속도 눈금 → rad/s
float servo_clamp(int j, float q);                  // 관절 범위로 자른다

struct Servos {
  Scs& bus;
  uint32_t present = 0;     // 답하는 서보(비트 = 관절 색인) — 읽기 · 쓰기는 이 서보만
  uint32_t missing = 0;     // 답하지 않는 서보: 부팅 때 답하지 않았거나, 힘을 넣지 않은 동안 답이 끊겨 뺀 것(drop). probe로 다시 찾는다
  uint32_t gain_bad = 0;    // P · D를 쓰지 못한 서보
  uint32_t torque_on = 0;   // 지금 토크가 켜진 서보
  uint32_t fresh = 0;       // 마지막 read_state에서 값이 온 서보
  uint32_t fault = 0;       // 답의 ERR 바이트가 0이 아니었던 서보(지울 때까지 남는다)
  float pos[SRV_NJ];        // 관절 각(rad) — 값이 안 온 서보는 지난 값 그대로
  float vel[SRV_NJ];        // 관절 속도(rad/s)
  int32_t goal[SRV_NJ];     // 마지막으로 쓴 목표(서보 값)
  uint8_t err[SRV_NJ];      // 마지막 답의 ERR 바이트
  uint8_t volt_dv[SRV_NJ];  // 입력 전압(0.1 V) — 0이면 아직 못 읽음
  uint8_t temp_c[SRV_NJ];   // 온도(°C)
  uint8_t stale[SRV_NJ];    // read_state에서 잇달아 값이 안 온 횟수(255에서 멈춤)
  uint8_t health_next = 0;  // read_health_next가 다음에 읽을 관절
  uint8_t search_next = 0;  // 다시 찾기(probe)가 다음에 부를 관절

  explicit Servos(Scs& b) : bus(b) { clear(); }
  void clear();                                       // 값 · 표시를 모두 처음으로(부팅 전)
  // 부팅: 20개를 하나씩 부르고(ping), 답한 서보에 묶음의 P · D를 쓴다(RAM 50 · 51 — 켤 때마다). 토크는 켜지 않는다. → 답한 서보 수(빠진 것은 missing)
  int boot();
  // 빠진 서보 하나를 한 번만 부른다(다시 묻지 않는다 — 답이 없으면 기다림은 답 기다림 한 번). 답하면 '있음'으로 돌리고 부팅 때와 같게 P · D를 쓴다.
  // → SCS_OK · SCS_SERVO_ERROR(찾음 — ERR가 선 답도 '있음') 또는 오류(못 찾음). 토크는 건드리지 않는다
  int probe(int j);
  // 답이 끊긴 서보를 '없음'으로 돌린다: 읽기 · 쓰기 · 전압 읽기에서 빼고, 전압 · 온도 값은 지운다(지난 값을 배터리로 읽지 않게)
  void drop(uint32_t mask);
  int torque(uint32_t mask, bool on);                 // 한꺼번에 쓰기(40). 답한 서보만
  int read_state();                                   // 위치 + 속도 한꺼번에 읽기(56, 4바이트) → 답한 수. fresh · stale을 고친다
  int write_goal(const float* q, uint32_t mask);      // 목표 각(rad, 관절 순서)을 범위로 잘라 한꺼번에 쓰기(42..47 = 위치, 0, 0)
  int read_health(int j);                             // 한 서보의 전압 · 온도(62 · 63) + ERR 바이트
  int read_health_next();                             // 답한 서보를 하나씩 돌아가며 read_health → 읽은 관절(없으면 −1)
  float battery_v() const;                            // 서보가 잰 입력 전압의 가운데 값(V) — 읽은 것이 없으면 0

 private:
  void adopt(int j, uint8_t e);                       // 답한 서보를 '있음'으로 + 묶음의 P · D(boot · probe)
};

}  // namespace fw2
