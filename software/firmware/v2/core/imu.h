// IMU 처리: 구동 보드의 6축 IMU(QMI8658A) 값 → 걷기 정책이 보는 몸통 좌표(x 앞 · y 왼쪽 · z 위)의 각속도와 중력 방향.
//   몸통 = 기울기 보정 C · 달린 방향 M · (보드 값 − 자이로 영점)
// - M(보드 → 몸통, 회전 행렬): **아직 모른다.** IMU 칩이 보드 위에 어느 방향으로 붙었는지, 보드가 몸통 안에 어느 방향으로 놓이는지
//   확인하지 않았다(칩 자료 · 보드 사진 · CAD의 보드 자리에서 정한다). 그때까지 단위 행렬 — set_mount로 바꾼다.
// - 자이로 영점: 켤 때 가만히 둔 동안의 평균. 움직이면 거절한다.
// - 기울기 보정 C: 조립 뒤 한 번, 똑바로 세워 가만히 둔 동안 중력이 (0, 0, −1)로 읽히게 하는 작은 롤 · 피치.
//   M을 바꾸면 이 값은 다시 잡는다(M 위에서 잰 값이다).
// - 영점 둘은 작은 묶음(판 번호 · 검사합)으로 꺼내 hal.store_write로 남기고, 켤 때 load로 되살린다.
// - 자세 필터: v1(software/firmware/core/imu.cpp)과 같다 — 자이로 적분을 가속도계가 가리키는 아래 방향으로 천천히 당긴다
//   (시간 상수 tau, 가속도계 크기가 1 g에서 gate 비율 넘게 벗어나면 그 주기는 당기지 않는다 — v1 config.yaml imu.att_tau_s · accel_gate).
#pragma once
#include <stdint.h>

#include "vec.h"

namespace fw2 {

const float IMU_G = 9.81f;                 // 1 g(m/s²)
const float IMU_ATT_TAU_S = 1.0f;          // 자세 필터 시간 상수(v1 그대로)
const float IMU_ACCEL_GATE = 0.25f;        // 가속도계로 당기는 조건: | |a| − 1 g | < 이 비율 × 1 g(v1 그대로)

// 영점 잡기
const int IMU_ZERO_MIN_N = 50;             // 표본이 이만큼 모여야 판단한다(100 Hz면 0.5초)
const int IMU_ZERO_MAX_N = 400;            // 이만큼 모이면 더 모으지 않는다(4초)
const float IMU_STILL_GYRO = 0.05f;        // 가만히: 자이로 축마다 (최대 − 최소) < 이 값(rad/s, 약 2.9°/s)
const float IMU_STILL_ACCEL = 0.25f;       // 가만히: 가속도계 축마다 (최대 − 최소) < 이 값(m/s² — 1.5°쯤 기울면 넘는다)
const float IMU_ZERO_MAX_BIAS = 0.175f;    // 자이로 영점이 이보다 크면 거절(rad/s, 약 10°/s — 천천히 돌고 있던 것으로 본다)
const float IMU_ZERO_MAX_TILT = 0.14f;     // 기울기 보정이 이보다 크면 거절(rad, 약 8° — 똑바로 세우지 않은 것으로 본다)
const float IMU_ZERO_ACCEL_TOL = 0.1f;     // 영점 동안 가속도계 크기는 1 g ± 이 비율 안

enum ImuZero { IMU_ZERO_OK = 0, IMU_ZERO_FEW = 1, IMU_ZERO_MOVING = 2, IMU_ZERO_RANGE = 3 };

// 남기는 묶음: 'I' 'M' · 판 · 표시(1 자이로 · 2 기울기) · 자이로 영점 3 · 롤 · 피치(float, 작은 끝 먼저 — STM32 · PC 같음) · CRC-16
const uint8_t IMU_BLOB_VERSION = 1;
const int IMU_BLOB_SIZE = 26;

struct Imu {
  // 출력(몸통 좌표)
  float w[3];              // 각속도(rad/s)
  float g[3];              // 아래 방향(단위 벡터 — 똑바로 서면 0, 0, −1)
  float fmag;              // 가속도계 값의 크기(m/s²)
  bool ready;              // 첫 가속도계 값으로 g를 잡았는가

  // 설정
  float tau, gate;         // 자세 필터(기본 IMU_ATT_TAU_S · IMU_ACCEL_GATE)
  M3 mount;                // 보드 → 몸통(기본 단위 행렬 — 아직 모른다)

  // 영점(남기는 값)
  float bias[3];           // 자이로 영점(rad/s, 보드 좌표)
  float roll0, pitch0;     // 기울기 보정(rad): M을 거친 뒤 똑바로 선 몸통이 이만큼 기울어 읽혔다
  uint8_t have;            // 1 자이로 영점 · 2 기울기 보정이 있다
  M3 A;                    // C · M(보정까지 합친 것)

  // 영점 표본 모으기
  int zn;
  float zg_sum[3], zg_lo[3], zg_hi[3];
  float za_sum[3], za_lo[3], za_hi[3];
  bool zon;

  Imu() { init(); }
  void init();             // 모두 처음으로(달린 방향 · 영점도)
  void reset();            // 자세 필터만 처음으로(다음 값에서 g를 다시 잡는다)
  bool set_mount(const float m[9]);   // 행 우선 회전 행렬(직교 · 행렬식 +1이 아니면 거절). 기울기 보정은 지운다
  void update(const float gyro_board[3], const float accel_board[3], float dt);   // 한 주기(보드 좌표 그대로의 값)

  // 영점: zero_begin → 가만히 둔 채 update를 몇 주기 → zero_gyro · zero_tilt(같은 표본으로 둘 다 할 수 있다)
  void zero_begin();
  int zero_gyro();         // ImuZero. 됐으면 bias를 바꾼다
  int zero_tilt();         // ImuZero. 됐으면 roll0 · pitch0을 바꾸고 필터를 다시 잡는다
  void clear_zero();       // 영점 둘을 지운다

  int save(uint8_t* p, int n) const;  // 쓴 바이트 수(자리가 모자라면 0)
  bool load(const uint8_t* p, int n); // 판 · 검사합 · 값의 범위가 맞을 때만 받는다(아니면 그대로)

  float roll() const { return atan2f(-g[1], -g[2]); }
  float pitch() const { return asinf(clampf(g[0], -1.0f, 1.0f)); }
  float cos_tilt() const { return -g[2]; }                       // 몸통 위 방향과 세계 위 방향 사이 각의 코사인
  float tilt() const { return acosf(clampf(-g[2], -1.0f, 1.0f)); }

 private:
  void remake();           // A = C · M
  bool still() const;      // 모은 표본 동안 가만히 있었는가
};

uint16_t crc16(const uint8_t* p, int n);   // CRC-16/CCITT-FALSE

}  // namespace fw2
