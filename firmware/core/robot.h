// 펌웨어의 맨 위: 100 Hz 주기(서보 읽기 → IMU → 폰 명령 → 안전 동작 → 50 Hz 제어 → 서보 쓰기 → 상태 보고). SPEC 6장.
//   모드: 끄기(토크 없음) · 앉기 · 서기(서기 자세 + IMU 발목 보정 + 앞뒤 무게중심 추정 — 3단계 게이트의 제어) · 보행(배운 정책 + 포획점 추정기)
//   안전 동작(폰 명령보다 먼저): 하트비트 끊김, 넘어짐 반사, 배터리, 온도, 서보 오류, 폰 빠짐, 자기 충돌 감시, 전원 버튼·끄기 순서
//   몸짓(단계 4-3): 서서 버티는 동안 GESTURE를 받으면 자세 열쇠를 차례로 따라가고 서기 자세로 돌아온다. 고개만 쓰는 몸짓은 앉아서도 걸으면서도 한다
#pragma once
#include "../gen/config_data.h"
#include "../gen/gesture_data.h"
#include "estimator.h"
#include "imu.h"
#include "monitor.h"
#include "policy.h"
#include "proto.h"
#include "servo.h"

namespace fw {

#define FW_VERSION_MAJOR 0
#define FW_VERSION_MINOR 2      // 0.2 = 단계 4-3(몸짓 재생, 시선 프로파일 고침)

enum Act : uint8_t { ACT_IDLE = 0, ACT_MOVE, ACT_HOLD, ACT_WALK, ACT_STOPPING, ACT_FROZEN, ACT_FALLEN, ACT_SHUTDOWN, ACT_DEBUG };
enum PoseId : uint8_t { POSE_NONE = 0, POSE_ID_SIT = 1, POSE_ID_STAND = 2 };
enum FallDir : uint8_t { FALL_FRONT = 0, FALL_BACK = 1, FALL_SIDE = 2 };

static const float DT_CYCLE = 1e-6f * CFG_CYCLE_US;
static const float DT_CTRL = DT_CYCLE * CFG_POLICY_DIV;
static const uint32_t ALL_JOINTS = (1u << FW_NJ) - 1u;
static const uint32_t NECK_MASK = (1u << J_NECK_PAN) | (1u << J_NECK_TILT);
static const uint32_t LEG_MASK = ALL_JOINTS & ~((1u << J_R_HIP_YAW) - 1u);   // ID 9~20

// 시선(목 팬·틸트): 계단 목표 → 사다리꼴 속도 목표(파이썬 기준 sim/sil/gaze.py profile_step — 단계 4-3에서 식을 바꿨다)
struct Gaze {
  float pos[2] = {0, 0}, vel[2] = {0, 0}, goal[2] = {0, 0};
  float vmax = CFG_GAZE_V;
  void set(float pan, float tilt, float speed_dps);
  void sync(const float* now) { pos[0] = goal[0] = now[0]; pos[1] = goal[1] = now[1]; vel[0] = vel[1] = 0.0f; }
  void step(float dt);
};

// 몸짓(params gestures → gesture_data.h): 값 줄(오른팔 셋·왼팔 셋·시선에 더하는 팬·틸트·몸통 숙임·균형 발목 둘)을 열쇠에서 열쇠로 코사인으로 잇는다
enum GestResult : uint8_t { GEST_DONE = GESTURE_RESULT_DONE, GEST_REFUSED = GESTURE_RESULT_REFUSED, GEST_ABORTED = GESTURE_RESULT_ABORTED };   // EVENT 7 arg의 윗바이트(protocol/ble.yaml gesture_results)
struct Gesture {
  uint8_t id = 0;                 // 돌고 있는 몸짓의 GESTURE id(0 = 없음)
  uint8_t move = 0, side = 0, key = 0;
  bool aborting = false;          // 도중에 그만두고 서기 자세의 값으로 돌아가는 중
  float t = 0.0f, scale = 1.0f, blocked_s = 0.0f, lean_rate = 0.0f;
  float from[GEST_NV], cur[GEST_NV], ok[GEST_NV];   // 이번 열쇠의 출발 값 · 지금 값 · 자기 충돌 감시를 지난 마지막 값
  bool body() const { return id && (GEST_MOVE[move].flags & (GEST_FLAG_RIGHT | GEST_FLAG_LEFT | GEST_FLAG_LEGS)); }   // 팔이나 몸통을 쓴다(서기에서만)
  float pan() const { return side == 2 ? -cur[GV_PAN] : cur[GV_PAN]; }
  float tilt() const { return cur[GV_TILT]; }
  void start(uint8_t move_i, uint8_t side_, uint8_t speed);
  void abort();
  bool step(float dt);            // 한 주기 나아간다 — 끝났으면 true
  void apply(float* tg) const;    // 팔 목표를 바꾸고 다리 목표에 숙임·균형 보정을 더한다(목은 Robot이 시선에 더한다)
};

// 앞뒤 무게중심 쏠림 추정(sim/stage3/scenarios.py ComX, 하중 기준): 두 발목 피치 하중이 계획보다 다른 만큼을 거르고 적분해 계획 무게중심을 옮긴다
struct ComX {
  float filt = 0.0f, b = 0.0f, at_limit_s = 0.0f;
  bool event = false;      // 한계에 CFG_CX_EVENT_S 넘게 붙었다(한 번)
  void reset() { filt = b = at_limit_s = 0.0f; event = false; }
  float update(const float* cmd, const float* q, float dt);   // cmd = 직전에 보낸 목표, q = 엔코더 → 계획 무게중심 x 이동(m)
};

struct Robot {
  Hal& hal;
  Dxl2 bus;
  Servos servos;
  ImuFilter imu;
  CapEstimator est;
  WalkCtl walk;
  Monitor mon;
  Link link;
  Gaze gaze;
  ComX cx;
  Gesture gest;

  // 시간
  bool started = false;
  uint32_t now = 0, t_next = 0, boot_us = 0, cycle = 0, overruns = 0;
  // 상태
  uint8_t act = ACT_IDLE, pose = POSE_NONE, want = MODE_OFF;
  bool shutdown_req = false, shutdown_hard = false, powering_off = false, off_high = false, batt_cut_sent = false;
  uint16_t mode_cmds = 0, fall_cmds = 0;   // 받은 SET_MODE 수, 넘어진 순간의 그 값
  uint32_t off_us = 0;
  float target[FW_NJ];            // 마지막으로 받아들인(감시를 지난) 목표
  float sent[FW_NJ];              // 직전에 보낸 목표(앞뒤 추정이 본다)
  float move_from[FW_NJ];
  float move_t = 0.0f, move_T = 1.0f;
  uint8_t move_pose = POSE_NONE;
  bool hold_first = true;
  float stop_t = 0.0f, still_t = 0.0f, shut_t = 0.0f;
  int8_t shut_k = -1;             // 끄기 동작의 자세 열쇠 번호(−1 = 아직)
  float shut_from[FW_NJ];
  float cmd[3] = {0, 0, 0};       // 받은 속도 명령(자른 것)
  float cap[4] = {0, 0, 0, 0};
  float debug_q[FW_NJ];
  // 폰 연결
  bool link_ok = false, ever_linked = false;
  uint32_t last_hb = 0, last_walk = 0;
  // 안전
  bool phone = true, phone_prev = true, hot = false, batt_low = false;
  uint32_t batt_warn_us = 0, batt_cut_us = 0;
  bool batt_warn_t = false, batt_cut_t = false;
  uint32_t fault_seen = 0, hot_seen = 0;
  bool btn_prev = false, btn_armed = false;
  // 넘어짐
  bool reflex_on = false, fall_inhibit = false;
  float rate_peak = 0.0f;         // 지난 CFG_FALL_RATE_HOLD_S 동안 기우는 각속도(롤·피치)의 최대(rad/s)
  float rate_hist[64];
  uint8_t rate_i = 0;
  bool neck_relaxed = false, tilted_slow = false;   // 반사 뒤 목 힘을 뺐다 / 느리게 기울어(들림) 반사 없이 멈춰 있다
  float rest_s = 0.0f, upright_s = 0.0f;
  uint8_t fall_dir = FALL_FRONT;
  uint32_t reflex_us = 0;
  // 감시
  uint32_t mon_blocked = 0, mon_checks = 0, mon_event_us = 0;
  int mon_pair = -1;
  // 보고
  uint8_t ev_code[8];
  uint16_t ev_arg[8];
  uint8_t ev_n = 0, health_j = 0;

  explicit Robot(Hal& h);
  void begin();
  bool loop();                    // 주기가 됐으면 한 주기를 돌고 true
  uint8_t mode() const;           // 보고하는 모드(MODE_*)
  uint16_t flags() const;

 private:
  void handle(const Frame& f);
  void safety();
  void control();
  void fall_check();
  void start_move(uint8_t pose_id, float seconds);
  void gesture_request(uint8_t id, uint8_t side, uint8_t speed);
  void gesture_end(uint8_t result);
  void gesture_checked(bool accepted);   // 이번 목표가 감시를 지났는가
  void neck_target(float* tg);           // 목 = 시선(사다리꼴) + 몸짓이 더하는 값
  void power_down();
  bool accept(const float* tg);   // 자기 충돌 감시를 지나면 target에 넣는다
  void feedback(float* tg) const;
  void event(uint8_t code, uint16_t arg);
  void send_state();
  void send_info();
  bool walk_allowed() const;
  bool legs_ok() const;
};

}  // namespace fw
