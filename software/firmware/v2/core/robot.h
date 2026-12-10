// v2 펌웨어의 맨 위(상태 기계): 50 Hz 한 주기 = 서보 읽기 → IMU → 폰 명령 → 안전 → 목표 → 서보 쓰기 → 보고.
//   모드: 끄기(힘 없음) · 앉기(앉은 자세로 옮겨 버팀) · 서기(걷기 정책, 속도 명령 0) · 걷기(걷기 정책 + 폰의 속도 명령)
//   서기는 정책이 맡는다 — v1처럼 따로 짠 서기 제어는 없다. 일어설 때만 다리 P를 올려 서기 자세로 천천히 옮긴 뒤 정책에 넘긴다.
//   안전(폰 명령보다 먼저): 살아 있음 끊김 · 넘어짐(기울기 → 모든 서보 힘 빼기) · 배터리 · 온도 · 서보 오류
//   서보 다시 찾기(힘을 넣지 않은 동안만): 답이 끊긴 서보는 '없음'으로 돌리고, 빠진 서보를 낮은 빈도로 다시 부른다. 모두 답하면 설정을 다시 쓰고
//   서기를 받는다(서보 전원이 프로그램보다 늦게 들어오는 개발 중의 순서 — USB-C로 보드가 먼저 켜진 채 스위치를 켤 때). 힘은 명령이 있어야만 넣는다
//   값은 생성 헤더 gen/config_data.h(원본 software/firmware/v2/config.yaml). v1 core/robot.*의 구성을 옮겼다.
#pragma once
#include "../gen/config_data.h"
#include "imu.h"
#include "policy.h"
#include "proto.h"
#include "servo.h"

namespace fw2 {

#define FW2_VERSION_MAJOR 2
#define FW2_VERSION_MINOR 0     // 2.0 = v2 상태 기계 첫 판(단계 F 일감 6)

// 하는 일(보고하는 모드는 Robot::mode())
enum Act : uint8_t { ACT_OFF = 0, ACT_RISE, ACT_SETTLE, ACT_POLICY, ACT_SIT_MOVE, ACT_SIT, ACT_FALLEN };
enum FallDir : uint8_t { FALL_FRONT = 0, FALL_BACK = 1, FALL_SIDE = 2 };
enum ZeroJob : uint8_t { ZERO_NONE = 0, ZERO_GYRO = 1, ZERO_TILT = 2 };

static const uint32_t ALL_JOINTS = (1u << SRV_NJ) - 1u;
static const int STORE_CLEAN = IMU_BLOB_SIZE;          // store: 0~25 = IMU 영점 묶음, 26 = 지난번이 정상 종료였는가(1)
static const int STORE_SIZE = IMU_BLOB_SIZE + 1;
static const uint8_t SERVO_SILENT_CYCLES = 10;         // 힘이 켜진 서보가 이만큼 잇달아 답하지 않으면 모두 힘을 뺀다
static const int EVENT_QUEUE = 16;

// 시선(목 팬 · 틸트): 계단 목표 → 속도 · 가속도 한도 안의 사다리꼴(v1 core/robot.cpp Gaze — 단계 4-3에서 고친 식)
struct Gaze {
  float pos[2] = {0, 0}, vel[2] = {0, 0}, goal[2] = {0, 0};
  float vmax = CFG_GAZE_V;
  void set(float pan, float tilt, float speed_dps);    // 목 관절 각(rad) — 목의 범위로 자른다. speed 0 = 기본
  void sync(float pan, float tilt) { pos[0] = pan; pos[1] = tilt; vel[0] = vel[1] = 0.0f; }
  void step(float dt);
};

#ifdef FW_DEV
// 개발 빌드: 주기마다의 시각과 수(PC 시험이 본다)
struct DevStats {
  uint32_t t_cycle = 0, t_read = 0, t_write = 0;       // 이번 주기의 시작 · 서보 읽기 시작 · 목표 쓰기 끝(µs)
  bool wrote = false;                                  // 이번 주기에 목표를 썼는가
  uint32_t n_policy = 0;                               // 정책을 돌린 수
  void (*after_policy)() = nullptr;                    // 정책 한 걸음 바로 뒤에 부른다(PC 시험이 계산 시간을 흘려 보낸다)
};
#endif

struct Robot {
  Hal& hal;
  Scs bus;
  Servos servos;
  Imu imu;
  WalkPolicy pol;
  Link link;
  Gaze gaze;

  // 시간
  bool started = false;
  uint32_t now = 0, t_next = 0, cycle = 0, overruns = 0;
  // 상태
  uint8_t act = ACT_OFF, want = MODE_OFF;
  bool shutdown = false;              // 저전압: 앉은 뒤 힘을 뺀다(되돌리지 않는다)
  float target[SRV_NJ];               // 마지막으로 쓴 목표(rad, 관절 순서)
  float move_from[SRV_NJ], move_to[SRV_NJ];
  float move_t = 0.0f, move_T = 1.0f, settle_t = 0.0f;
  float still_s = 0.0f;               // 정책이 명령 0으로 이어 돈 시간(앉기 전에 멈춰 섰는가)
  float sit_q[3] = {CFG_SIT_HIP_PITCH, CFG_SIT_KNEE, CFG_SIT_ANKLE_PITCH};   // 앉은 자세의 고관절 피치 · 무릎 · 발목 피치(rad)
  float bal_kp = CFG_BAL_KP, bal_kd = CFG_BAL_KD;   // 자세 이동 · 앉기 동안의 발목 균형 되먹임
  uint8_t leg_p = 0;                  // 지금 다리 서보에 쓴 P
  float cmd[3] = {0, 0, 0};           // 받은 속도 명령(자른 것)
  float cmd_used[3] = {0, 0, 0};      // 정책에 넣은 명령
  // 영점
  uint8_t zero_job = ZERO_NONE;
  int zero_n = 0;
  int zero_last = -1;                 // 마지막 영점 결과(ImuZero)
  bool gyro_ok = false;
  // 폰
  bool link_ok = false, ever_linked = false;
  uint32_t last_hb = 0, last_walk = 0;
  // 안전
  bool batt_low = false, batt_nowalk = false, hot = false;
  float batt_warn_s = 0.0f, batt_walk_s = 0.0f, batt_cut_s = 0.0f;
  uint32_t hot_seen = 0, fault_seen = 0;
  uint32_t lost = 0;                  // 힘이 켜진 동안 답이 끊긴 서보
  bool search_hot = false;            // 지난 다시 찾기에서 찾은 서보가 있었다 — 다음 주기에도 찾는다(전원이 막 들어온 것)
  uint32_t n_ready = 0;               // 빠진 서보를 다시 찾아 20개가 모두 갖춰진 횟수
  float fall_s = 0.0f;
  uint8_t fall_dir = FALL_FRONT;
  // store
  uint8_t store[STORE_SIZE];
  bool last_clean = false;            // 켤 때 읽은 '지난번이 정상 종료'
  // 보고
  uint8_t ev_code[EVENT_QUEUE];
  uint16_t ev_arg[EVENT_QUEUE];
  uint8_t ev_n = 0;
#ifdef FW_DEV
  DevStats dev;
  void dev_zero_tilt();               // 기울기 영점 잡기를 건다(똑바로 세워 가만히 둔 채 — 끝나면 store에 남긴다)
#endif

  explicit Robot(Hal& h);
  void begin();
  bool loop();                        // 주기가 됐으면 한 주기를 돌고 true
  uint8_t mode() const;               // 보고하는 모드(MODE_*)
  uint16_t flags() const;

 private:
  void handle(const Frame& f);
  void zeroing();
  void safety();
  void control();
  void fall_check();
  void servo_watch();                 // 힘을 넣지 않은 동안: 답이 끊긴 서보를 빼고, 빠진 서보를 다시 찾는다
  void servos_ready();                // 다시 찾아 모두 갖춰졌을 때: 설정을 다시 쓰고 자이로 영점을 다시 잡는다(힘은 넣지 않는다)
  int8_t can_rise(bool sit);          // 힘을 넣고 일어서도 되는가: 1 된다 · 0 기다린다(영점 · 전압 읽기 전) · −1 안 된다(EVENT를 보낸다)
  void torque_on_here();              // 지금 자세를 목표로 써 두고 힘을 넣는다
  void power_off(bool clean);         // 모든 서보 힘 빼기
  void start_move(uint8_t to_act, const float* to, float seconds);
  void set_leg_p(uint8_t p);
  bool walk_ok() const;
  void neck_arms(float* tg);          // 팔 = 서기 자세, 목 = 시선
  void event(uint8_t code, uint16_t arg);
  void send_state();
  void send_info();
  void store_save();
};

}  // namespace fw2
