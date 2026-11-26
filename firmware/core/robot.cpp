#include "robot.h"

namespace fw {

static inline float cos_blend(float a) {
  a = clampf(a, 0.0f, 1.0f);
  return 0.5f - 0.5f * cosf(3.14159265f * a);
}

// ---------------------------------------------------------------- 시선
void Gaze::set(float pan, float tilt, float speed_dps) {
  goal[0] = clampf(pan, JOINT_LO[J_NECK_PAN], JOINT_HI[J_NECK_PAN]);
  goal[1] = clampf(tilt, JOINT_LO[J_NECK_TILT], JOINT_HI[J_NECK_TILT]);
  const float v = speed_dps * 0.01745329252f;
  vmax = (speed_dps <= 0.0f || v > CFG_GAZE_V) ? CFG_GAZE_V : v;   // 0은 기본값, 상한보다 크면 자른다
}

void Gaze::step(float dt) {
  // 사다리꼴 속도(파이썬 기준: sim/sil/gaze.py profile_step). 주기마다 '남은 거리 안에서 멈출 수 있는 가장 큰 속도'까지만 올린다 —
  // 4-1의 식(멈출 거리에 들어오면 줄이기)은 계단 크기에 따라 목표를 지나쳐 ±2.4°로 끝없이 오갔다(30.00° 같은 값에서. 스스로 정한 것 133)
  const float a = CFG_GAZE_A, adt = a * dt, h = 0.5f * adt;
  for (int k = 0; k < 2; k++) {
    const float e = goal[k] - pos[k];
    const float s = e >= 0.0f ? 1.0f : -1.0f;
    const float d = fabsf(e);
    const float v = vel[k] * s;                        // 목표 쪽 속도(음수면 멀어지는 중)
    if (v >= 0.0f && v <= adt * 1.0001f && d <= 0.5f * v * dt + 1e-9f) {   // 이번 주기 안에 감속 한도 안에서 멈춰 닿는다
      pos[k] = goal[k];
      vel[k] = 0.0f;
      continue;
    }
    const float arg = h * h + 2.0f * a * (d - 0.5f * v * dt);
    const float cap = arg > 0.0f ? sqrtf(arg) - h : 0.0f;                   // 이 속도까지는 남은 거리 안에서 멈출 수 있다
    float vn = v + adt;
    if (vn > vmax) vn = vmax;
    if (vn > cap) vn = cap;
    if (vn < v - adt) vn = v - adt;                    // 감속 한도 — 목표가 갑자기 가까워졌거나 속도 상한이 내려갔으면 한도 안에서 줄인다(지나치면 돌아온다)
    pos[k] += s * 0.5f * (v + vn) * dt;
    vel[k] = s * vn;
  }
}

// ---------------------------------------------------------------- 몸짓
void Gesture::start(uint8_t move_i, uint8_t side_, uint8_t speed) {
  move = move_i;
  id = GEST_MOVE[move_i].id;
  side = side_ > 2 ? 0 : side_;
  key = 0;
  aborting = false;
  t = blocked_s = lean_rate = 0.0f;
  const float pct = speed == 0 ? 100.0f : clampf((float)speed, (float)GEST_SPEED_MIN, (float)GEST_SPEED_MAX);   // 0은 100%
  scale = 100.0f / pct;
  for (int i = 0; i < GEST_NV; i++) from[i] = cur[i] = ok[i] = GEST_BASE[i];
}

void Gesture::abort() {
  if (!id || aborting) return;
  aborting = true;
  t = blocked_s = 0.0f;
  for (int i = 0; i < GEST_NV; i++) from[i] = ok[i];   // 감시를 지난 마지막 값에서 서기 자세의 값으로
}

bool Gesture::step(float dt) {
  const GestMove& m = GEST_MOVE[move];
  const float* to = aborting ? GEST_BASE : GEST_KEY[m.first + key];
  const float T = aborting ? GEST_ABORT_S : GEST_T[m.first + key] * scale;
  t += dt;
  const float a = cos_blend(t / T);
  const float lean0 = cur[GV_LEAN];
  for (int i = 0; i < GEST_NV; i++) cur[i] = (1.0f - a) * from[i] + a * to[i];
  lean_rate = (cur[GV_LEAN] - lean0) / dt;
  if (t < T - 1e-4f) return false;       // 더해 온 시간의 반올림 오차로 한 주기 늦지 않게
  if (aborting || key + 1 >= m.n) return true;
  for (int i = 0; i < GEST_NV; i++) from[i] = to[i];
  key++;
  t = 0.0f;
  return false;
}

void Gesture::apply(float* tg) const {
  const uint8_t f = GEST_MOVE[move].flags;
  const float* r = cur + GV_ARM_R;
  const float* l = cur + GV_ARM_L;
  if (side == 2) {                       // 왼팔만: 오른팔의 것을 좌우로 뒤집어(롤·팔꿈치의 부호가 반대)
    if (f & GEST_FLAG_RIGHT) { tg[J_L_SHOULDER_PITCH] = r[0]; tg[J_L_SHOULDER_ROLL] = -r[1]; tg[J_L_ELBOW] = -r[2]; }
  } else {
    if (f & GEST_FLAG_RIGHT) { tg[J_R_SHOULDER_PITCH] = r[0]; tg[J_R_SHOULDER_ROLL] = r[1]; tg[J_R_ELBOW] = r[2]; }
    if (side == 0 && (f & GEST_FLAG_LEFT)) { tg[J_L_SHOULDER_PITCH] = l[0]; tg[J_L_SHOULDER_ROLL] = l[1]; tg[J_L_ELBOW] = l[2]; }
  }
  if (f & GEST_FLAG_LEGS) {              // 몸통 숙임 + 무게중심을 서기와 같게 두는 발목 보정: 발목을 편 만큼 고관절을 더 굽힌다
    const float ank = cur[side == 0 ? GV_ANKLE_BOTH : GV_ANKLE_ONE];
    const float hip = -(cur[GV_LEAN] + ank);
    tg[J_L_HIP_PITCH] += hip; tg[J_R_HIP_PITCH] += hip;
    tg[J_L_ANKLE_PITCH] += ank; tg[J_R_ANKLE_PITCH] += ank;
  }
}

// ---------------------------------------------------------------- 앞뒤 추정
float ComX::update(const float* cmd, const float* q, float dt) {
  if (!CFG_CX_ENABLED) return 0.0f;
  const float tau = CFG_CX_KP * (cmd[J_L_ANKLE_PITCH] - q[J_L_ANKLE_PITCH]) - CFG_CX_KP * CX_FF[0] +
                    CFG_CX_KP * (cmd[J_R_ANKLE_PITCH] - q[J_R_ANKLE_PITCH]) - CFG_CX_KP * CX_FF[1];
  const float e = tau / CFG_CX_MG;   // 실제 무게중심이 모델보다 뒤면 음수
  filt += dt / CFG_CX_TAU * ((e - CFG_CX_TARGET) - filt);
  b = clampf(b - CFG_CX_KI * filt * dt, -CFG_CX_MAX, CFG_CX_MAX);
  if (fabsf(b) >= CFG_CX_MAX - 1e-9f) {
    const float before = at_limit_s;
    at_limit_s += dt;
    if (at_limit_s > CFG_CX_EVENT_S && before <= CFG_CX_EVENT_S) event = true;
  } else {
    at_limit_s = 0.0f;
  }
  return b;
}

// ---------------------------------------------------------------- 로봇
Robot::Robot(Hal& h) : hal(h), bus(h), servos(bus), link(h) {
  for (int j = 0; j < FW_NJ; j++) target[j] = sent[j] = move_from[j] = debug_q[j] = POSE_STAND[j];
  for (int k = 0; k < 64; k++) rate_hist[k] = 0.0f;
}

void Robot::event(uint8_t code, uint16_t arg) {
  if (ev_n < 8) {
    ev_code[ev_n] = code;
    ev_arg[ev_n++] = arg;
  }
}

bool Robot::legs_ok() const { return ((servos.present & ~servos.config_bad & ~servos.fault) & LEG_MASK) == LEG_MASK; }
bool Robot::walk_allowed() const { return phone && link_ok && !hot && legs_ok() && !batt_cut_t; }

uint8_t Robot::mode() const {
  switch (act) {
    case ACT_MOVE: return move_pose == POSE_ID_SIT ? MODE_SIT : MODE_STAND;
    case ACT_HOLD: return pose == POSE_ID_SIT ? MODE_SIT : MODE_STAND;
    case ACT_WALK:
    case ACT_STOPPING: return MODE_WALK;
    case ACT_FROZEN:
    case ACT_DEBUG: return MODE_STAND;
    default: return MODE_OFF;
  }
}

uint16_t Robot::flags() const {
  uint16_t f = 0;
  if (act == ACT_FALLEN) f |= FLAG_FALLEN;
  if (phone) f |= FLAG_PHONE;
  if (batt_low) f |= FLAG_BATT_LOW;
  if (hot) f |= FLAG_HOT;
  if (servos.fault | servos.config_bad | (ALL_JOINTS & ~servos.present)) f |= FLAG_SERVO_ERROR;
  if (act == ACT_WALK || act == ACT_STOPPING) f |= FLAG_WALKING;
  if (gest.id) f |= FLAG_GESTURE;
  return f;
}

void Robot::begin() {
  started = true;
  hal.power_off(false);                 // OFF 핀은 가장 먼저 Low로(설명서 4-5 메모 4)
  hal.bus_baud(SERVO_BAUD);
  now = boot_us = hal.micros();
  t_next = now;
  servos.boot();
  for (int j = 0; j < FW_NJ; j++) {     // 답하지 않거나 설정이 다른 서보를 알린다(토크는 켜지 않는다)
    const uint32_t bit = 1u << j;
    if (!(servos.present & bit)) event(EVENT_SERVO_ERROR, (uint16_t)(SERVO_TABLE[j].id | 0xFF00));
    else if (servos.config_bad & bit) event(EVENT_SERVO_ERROR, (uint16_t)(SERVO_TABLE[j].id | (servos.bad_item[j] << 8)));
  }
  fault_seen = servos.fault;
  hal.flag_set(0);                      // 켜져 있는 동안 0, 끄기 순서를 마치면 1
  btn_prev = hal.power_button();
  btn_armed = false;
}

void Robot::send_info() {
  uint8_t p[MSG_INFO_SIZE] = {PROTO_VERSION, FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_NJ, 0, 0};
  put_u16(p + 4, PROTO_GESTURE_HASH);
  link.send(MSG_INFO, p, MSG_INFO_SIZE);
}

void Robot::send_state() {
  uint8_t p[MSG_STATE_SIZE];
  uint8_t tmax = 0, tid = 0;
  for (int j = 0; j < FW_NJ; j++)
    if (servos.temp_c[j] > tmax) {
      tmax = servos.temp_c[j];
      tid = SERVO_TABLE[j].id;
    }
  const float k = 5729.577951f;   // rad → 0.01°
  p[0] = mode();
  put_u16(p + 1, flags());
  put_u16(p + 3, (uint16_t)lroundf(1000.0f * servos.battery_v()));
  put_u16(p + 5, (uint16_t)(int16_t)lroundf(k * imu.roll()));
  put_u16(p + 7, (uint16_t)(int16_t)lroundf(k * imu.pitch()));
  put_u16(p + 9, (uint16_t)(int16_t)lroundf(k * servos.pos[J_NECK_PAN]));
  put_u16(p + 11, (uint16_t)(int16_t)lroundf(k * servos.pos[J_NECK_TILT]));
  p[13] = tmax;
  p[14] = tid;
  link.send(MSG_STATE, p, MSG_STATE_SIZE);
}

void Robot::handle(const Frame& f) {
  // 어떤 프레임이든 폰이 살아 있다는 뜻이지만, 끊김 판정은 SPEC대로 하트비트로만 한다
  switch (f.type) {
    case MSG_HEARTBEAT:
      last_hb = now;
      if (!link_ok) {
        link_ok = true;
        send_info();
        if (ever_linked) event(EVENT_RECONNECTED, 0);
        ever_linked = true;
      }
      break;
    case MSG_SET_MODE:
      if (f.n >= 1 && f.payload[0] <= MODE_WALK) {
        want = f.payload[0];
        mode_cmds++;
        if (want == MODE_OFF) shutdown_req = true;
        else if (!shutdown_hard && !powering_off && act != ACT_SHUTDOWN) shutdown_req = false;   // 앱이 건 끄기는 눕기 전까지 앱이 되돌릴 수 있다(버튼·저전압은 못 되돌린다)
        if ((act == ACT_DEBUG || act == ACT_FROZEN) && imu.cos_tilt() > CFG_FALL_REFLEX_COS) {   // 고정·디버그에서 나오기: 지금 목표에서 새 자세로(바로 서 있을 때만)
          act = ACT_HOLD;
          pose = POSE_NONE;
        }
      }
      break;
    case MSG_WALK:
      if (f.n >= 6) {
        cmd[0] = clampf(0.001f * get_i16(f.payload), POL_VX_MIN, POL_VX_MAX);
        cmd[1] = clampf(0.001f * get_i16(f.payload + 2), -POL_VY_MAX, POL_VY_MAX);
        cmd[2] = clampf(0.001f * get_i16(f.payload + 4), -POL_WZ_MAX, POL_WZ_MAX);
        last_walk = now;
      }
      break;
    case MSG_GAZE:
      if (f.n >= 5 && !reflex_on) gaze.set(1.745329252e-4f * get_i16(f.payload), 1.745329252e-4f * get_i16(f.payload + 2), (float)f.payload[4]);
      break;
    case MSG_GESTURE:
      if (f.n >= 1) gesture_request(f.payload[0], f.n >= 2 ? f.payload[1] : 0, f.n >= 3 ? f.payload[2] : 0);
      break;
    case MSG_STOP:
      if (f.n >= 1) {
        if (f.payload[0] == 0) {
          if (want == MODE_WALK) want = MODE_STAND;
          gest.abort();                                       // 몸짓도 그만두고 서기 자세로
        } else if (act != ACT_IDLE && act != ACT_FALLEN && act != ACT_SHUTDOWN) {
          act = ACT_FROZEN;                                   // 지금 자세 고정
        }
      }
      break;
#ifdef FW_DEV
    case MSG_JOINT_DEBUG:
      if (f.n >= 2 * FW_NJ && (act == ACT_HOLD || act == ACT_DEBUG || act == ACT_FROZEN)) {
        for (int j = 0; j < FW_NJ; j++) debug_q[j] = clampf(1.745329252e-4f * get_i16(f.payload + 2 * j), JOINT_LO[j], JOINT_HI[j]);
        act = ACT_DEBUG;
      }
      break;
#endif
    default:
      break;
  }
}

void Robot::feedback(float* tg) const {
  if (tilted_slow) return;   // 들려서 기운 동안에는 보정하지 않는다(발목이 기울기만큼 꺾인 채 내려놓이면 넘어진다)
  // IMU 발목 보정(sim/stage3/scenarios.py Walker.feedback): 몸통이 앞·오른쪽으로 기울면 두 발목 피치·롤을 + 쪽으로 더해 되돌린다
  // 몸짓으로 몸통을 숙이는 동안에는 그 숙임(과 그 변화율)을 기준으로 삼는다 — 일부러 숙인 것을 되돌리려 들지 않게
  const bool lean = gest.body();
  float dp = CFG_IMU_KP * (imu.pitch() - (lean ? gest.cur[GV_LEAN] : 0.0f)) + CFG_IMU_KD * (imu.w.y - (lean ? gest.lean_rate : 0.0f));
  float dr = CFG_IMU_KP * imu.roll() + CFG_IMU_KD * imu.w.x;
  if (act == ACT_SHUTDOWN && CFG_SHUT_FB_MAX > 0.0f) {
    // 끄기 동작: 깊이 앉으면 몸이 뒤로 넘어가기 시작하는데, 보정이 그것을 되돌리려고 발목을 끝없이 당기면 목표가 자기 충돌 감시에 걸린다(정강이–발판) — 한도를 둔다
    dp = clampf(dp, -CFG_SHUT_FB_MAX, CFG_SHUT_FB_MAX);
    dr = clampf(dr, -CFG_SHUT_FB_MAX, CFG_SHUT_FB_MAX);
  }
  const float dh = CFG_IMU_HIP_KD * imu.w.x;
  tg[J_L_ANKLE_PITCH] += dp; tg[J_R_ANKLE_PITCH] += dp;
  tg[J_L_ANKLE_ROLL] += dr; tg[J_R_ANKLE_ROLL] += dr;
  tg[J_L_HIP_ROLL] -= dh; tg[J_R_HIP_ROLL] -= dh;
}

bool Robot::accept(const float* tg) {
  float q[FW_NJ];
  for (int j = 0; j < FW_NJ; j++) q[j] = clampf(tg[j], JOINT_LO[j], JOINT_HI[j]);
  mon_checks++;
  const int r = mon.check(q);
  if (r != MON_OK) {                    // 그 목표를 버리고 직전 목표를 유지(SPEC 6장)
    mon_blocked++;
    mon_pair = r;
    if (now - mon_event_us >= CFG_MON_EVENT_GAP_US || mon_blocked == 1) {
      event(EVENT_MONITOR_BLOCK, (uint16_t)(r >= 0 ? r : 0xFFFF));
      mon_event_us = now;
    }
    return false;
  }
  for (int j = 0; j < FW_NJ; j++) target[j] = q[j];
  return true;
}

void Robot::gesture_request(uint8_t id, uint8_t side, uint8_t speed) {
  int mi = -1;
  for (int i = 0; i < GEST_N; i++)
    if (GEST_MOVE[i].id == id) mi = i;
  bool can = mi >= 0 && !gest.id && !reflex_on && !shutdown_req;   // 모르는 번호, 다른 몸짓이 도는 중, 넘어지는 중, 끄는 중이면 받지 않는다
  if (can) {
    if (GEST_MOVE[mi].flags & (GEST_FLAG_RIGHT | GEST_FLAG_LEFT | GEST_FLAG_LEGS))   // 팔·몸통을 쓰는 몸짓: 서서 버티는 동안에만
      can = act == ACT_HOLD && pose == POSE_ID_STAND && want == MODE_STAND && link_ok && phone && !hot && !tilted_slow;
    else                                                                             // 고개만: 목이 시선을 따르는 동안이면
      can = act == ACT_HOLD || act == ACT_WALK || act == ACT_STOPPING || act == ACT_MOVE;
  }
  if (!can) {
    event(EVENT_GESTURE_DONE, (uint16_t)(id | (GEST_REFUSED << 8)));
    return;
  }
  gest.start((uint8_t)mi, side, speed);
}

void Robot::gesture_end(uint8_t result) {
  event(EVENT_GESTURE_DONE, (uint16_t)(gest.id | (result << 8)));
  gest.id = 0;
}

void Robot::gesture_checked(bool accepted) {
  if (!gest.id) return;
  if (accepted) {
    for (int i = 0; i < GEST_NV; i++) gest.ok[i] = gest.cur[i];
    gest.blocked_s = 0.0f;
    return;
  }
  // 자기 충돌 감시가 목표를 버렸다: 몸짓을 그만두고 마지막으로 받아들여진 값에서 서기 자세로 돌아간다.
  // 돌아가는 길까지 막히면 그 자리에서 기다리다가(2초) 자세를 고정한다 — 막힌 곳을 건너뛰어 서기 자세로 튀지 않게
  if (!gest.aborting) {
    gest.abort();
    return;
  }
  gest.t -= DT_CTRL;
  gest.blocked_s += DT_CTRL;
  if (gest.blocked_s >= 2.0f) {
    gesture_end(GEST_ABORTED);
    if (act == ACT_HOLD) act = ACT_FROZEN;
  }
}

void Robot::neck_target(float* tg) {
  gaze.step(DT_CTRL);
  tg[J_NECK_PAN] = gaze.pos[0];
  tg[J_NECK_TILT] = gaze.pos[1];
  if (gest.id) {                        // 몸짓이 시선에 더하는 값(끄덕임·인사)
    tg[J_NECK_PAN] += gest.pan();
    tg[J_NECK_TILT] += gest.tilt();
  }
}

void Robot::start_move(uint8_t pose_id, float seconds) {
  for (int j = 0; j < FW_NJ; j++) move_from[j] = target[j];
  move_pose = pose_id;
  move_t = 0.0f;
  move_T = seconds;
  act = ACT_MOVE;
}

void Robot::power_down() {
  servos.torque(ALL_JOINTS, false);
  hal.flag_set(1);                      // 정상 종료 표시
  act = ACT_IDLE;
  pose = POSE_NONE;
  shut_k = -1;
  fall_inhibit = false;
  powering_off = true;
  off_high = true;
  off_us = now;
  hal.power_off(true);                  // 꺼질 때까지 High(설명서 4-5 메모 5)
}

void Robot::fall_check() {
  // 기우는 각속도(롤·피치)의 지난 0.5초 최대 — 넘어짐은 빠르게 기울고, 손으로 들어 기울이는 것은 느리다
  rate_hist[rate_i] = sqrtf(imu.w.x * imu.w.x + imu.w.y * imu.w.y);
  rate_i = (uint8_t)((rate_i + 1) % CFG_FALL_RATE_N);
  rate_peak = 0.0f;
  for (int k = 0; k < CFG_FALL_RATE_N; k++)
    if (rate_hist[k] > rate_peak) rate_peak = rate_hist[k];
  if (!imu.ready || act == ACT_IDLE || fall_inhibit) return;
  const float c = imu.cos_tilt();
  // 느리게 기운 것(손으로 들어 기울임)은 넘어짐으로 보지 않는다. 다만 몸짓으로 몸통을 숙이고 있는 동안(인사)에는 각속도를 따지지 않는다 — 숙인 채
  // 살짝 밀리면 판정 각까지 남은 각이 작아 천천히 넘어간다. 목 반사가 이미 켜졌으면 끝까지 넘어짐으로 본다
  const bool fast = rate_peak >= CFG_FALL_RATE_MIN || reflex_on || (gest.body() && gest.cur[GV_LEAN] > CFG_FALL_LEAN_MIN);
  if (act == ACT_FALLEN) {                             // 반사 뒤 목 힘 빼기: 몸이 멎으면 목도 몸 관절과 같은 Goal PWM으로
    const float wn = sqrtf(imu.w.x * imu.w.x + imu.w.y * imu.w.y + imu.w.z * imu.w.z);
    rest_s = wn < CFG_RELAX_REST_RATE ? rest_s + DT_CYCLE : 0.0f;
    const uint32_t since = now - reflex_us;
    if (!neck_relaxed && ((since >= CFG_RELAX_MIN_US && rest_s >= CFG_RELAX_REST_S) || since >= CFG_RELAX_MAX_US)) {
      // 목표를 지금 각도로 바꿔 바닥을 미는 힘만 없앤다(Goal PWM은 그대로 — 낮추면 머리가 굴러 화면이 바닥을 향하는 일이 344번 중 2번 있었다)
      neck_relaxed = true;
      target[J_NECK_PAN] = clampf(servos.pos[J_NECK_PAN], JOINT_LO[J_NECK_PAN], JOINT_HI[J_NECK_PAN]);
      target[J_NECK_TILT] = clampf(servos.pos[J_NECK_TILT], JOINT_LO[J_NECK_TILT], JOINT_HI[J_NECK_TILT]);
      gaze.sync(target);
    }
    return;
  }
  if (tilted_slow || reflex_on) {                      // 들린 채 기울어 있다 / 목 반사가 켜졌는데 넘어지지 않았다: 다시 바로 서면(params lift_inhibit.upright_deg 안으로 upright_s) 푼다
    upright_s = c > CFG_LIFT_UPRIGHT_COS ? upright_s + DT_CYCLE : 0.0f;
    if (upright_s >= CFG_LIFT_UPRIGHT_S) {
      tilted_slow = false;
      if (reflex_on) {                                 // 목을 다시 시선에 맡긴다(지금 자리에서 시선 목표로 사다리꼴로 돌아간다)
        reflex_on = false;
        const float goal[2] = {gaze.goal[0], gaze.goal[1]};
        gaze.sync(target);
        gaze.goal[0] = goal[0];
        gaze.goal[1] = goal[1];
      }
    }
  }
  if (!fast) {
    if (c < CFG_FALL_DETECT_COS && !tilted_slow) {     // 느리게 기울었다(손으로 들어 기울임): 반사 없이 걷기를 멈추고 깨끗한 자세(IMU 보정 없이)로 둔다
      tilted_slow = true;
      upright_s = 0.0f;
      if (act == ACT_WALK || act == ACT_STOPPING) {
        want = MODE_STAND;                             // 내려놓은 뒤 저절로 다시 걷지 않는다
        start_move(POSE_ID_STAND, 0.5f);
      }
    }
    return;
  }
  if (!reflex_on && c < CFG_FALL_REFLEX_COS) {   // 목 반사(몸 판정보다 먼저): 서보 최대 속도로 목표를 한 번에
    reflex_on = true;
    upright_s = 0.0f;
    reflex_us = now;
    const V3 up = -1.0f * imu.g;                 // 몸통 좌표에서 본 위 방향
    fall_dir = fabsf(up.x) >= fabsf(up.y) ? (up.x < 0 ? FALL_FRONT : FALL_BACK) : FALL_SIDE;
    float pan = REFLEX_PAN[fall_dir];
    if (REFLEX_PAN_RULE[fall_dir] == 1) pan = servos.pos[J_NECK_PAN] >= 0 ? CFG_PAN_LIMIT : -CFG_PAN_LIMIT;   // 잰 팬의 부호 쪽(0이면 왼쪽)
    else if (REFLEX_PAN_RULE[fall_dir] == 2) pan = up.y >= 0 ? CFG_PAN_LIMIT : -CFG_PAN_LIMIT;                 // 위로 가는 옆
    target[J_NECK_PAN] = clampf(pan, JOINT_LO[J_NECK_PAN], JOINT_HI[J_NECK_PAN]);
    target[J_NECK_TILT] = clampf(REFLEX_TILT[fall_dir], JOINT_LO[J_NECK_TILT], JOINT_HI[J_NECK_TILT]);
    gaze.sync(target);
  }
  if (act != ACT_FALLEN && c < CFG_FALL_DETECT_COS) {   // 넘어짐: 정책 정지, 몸 관절은 목표를 둔 채 Goal PWM을 낮춘다
    act = ACT_FALLEN;
    rest_s = 0.0f;
    neck_relaxed = tilted_slow = false;
    if (!reflex_on) reflex_us = now;
    fall_cmds = mode_cmds;
    servos.write_pwm(ALL_JOINTS & ~NECK_MASK, CFG_FALL_BODY_PWM);
    event(EVENT_FALLEN, fall_dir);
  }
}

void Robot::safety() {
  // 하트비트
  if (link_ok && now - last_hb > CFG_HEARTBEAT_TIMEOUT_US) {
    link_ok = false;
    link.forget_seq();
  }
  if (now - last_walk > CFG_WALK_TIMEOUT_US) cmd[0] = cmd[1] = cmd[2] = 0.0f;
  // 폰 감지 스위치
  phone = hal.phone_present();
  if (phone_prev && !phone) event(EVENT_PHONE_OUT, 0);
  phone_prev = phone;
  // 주 전원 버튼: 켜진 직후와 누르고 있는 동안은 세지 않고, 한 번 떼어진 뒤 다시 눌린 것만 끄기 요청
  const bool btn = hal.power_button();
  if (!btn && now - boot_us > CFG_BUTTON_IGNORE_US) btn_armed = true;
  if (btn && !btn_prev && btn_armed) shutdown_req = shutdown_hard = true;
  btn_prev = btn;
  // 배터리(서보가 잰 입력 전압의 가운데 값)
  const float v = servos.battery_v();
  if (v > 1.0f) {
    const uint32_t mv = (uint32_t)(1000.0f * v);
    if (mv < CFG_BATT_WARN_MV) {
      if (!batt_warn_t) { batt_warn_t = true; batt_warn_us = now; }
      if (!batt_low && now - batt_warn_us >= CFG_BATT_HOLD_US) { batt_low = true; event(EVENT_BATT_LOW, (uint16_t)mv); }
    } else {
      batt_warn_t = false;
    }
    if (mv < CFG_BATT_CUT_MV) {
      if (!batt_cut_t) { batt_cut_t = true; batt_cut_us = now; }
      if (!batt_cut_sent && now - batt_cut_us >= CFG_BATT_HOLD_US) { shutdown_req = shutdown_hard = batt_cut_sent = true; event(EVENT_BATT_CUT, (uint16_t)mv); }
    } else {
      batt_cut_t = false;
    }
  }
  // 온도
  bool any_hot = false, all_clear = true;
  for (int j = 0; j < FW_NJ; j++) {
    const uint32_t bit = 1u << j;
    if (servos.temp_c[j] >= CFG_TEMP_LIMIT_C) {
      any_hot = true;
      if (!(hot_seen & bit)) { hot_seen |= bit; event(EVENT_HOT, SERVO_TABLE[j].id); }
    } else if (servos.temp_c[j] < CFG_TEMP_CLEAR_C) {
      hot_seen &= ~bit;
    }
    if (servos.temp_c[j] >= CFG_TEMP_CLEAR_C) all_clear = false;
  }
  if (any_hot) hot = true;
  else if (all_clear) hot = false;
  // 서보 하드웨어 오류
  const uint32_t nf = servos.fault & ~fault_seen;
  for (int j = 0; j < FW_NJ && nf; j++)
    if (nf & (1u << j)) event(EVENT_SERVO_ERROR, (uint16_t)(SERVO_TABLE[j].id | (servos.hw_err[j] << 8)));
  fault_seen |= servos.fault;
  servos.torque_on &= ~servos.fault;    // 오류가 난 서보는 스스로 토크를 끈다
  // 넘어짐
  fall_check();
  // OFF 핀: 0.5초 안에 꺼지지 않으면 내렸다가 다시 준다
  if (powering_off && now - off_us >= CFG_OFF_RETRY_US) {
    off_high = !off_high;
    hal.power_off(off_high);
    off_us = off_high ? now : now - CFG_OFF_RETRY_US + CFG_CYCLE_US;   // Low는 한 주기만
  }
}

void Robot::control() {
  float tg[FW_NJ];
  for (int j = 0; j < FW_NJ; j++) tg[j] = target[j];
  bool neck_from_gaze = !reflex_on;
  if (gest.id) {
    // 몸짓 한 주기. 팔·몸통을 쓰는 몸짓은 서서 버티는 동안에만, 고개만 쓰는 몸짓은 목이 시선을 따르는 동안에만 돈다 — 아니게 되면 그 자리에서 그만둔다
    const bool can = gest.body() ? (act == ACT_HOLD && pose == POSE_ID_STAND) : (act == ACT_HOLD || act == ACT_WALK || act == ACT_STOPPING || act == ACT_MOVE);
    if (!can || reflex_on) gesture_end(GEST_ABORTED);
    else if (gest.step(DT_CTRL)) gesture_end(gest.aborting ? GEST_ABORTED : GEST_DONE);
  }
  switch (act) {
    case ACT_IDLE:
      neck_from_gaze = false;
      if (shutdown_req && !powering_off) { power_down(); break; }
      if (!powering_off && want != MODE_OFF && legs_ok() && imu.ready && imu.cos_tilt() > CFG_FALL_REFLEX_COS) {
        // 토크를 지금 자세에서 켜고 목표 자세로 천천히
        servos.write_pwm(ALL_JOINTS, CFG_PWM_FULL);
        for (int j = 0; j < FW_NJ; j++) target[j] = sent[j] = clampf(servos.pos[j], JOINT_LO[j], JOINT_HI[j]);
        servos.write_goal(target, ALL_JOINTS);          // 목표를 지금 자리로 써 둔 뒤 토크를 켠다(켜는 순간 옛 목표로 튀지 않게)
        servos.torque(ALL_JOINTS, true);
        gaze.sync(target);
        reflex_on = false;
        start_move(want == MODE_SIT ? POSE_ID_SIT : POSE_ID_STAND, CFG_RISE_S);
      }
      return;
    case ACT_MOVE: {
      move_t += DT_CTRL;
      const float a = cos_blend(move_t / move_T);
      const float* to = move_pose == POSE_ID_SIT ? POSE_SIT : POSE_STAND;
      for (int j = 0; j < FW_NJ; j++) tg[j] = (1.0f - a) * move_from[j] + a * to[j];
      feedback(tg);
      if (move_t >= move_T) {
        act = ACT_HOLD;
        pose = move_pose;
        hold_first = true;
        cx.reset();
      }
      break;
    }
    case ACT_HOLD: {
      const bool body = gest.body();
      const uint8_t wp = want == MODE_SIT ? POSE_ID_SIT : POSE_ID_STAND;
      if (body) {
        // 팔·몸통을 쓰는 몸짓 도중에 꺼야 하거나 자세를 바꾸거나 걸어야 하면 먼저 서기 자세로 돌아간다(그 뒤에 넘어간다).
        // 폰 연결이 끊기거나 폰이 빠지거나 서보가 뜨겁거나 들려서 기울어도 그만둔다
        if (shutdown_req || (want != MODE_OFF && pose != wp) || want == MODE_WALK || !link_ok || !phone || hot || tilted_slow) gest.abort();
      } else {
        if (shutdown_req) {
          if (pose != POSE_ID_SIT) { start_move(POSE_ID_SIT, CFG_SIT_S); return; }
          act = ACT_SHUTDOWN;
          shut_t = 0.0f;
          shut_k = 0;
          for (int j = 0; j < FW_NJ; j++) shut_from[j] = target[j];
          return;
        }
        if (want != MODE_OFF && pose != wp) { start_move(wp, pose == POSE_NONE ? CFG_RISE_S : CFG_SIT_S); return; }
        if (want == MODE_WALK && pose == POSE_ID_STAND && walk_allowed() && !tilted_slow) {
          act = ACT_WALK;
          walk.reset();
          est.reset();
          float junk[2];
          imu.take_dv(junk);
          return;
        }
      }
      const float* base = pose == POSE_ID_SIT ? POSE_SIT : POSE_STAND;
      float b = 0.0f;
      if (pose == POSE_ID_STAND && (tilted_slow || body)) {
        b = cx.b;                                    // 들려 있는 동안과 몸짓 동안에는 앞뒤 추정을 멈춘다(값은 지킨다)
      } else if (pose == POSE_ID_STAND && !hold_first) {
        b = cx.update(sent, servos.pos, DT_CTRL);
        if (cx.event) { cx.event = false; event(EVENT_COM_LIMIT, (uint16_t)(int16_t)lroundf(1e4f * b)); }
      }
      hold_first = false;
      for (int j = 0; j < FW_NJ; j++) tg[j] = base[j] + (pose == POSE_ID_STAND ? CX_DQX[j] * b : 0.0f);
      if (body) gest.apply(tg);
      feedback(tg);
      break;
    }
    case ACT_WALK:
    case ACT_STOPPING: {
      const bool stop = act == ACT_STOPPING || want != MODE_WALK || !walk_allowed() || shutdown_req;
      if (stop && act == ACT_WALK) {
        act = ACT_STOPPING;
        stop_t = still_t = 0.0f;
      }
      const float zero[3] = {0, 0, 0};
      const float* c = stop ? zero : cmd;
      float dv[2], want_q[POL_NAJ];
      imu.take_dv(dv);
      const float gyro[3] = {imu.w.x, imu.w.y, imu.w.z}, grav[3] = {imu.g.x, imu.g.y, imu.g.z};
      est.update(servos.pos, imu.roll(), imu.pitch(), gyro, dv, cap);
      walk.compute(c, gyro, grav, servos.pos, servos.vel, cap, want_q);
      WalkCtl::expand(want_q, tg);
      tg[J_NECK_PAN] = target[J_NECK_PAN];
      tg[J_NECK_TILT] = target[J_NECK_TILT];
      if (neck_from_gaze) neck_target(tg);
      const bool passed = accept(tg);
      gesture_checked(passed);
      if (passed) {
        walk.commit(c, want_q);
      } else {                                      // 감시가 버렸다: 정책의 변화율 제한도 보낸 목표에서 잇는다
        float kept[POL_NAJ];
        for (int i = 0; i < POL_NAJ; i++) kept[i] = target[POL_AJ[i]];
        walk.commit(c, kept);
      }
      if (act == ACT_STOPPING) {
        stop_t += DT_CTRL;
        // 서기 자세로 넘어가는 때: 정책의 멈춤 걸음이 끝났고(걸음 박자가 멎음) 두 발이 다 닿아 있고(발바닥 높이 차 3 mm 안) 속도가 잦아든 채로 이어질 때.
        // 멈춤 걸음 도중(한 발이 떠 있을 때) 넘기면 뒤로 넘어간다(시뮬에서 36번 중 1번)
        const float sp = sqrtf(est.v[0] * est.v[0] + est.v[1] * est.v[1]);
        const bool settled = walk.stop_left <= 0.0f && fabsf(est.foot_dz) < 0.003f && sp < CFG_STOP_SPEED;
        still_t = settled ? still_t + DT_CTRL : 0.0f;
        if (still_t >= CFG_WALK_SETTLE_S || stop_t >= 4.0f) start_move(POSE_ID_STAND, CFG_WALK_TO_STAND_S);
      }
      for (int j = 0; j < FW_NJ; j++) sent[j] = target[j];
      return;
    }
    case ACT_FROZEN:
      if (shutdown_req) { act = ACT_HOLD; pose = POSE_NONE; }
      neck_from_gaze = false;
      break;
    case ACT_FALLEN:
      if (shutdown_req) { power_down(); return; }
      // 일으켜 세운 뒤(기울기 20° 안) 새 모드 명령이 오면 지금 자세에서 다시 잡고 목표 자세로 천천히 간다
      if (want != MODE_OFF && mode_cmds != fall_cmds && imu.cos_tilt() > 0.94f && legs_ok()) {
        for (int j = 0; j < FW_NJ; j++) target[j] = sent[j] = clampf(servos.pos[j], JOINT_LO[j], JOINT_HI[j]);
        servos.write_goal(target, ALL_JOINTS);
        servos.write_pwm(ALL_JOINTS, CFG_PWM_FULL);
        servos.torque(ALL_JOINTS, true);
        gaze.sync(target);
        reflex_on = neck_relaxed = false;
        start_move(want == MODE_SIT ? POSE_ID_SIT : POSE_ID_STAND, CFG_RISE_S);
      }
      return;
    case ACT_SHUTDOWN: {
      // 끄기 동작: 앉은 자세에서 자세 열쇠를 차례로(깊이 앉기 → 팔 뒤로·고개 숙임 → 뒤로 넘김 → 다리 펴기) 따라간 뒤 토크를 끄고 전원을 끊는다.
      // 뒤로 넘기는 열쇠부터는 넘어짐 판정을 끈다. 목도 열쇠가 정한다(시선 명령은 받지 않는다)
      neck_from_gaze = false;
      shut_t += DT_CTRL;
      if (shut_k >= SHUT_N) {
        if (shut_t >= CFG_SHUT_SETTLE_S) { fall_inhibit = false; power_down(); return; }
        break;
      }
      if (shut_k >= SHUT_INHIBIT_FROM) fall_inhibit = true;
      const float a = cos_blend(shut_t / SHUT_T[shut_k]);
      for (int j = 0; j < FW_NJ; j++) tg[j] = (1.0f - a) * shut_from[j] + a * SHUT_Q[shut_k][j];
      if (SHUT_FB[shut_k]) feedback(tg);
      if (shut_t >= SHUT_T[shut_k]) {
        for (int j = 0; j < FW_NJ; j++) shut_from[j] = SHUT_Q[shut_k][j];
        shut_k++;
        shut_t = 0.0f;
      }
      break;
    }
    case ACT_DEBUG:
      if (shutdown_req) { act = ACT_HOLD; pose = POSE_NONE; }
      for (int j = 0; j < FW_NJ; j++) tg[j] = debug_q[j];
      neck_from_gaze = false;
      break;
    default:
      break;
  }
  if (neck_from_gaze) {
    neck_target(tg);
  } else if (reflex_on) {
    tg[J_NECK_PAN] = target[J_NECK_PAN];
    tg[J_NECK_TILT] = target[J_NECK_TILT];
  }
  gesture_checked(accept(tg));
  for (int j = 0; j < FW_NJ; j++) sent[j] = target[j];
}

bool Robot::loop() {
  now = hal.micros();
  if (!started) begin();
  if ((int32_t)(now - t_next) < 0) return false;
  t_next += CFG_CYCLE_US;
  if ((int32_t)(now - t_next) > 0) {   // 한 주기 넘게 늦었다
    overruns++;
    t_next = now + CFG_CYCLE_US;
  }
  cycle++;
  servos.read_state();
  float gy[3], ac[3];
  if (hal.imu_read(gy, ac)) imu.update(gy, ac, DT_CYCLE);
  now = hal.micros();
  Frame f;
  while (link.poll(&f)) handle(f);
  safety();
  if (cycle % CFG_POLICY_DIV == 0) control();
  if (act != ACT_IDLE) servos.write_goal(target, servos.torque_on);
  if (cycle % CFG_HEALTH_DIV == 0) {
    servos.read_health(health_j);
    health_j = (uint8_t)((health_j + 1) % FW_NJ);
  }
  if (cycle % CFG_STATE_DIV == 0) send_state();
  if (ev_n && link_ok) {               // 이벤트는 주기마다 하나씩
    uint8_t p[MSG_EVENT_SIZE];
    p[0] = ev_code[0];
    put_u16(p + 1, ev_arg[0]);
    link.send(MSG_EVENT, p, MSG_EVENT_SIZE);
    for (uint8_t i = 1; i < ev_n; i++) { ev_code[i - 1] = ev_code[i]; ev_arg[i - 1] = ev_arg[i]; }
    ev_n--;
  }
  return true;
}

}  // namespace fw
