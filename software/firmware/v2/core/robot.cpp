#include "robot.h"

namespace fw2 {

static inline float cos_blend(float a) {
  a = clampf(a, 0.0f, 1.0f);
  return 0.5f - 0.5f * cosf(3.14159265f * a);
}

// 앉은 자세: 다리 피치 셋(hip · knee · ankle)은 config.yaml sit_pose, 나머지(고관절 요 · 롤, 발목 롤, 팔, 목)는 서기 자세
static void sit_pose(const float* sit, float* q) {
  for (int j = 0; j < SRV_NJ; j++) q[j] = POL_DEFAULT[j];
  q[J_L_HIP_PITCH] = q[J_R_HIP_PITCH] = sit[0];
  q[J_L_KNEE] = q[J_R_KNEE] = sit[1];
  q[J_L_ANKLE_PITCH] = q[J_R_ANKLE_PITCH] = sit[2];
}

static uint32_t leg_mask() {
  uint32_t m = 0;
  for (int i = 0; i < NA; i++) m |= 1u << POL_ACT_J[i];
  return m;
}

static int first_bit(uint32_t m) {
  for (int j = 0; j < SRV_NJ; j++)
    if (m & (1u << j)) return j;
  return -1;
}

// ---------------------------------------------------------------- 시선
void Gaze::set(float pan, float tilt, float speed_dps) {
  goal[0] = servo_clamp(J_NECK_PAN, pan);
  goal[1] = servo_clamp(J_NECK_TILT, tilt);
  const float v = speed_dps * 0.01745329252f;
  vmax = (speed_dps <= 0.0f || v > CFG_GAZE_V) ? CFG_GAZE_V : v;   // 0은 기본값, 상한보다 크면 자른다
}

void Gaze::step(float dt) {
  // 사다리꼴 속도(v1과 같은 식): 주기마다 '남은 거리 안에서 멈출 수 있는 가장 큰 속도'까지만 올린다
  const float a = CFG_GAZE_A, adt = a * dt, h = 0.5f * adt;
  for (int k = 0; k < 2; k++) {
    const float e = goal[k] - pos[k];
    const float s = e >= 0.0f ? 1.0f : -1.0f;
    const float d = fabsf(e);
    const float v = vel[k] * s;                        // 목표 쪽 속도(음수면 멀어지는 중)
    if (v >= 0.0f && v <= adt * 1.0001f && d <= 0.5f * v * dt + 1e-9f) {   // 이번 주기 안에 멈춰 닿는다
      pos[k] = goal[k];
      vel[k] = 0.0f;
      continue;
    }
    const float arg = h * h + 2.0f * a * (d - 0.5f * v * dt);
    const float cap = arg > 0.0f ? sqrtf(arg) - h : 0.0f;
    float vn = v + adt;
    if (vn > vmax) vn = vmax;
    if (vn > cap) vn = cap;
    if (vn < v - adt) vn = v - adt;                    // 감속 한도
    pos[k] += s * 0.5f * (v + vn) * dt;
    vel[k] = s * vn;
  }
}

// ---------------------------------------------------------------- 로봇
Robot::Robot(Hal& h) : hal(h), bus(h), servos(bus), link(h) {
  for (int j = 0; j < SRV_NJ; j++) target[j] = move_from[j] = move_to[j] = POL_DEFAULT[j];
  for (int i = 0; i < STORE_SIZE; i++) store[i] = 0;
}

void Robot::event(uint8_t code, uint16_t arg) {
  if (ev_n < EVENT_QUEUE) {
    ev_code[ev_n] = code;
    ev_arg[ev_n++] = arg;
  }
}

bool Robot::walk_ok() const {
  return link_ok && !hot && !batt_nowalk && !shutdown && !(servos.missing | lost);
}

uint8_t Robot::mode() const {
  switch (act) {
    case ACT_RISE:
    case ACT_SETTLE: return MODE_STAND;
    case ACT_POLICY: return (want == MODE_WALK && walk_ok()) ? MODE_WALK : MODE_STAND;
    case ACT_SIT_MOVE:
    case ACT_SIT: return MODE_SIT;
    default: return MODE_OFF;
  }
}

uint16_t Robot::flags() const {
  uint16_t f = 0;
  if (act == ACT_FALLEN) f |= FLAG_FALLEN;
  if (link_ok) f |= FLAG_PHONE;                        // v2에는 폰 감지 스위치가 없다 — 폰과 이어져 있으면
  if (batt_low) f |= FLAG_BATT_LOW;
  if (hot) f |= FLAG_HOT;
  if (servos.missing | lost | servos.fault) f |= FLAG_SERVO_ERROR;
  if (mode() == MODE_WALK) f |= FLAG_WALKING;
  return f;
}

void Robot::store_save() {
  imu.save(store, IMU_BLOB_SIZE);
  hal.store_write(store, STORE_SIZE);
}

void Robot::set_leg_p(uint8_t p) {
  const uint32_t m = leg_mask() & servos.present;
  uint8_t ids[SRV_NJ], data[SRV_NJ], n = 0;
  for (int j = 0; j < SRV_NJ; j++)
    if (m & (1u << j)) {
      ids[n] = SRV_TABLE[j].id;
      data[n++] = p;
    }
  if (n) bus.sync_write(SCS_REG_KP_RAM, 1, ids, data, n);
  leg_p = p;
}

void Robot::begin() {
  started = true;
  now = hal.micros();
  t_next = now;
  imu.init();
  imu.tau = CFG_IMU_TAU;
  imu.gate = CFG_IMU_GATE;
  imu.set_mount(CFG_IMU_MOUNT);
  // store: IMU 영점 묶음을 되살리고, 지난번이 정상 종료였는지 읽은 뒤 '켜져 있음'(0)으로 둔다
  bool ok = hal.store_read(store, STORE_SIZE) && imu.load(store, IMU_BLOB_SIZE);
  last_clean = ok && store[STORE_CLEAN] == 1;
  if (!ok) imu.save(store, IMU_BLOB_SIZE);
  store[STORE_CLEAN] = 0;
  hal.store_write(store, STORE_SIZE);
  // 서보: 부르고 P · D를 쓴다(힘은 넣지 않는다). 다리 P는 config 값으로 다시 쓴다
  servos.boot();
  set_leg_p(CFG_LEG_P);
  for (int j = 0; j < SRV_NJ; j++)
    if (servos.missing & (1u << j)) event(EVENT_SERVO_ERROR, (uint16_t)(SRV_TABLE[j].id | 0xFF00));
  fault_seen = servos.fault;
  // 자이로 영점: 힘을 넣기 전, 가만히 있는 동안
  imu.zero_begin();
  zero_job = ZERO_GYRO;
  zero_n = 0;
}

#ifdef FW_DEV
void Robot::dev_zero_tilt() {
  if (!zero_job) {
    imu.zero_begin();
    zero_n = 0;
  }
  zero_job |= ZERO_TILT;
}
#endif

void Robot::zeroing() {
  if (!zero_job) return;
  if (++zero_n < (int)(CFG_GYRO_ZERO_S * CFG_CYCLE_HZ + 0.5f)) return;
  int r = IMU_ZERO_OK;
  if (zero_job & ZERO_GYRO) r = imu.zero_gyro();
  if (r == IMU_ZERO_OK && (zero_job & ZERO_TILT)) r = imu.zero_tilt();
  zero_last = r;
  if (r != IMU_ZERO_OK) {                              // 움직였다(또는 범위 밖) — 처음부터 다시 모은다
    imu.zero_begin();
    zero_n = 0;
    return;
  }
  if (zero_job & ZERO_GYRO) gyro_ok = true;
  if (zero_job & ZERO_TILT) store_save();
  zero_job = ZERO_NONE;
  imu.zon = false;
}

void Robot::send_info() {
  MsgInfo m = {PROTO_VERSION, FW2_VERSION_MAJOR, FW2_VERSION_MINOR, SRV_NJ, PROTO_GESTURE_HASH};
  fw2::send_info(link, m);
}

void Robot::send_state() {
  MsgState m;
  m.max_temp = m.max_temp_id = 0;
  for (int j = 0; j < SRV_NJ; j++)
    if (servos.temp_c[j] > m.max_temp) {
      m.max_temp = servos.temp_c[j];
      m.max_temp_id = SRV_TABLE[j].id;
    }
  m.mode = mode();
  m.flags = flags();
  m.batt_v = servos.battery_v();
  m.roll = imu.roll();
  m.pitch = imu.pitch();
  m.neck_pan = servos.pos[J_NECK_PAN];
  m.neck_tilt = servos.pos[J_NECK_TILT];
  fw2::send_state(link, m);
}

void Robot::handle(const Frame& f) {
  uint8_t v = 0;
  MsgWalk w;
  MsgGaze g;
  MsgGesture ge;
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
      if (!decode_set_mode(f, &v) || v > MODE_WALK) break;
      if (act == ACT_FALLEN) {                         // 넘어진 뒤에는 끄기만 받는다(그것으로 풀린다)
        if (v == MODE_OFF) act = ACT_OFF;
        break;
      }
      want = v;
      break;
    case MSG_WALK:
      if (decode_walk(f, &w)) {
        cmd[0] = clampf(w.vx, CFG_CMD_VX_MIN, CFG_CMD_VX_MAX);
        cmd[1] = clampf(w.vy, CFG_CMD_VY_MIN, CFG_CMD_VY_MAX);
        cmd[2] = clampf(w.wz, CFG_CMD_WZ_MIN, CFG_CMD_WZ_MAX);
        last_walk = now;
      }
      break;
    case MSG_GAZE:
      if (decode_gaze(f, &g)) gaze.set(g.pan, g.tilt, (float)g.speed_dps);
      break;
    case MSG_GESTURE:                                  // 몸짓은 아직 없다 — 받지 않음으로 답한다
      if (decode_gesture(f, &ge)) event(EVENT_GESTURE_DONE, (uint16_t)(ge.id | (GESTURE_RESULT_REFUSED << 8)));
      break;
    case MSG_STOP:                                     // 두 단계 모두: 속도 0, 걷기 → 서기
      if (decode_stop(f, &v)) {
        cmd[0] = cmd[1] = cmd[2] = 0.0f;
        if (want == MODE_WALK) want = MODE_STAND;
      }
      break;
    default:                                           // JOINT_DEBUG 등은 무시
      break;
  }
}

void Robot::fall_check() {
  if (!imu.ready || act == ACT_OFF || act == ACT_FALLEN) {
    fall_s = 0.0f;
    return;
  }
  fall_s = imu.tilt() > CFG_FALL_TILT ? fall_s + CFG_DT : 0.0f;
  if (fall_s < CFG_FALL_HOLD_S - 0.5f * CFG_DT) return;
  // 넘어짐: 모든 서보의 힘을 뺀다. 방향은 v1과 같게(몸통 좌표에서 본 위 방향)
  const float ux = -imu.g[0], uy = -imu.g[1];
  fall_dir = fabsf(ux) >= fabsf(uy) ? (ux < 0.0f ? FALL_FRONT : FALL_BACK) : FALL_SIDE;
  servos.torque(ALL_JOINTS, false);
  act = ACT_FALLEN;
  want = MODE_OFF;
  cmd[0] = cmd[1] = cmd[2] = 0.0f;
  event(EVENT_FALLEN, fall_dir);
}

void Robot::safety() {
  // 폰: 살아 있음 끊김 → 서기, WALK 끊김 → 속도 0
  if (link_ok && now - last_hb > CFG_HEARTBEAT_TIMEOUT_US) {
    link_ok = false;
    link.forget_seq();
  }
  if (now - last_walk > CFG_WALK_TIMEOUT_US) cmd[0] = cmd[1] = cmd[2] = 0.0f;
  // 배터리(서보가 잰 입력 전압의 가운데 값) — 이만큼 이어서 낮아야 한다
  const float v = servos.battery_v();
  if (v > 1.0f) {
    const uint16_t mv = (uint16_t)(1000.0f * v + 0.5f);
    batt_warn_s = v < CFG_BATT_WARN_V ? batt_warn_s + CFG_DT : 0.0f;
    batt_walk_s = v < CFG_BATT_WALK_MIN_V ? batt_walk_s + CFG_DT : 0.0f;
    batt_cut_s = v < CFG_BATT_CUT_V ? batt_cut_s + CFG_DT : 0.0f;
    const float hold = CFG_BATT_HOLD_S - 0.5f * CFG_DT;
    if (!batt_low && batt_warn_s >= hold) {
      batt_low = true;
      event(EVENT_BATT_LOW, mv);
    }
    batt_nowalk = batt_walk_s >= hold;
    if (!shutdown && batt_cut_s >= hold) {             // 앉은 뒤 힘을 뺀다(되돌리지 않는다)
      shutdown = true;
      event(EVENT_BATT_CUT, mv);
    }
  }
  // 온도
  bool any_hot = false, all_clear = true;
  for (int j = 0; j < SRV_NJ; j++) {
    const uint32_t bit = 1u << j;
    if (servos.temp_c[j] >= CFG_TEMP_LIMIT_C) {
      any_hot = true;
      if (!(hot_seen & bit)) {
        hot_seen |= bit;
        event(EVENT_HOT, SRV_TABLE[j].id);
      }
    } else if (servos.temp_c[j] < CFG_TEMP_CLEAR_C) {
      hot_seen &= ~bit;
    }
    if (servos.temp_c[j] >= CFG_TEMP_CLEAR_C) all_clear = false;
  }
  if (any_hot) hot = true;
  else if (all_clear) hot = false;
  // 서보가 알린 오류(ERR 바이트)
  const uint32_t nf = servos.fault & ~fault_seen;
  for (int j = 0; j < SRV_NJ && nf; j++)
    if (nf & (1u << j)) event(EVENT_SERVO_ERROR, (uint16_t)(SRV_TABLE[j].id | (servos.err[j] << 8)));
  fault_seen |= servos.fault;
  // 힘이 켜진 서보가 잇달아 답하지 않음 → 모두 힘을 뺀다
  if (act != ACT_OFF && act != ACT_FALLEN) {
    uint32_t gone = 0;
    for (int j = 0; j < SRV_NJ; j++)
      if ((servos.torque_on & (1u << j)) && servos.stale[j] >= SERVO_SILENT_CYCLES) gone |= 1u << j;
    if (gone) {
      lost |= gone;
      power_off(false);
      want = MODE_OFF;
      for (int j = 0; j < SRV_NJ; j++)
        if (gone & (1u << j)) event(EVENT_SERVO_ERROR, (uint16_t)(SRV_TABLE[j].id | 0xFF00));
    }
  }
  // 넘어짐
  fall_check();
  // 걸을 수 없으면 서기로(살아 있음 끊김 · 저전압 · 온도 · 서보)
  if (want == MODE_WALK && !walk_ok()) want = MODE_STAND;
}

int8_t Robot::can_rise(bool sit) {
  if (!gyro_ok || !imu.ready) return 0;                // 자이로 영점이 끝날 때까지 기다린다
  const uint32_t bad = servos.missing | lost;
  if (bad) {
    event(EVENT_SERVO_ERROR, (uint16_t)(SRV_TABLE[first_bit(bad)].id | 0xFF00));
    return -1;
  }
  const float v = servos.battery_v();
  if (v < 1.0f) return 0;                              // 전압을 아직 못 읽었다
  if (v < (sit ? CFG_BATT_CUT_V : CFG_BATT_WALK_MIN_V) || shutdown) {
    event(EVENT_BATT_LOW, (uint16_t)(1000.0f * v + 0.5f));
    return -1;
  }
  if (imu.tilt() > CFG_FALL_TILT) {
    const float ux = -imu.g[0], uy = -imu.g[1];
    event(EVENT_FALLEN, fabsf(ux) >= fabsf(uy) ? (ux < 0.0f ? FALL_FRONT : FALL_BACK) : FALL_SIDE);
    return -1;
  }
  return 1;
}

void Robot::torque_on_here() {
  for (int j = 0; j < SRV_NJ; j++) target[j] = servo_clamp(j, servos.pos[j]);
  servos.write_goal(target, ALL_JOINTS);              // 목표를 지금 자리로 써 둔 뒤 힘을 넣는다(옛 목표로 튀지 않게)
  set_leg_p(CFG_MOVE_P);
  servos.torque(ALL_JOINTS, true);
  gaze.sync(target[J_NECK_PAN], target[J_NECK_TILT]);
}

void Robot::power_off(bool clean) {
  servos.torque(ALL_JOINTS, false);
  act = ACT_OFF;
  cmd[0] = cmd[1] = cmd[2] = 0.0f;
  if (clean) {
    store[STORE_CLEAN] = 1;
    hal.store_write(store, STORE_SIZE);
  }
}

void Robot::start_move(uint8_t to_act, const float* to, float seconds) {
  for (int j = 0; j < SRV_NJ; j++) {
    move_from[j] = target[j];
    move_to[j] = to[j];
  }
  move_t = 0.0f;
  move_T = seconds;
  act = to_act;
}

void Robot::control() {
  float sit[SRV_NJ];
  sit_pose(sit_q, sit);
  // 1. 모드 바꾸기
  const bool off = want == MODE_OFF || shutdown;
  const bool up = !off && (want == MODE_STAND || want == MODE_WALK);
  switch (act) {
    case ACT_OFF:
      if (!off) {
        const int8_t r = can_rise(want == MODE_SIT);
        if (r > 0) {
          torque_on_here();
          if (want == MODE_SIT) start_move(ACT_SIT_MOVE, sit, CFG_RISE_S);
          else start_move(ACT_RISE, POL_DEFAULT, CFG_RISE_S);
        } else if (r < 0) {
          want = MODE_OFF;
        }
      }
      break;
    case ACT_RISE:
    case ACT_SETTLE:
    case ACT_POLICY:
      if (!up && (act != ACT_POLICY || still_s >= CFG_STOP_S - 1e-4f)) {   // 앉기 · 끄기: 먼저 앉는다(걷던 중이면 정책이 명령 0으로 멈춰 선 뒤)
        if (act == ACT_POLICY) {
          // 정책에서 넘길 때: 다리 P를 올리면서 같은 토크가 되는 목표에서 출발한다 — 정책의 마지막 목표 그대로 P만 올리면 세 배로 당겨 몸이 튄다
          const float k = (float)leg_p / (float)CFG_MOVE_P;
          for (int i = 0; i < NA; i++) {
            const int j = POL_ACT_J[i];
            target[j] = servo_clamp(j, servos.pos[j] + k * (target[j] - servos.pos[j]));
          }
        }
        set_leg_p(CFG_MOVE_P);
        start_move(ACT_SIT_MOVE, sit, CFG_SIT_S);
      }
      break;
    case ACT_SIT_MOVE:
    case ACT_SIT:
      if (up) {
        const int8_t r = can_rise(false);
        if (r > 0) start_move(ACT_RISE, POL_DEFAULT, CFG_RISE_S);
        else if (r < 0) want = MODE_SIT;
      } else if (act == ACT_SIT && off) {
        power_off(true);                               // 앉은 뒤 차례대로 끈 것(요청이든 저전압이든)은 정상 종료
      }
      break;
    default:
      break;
  }
  if (act == ACT_OFF || act == ACT_FALLEN) return;

  // 2. 목표
  float tg[SRV_NJ];
  for (int j = 0; j < SRV_NJ; j++) tg[j] = target[j];
  switch (act) {
    case ACT_RISE:
    case ACT_SIT_MOVE: {
      move_t += CFG_DT;
      const float a = cos_blend(move_t / move_T);
      for (int j = 0; j < SRV_NJ; j++) tg[j] = (1.0f - a) * move_from[j] + a * move_to[j];
      if (move_t >= move_T - 1e-4f) {
        if (act == ACT_RISE) {
          act = ACT_SETTLE;
          settle_t = 0.0f;
        } else {
          act = ACT_SIT;
        }
      }
      break;
    }
    case ACT_SETTLE:
      for (int j = 0; j < SRV_NJ; j++) tg[j] = POL_DEFAULT[j];
      settle_t += CFG_DT;
      if (settle_t >= CFG_SETTLE_S - 1e-4f) {          // 다리 P를 정책이 배운 값으로 내리고 정책에 넘긴다(이 주기부터)
        set_leg_p(CFG_LEG_P);
        pol.reset();
        still_s = 0.0f;
        act = ACT_POLICY;
      }
      break;
    case ACT_SIT:
      for (int j = 0; j < SRV_NJ; j++) tg[j] = move_to[j];
      break;
    case ACT_POLICY:
      for (int i = 0; i < NG; i++) tg[POL_GES_J[i]] = POL_DEFAULT[POL_GES_J[i]];   // 팔은 서기 자세(목은 아래에서 시선)
      break;
    default:
      break;
  }
  if (act == ACT_RISE || act == ACT_SIT_MOVE || act == ACT_SETTLE || act == ACT_SIT) {
    // 자세를 옮기거나 앉아 있는 동안의 앞뒤 균형: 몸통 피치가 그 자세의 피치(발이 바닥에 평평할 때 = −(고관절 + 무릎 + 발목))보다
    // 앞으로 더 기울면 두 발목 피치를 + 쪽으로(몸을 뒤로) 더한다. 정책이 맡기 전후에만 — 정책은 스스로 버틴다
    const float ref = -0.5f * (tg[J_L_HIP_PITCH] + tg[J_L_KNEE] + tg[J_L_ANKLE_PITCH] + tg[J_R_HIP_PITCH] + tg[J_R_KNEE] + tg[J_R_ANKLE_PITCH]);
    const float dp = clampf(bal_kp * (imu.pitch() - ref) + bal_kd * imu.w[1], -CFG_BAL_MAX, CFG_BAL_MAX);
    tg[J_L_ANKLE_PITCH] += dp;
    tg[J_R_ANKLE_PITCH] += dp;
  }
  // 목 = 시선
  gaze.step(CFG_DT);
  tg[J_NECK_PAN] = gaze.pos[0];
  tg[J_NECK_TILT] = gaze.pos[1];
  for (int j = 0; j < SRV_NJ; j++) tg[j] = servo_clamp(j, tg[j]);

  if (act == ACT_POLICY) {
    // 걷기 정책(서기 = 명령 0). 몸짓 8칸에는 팔 · 목에 줄 목표를 그대로
    const bool walking = want == MODE_WALK && walk_ok();
    for (int k = 0; k < 3; k++) cmd_used[k] = walking ? cmd[k] : 0.0f;
    const bool zero = cmd_used[0] == 0.0f && cmd_used[1] == 0.0f && cmd_used[2] == 0.0f;
    still_s = zero ? still_s + CFG_DT : 0.0f;
    float ges[NG], out[NA];
    for (int i = 0; i < NG; i++) ges[i] = tg[POL_GES_J[i]];
    pol.step(imu.w, imu.g, servos.pos, servos.vel, cmd_used, ges, out);
#ifdef FW_DEV
    dev.n_policy++;
    if (dev.after_policy) dev.after_policy();
#endif
    for (int i = 0; i < NA; i++) tg[POL_ACT_J[i]] = servo_clamp(POL_ACT_J[i], out[i]);
  } else {
    cmd_used[0] = cmd_used[1] = cmd_used[2] = 0.0f;
  }
  for (int j = 0; j < SRV_NJ; j++) target[j] = tg[j];
}

void Robot::servo_watch() {
  if (act != ACT_OFF && act != ACT_FALLEN) return;     // 서보를 몰고 있는 동안에는 하지 않는다(그때 끊기면 safety가 힘을 뺀다)
  // 1. 답이 끊긴 서보를 '없음'으로 — 계속 읽으면 주기마다 답 기다림(6 ms × 2)을 쓰고, 지난 전압을 배터리로 읽는다
  uint32_t gone = 0;
  for (int j = 0; j < SRV_NJ; j++)
    if ((servos.present & (1u << j)) && servos.stale[j] >= SERVO_SILENT_CYCLES) gone |= 1u << j;
  if (gone) {
    servos.drop(gone);
    for (int j = 0; j < SRV_NJ; j++)                     // 힘이 켜진 채 끊긴 것(lost)은 safety가 이미 알렸다
      if ((gone & ~lost) & (1u << j)) event(EVENT_SERVO_ERROR, (uint16_t)(SRV_TABLE[j].id | 0xFF00));
  }
  // 2. 빠진 서보를 다시 부른다: 낮은 빈도로(전압 · 온도 읽기와 다른 주기에), 이번 주기의 읽기가 깨끗했을 때만(이미 답 기다림을 썼으면 넘긴다)
  if (!servos.missing) {
    search_hot = false;
    return;
  }
  if (!search_hot && cycle % CFG_SEARCH_DIV != CFG_SEARCH_DIV / 2) return;
  if (servos.fresh != servos.present) return;
  const uint32_t t0 = hal.micros();
  const uint32_t cost = bus.reply_timeout_us + 1000u;   // 한 번 부르는 데 드는 가장 긴 시간(답 기다림 + 부르기 · P · D 쓰기)
  uint32_t found = 0;
  int tried = 0;
  for (int k = 0; k < SRV_NJ && servos.missing; k++) {
    const int j = (servos.search_next + k) % SRV_NJ;
    if (!(servos.missing & (1u << j))) continue;
    if (tried && hal.micros() - t0 + cost > CFG_SEARCH_BUDGET_US) break;
    tried++;
    servos.search_next = (uint8_t)((j + 1) % SRV_NJ);
    const int rc = servos.probe(j);
    if (rc != SCS_OK && rc != SCS_SERVO_ERROR) break;   // 답이 없다 — 이번에는 여기까지(기다림은 한 번만)
    found |= 1u << j;
  }
  search_hot = found != 0;
  if (!found) return;
  lost &= ~found;
  fault_seen &= ~found;                                  // 다시 찾은 서보가 새로 알리는 오류는 다시 알린다
  if (!servos.missing) servos_ready();
}

void Robot::servos_ready() {
  // 서보의 RAM(P · D · 토크)은 전원이 꺼지면 지워진다 — 묶음의 P · D는 찾을 때 썼고(probe), 나머지는 켤 때(begin)와 같게
  set_leg_p(CFG_LEG_P);
  servos.torque(ALL_JOINTS, false);
  lost = 0;
  search_hot = false;
  n_ready++;
  // 자이로 영점을 다시 잡는다: 서보 전원이 들어온 지금이 '켠 직후'다(보드는 몇 분 전부터 켜져 있었을 수 있다 — 그 사이의 온도 변화를 지운다).
  // 서기는 영점이 끝날 때까지 기다린다(1초, 가만히 — 켤 때와 같다)
  imu.zero_begin();
  zero_job |= ZERO_GYRO;
  zero_n = 0;
  gyro_ok = false;
}

bool Robot::loop() {
  now = hal.micros();
  if (!started) begin();
  if ((int32_t)(now - t_next) < 0) return false;
  const uint32_t t0 = now;
  t_next += CFG_CYCLE_US;
  if ((int32_t)(now - t_next) >= 0) t_next = now + CFG_CYCLE_US;   // 한 주기 넘게 늦었다 — 지금부터 다시 센다
  cycle++;
#ifdef FW_DEV
  dev.t_cycle = t0;
  dev.t_read = hal.micros();
  dev.wrote = false;
#endif
  // 1 서보 읽기 · 2 IMU
  servos.read_state();
  float gy[3], ac[3];
  if (hal.imu_read(gy, ac)) imu.update(gy, ac, CFG_DT);
  zeroing();
  // 3 폰 · 4 안전 · 5 목표
  now = hal.micros();
  Frame f;
  while (link.poll(&f)) handle(f);
  safety();
  control();
  // 6 쓰기
  if (act != ACT_OFF && act != ACT_FALLEN && servos.torque_on) {
    servos.write_goal(target, servos.torque_on);
#ifdef FW_DEV
    dev.t_write = hal.micros();
    dev.wrote = true;
#endif
  }
  // 7 보고: 전압 · 온도는 하나씩, 상태, 사건(주기마다 하나)
  if (cycle % CFG_HEALTH_DIV == 0) servos.read_health_next();
  if (cycle % CFG_STATE_DIV == 0) send_state();
  if (ev_n && link_ok) {
    MsgEvent m = {ev_code[0], ev_arg[0]};
    send_event(link, m);
    for (uint8_t i = 1; i < ev_n; i++) {
      ev_code[i - 1] = ev_code[i];
      ev_arg[i - 1] = ev_arg[i];
    }
    ev_n--;
  }
  // 8 서보 다시 찾기(힘을 넣지 않은 동안만)
  servo_watch();
  if (hal.micros() - t0 > CFG_CYCLE_US) overruns++;   // 한 주기가 20 ms를 넘었다
  return true;
}

}  // namespace fw2
