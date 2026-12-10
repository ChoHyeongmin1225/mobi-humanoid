#include "scs.h"

namespace fw2 {

// hd1910.yaml registers와 같은 표(시험이 대조한다)
const ScsReg SCS_REGS[] = {
    {"id", SCS_REG_ID, 1, -1},
    {"baud", SCS_REG_BAUD, 1, -1},
    {"protect", SCS_REG_PROTECT, 1, -1},
    {"kp", SCS_REG_KP, 1, -1},
    {"kd", SCS_REG_KD, 1, -1},
    {"ki", SCS_REG_KI, 1, -1},
    {"protect_current", SCS_REG_PROTECT_CURRENT, 2, -1},
    {"offset", SCS_REG_OFFSET, 2, 15},
    {"mode", SCS_REG_MODE, 1, -1},
    {"torque_enable", SCS_REG_TORQUE, 1, -1},
    {"acceleration", SCS_REG_ACCEL, 1, -1},
    {"goal_position", SCS_REG_GOAL_POS, 2, SCS_SIGN_POS},
    {"goal_time", SCS_REG_GOAL_TIME, 2, -1},
    {"goal_speed", SCS_REG_GOAL_SPEED, 2, -1},
    {"torque_limit", SCS_REG_TORQUE_LIMIT, 2, -1},
    {"kp_ram", SCS_REG_KP_RAM, 1, -1},
    {"kd_ram", SCS_REG_KD_RAM, 1, -1},
    {"ki_ram", SCS_REG_KI_RAM, 1, -1},
    {"lock", SCS_REG_LOCK, 1, -1},
    {"present_position", SCS_REG_POS, 2, SCS_SIGN_POS},
    {"present_speed", SCS_REG_SPEED, 2, SCS_SIGN_SPEED},
    {"present_load", SCS_REG_LOAD, 2, SCS_SIGN_LOAD},
    {"present_voltage", SCS_REG_VOLT, 1, -1},
    {"present_temperature", SCS_REG_TEMP, 1, -1},
    {"moving", SCS_REG_MOVING, 1, -1},
    {"present_current", SCS_REG_CURRENT, 2, SCS_SIGN_CURRENT},
};
const uint8_t SCS_NREGS = (uint8_t)(sizeof(SCS_REGS) / sizeof(SCS_REGS[0]));

uint8_t scs_checksum(const uint8_t* p, uint16_t n) {
  uint8_t s = 0;
  for (uint16_t i = 0; i < n; i++) s = (uint8_t)(s + p[i]);
  return (uint8_t)~s;
}

uint16_t scs_build(uint8_t* out, uint8_t id, uint8_t inst, const uint8_t* params, uint16_t n, bool lead_ff) {
  uint16_t k = 0;
  if (lead_ff) out[k++] = 0xFF;
  out[k++] = 0xFF;
  out[k++] = 0xFF;
  const uint16_t body = k;   // ID부터 체크섬을 센다
  out[k++] = id;
  out[k++] = (uint8_t)(n + 2);
  out[k++] = inst;
  for (uint16_t i = 0; i < n; i++) out[k++] = params[i];
  out[k] = scs_checksum(out + body, (uint16_t)(k - body));
  return (uint16_t)(k + 1);
}

int32_t scs_sm_decode(uint16_t raw, uint8_t sign_bit) {
  const uint16_t sign = (uint16_t)(1u << sign_bit);
  const int32_t mag = (int32_t)(raw & (uint16_t)(sign - 1));
  return (raw & sign) ? -mag : mag;
}

uint16_t scs_sm_encode(int32_t v, uint8_t sign_bit) {
  const uint32_t sign = 1u << sign_bit;
  uint32_t mag = (uint32_t)(v < 0 ? -(int64_t)v : v);
  if (mag > sign - 1) mag = sign - 1;
  return (uint16_t)(mag | (v < 0 ? sign : 0u));
}

void Scs::reset_counters() {
  n_tx = n_rx = n_timeout = n_checksum = n_wrong_id = n_bad = n_echo = 0;
  for (uint16_t i = 0; i < sizeof(last_err); i++) last_err[i] = 0;
}

uint32_t Scs::byte_us(uint32_t nbytes) const {
  return (uint32_t)(((uint64_t)nbytes * 10u * 1000000u + baud - 1) / baud);
}

int Scs::send(uint8_t id, uint8_t inst, const uint8_t* params, uint16_t n, bool ff) {
  if (n > SCS_MAX_PARAMS) return SCS_TOO_LONG;
  uint8_t buf[SCS_MAX_PARAMS + 8];
  const uint16_t len = scs_build(buf, id, inst, params, n, ff);
  flush();
  hal.bus_write(buf, len);
  const uint16_t skip = ff ? 1 : 0;   // 되돌아온 것과 견줄 사본(머리 앞 0xFF 뺌)
  tx_len_ = (uint16_t)(len - skip);
  for (uint16_t i = 0; i < tx_len_; i++) tx_[i] = buf[skip + i];
  n_tx++;
  return SCS_OK;
}

void Scs::flush() {
  uint8_t junk[32];
  for (int k = 0; k < 16 && hal.bus_read(junk, sizeof(junk), 0) > 0; k++) {}
}

// b[got..want)를 채운다. t0부터 budget µs가 지나면 false
bool Scs::fill(uint8_t* b, uint16_t& got, uint16_t want, uint32_t t0, uint32_t budget) {
  while (got < want) {
    const uint32_t used = hal.micros() - t0;
    if (used >= budget) return false;
    got = (uint16_t)(got + hal.bus_read(b + got, (uint16_t)(want - got), budget - used));
  }
  return true;
}

static void drop_front(uint8_t* b, uint16_t& got) {
  for (uint16_t i = 1; i < got; i++) b[i - 1] = b[i];
  got--;
}

int Scs::recv(uint8_t* id, uint8_t* err, uint8_t* data, uint8_t* n, uint32_t t0, uint32_t budget) {
  uint8_t b[SCS_MAX_PARAMS + 8];   // 되돌아온 자기 패킷도 담을 만큼
  uint16_t got = 0;
  for (;;) {
    // 머리 FF FF 찾기 — 앞의 다른 바이트는 버린다
    if (!fill(b, got, 2, t0, budget)) return SCS_TIMEOUT;
    if (b[0] != 0xFF || b[1] != 0xFF) { drop_front(b, got); continue; }
    if (!fill(b, got, 3, t0, budget)) return SCS_TIMEOUT;
    if (b[2] == 0xFF) { drop_front(b, got); continue; }   // 머리 앞 0xFF가 더 있다
    if (!fill(b, got, 4, t0, budget)) return SCS_TIMEOUT;
    const uint16_t ln = b[3];
    if (ln < 2 || ln + 4u > sizeof(b)) { n_bad++; drop_front(b, got); continue; }
    if (!fill(b, got, (uint16_t)(4 + ln), t0, budget)) return SCS_TIMEOUT;
    if (scs_checksum(b + 2, (uint16_t)(ln + 1)) != b[3 + ln]) { n_checksum++; return SCS_BAD_CHECKSUM; }
    // 반이중 줄로 되돌아온 자기 패킷은 건너뛴다
    bool echo = (got == tx_len_);
    for (uint16_t i = 0; echo && i < got; i++) echo = (b[i] == tx_[i]);
    if (echo) { n_echo++; got = 0; continue; }
    if (ln - 2 > SCS_MAX_DATA) { n_bad++; return SCS_BAD_PACKET; }
    *id = b[2];
    *err = b[4];
    *n = (uint8_t)(ln - 2);
    for (uint16_t i = 0; i < ln - 2u; i++) data[i] = b[5 + i];
    n_rx++;
    return SCS_OK;
  }
}

int Scs::request(uint8_t id, uint8_t inst, const uint8_t* params, uint16_t np, bool is_read, uint8_t* data, uint8_t want_n, uint8_t* err) {
  const uint8_t tries = (uint8_t)(1 + (is_read ? retries : 0));
  int rc = SCS_TIMEOUT;
  for (uint8_t k = 0; k < tries; k++) {
    rc = send(id, inst, params, np, lead_ff || k > 0);   // 다시 물을 때는 늘 0xFF를 붙인다
    if (rc != SCS_OK) return rc;
    const uint32_t t0 = hal.micros();
    bool wrong = false;
    for (;;) {
      uint8_t rid = 0, e = 0, n = 0;
      uint8_t d[SCS_MAX_DATA];
      rc = recv(&rid, &e, d, &n, t0, reply_timeout_us);
      if (rc == SCS_OK && rid != id) { n_wrong_id++; wrong = true; continue; }   // 남의 답 — 시간 안에서 더 기다린다
      if (rc == SCS_TIMEOUT) { n_timeout++; if (wrong) rc = SCS_WRONG_ID; }
      if (rc != SCS_OK) break;
      last_err[id] = e;
      if (err) *err = e;
      if (n != want_n) { n_bad++; return SCS_BAD_PACKET; }
      for (uint8_t i = 0; i < n; i++) data[i] = d[i];
      return e ? SCS_SERVO_ERROR : SCS_OK;   // ERR가 서도 데이터는 채운다
    }
    if (rc == SCS_BAD_CHECKSUM) flush();
  }
  return rc;
}

int Scs::ping(uint8_t id, uint8_t* err) {
  if (id >= SCS_BROADCAST) return SCS_BAD_ARG;
  return request(id, SCS_PING, nullptr, 0, true, nullptr, 0, err);
}

int Scs::read(uint8_t id, uint8_t addr, uint8_t len, uint8_t* out, uint8_t* err) {
  if (id >= SCS_BROADCAST || len == 0 || len > SCS_MAX_DATA) return SCS_BAD_ARG;
  const uint8_t p[2] = {addr, len};
  return request(id, SCS_READ, p, 2, true, out, len, err);
}

int Scs::write(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len, uint8_t* err) {
  if (id == 0xFF || len == 0 || len > SCS_MAX_DATA) return SCS_BAD_ARG;
  uint8_t p[1 + SCS_MAX_DATA];
  p[0] = addr;
  for (uint8_t i = 0; i < len; i++) p[1 + i] = data[i];
  if (id == SCS_BROADCAST) return send(id, SCS_WRITE, p, (uint16_t)(1 + len), lead_ff);
  return request(id, SCS_WRITE, p, (uint16_t)(1 + len), false, nullptr, 0, err);
}

int Scs::calibrate(uint8_t id, int32_t target, uint8_t* err) {
  if (id >= SCS_BROADCAST || target > 0xFFFF) return SCS_BAD_ARG;
  uint8_t p[2];
  if (target < 0) return request(id, SCS_CALIBRATE, nullptr, 0, false, nullptr, 0, err);
  scs_put16(p, (uint16_t)target);
  return request(id, SCS_CALIBRATE, p, 2, false, nullptr, 0, err);
}

int Scs::sync_write(uint8_t addr, uint8_t len, const uint8_t* ids, const uint8_t* data, uint8_t n) {
  if (len == 0 || n == 0 || 2u + (uint16_t)n * (1u + len) > SCS_MAX_PARAMS) return SCS_TOO_LONG;
  uint8_t p[SCS_MAX_PARAMS];
  p[0] = addr;
  p[1] = len;
  uint16_t k = 2;
  for (uint8_t i = 0; i < n; i++) {
    p[k++] = ids[i];
    for (uint8_t b = 0; b < len; b++) p[k++] = data[(uint16_t)i * len + b];
  }
  return send(SCS_BROADCAST, SCS_SYNC_WRITE, p, k, lead_ff);
}

// ids[i]의 답을 out의 slot[i]번 자리에. 답한 수
int Scs::sync_read_once(uint8_t addr, uint8_t len, const uint8_t* ids, const uint8_t* slot, uint8_t n, uint8_t* out, uint8_t* ok, bool ff) {
  uint8_t p[2 + SCS_MAX_IDS];
  p[0] = addr;
  p[1] = len;
  for (uint8_t i = 0; i < n; i++) p[2 + i] = ids[i];
  send(SCS_BROADCAST, SCS_SYNC_READ, p, (uint16_t)(2 + n), ff);
  // 모두 답하는 데 걸릴 시간 + 답 하나 기다림. 답은 ID로 짝짓는다(순서를 믿지 않는다)
  const uint32_t t0 = hal.micros();
  const uint32_t budget = reply_timeout_us + byte_us((uint32_t)n * (6u + len));
  int answered = 0, broken = 0;
  while (answered + broken < n) {
    uint8_t rid = 0, e = 0, dn = 0;
    uint8_t d[SCS_MAX_DATA];
    const int rc = recv(&rid, &e, d, &dn, t0, budget);
    if (rc == SCS_TIMEOUT) break;
    if (rc != SCS_OK) { broken++; continue; }   // 깨진 답 — 누구 것인지 모른다. 틀이 맞으면 다음 답은 그대로 읽힌다
    uint8_t i = 0;
    while (i < n && !(ids[i] == rid && !ok[slot[i]])) i++;
    if (i == n) { n_wrong_id++; continue; }
    last_err[rid] = e;
    if (dn != len) { n_bad++; broken++; continue; }
    for (uint8_t b = 0; b < len; b++) out[(uint16_t)slot[i] * len + b] = d[b];
    ok[slot[i]] = 1;
    answered++;
  }
  const int missing = n - answered - broken;
  if (missing > 0) n_timeout += (uint32_t)missing;
  if (broken) flush();
  return answered;
}

int Scs::sync_read(uint8_t addr, uint8_t len, const uint8_t* ids, uint8_t n, uint8_t* out, uint8_t* ok) {
  if (len == 0 || len > SCS_MAX_DATA || n == 0 || n > SCS_MAX_IDS) return SCS_BAD_ARG;
  uint8_t slot[SCS_MAX_IDS];
  for (uint8_t i = 0; i < n; i++) { ok[i] = 0; slot[i] = i; }
  int answered = sync_read_once(addr, len, ids, slot, n, out, ok, lead_ff);
  // 빠진 서보만 0xFF를 붙여 다시 묻는다
  for (uint8_t k = 0; k < retries && answered < n; k++) {
    uint8_t ids2[SCS_MAX_IDS], slot2[SCS_MAX_IDS], m = 0;
    for (uint8_t i = 0; i < n; i++)
      if (!ok[i]) { ids2[m] = ids[i]; slot2[m] = i; m++; }
    answered += sync_read_once(addr, len, ids2, slot2, m, out, ok, true);
  }
  return answered;
}

}  // namespace fw2
