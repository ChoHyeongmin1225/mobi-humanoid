#ifndef ARDUINO   // 보드 빌드에는 넣지 않는다
// PC 시험용 C 인터페이스 — 파이썬(ctypes)이 서보 버스 층(Scs)을 부른다. 버스 · 시계는 파이썬 함수(가짜 버스 software/sim/v2/fw/bus.py)
#include "scs.h"

using namespace fw2;

extern "C" struct Fw2ScsHal {
  uint32_t (*micros)();
  void (*bus_write)(const uint8_t*, uint16_t);
  uint16_t (*bus_read)(uint8_t*, uint16_t, uint32_t);
};

// 서보 버스 말고는 비어 있는 HAL
struct HalScs : Hal {
  Fw2ScsHal cb{};
  uint32_t micros() override { return cb.micros ? cb.micros() : 0; }
  void bus_write(const uint8_t* p, uint16_t n) override {
    if (cb.bus_write) cb.bus_write(p, n);
  }
  uint16_t bus_read(uint8_t* p, uint16_t n, uint32_t t) override { return cb.bus_read ? cb.bus_read(p, n, t) : 0; }
  bool imu_read(float*, float*) override { return false; }
  uint16_t link_read(uint8_t*, uint16_t) override { return 0; }
  void link_write(const uint8_t*, uint16_t) override {}
  bool store_read(uint8_t*, uint16_t) override { return false; }
  void store_write(const uint8_t*, uint16_t) override {}
};
static HalScs g_hal;
static Scs g_scs(g_hal);

extern "C" {

void fw2_scs_hal_set(const Fw2ScsHal* cb) { g_hal.cb = *cb; }

// 설정: 통신 속도, 답 기다림(µs), 머리 앞 0xFF(0/1), 읽기 다시 묻기 횟수
void fw2_scs_config(uint32_t baud, uint32_t reply_timeout_us, int lead_ff, int retries) {
  g_scs.baud = baud ? baud : 1000000;
  g_scs.reply_timeout_us = reply_timeout_us;
  g_scs.lead_ff = lead_ff != 0;
  g_scs.retries = (uint8_t)(retries < 0 ? 0 : retries);
}

int fw2_scs_ping(uint8_t id, uint8_t* err) { return g_scs.ping(id, err); }
int fw2_scs_read(uint8_t id, uint8_t addr, uint8_t len, uint8_t* out, uint8_t* err) { return g_scs.read(id, addr, len, out, err); }
int fw2_scs_write(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len, uint8_t* err) { return g_scs.write(id, addr, data, len, err); }
int fw2_scs_sync_write(uint8_t addr, uint8_t len, const uint8_t* ids, const uint8_t* data, uint8_t n) { return g_scs.sync_write(addr, len, ids, data, n); }
int fw2_scs_sync_read(uint8_t addr, uint8_t len, const uint8_t* ids, uint8_t n, uint8_t* out, uint8_t* ok) { return g_scs.sync_read(addr, len, ids, n, out, ok); }
int fw2_scs_calibrate(uint8_t id, int32_t target, uint8_t* err) { return g_scs.calibrate(id, target, err); }

// 세어 둔 수: 보냄 · 받음 · 답 없음 · 체크섬 · 남의 ID · 길이 이상 · 되돌아옴
void fw2_scs_counters(uint32_t out[7]) {
  out[0] = g_scs.n_tx; out[1] = g_scs.n_rx; out[2] = g_scs.n_timeout; out[3] = g_scs.n_checksum;
  out[4] = g_scs.n_wrong_id; out[5] = g_scs.n_bad; out[6] = g_scs.n_echo;
}
void fw2_scs_reset_counters() { g_scs.reset_counters(); }
uint8_t fw2_scs_last_err(uint8_t id) { return id < SCS_BROADCAST ? g_scs.last_err[id] : 0; }

uint16_t fw2_scs_build(uint8_t* out, uint8_t id, uint8_t inst, const uint8_t* params, uint16_t n, int lead_ff) {
  return n > SCS_MAX_PARAMS ? 0 : scs_build(out, id, inst, params, n, lead_ff != 0);
}
int32_t fw2_scs_sm_decode(uint16_t raw, uint8_t sign_bit) { return scs_sm_decode(raw, sign_bit); }
uint16_t fw2_scs_sm_encode(int32_t v, uint8_t sign_bit) { return scs_sm_encode(v, sign_bit); }

// 레지스터 표(hd1910.yaml과 대조용)
int fw2_scs_nregs() { return SCS_NREGS; }
const char* fw2_scs_reg(int i, uint8_t* addr, uint8_t* size, int8_t* sign_bit) {
  if (i < 0 || i >= SCS_NREGS) return "";
  *addr = SCS_REGS[i].addr;
  *size = SCS_REGS[i].size;
  *sign_bit = SCS_REGS[i].sign_bit;
  return SCS_REGS[i].name;
}
// 묶음 길이 · 부호 비트(헤더 값 대조용)
int fw2_scs_const(int k) {
  switch (k) {
    case 0: return SCS_BLOCK_STATE_LEN;
    case 1: return SCS_BLOCK_FULL_LEN;
    case 2: return SCS_BLOCK_GOAL_LEN;
    case 3: return SCS_BROADCAST;
    case 4: return SCS_PING;
    case 5: return SCS_READ;
    case 6: return SCS_WRITE;
    case 7: return SCS_CALIBRATE;
    case 8: return SCS_SYNC_READ;
    case 9: return SCS_SYNC_WRITE;
    default: return -1;
  }
}

}  // extern "C"
#endif
