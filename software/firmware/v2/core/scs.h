// FEETECH 서보 버스(SCS 틀 — HD-1910): 패킷 만들기 · 답 풀기 · 주고받기.
// 보내는 패킷 FF FF ID LEN INST P… CHK, 답 FF FF ID LEN ERR D… CHK, LEN = 뒤 바이트 수 + 2, CHK = ~(ID부터 끝 앞까지 합).
// 16비트 값은 낮은 바이트 먼저. 값과 출처는 software/firmware/v2/hd1910.yaml(실물 확인 전 — 다르면 둘을 같이 고친다).
#pragma once
#include "hal.h"

namespace fw2 {

enum : uint8_t { SCS_PING = 0x01, SCS_READ = 0x02, SCS_WRITE = 0x03, SCS_CALIBRATE = 0x0B, SCS_SYNC_READ = 0x82, SCS_SYNC_WRITE = 0x83 };
enum : uint8_t { SCS_BROADCAST = 0xFE };
enum { SCS_OK = 0, SCS_TIMEOUT = -1, SCS_BAD_CHECKSUM = -2, SCS_BAD_PACKET = -3, SCS_SERVO_ERROR = -4, SCS_TOO_LONG = -5, SCS_WRONG_ID = -6, SCS_BAD_ARG = -7 };
enum { SCS_MAX_DATA = 64, SCS_MAX_IDS = 32, SCS_MAX_PARAMS = 2 + SCS_MAX_IDS * 9 };   // 한꺼번에 쓰기: 서보 32 × (ID + 8바이트)

// 레지스터 주소(hd1910.yaml registers)
enum : uint8_t {
  SCS_REG_ID = 5, SCS_REG_BAUD = 6, SCS_REG_PROTECT = 19, SCS_REG_KP = 21, SCS_REG_KD = 22, SCS_REG_KI = 23, SCS_REG_PROTECT_CURRENT = 28,
  SCS_REG_OFFSET = 31, SCS_REG_MODE = 33, SCS_REG_TORQUE = 40, SCS_REG_ACCEL = 41, SCS_REG_GOAL_POS = 42, SCS_REG_GOAL_TIME = 44,
  SCS_REG_GOAL_SPEED = 46, SCS_REG_TORQUE_LIMIT = 48, SCS_REG_KP_RAM = 50, SCS_REG_KD_RAM = 51, SCS_REG_KI_RAM = 52, SCS_REG_LOCK = 55,
  SCS_REG_POS = 56, SCS_REG_SPEED = 58, SCS_REG_LOAD = 60, SCS_REG_VOLT = 62, SCS_REG_TEMP = 63, SCS_REG_MOVING = 66, SCS_REG_CURRENT = 69,
};
// 읽고 쓰는 묶음(hd1910.yaml blocks): 제어 주기의 위치 + 속도, 목표(위치, 0, 0)
enum : uint8_t { SCS_BLOCK_STATE_LEN = 4, SCS_BLOCK_FULL_LEN = 15, SCS_BLOCK_GOAL_LEN = 6 };
// 부호-크기 값의 부호 비트(2의 보수가 아니다). 부하만 비트 10
enum : uint8_t { SCS_SIGN_POS = 15, SCS_SIGN_SPEED = 15, SCS_SIGN_LOAD = 10, SCS_SIGN_CURRENT = 15 };
enum : uint8_t { SCS_ERR_VOLTAGE = 0x01, SCS_ERR_ANGLE = 0x02, SCS_ERR_OVERHEAT = 0x04, SCS_ERR_OVERCURRENT = 0x08, SCS_ERR_OVERLOAD = 0x20 };

struct ScsReg {
  const char* name;
  uint8_t addr, size;
  int8_t sign_bit;   // −1 = 부호 없음
};
extern const ScsReg SCS_REGS[];
extern const uint8_t SCS_NREGS;

uint8_t scs_checksum(const uint8_t* p, uint16_t n);   // ~(합) — p = ID부터 체크섬 앞까지
// 패킷 만들기 → 길이. lead_ff면 머리 앞에 0xFF 하나 더. out은 n + 7바이트 넘게
uint16_t scs_build(uint8_t* out, uint8_t id, uint8_t inst, const uint8_t* params, uint16_t n, bool lead_ff);
int32_t scs_sm_decode(uint16_t raw, uint8_t sign_bit);   // 부호-크기 → 정수
uint16_t scs_sm_encode(int32_t v, uint8_t sign_bit);     // 정수 → 부호-크기(크기는 넘치면 최대로)
inline uint16_t scs_get16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline void scs_put16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)(v >> 8); }

class Scs {
 public:
  explicit Scs(Hal& h) : hal(h) {}

  // 설정
  uint32_t baud = 1000000;          // 기다리는 시간 계산용(바이트 = 10비트)
  uint32_t reply_timeout_us = 6000; // 답 하나를 기다리는 시간(runtime SERVO_REPLY_US)
  bool lead_ff = true;              // 모든 패킷 머리 앞에 0xFF 하나 더(쉬던 서보가 듣게)
  uint8_t retries = 1;              // 읽기(ping · read · sync_read)가 답을 못 받으면 0xFF를 붙여 다시 묻는 횟수. 쓰기는 다시 보내지 않는다

  // 세어 둔 수(통신 품질)
  uint32_t n_tx = 0, n_rx = 0;      // 보낸 패킷 · 받은 답
  uint32_t n_timeout = 0;           // 답이 없던 서보(시도마다)
  uint32_t n_checksum = 0;          // 체크섬이 틀린 답
  uint32_t n_wrong_id = 0;          // 기다리지 않은 ID의 답
  uint32_t n_bad = 0;               // 길이가 이상한 답
  uint32_t n_echo = 0;              // 되돌아온 자기 패킷(반이중)
  uint8_t last_err[254] = {};       // 서보마다 마지막 답의 ERR 바이트
  void reset_counters();

  int ping(uint8_t id, uint8_t* err = nullptr);
  int read(uint8_t id, uint8_t addr, uint8_t len, uint8_t* out, uint8_t* err = nullptr);
  // 브로드캐스트(0xFE)면 답을 기다리지 않는다
  int write(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len, uint8_t* err = nullptr);
  // 여러 서보의 같은 주소에 한꺼번에(답 없음). data = n × len
  int sync_write(uint8_t addr, uint8_t len, const uint8_t* ids, const uint8_t* data, uint8_t n);
  // 여러 서보의 같은 주소를 한꺼번에 → 답한 서보 수(음수 = 인자 오류). out = n × len(ids 순서), ok[i] = 답이 왔는가. ERR는 last_err[id]
  int sync_read(uint8_t addr, uint8_t len, const uint8_t* ids, uint8_t n, uint8_t* out, uint8_t* ok);
  // 가운데 맞추기(0x0B): 지금 자세가 target으로 읽히게 서보가 offset을 고쳐 저장한다. target < 0이면 매개변수 없이('가운데'). 토크를 먼저 끈다
  int calibrate(uint8_t id, int32_t target = -1, uint8_t* err = nullptr);

 private:
  Hal& hal;
  uint8_t tx_[SCS_MAX_PARAMS + 8];  // 마지막으로 보낸 패킷(되돌아온 것을 알아보려고 — 머리 앞 0xFF는 뺀 것)
  uint16_t tx_len_ = 0;

  uint32_t byte_us(uint32_t nbytes) const;   // nbytes를 보내는 데 걸리는 시간(µs)
  int send(uint8_t id, uint8_t inst, const uint8_t* params, uint16_t n, bool ff);
  void flush();
  bool fill(uint8_t* b, uint16_t& got, uint16_t want, uint32_t t0, uint32_t budget);
  // 답 하나(누구의 것이든) — t0부터 budget µs 안에. data는 ERR 뒤의 바이트
  int recv(uint8_t* id, uint8_t* err, uint8_t* data, uint8_t* n, uint32_t t0, uint32_t budget);
  // 보내고 want_id의 답 하나를 받는다(읽기면 retries만큼 다시)
  int request(uint8_t id, uint8_t inst, const uint8_t* params, uint16_t np, bool is_read, uint8_t* data, uint8_t want_n, uint8_t* err);
  int sync_read_once(uint8_t addr, uint8_t len, const uint8_t* ids, const uint8_t* slot, uint8_t n, uint8_t* out, uint8_t* ok, bool ff);
};

}  // namespace fw2
