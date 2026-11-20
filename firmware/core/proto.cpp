#include "proto.h"

#include "dxl2.h"   // dxl_crc16 — 서보 버스와 같은 CRC-16(0x8005)

namespace fw {

uint16_t frame_pack(uint8_t* out, uint8_t type, uint16_t seq, const uint8_t* payload, uint8_t n) {
  out[0] = PROTO_SYNC0;
  out[1] = PROTO_SYNC1;
  out[2] = (uint8_t)(4 + n);
  out[3] = PROTO_VERSION;
  out[4] = type;
  put_u16(out + 5, seq);
  for (uint8_t i = 0; i < n; i++) out[7 + i] = payload[i];
  put_u16(out + 7 + n, dxl_crc16(0, out + 3, (uint16_t)(4 + n)));
  return (uint16_t)(9 + n);
}

bool Link::poll(Frame* f) {
  if (len < sizeof(buf)) len = (uint16_t)(len + hal.link_read(buf + len, (uint16_t)(sizeof(buf) - len)));
  for (;;) {
    uint16_t i = 0;
    while (i + 1 < len && !(buf[i] == PROTO_SYNC0 && buf[i + 1] == PROTO_SYNC1)) i++;
    if (i + 1 >= len) {                       // 동기 바이트가 없다 — 마지막 한 바이트만 남긴다
      if (len && buf[len - 1] == PROTO_SYNC0) { buf[0] = PROTO_SYNC0; len = 1; } else len = 0;
      return false;
    }
    if (i) {
      for (uint16_t k = i; k < len; k++) buf[k - i] = buf[k];
      len = (uint16_t)(len - i);
    }
    if (len < 3) return false;
    const uint8_t fl = buf[2];
    if (fl < 4 || fl > PROTO_MAX_FRAME) {     // 길이가 말이 안 된다 — 동기 바이트를 버리고 다시 찾는다
      buf[0] = 0;
      n_bad++;
      continue;
    }
    const uint16_t total = (uint16_t)(3 + fl + 2);
    if (len < total) return false;
    const bool ok = dxl_crc16(0, buf + 3, fl) == get_u16(buf + 3 + fl) && buf[3] == PROTO_VERSION;
    Frame g;
    g.type = buf[4];
    g.seq = get_u16(buf + 5);
    g.n = (uint8_t)(fl - 4);
    for (uint8_t k = 0; k < g.n; k++) g.payload[k] = buf[7 + k];
    for (uint16_t k = total; k < len; k++) buf[k - total] = buf[k];
    len = (uint16_t)(len - total);
    if (!ok) {
      n_bad++;
      continue;
    }
    if (have_seq && (int16_t)(g.seq - last_seq) <= 0) {   // 이미 본 것보다 오래된 seq
      n_old++;
      continue;
    }
    have_seq = true;
    last_seq = g.seq;
    n_rx++;
    *f = g;
    return true;
  }
}

void Link::send(uint8_t type, const uint8_t* payload, uint8_t n) {
  uint8_t out[PROTO_MAX_FRAME + 12];
  if (n > PROTO_MAX_FRAME - 4) return;
  const uint16_t k = frame_pack(out, type, ++tx_seq, payload, n);
  hal.link_write(out, k);
}

}  // namespace fw
