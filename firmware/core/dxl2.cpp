#include "dxl2.h"

namespace fw {

uint16_t dxl_crc16(uint16_t crc, const uint8_t* p, uint16_t n) {
  for (uint16_t i = 0; i < n; i++) {
    crc ^= (uint16_t)p[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x8005) : (uint16_t)(crc << 1);
  }
  return crc;
}

uint16_t dxl_build(uint8_t* out, uint8_t id, uint8_t inst, const uint8_t* params, uint16_t n) {
  out[0] = 0xFF; out[1] = 0xFF; out[2] = 0xFD; out[3] = 0x00; out[4] = id;
  uint16_t k = 8;   // 5·6 = 길이, 7 = 명령
  out[7] = inst;
  for (uint16_t i = 0; i < n; i++) {
    out[k++] = params[i];
    // 명령·매개변수 안에 FF FF FD가 나오면 FD를 하나 더 넣는다(머리로 잘못 읽히지 않게)
    if (k >= 10 && out[k - 3] == 0xFF && out[k - 2] == 0xFF && out[k - 1] == 0xFD && (k - 3) >= 7) out[k++] = 0xFD;
  }
  const uint16_t len = (uint16_t)(k - 7 + 2);   // 명령 + 매개변수(채운 것까지) + CRC 2
  out[5] = (uint8_t)(len & 0xFF);
  out[6] = (uint8_t)(len >> 8);
  const uint16_t crc = dxl_crc16(0, out, k);
  out[k++] = (uint8_t)(crc & 0xFF);
  out[k++] = (uint8_t)(crc >> 8);
  return k;
}

int dxl_parse(const uint8_t* buf, uint16_t len, uint8_t* id, uint8_t* inst, uint8_t* params, uint16_t* n, uint16_t* used) {
  uint16_t i = 0;
  while (i + 4 <= len && !(buf[i] == 0xFF && buf[i + 1] == 0xFF && buf[i + 2] == 0xFD && buf[i + 3] == 0x00)) i++;
  if (i + 7 > len) return DXL_TIMEOUT;
  const uint16_t ln = (uint16_t)(buf[i + 5] | (buf[i + 6] << 8));
  if (ln < 3 || ln > DXL_MAX_PARAMS + 60) return DXL_BAD_PACKET;
  const uint16_t end = (uint16_t)(i + 7 + ln);
  if (end > len) return DXL_TIMEOUT;
  const uint16_t crc = (uint16_t)(buf[end - 2] | (buf[end - 1] << 8));
  if (dxl_crc16(0, buf + i, (uint16_t)(end - 2 - i)) != crc) return DXL_BAD_CRC;
  *id = buf[i + 4];
  *inst = buf[i + 7];
  uint16_t k = 0;
  for (uint16_t j = (uint16_t)(i + 8); j < end - 2; j++) {
    if (k >= DXL_MAX_PARAMS) return DXL_TOO_LONG;
    params[k++] = buf[j];
    // 채운 FD 빼기: 앞의 세 바이트(명령부터 센다)가 FF FF FD이고 다음이 FD면 건너뛴다
    if (j >= i + 9 && buf[j - 2] == 0xFF && buf[j - 1] == 0xFF && buf[j] == 0xFD && j + 1 < end - 2 && buf[j + 1] == 0xFD) j++;
  }
  *n = k;
  *used = end;
  return DXL_OK;
}

int Dxl2::send(uint8_t id, uint8_t inst, const uint8_t* params, uint16_t n) {
  if (n > DXL_MAX_PARAMS) return DXL_TOO_LONG;
  uint8_t buf[DXL_MAX_PARAMS + DXL_MAX_PARAMS / 3 + 16];
  const uint16_t len = dxl_build(buf, id, inst, params, n);
  hal.bus_write(buf, len);
  n_tx++;
  return DXL_OK;
}

void Dxl2::flush() {
  uint8_t junk[32];
  for (int k = 0; k < 16 && hal.bus_read(junk, sizeof(junk), 0) > 0; k++) {}
}

int Dxl2::recv(uint8_t want_id, uint8_t* params, uint16_t* n, uint8_t* err) {
  uint8_t id = 0;
  const int rc = recv_any(&id, params, n, err);
  if (rc != DXL_OK) return rc;
  return id == want_id ? DXL_OK : DXL_BAD_PACKET;
}

// 상태 패킷 하나를 받는다(머리 7바이트 → 나머지). params = 오류 바이트를 뺀 매개변수
int Dxl2::recv_any(uint8_t* id_out, uint8_t* params, uint16_t* n, uint8_t* err) {
  uint8_t buf[DXL_MAX_PARAMS + 16];
  uint16_t got = 0;
  const uint32_t t0 = hal.micros();
  while (got < 7) {
    const uint16_t r = hal.bus_read(buf + got, (uint16_t)(7 - got), timeout_us);
    got = (uint16_t)(got + r);
    if (got < 7 && (r == 0 || hal.micros() - t0 > timeout_us)) { n_timeout++; return DXL_TIMEOUT; }
  }
  if (!(buf[0] == 0xFF && buf[1] == 0xFF && buf[2] == 0xFD && buf[3] == 0x00)) return DXL_BAD_PACKET;
  const uint16_t ln = (uint16_t)(buf[5] | (buf[6] << 8));
  if (ln < 4 || 7u + ln > sizeof(buf)) return DXL_BAD_PACKET;
  while (got < 7 + ln) {
    const uint16_t r = hal.bus_read(buf + got, (uint16_t)(7 + ln - got), timeout_us);
    got = (uint16_t)(got + r);
    if (got < 7 + ln && (r == 0 || hal.micros() - t0 > 2 * timeout_us)) { n_timeout++; return DXL_TIMEOUT; }
  }
  uint8_t id, inst, p[DXL_MAX_PARAMS];
  uint16_t np, used;
  const int rc = dxl_parse(buf, got, &id, &inst, p, &np, &used);
  if (rc == DXL_BAD_CRC) n_crc++;
  if (rc != DXL_OK) return rc;
  if (inst != DXL_STATUS || np < 1) return DXL_BAD_PACKET;
  *id_out = id;
  n_rx++;
  if (err) *err = p[0];
  for (uint16_t i = 1; i < np; i++) params[i - 1] = p[i];
  *n = (uint16_t)(np - 1);
  return DXL_OK;
}

int Dxl2::ping(uint8_t id, uint16_t* model, uint8_t* fw_version) {
  send(id, DXL_PING, nullptr, 0);
  uint8_t p[DXL_MAX_PARAMS], err = 0;
  uint16_t n = 0;
  const int rc = recv(id, p, &n, &err);
  if (rc != DXL_OK) return rc;
  if (n < 3) return DXL_BAD_PACKET;
  if (model) *model = (uint16_t)(p[0] | (p[1] << 8));
  if (fw_version) *fw_version = p[2];
  return DXL_OK;
}

int Dxl2::read(uint8_t id, uint16_t addr, uint16_t len, uint8_t* out, uint8_t* err) {
  const uint8_t prm[4] = {(uint8_t)(addr & 0xFF), (uint8_t)(addr >> 8), (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  send(id, DXL_READ, prm, 4);
  uint8_t p[DXL_MAX_PARAMS], e = 0;
  uint16_t n = 0;
  const int rc = recv(id, p, &n, &e);
  if (err) *err = e;
  if (rc != DXL_OK) return rc;
  if (e & 0x7F) return DXL_SERVO_ERROR;
  if (n != len) return DXL_BAD_PACKET;
  for (uint16_t i = 0; i < len; i++) out[i] = p[i];
  return DXL_OK;
}

int Dxl2::write(uint8_t id, uint16_t addr, const uint8_t* data, uint16_t len, uint8_t* err) {
  uint8_t prm[2 + 32];
  if (len > 32) return DXL_TOO_LONG;
  prm[0] = (uint8_t)(addr & 0xFF);
  prm[1] = (uint8_t)(addr >> 8);
  for (uint16_t i = 0; i < len; i++) prm[2 + i] = data[i];
  send(id, DXL_WRITE, prm, (uint16_t)(2 + len));
  if (id == DXL_BROADCAST) return DXL_OK;
  uint8_t p[DXL_MAX_PARAMS], e = 0;
  uint16_t n = 0;
  const int rc = recv(id, p, &n, &e);
  if (err) *err = e;
  if (rc != DXL_OK) return rc;
  return (e & 0x7F) ? DXL_SERVO_ERROR : DXL_OK;
}

int Dxl2::reboot(uint8_t id) {
  send(id, DXL_REBOOT, nullptr, 0);
  uint8_t p[DXL_MAX_PARAMS], e = 0;
  uint16_t n = 0;
  return recv(id, p, &n, &e);
}

int Dxl2::sync_write(uint16_t addr, uint16_t len, const uint8_t* ids, const uint8_t* data, uint8_t n) {
  uint8_t prm[DXL_MAX_PARAMS];
  if (4u + (uint16_t)n * (1u + len) > sizeof(prm)) return DXL_TOO_LONG;
  prm[0] = (uint8_t)(addr & 0xFF); prm[1] = (uint8_t)(addr >> 8); prm[2] = (uint8_t)(len & 0xFF); prm[3] = (uint8_t)(len >> 8);
  uint16_t k = 4;
  for (uint8_t i = 0; i < n; i++) {
    prm[k++] = ids[i];
    for (uint16_t b = 0; b < len; b++) prm[k++] = data[(uint16_t)i * len + b];
  }
  return send(DXL_BROADCAST, DXL_SYNC_WRITE, prm, k);
}

int Dxl2::sync_read(uint16_t addr, uint16_t len, const uint8_t* ids, uint8_t n, uint8_t* out, uint8_t* ok, uint8_t* err) {
  uint8_t prm[4 + 32];
  if (n > 32) return DXL_TOO_LONG;
  prm[0] = (uint8_t)(addr & 0xFF); prm[1] = (uint8_t)(addr >> 8); prm[2] = (uint8_t)(len & 0xFF); prm[3] = (uint8_t)(len >> 8);
  for (uint8_t i = 0; i < n; i++) prm[4 + i] = ids[i];
  send(DXL_BROADCAST, DXL_SYNC_READ, prm, (uint16_t)(4 + n));
  for (uint8_t i = 0; i < n; i++) {
    ok[i] = 0;
    if (err) err[i] = 0;
  }
  // 서보는 목록의 순서대로 답한다. 하나가 빠지면 그 자리만 비고 다음 서보의 답이 온다 — 온 패킷의 ID로 자리를 찾는다
  int bad = 0;
  uint8_t i = 0;
  while (i < n) {
    uint8_t p[DXL_MAX_PARAMS], e = 0, id = 0;
    uint16_t np = 0;
    const int rc = recv_any(&id, p, &np, &e);
    if (rc == DXL_TIMEOUT) break;                 // 더 답하는 서보가 없다
    if (rc != DXL_OK) {                           // 깨진 패킷 — 누구 것인지 모른다. 남은 것을 버리고 이번 주기는 여기까지
      flush();
      bad++;
      break;
    }
    uint8_t k = i;
    while (k < n && ids[k] != id) k++;
    if (k == n) continue;                         // 목록에 없는 ID의 답은 버린다
    i = (uint8_t)(k + 1);
    if (err) err[k] = e;
    if (np == len && !(e & 0x7F)) {
      ok[k] = 1;
      for (uint16_t b = 0; b < len; b++) out[(uint16_t)k * len + b] = p[b];
    }
  }
  for (uint8_t k = 0; k < n; k++)
    if (!ok[k]) bad++;
  return bad ? DXL_TIMEOUT : DXL_OK;
}

}  // namespace fw
