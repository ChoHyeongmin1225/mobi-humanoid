#include "store_flash.h"

#include <string.h>
#include <zephyr/storage/flash_map.h>

#include "board_config.h"
#include "src/core/proto.h"

static const struct flash_area* fa = nullptr;
static const int NREC = MOBI_STORE_PAGE / MOBI_STORE_REC;

static bool blank(const uint8_t* b) {
  for (uint32_t i = 0; i < MOBI_STORE_REC; i++)
    if (b[i] != 0xFF) return false;
  return true;
}

// 온전한 기록이면 true
static bool valid(const uint8_t* b) {
  if (b[0] != 'M' || b[1] != '2' || b[2] > FlashStore::MAX) return false;
  const uint16_t n = (uint16_t)(8 + b[2]);
  const uint16_t c = fw2::proto_crc16(0, b, n);
  return b[n] == (uint8_t)c && b[n + 1] == (uint8_t)(c >> 8);
}

bool FlashStore::begin() {
  ok = false;
  if (flash_area_open(PARTITION_ID(storage_partition), &fa) != 0 || !fa) return false;
  if (fa->fa_size < MOBI_STORE_PAGE) return false;
  page_off = (uint32_t)fa->fa_size - MOBI_STORE_PAGE;   // 마지막 쪽(STM32U5 쪽 = 8 KB)
  next = NREC;
  uint8_t b[MOBI_STORE_REC];
  for (int i = 0; i < NREC; i++) {
    if (flash_area_read(fa, page_off + i * MOBI_STORE_REC, b, sizeof(b)) != 0) return false;
    if (blank(b)) {
      next = i;
      break;
    }
    if (valid(b)) seq = (uint32_t)(b[4] | (b[5] << 8) | (b[6] << 16) | ((uint32_t)b[7] << 24));
  }
  ok = true;
  return true;
}

bool FlashStore::read(uint8_t* p, uint16_t n) {
  if (!ok) return false;
  uint8_t b[MOBI_STORE_REC];
  for (int i = next - 1; i >= 0; i--) {                 // 뒤에서부터 온전한 것 하나
    if (flash_area_read(fa, page_off + i * MOBI_STORE_REC, b, sizeof(b)) != 0) return false;
    if (valid(b) && b[2] == n) {
      memcpy(p, b + 8, n);
      return true;
    }
  }
  return false;
}

bool FlashStore::write(const uint8_t* p, uint16_t n) {
  if (!ok || n > MAX) return false;
  if (next >= NREC) {                                   // 쪽이 찼다 — 지우고 처음부터(마지막 값은 아래에서 다시 쓴다)
    if (flash_area_erase(fa, page_off, MOBI_STORE_PAGE) != 0) {
      n_fail++;
      return false;
    }
    n_erase++;
    next = 0;
  }
  uint8_t b[MOBI_STORE_REC];
  memset(b, 0xFF, sizeof(b));
  seq++;
  b[0] = 'M';
  b[1] = '2';
  b[2] = (uint8_t)n;
  b[3] = 0;
  for (int i = 0; i < 4; i++) b[4 + i] = (uint8_t)(seq >> (8 * i));
  memcpy(b + 8, p, n);
  const uint16_t c = fw2::proto_crc16(0, b, (uint16_t)(8 + n));
  b[8 + n] = (uint8_t)c;
  b[9 + n] = (uint8_t)(c >> 8);
  const int at = next++;                                // 실패해도 그 칸은 건너뛴다(반쯤 쓴 칸에 다시 쓰지 않게)
  if (flash_area_write(fa, page_off + at * MOBI_STORE_REC, b, sizeof(b)) != 0) {
    n_fail++;
    return false;
  }
  n_write++;
  return true;
}
