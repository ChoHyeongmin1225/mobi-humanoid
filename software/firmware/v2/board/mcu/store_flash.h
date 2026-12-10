// 꺼져도 남는 작은 값(코어의 store — 27바이트): 플래시 storage_partition의 마지막 쪽에 기록을 이어 쓴다.
// 기록 48바이트 = 표시 'M2' · 길이 · 0 · 일련번호 u32 · 값(최대 36) · CRC16 · 채움. 쪽이 차면 지우고 처음부터.
// STM32U5 플래시는 16바이트 단위로만 쓰고, 한 번 쓴 칸은 지우기 전에 다시 쓰지 않는다.
#pragma once
#include <stdint.h>

struct FlashStore {
  static const uint16_t MAX = 36;
  bool ok = false;             // 칸을 열었는가
  uint32_t page_off = 0;       // 파티션 안의 쪽 시작
  int next = 0;                // 다음에 쓸 기록 번호
  uint32_t seq = 0;
  uint32_t n_write = 0, n_erase = 0, n_fail = 0;

  bool begin();                                  // 파티션을 열고 마지막 기록을 찾는다
  bool read(uint8_t* p, uint16_t n);             // 마지막 기록(길이가 n과 같을 때만)
  bool write(const uint8_t* p, uint16_t n);
};
