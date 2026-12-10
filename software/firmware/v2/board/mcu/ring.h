// 한 스레드가 넣고 다른 한 스레드가 빼는 바이트 고리(잠금 없음). 크기는 2의 거듭제곱
#pragma once
#include <stdint.h>

template <uint32_t N>
struct ByteRing {
  static_assert((N & (N - 1)) == 0, "N은 2의 거듭제곱");
  uint8_t buf[N];
  uint32_t head = 0;   // 넣는 쪽만 쓴다
  uint32_t tail = 0;   // 빼는 쪽만 쓴다
  uint32_t dropped = 0;

  // 다 들어갈 때만 넣는다(프레임이 반만 들어가지 않게). 넣었으면 true
  bool push(const uint8_t* p, uint32_t n) {
    const uint32_t h = head, t = __atomic_load_n(&tail, __ATOMIC_ACQUIRE);
    if (N - (h - t) < n) {
      dropped += n;
      return false;
    }
    for (uint32_t i = 0; i < n; i++) buf[(h + i) & (N - 1)] = p[i];
    __atomic_store_n(&head, h + n, __ATOMIC_RELEASE);
    return true;
  }

  // 있는 만큼(최대 n) 뺀다
  uint32_t pop(uint8_t* p, uint32_t n) {
    const uint32_t t = tail, h = __atomic_load_n(&head, __ATOMIC_ACQUIRE);
    uint32_t k = h - t;
    if (k > n) k = n;
    for (uint32_t i = 0; i < k; i++) p[i] = buf[(t + i) & (N - 1)];
    __atomic_store_n(&tail, t + k, __ATOMIC_RELEASE);
    return k;
  }
};
