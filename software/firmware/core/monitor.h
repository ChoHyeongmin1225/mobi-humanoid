// 자기 충돌 감시(SPEC 6장) — sim/collision/monitor.py Monitor.check와 같은 판정. 새 목표 자세에서 부품 상자끼리 여유 안으로
// 가까워지면 그 목표를 버린다(부르는 쪽이 직전 목표를 유지하고 EVENT 9를 낸다). 표는 생성 헤더 gen/monitor_data.h.
// 순서: 관절 범위 → 링크 사슬의 정운동학 → 감시 쌍마다 굵은 상자 둘을 여유/2씩 부풀려 분리축 15개 검사 → 겹치면 그 쌍의 고운 요소
// 쌍마다 'and 상자 모두 겹침 그리고 union 상자 하나라도 겹침'이면 막는다.
#pragma once
#include "../gen/monitor_data.h"
#include "vec.h"

namespace fw {

enum { MON_OK = -1, MON_OUT_OF_RANGE = -2 };

struct Monitor {
  V3 lp[MON_NLINK];   // 링크 원점(mm, 몸통 기준)
  M3 lR[MON_NLINK];   // 링크 자세
  uint32_t coarse_tests = 0, fine_tests = 0;   // 마지막 검사에서 한 분리축 검사 수(계산량 가늠)

  // q: 관절 목표(rad, 펌웨어 관절 순서). → MON_OK(통과), MON_OUT_OF_RANGE(범위 밖), 아니면 막는 감시 쌍 번호(가장 앞의 것)
  int check(const float* q);
};

}  // namespace fw
