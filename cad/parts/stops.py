"""기구 정지턱(SPEC 9장, 2.1 답 3): 관절 범위 + 5°에서 출력물끼리 닿는 상자를 부품에 더한다.

상자 자리는 params `stops`(부품 이름 → 상자 목록, base 좌표 영점 자세)에 있고, 단계 2 MJCF에서 처음 닿는 각이 +5°가 되게
풀었다(tests/test_stage33.py가 다시 확인). 왼쪽·가운데 부품에만 적고 오른쪽은 거울상이 그대로 받는다.
"""
from __future__ import annotations

from cad.parts.prim import Part, Prim, union


DISABLED: set = set()           # 설계 도구가 다시 풀 부품(그 부품 정지턱을 빼고 모델을 만든다)


def stop_prims(P, name: str) -> list:
    if "stops" not in P or name not in P.stops or name in DISABLED:
        return []
    return [Prim.box(tuple(a), tuple(b)) for a, b in P.stops[name]]


def with_stops(P, part: Part) -> Part:
    """정지턱 상자를 더한 부품. 정밀 형상 함수가 있는 부품(아래팔)은 그 형상에 상자를 더한다."""
    extra = stop_prims(P, part.name)
    if not extra:
        return part
    fn = part.solid_fn
    solid_fn = None
    if fn is not None:
        def solid_fn(fn=fn, extra=tuple(extra)):
            return union([fn(), *(p.solid() for p in extra)])
    return Part(part.name, part.link, list(part.add) + extra, part.cut, part.kind, part.printed, part.print_up,
                part.collide, part.mass, solid_fn, part.note)

