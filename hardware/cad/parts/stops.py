"""기구 정지턱(SPEC 9장, 2.1 답 3): 관절 범위 + 5°에서 출력물끼리 닿는 상자를 부품에 더한다.

상자 자리는 params `stops`(부품 이름 → 상자 목록, base 좌표 영점 자세)에 있고, 단계 2 MJCF에서 처음 닿는 각이 +5°가 되게
풀었다(tests/test_stage33.py가 다시 확인). 왼쪽·가운데 부품에만 적고 오른쪽은 거울상이 그대로 받는다.
"""
from __future__ import annotations

from cad.parts.prim import Part, Prim, union


DISABLED: set = set()           # 설계 도구가 다시 풀 부품(그 부품 정지턱을 빼고 모델을 만든다)


def guard_entries(P, name: str) -> list:
    """고관절 롤 서보 가드(SPEC v1.13 8장 고관절, params leg.hip_roll_guard)의 상자 — 롤 링크 가드와 발목 묶음 범퍼, 두 다리 사이 막이.
    정지턱과 같은 방법(출력물끼리 먼저 닿는 상자, 같은 설계 하중)으로 보므로 그 부품의 정지턱 상자 뒤에 붙인다."""
    if "hip_roll_guard" not in P or not bool(P.leg.get("hip_roll_guard", False)) or name in DISABLED:
        return []
    # v0.15 4차: '<부품>_top' = 두 다리 사이 막이(롤 서보 안쪽 옆판 윗 끝) — 가드 상자 뒤에 붙는다
    return list(P.hip_roll_guard.get(name, ()) or ()) + list(P.hip_roll_guard.get(name + "_top", ()) or ())


def stop_prims(P, name: str) -> list:
    """상자 [[lo], [hi]] 또는 둥근 모서리 원기둥 {cyl: [x, y, z], r, axis, span: [lo, hi]}(닿는 모서리를 둥글린 곳 — MJCF에도 같은 모양).
    v0.13: 그 뒤에 고관절 롤 서보 가드 상자(guard_entries)를 붙인다."""
    if "stops" not in P or name not in P.stops or name in DISABLED:
        return []
    out = []
    for e in list(P.stops[name]) + guard_entries(P, name):
        if isinstance(e, dict) or hasattr(e, "cyl"):
            out.append(Prim.cyl(tuple(e["cyl"]), float(e["r"]), str(e["axis"]), float(e["span"][0]), float(e["span"][1])))
        else:
            a, b = e
            out.append(Prim.box(tuple(a), tuple(b)))
    return out


def covered(P, name: str, p, axis: str, sign: float, start: float, r: float) -> bool:
    """부품 name의 정지턱·가드 상자가 나사 머리 길을 덮는가 — 점 p를 지나는 axis 방향 선에서 좌표 start보다 sign 쪽에 있고,
    나머지 두 축으로 반지름 r 원과 겹치는 상자가 있으면 True(단계 5-1: 3.7에서 붙인 덩어리가 나사 자리를 덮은 곳을 찾는다)."""
    k = "xyz".index(axis)
    for q in stop_prims(P, name):
        if q.kind != "box":
            continue
        lo, hi = q.bounds()
        if (hi[k] <= start) if sign > 0 else (lo[k] >= start):
            continue
        d2 = 0.0
        for i in range(len(lo)):
            if i == k:
                continue
            d = max(lo[i] - p[i], 0.0, p[i] - hi[i])
            d2 += d * d
        if d2 < r * r:
            return True
    return False


def _rounded(P, prims: list, r: float, keep_z: float, keep_y: float):
    """붙인 상자들의 합을 한 덩어리로 보고 모서리를 r로 둥글린다(STL만 — MJCF는 상자 그대로라 보수적).
    덮개 윗면(z = keep_z)·몸통 옆벽 바깥 면(|y| = keep_y)에 놓인 모서리(그 면에 붙는 곳)와 원기둥(이미 둥근 닿는 모서리) 둘레
    이음 모서리는 둔다. 실패하면 상자마다 둥글린다."""
    from build123d import fillet
    eps, tol = float(P.stop_fillet.eps), float(P.stop_fillet.mount_tol)
    body = union(p.solid() for p in prims)
    cyls = [p for p in prims if p.kind == "cyl"]

    def keep(e):
        c = e.center()
        for q in cyls:
            k = "xyz".index(q.axis)
            pc = [c.X, c.Y, c.Z]
            if sum((pc[i] - q.center[i]) ** 2 for i in range(len(pc)) if i != k) <= (q.size[0] + r) ** 2:
                return True
        bb = e.bounding_box()
        if abs(bb.min.Z - keep_z) < tol and abs(bb.max.Z - keep_z) < tol:
            return True
        return abs(abs(bb.min.Y) - keep_y) < tol and abs(abs(bb.max.Y) - keep_y) < tol
    try:
        return fillet([e for e in body.edges() if not keep(e)], radius=r)
    except Exception:                                    # build123d가 못 둥글리면 상자마다
        out = []
        for p in prims:
            sol = p.solid()
            if p.kind == "box":
                rr = min(r, min(p.size) / 2 - eps)
                sol = fillet(sol.edges(), radius=rr) if rr > 0 else sol
            out.append(sol)
        return union(out)


def with_stops(P, part: Part) -> Part:
    """정지턱 상자를 더한 부품. 정밀 형상 함수가 있는 부품(아래팔)은 그 형상에 상자를 더한다.
    params stop_round[부품] = {r, skip}면 앞 skip개를 뺀 정지턱(어깨 막이)의 모서리를 r로 둥글린다(SPEC v1.5 3.3 답 1)."""
    extra = stop_prims(P, part.name)
    if not extra:
        return part
    rnd = P.stop_round.get(part.name) if "stop_round" in P else None
    fn = part.solid_fn
    solid_fn = None
    if rnd is not None:
        k, r, kz, ky = int(rnd["skip"]), float(rnd["r"]), float(rnd["keep_z"]), float(rnd["keep_y"])

        def solid_fn(part=part, plain=tuple(extra[:k]), rounded=tuple(extra[k:]), r=r, kz=kz, ky=ky):
            base = part.solid
            return union([base, *(p.solid() for p in plain), _rounded(P, list(rounded), r, kz, ky)])
    elif fn is not None:
        def solid_fn(fn=fn, extra=tuple(extra)):
            return union([fn(), *(p.solid() for p in extra)])
    return Part(part.name, part.link, list(part.add) + extra, part.cut, part.kind, part.printed, part.print_up,
                part.collide, part.mass, solid_fn, part.note, support_under=part.support_under)
