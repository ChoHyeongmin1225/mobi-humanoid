"""단계 5-1: 나사 목록(규격·수량·방향) — 부품의 빼는 형상(구멍·머리 자리)에서 뽑는다.

나사 하나 = Screw(머리가 앉는 출력 부품, 물리는 상대, 규격, 축·방향, 공구가 부품 밖으로 나오는 점).
- 혼·아이들러 판 구멍(frame.horn_hole_d): 서보 혼·아이들러 면의 PCD 자리와 맞는 구멍. XL430·XC430은 탭 4개(0·90·180·270°)만,
  XM430은 탭 8개를 쓴다(끼움 홈 방향의 구멍은 뚫지 않았다 — brackets.disc_cuts).
- 서보 옆·끝 면 구멍(frame.frame_hole_d): 서보 면의 프레임 구멍 자리와 맞는 구멍. 머리 자리(자리 파기·접시 자리)에서 남는 두께를 읽어
  나사 길이를 고른다(SPEC 9장 물림 규칙).
- M3(fasteners_m3.clear_d): 통과 구멍 + 맞은편 부품의 열압입 인서트(또는 OpenCR 받침).

    python -m cad.fasteners           # 표 출력 + out/reports/stage51_fasteners.json
"""
from __future__ import annotations

import json
import math
from collections import Counter
from dataclasses import asdict, dataclass

from cad import ROOT
from cad.params import load
from cad.parts.prim import XYZ, axis_index
from cad.parts.servo_mount import disc_hole_points, face_axis, face_holes

OUT = ROOT / "out" / "reports" / "stage51_fasteners.json"
TOL = 1e-3
FACES = ("+x", "-x", "+y", "-y", "+z")


@dataclass
class Screw:
    part: str            # 머리가 앉는 출력 부품
    into: str            # 물리는 상대(서보·면, 부품)
    kind: str            # disc | frame | m3
    spec: str            # BOM 규격 이름
    axis: str
    out: int             # 공구가 오는 쪽(머리 쪽) 방향 부호
    p_open: tuple        # 구멍 바깥 끝(공구가 부품 밖으로 나오는 점)
    p_seat: tuple        # 머리 자리 바닥(없으면 p_open)
    engage: float        # 물림 길이(mm)
    note: str = ""


def servo_kind(P, joint: str) -> str:
    """1호기 R3의 관절별 서보(XL430·XC430·XM430)."""
    o = P.stage3.options.R3
    for tail, kind in o.servos.items():
        if joint.endswith(tail):
            return kind
    return o.default


_KIND = [None]                     # inventory(kind_of=…)가 잠깐 바꿔 끼우는 서보 종류 함수(시뮬 변형마다 다른 서보 구성)


def _kind(P, joint: str) -> str:
    return _KIND[0](joint) if _KIND[0] is not None else servo_kind(P, joint)


def _line(c):
    """원기둥의 축 선: (축, 나머지 두 좌표), 구간 [lo, hi]."""
    k = axis_index(c.axis)
    other = tuple(round(v, 4) for i, v in enumerate(c.center) if i != k)
    return (c.axis, other), (c.center[k] - c.size[-1] / 2, c.center[k] + c.size[-1] / 2)


def _cone_line(c):
    k = axis_index(c.axis)
    other = tuple(round(v, 4) for i, v in enumerate(c.center) if i != k)
    return (c.axis, other), (c.center[k] - c.size[2] / 2, c.center[k] + c.size[2] / 2)


def _pt(key, v):
    ax, other = key
    k = axis_index(ax)
    p = list(other)
    p.insert(k, v)
    return tuple(float(x) for x in p)


def _index(parts):
    """부품마다 {축 선: {'반지름 이름': [(lo, hi), ...], 'cone': [...]}}."""
    out = {}
    for p in parts:
        if not p.printed:
            continue
        d = out.setdefault(p.name, {})
        for c in p.cut:
            if c.kind == "cyl":
                key, span = _line(c)
                d.setdefault(key, []).append((round(c.size[0], 3), span))
            elif c.kind == "cone":
                key, span = _cone_line(c)
                d.setdefault(key, []).append(("cone", span))
    return out


def _find(idx, axis, p, r, f):
    """점 p를 지나는 axis 방향 반지름 r 구멍이 좌표 f를 품는 부품과 구간."""
    k = axis_index(axis)
    key = (axis, tuple(round(v, 4) for i, v in enumerate(p) if i != k))
    hits = []
    for name, d in idx.items():
        for rr, (lo, hi) in d.get(key, []):
            if rr == round(r, 3) and lo - TOL <= f <= hi + TOL:
                hits.append((name, key, (lo, hi)))
    return hits


def _spans(idx, name, key, f=None, s=0, e=0.0):
    """부품 name의 축 선 key 위 빼는 형상들. f·s를 주면 좌표 f에서 s 방향 쪽에 있는 것만(같은 선 위 맞은편 판의 구멍을 뺀다)."""
    lst = idx[name].get(key, [])
    if f is None:
        return lst
    return [(r, (a, b)) for r, (a, b) in lst if (a >= f - e - TOL if s > 0 else b <= f + e + TOL)]


def disc_screws(P, parts, mounts, idx) -> list:
    fr, g = P.frame, P.servo.geometry
    e = P.print.fit_clearance
    out = []
    n = P.servo_xm430.horn_holes.count
    step = n // g.disc_holes.count
    for jn, sv in mounts.items():
        if not sv.horn_link:
            continue
        kind = _kind(P, jn)
        s, ax = sv.base_axis("z")
        k = axis_index(ax)
        for side in ("horn", "idler"):
            if side == "idler" and sv.idler_free:
                continue
            sgn = s if side == "horn" else -s
            pts = disc_hole_points(P, sv, side)
            f = pts[0][k]
            for i, p in enumerate(pts):
                hits = _find(idx, ax, p, fr.horn_hole_d / 2, f)
                if not hits:
                    continue
                if kind != "XM430" and i % step:
                    continue                                  # XL430·XC430: 탭은 0·90·180·270°만(45° 구멍은 비워 둔다)
                name, key, (lo, hi) = hits[0]
                t = (hi - lo) - 2 * e
                outer = f + sgn * t
                cones = [(a, b) for r, (a, b) in _spans(idx, name, key, f, sgn, e) if r == "cone"]
                seat_top = (max(b for _, b in cones) if sgn > 0 else min(a for a, _ in cones)) if cones else outer   # 접시머리 윗면(판 속에 묻힌 깊이 포함)
                seat = abs(seat_top - f) - (e if cones else 0.0)                 # 원뿔은 머리 윗면 밖으로 e만큼 뻗어 있다
                length = P.servo_xm430.screws.horn if kind == "XM430" else _pick_len(seat, P.servo.thread_engagement.horn_plate)
                eng = length - seat
                note = f"{kind} {'혼' if side == 'horn' else '아이들러'} 탭"
                if kind == "XM430" and eng > P.servo_xm430.horn_holes.depth_max - 0.3 + 1e-9:
                    note += " — 물림이 탭 깊이를 넘음"
                out.append(Screw(name, f"{jn} {side}", "disc", f"접시머리 M2×{length:g}", ax, sgn, _pt(key, outer + sgn * e),
                                 _pt(key, seat_top - sgn * e if cones else outer), round(eng, 2), note))
    return out


def _pick_len(seat: float, rng, lengths=(4, 5, 6, 8, 10)) -> float:
    """남는 두께 seat에서 물림이 범위 rng 안에 드는 가장 짧은 표준 길이."""
    for L in lengths:
        if rng[0] - 1e-9 <= L - seat <= rng[1] + 1e-9:
            return L
    return float("nan")                              # 맞는 표준 길이 없음 — 목록에 nan으로 남겨 검사가 잡는다


def frame_screws(P, parts, mounts, idx) -> list:
    fr = P.frame
    e = P.print.fit_clearance
    xm = P.servo_xm430
    out = []
    for jn, sv in mounts.items():
        kind = _kind(P, jn)
        for face in FACES:
            pts = face_holes(P, sv, face)
            s, ax = face_axis(sv, face)
            k = axis_index(ax)
            for p in pts:
                f = p[k]
                hits = _find(idx, ax, p, fr.frame_hole_d / 2, f)
                if not hits:
                    continue
                name, key, (lo, hi) = hits[0]
                spans = _spans(idx, name, key, f, s, e)
                far = max((b if s > 0 else -a) for _, (a, b) in spans)         # 가장 바깥 끝(부호 s 쪽)
                p_open = far if s > 0 else -far
                cb = [(a, b) for r, (a, b) in spans if r == round(fr.cbore_d / 2, 3)]
                cones = [(a, b) for r, (a, b) in spans if r == "cone"]
                if cones:                                                      # 접시머리 자리(XM 호환)
                    a, b = cones[0]
                    seat_top = b if s > 0 else a                               # 원뿔 넓은 끝 = 머리 윗면
                    seat = abs(seat_top - f)
                    csk = True
                elif cb:
                    a, b = cb[0]
                    inner = a if s > 0 else b
                    seat = abs(inner - f)
                    seat_top = inner
                    csk = False
                else:
                    seat = abs((hi if s > 0 else lo) - f) - e
                    seat_top = f + s * seat
                    csk = False
                if kind == "XM430":
                    length = xm.screws.frame
                    eng = length - seat
                    assert eng <= xm.frame_thread.depth_max - 0.3 + 1e-9, (jn, face, eng)
                    spec = f"{'접시머리' if csk else '둥근머리'} M2.5×{length:g}"
                    note = "XM430 M2.5 탭"
                else:
                    if csk:
                        length = _pick_len(seat, P.servo.thread_engagement.frame_hole)
                        spec = f"접시머리 태핑 M2.6×{length:g}"
                    else:
                        length = _pick_len(seat, P.servo.thread_engagement.frame_hole)
                        spec = f"둥근머리 태핑 M2.6×{length:g}" + ("(동봉)" if length == 5 else "")
                    eng = length - seat
                    note = f"{kind} Ø2.1 구멍"
                out.append(Screw(name, f"{jn} {face}", "frame", spec, ax, int(s), _pt(key, p_open), _pt(key, seat_top), round(eng, 2), note))
    return out


def m3_screws(P, parts, idx) -> list:
    m3 = P.fasteners_m3
    rc, ri = round(m3.clear_d / 2, 3), round(m3.insert.hole_d / 2, 3)
    ins = {}                                       # 축 선 → [(부품, lo, hi)]
    for name, d in idx.items():
        for key, lst in d.items():
            for r, (lo, hi) in lst:
                if r == ri:
                    ins.setdefault(key, []).append((name, lo, hi))
    out = []
    for name, d in idx.items():
        for key, lst in d.items():
            for r, (lo, hi) in lst:
                if r != rc:
                    continue
                mate = [(n, a, b) for n, a, b in ins.get(key, []) if n != name]
                cones = [(a, b) for rr, (a, b) in lst if rr == "cone"]
                if mate:
                    n2, a, b = min(mate, key=lambda m: min(abs(m[1] - hi), abs(m[2] - lo)))
                    s = -1 if (a + b) / 2 > (lo + hi) / 2 else 1          # 머리는 인서트 반대쪽
                    head = lo if s < 0 else hi
                    grip = abs(((a if s < 0 else b)) - head) - (0 if not cones else 0)
                    depth = abs(b - a)
                    into = f"{n2} 인서트"
                else:
                    s = -1 if "torso_back" in name else 1
                    head = lo if s < 0 else hi
                    grip, depth, into = abs(hi - lo), 0.0, "OpenCR 받침(너트)"
                clear_len = abs(hi - lo)
                length = _m3_len(clear_len, grip, depth, m3)
                out.append(Screw(name, into, "m3", f"{'접시머리' if cones else '둥근머리'} M3×{length:g}", key[0], s, _pt(key, head), _pt(key, head),
                                 round(length - clear_len, 2), "열압입 인서트" if mate else "기판 + 너트"))
    return out


def _m3_len(clear_len, grip, depth, m3, lengths=(6, 8, 10, 12, 16, 20, 25, 30, 35, 40)) -> float:
    """통과 구멍 길이 + 인서트 물림(인서트 길이의 절반 이상, 구멍 바닥은 넘지 않게). 너트 자리는 통과 길이 + 기판·너트."""
    if depth:
        lo, hi = clear_len + depth / 2, clear_len + depth
    else:
        lo, hi = clear_len + 1.6 + 2.4, clear_len + 1.6 + 2.4 + 4.0       # 기판 1.6 + 너트 2.4 ~ 조금 남게
    for L in lengths:
        if lo - 1e-9 <= L <= hi + 1e-9:
            return L
    return min(lengths, key=lambda L: abs(L - (lo + hi) / 2))


def inventory(P=None, kind_of=None, parts=None, mounts=None) -> list:
    """나사 목록. kind_of(관절 이름) → 'XL430'|'XC430'|'XM430'|…을 주면 그 서보 구성으로(안 주면 1호기 R3)."""
    from cad.assemblies import robot
    P = P or load()
    parts = parts if parts is not None else robot.part_list(P)
    mounts = mounts if mounts is not None else robot.all_mounts(P)
    idx = _index(parts)
    _KIND[0] = kind_of
    try:
        return disc_screws(P, parts, mounts, idx) + frame_screws(P, parts, mounts, idx) + m3_screws(P, parts, idx)
    finally:
        _KIND[0] = None


def screw_mass(P, s: Screw) -> float:
    """나사 하나의 질량(g, 어림 — params fastener_mass_g)."""
    fm = P.fastener_mass_g
    if s.kind == "disc":
        return float(fm.m2)
    if s.kind == "frame":
        return float(fm.frame)
    length = float(s.spec.split("×")[-1])
    return float(fm.m3_head) + float(fm.m3_per_mm) * length


def extras(P, kind_of=None, parts=None, mounts=None) -> list:
    """나사 말고 조립에 드는 부속 [(이름, 링크, 개수, 개당 g)]: 아이들러 세트, 열압입 인서트, 평행 핀, OpenCR 너트, 손나사."""
    from cad.assemblies import robot
    parts = parts if parts is not None else robot.part_list(P)
    mounts = mounts if mounts is not None else robot.all_mounts(P)
    fm, m3 = P.fastener_mass_g, P.fasteners_m3
    kind_of = kind_of or (lambda j: servo_kind(P, j))
    out = []
    with_idler = {s.into.split(" ")[0] for s in inventory(P, kind_of, parts, mounts) if s.kind == "disc" and s.into.endswith(" idler")}
    for jn, sv in mounts.items():
        if jn in with_idler:                               # 아이들러 판이 실제로 붙는 관절만(고관절 요·어깨 피치·목 팬은 혼 쪽만 쓴다)
            k = kind_of(jn)
            out.append((f"아이들러 세트({'HN12-I101' if k == 'XM430' else 'HN11-I101'})", sv.horn_link, 1, float(fm.idler.get(k, fm.idler.XL430))))
    ri = round(m3.insert.hole_d / 2, 3)
    r2 = round(P.fasteners.m2_insert.hole_d / 2, 3)
    rh = round(P.torso_parts.hub_board.screw.hole_d / 2, 3)
    rd = {round((P.torso_parts.split_dowel.d + P.torso_parts.split_dowel.press) / 2, 4)}
    for p in parts:
        if not p.printed:
            continue
        n_ins = sum(1 for c in p.cut if c.kind == "cyl" and round(c.size[0], 3) == ri)
        if n_ins:
            out.append(("M3 열압입 인서트", p.link, n_ins, float(fm.m3_insert)))
        n2 = sum(1 for c in p.cut if c.kind == "cyl" and round(c.size[0], 3) == r2)
        if n2:                                              # 스위치 모듈 받침 2개: M2 인서트 + 나일론 M2×5(나사 머리가 VIN·VOUT 납땜과 1.1 mm — 스스로 정한 것 47)
            out.append(("M2 열압입 인서트", p.link, n2, float(fm.m2_insert)))
            out.append(("나일론 둥근머리 M2×5(스위치 모듈)", p.link, n2, float(fm.m2_nylon)))
        n_hub = sum(1 for c in p.cut if c.kind == "cyl" and round(c.size[0], 3) == rh) if p.name == "torso_front" else 0
        if n_hub:                                           # 허브(만능기판) 받침 4개: 인서트 없이 M2×5가 받침에 직접(스스로 정한 것 49)
            out.append(("둥근머리 M2×5(허브)", p.link, n_hub, float(fm.m2)))
        n_dw = sum(1 for c in p.cut if c.kind == "cyl" and round(c.size[0], 4) in rd)
        if n_dw:
            out.append((f"평행 핀 Ø{P.torso_parts.split_dowel.d:g}×{P.torso_parts.split_dowel.length:g}", p.link, n_dw, float(fm.dowel)))
    out.append(("M3 너트(OpenCR)", "base_link", 4, float(fm.m3_nut)))
    out.append(("손나사 M3(아래 받침)", "head", 1, float(fm.thumb_screw)))
    return out


def mass_by_link(P, kind_of=None, parts=None, mounts=None) -> dict:
    """링크마다 나사 + 부속 질량(g)."""
    from cad.assemblies import robot
    parts = parts if parts is not None else robot.part_list(P)
    link = {p.name: p.link for p in parts}
    out = {}
    for s in inventory(P, kind_of, parts, mounts):
        out[link[s.part]] = out.get(link[s.part], 0.0) + screw_mass(P, s)
    for name, lk, n, g in extras(P, kind_of, parts, mounts):
        out[lk] = out.get(lk, 0.0) + n * g
    return out


def unmatched(P=None) -> dict:
    """나사 목록에 잡히지 않은 구멍(혼 판 45° 빈 구멍은 XL·XC에서 정상) — 빠뜨린 구멍 검사용."""
    from cad.assemblies import robot
    P = P or load()
    parts = robot.part_list(P)
    idx = _index(parts)
    fr, m3 = P.frame, P.fasteners_m3
    want = {round(fr.horn_hole_d / 2, 3): "disc", round(fr.frame_hole_d / 2, 3): "frame", round(m3.clear_d / 2, 3): "m3"}
    have = Counter((s.part, s.kind) for s in inventory(P))
    holes = Counter()
    for name, d in idx.items():
        for key, lst in d.items():
            for r, _ in lst:
                if r in want:
                    holes[(name, want[r])] += 1
    return {f"{n}:{k}": (holes[(n, k)], have.get((n, k), 0)) for (n, k) in holes if holes[(n, k)] != have.get((n, k), 0)}


def summary(screws) -> dict:
    c = Counter(s.spec for s in screws)
    return dict(sorted(c.items()))


def main():
    P = load()
    S = inventory(P)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({"screws": [asdict(s) for s in S], "summary": summary(S), "unmatched": unmatched(P)}, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    for k, v in summary(S).items():
        print(f"{v:4d}  {k}")
    print("구멍 수와 다른 부품(구멍, 나사):", unmatched(P))


if __name__ == "__main__":
    main()
