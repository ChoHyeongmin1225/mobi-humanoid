"""브래킷 공통: 혼·아이들러 판 구멍, 서보 면 판 구멍, 서보·혼 부품.

나사 규칙(SPEC 9장, params frame):
- 혼·아이들러 판(두께 frame.plate): PCD 16 위 45° 간격 8구멍, 바깥 면에 접시머리 자리 → 머리가 판 안에 묻힌다.
  XL430 = 접시머리 M2 × (판 + 3.0)(탭 4개), XM430 = 접시머리 M2 × (판 + 2.0)(탭 8개).
- 혼 쪽 판 가운데는 돌기 구멍(hub_hole_d, XM 가운데 나사 머리도 지남), 아이들러 쪽 판은 XL 마개 홈.
- 서보 옆·끝 면 판: frame_hole_d 통과 구멍 + 바깥 면 자리 파기(남는 두께 frame_seat).
  XL430 = 동봉 M2.6×5 태핑(물림 3.0), XM430 = M2.5×4(물림 2.0).
"""
from __future__ import annotations

import math

from build123d import Location, Plane

from cad.parts import xl430
from cad.parts.prim import Part, Prim, axis_index
from cad.parts.servo_mount import (ServoMount, body_prim, disc_hole_points, face_axis, face_holes, horn_prims,
                                   idler_prims)


def _ext(P):
    """관통 구멍을 판 밖으로 조금 더 뻗는 길이(면이 겹쳐 남는 얇은 막을 없앤다)."""
    return P.print.fit_clearance


def groove_dir(P, sv: ServoMount):
    """끼움 홈 방향(base 좌표 영점 자세의 벡터, 판 면 안) — params frame.slide_groove.dir의 관절 이름(왼쪽·가운데). 없으면 None."""
    sg = P.frame.get("slide_groove")
    if not sg or sv.idler_free:
        return None
    d = sg.dir.get(sv.name)
    return None if d is None else tuple(float(v) for v in d)


def disc_cuts(P, sv: ServoMount, side: str, t: float, over: float = 0.0) -> list:
    """혼('horn') 또는 아이들러('idler') 면에 붙는 두께 t 판의 구멍·자리.
    over: 판 바깥 면 위에 덧붙은 것(정지턱 덧살 등)의 두께 — 그만큼 머리 자리를 바깥으로 더 뚫는다(덧붙은 살이 나사 머리를 덮지 않게, v0.18).

    v0.16(단계 5-1): 양쪽을 잡는 관절의 판 안쪽 면에는 혼 가운데 돌기·아이들러 마개가 지나가는 끼움 홈(막힌 홈)을 판다 — 한 덩어리 U자
    링크를 서보 옆에서 밀어 넣을 수 있게(ROBOTIS 힌지 프레임은 귀 끝을 터서 지나가게 한다). 홈 방향의 나사 구멍은 뚫지 않는다.
    판이 plate_xm보다 두꺼우면(어깨 피치 혼 판 4.0) 접시머리 자리를 frame.plate 두께까지 내려 파 같은 길이의 나사를 쓴다."""
    g, fr = P.servo.geometry, P.frame
    s, ax = sv.base_axis("z")
    k = axis_index(ax)
    out_sign = s if side == "horn" else -s
    face = sv.point((0.0, 0.0, g.horn.face_z if side == "horn" else g.idler.face_z))
    f = face[k]
    outer = f + out_sign * t
    lo, hi = sorted((f, outer))
    e = _ext(P)
    u = groove_dir(P, sv)
    pts = disc_hole_points(P, sv, side)
    if u is not None:                                       # 홈 방향 위의 구멍은 뺀다(홈 위 남는 판이 얇아 머리 자리가 뚫린다)
        pts = [p for p in pts if not _along(p, face, u)]
    cuts = [Prim.cyl(p, fr.horn_hole_d / 2, ax, lo - e, hi + e) for p in pts]
    cs = P.fasteners.m2_countersunk
    r_top = cs.head_d / 2 + P.print.fit_clearance
    depth = (r_top - fr.horn_hole_d / 2) / math.tan(math.radians(cs.angle / 2))
    sink = max(t - fr.plate, 0.0) if t > fr.plate_xm else 0.0   # 두꺼운 판: 머리 자리를 이만큼 내려 판다
    top = outer - out_sign * sink
    for p in pts:
        q = list(p)
        if sink:
            a, b = sorted((outer + out_sign * e, top))
            cuts.append(Prim.cyl(tuple(q), r_top + e, ax, a, b))
        cuts.append(Prim.cone(tuple(q), ax, top + out_sign * e, r_top + e, top - out_sign * depth,
                              fr.horn_hole_d / 2))
        if over > 0:
            a_, b_ = sorted((outer - out_sign * e, outer + out_sign * (over + e)))
            cuts.append(Prim.cyl(tuple(q), r_top + e, ax, a_, b_))
    if side == "horn":
        cuts.append(Prim.cyl(face, fr.hub_hole_d / 2, ax, lo - e, hi + e))
    else:
        cuts.append(Prim.cyl(face, fr.cap_recess_d / 2, ax, lo - e, hi + e))     # XL 마개 자리(뚫음)
    if u is not None:
        sg = P.frame.slide_groove
        if side == "horn":
            h = g.horn.hub_top_z - g.horn.face_z
            if any(sv.name.endswith(j) for j in P.servo.xm430_ready):
                h = max(h, sg.xm_hub_h)
            w = fr.hub_hole_d
        else:
            h = g.idler.face_z - g.idler.cap_top_z
            w = fr.cap_recess_d
        d = h + sg.clearance
        ln = fr.disc_r + sg.reach
        c = [face[i] + u[i] / _norm(u) * ln / 2 for i in range(len(face))]
        c[k] = f + out_sign * (d - e) / 2
        cuts.append(Prim.obox(tuple(c), u, ax, ln, w, d + e))
        cs_ = sg.get("cable_slit")
        if side == "idler" and cs_ and any(sv.name.endswith(j) for j in cs_.joints):
            # v0.16(스스로 정한 것 46): 케이블이 아이들러 속 빈 축으로 지나는 관절 — 홈 가운데를 판 두께 끝까지 뚫는 틈.
            # 마개 가운데로 나온 케이블이 링크를 홈 방향으로 밀어 넣을 때 이 틈으로 지나간다(막힌 홈이면 판 살에 걸린다)
            c2 = list(c)
            c2[k] = (f + outer) / 2
            cuts.append(Prim.obox(tuple(c2), u, ax, ln, float(cs_.w), t + 2 * e))
    return cuts


def _norm(v) -> float:
    return math.sqrt(sum(x * x for x in v))


def _along(p, o, u) -> bool:
    """점 p가 o에서 u 방향 반직선 위에 있는가(끼움 홈 가운데 선 위의 구멍)."""
    v = [a - b for a, b in zip(p, o)]
    n = _norm(v) * _norm(u)
    return n > 0 and sum(a * b for a, b in zip(v, u)) / n > math.cos(math.radians(P_ALONG_DEG))


P_ALONG_DEG = 1                                             # 같은 방향으로 보는 각(°)


def face_cuts(P, sv: ServoMount, face: str, t: float, seat: bool = True, xm: bool = False, over: float = 0.0, part: str | None = None) -> list:
    """서보 옆·끝 면(face)에 붙는 두께 t 판의 나사 구멍과 머리 자리.

    xm=False: 냄비머리 자리 파기(남는 두께 frame_seat, XL 동봉 M2.6×5).
    xm=True(XM430 호환 서보): 남는 두께 frame_seat_xm까지 자리를 판 뒤 접시머리 자리(머리가 판 안에 묻힘).
    over: 판 바깥 면 위에 덧붙은 것(정지턱 받침 등)까지 머리 자리를 더 뚫는 길이.
    part: 부품 이름을 주면 그 부품의 정지턱·가드 상자가 머리 길을 덮는 구멍은 뚫지 않는다(나사를 뺀다 — 단계 5-1).
    """
    from cad.parts.stops import covered
    fr = P.frame
    pts = face_holes(P, sv, face)
    s, ax = face_axis(sv, face)
    k = axis_index(ax)
    f = pts[0][k]
    outer = f + s * t
    if part is not None:
        head_r = (P.fasteners.frame_csk.head_d if xm else fr.cbore_d) / 2
        pts = [p for p in pts if not covered(P, part, p, ax, s, outer, head_r)]
        if not pts:
            return []
    lo, hi = sorted((f, outer))
    e = _ext(P)
    eo = e + over                                           # 바깥 면 쪽 끝만 더 뻗는다(덧붙은 받침·탭을 지나게)
    cuts = [Prim.cyl(p, fr.frame_hole_d / 2, ax, lo - e, hi + e) for p in pts]
    if xm:
        seat_t = fr.frame_seat_xm
        cs = P.fasteners.frame_csk
        r_top = cs.head_d / 2 + P.print.fit_clearance
        depth = (r_top - fr.frame_hole_d / 2) / math.tan(math.radians(cs.angle / 2))
        top = outer - s * (t - seat_t)                      # 자리 바닥(접시머리 윗면)
        if t > seat_t:
            a, b = sorted((outer + s * eo, top))
            cuts += [Prim.cyl(p, r_top + e, ax, a, b) for p in pts]          # 원뿔 윗지름(r_top + e)과 같게 — 얇은 고리 안 남게
        cuts += [Prim.cone(p, ax, top + s * e, r_top + e, top - s * depth, fr.frame_hole_d / 2) for p in pts]
    elif seat and t > fr.frame_seat:
        a, b = sorted((outer + s * eo, outer - s * (t - fr.frame_seat)))
        cuts += [Prim.cyl(p, fr.cbore_d / 2, ax, a, b) for p in pts]
    return cuts


def face_coord(P, sv: ServoMount, face: str) -> tuple[float, float, str]:
    """면의 base 좌표값, 바깥 방향 부호, 축."""
    s, ax = face_axis(sv, face)
    return face_holes(P, sv, face)[0][axis_index(ax)], s, ax


def servo_parts(P, sv: ServoMount, mass: float | None = None) -> list:
    """서보 몸체(몸체 링크)와 혼·아이들러(혼 링크) 부품. 형상은 단계 0 모델을 옮긴 것."""
    eps = P.print.fit_clearance
    loc = Location(Plane(origin=sv.origin, x_dir=tuple(sv.vec("x")), z_dir=tuple(sv.vec("z"))))

    def body_solid():
        return loc * xl430.model(P)
    m = P.servo.mass if mass is None else mass
    parts = [Part(f"{sv.name}_servo", sv.link, [body_prim(P, sv)], kind="servo", printed=False, mass=m,
                  solid_fn=body_solid)]
    if sv.horn_link:
        parts.append(Part(f"{sv.name}_horn", sv.horn_link, horn_prims(P, sv, eps), kind="horn", printed=False,
                          mass=0.0, solid_fn=lambda: None))
        idl = sv.link if sv.idler_free else sv.horn_link
        parts.append(Part(f"{sv.name}_idler", idl, idler_prims(P, sv, eps), kind="horn", printed=False, mass=0.0,
                          solid_fn=lambda: None))
    return parts
