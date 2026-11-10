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


def disc_cuts(P, sv: ServoMount, side: str, t: float) -> list:
    """혼('horn') 또는 아이들러('idler') 면에 붙는 두께 t 판의 구멍·자리."""
    g, fr = P.servo.geometry, P.frame
    s, ax = sv.base_axis("z")
    k = axis_index(ax)
    out_sign = s if side == "horn" else -s
    face = sv.point((0.0, 0.0, g.horn.face_z if side == "horn" else g.idler.face_z))
    f = face[k]
    outer = f + out_sign * t
    lo, hi = sorted((f, outer))
    e = _ext(P)
    pts = disc_hole_points(P, sv, side)
    cuts = [Prim.cyl(p, fr.horn_hole_d / 2, ax, lo - e, hi + e) for p in pts]
    cs = P.fasteners.m2_countersunk
    r_top = cs.head_d / 2 + P.print.fit_clearance
    depth = (r_top - fr.horn_hole_d / 2) / math.tan(math.radians(cs.angle / 2))
    for p in pts:
        q = list(p)
        cuts.append(Prim.cone(tuple(q), ax, outer + out_sign * e, r_top + e, outer - out_sign * depth,
                              fr.horn_hole_d / 2))
    if side == "horn":
        cuts.append(Prim.cyl(face, fr.hub_hole_d / 2, ax, lo - e, hi + e))
    else:
        cuts.append(Prim.cyl(face, fr.cap_recess_d / 2, ax, lo - e, hi + e))     # XL 마개 자리(뚫음)
    return cuts


def face_cuts(P, sv: ServoMount, face: str, t: float, seat: bool = True, xm: bool = False) -> list:
    """서보 옆·끝 면(face)에 붙는 두께 t 판의 나사 구멍과 머리 자리.

    xm=False: 냄비머리 자리 파기(남는 두께 frame_seat, XL 동봉 M2.6×5).
    xm=True(XM430 호환 서보): 남는 두께 frame_seat_xm까지 자리를 판 뒤 접시머리 자리(머리가 판 안에 묻힘).
    """
    fr = P.frame
    pts = face_holes(P, sv, face)
    s, ax = face_axis(sv, face)
    k = axis_index(ax)
    f = pts[0][k]
    outer = f + s * t
    lo, hi = sorted((f, outer))
    e = _ext(P)
    cuts = [Prim.cyl(p, fr.frame_hole_d / 2, ax, lo - e, hi + e) for p in pts]
    if xm:
        seat_t = fr.frame_seat_xm
        cs = P.fasteners.frame_csk
        r_top = cs.head_d / 2 + P.print.fit_clearance
        depth = (r_top - fr.frame_hole_d / 2) / math.tan(math.radians(cs.angle / 2))
        top = outer - s * (t - seat_t)                      # 자리 바닥(접시머리 윗면)
        if t > seat_t:
            a, b = sorted((outer + s * e, top))
            cuts += [Prim.cyl(p, r_top + e, ax, a, b) for p in pts]          # 원뿔 윗지름(r_top + e)과 같게 — 얇은 고리 안 남게
        cuts += [Prim.cone(p, ax, top + s * e, r_top + e, top - s * depth, fr.frame_hole_d / 2) for p in pts]
    elif seat and t > fr.frame_seat:
        a, b = sorted((outer + s * e, outer - s * (t - fr.frame_seat)))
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
