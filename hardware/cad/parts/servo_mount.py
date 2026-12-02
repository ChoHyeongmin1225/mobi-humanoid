"""서보 하나를 로봇에 놓는 자리(STEP 좌표 → base 좌표)와, 브래킷을 그릴 때 쓰는 면·구멍·케이블 홈.

STEP 좌표(cad/parts/xl430.py와 같음): 원점 = 출력축 위·몸체 두께 가운데, +z = 혼 쪽, +y = 축에서 가까운 끝면,
x = 폭. 놓는 방향 R은 STEP x·y·z 축이 base에서 가리키는 방향을 '+x', '-z'처럼 적은 것(회전만, det = +1).

서보 몸체는 body 링크에, 혼(과 아이들러)은 horn 링크에 붙는다. 어깨 피치·목 팬처럼 혼 쪽만 쓰는 관절은
idler_free = True 로 두고 아이들러를 몸체 링크에 둔다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from cad.parts.prim import XYZ, Prim, axis_index

_UNIT = {f"{s}{a}": (1.0 if s == "+" else -1.0, a) for s in "+-" for a in XYZ}


@dataclass(frozen=True)
class ServoMount:
    name: str
    link: str            # 몸체가 붙은 링크
    horn_link: str | None
    origin: tuple        # STEP 원점의 base 좌표
    R: tuple             # STEP x, y, z → base 방향('+x' 꼴)
    idler_free: bool = False

    # ---- 좌표 바꾸기 ----
    def vec(self, step_axis: str) -> np.ndarray:
        s, a = _UNIT[self.R[axis_index(step_axis)]]
        v = np.zeros(len(XYZ))
        v[axis_index(a)] = s
        return v

    def base_axis(self, step_axis: str) -> tuple[float, str]:
        """STEP 축 → (부호, base 축 이름)."""
        return _UNIT[self.R[axis_index(step_axis)]]

    def point(self, p) -> tuple:
        o = np.asarray(self.origin, float)
        q = o + sum(float(c) * self.vec(a) for c, a in zip(p, XYZ))
        return tuple(float(v) for v in q)

    def box(self, lo, hi) -> Prim:
        """STEP 좌표 상자 → base 상자(축 정렬)."""
        return Prim.box(self.point(lo), self.point(hi))

    def cyl(self, r, z0, z1, xy=(0.0, 0.0)) -> Prim:
        """STEP z축(출력축) 방향 원기둥 → base."""
        s, a = self.base_axis("z")
        c0 = self.point((xy[0], xy[1], z0))
        c1 = self.point((xy[0], xy[1], z1))
        k = axis_index(a)
        return Prim.cyl(c0, r, a, c0[k], c1[k])

    def mirrored(self, name: str, link: str, horn_link: str | None) -> "ServoMount":
        """오른쪽 짝: y를 뒤집고 STEP x를 뒤집어 회전을 유지한다(몸체·구멍은 x 대칭)."""
        x, y, z = self.origin

        def flip(d):
            return ("-" if d[0] == "+" else "+") + d[1]
        Rx, Ry, Rz = self.R
        Rx = flip(Rx)
        Ry, Rz = (flip(Ry) if Ry[1] == "y" else Ry), (flip(Rz) if Rz[1] == "y" else Rz)
        Rx = flip(Rx) if Rx[1] == "y" else Rx
        return ServoMount(name, link, horn_link, (x, -y, z), (Rx, Ry, Rz), self.idler_free)


def dims(P):
    sw, sl, sd = P.servo.body
    g = P.servo.geometry
    return sw, sl, sd, g.axis_to_top, sl - g.axis_to_top


def body_prim(P, sv: ServoMount) -> Prim:
    sw, sl, sd, a, b = dims(P)
    return sv.box((-sw / 2, -b, -sd / 2), (sw / 2, a, sd / 2))


def horn_prims(P, sv: ServoMount, eps: float) -> list:
    """혼 판 + 가운데 돌기(XL430). 혼 판은 몸체 면에서 eps 띄워 몸체와 겹치지 않게."""
    sw, sl, sd, a, b = dims(P)
    h = P.servo.geometry.horn
    return [sv.cyl(h.d / 2, sd / 2 + eps, h.face_z), sv.cyl(h.hub_d / 2, h.face_z, h.hub_top_z)]


def idler_prims(P, sv: ServoMount, eps: float) -> list:
    sw, sl, sd, a, b = dims(P)
    i = P.servo.geometry.idler
    return [sv.cyl(i.d / 2, i.face_z, -sd / 2 - eps), sv.cyl(i.cap_d / 2, i.cap_top_z, i.face_z)]


def disc_hole_points(P, sv: ServoMount, side: str) -> list:
    """혼('horn') 또는 아이들러('idler') 판의 나사 구멍 자리(PCD 위 45° 간격 8개) — base 좌표."""
    g = P.servo.geometry
    pcd = g.disc_holes.pcd
    n = P.servo_xm430.horn_holes.count
    z = g.horn.face_z if side == "horn" else g.idler.face_z
    return [sv.point((pcd / 2 * math.cos(2 * math.pi * k / n), pcd / 2 * math.sin(2 * math.pi * k / n), z))
            for k in range(n)]


def face_holes(P, sv: ServoMount, face: str) -> list:
    """프레임 나사 구멍 자리(base 좌표). face = '+x','-x'(옆면), '-y'(먼 끝면), '+y'(가까운 끝면), '+z'(혼 쪽 면)."""
    sw, sl, sd, a, b = dims(P)
    m = P.servo.geometry.mount_holes
    if face in ("+x", "-x"):
        x = sw / 2 if face == "+x" else -sw / 2
        return [sv.point((x, y, z)) for y, z in m.side_yz]
    if face == "-y":
        return [sv.point((x, -b, z)) for x, z in m.bottom_xz]
    if face == "+y":
        return [sv.point((x, a, z)) for x, z in m.top_xz]
    if face == "+z":
        return [sv.point((x, y, sd / 2)) for x, y in m.front_xy]
    raise ValueError(face)


def face_axis(sv: ServoMount, face: str) -> tuple[float, str]:
    """STEP 면 방향('+x' 등) → (부호, base 축)."""
    s, a = sv.base_axis(face[1])
    return (s if face[0] == "+" else -s), a


def cable_cuts(P, sv: ServoMount, reach: float) -> list:
    """양 옆면(±x)의 케이블 홈 자리를 판에서 따 내는 상자(옆면 바깥 reach까지)."""
    sw, sl, sd, a, b = dims(P)
    w = P.servo.geometry.cable_window
    m = P.frame.cable_margin
    out = []
    for sx in (-1, 1):
        x0, x1 = sorted((sx * (sw / 2 - m), sx * (sw / 2 + reach)))
        out.append(sv.box((x0, w.y[0] - m, w.z[0] - m), (x1, w.y[1] + m, w.z[1] + m)))
    return out


def hole_cuts(points, axis: str, d: float, lo: float, hi: float) -> list:
    """axis 방향 구멍(원기둥)들을 [lo, hi] 구간에."""
    return [Prim.cyl(p, d / 2, axis, lo, hi) for p in points]
