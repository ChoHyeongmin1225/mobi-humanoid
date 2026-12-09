"""FEETECH HD-1910-C001 서보: 겉모양(몸체 + 양쪽 혼)과 나사 자리. 치수는 params/v2.yaml `servo`(제조사 도면).

서보 좌표(v1의 XL430과 같은 규칙): 원점 = 출력축 위 · 몸체 두께 가운데, +z = 출력 혼 쪽, +y = 축에서 가까운 끝면 쪽, x = 폭.
몸체는 y로 −(길이 − axis_from_end) ~ +axis_from_end, 두께는 z로 ±두께/2, 혼은 그 밖으로 horn_t씩.
제조사 STEP(vendor/feetech/HD-1910-C001.step — python -m cad.vendor fetch)은 그림과 대조에만 쓴다.
"""
from __future__ import annotations

import math

import numpy as np
from build123d import Box, Cylinder, Location, Plane, Pos


def envelope(S):
    """서보 겉모양 솔리드(서보 좌표)."""
    w, l, t = S.body
    body = Pos(0, S.axis_from_end - l / 2, 0) * Box(w, l, t)
    horn = Cylinder(S.horn_d / 2, S.horn_t)
    return body + Pos(0, 0, t / 2 + S.horn_t / 2) * horn + Pos(0, 0, -t / 2 - S.horn_t / 2) * horn


def mount_points(S, face: int = 1) -> list:
    """몸체 모서리 나사 구멍 넷(서보 좌표). face = +1 출력 쪽 면, −1 뒷면."""
    w, l, t = S.body
    px, py = S.mount_pitch
    cy = S.axis_from_end - l / 2
    return [(sx * px / 2, cy + sy * py / 2, face * t / 2) for sx in (-1, 1) for sy in (-1, 1)]


def horn_points(S, face: int = 1) -> list:
    """혼 나사 구멍(서보 좌표): 볼트 원 위 horn_bolt_n개."""
    r, z = S.horn_bolt_circle / 2, face * (S.body[2] / 2 + S.horn_t)
    return [(r * math.cos(2 * math.pi * i / S.horn_bolt_n), r * math.sin(2 * math.pi * i / S.horn_bolt_n), z) for i in range(S.horn_bolt_n)]


def frame(origin, out, near) -> Plane:
    """서보를 놓는 틀: origin = 서보 원점의 자리, out = 출력 혼이 향하는 방향, near = 축에서 가까운 끝면이 향하는 방향(둘은 수직)."""
    out, near = np.asarray(out, float), np.asarray(near, float)
    assert abs(float(out @ near)) < 1e-9
    return Plane(origin=tuple(origin), x_dir=tuple(np.cross(near, out)), z_dir=tuple(out))


def place(shape, fr: Plane):
    return fr.location * shape


def to_world(fr: Plane, p) -> np.ndarray:
    """서보 좌표의 점 → 놓인 자리의 좌표."""
    x, y, z = (np.array(vec(v)) for v in (fr.x_dir, fr.y_dir, fr.z_dir))
    return np.array(vec(fr.origin)) + p[0] * x + p[1] * y + p[2] * z


def vec(v) -> tuple:
    return (v.X, v.Y, v.Z)
