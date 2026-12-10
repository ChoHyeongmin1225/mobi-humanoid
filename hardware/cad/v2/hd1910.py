"""FEETECH HD-1910-C001 서보: 겉모양(몸체 + 양쪽 혼), 나사 자리, 커넥터 자리, 나사 구멍을 파는 형상. 치수는 params/v2.yaml `servo` · `fastener`(제조사 도면과 STEP).

서보 좌표(v1의 XL430과 같은 규칙): 원점 = 출력축 위 · 몸체 두께 가운데, +z = 출력 혼 쪽, +y = 축에서 가까운 끝면 쪽, x = 폭.
몸체는 y로 −(길이 − axis_from_end) ~ +axis_from_end, 두께는 z로 ±두께/2, 혼은 그 밖으로 horn_t씩.
제조사 STEP(vendor/feetech/HD-1910-C001.step — python -m cad.vendor fetch)은 그림과 대조에만 쓴다.
"""
from __future__ import annotations

import math

import numpy as np
from build123d import Box, Cone, Cylinder, Location, Plane, Pos


def envelope(S):
    """서보 겉모양 솔리드(서보 좌표)."""
    w, l, t = S.body
    body = Pos(0, S.axis_from_end - l / 2, 0) * Box(w, l, t)
    horn = Cylinder(S.horn_d / 2, S.horn_t)
    return body + Pos(0, 0, t / 2 + S.horn_t / 2) * horn + Pos(0, 0, -t / 2 - S.horn_t / 2) * horn


def body(S):
    """서보 몸체만(혼 없이, 서보 좌표) — 맞춤 틈 검사에 쓴다(혼 면은 판이 나사로 눌러 붙는 자리라 틈이 0이다)."""
    w, l, t = S.body
    return Pos(0, S.axis_from_end - l / 2, 0) * Box(w, l, t)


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


def _zbox(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0))


def connector_zones(S, grow: float = 0.0):
    """커넥터 둘에 플러그와 전선이 들어갈 자리(서보 좌표): 뒷면(−z 면) 뒤로 혼 두께만큼의 층에서, 긴 변 양쪽.

    출력 부품이 이 자리를 덮으면 케이블을 꽂을 수 없다 — 서보를 품는 부품에서 이 형상을 빼고, 조립 검사가 겹침 0을 본다.
    """
    t = S.body[2]
    c = S.connector
    out = None
    for sx in (1, -1):
        box = _zbox(sx * (c.x[0] - grow), sx * (c.x[1] + grow + 0.6), c.y[0] - grow, c.y[1] + grow, -t / 2 - c.layer, -t / 2 + 0.2)
        out = box if out is None else out + box
    return out


def screw_cut(F, wall: float):
    """접시머리 나사 하나의 구멍(나사 좌표: 원점 = 서보나 혼의 면 위 구멍 자리, +z = 벽을 뚫고 나가는 쪽). wall = 그 자리의 벽 두께.

    벽이 grip보다 두꺼우면 머리 자리를 파 내려간다(머리 밑에 grip만 남긴다).
    """
    grip = min(wall, F.grip)
    cut = Pos(0, 0, grip / 2 - 0.25) * Cylinder(F.hole_d / 2, grip + 0.5)
    cut = cut + Pos(0, 0, grip - F.head_h / 2 + 0.01) * Cone(F.hole_d / 2, F.head_d / 2, F.head_h)        # 접시머리 자리
    if wall > grip + 1e-6:
        cut = cut + Pos(0, 0, grip + (wall - grip + 0.5) / 2) * Cylinder(F.bore_d / 2, wall - grip + 0.5)
    return cut


def _screws(F, pts, face: int, wall: float):
    out = None
    for x, y, z in pts:
        one = screw_cut(F, wall)
        if face < 0:
            one = Location((0, 0, 0), (180, 0, 0)) * one
        one = Pos(x, y, z) * one
        out = one if out is None else out + one
    return out


def mount_cut(S, F, face: int, wall: float, which: str = "all"):
    """서보 몸체를 벽에 잡는 나사 구멍들(서보 좌표). face = +1 출력 쪽 면, −1 뒷면. which = all · far(축에서 먼 쪽 둘) · near(가까운 쪽 둘)."""
    pts = [p for p in mount_points(S, face) if which == "all" or (which == "far") == (p[1] < 0)]
    return _screws(F, pts, face, wall)


def _horn_pts(S, F, face: int, phase) -> list:
    """혼 나사 자리(서보 좌표). phase가 수면 그 각(°)에서 시작해 horn_screws개를 고르게, 목록이면 그 각들에(혼 구멍은 45°마다 있다)."""
    r = S.horn_bolt_circle / 2
    z = face * (S.body[2] / 2 + S.horn_t)
    n = int(F.horn_screws)
    angles = list(phase) if isinstance(phase, (list, tuple)) else [phase + 360.0 * i / n for i in range(n)]
    return [(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), z) for a in angles]


def horn_cut(S, F, face: int, plate: float, phase=0.0):
    """혼에 붙는 판의 구멍들(서보 좌표): 볼트 원 위 나사(접시머리 자리는 판 바깥 면) + 가운데 나사 머리가 지나갈 구멍."""
    z = face * (S.body[2] / 2 + S.horn_t)
    out = _screws(F, _horn_pts(S, F, face, phase), face, plate)
    return out + Pos(0, 0, z + face * plate / 2) * Cylinder(S.horn_center_d / 2, plate + 1.0)


def screw_axes(S, F, face: int, kind: str, wall: float, which: str = "all", phase=0.0) -> list:
    """나사마다 (머리 자리의 점, 머리가 향하는 방향) — 서보 좌표. 드라이버 길 검사에 쓴다. kind = mount · horn."""
    if kind == "mount":
        pts = [p for p in mount_points(S, face) if which == "all" or (which == "far") == (p[1] < 0)]
    else:
        pts = _horn_pts(S, F, face, phase)
    return [((x, y, z + face * wall), (0.0, 0.0, float(face))) for x, y, z in pts]
