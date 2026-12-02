"""DYNAMIXEL XL430-W250-T 모델 — 공식 STEP의 형상을 params 값으로 다시 그린 것.

좌표계는 ROBOTIS STEP 그대로 둔다(params servo.geometry 주석):
원점 = 출력축 위·몸체 두께 가운데, +z = 혼 쪽 축, +y = 축에서 가까운 끝면 쪽, x = 폭.

- body(P): 몸체. 관절의 고정 쪽 링크에 붙는다.
- horn(P), idler(P): 출력 혼·아이들러. 관절과 함께 돈다.
- model(P): 셋을 합친 솔리드 하나(간섭 검사·렌더용).
- vendor(P): 공식 STEP 원본(대조·렌더용). 저장소에는 넣지 않는다(cad/vendor.py로 받음).
- frames(P): 혼 면·아이들러 면·몸체 가운데 좌표.
- cable_windows(P): ±x 옆면의 케이블 창(브래킷이 막으면 안 되는 자리).

케이블 창·라벨 홈·케이스 이음 같은 오목한 곳은 채워서 그린다. 그래서 모델은 원본을
감싸는 바깥 모양이다(tests/test_xl430.py가 0.1 mm 안에서 대조한다).
"""
from __future__ import annotations

import math
from functools import lru_cache

from build123d import Axis, Box, Cylinder, Face, Location, Plane, Pos, Rot, Solid, chamfer, import_step

from cad import ROOT
from cad.params import load

# 원통 축을 x·y·z로 돌리는 회전(원통은 기본이 z축)
_TO_AXIS = {"x": Rot(0, 90, 0), "y": Rot(90, 0, 0), "z": Rot(0, 0, 0)}


def _cyl(d, length, center, axis="z"):
    return Pos(*center) * _TO_AXIS[axis] * Cylinder(d / 2, length)


def extent(P=None):
    """몸체 범위: (폭, 높이, 깊이, y 아래끝, y 윗끝)."""
    P = P or load()
    W, H, D = P.servo.body
    y_top = P.servo.geometry.axis_to_top
    return W, H, D, y_top - H, y_top


def _hole_cutters(P):
    """몸체에 뚫는 구멍들(원통 목록)."""
    g = P.servo.geometry
    W, H, D, y_bot, y_top = extent(P)
    mh = g.mount_holes
    cut = []
    for sx in (-1, 1):
        for y, z in mh.side_yz:
            cut.append(_cyl(mh.d, mh.depth, (sx * (W / 2 - mh.depth / 2), y, z), "x"))
    for x, z in mh.bottom_xz:
        cut.append(_cyl(mh.d, mh.depth, (x, y_bot + mh.depth / 2, z), "y"))
    for x, z in mh.top_xz:
        cut.append(_cyl(mh.d, mh.depth, (x, y_top - mh.depth / 2, z), "y"))
    for x, y in mh.front_xy:
        cut.append(_cyl(mh.d, mh.depth, (x, y, D / 2 - mh.depth / 2)))
    ch = g.corner_holes
    for sz in (-1, 1):
        for x, y in ch.xy:
            cut.append(_cyl(ch.d, ch.depth, (x, y, sz * (D / 2 - ch.depth / 2))))
    cs = g.cover_screw
    cut.append(_cyl(cs.d, cs.depth, (cs.xy[0], cs.xy[1], D / 2 - cs.depth / 2)))
    pk = g.disc_pocket
    for sz in (-1, 1):
        cut.append(_cyl(pk.d, pk.depth, (0, 0, sz * (D / 2 - pk.depth / 2))))
    return cut


def body(P=None):
    """몸체(케이스): 긴 모서리 모따기, 앞뒷면 둘레 모따기, 구멍, 혼·아이들러 홈."""
    P = P or load()
    g = P.servo.geometry
    W, H, D, y_bot, y_top = extent(P)
    b = Pos(0, (y_top + y_bot) / 2, 0) * Box(W, H, D)
    b = chamfer(b.edges().filter_by(Axis.Z), g.chamfer_long)
    b = chamfer(b.faces().filter_by(Axis.Z).edges(), g.chamfer_face)
    for c in _hole_cutters(P):
        b = b - c
    return b


def _disc_holes(P, face_z, inward):
    """혼·아이들러 판의 구멍: M2 탭 4 + 민구멍 4, P.C.D 위. inward = 판 속으로 가는 z 부호."""
    h = P.servo.geometry.disc_holes
    cut = []
    r = h.pcd / 2
    step = 360 / h.count
    for d, start in ((h.tap_d, h.tap_start_deg), (h.plain_d, h.plain_start_deg)):
        for k in range(h.count):
            a = math.radians(start + k * step)
            cut.append(_cyl(d, h.depth, (r * math.cos(a), r * math.sin(a), face_z + inward * h.depth / 2)))
    return cut


def horn(P=None):
    """출력 혼: 판(홈 바닥부터 혼 면까지) + 가운데 볼록(끝 모따기) − 구멍 8."""
    P = P or load()
    g = P.servo.geometry
    h = g.horn
    _, _, D, _, _ = extent(P)
    z0 = D / 2 - g.disc_pocket.depth
    plate = _cyl(h.d, h.face_z - z0, (0, 0, (z0 + h.face_z) / 2))
    hub = _cyl(h.hub_d, h.hub_top_z - h.face_z, (0, 0, (h.face_z + h.hub_top_z) / 2))
    hub = chamfer(hub.edges().group_by(Axis.Z)[-1], h.hub_chamfer)
    part = plate + hub
    for c in _disc_holes(P, h.face_z, -1):
        part = part - c
    return part


def idler(P=None):
    """아이들러: 판 − 가운데 오목 + 마개(어깨·끝) − 속 빈 축 − 구멍 8."""
    P = P or load()
    g = P.servo.geometry
    i = g.idler
    _, _, D, _, _ = extent(P)
    z0 = -(D / 2 - g.disc_pocket.depth)
    plate = _cyl(i.d, z0 - i.face_z, (0, 0, (z0 + i.face_z) / 2))
    recess_top = i.face_z + i.recess_depth
    plate = plate - _cyl(i.recess_d, i.recess_depth, (0, 0, (i.face_z + recess_top) / 2))
    base = _cyl(i.cap_base_d, recess_top - i.cap_base_z, (0, 0, (recess_top + i.cap_base_z) / 2))
    tip = _cyl(i.cap_d, i.cap_base_z - i.cap_top_z, (0, 0, (i.cap_base_z + i.cap_top_z) / 2))
    part = plate + base + tip
    part = part - _cyl(i.bore_d, i.bore_depth, (0, 0, i.cap_top_z + i.bore_depth / 2))
    for c in _disc_holes(P, i.face_z, 1):
        part = part - c
    return part


def model(P=None) -> Solid:
    """몸체 + 혼 + 아이들러를 합친 솔리드 하나."""
    P = P or load()
    whole = body(P) + horn(P) + idler(P)
    solids = whole.solids()
    if len(solids) != 1:
        raise RuntimeError(f"XL430 모델이 솔리드 {len(solids)}개로 나뉘었습니다")
    return solids[0]


def frames(P=None) -> dict:
    """주요 좌표(STEP 좌표계 안): 혼 면(+z 바깥), 아이들러 면(바깥이 +z가 되게 뒤집음), 몸체 가운데."""
    P = P or load()
    g = P.servo.geometry
    _, _, _, y_bot, y_top = extent(P)
    return {
        "horn": Location((0, 0, g.horn.face_z)),
        "idler": Location((0, 0, g.idler.face_z), (180, 0, 0)),
        "body_center": Location((0, (y_top + y_bot) / 2, 0)),
    }


def cable_windows(P=None) -> list:
    """±x 옆면의 케이블 창(면 2장). 나중 단계에서 브래킷과의 간섭을 검사할 때 쓴다."""
    P = P or load()
    cw = P.servo.geometry.cable_window
    W, _, _, _, _ = extent(P)
    (y0, y1), (z0, z1) = cw.y, cw.z
    faces = []
    for sx in (-1, 1):
        pl = Plane(origin=(sx * W / 2, (y0 + y1) / 2, (z0 + z1) / 2), x_dir=(0, 1, 0), z_dir=(sx, 0, 0))
        faces.append(Face.make_rect(y1 - y0, z1 - z0, pl))
    return faces


@lru_cache(maxsize=2)
def _vendor_cached(path: str):
    return import_step(path)


def vendor(P=None):
    """공식 STEP 조립체(build123d Compound). 파일이 없으면 FileNotFoundError."""
    P = P or load()
    path = ROOT / P.servo.step_file
    if not path.exists():
        raise FileNotFoundError(f"{path} 가 없습니다 — `python -m cad.vendor fetch`로 받습니다")
    return _vendor_cached(str(path))
