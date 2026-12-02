"""더미 폰(개발용, SPEC v1.9 5장) — 가장 큰 대상 폰 외곽(dummy_phone.envelope), 속에 추를 넣어 dummy_phone.mass를 맞춘다.
뒤에 MagSafe 스티커 링(dummy_phone.sticker_ring)을 붙인다(사서 붙임 — 그림에만).

- 몸체(body): 화면 쪽 판(face) + 옆벽(wall) + 추 칸막이(cells, rib) + 나사 보스. 뒤가 열려 있고 뚜껑 턱(ledge)이 있다.
  두께 값은 params dummy_phone(뚜껑 두께는 lid_t — lid는 SPEC의 '나사 뚜껑' 방식).
  보스 위에서 M2 열압입 인서트를 넣는다. 화면 쪽을 베드에 대고 출력한다(화면 자리가 매끈, 서포트 없음).
- 뚜껑(lid): 턱·칸막이·보스 위에 얹고 M2 접시머리 나사(DIN 965)로 조인다. 머리는 뚜껑 바깥면에 묻힌다.
  둘레는 print.fit_clearance만큼 작다. 나사를 풀면 추를 바꿔 다시 잴 수 있다(사용자 결정 3a).
- 추(ballast): 황동 볼(자석에 붙지 않음)을 칸마다 넣고 2액형 에폭시로 굳힌다(SPEC 5장).
  출력물·인서트·나사를 단 껍데기를 먼저 저울로 재고, 남은 무게를 황동 + 에폭시로 채워 dummy_phone.mass를 맞춘다.

외형은 cad/parts/phone.envelope(which='dummy')를 그대로 쓴다. 좌표계도 폰과 같다(+Z = 화면 쪽).
"""
from __future__ import annotations

import math

from build123d import Align, Box, Cone, Cylinder, Pos

from cad.params import load
from cad.parts import phone as phone_part
from cad.units import MM3_PER_CM3


def layout(P=None) -> dict:
    """몸체 안쪽 치수와 높이(폰 좌표계 z)."""
    P = P or load()
    d = P.dummy_phone
    w, l, t = phone_part.dims(P, 'dummy')
    z_back = -t / 2
    z_seat = z_back + d.lid_t  # 뚜껑 윗면 = 턱·칸막이·보스 윗면
    z_face = t / 2 - d.face  # 화면 쪽 판의 안쪽 면
    n_l, n_w = d.cells
    return {
        "z_back": z_back, "z_seat": z_seat, "z_face": z_face,
        "cavity": (w - 2 * (d.wall + d.ledge), l - 2 * (d.wall + d.ledge), z_face - z_seat),
        "opening": (w - 2 * d.wall, l - 2 * d.wall, d.lid_t),
        "n_l": n_l, "n_w": n_w,
    }


def boss_radius(P=None) -> float:
    P = P or load()
    ins = P.fasteners.m2_insert
    return ins.hole_d / 2 + max(ins.wall_min, P.print.min_wall_structural)


def screw_positions(P=None) -> list[tuple[float, float]]:
    """나사(=보스) 자리: 네 모서리, 나사가 6개면 긴 변 가운데 2곳을 더한다. 보스는 칸 안쪽 벽에 붙는다."""
    P = P or load()
    cw, cl, _ = layout(P)["cavity"]
    r = boss_radius(P)
    xb, yb = cw / 2 - r, cl / 2 - r
    pts = [(sx * xb, sy * yb) for sx in (-1, 1) for sy in (-1, 1)]
    extra = P.dummy_phone.screws - len(pts)
    if extra == 2:
        pts += [(-xb, 0.0), (xb, 0.0)]
    elif extra != 0:
        raise ValueError(f"dummy_phone.screws={P.dummy_phone.screws}: 4개(모서리) 또는 6개(+긴 변 가운데)만 그린다")
    return pts


def _bosses(P, L):
    h = L["z_face"] - L["z_seat"]
    zc = (L["z_face"] + L["z_seat"]) / 2
    r = boss_radius(P)
    return [Pos(x, y, zc) * Cylinder(r, h) for x, y in screw_positions(P)]


def _ribs(P, L):
    d = P.dummy_phone
    cw, cl, ch = L["cavity"]
    zc = (L["z_seat"] + L["z_face"]) / 2
    ribs = []
    for k in range(1, L["n_l"]):
        ribs.append(Pos(0, -cl / 2 + k * cl / L["n_l"], zc) * Box(cw, d.rib, ch))
    for k in range(1, L["n_w"]):
        ribs.append(Pos(-cw / 2 + k * cw / L["n_w"], 0, zc) * Box(d.rib, cl, ch))
    return ribs


def insert_hole_depth(P=None) -> float:
    P = P or load()
    ins = P.fasteners.m2_insert
    return ins.length + ins.hole_extra_depth


def body(P=None):
    """몸체: 외형 − 칸 공간 − 뚜껑 자리 + 칸막이 + 보스 − 인서트 구멍."""
    P = P or load()
    L = layout(P)
    cw, cl, ch = L["cavity"]
    ow, ol, oh = L["opening"]
    b = phone_part.envelope(P, 'dummy')
    b = b - Pos(0, 0, (L["z_seat"] + L["z_face"]) / 2) * Box(cw, cl, ch)
    b = b - Pos(0, 0, (L["z_back"] + L["z_seat"]) / 2) * Box(ow, ol, oh)
    for r in _ribs(P, L) + _bosses(P, L):
        b = b + r
    ins = P.fasteners.m2_insert
    depth = insert_hole_depth(P)
    for x, y in screw_positions(P):
        b = b - Pos(x, y, L["z_seat"] + depth / 2) * Cylinder(ins.hole_d / 2, depth)
    return b


def lid(P=None):
    """뒤 뚜껑: 뚜껑 자리보다 둘레가 fit_clearance만큼 작은 판 + 나사 구멍(바깥면 접시 자리)."""
    P = P or load()
    L = layout(P)
    ow, ol, oh = L["opening"]
    c = P.print.fit_clearance
    plate = Pos(0, 0, (L["z_back"] + L["z_seat"]) / 2) * Box(ow - 2 * c, ol - 2 * c, oh)
    s = P.fasteners.m2_countersunk
    d_clear = s.d + P.print.loose_clearance
    d_top = s.head_d + 2 * c
    h_cs = (d_top - d_clear) / 2 / math.tan(math.radians(s.angle / 2))
    for x, y in screw_positions(P):
        plate = plate - Pos(x, y, (L["z_back"] + L["z_seat"]) / 2) * Cylinder(d_clear / 2, oh)
        plate = plate - Pos(x, y, L["z_back"]) * Cone(d_top / 2, d_clear / 2, h_cs,
                                                       align=(Align.CENTER, Align.CENTER, Align.MIN))
    return plate


def countersink_depth(P=None) -> float:
    P = P or load()
    s = P.fasteners.m2_countersunk
    c = P.print.fit_clearance
    return (s.head_d + 2 * c - (s.d + P.print.loose_clearance)) / 2 / math.tan(math.radians(s.angle / 2))


def cells(P=None) -> list:
    """추 칸(빈 공간) 목록 — 칸 상자에서 보스를 뺀 것."""
    P = P or load()
    L = layout(P)
    d = P.dummy_phone
    cw, cl, ch = L["cavity"]
    sl = (cl - (L["n_l"] - 1) * d.rib) / L["n_l"]
    sw = (cw - (L["n_w"] - 1) * d.rib) / L["n_w"]
    zc = (L["z_seat"] + L["z_face"]) / 2
    bosses = _bosses(P, L)
    out = []
    for i in range(L["n_l"]):
        for j in range(L["n_w"]):
            y = -cl / 2 + sl / 2 + i * (sl + d.rib)
            x = -cw / 2 + sw / 2 + j * (sw + d.rib)
            c = Pos(x, y, zc) * Box(sw, sl, ch)
            for bo in bosses:
                c = c - bo
            out.append(c)
    return out


def summary(P=None) -> dict:
    """질량 맞추기: 출력물 질량, 필요한 황동·에폭시 질량과 부피, 칸 채움률, 무게중심.

    황동 볼 사이(1 − 채움률)를 에폭시가 메운다고 본다. 인서트·나사 질량은 넣지 않는다
    (실제로는 껍데기를 조립해 저울로 잰 뒤 남은 무게를 추로 채운다).
    """
    P = P or load()
    b, lid_ = body(P), lid(P)
    rho = P.print.density / MM3_PER_CM3
    d = P.dummy_phone
    pack = d.weight_packing
    rho_mix = (d.weight_density * pack + d.binder_density * (1 - pack)) / MM3_PER_CM3
    m_body, m_lid = b.volume * rho, lid_.volume * rho
    m_ballast = d.mass - m_body - m_lid
    cs = cells(P)
    v_cells = sum(c.volume for c in cs)
    v_need = m_ballast / rho_mix
    fill = v_need / v_cells
    m_brass = v_need * d.weight_density * pack / MM3_PER_CM3
    m_epoxy = v_need * d.binder_density * (1 - pack) / MM3_PER_CM3
    # 화면 쪽을 아래로 두고 굳힌다고 보고, 칸마다 화면 쪽 판부터 fill 높이만큼 찬 판으로 본다
    L = layout(P)
    h = fill * L["cavity"][2]
    z_mid = L["z_face"] - h / 2
    parts = [(m_body, tuple(b.center())), (m_lid, tuple(lid_.center())), (m_ballast, (0.0, 0.0, z_mid))]
    m_total = sum(m for m, _ in parts)
    com = [sum(m * c[k] for m, c in parts) / m_total for k in range(len(parts[0][1]))]
    return {
        "mass_body": m_body,
        "mass_lid": m_lid,
        "mass_ballast": m_ballast,
        "mass_brass": m_brass,
        "mass_epoxy": m_epoxy,
        "mass_total": m_total,
        "ballast_per_cell": m_ballast / len(cs),
        "brass_per_cell": m_brass / len(cs),
        "epoxy_per_cell": m_epoxy / len(cs),
        "n_cells": len(cs),
        "cell_volume": v_cells,
        "ballast_volume": v_need,
        "fill": fill,
        "fill_height": h,
        "com": tuple(com),
    }


def ballast_slabs(P=None) -> list:
    """그림·시뮬용 추 모양: 칸마다 화면 쪽 판부터 채움 높이만큼(보스 자리는 뺌)."""
    P = P or load()
    s = summary(P)
    L = layout(P)
    bosses = _bosses(P, L)
    out = []
    for c in cells(P):
        bb = c.bounding_box()
        slab = Pos(bb.center().X, bb.center().Y, L["z_face"] - s["fill_height"] / 2) * Box(bb.size.X, bb.size.Y,
                                                                                          s["fill_height"])
        for bo in bosses:
            slab = slab - bo
        out.append(slab)
    return out
