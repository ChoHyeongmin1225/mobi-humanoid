"""더미 폰(개발용, SPEC 5장) — 폰과 같은 외형, 속에 추를 넣어 phone.mass를 맞춘다.

- 몸체(body): 화면 쪽 판(face) + 옆벽(wall) + 추 칸막이(cells, rib). 뒤가 열려 있고 뚜껑 턱(ledge)이 있다.
  화면 쪽을 베드에 대고 출력한다 → '화면 자리'가 매끈하고 서포트가 없다.
- 뚜껑(lid): 턱과 칸막이 위에 얹어 접착한다. 둘레는 print.fit_clearance만큼 작다.
- 추(ballast): 칸마다 같은 질량을 넣고 굳힌다. 질량 = phone.mass − 출력물 질량.

외형은 cad/parts/phone.envelope()를 그대로 쓴다. 폰 모서리 반경을 실측해 params에 넣으면
더미도 같이 둥글어진다. 좌표계도 폰과 같다(+Z = 화면 쪽).
"""
from __future__ import annotations

from build123d import Box, Pos

from cad.params import load
from cad.parts import phone as phone_part
from cad.units import MM3_PER_CM3


def layout(P=None) -> dict:
    """몸체 안쪽 치수와 높이(폰 좌표계 z)."""
    P = P or load()
    d = P.dummy_phone
    w, l, t = phone_part.dims(P)
    z_back = -t / 2
    z_seat = z_back + d.lid  # 뚜껑 윗면 = 턱·칸막이 윗면
    z_face = t / 2 - d.face  # 화면 쪽 판의 안쪽 면
    n_l, n_w = d.cells
    return {
        "z_back": z_back, "z_seat": z_seat, "z_face": z_face,
        "cavity": (w - 2 * (d.wall + d.ledge), l - 2 * (d.wall + d.ledge), z_face - z_seat),
        "opening": (w - 2 * d.wall, l - 2 * d.wall, d.lid),
        "n_l": n_l, "n_w": n_w,
    }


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


def body(P=None):
    """몸체: 외형 − 칸 공간 − 뚜껑 자리 + 칸막이."""
    P = P or load()
    L = layout(P)
    cw, cl, ch = L["cavity"]
    ow, ol, oh = L["opening"]
    b = phone_part.envelope(P)
    b = b - Pos(0, 0, (L["z_seat"] + L["z_face"]) / 2) * Box(cw, cl, ch)
    b = b - Pos(0, 0, (L["z_back"] + L["z_seat"]) / 2) * Box(ow, ol, oh)
    for r in _ribs(P, L):
        b = b + r
    return b


def lid(P=None):
    """뒤 뚜껑: 뚜껑 자리보다 둘레가 fit_clearance만큼 작은 판."""
    P = P or load()
    L = layout(P)
    ow, ol, oh = L["opening"]
    c = P.print.fit_clearance
    return Pos(0, 0, (L["z_back"] + L["z_seat"]) / 2) * Box(ow - 2 * c, ol - 2 * c, oh)


def cells(P=None) -> list:
    """추 칸(빈 공간) 상자 목록."""
    P = P or load()
    L = layout(P)
    d = P.dummy_phone
    cw, cl, ch = L["cavity"]
    sl = (cl - (L["n_l"] - 1) * d.rib) / L["n_l"]
    sw = (cw - (L["n_w"] - 1) * d.rib) / L["n_w"]
    zc = (L["z_seat"] + L["z_face"]) / 2
    out = []
    for i in range(L["n_l"]):
        for j in range(L["n_w"]):
            y = -cl / 2 + sl / 2 + i * (sl + d.rib)
            x = -cw / 2 + sw / 2 + j * (sw + d.rib)
            out.append(Pos(x, y, zc) * Box(sw, sl, ch))
    return out


def summary(P=None) -> dict:
    """질량 맞추기: 출력물 질량, 필요한 추 질량·부피, 칸 채움률, 무게중심."""
    P = P or load()
    b, lid_ = body(P), lid(P)
    rho = P.print.density / MM3_PER_CM3
    bal = P.dummy_phone.ballast
    rho_b = bal.density * bal.packing / MM3_PER_CM3  # 채움률을 넣은 겉보기 밀도
    m_body, m_lid = b.volume * rho, lid_.volume * rho
    m_ballast = P.phone.mass - m_body - m_lid
    cs = cells(P)
    v_cells = sum(c.volume for c in cs)
    v_need = m_ballast / rho_b
    fill = v_need / v_cells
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
        "mass_total": m_total,
        "ballast_per_cell": m_ballast / len(cs),
        "n_cells": len(cs),
        "cell_volume": v_cells,
        "ballast_volume": v_need,
        "fill": fill,
        "fill_height": h,
        "com": tuple(com),
    }


def ballast_slabs(P=None) -> list:
    """그림·시뮬용 추 모양: 칸마다 화면 쪽 판부터 채움 높이만큼."""
    P = P or load()
    s = summary(P)
    L = layout(P)
    out = []
    for c in cells(P):
        bb = c.bounding_box()
        out.append(Pos(bb.center().X, bb.center().Y, L["z_face"] - s["fill_height"] / 2)
                   * Box(bb.size.X, bb.size.Y, s["fill_height"]))
    return out
