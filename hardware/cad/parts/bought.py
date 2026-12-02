"""사서 쓰는 부품의 외곽 형상(params v0.17) — 상자 대신 도면·공식 STEP에서 잰 모양. 세부 부품(칩·저항·핀)은 그리지 않는다.

부품마다 제 좌표계의 솔리드 하나를 만든다(STEP으로 내보낼 때 그대로 — cad/bought.py). 로봇 안 자리(Location)는 cad/parts/torso.py가 준다.

| 부품 | 근거 | 제 좌표계 |
| --- | --- | --- |
| OpenCR 1.0 | 공식 STEP REV H에서 잰 기판·구멍·부품 범위(params opencr) | 공식 STEP 그대로: x = 75 쪽(+x가 TTL·RS485 포트 긴 변), y = 105 쪽, z = 0이 부품 면 |
| 배터리 팩 | P28A 데이터시트 최대 치수 + 주문 그림(cad/battery_drawing.py) | 원점 = 셀 칸 가운데, x 두께(앞뒤)·y 셀 축(좌우)·z 쌓는 방향(위) |
| 전원 허브 | 만능기판 배치(docs/assembly/hub.yaml) + JST EH 데이터시트 | 원점 = 기판 가운데·부품 면, X 오른쪽(부품 면을 볼 때)·Y 위·Z 부품 면 바깥 |
| XIAO ESP32S3 | Seeed 공식 3D 모델에서 잰 값(params torso_parts.xiao) | 원점 = 핀 두 줄의 가운데·기판 아랫면, X USB-C 쪽·Y 폭·Z 부품 면 바깥 |
| 충전 모듈 IP2369 | 사용자가 준 GrabCAD 모델에서 잰 값(params torso_parts.charger.model) | 원점 = 기판 가운데·아랫면, +x 인덕터 쪽(USB-C가 −x 끝)·z 부품 면 쪽 |

붙이는 상자(Part.add — 설계 외곽·시뮬 질량 자리)는 여기서 만들지 않는다. 이 형상은 Part.solid_fn으로만 들어가 그림·조립 검사·STEP에 쓰인다.
"""
from __future__ import annotations

from functools import lru_cache

import yaml
from build123d import Axis, Box, Cylinder, Location, Pos, Rot, fillet

from cad import ROOT
from cad.parts.prim import union

HUB_YAML = ROOT / "hardware" / "assembly" / "hub.yaml"


def _box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def _plate(x0, x1, y0, y1, z0, z1, r):
    """모서리를 둥글린 판(z 방향 모서리 네 개)."""
    b = _box(x0, x1, y0, y1, z0, z1)
    return fillet(b.edges().filter_by(Axis.Z), r) if r > 0 else b


# ---------------------------------------------------------------- OpenCR

def opencr_boxes(P) -> list:
    """외곽 형상의 부품 상자 [(이름, (x0, x1, y0, y1, z0, z1))] — params opencr.parts + micro-USB(connectors 자리 + usb_h)."""
    oc = P.opencr
    out = []
    for row in oc.parts:
        name, *b = row
        out.append((str(name), tuple(float(v) for v in b)))
    u = oc.connectors[oc.outline.usb]
    out.append((str(oc.outline.usb), (float(u.x[0]), float(u.x[1]), float(u.y[0]), float(u.y[1]), 0.0, float(oc.usb_h))))
    return out


def opencr_holes(P) -> list:
    """고정 구멍 가운데 [(x, y)] — 기판 가장자리에서 hole_inset."""
    oc = P.opencr
    (x0, x1), (y0, y1), i = oc.board_x, oc.board_y, oc.hole_inset
    return [(x, y) for x in (x0 + i, x1 - i) for y in (y0 + i, y1 - i)]


def opencr(P):
    """OpenCR 1.0 외곽: 기판(모서리 R, 고정 구멍 4) + 커넥터·헤더·큰 콘덴서의 범위 상자. 공식 STEP 좌표계."""
    oc, c = P.opencr, P.torso.controller
    (x0, x1), (y0, y1) = oc.board_x, oc.board_y
    e = P.print.fit_clearance
    s = _plate(x0, x1, y0, y1, -c.board_t, 0.0, oc.corner_r)
    for x, y in opencr_holes(P):
        s = s - Pos(x, y, -c.board_t / 2) * Cylinder(c.mount_holes.d / 2, c.board_t + 2 * e)
    return union([s] + [_box(*b) for _n, b in opencr_boxes(P)])


# ---------------------------------------------------------------- 배터리 팩

def battery_size(P) -> tuple:
    """셀 칸 상자(붙이는 상자와 같은 크기): (두께 x, 길이 y, 높이 z, 셀 한 칸)."""
    from cad.assemblies.skeleton import battery_cells
    w = P.torso_parts.battery_wrap
    cell = P.battery.cell_d_max + 2 * w
    return cell, P.battery.cell_l_max + 2 * w, battery_cells(P) * cell, cell


def battery(P):
    """배터리 팩 외곽(주문 그림의 최대값): 셀 3개를 1열로 쌓아 수축 튜브로 감싼 모양 — 아래는 맨 아래 셀의 둥근 면, 옆은 곧고,
    위는 BMS 자리(battery_pack.bms_h_max)까지 평평하다. bms_in_outline이 거짓이면 위도 둥글다(셀만)."""
    sx, sy, sz, cell = battery_size(P)
    pb = P.battery_pack
    r = cell / 2
    cyl = Rot(-90, 0, 0) * Cylinder(r, sy)                    # 셀 축 = y
    z_lo, z_hi = -sz / 2 + r, sz / 2 - r                       # 맨 아래·맨 위 셀 가운데
    parts = [Pos(0, 0, z_lo) * cyl]
    if pb.bms_in_outline:
        parts.append(_box(-sx / 2, sx / 2, -sy / 2, sy / 2, z_lo, sz / 2 + pb.bms_h_max))
    else:
        parts += [_box(-sx / 2, sx / 2, -sy / 2, sy / 2, z_lo, z_hi), Pos(0, 0, z_hi) * cyl]
    return union(parts)


# ---------------------------------------------------------------- 전원 허브(만능기판)

@lru_cache(maxsize=1)
def hub_layout() -> dict:
    return yaml.safe_load(HUB_YAML.read_text(encoding="utf-8"))


def hub_xy(P, col: float, row: float) -> tuple:
    """만능기판 구멍 [열, 행] → 허브 좌표 (X, Y). 부품 면을 볼 때 왼쪽 위가 [1, 1], 열은 오른쪽으로·행은 아래로 는다."""
    hb = P.torso_parts.hub_board
    g = hb.grid
    return (col - 1) * g - (hb.n[0] - 1) * g / 2, (hb.n[1] - 1) * g / 2 - (row - 1) * g


def _strip(P, holes, h):
    """구멍들을 한 줄로 덮는 핀 소켓·핀 헤더 덩어리(폭 strip_w, 높이 h)."""
    hb = P.torso_parts.hub_board
    pts = [hub_xy(P, c, r) for c, r in holes]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    hw = hb.strip_w / 2
    return _box(min(xs) - hw, max(xs) + hw, min(ys) - hw, max(ys) + hw, 0.0, h)


def hub_blocks(P) -> list:
    """허브 위 덩어리 [(이름, 솔리드)]: 포트 JST B3B-EH-A, XIAO 핀 소켓(XS…), 핀 헤더(P…). 다이오드·저항·선은 그리지 않는다."""
    hb = P.torso_parts.hub_board
    H = hub_layout()
    rows = sorted(H["rows"].values())
    mid = (rows[0] + rows[-1]) / 2
    pw, pl, ph = hb.port_body
    out = []
    for p in H["ports"]:
        x, y = hub_xy(P, p["col"], mid)
        out.append((p["id"], _box(x - pw / 2, x + pw / 2, y - pl / 2, y + pl / 2, 0.0, ph)))
    for q in H["parts"]:
        pid = str(q["id"])
        if pid.startswith("XS"):
            out.append((pid, _strip(P, q["holes"], hb.header_h)))
        elif pid.startswith("P"):
            out.append((pid, _strip(P, q["holes"], hb.pin_header_h)))
    return out


def hub(P):
    """전원 허브 외곽: 만능기판(네 귀 고정 구멍·타이 구멍) + 포트 7·XIAO 소켓 2줄·핀 헤더 2. 허브 좌표계(Z = 0이 부품 면)."""
    hb = P.torso_parts.hub_board
    e = P.print.fit_clearance
    w, h = hb.n[0] * hb.grid, hb.n[1] * hb.grid
    s = _box(-w / 2, w / 2, -h / 2, h / 2, -hb.t, 0.0)
    nc, nr = hb.n
    holes = [((c, r), hb.mount_hole_d) for c in (1, nc) for r in (1, nr)] + [(tuple(t), hb.tie_hole_d) for t in hub_layout()["ties"]]
    for (c, r), d in holes:
        x, y = hub_xy(P, c, r)
        s = s - Pos(x, y, -hb.t / 2) * Cylinder(d / 2, hb.t + 2 * e)
    return union([s] + [b for _n, b in hub_blocks(P)])


# ---------------------------------------------------------------- XIAO ESP32S3

def xiao_extent(P) -> tuple:
    """XIAO 좌표계의 범위 (x 안테나 쪽 끝, x USB-C 끝(기판 밖으로 나온 것까지), 폭 절반, 두께)."""
    xi = P.torso_parts.xiao
    ln, wd, th = xi.size
    return xi.pin_rows.offset - ln / 2, xi.pin_rows.offset + ln / 2 + xi.usb_c.overhang, wd / 2, th


def xiao(P):
    """XIAO ESP32S3 외곽: 기판(모서리 R) + USB-C 단자 + 차폐 캔. 원점 = 핀 두 줄의 가운데·기판 아랫면, +X가 USB-C 쪽."""
    xi = P.torso_parts.xiao
    x_ant, x_usb, hw, _th = xiao_extent(P)
    x_end = x_usb - xi.usb_c.overhang
    t = xi.board_t
    u, sh = xi.usb_c, xi.shield
    return union([
        _plate(x_ant, x_end, -hw, hw, 0.0, t, xi.corner_r),
        _box(x_usb - u.l, x_usb, -u.w / 2, u.w / 2, t, t + u.h),
        _box(x_ant + sh.from_end, x_ant + sh.from_end + sh.l, -sh.w / 2, sh.w / 2, t, t + sh.h),
    ])


def xiao_on_hub(P) -> Location:
    """XIAO 좌표계 → 허브 좌표계: 핀 줄 가운데가 hub_board.xiao_center 구멍 위, 아랫면이 소켓 윗면 + 핀 헤더 받침,
    USB-C가 왼쪽(부품 면을 볼 때, hub.yaml xiao.usb)이면 Z 둘레로 반 바퀴."""
    hb, xi = P.torso_parts.hub_board, P.torso_parts.xiao
    x, y = hub_xy(P, *hb.xiao_center)
    turn = 180 if hub_layout()["xiao"]["usb"] == "left" else 0
    return Pos(x, y, hb.header_h + xi.header_spacer) * Rot(0, 0, turn)


def xiao_usb_sign() -> int:
    """허브 좌표 X에서 USB-C 쪽 부호(왼쪽 = −1)."""
    return -1 if hub_layout()["xiao"]["usb"] == "left" else 1


# ---------------------------------------------------------------- 충전 모듈(IP2369)

def charger_scale(P, board=None) -> tuple:
    """받은 모델의 기판 크기 → 그릴 기판 크기(charger.board) 비율 (x, y). 같으면 (1, 1)."""
    ch = P.torso_parts.charger
    ln, wd = board or ch.board
    l0, w0, _t = ch.model.board
    return ln / l0, wd / w0


def charger(P, board=None):
    """충전 모듈 외곽: 기판(구멍 Ø2.5 셋) + USB-C 단자 + 인덕터 + 콘덴서 6. 받은 모델에서 잰 배치를 기판 크기(board, 기본 charger.board)에 맞춘다 —
    부품 크기는 그대로 두고 자리만 기판 가운데 기준으로 비례해 옮긴다. USB-C는 −x 끝에서 overhang만큼 밖으로 나온다."""
    ch = P.torso_parts.charger
    m = ch.model
    ln, wd = board or ch.board
    _l0, _w0, t = m.board
    sx, sy = charger_scale(P, board)
    e = P.print.fit_clearance
    s = _box(-ln / 2, ln / 2, -wd / 2, wd / 2, 0.0, t)
    for x, y in m.holes.xy:
        s = s - Pos(x * sx, y * sy, t / 2) * Cylinder(m.holes.d / 2, t + 2 * e)
    u = m.usb_c
    z0, z1 = u.z
    x_out = -ln / 2 - u.overhang
    blocks = [_box(x_out, x_out + u.l, u.y * sy - u.w / 2, u.y * sy + u.w / 2, z0, z1)]
    for row in m.parts:
        _name, cx, cy, dx, dy, h = row
        blocks.append(_box(cx * sx - dx / 2, cx * sx + dx / 2, cy * sy - dy / 2, cy * sy + dy / 2, t, t + h))
    return union([s] + blocks)


def charger_usb(P, board=None) -> tuple:
    """모듈 좌표에서 USB-C 단자 가운데 (y, z) — 뒤벽 USB-C 구멍에 맞추는 기준."""
    u = P.torso_parts.charger.model.usb_c
    _sx, sy = charger_scale(P, board)
    z0, z1 = u.z
    return u.y * sy, (z0 + z1) / 2
