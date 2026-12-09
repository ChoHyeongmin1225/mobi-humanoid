"""v2 몸통 초안: 통(tub) + 덮개(lid) + 받침판(tray). 서보 다섯과 배터리 · 보드가 안에 들어간다(2026-12-09 사용자 결정 5).

    python -m cad.v2.torso            # 겹침 검사 + 그림(out/v2/cad/torso_*.png) + STL(out/v2/cad/)

참고한 구조(파일은 가져오지 않았다): OP 몸통(아래통 + 윗판 — 서보를 벽에 나사로 잡고 혼만 밖으로 낸다)과 microban 몸통(골반 · 가슴 · 윗덮개).
- 고관절 요 서보 2: 혼을 아래로. 앞면이 통 바닥에 앉고, 혼은 바닥 구멍으로 나온다. 바닥 밑에서 나사 넷.
- 어깨 피치 서보 2: 혼을 옆으로. 앞면이 옆벽 안쪽에 붙고, 혼은 벽 구멍으로 나온다. 벽 밖에서 나사 넷.
- 목 팬 서보 1: 혼을 위로. 앞면이 덮개 밑에 붙고, 혼은 덮개 구멍으로 나온다. 덮개 위에서 나사 넷.
- 받침판(tray): 통 바닥에서 올라온 기둥 넷(두 요 서보 사이) 위에 얹혀 배터리 팩을 받친다. 뒤 기둥 둘의 못이 자리를 잡고, 윗면의 낮은 턱이 팩의 모서리를 잡는다.
- 보드 받침판(deck): 윗면의 받침 기둥 넷에 UNO Q를 나사로 묶고 구동 보드를 꽂은 채로 통에 내려, 통 안쪽 받침 턱 넷에 얹고 벽 밖에서 나사 넷으로 묶는다.
  묶음(Arduino UNO Q + Luwu 서보 구동 보드)의 단자 변(서보 단자 셋 · 스위치 · 배터리 단자)은 몸통 왼쪽을 보고, 충전 잭은 뒷벽 구멍으로 나온다. 왼쪽 벽 창으로 스위치와 USB-C에 손이 닿는다.
- 가슴 창 뒤에는 LED 기판(Arduino Modulino Pixels)이 선다 — 나사 없이 기울여 끼운다.
서보 몸체는 모두 축에서 뒤쪽으로 눕힌다(가까운 끝면이 앞). 납땜하는 곳은 없다(2026-12-09 밤 사용자 결정).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
from build123d import Box, Circle, Cylinder, Plane, Pos, Rot

from cad.v2 import hd1910 as sv
from cad.v2 import style
from cad.v2.params import ROOT, load

OUT = ROOT / "out" / "v2" / "cad"


def servo_frames(P) -> dict:
    """서보 다섯의 자리(틀). 이름 → Plane."""
    S, T, R = P.servo, P.trunk, P.print
    t = S.body[2]
    near = (1, 0, 0)
    return {
        "l_hip_yaw": sv.frame((0, T.hip_y, R.floor + t / 2), (0, 0, -1), near),
        "r_hip_yaw": sv.frame((0, -T.hip_y, R.floor + t / 2), (0, 0, -1), near),
        "l_shoulder": sv.frame((T.shoulder_x, T.w / 2 - R.wall - t / 2, T.shoulder_z), (0, 1, 0), near),
        "r_shoulder": sv.frame((T.shoulder_x, -(T.w / 2 - R.wall - t / 2), T.shoulder_z), (0, -1, 0), near),
        "neck_pan": sv.frame((0, 0, T.h - R.lid - t / 2), (0, 0, 1), near),
    }


def profile(P, z: float, shrink: float = 0.0) -> tuple:
    """높이 z의 단면 값 (xb, xf, b): 등 · 앞 · 반폭. shrink만큼 안으로 들인다."""
    T = P.trunk

    def low(e, h, p=2.0):
        return e * (1.0 - z / h) ** p if z < h else 0.0

    def high(e, h):
        return e * ((z - (T.h - h)) / h) ** T.top_p if z > T.h - h else 0.0

    xf = T.front[0] - low(T.front[1], T.front[2], T.front[3]) - high(*T.top[0])
    b = T.side[0] - low(T.side[1], T.side[2], T.side[3]) - low(*T.bottom[0]) - high(*T.top[1])
    xb = -T.back + low(*T.bottom[1]) + high(*T.top[2])
    return xb + shrink, xf - shrink, b - shrink


_SKIN = {}


def skin(P, shrink: float = 0.0):
    """몸통 겉모양(곡면) 전체 솔리드(z 0 ~ h). shrink만큼 안으로 들인 것은 속 빈 자리를 만들 때 쓴다."""
    key = (id(P), round(shrink, 4))
    if key not in _SKIN:
        T = P.trunk
        zs = np.linspace(0.0, T.h, int(round(T.h / 3.0)) + 1)
        rows = []
        for z in zs:
            xb, xf, b = profile(P, float(z), shrink)
            rows.append((float(z), xb, xf, b, T.round[1] - shrink, T.round[0] - shrink, T.round_n[1], T.round_n[0]))
        _SKIN[key] = style.skin(rows)
    return _SKIN[key]


def _slab(z0: float, z1: float):
    return Pos(0, 0, (z0 + z1) / 2) * Box(400.0, 400.0, z1 - z0)


def _outer(P, z0: float, z1: float, shrink: float = 0.0):
    """몸통 겉모양의 z0~z1 조각. shrink만큼 안으로 들인다."""
    return skin(P, shrink) & _slab(z0, z1)


def _mount_cuts(P, fr, depth: float, up=None):
    """서보 하나를 벽에 잡는 구멍: 혼이 지나가는 큰 구멍 + 모서리 나사 구멍 넷(접시머리 자리는 벽 바깥 면). 벽 두께 depth.

    up = 서보 좌표에서 '위'가 되는 방향 (x, y)(세로 벽에 뚫는 구멍일 때) — 큰 구멍의 위를 45°로 뾰족하게 해서(물방울 모양) 받침 없이 뽑히게 한다.
    """
    from build123d import extrude
    S, R = P.servo, P.print
    t = S.body[2]
    r = R.horn_hole_d / 2
    hole = Pos(0, 0, t / 2 + depth / 2 - 0.5) * Cylinder(r, depth + 1.0)
    if up is not None:
        ux, uy = up
        k = 0.7071 * r
        roof = style.poly([(k * ux - k * uy, k * uy + k * ux), (2 * k * ux, 2 * k * uy), (k * ux + k * uy, k * uy - k * ux)])
        hole = hole + Pos(0, 0, t / 2 - 0.5) * extrude(roof, amount=depth + 1.0)
    return sv.place(hole + sv.mount_cut(S, P.fastener, 1, depth, "all"), fr)


def _surface(P, z: float, y: float, front: bool) -> tuple:
    """겉면 위의 점과 바깥을 향한 법선(높이 z · 좌우 y, 앞 또는 뒤)."""
    T = P.trunk

    def pt(zz, yy):
        xb, xf, b = profile(P, zz)
        pts = np.array(style.ring(xb, xf, b, T.round[1], T.round[0], T.round_n[1], T.round_n[0], zz, 1440))
        side = pts[(pts[:, 0] > (xb + xf) / 2) == front]
        return np.array([side[np.argmin(np.abs(side[:, 1] - yy)), 0], yy, zz])

    p = pt(z, y)
    ty, tz = pt(z, y + 1.0) - pt(z, y - 1.0), pt(z + 1.0, y) - pt(z - 1.0, y)
    n = np.cross(ty, tz)
    n = n / np.linalg.norm(n)
    return p, (n if (n[0] > 0) == front else -n)


def lid_tabs(P) -> list:
    """덮개 귀 넷: [(이름, y 가운데, 앞이면 True)]."""
    yb, yf = P.trunk.lid_tab[:2]
    return [("back_l", yb, False), ("back_r", -yb, False), ("front_l", yf, True), ("front_r", -yf, True)]


def lid_screws(P) -> list:
    """덮개를 통에 묶는 나사 넷: [(귀 바깥 면 위의 점, 바깥을 향한 방향)] — 귀 가운데에서 겉면에 수직으로."""
    th = P.trunk.lid_tab[3]
    return [_surface(P, split_z(P) - th / 2, y0, front) for _, y0, front in lid_tabs(P)]


def _tab_zone(P, y0: float, front: bool, grow: float = 0.0, down: float = 0.0, up: float = 0.5):
    """귀 하나가 차지하는 구역(상자): 좌우 폭 + grow, 통 윗 가장자리에서 아래로 높이 + down."""
    tw, th = P.trunk.lid_tab[2:4]
    top = split_z(P)
    x0, x1 = (0.0, 200.0) if front else (-200.0, 0.0)
    return _box_((x0, y0 - tw / 2 - grow, top - th - down), (x1, y0 + tw / 2 + grow, top + up))


def _lid_tab_holes(P):
    """덮개 귀의 나사 구멍 넷(접시머리 자리는 귀 바깥 면)."""
    F, T = P.fastener, P.trunk
    out = None
    for p, n in lid_screws(P):
        xax = np.cross(n, (0.0, 0.0, 1.0))
        hole = Plane(origin=tuple(p - n * T.skin), x_dir=tuple(xax / np.linalg.norm(xax)), z_dir=tuple(n)).location * sv.screw_cut(F, T.skin)
        out = hole if out is None else out + hole
    return out


def _tab_back_x(P) -> float:
    """등 쪽 덮개 귀 받침의 안쪽 면이 가장 앞으로 나오는 x(통 윗 가장자리에서)."""
    T = P.trunk
    return profile(P, split_z(P))[0] + T.skin + TAB_GAP + T.lid_tab[4] + 0.01


def _tab_boss_prisms(P) -> list:
    """통 안쪽 받침 넷이 놓일 자리: [(y–z 밑그림을 x로 뻗은 기둥 — 아래가 45° 뾰족하다, 나사 밑구멍)]."""
    F, T = P.fastener, P.trunk
    tw, th, bt = T.lid_tab[2:5]
    top = split_z(P)
    out = []
    for (_, y0, front), (p, n) in zip(lid_tabs(P), lid_screws(P)):
        hw, z1 = tw / 2 + 2.0, top - th - 1.5
        shape = style.poly([(y0 - hw, top + 5.0), (y0 + hw, top + 5.0), (y0 + hw, z1), (y0, z1 - hw), (y0 - hw, z1)])       # 위는 속 솔리드의 윗면(top + 1)보다 높게 — 면이 겹치면 불 연산이 틀린다
        prism = style.plate_x(shape, 0.0 if front else -200.0, 200.0 if front else _tab_back_x(P))        # 등 쪽 받침은 등 벽 앞까지만 — 더 뻗으면 옆벽 안쪽에 얇은 날개가 남는다
        xax = np.cross(n, (0.0, 0.0, 1.0))
        pilot = Plane(origin=tuple(p - n * (T.skin + TAB_GAP + bt / 2)), x_dir=tuple(xax / np.linalg.norm(xax)), z_dir=tuple(n)).location * Cylinder(F.d / 2 - 0.15, bt + 1.0)
        out.append((prism, pilot))
    return out


TAB_GAP = 0.2          # 덮개 귀 안쪽 면과 통의 받침 사이 틈


_PASS = {}


def _passage(P):
    """통 윗구멍을 지나갈 수 있는 자리: 윗 가장자리(가장 좁은 곳)의 안쪽 단면을 틈만큼 줄여 위아래로 뻗은 기둥. 안에 넣는 출력물은 이 안에 들어야 한다."""
    if id(P) not in _PASS:
        T, R = P.trunk, P.print
        s = T.skin + R.clearance
        xb, xf, b = profile(P, split_z(P), s)
        row = lambda z: (z, xb, xf, b, T.round[1] - s, T.round[0] - s, T.round_n[1], T.round_n[0])
        _PASS[id(P)] = style.skin([row(-5.0), row(T.h / 2), row(T.h + 30.0)])
    return _PASS[id(P)]


def cable_holes(P) -> dict:
    """케이블 구멍: 이름 → (가운데 점, 축 방향)."""
    T, R = P.trunk, P.print
    out = {}
    for s, sd in ((1, "l"), (-1, "r")):
        out[f"{sd}_leg"] = ((T.cable_floor_x, s * T.hip_y, R.floor / 2), (0, 0, 1))
        out[f"{sd}_arm"] = ((T.shoulder_x, s * (T.w / 2 - T.skin / 2), T.shoulder_z - T.cable_side_drop), (0, 1, 0))
        out[f"{sd}_neck"] = ((T.cable_lid[0], s * T.cable_lid[1], T.h - R.lid / 2), (0, 0, 1))
    return out


def _cable_cut(P, names):
    T = P.trunk
    out = None
    for n in names:
        c, ax = cable_holes(P)[n]
        if ax == (0, 0, 1):
            one = Pos(*c) * Cylinder(T.cable_d / 2, 8.0)
        else:                                                                    # 옆벽 구멍은 위가 45° 뾰족한 물방울 모양(받침 없이 뽑힌다)
            r = T.cable_d / 2
            drop = Pos(c[0], c[2]) * Circle(r) + style.poly([(c[0] - r * 0.7071, c[2] + r * 0.7071), (c[0] + r * 0.7071, c[2] + r * 0.7071), (c[0], c[2] + r * 1.4142)])
            one = style.plate_y(drop, c[1] - 4.0, c[1] + 4.0)
        out = one if out is None else out + one
    return out


def split_z(P) -> float:
    """통과 덮개가 만나는 높이."""
    return P.trunk.h - P.trunk.lid_h


def emblem_x(P) -> float:
    """가슴 고리 장식이 놓이는 앞면의 x(몸통 가운데 선)."""
    return profile(P, P.trunk.emblem[0])[1]


def tub(P):
    """통: 바닥 + 둘레 벽. 위가 열려 있어 받침 없이 바닥을 아래로 두고 뽑는다. 벽은 얇은 껍데기(trunk.skin)이고 서보가 붙는 자리 · 장식 뒤 · 덮개 귀 뒤만 두껍다.

    짓는 법: (겉 솔리드를 자른 것) − (속 솔리드). 곡면끼리 겹치거나 0.1 mm 안쪽으로 붙은 솔리드를 합치고 빼면 불 연산이 조용히 틀린 결과를 내서(귀 자리가 파이지 않았다),
    두꺼운 곳은 '속을 덜 판다'로 만든다 — 곡면은 늘 평평한 면(상자 · 기둥)과만 만난다.
    """
    S, T, R = P.servo, P.trunk, P.print
    top = split_z(P)
    F = servo_frames(P)
    w, l, th = S.body
    zc, ew, eh, er, dp = T.emblem
    ex = emblem_x(P)
    bt = T.lid_tab[4]
    # 겉: z 0 ~ top, 옆은 폭 w에서 평평하게(어깨 혼이 나오는 면). 덮개 귀가 들어갈 자리는 벽 안쪽으로 물린 면까지만 남긴다
    zones = None
    for _, y0, front in lid_tabs(P):
        z = _tab_zone(P, y0, front, grow=0.25, down=0.25, up=1.0)
        zones = z if zones is None else zones + z
    clip = _slab(0.0, top) & Box(400.0, T.w, 400.0)
    outer = (skin(P) & (clip - zones)) + (skin(P, T.skin + TAB_GAP) & (clip & zones))
    # 속: 껍데기 두께 안쪽, 바닥 위. 살로 남길 자리(keep)는 속에서 뺀다
    cavity = skin(P, T.skin) & _slab(R.floor, top + 1.0)
    pad_lo, pad_hi = T.shoulder_x + S.axis_from_end - S.body[1] - 1.5, T.shoulder_x + S.axis_from_end + 1.5
    z_pad = T.shoulder_z - S.body[0] / 2 - 1.5
    for sgn in (1, -1):                                                          # 어깨 서보가 붙는 자리: 벽을 print.wall 두께로(안쪽 면이 평평하다). 밑은 45°로 시작한다(받침 없이)
        yi, yo = sgn * (T.w / 2 - R.wall), sgn * (T.w / 2 + 20.0)
        keep = style.poly([(yi, z_pad), (yi + sgn * 1.0, z_pad - 1.0), (yo, z_pad - 1.0), (yo, top + 2.0), (yi, top + 2.0)])
        cavity = cavity - style.plate_x(keep, pad_lo, pad_hi)
    rb = max(ew, eh) / 2 + 3.0                                                   # 장식 홈 뒤의 덧살: 아래가 45° 뾰족한 물방울 모양(받침 없이 뽑힌다)
    drop = Pos(0, zc) * Circle(rb) + style.poly([(-rb * 0.7071, zc - rb * 0.7071), (rb * 0.7071, zc - rb * 0.7071), (0.0, zc - rb * 1.4142)])
    cavity = cavity - (style.plate_x(drop, 0.0, 200.0) - skin(P, T.skin + BOSS_T))
    for keep in _led_mount(P):                                                   # LED 기판 자리: 기둥 넷 · 아래 받침 둘 · 걸쇠
        cavity = cavity - keep
    for keep in _tray_posts(P) + _deck_rests(P):                                 # 배터리 받침판을 얹는 기둥 넷, 보드 받침판의 귀가 닿는 살 넷
        cavity = cavity - keep
    bosses = _tab_boss_prisms(P)
    deep = skin(P, T.skin + TAB_GAP + bt)
    for prism, _ in bosses:                                                      # 덮개 귀 뒤의 받침 넷
        cavity = cavity - (prism - deep)
    body = outer - cavity
    body = body - _emblem_pocket(P)                                              # 삼각형 창(45° 턱 + 벽을 뚫는 창 — 조각을 밖에서 끼우고, LED 빛이 이리로 나온다)
    room = Pos(0, S.axis_from_end - l / 2, -R.clearance / 2) * Box(w + 2 * R.clearance, l + 2 * R.clearance, th + R.clearance)   # 서보 몸체 + 틈(붙는 면 쪽은 딱 맞게)
    for n in ("l_hip_yaw", "r_hip_yaw"):
        body = body - _mount_cuts(P, F[n], R.floor) - sv.place(room, F[n])
    for n, up in (("l_shoulder", (1.0, 0.0)), ("r_shoulder", (-1.0, 0.0))):      # 서보 좌표의 x가 왼쪽 서보에서는 위, 오른쪽에서는 아래를 본다
        body = body - _mount_cuts(P, F[n], R.wall, up) - sv.place(room, F[n])
    c = stack_box(P)
    C = P.controller
    jy, jz = c["y1"] - C.jack[0], c["z0"] + C.shield_top + C.jack[1]
    jw, jh = C.jack_hole
    jack = Pos(jy, jz) * style.poly([(-jw / 2, -jh / 2), (jw / 2, -jh / 2), (jw / 2, jh / 2), (0.0, jh / 2 + jw / 2), (-jw / 2, jh / 2)])
    body = body - style.plate_x(jack, -T.back - 2.0, -T.back + 4.0)                                  # 뒷벽: 충전 잭(위는 45° 지붕 — 받침 없이)
    for (v0, v1, lo, hi), zref in ((C.window, c["z0"] + C.shield_top), (C.usb_window, c["z0"] + 1.6)):          # 왼쪽 벽의 창 둘: 스위치(구동 보드 높이) · USB-C(UNO Q 높이)
        body = body - _box_((c["x0"] + v0, T.w / 2 - 5.0, zref + lo), (c["x0"] + v1, T.w / 2 + 2.0, zref + hi))
    body = body - _cable_cut(P, ("l_leg", "r_leg", "l_arm", "r_arm"))                                # 케이블 구멍: 다리(바닥) · 팔(옆벽)
    body = body - _deck_screw_cuts(P)                                                                # 보드 받침판을 묶는 나사 구멍 넷(옆 둘 · 등 둘)
    for _, pilot in bosses:
        body = body - pilot
    return style.tidy(body)


def _emblem_sketch(P, shrink: float = 0.0):
    """가슴 장식의 앞모습(y, z): 아래로 뾰족한 둥근 삼각형. shrink만큼 작게(끼우는 조각)."""
    zc, ew, eh, er, _ = P.trunk.emblem
    k = 1.0 - 2.0 * shrink / min(ew, eh)
    return style.poly([(-ew / 2 * k, zc + eh / 2 * k), (ew / 2 * k, zc + eh / 2 * k), (0.0, zc - eh / 2 * k)], er * k)


BOSS_T = 2.0           # 가슴 창 둘레의 덧살 두께(벽 안쪽으로)
PLUG_IN = 0.6          # 창의 곧은 부분이 45° 턱의 끝보다 안으로 들어간 양(조각이 걸리는 턱)
PARTS = ("battery", "controller", "led")      # 몸통 안에 드는 것 가운데 서보가 아닌 것


def _emblem_wedge(P, shrink: float = 0.0):
    """가슴 창의 턱: 겉면에서 안으로 dp만큼, 들어갈수록 45°로 좁아지는 삼각 쐐기."""
    from build123d import extrude
    dp = P.trunk.emblem[4]
    ex = emblem_x(P)
    return Plane(origin=(ex, 0, 0), x_dir=(0, -1, 0), z_dir=(-1, 0, 0)) * extrude(_emblem_sketch(P, shrink), amount=dp, taper=45.0)


def _emblem_pocket(P):
    """가슴 창: 45° 턱 + 벽과 덧살을 뚫는 곧은 창(턱보다 조금 작다 — 조각이 안으로 빠지지 않는다)."""
    dp = P.trunk.emblem[4]
    ex = emblem_x(P)
    through = style.plate_x(_emblem_sketch(P, dp + PLUG_IN), ex - 12.0, ex - dp + 0.01)
    return _emblem_wedge(P) + through + style.plate_x(_emblem_sketch(P), ex - 0.01, ex + 5.0)


def emblem(P):
    """가슴 삼각형 조각: 밖에서 창에 끼운다(턱에 걸린다). LED를 달면 반투명 레진으로 굳힌 것(틀은 emblem_mold), 달지 않으면 몸통과 같은 색으로 뽑은 것."""
    T = P.trunk
    dp = T.emblem[4]
    ex = emblem_x(P)
    body = style.plate_x(_emblem_sketch(P, dp + PLUG_IN + 0.2), ex - T.skin - BOSS_T, ex - dp + 0.01)
    return _emblem_wedge(P, 0.2) + body


def emblem_mold(P):
    """삼각형 조각을 레진으로 굳히는 틀(선택 — 조립 부품이 아니다): 조각 모양으로 파인 덩어리. 조각의 앞면이 위로 열려 있어 레진을 가득 부으면 앞면이 평평하게 굳는다."""
    T = P.trunk
    zc, ew, eh, er, dp = T.emblem
    ex = emblem_x(P)
    depth = T.skin + BOSS_T
    block = _box_((ex - depth - 3.0, -ew / 2 - 5.0, zc - eh / 2 - 5.0), (ex, ew / 2 + 5.0, zc + eh / 2 + 5.0))
    cavity = _emblem_wedge(P) + style.plate_x(_emblem_sketch(P, dp + PLUG_IN), ex - depth, ex - dp + 0.01)
    return block - cavity


LED_SIDE = -1          # Qwiic 케이블을 꽂는 쪽: 오른쪽(−y) 단자 — UNO Q의 Qwiic 단자가 USB-C의 반대쪽 변(몸통 오른쪽)에 있다. 걸쇠는 그 반대쪽(왼쪽)


def led_frame(P) -> dict:
    """LED 기판(Arduino Modulino Pixels)의 자리: LED 면이 가슴 창을 보게 앞벽 안쪽에 세운다. LED 줄(기판 가운데)이 삼각형의 무게중심 높이에 온다. 끝 좌표와 구멍 자리."""
    T, D = P.trunk, P.led
    zc = T.emblem[0] + T.emblem[2] / 6.0                      # 아래로 뾰족한 삼각형의 무게중심
    x1 = emblem_x(P) - T.skin - BOSS_T - D.gap                # 기판의 LED 면
    hy, hz = D.holes[0] / 2, D.holes[1] / 2
    lt, lh, play = D.lip
    return {"x0": x1 - D.board[2], "x1": x1, "y": D.board[0] / 2, "zc": zc, "z0": zc - D.board[1] / 2, "z1": zc + D.board[1] / 2,
            "xr": x1 - D.board[2] - play - lt,               # 기판 뒤의 살(턱 · 걸쇠)이 가장 뒤로 나오는 곳 — 보드 묶음이 지나가는 길보다 앞이어야 한다
            "holes": [(sy * hy, zc + sz * hz) for sy in (1, -1) for sz in (1, -1)]}


def _led_nose(P):
    """걸쇠의 코: 막대 안쪽 면에서 기판 뒤로 나온 작은 턱. 밑은 45°(받침 없이), 뒤 안쪽 모서리는 비스듬하다(기판을 밀면 막대가 옆으로 밀려났다가 기판 뒤로 돌아온다)."""
    from build123d import extrude
    D = P.led
    lf = led_frame(P)
    lt = D.lip[0]
    grab, zn = D.latch[2], D.latch[3]
    s = -LED_SIDE
    xr, zc, hy = lf["xr"], lf["zc"], lf["y"]
    yo, yi = hy + 0.4, hy - grab                               # 막대 속으로 0.1 물리고, 기판 가장자리를 grab만큼 덮는다
    z0, z1 = zc + zn - 3.0, zc + zn + 3.0
    nose = style.plate_x(style.poly([(s * yo, z0 - (yo - yi)), (s * yi, z0), (s * yi, z1), (s * yo, z1)]), xr, xr + lt)
    lead = style.poly([(xr - 0.1, s * (yi - 0.1)), (xr - 0.1, s * hy), (xr + 0.65 * lt, s * (yi - 0.1))])
    return nose - Pos(0, 0, z0 - 3.0) * extrude(lead, amount=z1 - z0 + 4.0)


def led_nose_box(P):
    """걸쇠의 코가 든 상자 — 기판을 끼우는 길을 볼 때 통에서 빼는 곳(코는 휘어서 비켜난다)."""
    D = P.led
    lf = led_frame(P)
    s = -LED_SIDE
    ya, yb = s * (lf["y"] - D.latch[2] - 0.1), s * (lf["y"] + 0.25)
    return _box_((lf["xr"] - 0.1, min(ya, yb), lf["zc"] + D.latch[3] - 4.5), (lf["xr"] + D.lip[0] + 0.1, max(ya, yb), lf["zc"] + D.latch[3] + 3.1))


def _led_mount(P) -> list:
    """LED 기판 자리의 살 — 속에서 빼서 남길 것들. 모두 받침 없이 뽑힌다(세로로 선 것이거나 밑이 45°).

    - 앞 받침 기둥 넷: 기판 구멍 둘레의 금색 고리에 닿는다. 위 둘에는 구멍에 끼는 못 — 기판의 높이와 좌우를 잡는다.
    - 아래 모서리 받침 둘: 기판 아래 변이 앉는 바닥 + 뒤에서 잡는 낮은 턱. 기판은 아래 변을 턱 뒤에 넣고 위를 앞으로 밀어 못에 끼운다.
    - 걸쇠: 케이블 반대쪽(왼쪽) 가장자리를 따라 선 막대. 끝의 코가 기판 위 모서리를 뒤에서 잡는다.
    기판 뒤로 나오는 살(턱 · 코)은 0.9 mm뿐이다 — 보드 묶음이 지나가는 길(묶음 앞 + 0.8)보다 앞에 있어야 한다.
    """
    from build123d import Cone
    D = P.led
    lf = led_frame(P)
    r = D.post_r
    r0, r1, pl = D.peg
    lt, lh, play = D.lip
    bt, bw = D.latch[:2]
    x1, xr, zc, hy = lf["x1"], lf["xr"], lf["zc"], lf["y"]
    zf = lf["z0"] - play                                      # 바닥 윗면
    out = []
    for py, pz in lf["holes"]:
        drop = Pos(py, pz) * Circle(r) + style.poly([(py - r * 0.7071, pz - r * 0.7071), (py + r * 0.7071, pz - r * 0.7071), (py, pz - r * 1.4142)])
        out.append(style.plate_x(drop, x1, 200.0))
        if pz > zc:                                           # 위 둘: 못(끝으로 갈수록 가늘다). 뿌리는 기둥 속으로 0.5
            out.append(Pos(x1 - pl / 2 + 0.25, py, pz) * (Rot(Y=-90) * Cone(r0, r1, pl + 0.5)))
    wedge = style.poly([(xr, zf + lh + play), (xr + lt, zf + lh + play), (xr + lt, zf), (200.0, zf), (200.0, zf - 1.2 - (200.0 - xr)), (xr, zf - 1.2)])      # (x, z): 턱 + 바닥 + 45° 밑면
    s = -LED_SIDE                                             # 걸쇠 쪽
    y_in = D.holes[0] / 2 - r - 0.5
    for sgn, y_out in ((s, hy + 0.3 + bt), (-s, hy + 0.4)):   # 걸쇠 쪽 받침은 막대의 뿌리까지
        out.append(style.plate_y(wedge, min(sgn * y_in, sgn * y_out), max(sgn * y_in, sgn * y_out)))
    ya, yb = s * (hy + 0.3), s * (hy + 0.3 + bt)
    out.append(_box_((xr, min(ya, yb), zf - 0.5), (xr + bw, max(ya, yb), zc + D.latch[3] + 3.0)))                   # 걸쇠 막대(벽에서 떨어져 서 있다 — 옆으로 휜다)
    out.append(_led_nose(P))
    return out


def led_plug_zone(P):
    """LED 기판의 케이블 자리: 케이블 쪽 단자 바깥으로 플러그가 나오고 전선이 꺾이는 곳 — 비어 있어야 한다."""
    D = P.led
    lf = led_frame(P)
    ln, wd, ht = D.plug
    ya, yb = LED_SIDE * lf["y"], LED_SIDE * (lf["y"] + ln)
    return _box_((lf["x1"] + 0.3, min(ya, yb), lf["zc"] - wd / 2), (lf["x1"] + 0.3 + ht, max(ya, yb), lf["zc"] + wd / 2))


def lid(P):
    """덮개: 둘레가 안으로 넘어가는 뚜껑(안은 비어 있다) + 통 안쪽에 끼는 테 + 통 바깥으로 내려오는 귀 넷. 목 팬 서보가 밑에 매달린다. 윗면을 베드에 놓고 뒤집어 뽑는다.

    귀는 겉 껍데기 그대로(두께 trunk.skin)라 통 벽의 홈에 들어가면 겉면이 이어진다. 겉면이 겹치는 솔리드끼리 합치면 실패하므로, 겉 솔리드에서 구역을 한 번에 잘라 낸다.
    """
    S, T, R = P.servo, P.trunk, P.print
    top = split_z(P)
    th = T.lid_tab[3]
    region = _slab(top, T.h)
    for _, y0, front in lid_tabs(P):
        region = region + _tab_zone(P, y0, front, up=1.0)
    body = (skin(P) & region) - (skin(P, 1.5 * T.skin) & _slab(top - 1.0, T.h - R.lid)) - (skin(P, T.skin) & _slab(top - th - 1.0, top + 0.01))
    lip0 = T.shoulder_z + S.body[0] / 2 + R.clearance
    lip = ((skin(P, T.skin + R.clearance) - skin(P, 2 * T.skin + R.clearance)) & _slab(lip0, top + 0.5)) & _passage(P)
    for _, y0, front in lid_tabs(P):                                                                 # 통 안쪽 받침이 있는 곳은 테를 비운다
        lip = lip - _tab_zone(P, y0, front, grow=2.6, down=12.0)
    body = (body + lip) - _lid_tab_holes(P)
    return style.tidy(body - _mount_cuts(P, servo_frames(P)["neck_pan"], R.lid) - _cable_cut(P, ("l_neck", "r_neck")))


def stack_box(P) -> dict:
    """보드 묶음(UNO Q + 구동 보드)이 차지하는 상자의 끝 좌표. 단자 변은 왼쪽(+y), 충전 잭이 있는 변은 뒤(−x)."""
    T, R, C = P.trunk, P.print, P.controller
    x0 = -T.back + T.skin + C.back_gap
    y1 = T.w / 2 - R.wall - C.edge_gap
    z0 = T.deck_z + T.deck_t + C.standoff                     # UNO Q 기판 밑면(받침 기둥 위)
    return {"x0": x0, "x1": x0 + C.pcb[0], "y0": y1 - C.pcb[1], "y1": y1, "z0": z0, "z1": z0 + C.stack_h}


EAR_GAP = 0.2          # 받침판 귀의 바깥 면과 통의 받침 면 사이 틈


def uno_holes(P) -> list:
    """UNO Q 고정 구멍 넷의 자리 (x, y) — USB-C 변이 왼쪽(+y), 아날로그 단자 쪽 긴 변이 뒤(−x)."""
    c = stack_box(P)
    return [(c["x0"] + v, c["y1"] - u) for u, v in P.controller.holes]


def _side_y(P, z: float, x: float, shrink: float = 0.0) -> float:
    """높이 z · 앞뒤 자리 x에서 옆면까지의 반폭(겉면을 shrink만큼 안으로 들인 것)."""
    T = P.trunk
    xb, xf, b = profile(P, z, shrink)
    pts = np.array(style.ring(xb, xf, b, T.round[1] - shrink, T.round[0] - shrink, T.round_n[1], T.round_n[0], z, 2880))
    left = pts[pts[:, 1] > 0]
    return float(left[np.argmin(np.abs(left[:, 0] - x)), 1])


def deck_ears(P) -> list:
    """보드 받침판을 통에 묶는 귀 넷(옆벽에 둘씩). p = 통 안쪽 받침 면 위의 나사 자리, n = 바깥을 향한 방향, wall = 그 자리의 벽 두께.

    받침 면은 통 윗구멍(가장 좁은 곳 — 모서리가 둥글어 앞뒤 끝으로 갈수록 좁다)을 곧게 지나온 귀가 닿을 수 있는 곳에 둔다. 그래서 벽이 그 자리만 두꺼워진다.
    """
    T, R = P.trunk, P.print
    xs, ew, et, eh, sh = T.deck_ear
    ze = T.deck_z + T.deck_t + eh / 2
    s = T.skin + R.clearance
    out = []
    for ex, fb in zip(xs, ("back", "front")):
        reach = min(_side_y(P, split_z(P), ex + d, s) for d in (-ew / 2, 0.0, ew / 2)) - 0.03          # 귀 바깥 면이 닿을 수 있는 반폭
        y_out = min(_side_y(P, ze, ex), T.w / 2)
        for sgn, sd in ((1, "l"), (-1, "r")):
            out.append({"name": f"{fb}_{sd}", "p": np.array([ex, sgn * (reach + EAR_GAP), ze]), "n": np.array([0.0, float(sgn), 0.0]), "wall": float(y_out - (reach + EAR_GAP))})
    return out


def _deck_rests(P) -> list:
    """보드 받침판의 귀 넷이 닿는 통 안쪽 살 — 속에서 빼서 남길 것들: 벽을 그 자리만 두껍게 하고(나사 머리 밑 살), 귀 밑으로 받침 턱을 낸다(밑은 45°)."""
    T = P.trunk
    xs, ew, et, eh, sh = T.deck_ear
    zs, zt = T.deck_z, T.deck_z + T.deck_t + eh + 1.5
    hw = ew / 2 + 1.0
    out = []
    for e in deck_ears(P):
        px, py = float(e["p"][0]), float(e["p"][1])
        sg, yb = (1.0 if py > 0 else -1.0), abs(py)
        pts = [(sg * 80.0, zt), (sg * yb, zt), (sg * yb, zs), (sg * (yb - sh), zs), (sg * (yb - sh), zs - 1.0), (sg * 80.0, zs - 1.0 - (80.0 - (yb - sh)))]
        out.append(style.plate_x(style.poly(pts), px - hw, px + hw))
    return out


def _deck_screw_cuts(P):
    """보드 받침판 귀의 나사 구멍 넷(벽 밖에서 — 접시머리 자리는 겉면)."""
    out = None
    for e in deck_ears(P):
        n = e["n"]
        xax = (1.0, 0.0, 0.0) if abs(n[1]) > 0.5 else (0.0, 1.0, 0.0)
        hole = Plane(origin=tuple(e["p"]), x_dir=xax, z_dir=tuple(n)).location * sv.screw_cut(P.fastener, e["wall"])
        out = hole if out is None else out + hole
    return out


def inner_bolts(P) -> dict:
    """몸통 안쪽을 묶는 나사(서보 나사가 아닌 것): 묶음 이름 → [{p, n, wall, through, into}].

    p = 맞닿는 면 위의 나사 자리, n = 머리 쪽(드라이버가 오는 쪽) 방향, wall = 나사가 지나가는 벽 두께, through = 그 벽이 있는 부품(없으면 None), into = 나사가 물리는 부품.
    - deck: 보드 받침판의 귀 넷 — 통 벽 밖에서.
    - uno: UNO Q의 고정 구멍 넷 — 위에서 받침 기둥으로(구동 보드를 꽂기 전에, 책상에서). 기판은 상자로만 그려서 구멍은 보지 않는다.
    """
    T, C = P.trunk, P.controller
    z = T.deck_z + T.deck_t + C.standoff
    return {"deck": [{"p": e["p"], "n": e["n"], "wall": e["wall"], "through": "tub", "into": "deck"} for e in deck_ears(P)],
            "uno": [{"p": np.array([hx, hy, z]), "n": np.array([0.0, 0.0, 1.0]), "wall": 1.6, "through": None, "into": "deck"} for hx, hy in uno_holes(P)]}


def tray_posts(P) -> list:
    """통 바닥에서 올라온 받침 기둥 넷의 자리: [(x, y, 못이 있으면 True)]. 뒤 둘에 못."""
    xs, py = P.trunk.tray_post[0], P.trunk.tray_post[1]
    return [(px, s * py, px == min(xs)) for px in xs for s in (1, -1)]


def _tray_posts(P) -> list:
    """받침 기둥 넷(+ 뒤 둘의 못) — 속에서 빼서 남길 것들."""
    T, R = P.trunk, P.print
    (dx, dy), (pr, ph) = T.tray_post[2], T.tray_post[3]
    out = []
    for px, py, peg in tray_posts(P):
        out.append(_box_((px - dx / 2, py - dy / 2, R.floor - 0.5), (px + dx / 2, py + dy / 2, T.tray_z)))
        if peg:
            out.append(Pos(px, py, T.tray_z + ph / 2 - 0.25) * Cylinder(pr, ph + 0.5))
    return out


def _legs(pts, z0: float, z1: float):
    legs = None
    for x, y in pts:
        leg = Pos(x, y, (z0 + z1) / 2) * Box(4.0, 6.0, z1 - z0)
        legs = leg if legs is None else legs + leg
    return legs


def _windows(rects: list, z: float):
    """받침판의 무게를 더는 창들. rects = [(x0, x1, y0, y1)] — 다리가 서는 자리와 둘레 살은 남긴다."""
    out = None
    for x0, x1, y0, y1 in rects:
        win = style.rbox((x0, y0, z - 1.0), (x1, y1, z + 4.0), 3.0)
        out = win if out is None else out + win
    return out


def _room(P):
    """안쪽 부품(받침판)이 들어갈 수 있는 자리: 껍데기 안쪽에서 틈만큼 더 들어간 곳이면서 통 윗구멍과 덮개 귀 받침 넷 사이를 지나갈 수 있는 곳."""
    T, R = P.trunk, P.print
    tw, bt = T.lid_tab[2], T.lid_tab[4]
    room = skin(P, T.skin + R.clearance) & _passage(P)
    s = T.skin + TAB_GAP + bt + R.clearance + 0.3
    xb, xf, b = profile(P, split_z(P), s)
    inner = style.skin([(z, xb, xf, b, T.round[1] - s, T.round[0] - s, T.round_n[1], T.round_n[0]) for z in (-5.0, T.h / 2, T.h + 30.0)])     # 받침 안쪽 면보다 안
    for _, y0, front in lid_tabs(P):
        hw = tw / 2 + 2.0 + R.clearance + 0.3
        col = _box_((0.0 if front else -200.0, y0 - hw, -5.0), (200.0 if front else _tab_back_x(P) + R.clearance + 0.3, y0 + hw, T.h + 30.0))
        room = room - (col - inner)
    lf = led_frame(P)                                         # LED 기판과 그 받침 · 걸쇠가 선 자리(앞벽 가운데)는 위아래로 비운다
    hw = lf["y"] + 0.3 + P.led.latch[0] + 0.5
    return room - _box_((lf["xr"] - 0.5, -hw, -5.0), (200.0, hw, T.h + 30.0))


def tray(P):
    """배터리 받침판: 통 바닥의 기둥 넷 위에 얹는 판(뒤 기둥 둘의 못이 구멍에 들어가 자리를 잡는다) + 배터리 팩의 네 모서리를 잡는 낮은 턱. 밑면을 베드에 놓고 뽑는다.

    나사는 없다 — 팩 위의 폼 패드와 보드 받침판이 위에서 누른다.
    """
    T, B = P.trunk, P.battery
    rt, rh, gap = B.rim
    (dx, dy), (pr, ph) = T.tray_post[2], T.tray_post[3]
    hx, hy = B.pack[0] / 2 + gap, B.pack[1] / 2 + gap
    xs = T.tray_post[0]
    z0, z1 = T.tray_z, T.tray_z + T.tray_t
    plate = style.rbox((min(min(xs) - dx / 2 - 1.5, -hx - rt), -hy - rt, z0), (max(max(xs) + dx / 2 + 1.5, hx + rt), hy + rt, z1), 2.0)
    ring = _box_((-hx - rt, -hy - rt, z1 - 0.1), (hx + rt, hy + rt, z1 + rh)) - _box_((-hx, -hy, z1 - 1.0), (hx, hy, z1 + rh + 1.0))
    ring = ring - _box_((-hx + 9.0, -200.0, z1), (hx - 9.0, 200.0, z1 + rh + 1.0)) - _box_((-200.0, -hy + 12.0, z1), (200.0, hy - 12.0, z1 + rh + 1.0))     # 모서리 넷만 남긴다(가운데는 손가락 · 전선 자리)
    wins = _windows([(-hx + 5.0, hx - 14.0, s0, s1) for s0, s1 in ((5.0, hy - 5.0), (-hy + 5.0, -5.0))], z0)
    out = (plate - wins) + ring
    for px, py, peg in tray_posts(P):
        if peg:
            out = out - Pos(px, py, (z0 + z1) / 2) * Cylinder(pr + 0.2, T.tray_t + 1.0)
    return out & _room(P)


def deck(P):
    """보드 받침판: 윗면의 받침 기둥 넷에 UNO Q를 나사로 묶고(책상에서), 통에 내려 귀 넷을 벽 밖에서 나사로 묶는다. 밑면을 베드에 놓고 뽑는다.

    옆은 보드 묶음 폭만큼만 덮는다 — 그 바깥(벽 쪽)은 케이블이 위아래로 지나가는 자리다. 창 둘은 UNO Q 밑면의 긴 커넥터(5 mm)가 내려오는 자리를 비킨다.
    """
    T, R, C, F = P.trunk, P.print, P.controller, P.fastener
    c = stack_box(P)
    xs, ew, et, eh, sh = T.deck_ear
    z0, z1 = T.deck_z, T.deck_z + T.deck_t
    hw = ew / 2 + 1.0
    plate = _box_((-200.0, c["y0"] - 2.5, z0), (200.0, c["y1"] + 2.5, z1))
    for e in deck_ears(P):                                                                               # 귀로 가는 팔(귀 바깥 면까지)
        ex, ye = float(e["p"][0]), float(e["p"][1]) - float(e["n"][1]) * EAR_GAP
        plate = plate + _box_((ex - hw, min(0.0, ye), z0), (ex + hw, max(0.0, ye), z1))
    ym, rib = (c["y0"] + c["y1"]) / 2, 5.0                                                               # 가운데 살(폭 10): 밑에 폼 패드를 붙여 배터리 팩을 누른다
    wins = _windows([(c["x0"] + 5.8, c["x1"] - 5.8, ya, yb) for ya, yb in ((c["y0"] + 6.0, ym - rib), (ym + rib, c["y1"] - 6.0))], z0)
    out = (plate - wins) & _room(P)
    for e in deck_ears(P):                                                                               # 귀 덩이(윗면) + 나사 밑구멍
        p, n = e["p"] - e["n"] * EAR_GAP, e["n"]
        lo, hi = p - n * et - np.array([ew / 2, 0.0, 0.0]), p + np.array([ew / 2, 0.0, 0.0])
        blk = _box_((min(lo[0], hi[0]), min(lo[1], hi[1]), z1 - 0.1), (max(lo[0], hi[0]), max(lo[1], hi[1]), z1 + eh))
        pilot = Plane(origin=tuple(p - n * (et / 2)), x_dir=(1.0, 0.0, 0.0), z_dir=tuple(n)).location * Cylinder(F.d / 2 - 0.15, et + 1.0)
        out = (out + blk) - pilot
    for hx, hy in uno_holes(P):                                                                          # UNO Q 받침 기둥 넷
        out = out + Pos(hx, hy, z1 + C.standoff / 2 - 0.05) * Cylinder(C.boss_r, C.standoff + 0.1)
    out = out & _room(P)
    for hx, hy in uno_holes(P):                                                                          # 나사 밑구멍(기둥과 판을 지난다)
        out = out - Pos(hx, hy, z1 + C.standoff - 2.3) * Cylinder(F.d / 2 - 0.15, 5.0)
    return out


def _box_(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return Pos(*((lo + hi) / 2)) * Box(*(hi - lo))


def contents(P) -> dict:
    """안에 드는 것: 서보 다섯(겉모양), 배터리 팩, 보드 묶음, LED 기판 — 이름 → 솔리드."""
    T, B, D = P.trunk, P.battery, P.led
    out = {n: sv.place(sv.envelope(P.servo), fr) for n, fr in servo_frames(P).items()}
    out["battery"] = Pos(0, 0, T.tray_z + T.tray_t + B.pack[2] / 2) * Box(*B.pack)
    out["controller"] = controller(P)
    out["led"] = led_board(P)
    return out


def controller(P):
    """보드 묶음의 겉모양: UNO Q 기판 밑면에서 구동 보드 부품 꼭대기까지의 상자 + UNO Q 밑면의 긴 커넥터 둘 + 왼쪽 변 밖으로 나온 스위치."""
    C = P.controller
    c = stack_box(P)
    out = _box_((c["x0"], c["y0"], c["z0"]), (c["x1"], c["y1"], c["z1"]))
    us, uw, (v0, v1), uh = C.under
    for u in us:                                                                                         # u = USB-C 변(왼쪽, +y)에서, v = 뒤 긴 변에서
        out = out + _box_((c["x0"] + v0, c["y1"] - u - uw, c["z0"] - uh), (c["x0"] + v1, c["y1"] - u, c["z0"] + 0.1))
    w0, w1, lo, hi = C.window
    zt = c["z0"] + C.shield_top
    return out + _box_((c["x0"] + w0 + 1.4, c["y1"] - 0.1, zt + lo + 1.3), (c["x0"] + w1 - 1.5, c["y1"] + 3.7, zt + hi - 1.3))      # 스위치(변 밖으로 3.64)


def led_board(P):
    """LED 기판의 겉모양: 기판(구멍 넷) + LED 면의 Qwiic 단자 둘 + LED 줄."""
    D = P.led
    lf = led_frame(P)
    x0, x1, zc, hy = lf["x0"], lf["x1"], lf["zc"], lf["y"]
    led = _box_((x0, -hy, lf["z0"]), (x1, hy, lf["z1"]))
    for py, pz in lf["holes"]:
        led = led - Pos((x0 + x1) / 2, py, pz) * (Rot(Y=90) * Cylinder(D.holes[2] / 2, D.board[2] + 1.0))
    cd, cw, ch = D.connector
    for s in (1, -1):
        ya, yb = s * (hy - cd), s * hy
        led = led + _box_((x1 - 0.1, min(ya, yb), zc - cw / 2), (x1 + ch, max(ya, yb), zc + cw / 2))
    ll, lw, lh = D.leds
    return led + _box_((x1 - 0.1, -ll / 2, zc - lw / 2), (x1 + lh, ll / 2, zc + lw / 2))


def part_mass(P, name: str) -> float:
    """서보가 아닌 사는 부품의 무게(g) — 몸통 안의 셋과 머리의 자석 링."""
    return {"battery": P.battery.mass, "controller": P.controller.mass, "led": P.led.mass, "phone_ring": P.head.ring[4]}[name]


def parts(P) -> dict:
    return {"tub": tub(P), "lid": lid(P), "tray": tray(P), "deck": deck(P)}


def trim(P) -> dict:
    """색 다른 장식 출력물(구조와 상관없다)."""
    return {"emblem": emblem(P)}


def check(P) -> dict:
    """겹침(부피 mm³): 안에 드는 것끼리, 안에 드는 것과 출력 부품. 혼이 지나가는 자리는 뚫려 있어야 하므로 모두 0이어야 한다."""
    pr, co = parts(P), contents(P)
    rows = {}
    names = list(co)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            rows[f"{a} × {b}"] = style.vol(co[a] & co[b])
        for pn, ps in pr.items():
            rows[f"{a} × {pn}"] = style.vol(co[a] & ps)
    return rows


def figure(P, path: Path):
    from PIL import Image, ImageDraw
    from cad import render
    from cad.scene import font
    pr, co = parts(P), contents(P)
    blue, orange, green = (0.20, 0.32, 0.62, 1.0), (0.95, 0.60, 0.20, 1.0), (0.25, 0.65, 0.35, 1.0)
    inner = [render.Item(n, s, orange if n == "battery" else green if n in ("controller", "led") else blue) for n, s in co.items()]
    shell = [render.Item("tub", pr["tub"], (0.80, 0.83, 0.88, 0.35)), render.Item("lid", pr["lid"], (0.80, 0.83, 0.88, 0.35))]
    tray_i = [render.Item("tray", pr["tray"], (0.70, 0.72, 0.76, 1.0)), render.Item("deck", pr["deck"], (0.70, 0.72, 0.76, 1.0))]
    solid = [render.Item("tub", pr["tub"], (0.80, 0.83, 0.88, 1.0)), render.Item("lid", pr["lid"], (0.72, 0.76, 0.82, 1.0))]
    # 보는 방향 = 물체에서 카메라 쪽(x 앞, y 왼쪽, z 위)
    views = [("겉모양 — 앞 왼쪽 위", solid + inner, (1.0, 0.8, 0.5)), ("안 — 앞 왼쪽 위(통 · 덮개 반투명)", shell + tray_i + inner, (1.0, 0.8, 0.5)),
             ("뒤 왼쪽 위 — 충전 잭 구멍과 스위치 창", solid + inner, (-1.0, 0.8, 0.5)), ("안 — 뒤 왼쪽 위", shell + tray_i + inner, (-1.0, 0.8, 0.5)), ("덮개와 목 서보를 뗀 모습 — 위", [solid[0]] + tray_i + inner[:4] + inner[5:], (0.3, 0.2, 1.0)),
             ("밑 — 고관절 요 혼 구멍", solid + inner, (0.6, 0.5, -1.0))]
    ims = []
    for cap, items, d in views:
        arr, _ = render.render_view(items, d, (0, 0, 1), px=760)
        im = Image.fromarray(arr)
        ImageDraw.Draw(im).text((14, 10), cap, fill=(30, 30, 30), font=font(24))
        ims.append(im)
    W, H = sum(i.size[0] for i in ims), max(i.size[1] for i in ims) + 60
    out = Image.new("RGB", (W, H), "white")
    x = 0
    for im in ims:
        out.paste(im, (x, 60))
        x += im.size[0]
    T = P.trunk
    ImageDraw.Draw(out).text((14, 12), f"Mobi v2 몸통 — {T.w:.0f} × {T.back + T.front[1]:.0f} × {T.h:.0f} mm, 통 + 덮개. 파랑 = 서보 다섯, 주황 = 배터리 팩, 초록 = 보드 묶음(UNO Q + 구동 보드)",
                             fill=(20, 20, 20), font=font(30))
    path.parent.mkdir(parents=True, exist_ok=True)
    out.save(path)
    return path


def main():
    P = load()
    rows = check(P)
    bad = {k: v for k, v in rows.items() if v > 1e-3}
    print(f"겹침 검사 {len(rows)}쌍 — 겹친 것 {len(bad)}")
    for k, v in bad.items():
        print(f"  {k}: {v:.1f} mm³")
    pr = parts(P)
    for n, s in pr.items():
        bb = s.bounding_box().size
        print(f"  {n}: {bb.X:.1f} × {bb.Y:.1f} × {bb.Z:.1f} mm, 부피 {style.vol(s) / 1000:.1f} cm³")
    print(figure(P, OUT / "torso_draft.png"))


if __name__ == "__main__":
    main()
