"""다리 부품(왼쪽). 오른쪽은 cad/assemblies/robot.py가 거울상으로 만든다.

부품: 요 링크(고관절 요 혼 → 롤 혼·아이들러), 롤 링크(롤 서보 + 피치 서보를 잡는 틀), 허벅지(피치·무릎 혼),
정강이(무릎 서보 틀 + 발목 피치 혼), 발목 묶음(발목 피치 서보 + 발목 롤 서보 틀), 발(발판 + 롤 혼·아이들러 판).
좌표·서보 자리는 cad/assemblies/robot.py 모듈 설명 참고.
"""
from __future__ import annotations

import math

from cad.parts.brackets import disc_cuts, face_coord, face_cuts
from cad.parts.prim import Part, Prim, carve
from cad.parts.servo_mount import cable_cuts, dims


def _horn_x(P, sv, side):
    """혼·아이들러 면의 축 방향 좌표(base)."""
    g = P.servo.geometry
    z = g.horn.face_z if side == "horn" else g.idler.face_z
    s, ax = sv.base_axis("z")
    return sv.point((0.0, 0.0, z))


def yaw_link(P, F, M) -> Part:
    fr = P.frame
    pl, dr = fr.plate, fr.disc_r
    hy, S, zr = F["hy"], F["S"], F["z_roll"]
    yaw, roll = M["l_hip_yaw"], M["l_hip_roll"]
    x_h = _horn_x(P, roll, "horn")[0]          # 롤 혼 면(앞을 봄)
    x_i = _horn_x(P, roll, "idler")[0]         # 롤 아이들러 면(뒤를 봄)
    px = fr.plate_xm                                                        # 롤 혼·아이들러 판(XM 호환 두께)
    add = [Prim.box((x_i - px, hy - dr, S - pl), (dr, hy + dr, S))]           # 윗판: 요 혼 아래 ~ 뒤판
    for x0, x1 in ((x_h, x_h + px), (x_i - px, x_i)):                        # 앞판(롤 혼)·뒤판(롤 아이들러)
        add.append(Prim.cyl((0.0, hy, zr), dr, "x", x0, x1))
        add.append(Prim.box((x0, hy - dr, zr), (x1, hy + dr, S - pl)))
    cut = disc_cuts(P, yaw, "horn", pl) + disc_cuts(P, roll, "horn", px) + disc_cuts(P, roll, "idler", px)
    return Part("l_hip_yaw_link", "l_hip_yaw_link", add, cut, kind="bracket", print_up="+y",
                note="요 혼 아래 판 + 롤 서보 혼·아이들러 판(양쪽 지지). 옆으로 눕혀 출력(판이 모두 서고, 다리 하중이 층 안으로)")


def roll_link(P, F, M) -> Part:
    """롤 링크: 피치 서보 위쪽 반을 감싸는 U(뒤판·윗판·앞판) + 롤 서보 양옆 판."""
    fr = P.frame
    pl = fr.plate
    sw, sl, sd, a, b = dims(P)
    hy, zr = F["hy"], F["z_roll"]
    roll, pitch = M["l_hip_roll"], M["l_hip_pitch"]
    hole_far = min(y for y, _ in P.servo.geometry.mount_holes.side_yz)   # 축에서 먼 쪽 옆면 구멍(STEP y)
    z_lo = hole_far - fr.hole_margin                                     # 아래 끝(피치 축 기준)
    y0, y1 = hy - sd / 2, hy + sd / 2
    x_b, x_f = -sw / 2, sw / 2
    add = [
        Prim.box((x_b - pl, y0, z_lo), (x_b, y1, a + pl)),                # 뒤판(피치 서보 뒷면)
        Prim.box((x_f, y0, z_lo), (x_f + pl, y1, a + pl)),                # 앞판(피치 서보 앞면)
        Prim.box((x_b - pl, y0, a), (x_f + pl, y1, a + pl)),              # 윗판(가까운 끝면)
    ]
    x_rb = roll.origin[0] - sd / 2                                       # 롤 서보 뒷면
    x_h = _horn_x(P, roll, "horn")[0]
    x_notch = x_h - fr.gap                                               # 요 링크 앞판 뒤 틈
    z_lo_r = zr + hole_far - fr.hole_margin_xm                           # 롤 서보 옆판 아래 끝: XM 접시 자리 둘레도 1.6 남게
    for sy in (-1, 1):
        ya, yb = sorted((hy + sy * sw / 2, hy + sy * (sw / 2 + pl)))
        add.append(Prim.box((x_rb, ya, z_lo_r), (x_notch, yb, a + pl)))   # 위 끝 = 윗판 윗면(뒤집어 출력할 때 베드 면)
        # 요 링크 앞판 옆을 지나는 구간은 양쪽 다 롤 축 아래로 낮춘다(v0.7: 안쪽 20° + 정지턱 5°에서도 요 판과 안 닿게)
        add.append(Prim.box((x_notch, ya, z_lo_r), (x_b - pl, yb, zr + P.hip.side_notch_z)))
    cut = []
    cut += face_cuts(P, pitch, "+x", pl) + face_cuts(P, pitch, "-x", pl) + face_cuts(P, pitch, "+y", pl)
    # v0.16(단계 5-1): 옆판 바깥 면에 붙인 고관절 피치 + 정지턱 덩어리(v0.15)가 덮는 구멍(옆판마다 앞 아래 1개)은 뚫지 않는다 — 롤 서보는 옆판마다 3개
    cut += face_cuts(P, roll, "+x", pl, xm=True, part="l_hip_roll_link") + face_cuts(P, roll, "-x", pl, xm=True, part="l_hip_roll_link")
    cut += cable_cuts(P, pitch, pl + fr.gap) + cable_cuts(P, roll, pl + fr.gap)
    # XM430으로 바꿨을 때 롤 혼 가운데 나사 머리가 뒤판을 지나는 구멍(롤 축과 같은 중심)
    cut.append(Prim.cyl((0.0, hy, zr), fr.xm_screw_hole_d / 2, "x", x_b - pl - P.print.fit_clearance,
                        x_b + P.print.fit_clearance))
    rl = P.hip.get("xm_bolt_relief")
    if rl:
        # v0.16(단계 5-1): 요 링크 + 롤 서보 묶음을 위에서 내려 끼울 때 XM 혼 가운데 나사 머리(요 링크 앞판 밖으로 1.3, 틈 0.75)가 지나는 길 —
        # 뒤판 뒷면의 얕은 세로 홈(가운데 구멍 ~ 윗 끝, 윗판 뒤 모서리와 가운데 출력 갈비 뒤 끝도 같이 팬다). 출력 방향(뒤집어)으로 세로라 서포트 없음
        e = P.print.fit_clearance
        cut.append(Prim.box((x_b - pl - e, hy - rl.w / 2, zr), (x_b - pl + rl.depth, hy + rl.w / 2, zr + rl.h)))
    return Part("l_hip_roll_link", "l_hip_roll_link", add, cut, kind="bracket", print_up="-z",
                note="피치 서보 위쪽 U + 롤 서보 옆판. 윗판 쪽을 베드에(뒤집어서) — 단계 3.4: 고관절 피치 −95° 앞 덮개·출력 갈비 3개 윗면이 "
                     "베드, 윗판(나사 자리 면)은 갈비 사이 다리 놓기. 롤 옆판 윗 끝 띠 2곳(3 × 35, 맞닿지 않는 면)만 서포트")


def thigh(P, F, M) -> Part:
    fr = P.frame
    pl, dr = fr.plate_xm, fr.disc_r                                         # 무릎 혼·아이들러가 XM 호환 두께라 판 전체를 같게
    hy, T = F["hy"], -F["knee"]
    pitch, knee = M["l_hip_pitch"], M["l_knee"]
    y_in = _horn_x(P, pitch, "idler")[1]
    y_out = _horn_x(P, pitch, "horn")[1]
    add = []
    for ya, yb in ((y_in - pl, y_in), (y_out, y_out + pl)):
        add.append(Prim.cyl((0.0, 0.0, 0.0), dr, "y", ya, yb))
        add.append(Prim.cyl((0.0, 0.0, -T), dr, "y", ya, yb))
        add.append(Prim.box((P.thigh.web_x0, ya, -T), (dr, yb, 0.0)))
    zc = F["far_r"] + fr.sweep_gap
    add.append(Prim.box((P.thigh.cross_x0, y_in - pl, -zc - pl), (dr, y_out + pl, -zc)))
    cut = (disc_cuts(P, pitch, "horn", pl) + disc_cuts(P, pitch, "idler", pl) + disc_cuts(P, knee, "horn", pl)
           + disc_cuts(P, knee, "idler", pl))
    return Part("l_thigh", "l_thigh", add, cut, kind="bracket", print_up="+x",
                note="옆판 2장 + 앞 가로대. 앞쪽을 위로(가로대 아래는 다리 놓기)")


def shin(P, F, M) -> Part:
    fr = P.frame
    pl, dr = fr.plate, fr.disc_r
    sw, sl, sd, a, b = dims(P)
    hy, zk, za = F["hy"], F["knee"], F["ankle"]
    knee, ank = M["l_knee"], M["l_ankle_pitch"]
    y0, y1 = hy - sd / 2, hy + sd / 2
    y_in = _horn_x(P, ank, "idler")[1]
    y_out = _horn_x(P, ank, "horn")[1]
    zt, zb = zk + sw / 2, zk - sw / 2                                    # 무릎 서보 윗면·아랫면
    gb = P.shin.bottom_gap                                               # 아랫판은 서보에서 띄운다(서포트를 서보 면에 두지 않게)
    add = [
        Prim.box((P.shin.top_x0, y0, zt), (b + pl, y1, zt + pl)),          # 윗판(뒤쪽은 허벅지 가로대 밑을 지나게 짧게)
        Prim.box((-a, y_in - fr.plate_xm, zb - gb - pl), (b + pl, y_out + fr.plate_xm, zb - gb)),   # 아랫판(서보와 띄움 — 맞닿지 않는 면).
        # v0.15: 폭을 허벅지 옆판 층(두께 plate_xm) 바깥 면까지 — 뒤 끝이 무릎 + 정지턱 면이라 허벅지 뒤 웹 두께 전체에 닿게(닿는 선이 웹 가운데)
        Prim.box((b, y0, zb - gb - pl), (b + pl, y1, zt + pl)),             # 앞벽(무릎 덮개, 먼 끝면)
    ]
    for ya, yb in ((y_in - pl, y_in), (y_out, y_out + pl)):
        add.append(Prim.box((-dr, ya, za), (P.shin.web_x1, yb, zb - gb - pl)))
        add.append(Prim.cyl((0.0, 0.0, za), dr, "y", ya, yb))
    nt = P.shin.get("bottom_back_notch")                                # v0.15 아랫판 뒤 끝 가운데 따냄(가드 자리를 지나는 뒤 모서리)
    if nt:
        e = P.print.fit_clearance
        add = carve(add, Prim.box((-a - e, hy + nt.y[0], zb - gb - pl - e), (nt.x1, hy + nt.y[1], zb - gb + e)))
    pk = P.shin.get("bottom_pocket")                                    # v0.15 아랫판 아랫면 국소 홈(발끝 듦에서 발 앞 원판이 닿던 자리)
    if pk:
        zp = zb - gb - pl
        add = carve(add, Prim.box((pk.x[0], hy + pk.y[0], zp - P.print.fit_clearance), (pk.x[1], hy + pk.y[1], zp + pk.depth)))
    cut = []
    top_face = "-x" if knee.base_axis("x")[0] < 0 else "+x"            # base +z를 보는 STEP 옆면(윗면)
    cut += face_cuts(P, knee, top_face, pl, xm=True, over=P.shin.top_pad_over) + face_cuts(P, knee, "-y", pl, xm=True)   # v0.16: 윗판 위 받침(무릎 −5° 정지턱, 0.32 솟음)이 나사 자리를 얇게 덮지 않게
    cut += cable_cuts(P, knee, pl + fr.gap)
    cut += disc_cuts(P, ank, "horn", pl) + disc_cuts(P, ank, "idler", pl)
    return Part("l_shin", "l_shin", add, cut, kind="bracket", print_up="-x",
                note="무릎 서보 상자(윗판·앞벽 나사) + 발목 혼 옆판. 앞벽 바깥면을 베드에(단계 3.4: 서포트 0, 옆판 길이 방향 굽힘이 층 안 — "
                     "윗판을 베드에 두던 v1.2 방향은 아랫판 아래 서포트에 무릎 받침이 윗판 위로 솟아 나사 자리 면이 떴다)")


def ankle_block(P, F, M) -> Part:
    """발목 묶음: 세운 피치 서보의 앞·뒤 판과 아랫판, 앞쪽 납작한 롤 서보의 윗판·안쪽 끝판."""
    fr = P.frame
    pl = fr.plate
    sw, sl, sd, a, b = dims(P)
    hy, za = F["hy"], F["ankle"]
    ank, roll = M["l_ankle_pitch"], M["l_ankle_roll"]
    y0, y1 = hy - sd / 2, hy + sd / 2
    hole_far = min(y for y, _ in P.servo.geometry.mount_holes.side_yz)
    z_top = za - hole_far + fr.hole_margin                               # 앞판 위 끝(먼 쪽 구멍 위)
    hole_near = max(y for y, _ in P.servo.geometry.mount_holes.side_yz)
    z_back = za - hole_near + fr.hole_margin                             # 뒤판 위 끝(가까운 쪽 구멍 위)
    zb = za - a                                                          # 피치 서보 아래(가까운 끝)면
    add = [
        Prim.box((sw / 2, y0, zb - pl), (sw / 2 + pl, y1, z_top)),        # 앞판
        Prim.box((-sw / 2 - pl, y0, zb - pl), (-sw / 2, y1, z_back)),     # 뒤판(가까운 쪽 구멍만 — 무릎을 깊이 굽힐 때 고관절에 덜 닿게)
        Prim.box((-sw / 2 - pl, y0, zb - pl), (sw / 2 + pl, y1, zb)),     # 아랫판
    ]
    # 롤 서보(납작, 먼 끝이 바깥): 윗면 판(정강이 바깥 옆판 자리 앞에서 멈춤)과 안쪽(가까운) 끝면 판
    xr0, xr1 = roll.origin[0] - sd / 2, roll.origin[0] + sd / 2
    rt = za + sw / 2
    y_slab = _horn_x(P, ank, "horn")[1] - fr.gap                         # 정강이 바깥 옆판 안쪽 면 - 틈
    yr_in = hy - a                                                       # 롤 서보 가까운 끝면(안쪽)
    add.append(Prim.box((sw / 2, y0, rt), (xr1, y_slab, rt + pl)))         # 윗판(안쪽 면까지 → 옆으로 눕혀 베드에 닿음)
    add.append(Prim.box((xr0, y0, za - sw / 2), (xr1, yr_in, rt)))          # 안쪽 끝판(안쪽 면까지)
    cut = []
    back_face = "+x" if ank.base_axis("x")[0] < 0 else "-x"              # base -x를 보는 STEP 옆면
    cut += face_cuts(P, ank, "+x", pl) + face_cuts(P, ank, "-x", pl) + face_cuts(P, ank, "+y", pl)
    cut += cable_cuts(P, ank, pl + fr.gap) + cable_cuts(P, roll, pl + fr.gap)
    f, s, ax = face_coord(P, roll, "-x")                                 # 윗면(STEP -x → base +z)
    pts = [p for p in _holes_on(P, roll, "-x") if p[1] < y_slab - fr.hole_margin]
    e = P.print.fit_clearance
    cut += [Prim.cyl(p, fr.frame_hole_d / 2, "z", rt - e, rt + pl + e) for p in pts]
    cut += [Prim.cyl(p, fr.cbore_d / 2, "z", rt + fr.frame_seat, rt + pl + e) for p in pts]
    cut += face_cuts(P, roll, "+y", yr_in - y0)                          # v0.16: 끝판 두께 전체(sd/2 − 축~가까운 끝) — 예전에는 판 두께(pl)까지만 뚫려 나사가 들어갈 길이 막혀 있었다
    # XM430 발목 롤 혼 가운데 나사 머리(혼 면에서 뒤로) — 앞판에 롤 축 중심 구멍
    cut.append(Prim.cyl((0.0, hy, za), fr.xm_screw_hole_d / 2, "x", sw / 2 - e, sw / 2 + pl + e))
    return Part("l_ankle_link", "l_ankle_link", add, cut, kind="bracket", print_up="+y",
                note="피치 서보 앞·뒤·아래 판 + 롤 서보 윗판·안쪽 끝판. 안쪽 면을 베드에(판이 모두 서고 서포트 없음)")


def _holes_on(P, sv, face):
    from cad.parts.servo_mount import face_holes
    return face_holes(P, sv, face)


def foot(P, F, M, outer_r=None) -> Part:
    """발판(6 + 고무 2) + 롤 혼(뒤)·아이들러(앞) 판. 발은 발목 축에서 바깥으로 foot.offset_out, 앞으로 foot.offset_fwd."""
    fr = P.frame
    pl, dr = fr.plate, fr.disc_r
    hy, za, sole = F["hy"], F["ankle"], F["sole"]
    roll = M["l_ankle_roll"]
    fx, fy = P.foot.size
    cx, cy = P.foot.offset_fwd, hy + P.foot.offset_out
    z_pad = sole + P.foot.sole_pad
    z_top = z_pad + P.skeleton.foot_plate
    add = rounded_rect(cx - fx / 2, cx + fx / 2, cy - fy / 2, cy + fy / 2, z_pad, z_top,
                       P.foot.inner_corner_r, P.foot_parts.outer_corner_r if outer_r is None else outer_r)
    x_h = _horn_x(P, roll, "horn")[0]
    x_i = _horn_x(P, roll, "idler")[0]
    w = P.ankle.web_half
    for x0, x1 in ((x_h - pl, x_h), (x_i, x_i + pl)):
        add.append(Prim.cyl((0.0, hy, za), dr, "x", x0, x1))
        add.append(Prim.box((x0, hy - w, z_top), (x1, hy + w, za)))
    cut = disc_cuts(P, roll, "horn", pl) + disc_cuts(P, roll, "idler", pl)
    # 발목 롤 서보 아래 국소 홈(단계 3.4, SPEC v1.5 8장): +35° 정지턱 자세에서 서보 아래 바깥 모서리와 발판 윗면 틈 1.0 이상.
    # 발바닥 면은 그대로, 윗면만 판다(붙이는 상자에서 덜어 내 MJCF 충돌 형상에도 들어간다)
    pk = P.foot_parts.roll_servo_pocket
    add = carve(add, Prim.box((pk.x[0], hy + pk.y[0], z_top - pk.depth), (pk.x[1], hy + pk.y[1], z_top + P.print.fit_clearance)))
    add = _heel_notch(P, add, cx - fx / 2, cy - fy / 2, P.foot.inner_corner_r, 0.0, hy, z_pad, z_top)
    return Part("l_foot", "l_foot", add, cut, kind="foot", print_up="+z",
                note="발판을 베드에. 안쪽 앞뒤 모서리 둥글림은 solid에서")


def _heel_notch(P, add, x0, y0, r, inset, hy, z0, z1) -> list:
    """뒤꿈치 국소 홈(단계 3.7, SPEC 8장 공통 ①): 무릎 정지턱 구간에서 다리를 앞으로 든 채 발끝을 내리면 발판 뒤 끝면이
    고관절 피치 서보 아래 면과 나란히 다가온다(가드와 상관없이 0.7~0.99 mm). 안쪽 끝 ~ hy + y_out 구간만 뒤 끝면을 앞으로 —
    안쪽 뒤 둥근 모서리(반지름 r)도 그만큼 앞으로 옮긴다(원기둥은 깎을 수 없어 상자만 깎고 옮긴 원기둥을 붙인다).
    발판은 depth, 고무 패드(inset = pad_inset 들임)는 depth − inset만큼(패드 들임 그대로). 바깥 끝 쪽(발 길이 foot.size)은 그대로."""
    hn = P.foot_parts.get("heel_notch")
    if not hn:
        return add
    dep, e = float(hn.depth) - float(inset), P.print.fit_clearance
    if dep <= 0:
        return add
    cx, cy = x0 + r, y0 + r                                              # 안쪽 뒤 모서리 원기둥 가운데
    corner = [p for p in add if p.kind == "cyl" and math.isclose(p.center[0], cx) and math.isclose(p.center[1], cy)]
    rest = [p for p in add if p not in corner]
    rest = carve(rest, Prim.box((x0 - e, cy, z0 - e), (x0 + dep, hy + float(hn.y_out), z1 + e)))   # 뒤 끝면(곧은 부분)
    rest = carve(rest, Prim.box((cx - e, y0 - e, z0 - e), (cx + dep, cy, z1 + e)))                 # 모서리 옆 판(옮긴 원기둥 밖 조각)
    return rest + [Prim.cyl((cx + dep, cy, 0.0), r, "z", z0, z1) for _ in corner]


def sole_notch(P):
    """뒤꿈치 홈이 비우는 발판 윤곽(왼발, 발목 롤 축 기준 x 앞·y 바깥, mm): (x0, x1, y0, y1). 홈이 없으면 None.
    안쪽 끝 ~ 롤 축 + y_out 구간 뒤 끝을 depth만큼(_heel_notch와 같은 자리). 오른발은 y 부호를 바꾼다."""
    hn = P.foot_parts.get("heel_notch")
    if not hn or float(hn.depth) <= 0:
        return None
    fx, fy = P.foot.size
    x0, y0 = P.foot.offset_fwd - fx / 2, P.foot.offset_out - fy / 2
    return (x0, x0 + float(hn.depth), y0, float(hn.y_out))


def sole_boxes(P) -> list:
    """발 지지 다각형용 발바닥 사각형(왼발, 발목 롤 축 기준 mm): [(이름, (x0, x1, y0, y1))] — SPEC v1.14 8장 발.
    홈이 있으면 앞 큰 판('sole', 홈 앞 끝부터) + 뒤 바깥 띠('sole_heel', 발 길이가 그대로인 바깥 구간).
    단계 3 모델 발바닥 접촉 상자(sim.stage3.model)와 정적 토크 작용점 검사(sim.scripts.static_torque)가 쓴다."""
    fx, fy = P.foot.size
    x0, x1 = P.foot.offset_fwd - fx / 2, P.foot.offset_fwd + fx / 2
    y0, y1 = P.foot.offset_out - fy / 2, P.foot.offset_out + fy / 2
    n = sole_notch(P)
    if n is None:
        return [("sole", (x0, x1, y0, y1))]
    _, nx1, _, ny1 = n
    return [("sole", (nx1, x1, y0, y1)), ("sole_heel", (x0, nx1, ny1, y1))]


def rounded_rect(x0, x1, y0, y1, z0, z1, r_lo, r_hi) -> list:
    """y0 쪽 두 모서리를 r_lo, y1 쪽 두 모서리를 r_hi로 둥글린 판(상자 3 + 원기둥 4의 합)."""
    out = [
        Prim.box((x0 + r_lo, y0, z0), (x1 - r_lo, y1, z1)),
        Prim.box((x0, y0 + r_lo, z0), (x1, y1 - r_hi, z1)),
        Prim.box((x0 + r_hi, y0 + r_lo, z0), (x1 - r_hi, y1, z1)),
    ]
    for x in (x0 + r_lo, x1 - r_lo):
        out.append(Prim.cyl((x, y0 + r_lo, 0.0), r_lo, "z", z0, z1))
    for x in (x0 + r_hi, x1 - r_hi):
        out.append(Prim.cyl((x, y1 - r_hi, 0.0), r_hi, "z", z0, z1))
    return out


def foot_pad(P, F, M, outer_r=None) -> Part:
    """미끄럼 방지 고무 패드(출력 안 함). 발판 둘레에서 pad_inset 들임."""
    hy, sole = F["hy"], F["sole"]
    fx, fy = P.foot.size
    cx, cy = P.foot.offset_fwd, hy + P.foot.offset_out
    d = P.foot_parts.pad_inset
    add = rounded_rect(cx - fx / 2 + d, cx + fx / 2 - d, cy - fy / 2 + d, cy + fy / 2 - d, sole,
                       sole + P.foot.sole_pad, max(P.foot.inner_corner_r - d, d), max((P.foot_parts.outer_corner_r if outer_r is None else outer_r) - d, d))
    add = _heel_notch(P, add, cx - fx / 2 + d, cy - fy / 2 + d, max(P.foot.inner_corner_r - d, d), d, hy, sole, sole + P.foot.sole_pad)
    w = float(P.foot_parts.get("pad_ring_w", 0) or 0)
    solid_fn = None
    if w > 0:
        # v0.16: 둘레 띠만 붙인다(질량 계산·그림용 고체에서 가운데를 뺀다 — 발바닥 접촉 상자·지지 다각형은 그대로)
        hn = P.foot_parts.get("heel_notch")
        dep = float(hn.depth) if hn else 0.0
        hole = Prim.box((cx - fx / 2 + d + dep + w, cy - fy / 2 + d + w, sole - P.print.fit_clearance),
                        (cx + fx / 2 - d - w, cy + fy / 2 - d - w, sole + P.foot.sole_pad + P.print.fit_clearance))

        def solid_fn(add=tuple(add), hole=hole):
            from cad.parts.prim import union
            return union(p.solid() for p in add) - hole.solid()
    return Part("l_foot_pad", "l_foot", add, kind="pad", printed=False, mass=0.0, solid_fn=solid_fn,
                note="고무 패드(사서 붙임)" + (f" — 둘레 띠 폭 {w:g}" if w > 0 else ""))


def parts(P, F, M) -> list:
    return [yaw_link(P, F, M), roll_link(P, F, M), thigh(P, F, M), shin(P, F, M), ankle_block(P, F, M),
            foot(P, F, M), foot_pad(P, F, M)]
