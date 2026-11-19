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
    # v0.18(스스로 정한 것 118): 뒤 웹 덧살(정지턱 상자)이 옆판 바깥 면 위로 솟은 만큼 고관절 피치 혼·아이들러 나사의 머리 자리를 더 뚫는다
    from cad.parts.stops import stop_prims
    ov_out = ov_in = 0.0
    for q in stop_prims(P, "l_thigh"):
        if q.kind == "box":
            lo, hi = q.bounds()
            ov_out = max(ov_out, hi[1] - (y_out + pl))
            ov_in = max(ov_in, (y_in - pl) - lo[1])
    cut = (disc_cuts(P, pitch, "horn", pl, over=ov_out) + disc_cuts(P, pitch, "idler", pl, over=ov_in) + disc_cuts(P, knee, "horn", pl)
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


def rocker(P):
    """굴림 발바닥 값(params foot_parts.rocker — v0.18, 관문 G1의 사용자 결정 '굴림 발'). 없으면 None: 평발(v0.17까지의 모양 그대로)."""
    return P.foot_parts.get("rocker") or None


def sole_x(P) -> tuple:
    """발판의 x(발목 축 기준 mm): (뒤 끝, 뒤꿈치 홈의 앞 끝 = 안쪽 발판의 뒤 끝, 앞 끝)."""
    fx = P.foot.size[0]
    x0 = P.foot.offset_fwd - fx / 2
    hn = P.foot_parts.get("heel_notch")
    return x0, x0 + (float(hn.depth) if hn else 0.0), x0 + fx


def support_x(P) -> tuple:
    """발바닥이 평평하게 디디는 구간의 x(발목 축 기준 mm): (뒤 끝, 앞 끝) — 서 있는 자세의 무게중심·작용점이 이 안에 있어야 발이 구르지 않는다.
    평발 = 발판 뒤 끝 ~ 앞 끝(발 길이 그대로 — 뒤꿈치 홈은 sole_notch로 따로 뺀다). 굴림 발판(v0.18) = 가운데 평평한 구간(flat)."""
    R = rocker(P)
    if R is not None:
        return float(R.flat[0]), float(R.flat[1])
    x0, _xm, x1 = sole_x(P)
    return x0, x1


def strip_height(P, x: float, R=None) -> float:
    """뒤꿈치 홈 밖 바깥 띠(맨 출력물)의 아랫면 높이(평평한 접촉면 위 mm): 홈의 앞 끝에서 strip_h, 발판 뒤 끝에서 strip_h_end(없으면 strip_h — 평평)까지 곧게.
    뒤 끝을 더 띄우면 띠의 뒤 아래 모서리가 바닥에 닿는 발 기울기가 커진다(뒤꿈치 호가 끝나는 각보다 먼저 닿지 않게)."""
    R = rocker(P) if R is None else R
    x0, xm, _x1 = sole_x(P)
    h0 = float(R["strip_h"])
    h1 = float(R["strip_h_end"]) if R.get("strip_h_end") is not None else h0
    return h0 + (h1 - h0) * (xm - x) / (xm - x0)


def sole_height(P, x: float, printed: bool = False) -> float:
    """굴림 발바닥의 옆모습: 발목 축 기준 x(mm)에서 발바닥 면의 높이(mm, 평평한 면 위).
    printed=False: 바닥에 닿는 면(고무 패드 아랫면, 패드가 없는 곳은 맨 출력물) / True: 출력물 아랫면(평발 발판 아랫면 = 패드 붙는 면 위).
    - 가운데 flat 구간은 평평(0). 뒤꿈치 호(반지름 heel_r)는 뒤꿈치 홈의 앞 끝에서 폭 전체에 고르게 끝난다 — 홈 밖 바깥 띠는 맨 출력물로 strip_h에 띄운다
      (뒤 끝은 strip_h_end까지 더 띄울 수 있다 — strip_height).
    - 앞꿈치 호(반지름 toe_r)는 toe_end까지. 그 앞 발판 끝까지는 맨 출력물로 tip_h(앞 받침판 아래라 호대로 깎을 수 없다)."""
    R = rocker(P)
    xa, xb = (float(v) for v in R.flat)
    _x0, xm, _x1 = sole_x(P)
    pad = float(P.foot.sole_pad)
    if x < xm:                                                           # 홈의 앞 끝(xm) 자체는 뒤꿈치 호의 끝이다
        return strip_height(P, x, R) - (pad if printed else 0.0)
    if x > float(R.toe_end):                                             # toe_end 자체는 앞꿈치 호의 끝이다
        return float(R.tip_h) - (pad if printed else 0.0)
    if x < xa:
        return float(R.heel_r) - math.sqrt(max(float(R.heel_r) ** 2 - (x - xa) ** 2, 0.0))
    if x > xb:
        return float(R.toe_r) - math.sqrt(max(float(R.toe_r) ** 2 - (x - xb) ** 2, 0.0))
    return 0.0


def sole_pieces(P, R=None, seg_deg: float | None = None) -> list:
    """굴림 발바닥이 바닥에 닿는 면을 곧은 조각으로 나눈 것(왼발, 발 좌표 mm) — 설계 모델(sim.stage3.model)과 걷기 모델(sim.walk.rl_model)의 발 접촉 상자.
    [{"part": mid|heel|toe|tip|strip, "k": 호 조각 번호(1부터, 호가 아니면 0), "a": (x, 높이), "b": (x, 높이), "y": (y0, y1)}] — a·b는 조각 아랫면(접촉면)의
    뒤 끝·앞 끝이고 높이는 평평한 접촉면 위다. y는 발목 롤 축 기준(바깥 +). 오른발은 y 부호를 바꾼다.
    - mid: 평평한 가운데(flat). heel·toe: 호를 seg_deg마다 현으로(끝 조각은 호의 끝에서 자르고, tail_deg 못 되는 끝 조각은 앞 조각에 붙인다 — 조각의 두 끝은 호 위).
    - tip: 앞꿈치 호의 끝(toe_end) ~ 발판 끝의 맨 출력물(높이 tip_h). strip: 뒤꿈치 홈 밖 바깥 띠의 맨 출력물(높이 strip_h).
    - 안쪽 앞뒤 모서리는 둥글다(foot.inner_corner_r) — 그 자리의 조각은 안쪽 끝을 조각 먼 끝의 들임만큼 들인다.
    R: 굴림 값(없으면 params foot_parts.rocker). 다른 후보를 견줄 때는 같은 열쇠(flat·heel_r·toe_r·toe_end·tip_h·strip_h·seg_deg·tail_deg)의 사전을 준다."""
    R = rocker(P) if R is None else R
    xa, xb = (float(v) for v in R["flat"])
    x0, xm, x1 = sole_x(P)
    fy = float(P.foot.size[1])
    y0, y1 = float(P.foot.offset_out) - fy / 2, float(P.foot.offset_out) + fy / 2
    rc = float(P.foot.inner_corner_r)
    dphi = math.radians(float(R["seg_deg"] if seg_deg is None else seg_deg))
    tail = math.radians(float(R["tail_deg"]))

    def inset(x):                                                        # 그 x에서 안쪽 가장자리가 들어간 거리(둥근 모서리 — 뒤 모서리는 홈의 앞 끝에서 시작)
        dx = max((xm + rc) - x, x - (x1 - rc), 0.0)
        return rc - math.sqrt(max(rc * rc - dx * dx, 0.0)) if dx < rc else rc
    out = [{"part": "mid", "k": 0, "a": (xa, 0.0), "b": (xb, 0.0), "y": (y0 + max(inset(xa), inset(xb)), y1)}]
    for part, xp, sg, r, end in (("heel", xa, -1.0, float(R["heel_r"]), xm), ("toe", xb, 1.0, float(R["toe_r"]), float(R["toe_end"]))):
        if abs(end - xp) >= r:
            raise ValueError(f"굴림 발바닥 {part}: 호의 끝({end:g})이 반지름({r:g}) 밖이다")
        phi_max = math.asin(abs(end - xp) / r)
        n = max(1, int(math.ceil(phi_max / dphi)))
        edges = [min(k * dphi, phi_max) for k in range(n + 1)]
        if n > 1 and edges[-1] - edges[-2] < tail:                       # 끝에 남는 짧은 조각(딱 떨어질 때의 길이 0 조각도)은 앞 조각에 붙인다
            edges, n = edges[:-2] + [edges[-1]], n - 1
        pt = lambda a_: (xp + sg * r * math.sin(a_), r * (1.0 - math.cos(a_)))
        for k in range(n):
            near, far = pt(edges[k]), pt(edges[k + 1])
            lo, hi = (far, near) if sg < 0 else (near, far)
            out.append({"part": part, "k": k + 1, "a": lo, "b": hi, "y": (y0 + inset(far[0]), y1)})
    te = float(R["toe_end"])
    if R.get("tip_h") is not None and te < x1:
        out.append({"part": "tip", "k": 0, "a": (te, float(R["tip_h"])), "b": (x1, float(R["tip_h"])), "y": (y0 + inset(0.5 * (te + x1)), y1)})
    hn = P.foot_parts.get("heel_notch")
    if R.get("strip_h") is not None and xm > x0:
        out.append({"part": "strip", "k": 0, "a": (x0, strip_height(P, x0, R)), "b": (xm, strip_height(P, xm, R)), "y": (float(hn.y_out), y1)})
    return out


def piece_box(pc: dict, t: float) -> tuple:
    """sole_pieces의 조각 하나 → 두께 t인 얇은 상자(조각 아랫면이 상자 아랫면): (가운데 (x, y, 높이), 반 크기 (길이, 폭, 두께), y축 회전각 rad).
    회전각은 MuJoCo quat (cos a/2, 0, sin a/2, 0)의 a — 앞이 들린 조각(앞꿈치)은 음수, 뒤가 들린 조각(뒤꿈치)은 양수."""
    (ax, az), (bx, bz) = pc["a"], pc["b"]
    ln = math.hypot(bx - ax, bz - az)
    dx, dz = (bx - ax) / ln, (bz - az) / ln
    cx, cz = 0.5 * (ax + bx) - dz * t / 2, 0.5 * (az + bz) + dx * t / 2      # 접촉면에서 발 안쪽으로 두께의 절반
    return (cx, 0.5 * (pc["y"][0] + pc["y"][1]), cz), (ln / 2, 0.5 * (pc["y"][1] - pc["y"][0]), t / 2), -math.atan2(dz, dx)


def _sole_cutter(P, y0: float, y1: float, z_pad: float, contact: bool = False, e: float = 1.0):
    """발판 아래를 깎는 덩어리: 옆모습(평평한 구간 + 두 호 + 앞 끝·바깥 띠의 턱) 아래쪽을 폭 방향(y0~y1)으로 민 것. contact=True면 접촉면(패드 아랫면) 기준."""
    from build123d import Line, Plane, Pos, ThreePointArc, extrude, make_face
    R = rocker(P)
    xa, xb = (float(v) for v in R.flat)
    x0, xm, x1 = sole_x(P)
    te = float(R.toe_end)
    zb = z_pad - (float(P.foot.sole_pad) if contact else 0.0)
    h = lambda x: zb + sole_height(P, x, printed=not contact)
    mid = lambda xp, r, x: (0.5 * (xp + x), zb + r - math.sqrt(r * r - (0.5 * (x - xp)) ** 2))      # 호 가운데쯤의 점(세 점 호)
    hs = lambda x: zb + strip_height(P, x) - (0.0 if contact else float(P.foot.sole_pad))                     # 바깥 띠 아랫면(뒤로 갈수록 높아질 수 있다)
    back = [(x0 - e, zb - e), (x0 - e, hs(x0 - e)), (xm, hs(xm)), (xm, h(xm))]     # 아래 → 뒤꿈치 바깥 띠 → 뒤꿈치 호의 끝
    front = [(te, h(te)), (te, h(x1)), (x1 + e, h(x1)), (x1 + e, zb - e)]          # 앞꿈치 호의 끝 → 앞 끝의 턱 → 아래
    lines = list(zip(back, back[1:])) + [((xa, zb), (xb, zb))] + list(zip(front, front[1:])) + [(front[-1], back[0])]
    edges = [Line(a, b) for a, b in lines if not math.isclose(math.dist(a, b), 0.0, abs_tol=P.stage2_checks.bed_tol)]
    edges.append(ThreePointArc(back[-1], mid(xa, float(R.heel_r), xm), (xa, zb)))  # 뒤꿈치 호
    edges.append(ThreePointArc((xb, zb), mid(xb, float(R.toe_r), te), front[0]))   # 앞꿈치 호
    face = make_face([Plane.XZ * ed for ed in edges])
    return Pos(0, y0 - e, 0) * extrude(face, amount=(y1 - y0 + 2 * e))          # build123d 0.13: Plane.XZ에 그린 면은 +y로 밀린다


def foot(P, F, M, outer_r=None) -> Part:
    """발판(6 + 고무 2) + 롤 혼(뒤)·아이들러(앞) 판. 발은 발목 축에서 바깥으로 foot.offset_out, 앞으로 foot.offset_fwd.
    params foot_parts.rocker가 있으면 굴림 발판(v0.18): 발판 아랫면을 옆모습(sole_height)대로 깎고, 앞 끝 얇아진 판 위에 가운데 덧살을 붙여 앞 받침판에 잇는다.
    붙이는 상자(충돌 형상·설계 외곽)는 평평한 발판 그대로 둔다(굽은 아랫면은 그 안쪽이다) — 바닥과 닿는 모양은 같은 옆모습에서 sole_pieces가 만든다
    (설계 모델 sim.stage3.model · 걷기 모델 sim.walk.rl_model)."""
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
    R = rocker(P)
    if R is None:
        return Part("l_foot", "l_foot", add, cut, kind="foot", print_up="+z",
                    note="발판을 베드에. 안쪽 앞뒤 모서리 둥글림은 solid에서")
    rib = R.rib                                                           # 앞 끝(toe_end ~ 발판 끝)은 판이 min_plate로 얇아진다 — 가운데 덧살로 앞 받침판까지 잇는다
    add.append(Prim.box((float(rib.x0), hy - float(rib.w) / 2, z_top), (x_i, hy + float(rib.w) / 2, z_top + float(rib.h))))
    tw = R.get("toe_wall")                                                # 앞 턱: 앞 받침판의 발치를 옆으로 넓힌 낮은 벽(앞 끝면의 곧은 구간) — 얇은 앞 끝 판이 받침판의 옆 힘(롤 축 반력)에 꺾이지 않게
    if tw:
        orad = P.foot_parts.outer_corner_r if outer_r is None else outer_r
        for ya, yb in ((cy - fy / 2 + P.foot.inner_corner_r, hy - w), (hy + w, cy + fy / 2 - orad)):
            if yb > ya:
                add.append(Prim.box((x_i, ya, z_top), (x_i + pl, yb, z_top + float(tw.h))))

    def solid_fn(add=tuple(add), cut=tuple(cut)):
        from cad.parts.prim import union
        s = union(p.solid() for p in add)
        for c in cut:
            s = s - c.solid()
        return s - _sole_cutter(P, cy - fy / 2, cy + fy / 2, z_pad)
    low = max(float(R.tip_h), float(R.strip_h)) - float(P.foot.sole_pad) + 0.5
    return Part("l_foot", "l_foot", add, cut, kind="foot", print_up="+z", solid_fn=solid_fn, support_under=low,
                note="발판의 평평한 가운데를 베드에. 굽은 아랫면(뒤꿈치·앞꿈치 호, 앞 끝, 뒤꿈치 바깥 띠)은 서포트 — 고무 패드를 붙이는 면이고 서보와 맞닿지 않는다(SPEC 9장)")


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
    R = rocker(P)
    if R is not None:
        # 굴림 발판(v0.18): 패드는 굽은 아랫면을 따라 붙인다 — 뒤꿈치 호의 끝(뒤꿈치 홈의 앞 끝)부터 앞꿈치 호의 끝(toe_end)까지. 앞 끝과 뒤꿈치 바깥 띠에는 붙이지 않는다.
        # 뒤 끝은 들이지 않는다(뒤꿈치 호의 끝이 가장 많이 디디는 자리다). 옆과 앞은 pad_inset만큼 들이고, pad_ring_w가 있으면 둘레 띠만(가운데를 비운다).
        # 붙이는 상자(자기 충돌 형상)는 평평한 띠 그대로 둔다 — 굽은 패드는 발판 상자 안쪽이다.
        _x0, xm, _x1 = sole_x(P)
        te = float(R.toe_end)
        z_pad = sole + P.foot.sole_pad
        z_top = z_pad + P.skeleton.foot_plate
        hn = P.foot_parts.get("heel_notch")
        dep = float(hn.depth) if hn else 0.0

        def solid_fn(add=tuple(add)):
            from cad.parts.prim import union
            e = P.print.fit_clearance
            tall = lambda p: Prim.box((p.bounds()[0][0], p.bounds()[0][1], sole - e), (p.bounds()[1][0], p.bounds()[1][1], z_top)) if p.kind == "box" \
                else Prim.cyl(p.center, p.size[0], "z", sole - e, z_top)
            foot_print = union(tall(p).solid() for p in add)                        # 패드 윤곽(옆·앞 들임, 뒤꿈치 홈)을 발판 두께만큼 세운 기둥
            foot_print = foot_print + Prim.box((xm, cy - fy / 2 + d + P.foot.inner_corner_r, sole - e), (xm + d + 1.0, hy + (float(hn.y_out) if hn else cy + fy / 2 - d - hy), z_top)).solid() \
                if hn else foot_print                                                # 뒤 끝은 들이지 않는다(홈 구간)
            if w > 0:
                foot_print = foot_print - Prim.box((xm + w, cy - fy / 2 + d + w, sole - 2 * e), (te - w, cy + fy / 2 - d - w, z_top + e)).solid()
            band = (_sole_cutter(P, cy - fy / 2, cy + fy / 2, z_pad, e=float(P.foot.sole_pad) + 1.0)
                    - _sole_cutter(P, cy - fy / 2, cy + fy / 2, z_pad, contact=True))      # 출력물 아랫면과 접촉면 사이(두께 = 패드)
            keep = Prim.box((xm, cy - fy / 2 - 1.0, sole - 1.0), (te, cy + fy / 2 + 1.0, z_top + 1.0)).solid()
            return (band & foot_print) & keep
        return Part("l_foot_pad", "l_foot", add, kind="pad", printed=False, mass=0.0, solid_fn=solid_fn,
                    note="고무 패드(사서 붙임) — 굽은 발바닥을 따라 뒤꿈치 호 끝 ~ 앞꿈치 호 끝" + (f", 둘레 띠 폭 {w:g}" if w > 0 else ""))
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
