"""v2 팔과 머리(왼팔 — 오른팔은 거울상). 좌표는 몸통 틀.

팔: 어깨 피치 서보(몸통 안)의 혼 → 요크(shoulder_yoke) → 위팔(upper_arm: 어깨 롤 서보는 위에서 아래로, 팔꿈치 서보는 아래에서 위로) → 아래팔(forearm).
     어깨 롤 축은 어깨 피치 축과 한 점에서 만난다.
머리: 목 팬 서보(몸통 안)의 혼 → 목 요크(neck_yoke: 틸트 서보를 받친다) → 머리 받침(head_mount: 틸트 서보의 양쪽 혼을 잡고 폰 받침을 든다) → 폰.

겉모양(2026-12-09 밤 — 네모 상자가 아니게):
- 위팔은 서보 둘을 품은 둥근 덩어리다. 위 끝은 어깨 롤 축 둘레의 통, 아래 끝은 팔꿈치 축 둘레의 통(서보의 가까운 끝을 감싸는 얇은 껍데기)이고,
  통의 양 끝은 공으로 깎아 둥글다. 통은 제 축으로 돌아도 자리가 바뀌지 않아 요크 · 아래팔 포크와 닿지 않는다.
- 요크는 그 통의 양 끝을 원판으로 잡는다. 앞에서 보면 어깨가 둥근 원으로 보인다.
- 아래팔은 위팔만큼 굵은 둥근 사각 소매다(2026-12-10 사용자 — 리쿠 · Kebbi처럼 팔과 손의 크기를 맞춘다). 소매의 옆면이 팔꿈치 축 위까지 올라가 팔꿈치 통의 양 끝을 잡는다(옆에서 보면 둥근 머리).
  손은 소매 끝에서 나오는 뭉툭한 벙어리장갑이고, 따로 뽑아 나사 둘로 소매 끝에 묶는다(parts의 forearm · hand, hand_bolts).
- 폰 받침은 모서리가 크게 둥근 판(가운데 창)이고, 밑에 폰을 받치는 턱이 있다. 옆의 세모꼴 판이 틸트 혼에서 받침 뒤로 올라가 폰 무게를 받는다.
"""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
from build123d import Axis, Box, Circle, Cylinder, Plane, Pos, Rectangle, RectangleRounded, Rot, revolve

from cad.v2 import hd1910 as sv
from cad.v2 import style
from cad.v2.leg import _box

ARM_JOINTS = ("shoulder_pitch", "shoulder_roll", "elbow")
ARM_LINKS = ("trunk", "shoulder", "upper_arm", "forearm")
HEAD_JOINTS = ("neck_pan", "neck_tilt")
HEAD_LINKS = ("trunk", "neck", "head")
TIP_N = 3.0                # 손끝을 둥글리는 곡선의 지수(2 = 타원, 클수록 뭉툭하다)
WANT = {"shoulder_pitch": (-150, 90), "shoulder_roll": (-10, 120), "elbow": (-120, 5), "neck_pan": (-90, 90), "neck_tilt": (-50, 20)}   # 바라는 범위(°)


def geom(P) -> SimpleNamespace:
    S, T, A, Hd, R = P.servo, P.trunk, P.arm, P.head, P.print
    w, l, t = S.body
    H = t / 2 + S.horn_t
    horn_y = T.w / 2 + S.horn_t - R.wall                       # 어깨 피치 혼의 바깥 면
    Rp = np.array([T.shoulder_x, horn_y + A.roll_out, T.shoulder_z])   # 어깨 롤 축 위의 점(피치 축과 만나는 점)
    E = Rp + [0, 0, -A.upper]
    pan = np.array([0.0, 0.0, T.h + S.horn_t - R.lid])         # 목 팬 혼의 윗면
    Tt = np.array([Hd.tilt_x, 0.0, T.h + Hd.tilt_up])
    px = float(Tt[0] + Hd.plate_fwd)                           # 폰 받침 뒷면의 x
    zb = float(Tt[2] + Hd.phone_up - Hd.phone[2] / 2)          # 폰 밑변의 z
    return SimpleNamespace(w=w, l=l, t=t, H=H, far=l - S.axis_from_end, horn_y=horn_y, R=Rp, E=E, pan=pan, T=Tt, px=px, zb=zb,
                           sh=np.array([T.shoulder_x, horn_y, T.shoulder_z]))


def servo_frames(P) -> dict:
    g = geom(P)
    return {
        "shoulder_roll": sv.frame(g.R, (1, 0, 0), (0, 0, 1)),        # 몸체는 아래로, 구동 혼은 앞 — 커넥터가 있는 뒷면이 팔 뒤로 간다(플러그가 앞에서 보이지 않는다)
        "elbow": sv.frame(g.E, (0, 1, 0), (0, 0, -1)),               # 몸체는 위로, 구동 혼은 바깥
        "neck_tilt": sv.frame(g.T, (0, 1, 0), (1, 0, 0)),            # 몸체는 뒤로 눕힘, 구동 혼은 왼쪽
    }


def _drum(c, r: float, half: float, axis: str, cut: float = 1.5):
    """관절 통: 축 위의 점 c 둘레의 원통(반 길이 half)에서 양 끝 둘레를 같은 가운데의 공 모양으로 둥글린 것. 옆모습 밑그림을 축 둘레로 돌려 만든다."""
    rho = float(np.hypot(r, half)) - cut
    half_profile = (Pos(0, r / 2) * Rectangle(2 * half, r)) & Circle(rho)          # (축 방향, 반지름) 평면의 위쪽 반
    drum = revolve(half_profile, Axis.X)
    return Pos(*c) * (drum if axis == "x" else Rot(Z=90) * drum)


def parts(P) -> dict:
    from cad.v2 import torso
    S, L, A, Hd, R, Fs = P.servo, P.leg, P.arm, P.head, P.print, P.fastener
    g = geom(P)
    fr = servo_frames(P)
    tf = torso.servo_frames(P)
    pocket = lambda n: sv.place(Pos(0, S.axis_from_end - g.l / 2, 0) * Box(g.w + 2 * R.clearance, g.l + 2 * R.clearance, g.t + 2 * R.clearance), fr[n])
    horn_room = lambda n: sv.place(Cylinder(S.horn_d / 2 + 1.0, 2 * g.H + 2.0), fr[n])
    plug = lambda n: sv.place(sv.connector_zones(S, R.clearance), fr[n])                                   # 커넥터에 플러그 · 전선이 들어갈 자리
    mount = lambda n, face, wall, which="far": sv.place(sv.mount_cut(S, Fs, face, wall, which), fr[n])    # 몸체를 잡는 나사 구멍
    horn = lambda f, face, plate=L.arm_t, phase=0.0: sv.place(sv.horn_cut(S, Fs, face, plate, phase), f)  # 혼에 붙는 판의 나사 구멍
    out = {}
    r = L.arm_w / 2
    Rp, E = g.R, g.E
    jr, ji = A.joint_r, A.joint_r - A.joint_t
    hw = g.t / 2 + L.wall                                     # 위팔 몸체의 반폭
    inner = g.t / 2 + R.clearance                             # 서보 두께의 반 + 틈
    half = g.H - 0.6                                          # 관절 통의 반 길이(양 끝 원판 사이)
    # 어깨 요크: 피치 혼에 붙는 둥근 뒤판 + 롤 서보의 앞뒤 혼을 잡는 원판 둘(바깥쪽으로 뻗는다)
    back = style.plate_y(Pos(g.sh[0], g.sh[2]) * RectangleRounded(2 * (g.H + L.arm_t), 22.0, 8.0), g.horn_y, g.horn_y + L.arm_t)
    arm = style.slot((g.horn_y + 11.0, Rp[2]), (Rp[1], Rp[2]), 11.0) + Pos(Rp[1], Rp[2]) * Circle(A.disc_r)
    yoke = back + style.plate_x(arm, Rp[0] + g.H, Rp[0] + g.H + L.arm_t) + style.plate_x(arm, Rp[0] - g.H - L.arm_t, Rp[0] - g.H)
    out["shoulder_yoke"] = yoke - horn(tf["l_shoulder"], 1) - horn(fr["shoulder_roll"], 1) - horn(fr["shoulder_roll"], -1)
    # 위팔: 몸체(둥근 사각 기둥) + 위 통(롤 축) + 아래 통(팔꿈치 축). 통 안은 서보의 가까운 끝이 도는 자리라 얇은 껍데기만 남긴다.
    # 서보 둘을 통째로 품으므로 앞 · 뒤 두 쪽으로 나눠 뽑고, 서보 몸체 나사(롤 서보의 앞 · 뒷면, 팔꿈치 서보의 안 · 바깥 면)가 두 쪽을 묶는다
    body = style.rbox((Rp[0] - hw, Rp[1] - hw, E[2]), (Rp[0] + hw, Rp[1] + hw, Rp[2]), A.body_r)
    top = _drum(Rp, jr, half, "x")
    bot = _drum(E, jr, half, "y")
    hollow = style.barrel_x(Rp, ji, Rp[0] - inner, Rp[0] + inner) + style.barrel_y(E, ji, E[1] - inner, E[1] + inner)
    arm_body = (body + top + bot) - hollow - pocket("shoulder_roll") - pocket("elbow") - horn_room("shoulder_roll") - horn_room("elbow")
    arm_body = arm_body - plug("shoulder_roll") - plug("elbow")
    for n in ("shoulder_roll", "elbow"):
        for face in (1, -1):
            arm_body = arm_body - mount(n, face, L.wall, "far") - mount(n, face, half - g.t / 2, "near")
    out["upper_arm_front"] = arm_body & _box((Rp[0], Rp[1] - 50.0, E[2] - 50.0), (Rp[0] + 50.0, Rp[1] + 50.0, Rp[2] + 50.0))
    out["upper_arm_back"] = arm_body & _box((Rp[0] - 50.0, Rp[1] - 50.0, E[2] - 50.0), (Rp[0], Rp[1] + 50.0, Rp[2] + 50.0))
    # 아래팔(소매) + 손 — 2026-12-10 사용자: 리쿠 · Kebbi처럼 팔과 손의 크기를 맞춘다. 손목이 잘록하지 않다: 아래팔은 위팔과 같은 굵기의 둥근 사각 소매이고
    # (팔꿈치 통을 양옆에서 감싸는 옆판이 그대로 소매의 옆면이 된다) 손은 소매 끝에서 나오는 뭉툭한 벙어리장갑이다(소매보다 한 둘레 작다).
    # 둘을 따로 뽑는다 — 소매는 손목 끝 면을, 손은 밑판(손목 깃)을 베드에 놓고 세워서 받침 없이. 손은 손끝 쪽에서 나사 둘로 소매 끝에 묶는다(hand_bolts)
    yo, yi = E[1] + g.H, E[1] - g.H
    sx, (sr0, sr), f_out, f_x = A.sleeve                      # 모서리 반지름: 위(팔꿈치 쪽) sr0 · 손목 끝 sr
    gap_top, r_top, root = A.sleeve_top
    c_out, edge = A.cheek
    ft, ch = A.cuff
    hy, hx, hl, hr, taper, cap, slant = A.hand
    by = g.H + L.arm_t                                        # 소매의 좌우 반폭(옆판 바깥 면까지)
    z_top = E[2] - jr - gap_top                               # 소매 윗면(팔꿈치 통 밑)
    z_tip = E[2] - A.fore                                     # 손끝
    z_cuff = z_tip + hl + ft                                  # 소매 끝 면(손의 밑판과 맞닿는다)
    z_f = z_cuff - ft                                         # 밑판의 손 쪽 면
    yc = E[1] + f_out / 2                                     # 소매 끝 · 손의 가운데(벌어진 만큼 바깥으로)

    def section(z, inset=0.0):                                # 높이 z의 소매 단면(둥근 사각형): 끝으로 갈수록 바깥 · 앞뒤로 벌어진다(몸 쪽 옆면은 곧다 — 허벅지 쪽)
        k = min(max((z_top - z) / (z_top - z_cuff), 0.0), 1.0)
        y_in, y_out = E[1] - by, E[1] + by + c_out + (f_out - c_out) * k           # 바깥 면은 위에서 이미 c_out 나와 있다(바깥 옆판이 그만큼 두껍다)
        return [(x, y, float(z)) for x, y in style.rrect(E[0], (y_in + y_out) / 2, sx + f_x * k - inset, (y_out - y_in) / 2 - inset, sr0 + (sr - sr0) * k - inset)]

    body = style.hull([section(z_cuff, ch), section(z_cuff + ch), section(z_top), section(E[2] + sx + 2.0)])
    arch = style.plate_y(Pos(E[0], E[2]) * Circle(sx) + Pos(E[0], E[2] - 60.0) * Rectangle(4.0 * sx, 120.0), E[1] - 40.0, E[1] + 40.0)   # 옆모습: 팔꿈치 축 둘레의 반원 + 그 아래 전부
    core = body & _box((E[0] - 40.0, yi, z_cuff - 5.0), (E[0] + 40.0, yo, z_top))          # 옆판 사이의 몸(윗면이 팔꿈치 통 밑)
    for sgn in (1, -1):                                       # 윗면의 앞 · 뒤 모서리를 둥글린다(팔을 굽힐 때 위팔 앞면에 늦게 닿는다)
        xc = E[0] + sgn * (sx - r_top)
        tool = Pos(xc + sgn * (r_top + 1.0) / 2, z_top - r_top / 2 + 0.5) * Rectangle(r_top + 1.0, r_top + 1.0) - Pos(xc, z_top - r_top) * Circle(r_top)
        core = core - style.plate_y(tool, yi - 1.0, yo + 1.0)
    cheeks = (body & arch) - _box((E[0] - 40.0, yi, z_cuff - 5.0), (E[0] + 40.0, yo, E[2] + 40.0))   # 옆판 둘(소매의 옆면이 팔꿈치 축 위까지 올라간 것)
    # 옆판의 앞 · 뒤 끝은 소매의 둥근 모서리를 따라가면 칼날처럼 얇아진다(두께 0까지) → 두께가 edge만큼 남는 자리에서 곧게 자른다(cheek_edge)
    for side in (1, -1):                                      # 바깥(구동 혼 쪽 — 팔꿈치 토크를 혼자 받는다, c_out만큼 두껍다) · 안쪽
        x_edge = cheek_edge(P, side)
        y0, y1 = sorted((E[1] + side * g.H, E[1] + side * 40.0))
        for sgn in (1, -1):
            x0, x1 = sorted((E[0] + sgn * x_edge, E[0] + sgn * 40.0))
            cheeks = cheeks - _box((x0, y0, z_top), (x1, y1, E[2] + 40.0))
    fore = cheeks + core
    x0, x1 = E[0] - (sx - r_top - 0.5), E[0] + (sx - r_top - 0.5)
    # 옆판 뿌리의 안쪽 모서리에 덧살(세워 뽑으면 층이 팔 길이를 가로지른다 — 뿌리에 힘이 몰리지 않게). 팔꿈치 통의 둥근 끝과는 1.6 mm 남는다
    fore = fore + style.plate_x(style.poly([(yi - 0.5, z_top - 0.5), (yi + root, z_top - 0.5), (yi + root, z_top), (yi, z_top + root), (yi - 0.5, z_top + root)]), x0, x1)
    fore = fore + style.plate_x(style.poly([(yo + 0.5, z_top - 0.5), (yo + 0.5, z_top + root), (yo, z_top + root), (yo - root, z_top), (yo - root, z_top - 0.5)]), x0, x1)
    fore = fore - style.barrel_y(E, jr + 0.7, yi + 0.3, yo - 0.3)                           # 팔꿈치 통이 도는 자리
    fore = fore - horn(fr["elbow"], 1, plate=L.arm_t + c_out, phase=45.0) - horn(fr["elbow"], -1, phase=45.0)      # 바깥 옆판은 두꺼워 나사 머리 자리를 파 내려간다
    spots = [(E[0] + sgn * A.hand_screw[0], yc + sgn * A.hand_screw[1]) for sgn in (1, -1)]   # 손 나사 둘: 맞은편 두 모서리(손과 소매 둘레 사이가 가장 넓은 곳)
    for px_, py_ in spots:
        fore = fore - Pos(px_, py_, z_cuff + 2.0) * Cylinder(Fs.d / 2 - 0.15, 4.6)            # 밑구멍(끝 면에서 4.3 mm)
    out["forearm"] = fore
    # 손: 밑판(손목 깃 — 소매 끝과 같은 윤곽이라 이음매가 깃의 선으로 보인다. 맞닿는 모서리를 둘 다 따내 V 홈이 된다) + 벙어리장갑
    rim = lambda z, inset: [(x, y, float(z)) for x, y in style.rrect(E[0], yc, sx + f_x - inset, by + f_out / 2 - inset, sr - inset)]     # 밑판의 윤곽(= 소매 끝의 윤곽)
    flange = style.hull([rim(z_f, ch), rim(z_f + ch, 0.0), rim(z_cuff - ch, 0.0), rim(z_cuff, ch)])

    def mitt(d, k):                                           # 밑판에서 손끝 쪽으로 d 내려간 자리의 단면(크기 비 k). 고리를 기울여 엄지 쪽(몸 쪽)이 바깥쪽보다 slant만큼 짧다(가운데 길이는 hl 그대로)
        return [(x, y, z_f - d * (1.0 + slant / hl * (y - yc) / hy / 2.0)) for x, y in style.rrect(E[0], yc, hx * k, hy * k, hr * k)]

    d0 = hl - cap                                             # 여기까지는 곧게 가늘어지고, 그 뒤 cap 길이는 둥근 끝
    steps = [(-0.6, 1.0), (0.0, 1.0), (d0, taper)]
    for phi in np.radians([12.0, 24.0, 36.0, 48.0, 59.0, 69.0, 78.0, 84.5]):
        steps.append((d0 + cap * float(np.sin(phi)), taper * float(np.cos(phi)) ** (2.0 / TIP_N)))
    hand = flange + style.hull([mitt(d, k) for d, k in reversed(steps)])
    for px_, py_ in spots:                                    # 나사 구멍(머리는 손끝 쪽 — 밑판의 손 쪽 면에 접시머리 자리)
        hand = hand - Plane(origin=(px_, py_, z_cuff), x_dir=(1, 0, 0), z_dir=(0, 0, -1)).location * sv.screw_cut(Fs, ft)
    out["hand"] = hand
    # 목 요크: 팬 혼에 붙는 원판(목 깃) + 틸트 서보 받침. 깃의 나사는 받침 판을 지나 위에서 조인다(틸트 서보를 넣기 전에)
    base = Pos(g.pan[0], g.pan[1], g.pan[2] + 1.5) * Cylinder(Hd.collar_r, 3.0)
    zc = g.T[2] - g.w / 2 - R.clearance
    stem = style.rbox((g.T[0] - 12.0, -8.0, g.pan[2] + 3.0), (g.pan[0] + 8.0, 8.0, zc - L.wall), 4.0)
    cradle = style.rbox((g.T[0] - g.far - L.wall, -g.t / 2 - L.wall, zc - L.wall), (g.T[0] - L.cradle_top, g.t / 2 + L.wall, g.T[2] + 4.0), L.block_r)
    neck = (base + stem + cradle) - pocket("neck_tilt") - horn_room("neck_tilt") - plug("neck_tilt")
    neck = neck - mount("neck_tilt", 1, L.wall) - mount("neck_tilt", -1, L.wall)
    out["neck_yoke"] = neck - horn(tf["neck_pan"], 1, plate=zc - L.wall - g.pan[2], phase=45.0)
    # 머리: 폰 받침(둥근 판 + 가운데 창 + 밑 턱)과 받침대(틸트 서보의 양쪽 혼에서 판 뒤로 올라가는 세모꼴 옆판 둘 + 가로판)를 따로 뽑아
    # 폰 쪽에서 나사 넷으로 묶는다 — 둘 다 평평한 면을 베드에 놓고 받침 없이 뽑힌다
    pw, ph, pt, pr, hole = Hd.pad
    sw, st, lip_h, lip_t = Hd.shelf
    b_lo, b_hi, bt, bolts = Hd.bracket
    r_od, r_id, r_t, r_fit, _ = Hd.ring
    px, zb = g.px, g.zb
    zc_pad = zb - st + ph / 2
    zr = g.T[2] + Hd.phone_up                                 # 폰 가운데 = 자석 링 가운데
    pad = style.plate_x(Pos(0, zc_pad) * RectangleRounded(pw, ph, pr) - Pos(0, zr) * Circle(hole), px, px + pt)
    pad = pad - style.plate_x(Pos(0, zr) * (Circle(r_od / 2 + r_fit) - Circle(r_id / 2 - r_fit)), px + pt - r_t, px + pt + 1.0)      # 자석 링 홈(앞면과 같은 높이로 앉는다)
    x_lip = px + pt + Hd.phone[0] + 0.5
    shelf = style.rbox((px, -sw / 2, zb - st), (x_lip + lip_t, sw / 2, zb), 6.0)
    # 앞 턱: 폰 쪽 면이 45° 기운 사다리꼴 단면(받침 판을 베드에 놓고 뽑을 때 받침 없이 나온다 — 폰 케이스의 둥근 모서리가 이 경사에 앉는다)
    lip = style.plate_y(style.poly([(x_lip - lip_h, zb - 0.1), (x_lip + lip_t, zb - 0.1), (x_lip + lip_t, zb + lip_h), (x_lip, zb + lip_h)]), -sw / 2 + 6.0, sw / 2 - 6.0)
    web = Pos(g.T[0], g.T[2]) * Circle(r) + style.poly([(g.T[0], g.T[2] - r), (px - bt - 6.0, g.T[2] - r), (px - bt, zb - st), (px - bt, g.T[2] + Hd.phone_up), (g.T[0], g.T[2] + r)], 3.0)
    cross = _box((px - bt, -g.H - L.arm_t, g.T[2] + b_lo), (px, g.H + L.arm_t, g.T[2] + b_hi))   # 가로판: 폰 받침 뒷면에 붙는다(틸트 서보 위로 지나가는 높이부터)
    screws = None
    for sy, zz in bolts:
        for yy in (sy, -sy):
            one = Plane(origin=(px, yy, zz), x_dir=(0, 1, 0), z_dir=(1, 0, 0)).location * sv.screw_cut(Fs, pt)            # 머리는 폰 쪽(받침 앞면 — 판이 두꺼워 머리 자리를 파 내려간다)
            pilot = Plane(origin=(px - bt / 2, yy, zz), x_dir=(0, 1, 0), z_dir=(1, 0, 0)).location * Cylinder(Fs.d / 2 - 0.15, bt + 1.0)
            screws = one + pilot if screws is None else screws + one + pilot
    out["head_pad"] = (pad + shelf + lip) - screws
    bracket = cross + style.plate_y(web, g.H, g.H + L.arm_t) + style.plate_y(web, -g.H - L.arm_t, -g.H)
    out["head_bracket"] = bracket - screws - horn(fr["neck_tilt"], 1) - horn(fr["neck_tilt"], -1)
    return out


def phone(P):
    """폰(케이스 포함): 모서리가 둥근 판."""
    Hd = P.head
    g = geom(P)
    x0 = g.px + Hd.pad[2]
    t, w, h = Hd.phone
    return style.plate_x(Pos(0, g.T[2] + Hd.phone_up) * RectangleRounded(w, h, 10.0), x0, x0 + t)


def head_bolts(P) -> list:
    """폰 받침을 머리 받침대(가로판)에 묶는 나사 넷: [{p, n, wall, through, into}] — p = 받침 뒷면(가로판 앞면) 위의 자리, 머리는 폰 쪽."""
    Hd = P.head
    g = geom(P)
    return [{"p": np.array([g.px, s * sy, zz]), "n": np.array([1.0, 0.0, 0.0]), "wall": float(Hd.pad[2]), "through": "head_pad", "into": "head_bracket"}
            for sy, zz in Hd.bracket[3] for s in (1, -1)]


def cheek_edge(P, side: int) -> float:
    """아래팔 옆판(side = +1 바깥 · −1 안쪽)의 앞뒤 끝 자리(팔꿈치 축에서 앞뒤로): 소매의 둥근 모서리가 옆판 두께를 edge만 남기는 곳."""
    A, L = P.arm, P.leg
    sx, sr0 = A.sleeve[0], A.sleeve[1][0]
    c_out, edge = A.cheek
    t = L.arm_t + (c_out if side > 0 else 0.0)                # 옆판 두께
    return float((sx - sr0) + np.sqrt(sr0 ** 2 - (edge - t + sr0) ** 2))


def hand_bolts(P) -> list:
    """손을 아래팔(소매) 끝에 묶는 나사 둘(왼팔): p = 맞닿는 면(소매 끝 면) 위의 자리, 머리는 손끝 쪽(밑판의 손 쪽 면)."""
    A = P.arm
    g = geom(P)
    z_cuff = g.E[2] - A.fore + A.hand[2] + A.cuff[0]
    yc = g.E[1] + A.sleeve[2] / 2
    return [{"p": np.array([g.E[0] + s * A.hand_screw[0], yc + s * A.hand_screw[1], z_cuff]), "n": np.array([0.0, 0.0, -1.0]), "wall": float(A.cuff[0]), "through": "l_hand", "into": "l_forearm"}
            for s in (1, -1)]


def phone_ring(P):
    """폰을 붙이는 자석 링(시판 MagSafe 호환 링): 받침 앞면의 홈에 앉은 고리."""
    Hd = P.head
    g = geom(P)
    r_od, r_id, r_t, _, _ = Hd.ring
    x1 = g.px + Hd.pad[2]
    return style.plate_x(Pos(0, g.T[2] + Hd.phone_up) * (Circle(r_od / 2) - Circle(r_id / 2)), x1 - r_t, x1)


def face(P):
    """그림에만 쓰는 얼굴(화면의 고리 눈 둘) — 부품이 아니다."""
    Hd = P.head
    g = geom(P)
    x0 = g.px + Hd.pad[2] + Hd.phone[0]
    zc = g.T[2] + Hd.phone_up
    ring = Circle(14.0) - Circle(8.2)                        # 처음 참고 그림의 얼굴: 빛나는 고리 눈 둘
    eyes = Pos(-34.0, zc) * ring + Pos(34.0, zc) * ring
    return style.plate_x(eyes, x0, x0 + 0.3)


def link_solids(P) -> dict:
    """링크 → [(이름, 솔리드, 종류)] — 왼팔과 머리, 영점 자세."""
    S = P.servo
    pr = parts(P)
    sb = {n: sv.place(sv.envelope(S), f) for n, f in servo_frames(P).items()}
    return {
        "shoulder": [("shoulder_yoke", pr["shoulder_yoke"], "print")],
        "upper_arm": [("upper_arm_front", pr["upper_arm_front"], "print"), ("upper_arm_back", pr["upper_arm_back"], "print"),
                      ("shoulder_roll_servo", sb["shoulder_roll"], "servo"), ("elbow_servo", sb["elbow"], "servo")],
        "forearm": [("forearm", pr["forearm"], "print"), ("hand", pr["hand"], "print")],
        "neck": [("neck_yoke", pr["neck_yoke"], "print"), ("neck_tilt_servo", sb["neck_tilt"], "servo")],
        "head": [("head_pad", pr["head_pad"], "print"), ("head_bracket", pr["head_bracket"], "print"), ("phone_ring", phone_ring(P), "part"), ("phone", phone(P), "phone")],
    }


def joint_frames(P) -> dict:
    """관절 → (축 번호, 축 위의 점)."""
    g = geom(P)
    return {"shoulder_pitch": (1, g.sh), "shoulder_roll": (0, g.R), "elbow": (1, g.E), "neck_pan": (2, g.pan), "neck_tilt": (1, g.T)}


def posed(P, q: dict, base: dict | None = None) -> dict:
    """관절 각 q(°)로 놓은 링크별 솔리드(왼팔 · 머리). 정운동학: 몸통에서 차례로 관절 변환을 곱한다."""
    base = base or link_solids(P)
    jf = joint_frames(P)
    out = {}
    for joints, links in ((ARM_JOINTS, ARM_LINKS[1:]), (HEAD_JOINTS, HEAD_LINKS[1:])):
        loc = Pos(0, 0, 0)
        for j, link in zip(joints, links):
            ax, p = jf[j]
            ang = float(q.get(j, 0.0))
            rot = Rot(X=ang) if ax == 0 else Rot(Y=ang) if ax == 1 else Rot(Z=ang)
            loc = loc * Pos(*p) * rot * Pos(*(-np.asarray(p)))
            out[link] = [(n, loc * s, k) for n, s, k in base[link]]
    return out


def clashes(P, q: dict, base: dict, fixed: list, tol: float = 0.05) -> dict:
    """그 자세에서 겹친 부피(mm³): 팔 · 머리의 서로 다른 링크끼리, 그리고 고정된 것(fixed = [(이름, 솔리드)] — 몸통 · 다리)과."""
    ps = posed(P, q, base)
    items = [(link, n, s) for link, lst in ps.items() for n, s, _ in lst] + [("fixed", n, s) for n, s in fixed]
    out = {}
    for i, (la, na, sa) in enumerate(items):
        ba = sa.bounding_box()
        for lb, nb, sb in items[i + 1:]:
            if la == lb:
                continue
            bb = sb.bounding_box()
            if (ba.min.X > bb.max.X or bb.min.X > ba.max.X or ba.min.Y > bb.max.Y or bb.min.Y > ba.max.Y or ba.min.Z > bb.max.Z or bb.min.Z > ba.max.Z):
                continue
            inter = sa & sb
            vol = style.vol(inter)
            if vol > tol:
                out[f"{na} × {nb}"] = vol
    return out


def limits(P, fixed: list, step: float = 2.5, hold: dict | None = None) -> dict:
    """관절마다 0에서 바깥으로 step씩 돌려 처음 겹치기 직전까지의 범위(°) — 다른 관절은 hold(없으면 0). 바라는 범위(WANT) 안에서만 본다."""
    base = link_solids(P)
    hold = hold or {}
    out, why = {}, {}
    for j in ARM_JOINTS + HEAD_JOINTS:
        lim = []
        for end in WANT[j]:
            sgn = 1.0 if end > 0 else -1.0
            a, ok = 0.0, 0.0
            while abs(a) < abs(end) - 1e-9:
                a = sgn * min(abs(a) + step, abs(end))
                hit = clashes(P, {**hold, j: a}, base, fixed)
                if hit:
                    why[(j, sgn)] = (a, max(hit, key=hit.get))
                    break
                ok = a
            lim.append(ok)
        out[j] = (min(lim), max(lim))
    return {"limits": out, "why": why}
