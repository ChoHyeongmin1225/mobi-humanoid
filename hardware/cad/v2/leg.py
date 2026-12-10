"""v2 다리 초안(왼쪽 — 오른쪽은 거울상): microban 방식의 구조를 HD-1910 치수로 새로 그린 것.

    python -m cad.v2.leg            # 영점 자세 겹침 + 관절을 하나씩 돌려 본 겹침 + 그림(out/v2/cad/leg_draft.png)

관절 순서는 고관절 요 → 롤 → 피치 → 무릎 → 발목 피치 → 발목 롤. 좌표는 몸통 틀(원점 = 몸통 밑면 가운데, x 앞 · y 왼쪽 · z 위).
- 고관절 덩어리(hip_block): 롤 서보와 피치 서보를 세워서 앞뒤로 나란히. 두 축은 한 점 C에서 만난다. 롤 서보는 C 뒤에, 피치 서보는 C에 있다.
- 요크(hip_yoke): 요 서보 혼에 붙는 판 + 롤 서보의 앞뒤 혼을 잡는 팔 둘.
- 허벅지(femur): 피치 서보와 무릎 서보의 양쪽 혼을 잡는 옆판 둘 + 가운데 이음.
- 정강이(tibia): 무릎 서보를 감싸는 틀 + 발목 피치 서보의 양쪽 혼을 잡는 옆판 둘.
- 발목 덩어리(ankle_block): 고관절 덩어리를 뒤집은 것(서보가 축에서 위로).
- 발(foot): 발판 + 발목 롤 서보의 앞뒤 혼을 잡는 귀 둘.
서보 몸체는 '틀'(바닥판 + 낮은 벽)에 아래쪽 나사 구멍으로 잡는다 — 혼과 팔이 지나가는 자리를 비운다. 나사 구멍은 아직 그리지 않았다(초안).
"""
from __future__ import annotations

import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from build123d import Axis, Box, Circle, Cylinder, Ellipse, Plane, Pos, Rectangle, Rot, extrude, fillet

from cad.v2 import hd1910 as sv
from cad.v2 import style
from cad.v2.params import ROOT, load

OUT = ROOT / "out" / "v2" / "cad"
JOINTS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
LINKS = ("trunk", "hip_yaw_link", "hip_roll_link", "thigh", "shin", "ankle_link", "foot")       # 관절 i가 LINKS[i] → LINKS[i + 1]을 잇는다
WANT = {"hip_yaw": (-40, 40), "hip_roll": (-25, 40), "hip_pitch": (-95, 45), "knee": (0, 130), "ankle_pitch": (-50, 35), "ankle_roll": (-35, 35)}   # 바라는 범위(°)
RANGE = WANT
YAW_HORN_ANGLES = (180.0, 225.0, 270.0, 315.0, 0.0)       # 요크 판을 요 혼에 묶는 나사 다섯(서보 좌표의 각) — 앞 귀 밑이 되는 앞쪽 구멍 셋은 드라이버가 닿지 않아 쓰지 않는다


def geom(P) -> SimpleNamespace:
    """다리의 기준 점과 서보 자리에서 나오는 값(왼쪽)."""
    S, T, L, R = P.servo, P.trunk, P.leg, P.print
    w, l, t = S.body
    H = t / 2 + S.horn_t                               # 서보 원점에서 혼 바깥 면까지
    far = l - S.axis_from_end
    C = np.array([L.hip_fwd, T.hip_y, -L.hip_drop])
    K = C + [0, 0, -L.thigh]
    A = K + [0, 0, -L.shank]
    g1 = L.ear_t + 2 * L.gap                           # 피치 서보 몸체와 롤 서보 혼 사이(귀 하나 + 틈)
    off_i = -(w / 2 + g1)                              # 축이 만나는 점에서 롤 서보 앞쪽(따라 도는) 혼 바깥 면까지(x)
    off_r = off_i - H                                  # 롤 서보 원점
    off_d = off_r - H                                  # 롤 서보 뒤쪽(구동) 혼 바깥 면
    return SimpleNamespace(w=w, l=l, t=t, H=H, far=far, near=S.axis_from_end, C=C, K=K, A=A, off_i=off_i, off_r=off_r, off_d=off_d,
                           yaw=np.array([0.0, T.hip_y, R.floor - S.horn_t]), sole=float(A[2] - L.ankle_h))


def servo_frames(P) -> dict:
    """다리 서보 다섯의 자리(왼쪽). 구동 혼: 롤은 뒤(−x), 피치 · 무릎은 바깥(+y)."""
    g = geom(P)
    up, dn = (0, 0, 1), (0, 0, -1)
    return {
        "hip_roll": sv.frame(g.C + [g.off_r, 0, 0], (-1, 0, 0), up),
        "hip_pitch": sv.frame(g.C, (0, 1, 0), up),
        "knee": sv.frame(g.K, (0, 1, 0), up),
        "ankle_pitch": sv.frame(g.A, (0, 1, 0), dn),
        "ankle_roll": sv.frame(g.A + [g.off_r, 0, 0], (-1, 0, 0), dn),
    }


def _box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    lo, hi = np.minimum(lo, hi), np.maximum(lo, hi)
    return Pos(*((lo + hi) / 2)) * Box(*(hi - lo))


def _ear(P, x0, x1, c, z_end, w_end: float):
    """x에 수직인 귀(판): 축 위의 점 c 둘레는 둥글게(혼을 덮는다 — 반지름 boss_r, 혼 나사 구멍에서 가장자리까지 3 mm 넘게), z_end로 가며 폭 w_end까지 넓어진다."""
    r = P.leg.boss_r
    sk = Pos(c[1], c[2]) * Circle(r) + style.poly([(c[1] - r, c[2]), (c[1] + r, c[2]), (c[1] + w_end / 2, z_end), (c[1] - w_end / 2, z_end)])
    return style.plate_x(sk, x0, x1)


def _tie(P, c):
    """케이블 타이 자리: 옆판(y에 수직)을 뚫는 나란한 홈 둘 — c = 두 홈의 가운데(판 두께의 가운데). 타이가 판 안쪽 면의 케이블을 감는다."""
    dx, sw, sl = P.leg.tie[:3]
    return _box((c[0] - dx - sw / 2, c[1] - 3.0, c[2] - sl / 2), (c[0] - dx + sw / 2, c[1] + 3.0, c[2] + sl / 2)) + _box((c[0] + dx - sw / 2, c[1] - 3.0, c[2] - sl / 2), (c[0] + dx + sw / 2, c[1] + 3.0, c[2] + sl / 2))


def _arm_y(P, y0, y1, a, b, w: float | None = None, boss=None):
    """y에 수직인 옆판: 두 축 a · b를 잇는 긴 둥근 판(xz 평면에서, 폭 w). boss = 혼 둘레를 boss_r로 넓힐 축 점들."""
    sk = style.slot((a[0], a[2]), (b[0], b[2]), (w or P.leg.arm_w) / 2)
    for c in boss or ():
        sk = sk + Pos(c[0], c[2]) * Circle(P.leg.boss_r)
    return style.plate_y(sk, y0, y1)


def _root_fillet(P, x_face: float, side: int, z_face: float, down: int, y0: float, y1: float, r: float):
    """x에 수직인 귀가 z에 수직인 판(요크 판 · 발판)과 만나는 모서리의 덧살: 귀 면 x_face에서 side(±1, x 방향)로, 판 면 z_face에서 down(±1, z 방향)으로 r만큼의
    오목한 사분원 띠(y0 ~ y1)."""
    sq = Pos(x_face + side * r / 2, z_face + down * r / 2) * Rectangle(r, r)
    return style.plate_y(sq - Pos(x_face + side * r, z_face + down * r) * Circle(r), y0, y1)


def _block(P, c, sign: int, x_lo, x_hi):
    """서보 둘(또는 하나)을 감싸는 틀: 축에서 먼 쪽에 바닥판, 축 쪽으로 block_top까지 벽. 세로 모서리와 먼 쪽 둘레를 둥글린다(block_corner — 몸체 나사의
    접시머리 둘레에 살이 남게 작게).

    sign = −1이면 서보가 축 아래로(고관절 · 무릎), +1이면 위로(발목).
    """
    L, g = P.leg, geom(P)
    hw = g.t / 2 + L.wall
    z_far = c[2] + sign * (g.far + L.wall)
    z_top = c[2] + sign * L.block_top
    lo, hi = (z_far, z_top) if sign < 0 else (z_top, z_far)
    r, edge = L.block_corner
    return style.rbox((c[0] + x_lo, c[1] - hw, lo), (c[0] + x_hi, c[1] + hw, hi), r, top=edge if sign > 0 else 0.0, bottom=edge if sign < 0 else 0.0)


def _front_channel(P, c, sign: int):
    """피치 서보 자리의 열린 앞: 더 내민 벽(block_front) 사이로 서보가 앞에서 들어오는 길 — 자리와 같은 단면을 앞으로 뚫는다."""
    L, R, g = P.leg, P.print, geom(P)
    x0 = c[0] + g.w / 2 + R.clearance - 0.05
    hy = g.t / 2 + R.clearance
    z_far = c[2] + sign * (g.far + R.clearance)
    z_near = c[2] - sign * (g.near + R.clearance + 10.0)
    return _box((x0, c[1] - hy, min(z_far, z_near)), (x0 + L.block_front + 2.0, c[1] + hy, max(z_far, z_near)))


def parts(P) -> dict:
    """출력 부품 여섯(왼쪽 다리, 영점 자세). 서보 몸체가 들어갈 자리는 틀에서 파낸다."""
    from cad.v2 import torso
    S, L, F, R, Fs = P.servo, P.leg, P.foot, P.print, P.fastener
    g = geom(P)
    fr = servo_frames(P)
    pocket = lambda n: sv.place(Pos(0, S.axis_from_end - g.l / 2, 0) * Box(g.w + 2 * R.clearance, g.l + 2 * R.clearance, g.t + 2 * R.clearance), fr[n])
    horn_room = lambda n: sv.place(Cylinder(S.horn_d / 2 + 1.0, 2 * g.H + 2.0), fr[n])
    plug = lambda n: sv.place(sv.connector_zones(S, R.clearance), fr[n])                                   # 커넥터에 플러그 · 전선이 들어갈 자리
    mount = lambda n, face, wall, which="far": sv.place(sv.mount_cut(S, Fs, face, wall, which), fr[n])    # 몸체를 잡는 나사 구멍
    horn = lambda n, face, phase=0.0, t=L.arm_t: sv.place(sv.horn_cut(S, Fs, face, t, phase), fr[n])      # 혼에 붙는 판(두께 t)의 나사 구멍
    out = {}
    r = L.arm_w / 2
    # 요크: 요 혼에 붙는 판 + 롤 서보의 앞뒤 혼을 잡는 귀. 판은 요 혼에(나사 넷, 45° 돌린 자리), 뒤 귀는 롤 서보의 구동 혼에, 앞 귀는 따라 도는 혼에
    C = g.C
    zt = float(g.yaw[2])
    xi, xd = C[0] + g.off_i, C[0] + g.off_d
    wt, wz = L.yoke_wall
    yin = g.w / 2 + R.clearance                               # 옆벽 안쪽 면(롤 서보 폭 20 + 틈)
    half = yin + wt                                           # 판의 반폭 — 옆벽 바깥 면과 같게
    zb = zt - L.yoke_plate
    plate = style.rbox((xd - L.ear_t, C[1] - half, zb), (xi + L.ear_t + 2.0, C[1] + half, zt), 4.0)
    yoke = plate + _ear(P, xi, xi + L.ear_t, C, zt - 1.0, 24.0) + _ear(P, xd - L.ear_t, xd, C, zt - 1.0, 24.0)
    # 판 밑 양옆 벽(두 귀 사이 — ㄷ자): 롤 토크로 판이 비틀리고 뒤 귀가 판을 끌어내리는 것을 받는다(강도 점검 2026-12-10)
    for sgn in (1, -1):
        yoke = yoke + _box((xd - 0.1, C[1] + sgn * yin, C[2] + wz), (xi + 0.1, C[1] + sgn * half, zb + 0.5))
    rf = L.ear_fillet
    yoke = yoke + _root_fillet(P, xd, 1, zb, -1, C[1] - half, C[1] + half, rf)            # 뒤 귀 안쪽 뿌리
    yoke = yoke + _root_fillet(P, xi, -1, zb, -1, C[1] - half, C[1] + half, 1.0)           # 앞 귀 안쪽 — 요 혼 나사(x = 0)의 드라이버 길(굵기 5)을 비우려고 작게
    yaw = sv.place(sv.horn_cut(S, Fs, 1, L.yoke_plate, YAW_HORN_ANGLES), torso.servo_frames(P)["l_hip_yaw"])
    out["hip_yoke"] = yoke - yaw - horn("hip_roll", 1, t=L.ear_t) - horn("hip_roll", -1, t=L.ear_t)
    # 고관절 덩어리: 롤 · 피치 서보를 감싸는 틀(서보는 아래로). 피치 서보 쪽은 앞이 열려 있다 — 서보를 앞에서 밀어 넣는다(요크의 앞 귀 나사를 먼저 조일 수 있게)
    blk = _block(P, C, -1, g.off_r - g.t / 2 - L.wall, g.w / 2 + R.clearance + L.block_front) - _front_channel(P, C, -1)
    blk = blk - pocket("hip_roll") - pocket("hip_pitch") - horn_room("hip_roll") - horn_room("hip_pitch") - plug("hip_roll") - plug("hip_pitch")
    out["hip_block"] = blk - mount("hip_roll", 1, L.wall) - mount("hip_pitch", 1, L.wall) - mount("hip_pitch", -1, L.wall)
    # 허벅지: 옆판 둘 + 앞 덮개. 옆판은 앞으로 넓어져 덮개와 만난다(덮개는 고관절 덩어리와 무릎 서보가 도는 자리 밖에 있다)
    yo, yi = C[1] + g.H, C[1] - g.H
    K, A = g.K, g.A
    xa = C[0]
    px0, pt, ptop, pbot = L.panel
    xp0, xp1 = xa + px0, xa + px0 + pt
    z_hi, z_lo = C[2] - ptop, K[2] - pbot
    wing = style.poly([(xa + 2.0, C[2] - 4.0), (xp1, z_hi), (xp1, z_lo), (xa + r + L.gap, z_lo), (xa + r + L.gap, K[2] + 2.0), (xa + 2.0, K[2] + 2.0)], 3.0)
    side = style.slot((xa, C[2]), (xa, K[2]), r) + wing + Pos(xa, C[2]) * Circle(L.boss_r) + Pos(xa, K[2]) * Circle(L.boss_r)
    wide = yo - yi + 2 * L.arm_t
    face = Pos(C[1], (z_hi + z_lo) / 2) * Rectangle(wide, z_hi - z_lo)
    femur = style.plate_y(side, yo, yo + L.arm_t) + style.plate_y(side, yi - L.arm_t, yi) + style.plate_x(face, xp0, xp1)
    for sgn in (1, -1):                                       # 앞에서 본 아래 모서리 둘을 둥글린다
        yc = C[1] + sgn * (wide / 2 - L.shell_r)
        corner = Pos(C[1] + sgn * (wide / 2 - L.shell_r / 2), z_lo + L.shell_r / 2) * Rectangle(L.shell_r, L.shell_r) - Pos(yc, z_lo + L.shell_r) * Circle(L.shell_r)
        femur = femur - style.plate_x(corner, xa + r + L.gap - 0.1, xp1 + 1.0)
    bev = L.panel_bevel                                       # 앞면(평평하다 — 베드에 놓는 면)의 둘레를 모따기: 앞 끝 bev만큼을 안으로 좁아지는 판으로 바꾼다
    rim = Pos(C[1], (z_hi + z_lo) / 2) * Rectangle(wide, z_hi - z_lo)
    rim = fillet(rim.vertices().sort_by(Axis.Y)[:2], L.shell_r)
    slab = Plane(origin=(xp1 - bev, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * extrude(rim, amount=bev, taper=45.0)
    femur = (femur & _box((xa - 50.0, C[1] - 50.0, K[2] - 50.0), (xp1 - bev, C[1] + 50.0, C[2] + 50.0))) + slab
    out["femur"] = femur - horn("hip_pitch", 1) - horn("hip_pitch", -1) - horn("knee", 1) - horn("knee", -1) - _tie(P, (xa, yi - L.arm_t / 2, C[2] - L.tie[3]))
    # 정강이: 무릎 서보를 감싸는 껍데기(옆판까지 한 덩어리) + 발목까지 내려가는 옆판 둘
    sx = g.w / 2 + L.wall + L.gap
    z_floor, z_skirt = K[2] - g.far - L.wall, A[2] + L.skirt
    st = L.shin_t                                               # 옆판 두께(바깥으로 — params 주석: 두껍게 하면 혼 나사 머리 자리 때문에 받침이 는다). 껍데기 옆벽은 arm_t
    shell = style.rbox((K[0] - sx, yi - L.arm_t, z_skirt), (K[0] + sx, yo + L.arm_t, K[2] - L.block_top), L.shell_r, bottom=L.wall)
    shell = shell - _box((K[0] - sx - 1.0, yi - L.arm_t - 1.0, z_skirt - 1.0), (K[0] + sx - L.wall - L.gap, yo + L.arm_t + 1.0, z_floor))   # 앞벽만 아래로 내려온다(정강이 앞 가리개)
    top = np.array([K[0], K[1], K[2] - L.block_top - L.shin_w / 2])        # 옆판 위 끝이 껍데기 윗면을 넘지 않게(허벅지 혼 둘레가 그 위로 돈다)
    arms = _arm_y(P, yo, yo + st, top, A, L.shin_w, [A]) + _arm_y(P, yi - st, yi, top, A, L.shin_w, [A])
    thick = g.H + L.arm_t - g.t / 2                             # 무릎 서보 면에서 껍데기 바깥 면까지(옆판과 한 덩어리라 두껍다 — 나사 머리 자리를 파 내려간다)
    tibia = (shell + arms) - pocket("knee") - horn_room("knee") - plug("knee") - mount("knee", 1, thick) - mount("knee", -1, thick)
    out["tibia"] = tibia - horn("ankle_pitch", 1, t=st) - horn("ankle_pitch", -1, t=st) - _tie(P, (K[0], yi - st / 2, A[2] + L.tie[4]))
    # 발목 덩어리: 고관절 덩어리를 뒤집은 것(서보는 위로). 피치 서보 쪽은 앞이 열려 있다 — 발을 롤 서보에 단 뒤에 피치 서보를 앞에서 밀어 넣는다
    blk = _block(P, A, 1, g.off_r - g.t / 2 - L.wall, g.w / 2 + R.clearance + L.block_front) - _front_channel(P, A, 1)
    blk = blk - pocket("ankle_roll") - pocket("ankle_pitch") - horn_room("ankle_roll") - horn_room("ankle_pitch") - plug("ankle_roll") - plug("ankle_pitch")
    out["ankle_block"] = blk - mount("ankle_roll", 1, L.wall) - mount("ankle_pitch", 1, L.wall) - mount("ankle_pitch", -1, L.wall)
    # 발(장화): 둥근 발판 + 롤 서보의 앞뒤 혼을 잡는 귀 + 발등 덮개
    zs = g.sole
    xi, xd = A[0] + g.off_i, A[0] + g.off_d
    xh = A[0] - F.heel
    xt = xh + F.len
    plan = (Pos(xt - F.toe_r, A[1]) * Ellipse(F.toe_r, F.wid / 2) + Pos(xh + F.heel_r, A[1]) * Ellipse(F.heel_r, F.wid / 2)
            + Pos((xh + F.heel_r + xt - F.toe_r) / 2, A[1]) * Rectangle(xt - F.toe_r - xh - F.heel_r, F.wid))
    sole = Pos(0, 0, zs) * extrude(plan, amount=F.plate)
    x_cap, h_cap = A[0] + F.cap[0], F.cap[1]
    cap = style.ellipsoid((x_cap, A[1], zs + F.plate), xt - x_cap, F.wid / 2, h_cap)
    cap = cap & (Pos(0, 0, zs + F.plate) * extrude(plan, amount=h_cap + 1.0)) & _box((x_cap, A[1] - F.wid, zs), (xt + 1.0, A[1] + F.wid, zs + F.plate + h_cap + 1.0))
    base = zs + F.plate
    foot = sole + cap + _ear(P, xi, xi + L.ear_t, A, base, 26.0) + _ear(P, xd - L.ear_t, xd, A, base, 26.0)
    # 보강(강도 점검 2026-12-10): 귀 뿌리 덧살(앞뒤 양쪽) + 발판 윗면 양옆의 세로 턱 — 발바닥 밑면 · 윤곽은 그대로(윤곽 안으로 자른다)
    inside = Pos(0, 0, zs) * extrude(plan, amount=base + L.ear_fillet + F.rib[1] + 1.0 - zs)
    rf, hw = L.ear_fillet, 13.0
    extra = None
    for xf, sd in ((xi, -1), (xi + L.ear_t, 1), (xd - L.ear_t, -1), (xd, 1)):
        f = _root_fillet(P, xf, sd, base, 1, A[1] - hw, A[1] + hw, rf)
        extra = f if extra is None else extra + f
    rw, rh, ry = F.rib
    for sgn in (1, -1):
        extra = extra + _box((xh + 3.0, A[1] + sgn * ry, base - 0.1), (x_cap + 2.0, A[1] + sgn * (ry + rw), base + rh))
    foot = foot + (extra & inside)
    out["foot"] = foot - horn("ankle_roll", 1, t=L.ear_t) - horn("ankle_roll", -1, t=L.ear_t)
    return out


def link_solids(P) -> dict:
    """링크 → [(이름, 솔리드, 종류)] — 영점 자세. 종류: print(출력 부품) · servo(서보 겉모양)."""
    S = P.servo
    pr = parts(P)
    fr = servo_frames(P)
    sb = {n: sv.place(sv.envelope(S), f) for n, f in fr.items()}
    return {
        "hip_yaw_link": [("hip_yoke", pr["hip_yoke"], "print")],
        "hip_roll_link": [("hip_block", pr["hip_block"], "print"), ("hip_roll_servo", sb["hip_roll"], "servo"), ("hip_pitch_servo", sb["hip_pitch"], "servo")],
        "thigh": [("femur", pr["femur"], "print")],
        "shin": [("tibia", pr["tibia"], "print"), ("knee_servo", sb["knee"], "servo")],
        "ankle_link": [("ankle_block", pr["ankle_block"], "print"), ("ankle_pitch_servo", sb["ankle_pitch"], "servo"), ("ankle_roll_servo", sb["ankle_roll"], "servo")],
        "foot": [("foot", pr["foot"], "print")],
    }


def joint_frames(P) -> dict:
    """관절 → (축 번호, 축 위의 점)."""
    g = geom(P)
    return {"hip_yaw": (2, g.yaw), "hip_roll": (0, g.C), "hip_pitch": (1, g.C), "knee": (1, g.K), "ankle_pitch": (1, g.A), "ankle_roll": (0, g.A)}


def posed(P, q: dict, base: dict | None = None) -> dict:
    """관절 각 q(°)로 놓은 링크별 솔리드. 정운동학: 몸통에서 차례로 관절 변환을 곱한다."""
    base = base or link_solids(P)
    jf = joint_frames(P)
    loc = Pos(0, 0, 0)
    out = {}
    for j, link in zip(JOINTS, LINKS[1:]):
        ax, p = jf[j]
        ang = float(q.get(j, 0.0))
        rot = Rot(X=ang) if ax == 0 else Rot(Y=ang) if ax == 1 else Rot(Z=ang)
        loc = loc * Pos(*p) * rot * Pos(*(-np.asarray(p)))
        out[link] = [(n, loc * s, k) for n, s, k in base[link]]
    return out


def overlaps(P, q: dict, base: dict | None = None, trunk=None, tol: float = 0.05) -> dict:
    """그 자세에서 서로 다른 링크의 솔리드끼리 겹친 부피(mm³) — tol보다 큰 것만. trunk를 주면 몸통(통)과도 본다."""
    ps = posed(P, q, base)
    items = [(link, n, s) for link, lst in ps.items() for n, s, _ in lst]
    if trunk is not None:
        items.append(("trunk", "tub", trunk))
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
            v = style.vol(inter)
            if v > tol:
                out[f"{na} × {nb}"] = v
    return out


def sweep(P, steps: int = 6, trunk=None) -> dict:
    """관절을 하나씩 범위 끝까지 돌려 본 겹침. 관절 → {각도: {쌍: 부피}}(겹친 것만)."""
    base = link_solids(P)
    out = {"zero": overlaps(P, {}, base, trunk)}
    for j in JOINTS:
        lo, hi = RANGE[j]
        for a in np.linspace(lo, hi, steps + 1):
            if abs(a) < 1e-9:
                continue
            o = overlaps(P, {j: float(a)}, base, trunk)
            if o:
                out.setdefault(j, {})[round(float(a), 1)] = o
    return out


def limits(P, step: float = 2.5, trunk=None) -> dict:
    """관절마다 0에서 바깥으로 step씩 돌려 처음 겹치기 직전까지의 범위(°) — 다른 관절은 0. 바라는 범위(WANT) 안에서만 본다."""
    base = link_solids(P)
    out = {}
    for j in JOINTS:
        lim = []
        for end in WANT[j]:
            sgn = 1.0 if end > 0 else -1.0
            a, ok = 0.0, 0.0
            while abs(a) < abs(end) - 1e-9:
                a = sgn * min(abs(a) + step, abs(end))
                if overlaps(P, {j: a}, base, trunk):
                    break
                ok = a
            lim.append(ok)
        out[j] = (min(lim), max(lim))
    return out


def both_legs(P, cases=None) -> dict:
    """두 다리 사이의 겹침. 경우 이름 → 겹친 쌍(없으면 빈 것). 오른 다리는 왼 다리의 거울상이고, 각도 부호도 거울로 뒤집는다(x · z축 관절)."""
    from build123d import Plane, mirror
    base = link_solids(P)
    cases = cases or {
        "둘 다 요 안쪽 20°": {"hip_yaw": -20.0}, "둘 다 요 안쪽 40°": {"hip_yaw": -40.0},
        "둘 다 롤 안쪽 15°": {"hip_roll": -15.0}, "둘 다 롤 안쪽 25°": {"hip_roll": -25.0},
        "요 안쪽 20° + 롤 안쪽 15°": {"hip_yaw": -20.0, "hip_roll": -15.0},
        "발목 롤 35° + 롤 안쪽 15°": {"hip_roll": -15.0, "ankle_roll": 15.0},
    }
    out = {}
    for name, q in cases.items():
        left = [(n, s) for lst in posed(P, q, base).values() for n, s, _ in lst]
        right = [(n, mirror(s, Plane.XZ)) for n, s in left]            # 왼쪽 자세를 거울에 비춘 것 = 오른쪽이 같은 만큼 안쪽으로
        hit = {}
        for na, sa in left:
            ba = sa.bounding_box()
            for nb, sb in right:
                bb = sb.bounding_box()
                if ba.min.Y > bb.max.Y or bb.min.Y > ba.max.Y or ba.min.X > bb.max.X or bb.min.X > ba.max.X or ba.min.Z > bb.max.Z or bb.min.Z > ba.max.Z:
                    continue
                inter = sa & sb
                vol = style.vol(inter)
                if vol > 0.05:
                    hit[f"왼 {na} × 오른 {nb}"] = vol
        out[name] = hit
    return out


def figure(P, path: Path, q: dict | None = None):
    from PIL import Image, ImageDraw
    from cad import render
    from cad.scene import font
    from cad.v2 import torso
    col = {"print": (0.80, 0.83, 0.88, 1.0), "servo": (0.20, 0.32, 0.62, 1.0)}
    tint = {"hip_yoke": (0.95, 0.75, 0.35, 1.0), "femur": (0.60, 0.80, 0.60, 1.0), "foot": (0.72, 0.74, 0.78, 1.0)}
    items = []
    for lst in posed(P, q or {}).values():
        for n, s, k in lst:
            items.append(render.Item(n, s, tint.get(n, col[k])))
    tp = torso.parts(P)
    items += [render.Item("tub", tp["tub"], (0.80, 0.83, 0.88, 0.45)), render.Item("lid", tp["lid"], (0.80, 0.83, 0.88, 0.45))]
    items += [render.Item(n, s, col["servo"]) for n, s in torso.contents(P).items() if n.endswith("hip_yaw")]
    ims = []
    for cap, d in (("앞 왼쪽", (1.0, 0.9, 0.35)), ("옆(왼쪽에서)", (0.0, 1.0, 0.0)), ("뒤 왼쪽", (-1.0, 0.9, 0.35)), ("앞", (1.0, 0.0, 0.0))):
        arr, _ = render.render_view(items, d, (0, 0, 1), px=900)
        im = Image.fromarray(arr)
        ImageDraw.Draw(im).text((14, 10), cap, fill=(30, 30, 30), font=font(26))
        ims.append(im)
    W, H = sum(i.size[0] for i in ims), max(i.size[1] for i in ims) + 64
    out = Image.new("RGB", (W, H), "white")
    x = 0
    for im in ims:
        out.paste(im, (x, 64))
        x += im.size[0]
    L = P.leg
    ImageDraw.Draw(out).text((14, 12), f"Mobi v2 왼쪽 다리 초안 — 허벅지 {L.thigh:.0f} + 정강이 {L.shank:.0f} mm. 파랑 = 서보, 노랑 = 요크, 초록 = 허벅지",
                             fill=(20, 20, 20), font=font(30))
    path.parent.mkdir(parents=True, exist_ok=True)
    out.save(path)
    return path


def main():
    from cad.v2 import torso
    P = load()
    g = geom(P)
    print(f"C {g.C}, K {g.K}, A {g.A}, 발바닥 z {g.sole:.1f} — 다리 길이(피치 축~발바닥) {g.C[2] - g.sole:.1f} mm")
    for n, s in parts(P).items():
        bb = s.bounding_box().size
        print(f"  {n:12s} {bb.X:6.1f} × {bb.Y:6.1f} × {bb.Z:6.1f} mm  {s.volume / 1000:5.1f} cm³  PLA 꽉 채우면 {s.volume * 1.24e-3:5.1f} g")
    tub = torso.tub(P)
    print("영점 자세 겹침:", overlaps(P, {}, trunk=tub) or "없음")
    lim = limits(P, trunk=tub)
    print("관절을 하나씩 돌렸을 때 겹치지 않는 범위(°) / 바라는 범위:")
    for j in JOINTS:
        print(f"  {j:12s} {lim[j][0]:+6.1f} ~ {lim[j][1]:+6.1f}   / {WANT[j][0]:+d} ~ {WANT[j][1]:+d}")
    print("두 다리 사이:")
    for name, hit in both_legs(P).items():
        print(f"  {name}: " + (f"{len(hit)}쌍이 닿음(가장 큰 겹침 {max(hit.values()):.0f} mm³ — {max(hit, key=hit.get)})" if hit else "닿지 않음"))
    print(figure(P, OUT / "leg_draft.png"))


if __name__ == "__main__":
    main()
