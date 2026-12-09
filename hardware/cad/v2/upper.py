"""v2 팔과 머리 초안(왼팔 — 오른팔은 거울상). 좌표는 몸통 틀.

팔: 어깨 피치 서보(몸통 안)의 혼 → 요크(shoulder_yoke) → 위팔 덩어리(upper_arm: 어깨 롤 서보는 위에서 아래로, 팔꿈치 서보는 아래에서 위로) → 아래팔(forearm).
     어깨 롤 축은 어깨 피치 축과 한 점에서 만난다.
머리: 목 팬 서보(몸통 안)의 혼 → 목 요크(neck_yoke: 틸트 서보를 받친다) → 머리 받침(head_mount: 틸트 서보의 양쪽 혼을 잡고 폰 받침판을 든다) → 폰.
"""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
from build123d import Box, Cylinder, Pos, Rot

from cad.v2 import hd1910 as sv
from cad.v2.leg import _arm_x, _arm_y, _box

ARM_JOINTS = ("shoulder_pitch", "shoulder_roll", "elbow")
ARM_LINKS = ("trunk", "shoulder", "upper_arm", "forearm")
HEAD_JOINTS = ("neck_pan", "neck_tilt")
HEAD_LINKS = ("trunk", "neck", "head")


def geom(P) -> SimpleNamespace:
    S, T, A, Hd, R = P.servo, P.trunk, P.arm, P.head, P.print
    w, l, t = S.body
    H = t / 2 + S.horn_t
    horn_y = T.w / 2 + S.horn_t - R.wall                       # 어깨 피치 혼의 바깥 면
    Rp = np.array([T.shoulder_x, horn_y + A.roll_out, T.shoulder_z])   # 어깨 롤 축 위의 점(피치 축과 만나는 점)
    E = Rp + [0, 0, -A.upper]
    pan = np.array([0.0, 0.0, T.h + S.horn_t - R.lid])         # 목 팬 혼의 윗면
    Tt = np.array([Hd.tilt_x, 0.0, T.h + Hd.tilt_up])
    return SimpleNamespace(w=w, l=l, t=t, H=H, far=l - S.axis_from_end, horn_y=horn_y, R=Rp, E=E, pan=pan, T=Tt,
                           sh=np.array([T.shoulder_x, horn_y, T.shoulder_z]))


def servo_frames(P) -> dict:
    g = geom(P)
    return {
        "shoulder_roll": sv.frame(g.R, (-1, 0, 0), (0, 0, 1)),       # 몸체는 아래로, 구동 혼은 뒤
        "elbow": sv.frame(g.E, (0, 1, 0), (0, 0, -1)),               # 몸체는 위로, 구동 혼은 바깥
        "neck_tilt": sv.frame(g.T, (0, 1, 0), (1, 0, 0)),            # 몸체는 뒤로 눕힘, 구동 혼은 왼쪽
    }


def parts(P) -> dict:
    S, L, A, Hd, R = P.servo, P.leg, P.arm, P.head, P.print
    g = geom(P)
    fr = servo_frames(P)
    pocket = lambda n: sv.place(Pos(0, S.axis_from_end - g.l / 2, 0) * Box(g.w + 2 * R.clearance, g.l + 2 * R.clearance, g.t + 2 * R.clearance), fr[n])
    horn_room = lambda n: sv.place(Cylinder(S.horn_d / 2 + 1.0, 2 * g.H + 2.0), fr[n])
    out = {}
    r = L.arm_w / 2
    # 어깨 요크: 피치 혼에 붙는 뒤판 + 롤 서보의 앞뒤 혼을 잡는 팔 둘(바깥쪽으로 뻗는다)
    back = _box((g.R[0] - g.H - L.arm_t, g.horn_y, g.sh[2] - 12.0), (g.R[0] + g.H + L.arm_t, g.horn_y + L.arm_t, g.sh[2] + 12.0))
    arms = None
    for x0 in (g.R[0] + g.H, g.R[0] - g.H - L.arm_t):
        disc = Pos(x0 + L.arm_t / 2, g.R[1], g.R[2]) * (Rot(Y=90) * Cylinder(r, L.arm_t))
        bar = _box((x0, g.horn_y, g.R[2] - r), (x0 + L.arm_t, g.R[1], g.R[2] + r))
        arms = disc + bar if arms is None else arms + disc + bar
    out["shoulder_yoke"] = back + arms
    # 위팔 덩어리: 롤 서보와 팔꿈치 서보를 가운데서 감싼다(혼이 도는 자리는 비운다)
    hw = g.t / 2 + L.wall
    blk = _box((g.R[0] - hw, g.R[1] - hw, g.E[2] + L.cradle_top), (g.R[0] + hw, g.R[1] + hw, g.R[2] - L.cradle_top))
    out["upper_arm"] = blk - pocket("shoulder_roll") - pocket("elbow") - horn_room("shoulder_roll") - horn_room("elbow")
    # 아래팔: 팔꿈치 서보의 양쪽 혼을 잡는 옆판 둘 + 손 막대
    yo, yi = g.E[1] + g.H, g.E[1] - g.H
    low = g.E + [0, 0, -(r + 9.0)]
    fork = _arm_y(P, yo, yo + L.arm_t, g.E, low) + _arm_y(P, yi - L.arm_t, yi, g.E, low)
    tie = _box((g.E[0] - r, yi - L.arm_t, low[2] - r), (g.E[0] + r, yo + L.arm_t, low[2] - r + 5.0))
    hand = _box((g.E[0] - A.hand[0] / 2, g.E[1] - A.hand[1] / 2, g.E[2] - A.fore), (g.E[0] + A.hand[0] / 2, g.E[1] + A.hand[1] / 2, low[2] - r + 5.0))
    out["forearm"] = fork + tie + hand
    # 목 요크: 팬 혼에 붙는 원판 + 틸트 서보 받침
    base = Pos(g.pan[0], g.pan[1], g.pan[2] + 1.5) * Cylinder(12.0, 3.0)
    zc = g.T[2] - g.w / 2 - R.clearance
    stem = _box((g.T[0] - 12.0, -8.0, g.pan[2] + 3.0), (g.pan[0] + 8.0, 8.0, zc - L.wall))
    cradle = _box((g.T[0] - g.far - L.wall, -g.t / 2 - L.wall, zc - L.wall), (g.T[0] - L.cradle_top, g.t / 2 + L.wall, g.T[2] + 4.0))
    out["neck_yoke"] = (base + stem + cradle) - pocket("neck_tilt") - horn_room("neck_tilt")
    # 머리 받침: 틸트 서보의 양쪽 혼을 잡는 팔 둘 + 폰 받침판
    px = g.T[0] + Hd.plate_fwd
    pt, pw, ph = Hd.plate
    pz = g.T[2] + Hd.phone_up
    plate = _box((px, -pw / 2, pz - ph / 2), (px + pt, pw / 2, pz + ph / 2))
    harms = None
    for y0 in (g.H, -g.H - L.arm_t):
        a = np.array([g.T[0], 0.0, g.T[2]])
        disc = Pos(a[0], y0 + L.arm_t / 2, a[2]) * (Rot(X=90) * Cylinder(r, L.arm_t))
        bar = _box((a[0], y0, a[2] - r), (px, y0 + L.arm_t, a[2] + r))
        up = _box((px - 4.0, y0, a[2] - r), (px, y0 + L.arm_t, pz))
        harms = disc + bar + up if harms is None else harms + disc + bar + up
    out["head_mount"] = plate + harms
    return out


def phone(P):
    Hd = P.head
    g = geom(P)
    px = g.T[0] + Hd.plate_fwd + Hd.plate[0]
    t, w, h = Hd.phone
    return _box((px, -w / 2, g.T[2] + Hd.phone_up - h / 2), (px + t, w / 2, g.T[2] + Hd.phone_up + h / 2))


def link_solids(P) -> dict:
    """링크 → [(이름, 솔리드, 종류)] — 왼팔과 머리, 영점 자세."""
    S = P.servo
    pr = parts(P)
    sb = {n: sv.place(sv.envelope(S), f) for n, f in servo_frames(P).items()}
    return {
        "shoulder": [("shoulder_yoke", pr["shoulder_yoke"], "print")],
        "upper_arm": [("upper_arm", pr["upper_arm"], "print"), ("shoulder_roll_servo", sb["shoulder_roll"], "servo"), ("elbow_servo", sb["elbow"], "servo")],
        "forearm": [("forearm", pr["forearm"], "print")],
        "neck": [("neck_yoke", pr["neck_yoke"], "print"), ("neck_tilt_servo", sb["neck_tilt"], "servo")],
        "head": [("head_mount", pr["head_mount"], "print"), ("phone", phone(P), "phone")],
    }
