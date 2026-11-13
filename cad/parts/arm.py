"""팔 부품(왼쪽). 어깨 피치 서보와 몸통 C 브래킷은 cad/parts/torso.py.

- 어깨 브래킷(l_shoulder): 어깨 피치 혼 판(접시머리 M2 8개, SPEC 8장 '나사 4개 + 케이블 1개' 표준 결합부는 이 중
  4개를 쓴다) + 롤 서보 안쪽 옆면(혼 원판 밖 구멍 2개) + 롤 서보 가까운 끝면(윗판, 구멍 2개).
- 위팔(l_upper_arm): 롤 서보 혼(앞)·아이들러(뒤) 판 + 팔꿈치 서보 혼·아이들러 판 + 아래 가로대.
- 아래팔·손(l_forearm): 팔꿈치 서보 양옆 판 + 아랫판 + 벙어리장갑 손(모서리 둥글림).
"""
from __future__ import annotations

from build123d import Axis, Box, Location, Plane, Pos, Wedge, chamfer

from cad.parts.brackets import disc_cuts, face_cuts
from cad.parts.prim import Part, Prim, union
from cad.parts.servo_mount import cable_cuts, dims, face_holes


def shoulder(P, F, M) -> Part:
    fr = P.frame
    pl = P.arm_parts.shoulder_plate
    sw, sl, sd, a, b = dims(P)
    pitch, roll = M["l_shoulder_pitch"], M["l_shoulder_roll"]
    y0 = F["y_face"]
    z0, yr = F["z_sh"], F["y_roll"]
    hole_far = min(y for y, _ in P.servo.geometry.mount_holes.side_yz)
    z_lo = z0 + hole_far - fr.hole_margin
    add = [
        Prim.box((-sw / 2, y0, z_lo), (sw / 2, y0 + pl, z0 + a + fr.plate)),     # 혼 판 + 롤 서보 안쪽 옆면 판
        Prim.cyl((0.0, 0.0, z0), fr.disc_r, "y", y0, y0 + pl),
        Prim.box((-sw / 2, y0, z0 + a), (sw / 2, yr + sw / 2, z0 + a + fr.plate)),   # 윗판(롤 서보 가까운 끝면)
    ]
    cut = disc_cuts(P, pitch, "horn", pl)
    # 롤 서보 안쪽 옆면 구멍 중 혼 원판(나사 머리 자리) 밖에 있는 것만
    inner = "-x" if roll.base_axis("x")[0] > 0 else "+x"
    h = P.servo.geometry.horn
    pts = [p for p in face_holes(P, roll, inner) if ((p[0]) ** 2 + (p[2] - z0) ** 2) ** 0.5 > h.d / 2 + fr.hole_margin]
    e = P.print.fit_clearance
    cut += [Prim.cyl(p, fr.frame_hole_d / 2, "y", y0 - e, y0 + pl + e) for p in pts]
    cut += [Prim.cyl(p, fr.cbore_d / 2, "y", y0 - e, y0 + pl - fr.frame_seat) for p in pts]
    cut += face_cuts(P, roll, "+y", fr.plate, over=P.arm_parts.top_tab_over)   # v0.16: 윗판 위 탭(어깨 롤 165° 정지턱)이 안쪽 나사 머리 자리를 0.5 mm 물고 있어 탭 높이까지 뚫는다
    cut += cable_cuts(P, roll, pl + fr.gap)
    return Part("l_shoulder", "l_shoulder", add, cut, kind="bracket", print_up="+y",
                note="어깨 피치 혼에 붙는 팔 결합부(표준 인터페이스). 혼 판을 베드에(단계 3.4: 정지턱 힘이 층 안으로 — 윗판·탭은 세로 벽)")


def upper_arm(P, F, M) -> Part:
    fr = P.frame
    pl, dr = fr.plate, fr.disc_r
    roll, elbow = M["l_shoulder_roll"], M["l_elbow"]
    yr, z0, ze = F["y_roll"], F["z_sh"], F["z_el"]
    g = P.servo.geometry
    xh, xi = g.horn.face_z, g.idler.face_z           # 롤·팔꿈치 혼은 앞(+x), 아이들러는 뒤
    add = []
    for xa, xb in ((xh, xh + pl), (xi - pl, xi)):
        add.append(Prim.cyl((0.0, yr, z0), dr, "x", xa, xb))
        add.append(Prim.cyl((0.0, yr, ze), dr, "x", xa, xb))
        add.append(Prim.box((xa, yr - dr, ze), (xb, yr + dr, z0)))
    zc = z0 - F["far_r"] - fr.sweep_gap
    add.append(Prim.box((xi - pl, yr - dr, zc - pl), (xh + pl, yr + dr, zc)))
    cut = (disc_cuts(P, roll, "horn", pl) + disc_cuts(P, roll, "idler", pl) + disc_cuts(P, elbow, "horn", pl)
           + disc_cuts(P, elbow, "idler", pl))
    return Part("l_upper_arm", "l_upper_arm", add, cut, kind="bracket", print_up="+y",
                note="앞·뒤 판 + 가로대. 안쪽 옆을 베드에")


def forearm(P, F, M) -> Part:
    fr = P.frame
    pl = fr.plate
    sw, sl, sd, a, b = dims(P)
    elbow = M["l_elbow"]
    yr, ze, tip = F["y_roll"], F["z_el"], F["fingertip"]
    hx, hz = P.skeleton.hand_xz
    hy = P.arm.hand_width
    hole_near = max(y for y, _ in P.servo.geometry.mount_holes.side_yz)
    z_top = ze + hole_near + fr.hole_margin
    zb = ze - b
    add = []
    for sy in (-1, 1):
        ya, yb2 = sorted((yr + sy * sw / 2, yr + sy * (sw / 2 + pl)))
        add.append(Prim.box((-sd / 2, ya, zb - pl), (sd / 2, yb2, z_top)))
    add.append(Prim.box((-sd / 2, yr - sw / 2 - pl, zb - pl), (sd / 2, yr + sw / 2 + pl, zb)))
    hand_top = tip + hz
    add.append(Prim.box((-hx / 2, yr - hy / 2, hand_top), (hx / 2, yr + hy / 2, zb - pl)))   # 손목
    hand = Prim.box((-hx / 2, yr - hy / 2, tip), (hx / 2, yr + hy / 2, hand_top))
    add.append(hand)
    cut = face_cuts(P, elbow, "+x", pl) + face_cuts(P, elbow, "-x", pl)
    # v0.16(단계 5-1): 먼 끝면(아랫판) 나사 4개는 뺐다 — 바로 아래가 손목·손 덩어리라 공구가 닿지 않는다. 팔꿈치 서보는 양 옆면 나사 8개로 잡는다
    cut += cable_cuts(P, elbow, pl + fr.gap)
    r = P.arm_parts.hand_chamfer

    def solid():
        s = union(p.solid() for p in add if p is not hand)
        hb = Pos(*hand.center) * Box(*hand.size)
        top = hb.faces().sort_by(Axis.Z)[-1].edges()       # 손목이 붙는 윗면 모서리는 두고(손목 아래 오버행 방지)
        s = s + chamfer([e for e in hb.edges() if e not in top], r)   # 45° 모따기 — 손끝을 베드에 두어도 서포트 없이
        for c in cut:
            s = s - c.solid()
        cv = P.arm_parts.get("hand_cavity")
        if cv:                                              # v0.16 손·손목 속 빈 곳: 세로 벽 상자 + 45° 지붕(마루가 x 방향). 겉모양·충돌 형상은 그대로
            cx, cy = hx - 2 * cv.wall, hy - 2 * cv.wall
            rise = cy / 2
            z_peak = zb - pl - cv.skin
            z_eave = z_peak - rise
            z_floor = tip + r + cv.floor
            s = s - Pos(0, yr, (z_floor + z_eave) / 2) * Box(cx, cy, z_eave - z_floor)
            roof = Wedge(cy, rise, cx, cy / 2, 0, cy / 2, cx)                       # 밑면 cy × cx, 꼭대기는 가운데 선
            s = s - Location(Plane(origin=(0, yr, z_eave + rise / 2), x_dir=(0, 1, 0), z_dir=(1, 0, 0))) * roof
        return s
    return Part("l_forearm", "l_forearm", add, cut, kind="hand", print_up="+z", solid_fn=solid,
                note="팔꿈치 서보 틀 + 벙어리장갑 손(모서리 45° 모따기, 속 빈 곳 — 벽 2.0). 손끝을 베드에")


def parts(P, F, M) -> list:
    return [shoulder(P, F, M), upper_arm(P, F, M), forearm(P, F, M)]
