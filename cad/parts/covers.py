"""단계 3.5 외장 초안 v2(SPEC v1.9 8장 '외장' — 사용자 확인 전): 덮개와 모양 바꿈.

덮개(구조와 따로 출력하는 껍데기, 벽 exterior.wall, 왼쪽만 만들고 오른쪽은 거울상)
- 팔 C자 껍데기(l_upper_arm_shell, l_forearm_shell): 링크를 앞·바깥·뒤로 감싸고 몸통 쪽 안쪽만 연다. 어깨 롤·팔꿈치 축이 모두 x라
  앞·뒤 벽은 팔 부품 가장 앞·뒤(x)보다 바깥이면 어느 각도에서도 겹치지 않는다(위팔 벽 바깥에 아래팔 벽 — 두 겹). 관절 혼 판은
  둥근 창으로 드러낸다. 바깥 벽(y)은 팔꿈치가 돌면 서로 지나가므로 팔꿈치 축 위(위팔)·아래(아래팔)로 나누고, 위팔 바깥 벽 위 끝은
  팔을 옆으로 들 때 어깨 브래킷·어깨 피치 서보·윗덮개 어깨 막이 위를 지나가게 낮춘다. 단면 모서리는 둥글게(한 방향 곡면).
- 무릎 캡(l_knee_cap, 정강이): 무릎 서보 상자 앞판에서 exterior.cap_standoff 띄운 한 방향 곡면, 위아래 트임(SPEC v1.9 답 3.5-1).
- 고관절 캡(l_hip_cap, 롤 링크): 고관절 피치 서보 앞판에서 같은 만큼 띄움. 허벅지 옆판 사이, 허벅지 가로대가 도는 반지름 안.
- 허벅지·정강이 바깥 판(l_thigh_cover 바깥 겹, l_shin_cover 안쪽 겹): 혼 판 원 사이. 정강이 판 앞 끝 = 정강이 옆판 앞 끝(발끝을 올리면
  발목 롤 서보가 그 앞을 지나감). 발목 서보는 덮지 않는다.
- 어깨 캡(l_shoulder_cap, 몸통): 어깨 피치 서보 몸체 앞·뒤·위를 감싼다(서보 위치 그대로). 바깥 끝(혼 쪽)과 아래는 열고 윗면에 통풍
  홈 — 위아래로 공기가 지난다. 뒤 벽·윗면은 윗덮개 어깨 막이를 비켜 간다.
모양 바꿈(cad/stage35에서 원래 부품 대신 얹어 본다)
- 손: exterior.hand_scale(길이·앞뒤 두께), 옆 폭은 바깥으로만(covers.mitten.width_out — 안쪽 면은 허벅지 덮개 틈), 둥근 장갑 + 엄지.
- 몸통: 세로 모서리 앞 exterior.torso_vertical_edge_r·뒤 covers.torso.back_vertical_r(OpenCR 기판 모서리), 위 모서리
  exterior.torso_top_edge_r, 윗가슴 한 방향 곡면(covers.torso.front_bulge). 윗덮개 볼트 보스는 둥근 벽 안으로 옮긴다.
- 발: 바깥 모서리 covers.foot.outer_r, 윗모서리 모따기.
붙임(클립·나사 2개)·떼고 붙이는 그림·서보 창 표는 사용자 승인 뒤 마감에서 그린다.
"""
from __future__ import annotations

import math

from build123d import Axis, Box, Cylinder, Pos, Rot, Sphere, chamfer, fillet

from cad.parts.prim import XYZ, Part, Prim, union
from cad.parts.servo_mount import body_prim, dims

_AXIS = {"x": Axis.X, "y": Axis.Y, "z": Axis.Z}


def bbox(parts, name):
    """부품(기본 형상 합)의 (최소, 최대) 좌표."""
    p = next(q for q in parts if q.name == name)
    los = [pr.bounds()[0] for pr in p.add]
    his = [pr.bounds()[1] for pr in p.add]
    return (tuple(min(v[k] for v in los) for k in range(len(XYZ))),
            tuple(max(v[k] for v in his) for k in range(len(XYZ))))


def _coord(edge, k: int) -> float:
    c = edge.center()
    return (c.X, c.Y, c.Z)[k]


def rounded_panel(prim: Prim, normal: str, r_lo: float, r_hi: float, eps: float):
    """얇은 상자(두께 방향 normal)의 판 둘레 네 모서리를 둥글린 형상. r_hi = 위(z가 큰 쪽) 두 모서리, r_lo = 아래 두 모서리
    (normal이 z면 x로 나눈다). 반지름은 판 짧은 변의 반보다 eps 작게 줄인다."""
    k = XYZ.index(normal)
    up = XYZ.index("x" if normal == "z" else "z")
    rmax = min(s for i, s in enumerate(prim.size) if i != k) / 2 - eps
    s = prim.solid()
    for upper, r in ((True, r_hi), (False, r_lo)):
        r = min(r, rmax)
        if r <= eps:
            continue
        es = [e for e in s.edges().filter_by(_AXIS[normal])
              if (_coord(e, up) > prim.center[up]) == upper
              and abs(abs(_coord(e, up) - prim.center[up]) - prim.size[up] / 2) < eps]
        if es:
            s = fillet(es, r)
    return s


def _break_edges(P, s):
    """보이는 바깥 모서리 깨기(exterior.visible_edge_break) — 얇은 껍데기는 벽 두께 반까지만, 안 되면 그대로."""
    r = min(P.exterior.visible_edge_break, P.exterior.wall / 2) - P.stop_fillet.eps
    try:
        return fillet(s.edges(), r)
    except Exception:
        return s


def _cover(name, link, prims, solid_fn, print_up, note) -> Part:
    return Part(name, link, prims, kind="cover", print_up=print_up, solid_fn=solid_fn, note=note)


# ------------------------------------------------------------------ 팔
def _c_profile(P, x_f, x_b, y_in, y_out, r_c, z0, z1):
    """위에서 본 C자 단면(앞 벽 바깥 x_f, 뒤 벽 바깥 x_b(음수), 바깥 벽 바깥 y_out, 안쪽 y_in에서 열림)을 z0~z1로 뽑은 껍데기."""
    t = P.exterior.wall
    h, zm = z1 - z0, (z0 + z1) / 2
    ym = (y_in + y_out) / 2
    outer = Pos((x_f + x_b) / 2, ym, zm) * Box(x_f - x_b, y_out - y_in, h)
    outer = fillet([e for e in outer.edges().filter_by(Axis.Z) if e.center().Y > ym], r_c)
    inner = Pos((x_f + x_b) / 2, ym - t, zm) * Box(x_f - x_b - 2 * t, y_out - y_in, h + 2 * t)
    inner = fillet([e for e in inner.edges().filter_by(Axis.Z) if e.center().Y > ym - t], r_c - t)
    return outer - inner


def arm_shells(P, F, parts) -> list:
    """위팔·아래팔 C자 껍데기. parts = 원래 부품(손을 키우기 전) — 바깥 벽 자리를 팔 부품 가장 바깥에서 잰다."""
    fr, cv, ex = P.frame, P.covers, P.exterior
    t, g, eps = ex.wall, P.stop_check.servo_gap_min, P.stop_fillet.eps
    names = ("l_shoulder", "l_upper_arm", "l_forearm")
    bbs = {n: bbox(parts, n) for n in names}
    x_f = max(bbs[n][1][0] for n in names)               # 팔 부품(정지턱 포함) 가장 앞
    x_b = min(bbs[n][0][0] for n in names)               # 가장 뒤
    y_arm = max(bbs[n][1][1] for n in names)             # 가장 바깥(어깨 롤 서보·어깨 윗판이 돌아도 이 안)
    yr, zs, ze = F["y_roll"], F["z_sh"], F["z_el"]
    rw = fr.disc_r + cv.horn_window                      # 혼 창
    r_end = rw + ex.edge_radius_min - fr.disc_r          # 벽 끝 긴 원 반지름(창 둘레 테 = edge_radius_min − disc_r 남짓)
    _, _, _, _, b = dims(P)
    z_wrist = ze - b - fr.plate
    oy0 = y_arm + g
    oy1 = oy0 + t
    r_c = oy1 - (yr + r_end)                             # C 모서리: 앞·뒤 벽 바깥 끝(긴 원 폭)에서 바로 휜다
    y_in = yr - r_end
    out = []
    for name, link, (xf0, xb0), (zc0, zc1), (zw0, zw1), axes, note in (
        ("l_upper_arm_shell", "l_upper_arm", (x_f + g, x_b - g),
         (ze + cv.arm_outer_above_elbow, zs - cv.arm_outer_below_shoulder), (ze - r_end, zs + r_end), ((yr, zs), (yr, ze)),
         "위팔 C자 껍데기(앞·바깥·뒤, 안쪽 열림), 어깨 롤·팔꿈치 혼 창"),
        ("l_forearm_shell", "l_forearm", (x_f + g + t + g, x_b - g - t - g),
         (z_wrist, ze - cv.forearm_outer_below_elbow), (z_wrist, ze + r_end), ((yr, ze),),
         "아래팔 C자 껍데기(위팔 껍데기 바깥 한 겹), 팔꿈치 혼 창"),
    ):
        xf1, xb1 = xf0 + t, xb0 - t
        prims = [Prim.box((xf0, y_in, zw0), (xf1, yr + r_end, zw1)), Prim.box((xb1, y_in, zw0), (xb0, yr + r_end, zw1)),
                 Prim.box((xb1, oy0, zc0), (xf1, oy1, zc1))]

        def solid(xf0=xf0, xf1=xf1, xb0=xb0, xb1=xb1, zc0=zc0, zc1=zc1, zw0=zw0, zw1=zw1, axes=axes):
            walls = []
            for xa, xb_ in ((xf0, xf1), (xb1, xb0)):
                w = Pos((xa + xb_) / 2, yr, (zw0 + zw1) / 2) * Box(xb_ - xa, 2 * r_end, zw1 - zw0)
                ends = [e for e in w.edges().filter_by(Axis.X)
                        if any(abs(e.center().Z - z) < r_end + eps for _, z in axes)]
                if ends:
                    w = fillet(ends, r_end - eps)
                walls.append(w)
            s = union(walls + [_c_profile(P, xf1, xb1, y_in, oy1, r_c, zc0, zc1)])
            for y, z in axes:
                s = s - Pos(0.0, y, z) * Rot(0, 90, 0) * Cylinder(rw, 2 * (xf1 - xb1))
            return _break_edges(P, s)
        out.append(_cover(name, link, prims, solid, "-y", note + ". 바깥 벽을 베드에(앞·뒤 벽이 선다)"))
    return out


# ------------------------------------------------------------------ 다리
def _arc_cap(P, x0, y0, y1, bulge, z0, z1):
    """가로 단면이 원호(축 z, 앞으로 bulge 휜)인 캡: 안쪽 면이 (x0, y0)·(x0, y1)을 지나고 두께 exterior.wall."""
    t = P.exterior.wall
    half = (y1 - y0) / 2
    R = (half * half + bulge * bulge) / (2 * bulge)
    cx, cy = x0 + bulge - R, (y0 + y1) / 2
    h, zm = z1 - z0, (z0 + z1) / 2
    ring = Pos(cx, cy, zm) * Cylinder(R + t, h) - Pos(cx, cy, zm) * Cylinder(R, h + 2 * t)
    slab = Pos(x0 + (bulge + t) / 2, cy, zm) * Box(bulge + t, y1 - y0, h)
    return _break_edges(P, ring & slab)


def knee_cap(P, F, M, parts) -> Part:
    fr, cv, ex = P.frame, P.covers, P.exterior
    sw, sl, sd, a, b = dims(P)
    pl = fr.plate
    hy, zk = F["hy"], F["knee"]
    x0 = b + pl + ex.cap_standoff                         # 무릎 상자 앞판(먼 끝면) 바깥 + 띄움
    y0, y1 = hy - sd / 2, hy + sd / 2
    z0, z1 = zk - sw / 2 - P.shin.bottom_gap - pl, zk + sw / 2 + pl
    prim = Prim.box((x0, y0, z0), (x0 + cv.cap_bulge + ex.wall, y1, z1))
    return _cover("l_knee_cap", "l_shin", [prim], lambda: _arc_cap(P, x0, y0, y1, cv.cap_bulge, z0, z1), "-x",
                  "무릎 캡: 무릎 서보 상자 앞판 앞(띄움 exterior.cap_standoff, 위아래 트임). 볼록한 바깥 면을 베드에")


def hip_cap(P, F, M, parts) -> Part:
    fr, cv, ex = P.frame, P.covers, P.exterior
    g = P.stop_check.servo_gap_min
    sw = P.servo.body[0]
    x0 = sw / 2 + fr.plate + ex.cap_standoff               # 롤 링크 앞판 바깥 + 띄움
    tlo, thi = bbox(parts, "l_thigh")
    y0, y1 = tlo[1] + fr.plate_xm + g, thi[1] - fr.plate_xm - g       # 허벅지 옆판 사이
    roll = next(q for q in parts if q.name == "l_hip_roll_link")
    above = [pr.bounds()[0][2] for pr in roll.add
             if pr.bounds()[1][0] > x0 and pr.bounds()[0][1] < y1 and pr.bounds()[1][1] > y0 and pr.bounds()[0][2] >= 0]
    z1 = min(above) - g                                    # 롤 링크 정지턱(축 위 앞 덮개) 아래
    zc = F["far_r"] + fr.sweep_gap                         # 허벅지 가로대 윗면 깊이(leg.thigh와 같은 식)
    r_in = math.hypot(P.thigh.cross_x0, zc)                # 가로대가 도는 가장 안쪽 반지름
    x_out = x0 + cv.hip_cap_bulge + ex.wall
    z0 = -math.sqrt((r_in - g) ** 2 - x_out ** 2)
    prim = Prim.box((x0, y0, z0), (x_out, y1, z1))
    return _cover("l_hip_cap", "l_hip_roll_link", [prim], lambda: _arc_cap(P, x0, y0, y1, cv.hip_cap_bulge, z0, z1), "-x",
                  "고관절 캡: 고관절 피치 서보 앞판 앞(띄움, 위아래 트임), 허벅지 가로대가 도는 반지름 안")


def leg_sides(P, F, parts, x_front) -> list:
    """허벅지(바깥 겹)·정강이(안쪽 겹) 바깥 판. 두 겹이라 무릎을 120°까지 접어도 서로 지나간다."""
    fr, cv, ex = P.frame, P.covers, P.exterior
    t, g = ex.wall, P.stop_check.servo_gap_min
    y_face = max(bbox(parts, "l_thigh")[1][1], bbox(parts, "l_shin")[1][1])   # 허벅지·정강이 판 바깥 면
    ys0 = y_face + g
    yt0 = ys0 + t + g
    ring = fr.disc_r + fr.gap                              # 혼 판 원은 드러낸다
    xb = -(fr.disc_r + cv.overhang)
    thigh = Prim.box((xb, yt0, F["knee"] + ring), (x_front, yt0 + t, -ring))
    shin = Prim.box((xb, ys0, F["ankle"] + ring), (P.shin.web_x1, ys0 + t, F["knee"] - ring))
    eps, r = P.stop_fillet.eps, ex.edge_radius_min
    return [
        _cover("l_thigh_cover", "l_thigh", [thigh], lambda: _break_edges(P, rounded_panel(thigh, "y", r, r, eps)), "-y",
               "허벅지 바깥(혼 판 원 사이), 바깥 면을 베드에"),
        _cover("l_shin_cover", "l_shin", [shin], lambda: _break_edges(P, rounded_panel(shin, "y", r, r, eps)), "-y",
               "정강이 바깥(앞 끝 = 발목 옆판 앞 끝 — 발끝 올림에서 발목 롤 서보가 앞을 지나감), 바깥 면을 베드에"),
    ]


# ------------------------------------------------------------------ 어깨
def shoulder_cap(P, F, M, parts) -> Part:
    """어깨 피치 서보 몸체 앞·뒤·위(서보 위치 그대로). 바깥 끝 y = 어깨 브래킷 안쪽 면 − 틈(어깨 피치는 y축이라 축 방향 틈).
    아래는 열고 윗면에 통풍 홈. 뒤 벽 위쪽·윗면 뒤쪽은 윗덮개 어깨 막이를 비켜 간다."""
    from cad.parts import torso
    fr, cv, ex = P.frame, P.covers, P.exterior
    t, g, eps = ex.wall, P.stop_check.servo_gap_min, P.stop_fillet.eps
    sc = cv.shoulder_cap
    T = torso.layout(P, F)
    lo, hi = body_prim(P, M["l_shoulder_pitch"]).bounds()
    x_cp = P.servo.body[0] / 2 + fr.plate                  # 앞뒤 판(C 판) 바깥 면
    y0 = T["hw"]
    y1 = bbox(parts, "l_shoulder")[0][1] - g - sc.end_in
    z0 = lo[2] - g + sc.bottom_up
    z_top0 = hi[2] + g
    top = next(q for q in parts if q.name == "torso_top")
    guard = [pr.bounds() for pr in top.add if pr.bounds()[1][1] > y0 and pr.bounds()[0][1] < y1 and pr.bounds()[1][0] < 0]
    xg = max(b_[1][0] for b_ in guard)                     # 막이 가장 앞(x)
    zg = min(b_[0][2] for b_ in guard if b_[0][0] < -x_cp)   # 뒤 벽 자리에 걸치는 막이 가장 아래
    xf0, xb0 = x_cp + g, -x_cp - g
    prims = [Prim.box((xf0, y0, z0), (xf0 + t, y1, z_top0 + t)),                    # 앞 벽
             Prim.box((xb0 - t, y0, z0), (xb0, y1, zg - sc.guard_gap)),             # 뒤 벽(막이 아래)
             Prim.box((xg + sc.guard_gap, y0, z_top0), (xf0 + t, y1, z_top0 + t))]  # 윗면(막이 앞)

    def solid():
        s = union([pr.solid() for pr in prims])
        try:
            s = fillet([e for e in s.edges().filter_by(Axis.Y)
                        if abs(e.center().X - (xf0 + t)) < eps and abs(e.center().Z - (z_top0 + t)) < eps], ex.edge_radius_min)
        except Exception:
            pass
        n = int((y1 - y0 - sc.vent_pitch) // sc.vent_pitch)
        for k in range(n):                                  # 윗면 통풍 홈(서보 위, x 방향 긴 홈)
            yk = y0 + sc.vent_pitch * (k + 1)
            s = s - Pos((lo[0] + hi[0]) / 2, yk, z_top0 + t / 2) * Box(hi[0] - lo[0], sc.vent_w, 2 * t)
        return _break_edges(P, s)
    return _cover("l_shoulder_cap", "base_link", prims, solid, "+z",
                  "어깨 캡(몸통 옆벽에 붙음): 앞·뒤·윗면, 아래·바깥 끝 열림, 윗면 통풍 홈. 윗면을 베드에 — 벽이 선다")


def parts(P, F, all_parts) -> list:
    """왼쪽·가운데 덮개(오른쪽은 부르는 쪽에서 거울상). all_parts = 원래 부품 목록(robot.part_list)."""
    from cad.assemblies import robot as rb
    M = rb.mounts(P)
    hip = hip_cap(P, F, M, all_parts)
    x_front = hip.add[0].bounds()[1][0]
    return [hip, knee_cap(P, F, M, all_parts), *leg_sides(P, F, all_parts, x_front), *arm_shells(P, F, all_parts),
            shoulder_cap(P, F, M, all_parts)]


# ------------------------------------------------------------------ 모양 바꿈
def _with_solid(p: Part, fn, note: str, add=None) -> Part:
    return Part(p.name, p.link, list(p.add if add is None else add), list(p.cut), p.kind, p.printed, p.print_up, p.collide,
                p.mass, fn, (p.note + " / " if p.note else "") + note)


def hand_box(P, F) -> tuple:
    """키운 손 상자 (최소, 최대): 길이·앞뒤 두께 × hand_scale, 폭은 바깥으로 width_out. 손 윗면 = 아래팔 아랫판 아랫면(손목 없이)."""
    fr, cv = P.frame, P.covers.mitten
    hx, hz = P.skeleton.hand_xz
    k = P.exterior.hand_scale
    _, _, _, _, b = dims(P)
    yr, ze = F["y_roll"], F["z_el"]
    top = ze - b - fr.plate
    y0 = yr - P.arm.hand_width / 2
    return (-hx * k / 2, y0, top - hz * k), (hx * k / 2, y0 + P.arm.hand_width + cv.width_out, top)


def arm_length(P, F) -> float:
    """손을 키운 팔 길이(어깨 축 ~ 손끝) — 승인 뒤 params arm.length로(SPEC v1.9 4장 표)."""
    return F["z_sh"] - hand_box(P, F)[0][2]


def mitten(P, F, forearm: Part) -> Part:
    """아래팔·손 한 덩어리 그대로, 손만 키운 둥근 장갑(세로 모서리 둥글림 + 아래 둘레 45° 모따기 + 앞·안쪽 엄지)."""
    from cad.parts.stops import stop_prims
    cv = P.covers.mitten
    eps = P.stop_fillet.eps
    extra = stop_prims(P, forearm.name)
    lo, hi = hand_box(P, F)
    old = [pr for pr in forearm.add if pr.kind == "box" and pr not in extra and pr.bounds()[1][2] <= hi[2] + eps]   # 옛 손·손목
    hand = Prim.box(lo, hi)
    body = [pr for pr in forearm.add if pr not in old and pr not in extra]

    def solid():
        hb = Pos(*hand.center) * Box(*hand.size)
        hb = fillet(hb.edges().filter_by(Axis.Z), cv.plan_r)
        hb = chamfer(hb.faces().sort_by(Axis.Z)[0].edges(), cv.chamfer)
        thumb = Pos(hi[0] + cv.thumb_out - cv.thumb_r, lo[1] + cv.thumb_r, lo[2] + cv.thumb_z * (hi[2] - lo[2])) * Sphere(cv.thumb_r)
        s = union([*(pr.solid() for pr in body), hb, thumb])
        for c in forearm.cut:
            s = s - c.solid()
        return union([s, *(pr.solid() for pr in extra)])
    return _with_solid(forearm, solid, f"3.5 초안: 손 {P.exterior.hand_scale}배 둥근 장갑(엄지)", add=body + [hand] + extra)


def foot(P, F, M, base: Part) -> Part:
    """발판 바깥 두 모서리 covers.foot.outer_r(STL만 깎는다 — 충돌 형상은 원래 상자·원기둥이라 보수적) + 윗모서리 모따기."""
    cf = P.covers.foot
    eps = P.stop_fillet.eps
    fx, fy = P.foot.size
    cx, cy = P.foot.offset_fwd, F["hy"] + P.foot.offset_out
    z_pad = F["sole"] + P.foot.sole_pad
    z_top = z_pad + P.skeleton.foot_plate
    R = cf.outer_r
    near = max(P.foot.inner_corner_r, R)

    def solid():
        s = base.solid
        y_out = cy + fy / 2
        for sx in (-1, 1):                                  # 바깥(+y) 앞뒤 모서리
            xc, yc = cx + sx * (fx / 2 - R), y_out - R
            corner = Pos(xc + sx * R / 2, yc + R / 2, (z_pad + z_top) / 2) * Box(R, R, z_top - z_pad)
            s = s - (corner - Pos(xc, yc, (z_pad + z_top) / 2) * Cylinder(R, z_top - z_pad))
        es = [e for e in s.edges() if abs(e.bounding_box().max.Z - z_top) < eps and abs(e.bounding_box().min.Z - z_top) < eps
              and (abs(e.center().X - cx) > fx / 2 - near - eps or abs(e.center().Y - cy) > fy / 2 - near - eps)]
        try:
            return chamfer(es, cf.top_chamfer)
        except Exception:
            return s
    return _with_solid(base, solid, "3.5 초안: 바깥 모서리 R10·윗모서리 모따기")


def torso_layout(P, F) -> dict:
    """둥근 몸통 겉모양 값과 윗덮개 볼트 자리(세로·위 모서리 둥근 벽 안으로)."""
    from cad.parts import torso
    ex, ct = P.exterior, P.covers.torso
    T = torso.layout(P, F)
    t = P.torso_parts.shell
    r_boss = P.fasteners_m3.insert.boss_d / 2
    Rf, Rb, Rt = ex.torso_vertical_edge_r, ct.back_vertical_r, ex.torso_top_edge_r
    hw = T["hw"]
    bolts = []
    k = Rt + r_boss + ct.boss_margin                      # 위 모서리 둥근 벽 안(보스 꼭대기 = 윗덮개 아랫면)
    for x_out, R, sx in ((T["xb"], Rb, -1), (T["xf"], Rf, 1)):
        x, y = x_out - sx * k, hw - k
        cx, cy = x_out - sx * R, hw - R                   # 세로 모서리 원호 가운데
        lim = R - t - r_boss - ct.boss_margin
        d = math.hypot(x - cx, y - cy)
        if sx * (x - cx) > 0 and y > cy and d > lim:       # 세로 모서리 둥근 벽 안으로 대각선을 따라
            x, y = cx + (x - cx) * lim / d, cy + (y - cy) * lim / d
        for sy in (-1, 1):
            bolts.append((x, sy * y))
    return {"T": T, "Rf": Rf, "Rb": Rb, "Rt": Rt, "t": t, "bolts": bolts, "bulge": ct.front_bulge, "z_b0": ct.bulge_z0}


def _envelope(P, L, inset: float):
    """둥근 몸통 겉모양(inset만큼 안으로 들인 것): 위에서 본 단면(세로 모서리) ∩ 옆에서 본 단면(윗가슴 원호·위 모서리)
    ∩ 앞에서 본 단면(위 모서리)."""
    T = L["T"]
    d, eps = inset, P.stop_fillet.eps
    x0, x1 = T["xb"] + d, T["xf"] + L["bulge"] - d
    xf = T["xf"] - d
    y1 = T["hw"] - d
    z0, z1 = T["floor0"] + d, T["lid1"] - d
    big = (x1 - x0) + (2 * y1) + (z1 - z0)
    h, zm = z1 - z0, (z0 + z1) / 2
    plan = Pos((x0 + x1) / 2, 0.0, zm) * Box(x1 - x0, 2 * y1, h + 2 * big)
    xm = (x0 + x1) / 2
    plan = fillet([e for e in plan.edges().filter_by(Axis.Z) if e.center().X > xm], max(L["Rf"] - d, eps))
    plan = fillet([e for e in plan.edges().filter_by(Axis.Z) if e.center().X < xm], max(L["Rb"] - d, eps))
    # 옆 단면: bulge_z0 밑은 앞면 그대로(고관절 −95°에서 무릎이 오는 곳), 위는 원호로 앞으로 bulge
    zb0 = L["z_b0"]
    s = L["bulge"]
    c = (z1 - zb0) / 2
    R = (c * c + s * s) / (2 * s)
    side = Pos((x0 + xf) / 2, 0.0, zm) * Box(xf - x0, 2 * (y1 + big), h)
    arc = Pos(xf + s - R, 0.0, (zb0 + z1) / 2) * Rot(90, 0, 0) * Cylinder(R, 2 * (y1 + big))
    arc = arc & (Pos(xm, 0.0, (zb0 + z1) / 2) * Box(x1 - x0 + 2 * big, 2 * (y1 + big), z1 - zb0))
    side = side + arc
    top_e = [e for e in side.edges().filter_by(Axis.Y) if abs(e.center().Z - z1) < L["Rt"] and abs(e.center().X - xm) > eps]
    try:
        side = fillet(top_e, max(L["Rt"] - d, eps))
    except Exception:
        pass
    front = Pos(xm, 0.0, zm) * Box(x1 - x0 + 2 * big, 2 * y1, h)
    front = fillet([e for e in front.edges().filter_by(Axis.X) if e.center().Z > zm], max(L["Rt"] - d, eps))
    return plan & side & front


def torso(P, F, M) -> dict:
    """둥근 몸통 앞·뒤 반쪽·윗덮개(이름 → 부품). 안쪽 구조(바닥·칸막이·보스·블록)는 그대로 두고 바깥 벽만 둥근 껍데기로 바꾼다.
    몸통 상자 밖(어깨 서보 앞뒤 판·어깨 막이)은 그대로. 충돌 형상은 상자 + 윗가슴 곡면 자리 상자(보수적)."""
    from cad.parts import torso as tm
    from cad.parts.stops import with_stops
    L = torso_layout(P, F)
    T, t = L["T"], L["t"]
    hw = T["hw"]
    eps = P.stop_fillet.eps
    new = {"torso_front": with_stops(P, tm.front_half(P, F, M, bolts=L["bolts"])),
           "torso_back": with_stops(P, tm.back_half(P, F, M, bolts=L["bolts"])),
           "torso_top": with_stops(P, tm.top_lid(P, F, M, bolts=L["bolts"]))}
    big = (T["xf"] - T["xb"]) + 2 * hw
    regions = {"torso_front": ((0.0, T["xf"] + L["bulge"] + big), (T["floor0"] - big, T["lid0"])),
               "torso_back": ((T["xb"] - big, 0.0), (T["floor0"] - big, T["lid0"])),
               "torso_top": ((T["xb"] - big, T["xf"] + L["bulge"] + big), (T["lid0"], T["lid1"] + big))}
    out = {}
    for name, p in new.items():
        inside = [pr for pr in p.add if pr.bounds()[1][1] <= hw + eps and pr.bounds()[0][1] >= -hw - eps
                  and pr.bounds()[1][2] <= T["lid1"] + eps]
        outside = [pr for pr in p.add if pr not in inside]
        # 옛 앞벽(얇은 판)은 둥근 껍데기가 대신한다(윗가슴 곡면 뒤에 겹벽으로 남지 않게). 옆벽 하중 구간의 남는 두께는 그대로
        inside = [pr for pr in inside if not (pr.bounds()[1][0] >= T["xf"] - eps and pr.size[0] <= t + eps)]
        (xa, xb_), (za, zb) = regions[name]

        def solid(p=p, inside=inside, outside=outside, xa=xa, xb_=xb_, za=za, zb=zb):
            E = _envelope(P, L, 0.0)
            Ein = _envelope(P, L, t)
            reg = Pos((xa + xb_) / 2, 0.0, (za + zb) / 2) * Box(xb_ - xa, 2 * (hw + big), zb - za)
            s = (E - Ein) & reg
            core = union([pr.solid() for pr in inside]) & Ein if inside else None
            if core is not None and core.solids():
                s = s + core
            if outside:
                s = s + union([pr.solid() for pr in outside])
            for c in p.cut:
                s = s - c.solid()
            return s
        if name != "torso_top":                            # 안으로 옮긴 윗덮개 볼트 보스 → 옆벽까지 잇는 받침(둥근 벽 안만 남는다)
            m3, tp = P.fasteners_m3, P.torso_parts
            rb = m3.insert.boss_d / 2
            z_lo = T["lid0"] - m3.insert.length - tp.bolt_inset
            for x, y in L["bolts"]:
                if (x > 0) == (name == "torso_front"):
                    inside.append(Prim.box((x - rb, min(y, math.copysign(hw, y)), z_lo), (x + rb, max(y, math.copysign(hw, y)), T["lid0"])))
        add = list(p.add)
        if name == "torso_front":                          # 윗가슴 곡면 자리(충돌 형상)
            add.append(Prim.box((T["xf"], -hw + L["Rf"], L["z_b0"]), (T["xf"] + L["bulge"], hw - L["Rf"], T["lid0"])))
        out[name] = Part(p.name, p.link, add, list(p.cut), p.kind, p.printed, p.print_up, p.collide, p.mass, solid,
                         p.note + " / 3.5 초안: 세로 모서리 둥글림·위 모서리·윗가슴 곡면, 윗덮개 볼트 안으로")
    return out


def restyle(P, F, parts) -> dict:
    """이름 → 모양을 바꾼 부품(왼쪽·가운데). 오른쪽은 부르는 쪽에서 거울상."""
    from cad.assemblies import robot as rb
    M = rb.mounts(P)
    by = {p.name: p for p in parts}
    out = {"l_forearm": mitten(P, F, by["l_forearm"]), "l_foot": foot(P, F, M, by["l_foot"])}
    out.update(torso(P, F, M))
    return out
