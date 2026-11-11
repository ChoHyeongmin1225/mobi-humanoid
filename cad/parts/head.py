"""목·머리 부품(SPEC 5장): 목 브래킷, 머리 트레이, 앞 테, 틸트 브래킷, 폰, 자석.

x 방향(뒤 → 앞): 트레이 뒤판 뒷면 = 폰 뒷유리 − (카메라 돌출 + 뒤 테두리 여유), 뒤판 앞면 = 폰 뒷유리 − (패드 + 여유),
폰, 앞 테(유리 뒤 bezel_depth ~ 유리 앞 bezel_above_glass). 폰 뒷유리 위치는 머리 무게중심이 틸트 축 바로 위에 오게
정한다(SPEC 8장). 폰은 가로, 윗변(앞 카메라)이 로봇 오른쪽(−y), 화면이 앞(+x).

자석(위 두 모서리, 6×3 N52): 폰 외곽선에서 head.magnet.outside_phone_min 이상 떨어지고 둘레 벽이 출력 외피(min_wall_shell) 이상 남게
머리 폭을 넓힌다(높이는 키 한도 때문에 그대로 두고 옆 테두리로 민다).
"""
from __future__ import annotations

import math

from cad.parts.brackets import disc_cuts, face_cuts
from cad.parts.prim import Part, Prim, carve
from cad.parts.servo_mount import cable_cuts, dims


def head_layout(P, F) -> dict:
    """머리 치수(mm): 폭·높이, 가운데 높이, 안쪽 구멍, 자석 자리, x 위치들(폰 뒷유리 기준은 com_shift로 맞춘다)."""
    ph_len, ph_w, ph_t = P.phone.size
    hp = P.head_parts
    gi = P.head.pad_thickness + P.head.clearance
    rm = P.head.magnet.d / 2 + hp.magnet_fit / 2
    wall = P.print.min_wall_shell
    H = P.head.height
    dz = H / 2 - ph_w / 2 - rm - wall                      # 폰 윗변 위로 올릴 수 있는 만큼
    # 자석 자리: 트레이 안쪽 구멍(폰 + 패드·여유) 모서리에서 rm + wall, 폰 외곽선 모서리에서 outside_phone_min + rm 이상
    a = rm + wall
    dy_wall = gi + math.sqrt(max(a ** 2 - max(dz - gi, 0.0) ** 2, 0.0))
    dy_edge = math.sqrt(max((P.head.magnet.outside_phone_min + rm) ** 2 - max(dz, 0.0) ** 2, 0.0))
    dy = max(dy_wall, dy_edge)
    W = P.head.width                                       # v1.3 확정(182.6). 바깥 벽 = W/2 − (자석 가운데 + rm)
    zc = F["head_bottom"] + H / 2
    return {
        "W": W, "H": H, "zc": zc, "gi": gi, "op_w": ph_len + 2 * gi, "op_h": ph_w + 2 * gi,
        "mag_y": ph_len / 2 + dy, "mag_z": zc + ph_w / 2 + dz, "rm": rm,
        # 뒷유리 ~ 뒤판 뒷면 = 카메라 돌출 + 뒤 테두리 여유, 틸트 브래킷 접시머리 M3 아래 PLA가 모자라면 뒤판 전체를 더 두껍게
        "back": gi + max(P.phone.camera.bump + P.head.back_rim_beyond_camera - gi,
                         P.head.tilt_bracket_pla_under_head + csk_depth(P)),
    }


def _x(P, L, x_pb):
    ph_t = P.phone.size[2]
    return {"pb": x_pb, "b": x_pb - L["back"], "bf": x_pb - L["gi"], "s": x_pb + ph_t - P.head_parts.bezel_depth,
            "g": x_pb + ph_t, "f": x_pb + ph_t + P.head.bezel_above_glass}


def tray(P, F, L, X) -> Part:
    hp = P.head_parts
    W, H, zc = L["W"], L["H"], L["zc"]
    ow, oh = L["op_w"], L["op_h"]
    z0, z1 = zc - H / 2, zc + H / 2
    zo0, zo1 = zc - oh / 2, zc + oh / 2
    add = [
        Prim.box((X["b"], -W / 2, z0), (X["bf"], W / 2, z1)),                 # 뒤판
        Prim.box((X["bf"], -W / 2, zo1), (X["s"], W / 2, z1)),                # 위 벽
        Prim.box((X["bf"], -W / 2, z0), (X["s"], W / 2, zo0)),                # 아래 선반
        Prim.box((X["bf"], -W / 2, zo0), (X["s"], -ow / 2, zo1)),             # 왼쪽 끝 벽(로봇 −y, 폰 윗부분)
        Prim.box((X["bf"], ow / 2, zo1 - (1 - hp.right_open) * oh), (X["s"], W / 2, zo1)),   # 오른쪽 끝(유심 모서리만)
    ]
    e = P.print.fit_clearance
    m = hp.window_margin
    cut = [Prim.box((X["b"] - e, -ow / 2 + m, zo0 + hp.window_bottom), (X["bf"] + e, ow / 2 - m, zo1 - m))]
    # 윗변 왼쪽 절반(전원·볼륨) — 벽을 폰에서 띄운다
    y_stop = L["mag_y"] - L["rm"] - P.print.min_wall_shell          # 자석 자리 벽은 남긴다
    cut.append(Prim.box((X["bf"] - e, -y_stop, zo1 - e), (X["s"] + e, 0.0, zo1 + hp.button_gap)))
    # 아래 걸쇠 홈
    hk = hp.hook
    zh = (z0 + zo0) / 2 + hk.catch / 2                     # 홈(혀 + 걸림 턱)이 선반 가운데에 오게
    for sy in (-1, 1):
        cut.append(Prim.box((X["s"] - hk.reach - P.print.fit_clearance, sy * hk.x - hk.w / 2 - P.print.fit_clearance,
                             zh - hk.t / 2 - hk.catch - P.print.fit_clearance),
                            (X["s"] + e, sy * hk.x + hk.w / 2 + P.print.fit_clearance, zh + hk.t / 2 + P.print.fit_clearance)))
    # 자석 자리(앞면, 축 x)
    depth = P.head.magnet.t + hp.magnet_fit
    for sy in (-1, 1):
        cut.append(Prim.cyl((0.0, sy * L["mag_y"], L["mag_z"]), L["rm"], "x", X["s"] - depth, X["s"] + e))
    # 틸트 브래킷 나사(접시머리 M3, 트레이 안쪽에서). 머리 아래 PLA가 tilt_bracket_pla_under_head 이상 남게 뒤로 보강
    m3 = P.fasteners_m3
    zm = zo0 + hp.window_bottom / 2
    for sy in (-1, 1):
        p = (0.0, sy * hp.mount.bolt_dx, zm)
        cut.append(Prim.cyl(p, m3.clear_d / 2, "x", X["b"] - e, X["bf"] + e))
        cut.append(Prim.cone(p, "x", X["bf"] + e, m3.head_d / 2 + e, X["bf"] - csk_depth(P), m3.clear_d / 2))
    return Part("head_tray", "head", add, cut, kind="head", print_up="+x",
                note="뒤판을 베드에. 창·자석 자리·걸쇠 홈은 위로 열린다")


def bezel(P, F, L, X) -> Part:
    hp = P.head_parts
    W, H, zc = L["W"], L["H"], L["zc"]
    ow, oh = L["op_w"], L["op_h"]
    ph_len, ph_w, _ = P.phone.size
    z0, z1 = zc - H / 2, zc + H / 2
    zo0, zo1 = zc - oh / 2, zc + oh / 2
    add = [
        Prim.box((X["s"], -W / 2, zo1), (X["f"], W / 2, z1)),
        Prim.box((X["s"], -W / 2, z0), (X["f"], W / 2, zo0)),
        Prim.box((X["s"], -W / 2, zo0), (X["f"], -ow / 2, zo1)),
        Prim.box((X["s"], ow / 2, zo0), (X["f"], W / 2, zo1)),
    ]
    # 네 모서리 립: 폰 앞 가장자리를 corner_lip_overlap만큼 덮는다(유리 앞)
    lip = P.head.corner_lip_overlap
    c = hp.bezel_corner
    for sy in (-1, 1):
        for sz in (-1, 1):
            ye, ze = sy * ow / 2, zc + sz * oh / 2
            yi, zi = sy * (ph_len / 2 - lip), zc + sz * (ph_w / 2 - lip)
            add.append(Prim.box((X["g"], ye, ze), (X["f"], ye - sy * c, zi)))
            add.append(Prim.box((X["g"], ye, ze), (X["f"], yi, ze - sz * c)))
    # 아래 걸쇠(뒤로 뻗은 혀 + 아래로 걸림 턱)
    hk = hp.hook
    zh = (z0 + zo0) / 2 + hk.catch / 2
    for sy in (-1, 1):
        add.append(Prim.box((X["s"] - hk.reach, sy * hk.x - hk.w / 2, zh - hk.t / 2), (X["s"], sy * hk.x + hk.w / 2, zh + hk.t / 2)))
        add.append(Prim.box((X["s"] - hk.reach, sy * hk.x - hk.w / 2, zh - hk.t / 2 - hk.catch),
                            (X["s"] - hk.reach + hk.t, sy * hk.x + hk.w / 2, zh - hk.t / 2)))
    e = P.print.fit_clearance
    depth = P.head.magnet.t + hp.magnet_fit
    cut = [Prim.cyl((0.0, sy * L["mag_y"], L["mag_z"]), L["rm"], "x", X["s"] - e, X["s"] + depth) for sy in (-1, 1)]
    n = hp.notch
    cut.append(Prim.box((X["s"] - e, -n.w / 2, z1 - n.d), (X["f"] + e, n.w / 2, z1 + e)))
    # 틸트 서보 윗면 쪽 국소 턱(단계 3.4, SPEC v1.5 8장): +25° 정지턱 자세에서 아래 막대 앞·아래 모서리가 서보에서 1.0 넘게 뜨게.
    # 붙이는 상자에서 덜어 내 MJCF 충돌 형상에도 들어간다. 걸쇠·자석·립·손톱 홈과 겹치지 않는 가운데만
    t = hp.tilt_servo_notch
    add = carve(add, Prim.box((X["f"] - t.x, -t.y_half, z0 - e), (X["f"] + e, t.y_half, z0 + t.z)))
    return Part("head_bezel", "head", add, cut, kind="head", print_up="-x",
                note="앞면을 베드에(립이 첫 층). 걸쇠 혀는 위로 선다")


def csk_depth(P) -> float:
    m3 = P.fasteners_m3
    return (m3.head_d - m3.clear_d) / 2                    # 90° 접시머리


def pads(P, F, L, X) -> list:
    """EVA 패드(출력 안 함) — 5장 '닿아도 되는 곳'에만: 아래 선반 2, 윗변 오른쪽 절반 1, 왼쪽 끝 모서리 2, 뒤판 네 모서리.
    윗변 왼쪽 절반(전원·볼륨)과 오른쪽 끝(S펜·스피커·USB-C)에는 두지 않는다."""
    hp, ph = P.head_parts, P.phone
    t = P.head.pad_thickness
    zc, ow, oh = L["zc"], L["op_w"], L["op_h"]
    zo0, zo1 = zc - oh / 2, zc + oh / 2
    pl = hp.pad_len
    x0, x1 = X["bf"], X["s"]
    out = []
    for y in (-hp.hook.x, hp.hook.x):                                         # 아래 선반
        out.append(Prim.box((x0, y - pl / 2, zo0), (x1, y + pl / 2, zo0 + t)))
    out.append(Prim.box((x0, hp.hook.x - pl / 2, zo1 - t), (x1, hp.hook.x + pl / 2, zo1)))   # 윗변 오른쪽 절반
    for z in (zo0 + pl / 2, zo1 - pl / 2):                                    # 왼쪽 끝 모서리
        out.append(Prim.box((x0, -ow / 2, z - hp.pad_corner / 2), (x1, -ow / 2 + t, z + hp.pad_corner / 2)))
    for sy in (-1, 1):                                                       # 뒤판 네 모서리(창 밖)
        for z in (zo0 + pl / 2, zo1 - pl / 2):
            y = sy * (ow / 2 - pl / 2)
            out.append(Prim.box((x0, y - pl / 2, z - hp.pad_corner / 2), (x0 + t, y + pl / 2, z + hp.pad_corner / 2)))
    return [Part("head_pads", "head", out, kind="pad", printed=False, collide=False, mass=0.0,
                 note="EVA 폼 1 mm(사서 붙임)")]


def tilt_bracket(P, F, L, X, M) -> Part:
    fr = P.frame
    pl, dr = fr.plate, fr.disc_r
    hp = P.head_parts
    tilt = M["neck_tilt"]
    g = P.servo.geometry
    zt = F["z_tilt"]
    y_h, y_i = g.horn.face_z, g.idler.face_z                # 틸트 혼은 +y, 아이들러는 −y
    zo0 = L["zc"] - L["op_h"] / 2
    xb = X["b"]
    xm = xb - hp.mount.t
    z_lo = zt + math.sqrt(max((F["near_r"] + fr.sweep_gap) ** 2 - xb ** 2, 0.0))
    z_hi = zo0 + hp.window_bottom
    add = [Prim.box((xm, y_i - pl, z_lo), (xb, y_h + pl, z_hi))]                # 받침판(뒤판 뒤)
    for ya, yb in ((y_h, y_h + pl), (y_i - pl, y_i)):
        add.append(Prim.cyl((0.0, 0.0, zt), dr, "y", ya, yb))
        add.append(Prim.box((xm, ya, zt), (dr, yb, F["head_bottom"] - fr.gap)))
        add.append(Prim.box((xm, ya, F["head_bottom"] - fr.gap), (xb, yb, z_hi)))
    cut = disc_cuts(P, tilt, "horn", pl) + disc_cuts(P, tilt, "idler", pl)
    m3 = P.fasteners_m3
    zm = zo0 + hp.window_bottom / 2
    e = P.print.fit_clearance
    for sy in (-1, 1):
        cut.append(Prim.cyl((0.0, sy * hp.mount.bolt_dx, zm), m3.insert.hole_d / 2, "x", xm - e, xb + e))   # 인서트 자리(뚫음)
    return Part("head_tilt_bracket", "head", add, cut, kind="bracket", print_up="+x",
                note="받침판 뒷면을 베드에. 트레이에 접시머리 M3 2개(받침판 인서트)")


def neck_bracket(P, F, M) -> Part:
    fr = P.frame
    pl = fr.plate
    sw, sl, sd, a, b = dims(P)
    pan, tilt = M["neck_pan"], M["neck_tilt"]
    zt0, zt = F["z_top"], F["z_tilt"]
    hole = max(abs(x) for x, _ in P.servo.geometry.mount_holes.bottom_xz)
    z_hi = zt + hole + fr.hole_margin
    add = [
        Prim.box((-a - pl, -sd / 2, zt0), (b + pl, sd / 2, zt0 + pl)),
        Prim.box((-a - pl, -sd / 2, zt0), (-a, sd / 2, z_hi)),
        Prim.box((b, -sd / 2, zt0), (b + pl, sd / 2, z_hi)),
    ]
    cut = disc_cuts(P, pan, "horn", pl) + face_cuts(P, tilt, "+y", pl) + face_cuts(P, tilt, "-y", pl)
    cut += cable_cuts(P, tilt, pl + fr.gap)
    return Part("neck_bracket", "neck", add, cut, kind="bracket", print_up="+z",
                note="팬 혼 판 + 틸트 서보 앞뒤 끝판. 바닥판을 베드에")


def phone_part(P, F, L, X) -> Part:
    from build123d import Location, Pos
    from cad.parts import phone as phone_mod
    ph_len, ph_w, ph_t = P.phone.size
    add = [Prim.box((X["pb"], -ph_len / 2, L["zc"] - ph_w / 2), (X["g"], ph_len / 2, L["zc"] + ph_w / 2))]

    def solid():
        return Pos(X["pb"] + ph_t / 2, 0.0, L["zc"]) * (phone_mod.mount_location(P) * phone_mod.envelope(P))
    return Part("phone", "head", add, kind="phone", printed=False, mass=P.phone.mass, solid_fn=solid,
                note="맨 폰(개발 중에는 더미 폰)")


def magnets(P, F, L, X) -> list:
    depth = P.head.magnet.t
    r = P.head.magnet.d / 2
    out = []
    for sy in (-1, 1):
        for name, x0, x1 in (("tray", X["s"] - depth, X["s"]), ("bezel", X["s"], X["s"] + depth)):
            out.append(Part(f"magnet_{name}_{'l' if sy > 0 else 'r'}", "head",
                            [Prim.cyl((0.0, sy * L["mag_y"], L["mag_z"]), r, "x", x0, x1)], kind="magnet",
                            printed=False, collide=False, mass=0.0))
    return out


def com_shift(P, F, M) -> float:
    """머리 무게중심 x가 0(틸트 축)이 되는 폰 뒷유리 x."""
    from cad.units import MM3_PER_CM3
    L = head_layout(P, F)
    rho = P.print.density / MM3_PER_CM3
    x_pb = 0.0
    for _ in (0, 1):
        X = _x(P, L, x_pb)
        parts = [tray(P, F, L, X), bezel(P, F, L, X), tilt_bracket(P, F, L, X, M), phone_part(P, F, L, X)]
        mx = m = 0.0
        for p in parts:
            if p.printed:
                fill = P.print.fill.get(p.kind, P.print.fill.bracket)
                for pr in p.add:
                    w = pr.volume() * rho * fill
                    mx += w * pr.center[0]
                    m += w
            else:
                mx += p.mass * p.add[0].center[0]
                m += p.mass
        x_pb -= mx / m
    return x_pb


def parts(P, F, M) -> list:
    L = head_layout(P, F)
    X = _x(P, L, com_shift(P, F, M))
    return [neck_bracket(P, F, M), tray(P, F, L, X), bezel(P, F, L, X), tilt_bracket(P, F, L, X, M),
            phone_part(P, F, L, X)] + magnets(P, F, L, X) + pads(P, F, L, X)
