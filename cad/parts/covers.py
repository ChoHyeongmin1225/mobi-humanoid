"""단계 3.5 외장(초안): 팔·다리 덮개와 손·몸통·머리 모양 바꿈 — 사용자 지시 '외장 추가'(docs/DECISIONS.md 2026-11-11).

덮개는 링크 브래킷에 붙는 얇은 판(벽 print.min_wall_shell)이다. 왼쪽만 만들고 오른쪽은 거울상. 관절이 돌 때 다른 링크
부품이 지나가는 곳을 피해 자리를 정했고(다른 링크·겹 덮개와 틈 = stop_check.servo_gap_min), cad/stage35.py가 관절마다 훑어 확인한다.

- 고관절 앞(l_hip_front_cover, 고관절 롤 링크): 고관절 피치 서보 앞판 앞. 허벅지 옆판 사이(y), 위 = 롤 링크 정지턱 아래,
  아래 = 허벅지 가로대가 도는 반지름 안. 허벅지 링크는 이 서보를 돌아 움직이므로 허벅지에 붙인 앞 덮개는 둘 자리가 없다.
- 허벅지 바깥(l_thigh_cover): 고관절·무릎 혼 판 원 사이. 정강이 덮개보다 한 겹 바깥(무릎을 접으면 정강이 덮개가 안쪽으로 지나감).
- 정강이 바깥(l_shin_cover): 무릎 혼 판 원 아래 ~ 발목 혼 판 원 위. 앞 끝 = 정강이 옆판 앞 끝(발끝을 올리면 발목 롤 서보가
  그 앞을 지나감). 정강이 앞은 무릎 서보 상자(덮지 않음)와 발목 롤 서보가 도는 자리라 덮개가 없다.
- 위팔·아래팔 ㄱ자 덮개(l_upper_arm_cover, l_forearm_cover): 앞 판 + 바깥 판. 어깨 롤·팔꿈치 축이 모두 x라 앞 판을 팔 부품
  가장 앞(x)보다 앞에 두면 어느 각도에서도 겹치지 않는다(위팔 앞 판, 그 앞에 아래팔 앞 판 — 두 겹). 바깥 판은 y 방향이라
  팔꿈치가 돌면 서로 지나가므로 팔꿈치 축 위·아래로 나누고, 위팔 바깥 판 위 끝은 팔을 옆으로 들 때 어깨 위를 지나가게 낮춘다.
관절의 혼 판 원은 드러낸다(지시: 관절 브래킷·혼은 refs처럼 보여도 된다). 붙임(나사 2개·클립)은 사용자 확인 뒤 그린다.
"""
from __future__ import annotations

import math

from build123d import Axis, Box, Cylinder, Pos, Rot, Sphere, chamfer, fillet

from cad.parts.prim import XYZ, Part, Prim, union
from cad.parts.servo_mount import dims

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


def _panel(P, name, link, prim, normal, print_up, note, r_lo=None, r_hi=None) -> Part:
    cv = P.covers
    r_lo = cv.corner_r if r_lo is None else r_lo
    r_hi = cv.corner_r if r_hi is None else r_hi
    eps = P.stop_fillet.eps
    return Part(name, link, [prim], kind="cover", print_up=print_up,
                solid_fn=lambda: rounded_panel(prim, normal, r_lo, r_hi, eps), note=note)


def hip_front(P, F, parts) -> Part:
    """고관절 피치 서보 앞(롤 링크에 붙음). 허벅지가 돌 때 지나가는 것: 옆판(이 덮개 y 밖), 가로대(반지름 r_in 바깥)."""
    fr = P.frame
    t = P.print.min_wall_shell
    sw = P.servo.body[0]
    x0 = sw / 2 + fr.plate + fr.gap                    # 롤 링크 앞판 바깥 면 + 틈
    x1 = x0 + t
    tlo, thi = bbox(parts, "l_thigh")
    g = P.stop_check.servo_gap_min
    y0, y1 = tlo[1] + fr.plate_xm + g, thi[1] - fr.plate_xm - g       # 허벅지 옆판 사이
    roll = next(q for q in parts if q.name == "l_hip_roll_link")
    above = [pr.bounds()[0][2] for pr in roll.add
             if pr.bounds()[1][0] > x0 and pr.bounds()[0][1] < y1 and pr.bounds()[1][1] > y0 and pr.bounds()[0][2] >= 0]
    z1 = (min(above) if above else bbox(parts, "l_hip_roll_link")[1][2]) - fr.gap   # 롤 링크 정지턱(축 위 앞 덮개) 아래
    zc = F["far_r"] + fr.sweep_gap                     # 허벅지 가로대 윗면 깊이(leg.thigh와 같은 식)
    r_in = math.hypot(P.thigh.cross_x0, zc)            # 가로대가 도는 가장 안쪽 반지름
    z0 = -math.sqrt((r_in - P.stop_check.servo_gap_min) ** 2 - x1 ** 2)
    prim = Prim.box((x0, y0, z0), (x1, y1, z1))
    return _panel(P, "l_hip_front_cover", "l_hip_roll_link", prim, "x", "-x",
                  "고관절 피치 서보 앞(롤 링크 앞판에 붙임). 바깥 면을 베드에")


def leg_sides(P, F, parts, x_front) -> list:
    """허벅지(바깥 겹)·정강이(안쪽 겹) 바깥 덮개. 두 겹이라 무릎을 120°까지 접어도 서로 지나간다."""
    fr, cv = P.frame, P.covers
    t = P.print.min_wall_shell
    g = P.stop_check.servo_gap_min
    y_face = max(bbox(parts, "l_thigh")[1][1], bbox(parts, "l_shin")[1][1])   # 허벅지·정강이 판 바깥 면
    ys0 = y_face + g
    yt0 = ys0 + t + g
    ring = fr.disc_r + fr.gap                          # 혼 판 원은 드러낸다
    xb = -(fr.disc_r + cv.overhang)
    thigh = Prim.box((xb, yt0, F["knee"] + ring), (x_front, yt0 + t, -ring))
    shin = Prim.box((xb, ys0, F["ankle"] + ring), (P.shin.web_x1, ys0 + t, F["knee"] - ring))
    return [
        _panel(P, "l_thigh_cover", "l_thigh", thigh, "y", "-y", "허벅지 바깥(혼 판 원 사이), 바깥 면을 베드에"),
        _panel(P, "l_shin_cover", "l_shin", shin, "y", "-y",
               "정강이 바깥(앞 끝 = 발목 옆판 앞 끝 — 발끝 올림에서 발목 롤 서보가 앞을 지나감), 바깥 면을 베드에"),
    ]


def _shell(P, name, link, panels, print_up, note) -> Part:
    """판 여러 장(각 (상자, 두께 방향, 아래 반지름, 위 반지름))을 한 부품으로(ㄱ자 덮개). 충돌 형상은 상자들."""
    eps = P.stop_fillet.eps
    prims = [pr for pr, *_ in panels]
    return Part(name, link, prims, kind="cover", print_up=print_up, note=note,
                solid_fn=lambda: union(pr.solid() if pr.kind == "cyl" else rounded_panel(pr, n, rl, rh, eps)
                                       for pr, n, rl, rh in panels))


def arm_covers(P, F, parts) -> list:
    """위팔·아래팔 ㄱ자 덮개(앞 판 + 바깥 판). 앞 판은 팔 부품 가장 앞(x)보다 앞이라 어떤 각도에서도 겹치지 않고, 바깥 판까지
    넓혀 모서리에서 만난다. 바깥 판은 팔꿈치가 돌 때 서로 지나가므로 팔꿈치 축 위(위팔)·아래(아래팔)로 나눈다."""
    fr, cv = P.frame, P.covers
    t = P.print.min_wall_shell
    g = P.stop_check.servo_gap_min
    names = ("l_shoulder", "l_upper_arm", "l_forearm")
    bbs = {n: bbox(parts, n) for n in names}
    x_arm = max(bbs[n][1][0] for n in names)           # 팔 부품(정지턱 포함) 가장 앞
    y_arm = max(bbs[n][1][1] for n in names)           # 가장 바깥(어깨 롤 서보·어깨 윗판이 돌아도 이 안)
    yr, zs, ze = F["y_roll"], F["z_sh"], F["z_el"]
    ro = fr.disc_r + cv.overhang
    hw = P.arm.hand_width / 2
    _, _, _, _, b = dims(P)
    z_wrist = ze - b - fr.plate                        # 아래팔 아랫판 아랫면(손목 위)
    ux0 = x_arm + g
    fx0 = ux0 + t + g                                  # 아래팔 앞 판은 위팔 앞 판 앞 한 겹
    oy0 = y_arm + g
    oy1 = oy0 + t
    cr = cv.corner_r
    # 위팔 바깥 판 뒤 끝: 팔을 옆으로 정지턱(165°)까지 들면 바깥 판이 윗덮개 어깨 막이(바깥 끝이 어깨 바깥 면 근처인 상자들) 바깥을
    # 지나가므로 그 상자들 앞 끝 + 틈에서 자른다
    top = next(q for q in parts if q.name == "torso_top")
    guard = [pr.bounds()[1][0] for pr in top.add if pr.bounds()[1][1] >= F["y_face"] - cv.overhang]
    xb_ua = max([bbs["l_upper_arm"][0][0] - cv.overhang] + [x + g for x in guard])
    # 위팔 앞 판: 팔꿈치 축 위는 바깥 판까지 넓힌 판(위 안쪽 모서리 = 어깨 롤 축 둘레), 축 아래는 팔꿈치 축 둘레 원만 —
    # 아래팔 바깥 판(축에서 반지름 bbox 밖)이 팔꿈치가 돌 때 이 판 층(x)을 지나가므로 축 아래로 바깥까지 내려오면 겹친다
    ua = [(Prim.box((ux0, yr - ro, ze), (ux0 + t, oy1, zs + ro)), "x", 0, ro),
          (Prim.cyl((0.0, yr, ze), ro, "x", ux0, ux0 + t), "x", 0, 0),
          (Prim.box((xb_ua, oy0, ze + cv.arm_outer_above_elbow),
                    (ux0 + t, oy1, zs - cv.arm_outer_below_shoulder)), "y", cr, cr)]
    fa = [(Prim.box((fx0, yr - hw, z_wrist), (fx0 + t, oy1, ze + hw)), "x", cr, hw),        # 위 안쪽 모서리 = 팔꿈치 축 둘레
          (Prim.box((bbs["l_forearm"][0][0] - cv.overhang, oy0, z_wrist),
                    (fx0 + t, oy1, ze - cv.forearm_outer_below_elbow)), "y", cr, cr)]
    return [
        _shell(P, "l_upper_arm_cover", "l_upper_arm", ua, "-x",
               "위팔 ㄱ자 덮개: 앞 판(혼·아이들러 판 원을 덮음) + 바깥 판(팔꿈치 축 위 ~ 어깨 롤 축 아래 — 팔을 옆으로 들 때 어깨 위를 지나감). "
               "앞 판 바깥 면을 베드에(바깥 판은 벽으로 선다 — 팔꿈치 원이 베드 위에 있어 오버행 없음)"),
        _shell(P, "l_forearm_cover", "l_forearm", fa, "-x",
               "아래팔 ㄱ자 덮개: 앞 판(위팔 앞 판 앞 한 겹, 위 끝은 팔꿈치 축 둘레) + 바깥 판(팔꿈치 축 아래). 앞 판 바깥 면을 베드에"),
    ]


def parts(P, F, all_parts) -> list:
    """왼쪽 덮개(오른쪽은 부르는 쪽에서 거울상). all_parts = 정지턱이 붙은 부품 목록(robot.part_list)."""
    hip = hip_front(P, F, all_parts)
    x_front = hip.add[0].bounds()[1][0]
    return [hip, *leg_sides(P, F, all_parts, x_front), *arm_covers(P, F, all_parts)]


# ------------------------------------------------------------------ 모양 바꿈(손·몸통·머리)
def _with_solid(p: Part, fn, note: str) -> Part:
    return Part(p.name, p.link, list(p.add), list(p.cut), p.kind, p.printed, p.print_up, p.collide, p.mass, fn,
                (p.note + " / " if p.note else "") + note)


def mitten(P, F, forearm: Part) -> Part:
    """아래팔·손 한 덩어리 그대로, 손만 둥근 장갑: 세로 모서리 둥글림 + 아래 둘레 45° 모따기(손끝을 베드에, 서포트 없이) +
    앞·안쪽 엄지. 정지턱은 원래처럼 구멍을 판 뒤에 더한다."""
    from cad.parts.stops import stop_prims
    cv = P.covers.mitten
    eps = P.stop_fillet.eps
    extra = stop_prims(P, forearm.name)
    hand = next(pr for pr in forearm.add if pr.kind == "box" and abs(pr.bounds()[0][2] - F["fingertip"]) < eps)
    body = [pr for pr in forearm.add if pr is not hand and pr not in extra]

    def solid():
        lo, hi = hand.bounds()
        hb = Pos(*hand.center) * Box(*hand.size)
        hb = fillet(hb.edges().filter_by(Axis.Z), cv.plan_r)
        hb = chamfer(hb.faces().sort_by(Axis.Z)[0].edges(), P.arm_parts.hand_chamfer)
        thumb = Pos(hi[0] + cv.thumb_out - cv.thumb_r, lo[1] + cv.thumb_r, lo[2] + cv.thumb_z * (hi[2] - lo[2])) * Sphere(cv.thumb_r)
        s = union([*(pr.solid() for pr in body), hb, thumb])
        for c in forearm.cut:
            s = s - c.solid()
        return union([s, *(pr.solid() for pr in extra)])
    return _with_solid(forearm, solid, "3.5 초안: 둥근 장갑 손(엄지)")


def _round_corners(solid, corners, R, z0, z1, ring_t=None, ring_z=None, cuts=()):
    """세로(z) 모서리 둥글림. corners = [(호 가운데 x, y, 바깥 x 부호, 바깥 y 부호)]. 모서리 상자 안은 반지름 R 안만 남기고,
    ring_t를 주면 ring_z 높이에 두께 ring_t의 둥근 벽을 채운 뒤 cuts(구멍)를 다시 판다."""
    h = z1 - z0
    zm = (z0 + z1) / 2
    for cx, cy, sx, sy in corners:
        box = Pos(cx + sx * R / 2, cy + sy * R / 2, zm) * Box(R, R, h)
        keep = solid & box & (Pos(cx, cy, zm) * Cylinder(R, h))
        solid = solid - box + keep
        if ring_t:
            ra, rb = ring_z
            rh, rm = rb - ra, (ra + rb) / 2
            ring = (Pos(cx, cy, rm) * Cylinder(R, rh)) - (Pos(cx, cy, rm) * Cylinder(R - ring_t, rh))
            solid = solid + (ring & (Pos(cx + sx * R / 2, cy + sy * R / 2, rm) * Box(R, R, rh)))
    for c in cuts:
        solid = solid - c.solid()
    return solid


def round_torso(P, F, part: Part) -> Part:
    """몸통 세로 모서리 둥글림(torso_parts.fillet). 앞 반쪽 모서리 벽은 하중 벽 두께, 뒤는 바깥벽 두께로 다시 채운다."""
    from cad.parts import torso
    T = torso.layout(P, F)
    R, hw = P.torso_parts.fillet, T["hw"]
    xs = {"torso_front": (T["xf"],), "torso_back": (T["xb"],), "torso_top": (T["xf"], T["xb"])}[part.name]
    corners = [(x - math.copysign(R, x), sy * (hw - R), math.copysign(1, x), sy) for x in xs for sy in (-1, 1)]
    plate = part.name == "torso_top"
    z0, z1 = (T["lid0"], T["lid1"]) if plate else (T["floor0"], T["lid0"])
    t = T["wall_load"] if part.name == "torso_front" else P.torso_parts.shell
    e = P.print.fit_clearance

    def solid():
        if plate:                                  # 윗덮개: 판만(어깨 막이는 모서리 상자 밖)
            return _round_corners(part.solid, corners, R, z0 - e, z1 + e)
        base = union(pr.solid() for pr in part.add)    # 반쪽: 구멍 파기 전에 둥글리고 둥근 벽을 채운 뒤 구멍을 한 번에
        return _round_corners(base, corners, R, z0 - e, z1 + e, t, (z0, z1), part.cut)
    return _with_solid(part, solid, "3.5 초안: 세로 모서리 둥글림")


def round_head(P, F, part: Part, front_edge: bool) -> Part:
    """머리 테·트레이 바깥 네 모서리(앞에서 본 yz) 둥글림. 반지름 = 머리 끝 ~ 자석 가운데(자석 자리 벽이 그대로 남는 최대).
    앞 테는 앞면 바깥 둘레도 bezel_edge_r로(되면). 폰 고정 형상(주머니·걸쇠·자석·버튼 여유)은 그대로."""
    from cad.parts import head
    L = head.head_layout(P, F)
    W, H, zc = L["W"], L["H"], L["zc"]
    R = min(W / 2 - L["mag_y"], zc + H / 2 - L["mag_z"])
    eps = P.stop_fillet.eps

    def solid():
        s = part.solid
        bb = s.bounding_box()
        x0, x1 = bb.min.X, bb.max.X
        xm, xl = (x0 + x1) / 2, x1 - x0 + 2 * eps
        for sy in (-1, 1):
            for sz in (-1, 1):
                cy, cz = sy * (W / 2 - R), zc + sz * (H / 2 - R)
                box = Pos(xm, cy + sy * R / 2, cz + sz * R / 2) * Box(xl, R, R)
                cyl = Pos(xm, cy, cz) * Rot(0, 90, 0) * Cylinder(R, xl)
                s = s - box + (s & box & cyl)
        if front_edge:
            r = P.covers.bezel_edge_r
            ny = P.head_parts.tilt_servo_notch.y_half + r
            for keep_bottom in (True, False):
                es = [ed for ed in s.edges() if abs(ed.center().X - x1) < eps
                      and abs(ed.bounding_box().max.X - ed.bounding_box().min.X) < eps
                      and (abs(ed.center().Y) > W / 2 - R - eps or ed.center().Z > zc + H / 2 - R - eps
                           or (keep_bottom and ed.center().Z < zc - H / 2 + R + eps and abs(ed.center().Y) > ny))]
                try:
                    return fillet(es, r)
                except Exception:              # 아래 모서리(틸트 서보 턱 옆)에서 실패하면 위·옆만
                    continue
        return s
    return _with_solid(part, solid, "3.5 초안: 바깥 모서리 둥글림")


def restyle(P, F, parts) -> dict:
    """이름 → 모양을 바꾼 부품(왼쪽·가운데). 오른쪽 아래팔은 부르는 쪽에서 거울상."""
    by = {p.name: p for p in parts}
    out = {"l_forearm": mitten(P, F, by["l_forearm"])}
    for n in ("torso_front", "torso_back", "torso_top"):
        out[n] = round_torso(P, F, by[n])
    out["head_bezel"] = round_head(P, F, by["head_bezel"], front_edge=True)
    out["head_tray"] = round_head(P, F, by["head_tray"], front_edge=False)
    return out
