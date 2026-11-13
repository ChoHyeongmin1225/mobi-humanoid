"""몸통 부품(SPEC 7·8장, v1.3): 뒤 반쪽, 앞 반쪽, 윗덮개 + 속(OpenCR·커넥터 금지 공간, 배터리, XIAO·전원 허브).

배치
- 가운데 띠(x ±서보 폭/2): 아래 고관절 요 서보 2개, 위 목 팬 서보(몸체 −y 쪽), 가운데 남는 띠에 전원 허브·XIAO.
- 앞: 칸막이(서보 앞면 나사) → 배터리 칸(셀 3개 1열 3단, 셀 축 좌우) → 앞벽.
- 뒤: OpenCR(105 = 좌우, 75 = 위아래). 부품 면이 가운데를 보고 TTL·RS485 포트 긴 변이 위, 뒤벽 받침 4개에 M3.
  쓰는 커넥터(전원 입력 Deans, 허브로 가는 TTL 1, XIAO UART, micro-USB)는 짝 플러그 + 케이블 굽힘을 금지 공간으로 두고,
  위로 꽂는 것은 가운데 띠의 빈 곳으로 들어간다. 뒤 반쪽을 떼면 OpenCR이 같이 빠지고 부품 면(커넥터)이 열린 쪽을 본다.
- 고관절 요 서보(다리 하중)는 두 면으로 잡는다: 앞 칸막이(앞면 나사 4) + 옆벽 블록(가까운 끝면 나사 2, 앞·뒤 반쪽에 하나씩).
  하중이 지나는 칸막이·옆벽(가운데 띠와 앞쪽)·블록은 print.min_wall_servo_mount 이상.
출력은 반쪽마다 바닥을 베드에(벽·칸막이가 서고 지붕이 없다), 윗덮개는 판으로.
"""
from __future__ import annotations

from cad.assemblies import robot as rb
from cad.parts.brackets import face_cuts
from cad.parts.prim import Part, Prim
from cad.parts.servo_mount import cable_cuts, dims, face_holes


def layout(P, F) -> dict:
    sw, sl, sd, a, b = dims(P)
    fr, tp, oc, c = P.frame, P.torso_parts, P.opencr, P.torso.controller
    gs = fr.gap_static
    cell = P.battery.cell_d_max + 2 * tp.battery_wrap
    x_front = sw / 2 + fr.rib + gs + cell + gs + tp.shell
    x_t = -(sw / 2 + gs + c.above_board + c.envelope_margin)          # OpenCR 부품 면(기판 윗면)
    x_bot = x_t - c.board_t
    x_back_in = x_bot - (c.below_board + c.envelope_margin) - oc.standoff_gap
    x_back = x_back_in - tp.shell
    S, zt = F["S"], F["z_top"]
    g = P.servo.geometry
    floor1 = S + g.horn.face_z - sd / 2
    return {
        "xf": x_front, "xb": x_back, "x_back_in": x_back_in, "hw": c.size[0] / 2 + gs + tp.shell, "S": S, "zt": zt,
        "floor0": S + tp.floor_gap, "floor1": floor1,
        "lid0": zt - (g.horn.face_z - sd / 2), "lid1": zt - tp.floor_gap,
        "rib0": sw / 2, "rib1": sw / 2 + fr.rib, "cell": cell,
        "pcb_top": x_t, "pcb_bot": x_bot, "zb": floor1 + gs,
        "wall_load": P.print.min_wall_servo_mount,
    }


def board_point(P, T, xs, ys, zs=0.0):
    """OpenCR STEP 좌표 → base: STEP x(75 쪽, +x = 포트 긴 변) → +z, STEP y → −y, STEP z(부품 면 법선) → +x."""
    oc = P.opencr
    y_mid = (oc.board_y[0] + oc.board_y[1]) / 2
    return (T["pcb_top"] + zs, -(ys - y_mid), T["zb"] + (xs - oc.board_x[0]))


def board_box(P, T, xr, yr, zr):
    a = board_point(P, T, xr[0], yr[0], zr[0])
    b = board_point(P, T, xr[1], yr[1], zr[1])
    return Prim.box(a, b)


def keepouts(P, T) -> dict:
    """쓰는 커넥터의 금지 공간(짝 플러그 + 케이블 굽힘), base 좌표 상자."""
    out = {}
    for name, k in P.opencr.connectors.items():
        if k.entry == "top":
            out[name] = board_box(P, T, k.x, k.y, (0.0, k.mated + k.bend))
        else:      # 짧은 변(STEP +y) 밖으로 꽂음 → base −y 쪽. 플러그 몸통이 단자보다 크니 단자 둘레로 넓힌다
            w = P.opencr.usb_plug
            cx = (k.x[0] + k.x[1]) / 2
            out[name] = board_box(P, T, (cx - w[0] / 2, cx + w[0] / 2), (k.y[1], k.y[1] + k.mated + k.bend),
                                  (P.opencr.usb_h / 2 - w[1] / 2, P.opencr.usb_h / 2 + w[1] / 2))
    return out


def plate_with_holes(x0, x1, y0, y1, z0, z1, holes, r) -> list:
    """z 방향 판을 구멍(가운데 (x, y), 반지름 r) 둘레 정사각형을 비우고 상자 여러 개로(충돌 형상용).
    실제 둥근 구멍은 빼는 형상으로 따로 판다."""
    out = []
    xs = sorted({x0, x1} | {min(max(c, x0), x1) for hx, _ in holes for c in (hx - r, hx + r)})
    ys = sorted({y0, y1} | {min(max(c, y0), y1) for _, hy in holes for c in (hy - r, hy + r)})
    for xa, xb in zip(xs, xs[1:]):
        for ya, yb in zip(ys, ys[1:]):
            if xb - xa <= 0 or yb - ya <= 0:
                continue
            xm, ym = (xa + xb) / 2, (ya + yb) / 2
            if any(abs(xm - hx) < r and abs(ym - hy) < r for hx, hy in holes):
                continue
            out.append(Prim.box((xa, ya, z0), (xb, yb, z1)))
    return out


def _walls(P, T, F, x0, x1):
    """옆벽 2장(하중 구간은 두껍게)과 바닥."""
    tp, fr = P.torso_parts, P.frame
    hw = T["hw"]
    xl = -P.servo.body[0] / 2 - fr.gap_static          # 이보다 앞(가운데 띠·앞쪽)은 하중 벽
    out = []
    for s in (-1, 1):
        for a, b in ((x0, min(x1, xl)), (max(x0, xl), x1)):
            if b <= a:
                continue
            t = T["wall_load"] if a >= xl else tp.shell
            ya, yb = sorted((s * hw, s * (hw - t)))
            out.append(Prim.box((a, ya, T["floor0"]), (b, yb, T["lid0"])))
    r = P.servo.geometry.horn.d / 2 + fr.gap
    out += plate_with_holes(x0, x1, -hw, hw, T["floor0"], T["floor1"], [(0.0, -F["hy"]), (0.0, F["hy"])], r)
    return out


def cable_hole_x(P) -> float:
    """몸통 바닥·뚜껑 케이블 구멍 x: 서보 몸체(축 ±폭/2) 바로 뒤."""
    return -(P.servo.body[0] / 2 + P.cables.hole_d / 2 + P.print.loose_clearance)


def _floor_cuts(P, F, T):
    fr, tp = P.frame, P.torso_parts
    e = P.print.fit_clearance
    h = P.servo.geometry.horn
    cut = []
    cb = P.cables
    xc = cable_hole_x(P)
    for s in (-1, 1):
        cut.append(Prim.cyl((0.0, s * F["hy"], 0.0), h.d / 2 + fr.gap, "z", T["floor0"] - e, T["floor1"] + e))
        # v0.7 다리 케이블 구멍(고관절 가지 + 정강이 가지 두 가닥): 요 축 뒤, 요 서보 몸체 바로 옆
        cut.append(Prim.cyl((xc, s * F["hy"], 0.0), cb.hole_d / 2, "z", T["floor0"] - e, T["floor1"] + e))
        cut.append(Prim.cyl((0.0, 0.0, F["z_sh"]), tp.shoulder_hole_d / 2, "y",
                            *sorted((s * (T["hw"] - T["wall_load"] - e), s * (T["hw"] + e)))))
    return cut


def _yaw_blocks(P, F, T, front: bool):
    """고관절 요 서보 가까운 끝면(구멍 2개 중 이 반쪽 것) ↔ 옆벽 블록. 나사는 옆벽 구멍으로 밖에서 넣는다."""
    fr = P.frame
    add, cut = [], []
    e = P.print.fit_clearance
    for k in ("l_hip_yaw", "r_hip_yaw"):
        sv = rb.all_mounts(P)[k]
        for p in face_holes(P, sv, "+y"):
            if (p[0] > 0) != front:
                continue
            s = 1 if p[1] > 0 else -1
            y_face = p[1]
            y_wall = s * (T["hw"] - T["wall_load"])
            m = fr.hole_margin
            add.append(Prim.box((p[0] - m, y_face, p[2] - m), (p[0] + m, y_wall, p[2] + m)))
            ya, yb = sorted((y_face - s * e, s * (T["hw"] + e)))
            cut.append(Prim.cyl(p, fr.frame_hole_d / 2, "y", ya, yb))
            ya, yb = sorted((y_face + s * fr.frame_seat, s * (T["hw"] + e)))
            cut.append(Prim.cyl(p, fr.cbore_d / 2, "y", ya, yb))
    return add, cut


def lid_bolt_xy(P, T, bolts=None) -> list:
    """윗덮개 나사 자리(x, y): 앞·뒤 벽 안쪽 모서리(어깨 아이들러·OpenCR 금지 공간·배터리를 피함)."""
    if bolts is not None:                                   # 외장 초안(둥근 모서리)이 안쪽으로 옮긴 자리
        return list(bolts)
    tp, m3 = P.torso_parts, P.fasteners_m3
    r = m3.insert.boss_d / 2
    yb = T["hw"] - r
    xs = (T["xb"] + tp.shell + r, T["xf"] - tp.shell - r)
    return [(x, s * yb) for x in xs for s in (-1, 1)]


def _bosses(P, T, x0, x1, insert: bool, bolts=None):
    """앞뒤 반쪽을 잇는 M3(축 x) 보스(가운데 띠, 옆벽 안)와 윗덮개 M3(축 z) 보스."""
    tp, m3 = P.torso_parts, P.fasteners_m3
    r = m3.insert.boss_d / 2
    yb = T["hw"] - r
    zs = (T["floor1"] + tp.floor_boss_dz, (T["floor1"] + T["lid0"]) / 2)   # 아래 보스: 요 서보 끝면 나사 머리 자리 아래
    add, cut = [], []
    e = P.print.fit_clearance
    for s in (-1, 1):
        for z in zs:
            add.append(Prim.cyl((0.0, s * yb, z), r, "x", x0, x1))
            d = m3.insert.hole_d if insert else m3.clear_d
            cut.append(Prim.cyl((0.0, s * yb, z), d / 2, "x", x0 - e, x1 + e))
    side = 1 if x1 > 0 else -1
    for x, y in lid_bolt_xy(P, T, bolts):
        if (x > 0) == (side > 0):
            add.append(Prim.cyl((x, y, 0.0), r, "z", T["lid0"] - m3.insert.length - tp.bolt_inset, T["lid0"]))
            cut.append(Prim.cyl((x, y, 0.0), m3.insert.hole_d / 2, "z", T["lid0"] - m3.insert.length, T["lid0"] + e))
    return add, cut


def _c_plate(P, F, M, side_x):
    """어깨 피치 서보 앞(side_x=+1) 또는 뒤(−1) 판(왼쪽 몸통 옆, 오른쪽은 거울)."""
    fr = P.frame
    sw, sl, sd, a, b = dims(P)
    sv = M["l_shoulder_pitch"]
    T = layout(P, F)
    hole_far = min(y for y, _ in P.servo.geometry.mount_holes.side_yz)
    y_out = sv.origin[1] + max(abs(z) for _, z in P.servo.geometry.mount_holes.side_yz) + fr.hole_margin
    x0, x1 = sorted((side_x * sw / 2, side_x * (sw / 2 + fr.plate)))
    z0, z1 = F["z_sh"] + hole_far - fr.hole_margin, F["z_sh"] + a
    add = [Prim.box((x0, T["hw"] - P.torso_parts.shell, z0), (x1, y_out, z1))]
    face = "-x" if side_x > 0 else "+x"       # 어깨 피치 서보 STEP −x 면 = base +x(앞)
    cut = face_cuts(P, sv, face, fr.plate) + cable_cuts(P, sv, fr.plate + fr.gap)
    return add, cut


def _shelf_on(P) -> bool:
    return "shoulder_shelf" in P and bool(P.shoulder_shelf.get("enabled", True))


def _shelf_z(P):
    """선반 평판 아랫면·윗면 z."""
    bx = [(tuple(lo), tuple(hi)) for lo, hi in P.shoulder_shelf.plate]
    return min(lo[-1] for lo, _ in bx), max(hi[-1] for _, hi in bx)


def _shelf_screw_xy(P, T):
    """벽기둥 인서트·혀 나사 자리(x, y) — 벽기둥 가운데."""
    ps = P.shoulder_shelf.post
    return (T["rib1"] + ps.x1) / 2, (ps.y[0] + ps.y[1]) / 2


def _shelf_inner(P, T):
    """어깨 선반(v0.15, SPEC v1.15 8장 어깨)의 몸통 앞 반쪽 쪽 형상(왼쪽 — 오른쪽은 거울): 옆벽 창(혀가 지나는 구멍), 칸막이 앞·뒤 면
    받침턱 계단(혀 밑 — 선반 끝이 위로 밀리면 혀 끝이 여기를 누른다), 앞 주머니 벽기둥 + M3 인서트(선반 끝이 아래로 눌릴 때 나사가 잡는다)."""
    if not _shelf_on(P):
        return [], []
    sh, m3 = P.shoulder_shelf, P.fasteners_m3
    e = P.print.fit_clearance
    z0, z1 = _shelf_z(P)
    add, cut = [], []
    for xa, xb in sh.window_x:
        cut.append(Prim.box((xa, T["hw"] - T["wall_load"] - e, z0 - sh.window_clear), (xb, T["hw"] + e, z1 + sh.window_clear)))
    lg = sh.ledge
    n = int(lg.steps)
    st = lg.w / n
    for k in range(1, n + 1):                              # 계단: 아래 단이 좁다(출력 때 한 단씩 st만 내민다)
        w = st * k
        za, zb = z0 - st * (n - k + 1), z0 - st * (n - k)
        add.append(Prim.box((T["rib0"] - w, lg.y[0], za), (T["rib0"], lg.y[1], zb)))     # 칸막이 뒤 면(가운데 띠)
        add.append(Prim.box((T["rib1"], lg.y[0], za), (T["rib1"] + w, lg.y[1], zb)))     # 칸막이 앞 면(앞 주머니)
    ps = sh.post                                           # 벽기둥(몸통 바닥 ~ 혀 밑): 위는 인서트 자리 굵기, 아래는 갈비 — 사이는 계단(출력 때 한 단씩만 내민다)
    yc, hb, hr = (ps.y[0] + ps.y[1]) / 2, (ps.y[1] - ps.y[0]) / 2, ps.rib_w / 2
    zb = z0 - ps.boss_h
    add.append(Prim.box((T["rib1"], yc - hb, zb), (ps.x1, yc + hb, z0)))
    sp = (hb - hr) / n
    for k in range(1, n):
        add.append(Prim.box((T["rib1"], yc - hr - sp * (n - k), zb - sp * k), (ps.x1, yc + hr + sp * (n - k), zb - sp * (k - 1))))
    add.append(Prim.box((T["rib1"], yc - hr, T["floor1"]), (ps.x1, yc + hr, zb - sp * (n - 1))))
    cx, cy = _shelf_screw_xy(P, T)
    cut.append(Prim.cyl((cx, cy, 0.0), m3.insert.hole_d / 2, "z", z0 - m3.insert.length, z0 + e))
    return add, cut


def shoulder_shelves(P, F) -> list:
    """어깨 롤 안쪽 정지턱 선반(v0.15): 따로 출력하는 두께 5 평판(왼쪽)과 거울(오른쪽) — 둘 다 몸통(base_link)에 끼워 나사 하나로 잡는다.
    위팔 가로판 안쪽 모서리가 끝면에 닿아 판이 면 안 누름으로 받는다. 형상은 params shoulder_shelf.plate(충돌 형상 그대로)."""
    if not _shelf_on(P):
        return []
    T = layout(P, F)
    e = P.print.fit_clearance
    z0, z1 = _shelf_z(P)
    add = [Prim.box(tuple(lo), tuple(hi)) for lo, hi in P.shoulder_shelf.plate]
    cx, cy = _shelf_screw_xy(P, T)
    cut = [Prim.cyl((cx, cy, 0.0), P.fasteners_m3.clear_d / 2, "z", z0 - e, z1 + e)]
    bv = P.shoulder_shelf.get("end_bevel")
    solid_fn = None
    if bv and float(bv.deg) > 0:
        def solid_fn(add=tuple(add), cut=tuple(cut), bv=bv):
            return _shelf_solid(add, cut, float(bv.deg), float(bv.contact_z))
    left = Part("l_shoulder_shelf", "base_link", add, cut, kind="bracket", print_up="-z", solid_fn=solid_fn,
                note="어깨 롤 안쪽 정지턱 선반(평판). 윗면을 베드에 눕혀 출력(서포트 0, 굽힘·누름이 층 안). 몸통 앞 반쪽 옆벽 창으로 혀 2개를 밀어 넣고 "
                     "앞 주머니 벽기둥에 M3 나사 하나. 끝면은 기울임(아래 모서리가 더 나옴)")
    return [left, left.mirror("r_shoulder_shelf", "base_link")]


def _shelf_solid(add, cut, deg: float, contact_z: float):
    """선반 평판 고체(STL): 끝 상자(첫 상자)의 끝면을 deg만큼 기울인다 — 닿는 높이 contact_z에서 상자 끝면과 같은 y, 아래 모서리가 더 나오고
    위 모서리는 들어간다(면이 바깥·위를 본다). 충돌 형상은 상자 그대로."""
    import math
    from build123d import Box, Pos, Rot
    from cad.parts.prim import union
    tip = add[0]
    (x0, y0, za), (x1, y1, zb) = tip.bounds()
    t = zb - za
    tn = math.tan(math.radians(deg))
    y_bot = y1 + (contact_z - za) * tn                      # 아래 모서리(더 나옴)
    long_tip = Prim.box((x0, y0, za), (x1, y_bot, zb))
    s = union([long_tip.solid()] + [p.solid() for p in add[1:]])
    w = 2 * t                                               # 깎는 상자: 기울인 면 바깥쪽을 덮는다
    ny, nz = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    c = ((x0 + x1) / 2, y1 + ny * w / 2, contact_z + nz * w / 2)
    s = s - Pos(*c) * Rot(deg, 0, 0) * Box(2 * (x1 - x0), w, 2 * w)
    for q in cut:
        s = s - q.solid()
    return s


def back_half(P, F, M, bolts=None) -> Part:
    tp, oc, fr, c = P.torso_parts, P.opencr, P.frame, P.torso.controller
    T = layout(P, F)
    x0, x1 = T["xb"], 0.0
    add = _walls(P, T, F, x0, x1)
    add.append(Prim.box((x0, -T["hw"], T["floor0"]), (x0 + tp.shell, T["hw"], T["lid0"])))       # 뒤벽
    cut = _floor_cuts(P, F, T)
    ba, bc = _bosses(P, T, -P.servo.body[0] / 2, x1, insert=False, bolts=bolts)
    add += ba
    cut += bc
    ya, yc = _yaw_blocks(P, F, T, front=False)
    add += ya
    cut += yc
    # OpenCR 받침 4개(M3를 뒤벽 밖에서 받침·기판까지, 너트는 부품 면)
    m3 = P.fasteners_m3
    e = P.print.fit_clearance
    hx = [oc.board_x[0] + oc.hole_inset, oc.board_x[1] - oc.hole_inset]
    hy = [oc.board_y[0] + oc.hole_inset, oc.board_y[1] - oc.hole_inset]
    for xs in hx:
        for ys in hy:
            p = board_point(P, T, xs, ys)
            add.append(Prim.cyl(p, m3.insert.boss_d / 2, "x", T["x_back_in"], T["pcb_bot"]))
            cut.append(Prim.cyl(p, m3.clear_d / 2, "x", x0 - e, T["pcb_bot"] + e))
    # 옆벽: 짧은 변 밖으로 나온 전원 스위치·DC 잭(+y), micro-USB 플러그(−y) 자리
    for name, k in oc.edge_parts.items():
        lo, hi = board_box(P, T, k.x, k.y, k.z).grow(fr.gap).bounds()
        cut.append(Prim.box((lo[0], lo[1], lo[2]), (hi[0], max(hi[1], T["hw"] + e), hi[2])))
    lo, hi = keepouts(P, T)["micro_usb"].grow(fr.gap).bounds()
    cut.append(Prim.box((lo[0], -T["hw"] - e, lo[2]), (hi[0], -T["hw"] + tp.shell + e, hi[2])))
    # 뒤벽 포트(OpenCR 위쪽 띠): 충전 USB-C, 주 스위치. 통풍 홈
    z_port = (T["zb"] + c.size[1] + T["lid0"]) / 2
    for (w, h), y in ((tp.port_usb_c, -P.servo.body[0]), (tp.port_switch, P.servo.body[0])):
        cut.append(Prim.box((x0 - e, y - w / 2, z_port - h / 2), (x0 + tp.shell + e, y + w / 2, z_port + h / 2)))
    v = tp.vent
    zc = T["zb"] + c.size[1] / 2
    for k in range(v.n):
        yk = (k - (v.n - 1) / 2) * v.pitch
        cut.append(Prim.box((x0 - e, yk - v.w / 2, zc - v.l / 2), (x0 + tp.shell + e, yk + v.w / 2, zc + v.l / 2)))
    ca, cc = _c_plate(P, F, M, -1)
    add += ca + [p.mirror_y() for p in ca]
    cut += cc + [p.mirror_y() for p in cc]
    return Part("torso_back", "base_link", add, cut, kind="shell", print_up="+z",
                note="바닥을 베드에. OpenCR 받침 4개(부품 면이 앞), 요 서보 옆 블록, 뒤벽 포트·통풍, 어깨 서보 뒤판")


def front_half(P, F, M, bolts=None) -> Part:
    tp, fr = P.torso_parts, P.frame
    T = layout(P, F)
    x0, x1 = 0.0, T["xf"]
    add = _walls(P, T, F, x0, x1)
    add.append(Prim.box((x1 - tp.shell, -T["hw"], T["floor0"]), (x1, T["hw"], T["lid0"])))       # 앞벽
    add.append(Prim.box((T["rib0"], -T["hw"], T["floor0"]), (T["rib1"], T["hw"], T["lid0"])))   # 칸막이
    cut = _floor_cuts(P, F, T)
    ba, bc = _bosses(P, T, x0, P.servo.body[0] / 2, insert=True, bolts=bolts)
    add += ba
    cut += bc
    ya, yc = _yaw_blocks(P, F, T, front=True)
    add += ya
    cut += yc
    for k in ("l_hip_yaw", "r_hip_yaw", "neck_pan"):
        sv = rb.all_mounts(P)[k]
        face = "-x" if sv.base_axis("x")[0] < 0 else "+x"      # base +x(앞)를 보는 STEP 옆면
        cut += face_cuts(P, sv, face, fr.rib, seat=False)
        cut += cable_cuts(P, sv, fr.rib + fr.gap)
    e = P.print.fit_clearance
    w, h = tp.port_usb_c
    zc = (T["floor1"] + T["lid0"]) / 2
    cut.append(Prim.box((T["rib0"] - e, -w, zc - h), (T["rib1"] + e, w, zc + h)))     # 칸막이 배선 구멍
    ca, cc = _c_plate(P, F, M, 1)
    add += ca + [p.mirror_y() for p in ca]
    cut += cc + [p.mirror_y() for p in cc]
    sa, sc = _shelf_inner(P, T)                              # v0.15 어깨 선반 창·받침턱·벽기둥
    add += sa + [p.mirror_y() for p in sa]
    cut += sc + [p.mirror_y() for p in sc]
    return Part("torso_front", "base_link", add, cut, kind="shell", print_up="+z",
                note="바닥을 베드에. 칸막이(요·팬 서보 앞면 나사), 요 서보 옆 블록, 배터리 칸, 어깨 서보 앞판")


def top_lid(P, F, M, bolts=None) -> Part:
    m3 = P.fasteners_m3
    T = layout(P, F)
    h = P.servo.geometry.horn
    add = plate_with_holes(T["xb"], T["xf"], -T["hw"], T["hw"], T["lid0"], T["lid1"], [(0.0, 0.0)],
                           h.d / 2 + P.frame.gap)
    e = P.print.fit_clearance
    cut = [Prim.cyl((0.0, 0.0, 0.0), h.d / 2 + P.frame.gap, "z", T["lid0"] - e, T["lid1"] + e)]
    cut.append(Prim.cyl((cable_hole_x(P), 0.0, 0.0), P.cables.hole_d / 2, "z", T["lid0"] - e, T["lid1"] + e))   # v0.7 목 케이블
    for x, y in lid_bolt_xy(P, T, bolts):
        cut.append(Prim.cyl((x, y, 0.0), m3.clear_d / 2, "z", T["lid0"] - e, T["lid1"] + e))
    return Part("torso_top", "base_link", add, cut, kind="shell", print_up="+x",
                note="윗덮개(팬 혼 구멍) + 어깨 피치 막이. 뒤 끝을 베드에 세워 출력(단계 3.4: 막이가 덮개 위아래로 걸쳐 눕히면 덮개 두 면 — 팬 서보·몸통에 닿는 아랫면, 볼트 자리 윗면 — 에 서포트가 생긴다. 세우면 서포트 0, 막이 기둥·팔 힘이 층 안)")


def inner(P, F, M) -> list:
    """속 부품(출력 안 함): OpenCR(부품 포함 + 여유), 커넥터 금지 공간, 배터리, 전원 허브·XIAO, 몸통 배선 질량."""
    oc, tp, fr, c = P.opencr, P.torso_parts, P.frame, P.torso.controller
    T = layout(P, F)
    m = c.envelope_margin
    env = board_box(P, T, oc.board_x, oc.board_y, (-c.board_t - c.below_board - m, c.above_board + m))
    out = [Part("opencr", "base_link", [env], kind="pcb", printed=False, collide=False, mass=c.mass,
                note="OpenCR 1.0(부품 포함 + 실측 전 여유)")]
    for name, box in keepouts(P, T).items():
        out.append(Part(f"keepout_{name}", "base_link", [box], kind="keepout", printed=False, collide=False, mass=0.0,
                        note="짝 플러그 + 케이블 굽힘 금지 공간"))
    cell = T["cell"]
    from cad.assemblies.skeleton import battery_cells
    n = battery_cells(P)
    bl = P.battery.cell_l_max + 2 * tp.battery_wrap
    z0 = T["floor1"] + fr.gap_static
    out.append(Part("battery", "base_link", [Prim.box((T["rib1"] + fr.gap_static, -bl / 2, z0),
                                                      (T["rib1"] + fr.gap_static + cell, bl / 2, z0 + n * cell))],
                    kind="battery", printed=False, collide=False, mass=P.mass_budget_g.battery,
                    note="Molicel P28A 3S1P, 1열 3단(팩 주문 그림 기준)"))
    # 전원 허브·XIAO: 가운데 띠의 요 서보 아이들러 위 ~ 팬 서보 아이들러 아래
    g = P.servo.geometry
    z_lo = T["S"] + g.horn.face_z - g.idler.cap_top_z + fr.gap_static
    hub, xiao = tp.hub, tp.xiao
    sw = P.servo.body[0]
    hb = Prim.box((-hub.size[0] / 2, -sw / 2 - hub.size[1] / 2, z_lo),
                  (hub.size[0] / 2, -sw / 2 + hub.size[1] / 2, z_lo + hub.size[2]))
    out.append(Part("power_hub", "base_link", [hb], kind="pcb", printed=False, collide=False, mass=0.0,
                    note="전원 허브(직접 만드는 기판, 단계 4). 포트는 위로"))
    lo, hi = hb.bounds()
    out.append(Part("keepout_hub_ports", "base_link",
                    [Prim.box((lo[0], lo[1], hi[2]), (hi[0], hi[1], hi[2] + hub.port_keepout))],
                    kind="keepout", printed=False, collide=False, mass=0.0))
    xb = Prim.box((-xiao.size[0] / 2, sw / 2 - xiao.size[1], z_lo), (xiao.size[0] / 2, sw / 2, z_lo + xiao.size[2]))
    out.append(Part("xiao", "base_link", [xb], kind="pcb", printed=False, collide=False, mass=0.0, note="XIAO ESP32S3"))
    e = P.mass_split_g.electronics
    out.append(Part("electronics_misc", "base_link",
                    [Prim.box((-sw / 2, -sw / 2, z_lo), (sw / 2, sw / 2, z_lo + hub.size[2]))],
                    kind="pcb", printed=False, collide=False, mass=e.torso_misc + e.cables_torso,
                    note="XIAO·전원 허브·스위치·충전 모듈·몸통 배선(질량 예산)"))
    return out


def parts(P, F, M) -> list:
    return [back_half(P, F, M), front_half(P, F, M), top_lid(P, F, M)] + shoulder_shelves(P, F) + inner(P, F, M)
