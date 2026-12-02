"""몸통 부품(SPEC 7·8장, v1.3): 뒤 반쪽, 앞 반쪽, 윗덮개 + 속(OpenCR·커넥터 금지 공간, 배터리, XIAO·전원 허브, 스위치 모듈).

배치
- 가운데 띠(x ±서보 폭/2): 아래 고관절 요 서보 2개, 위 목 팬 서보(몸체 −y 쪽), 가운데 남는 띠에 전원 허브(만능기판)·XIAO.
- 뒤벽 위쪽 띠(OpenCR 위): 충전 모듈(+y), 스위치 모듈 Pololu #2813(가운데 — 강제 끄기 구멍), 주 전원 버튼(−y). SPEC v1.17.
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
from cad.parts import bought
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


def port_z(P, T) -> float:
    """뒤벽 주 전원 버튼 높이: OpenCR 위 끝과 윗덮개 사이 가운데."""
    return (T["zb"] + P.torso.controller.size[1] + T["lid0"]) / 2


def charger_z(P, T) -> float:
    """충전 모듈(과 뒤벽 USB-C 구멍) 가운데 높이: OpenCR 위 끝 + z_gap + 모듈 두께의 절반 — 윗덮개 모서리 보스(아래 끝이 더 위) 밑으로 들어간다."""
    ch = P.torso_parts.charger
    return T["zb"] + P.torso.controller.size[1] + ch.z_gap + ch.size[2] / 2


def board_frame(P, T) -> dict:
    """전원 허브(v0.16, SPEC v1.17 — 만능기판에 스루홀 부품 손납땜, 주문 기판 없음) 자리: 칸막이 뒷면에 세워 네 귀 구멍을 받침 4개(M2 인서트)에 고정.
    부품 면(커넥터)이 뒤를 보고 납땜 면이 칸막이를 본다. 아래 끝은 고관절 요 서보 뒷면 위, 위 끝은 목 팬 서보 아래."""
    hb = P.torso_parts.hub_board
    w, h = hb.n[0] * hb.grid, hb.n[1] * hb.grid
    z0 = T["floor1"] + P.servo.body[2] + hb.z_gap            # 요 서보 뒷면(바닥 + 서보 깊이) 위
    x1 = T["rib0"] - hb.standoff                             # 기판 납땜 면(앞)
    hy, hz = (hb.n[0] - 1) * hb.grid / 2, (hb.n[1] - 1) * hb.grid / 2
    zc = z0 + h / 2
    return {"x0": x1 - hb.t, "x1": x1, "y": w / 2, "z0": z0, "z1": z0 + h, "zc": zc, "hy": hy, "hz": hz,
            "holes": [(sy * hy, zc + sz * hz) for sy in (-1, 1) for sz in (-1, 1)]}


def hub_hole(P, T, col: float, row: float) -> tuple:
    """만능기판 구멍 [열, 행] → base (y, z). 뒤에서 보아 왼쪽 위가 [1, 1]: 열은 −y 쪽으로, 행은 아래로 는다(docs/assembly/hub.yaml과 같은 약속)."""
    B = board_frame(P, T)
    g = P.torso_parts.hub_board.grid
    return B["hy"] - (col - 1) * g, B["zc"] + B["hz"] - (row - 1) * g


def opencr_location(P, T):
    """OpenCR 공식 STEP 좌표계 → base(board_point와 같은 약속: STEP x → +z, y → −y, z → +x)."""
    from build123d import Location, Plane
    return Location(Plane(origin=board_point(P, T, 0.0, 0.0), x_dir=(0, 0, 1), z_dir=(1, 0, 0)))


def battery_center(P, T) -> tuple:
    """배터리 셀 칸 상자의 가운데(base) — 칸막이 앞면·바닥에서 gap_static."""
    sx, _sy, sz, _cell = bought.battery_size(P)
    gs = P.frame.gap_static
    return (T["rib1"] + gs + sx / 2, 0.0, T["floor1"] + gs + sz / 2)


def charger_center(P, T) -> tuple:
    """충전 모듈 좌표계(원점 = 기판 가운데·아랫면, +x 인덕터 쪽) → base(돌리지 않음): 기판 뒤 끝이 뒤벽 안쪽 면에 닿고,
    USB-C 단자 가운데가 뒤벽 USB-C 구멍 가운데(charger.y, charger_z)에 온다 — 단자가 기판 가운데에서 치우친 만큼 기판이 옆으로 간다."""
    ch = P.torso_parts.charger
    uy, uz = bought.charger_usb(P)
    return (T["x_back_in"] + ch.board[0] / 2, ch.y - uy, charger_z(P, T) - uz)


def hub_location(P, T):
    """허브 좌표계(cad/parts/bought.py: X 오른쪽·Y 위·Z 부품 면 바깥) → base: X → −y, Y → +z, Z → −x. 원점 = 기판 가운데·부품 면."""
    from build123d import Location, Plane
    B = board_frame(P, T)
    return Location(Plane(origin=(B["x0"], 0.0, B["zc"]), x_dir=(0, -1, 0), z_dir=(-1, 0, 0)))


def bought_locations(P, F) -> dict:
    """사서 쓰는 부품의 자리: 이름 → 제 좌표계를 base로 옮기는 Location(cad/bought.py가 STEP 자리 표에 쓴다)."""
    from build123d import Pos
    T = layout(P, F)
    hub = hub_location(P, T)
    return {"opencr": opencr_location(P, T), "battery": Pos(*battery_center(P, T)), "power_hub": hub,
            "xiao": hub * bought.xiao_on_hub(P), "charger": Pos(*charger_center(P, T))}


def switch_frame(P, T) -> dict:
    """스위치 모듈(Pololu #2813, SPEC v1.17) 자리: 뒤벽 안쪽에 부품 면이 벽을 보게 세운다. 모듈 좌표 (mx, my, mz) → base: mx → +z, my → +y, mz → −x.
    x_top = 기판 부품 면, x_bot = 기판 뒷면(앞을 봄). 기판 버튼 누름대 가운데(base y, z)와 뒤벽 바깥 면에서 누름대까지 깊이도 돌려준다."""
    sm, c = P.torso_parts.switch_module, P.torso.controller
    x_top = T["x_back_in"] + sm.standoff
    z0 = T["zb"] + c.size[1] + sm.z_gap
    y0 = float(sm.y0)
    by, bz = y0 + sm.button.xy[1], z0 + sm.button.xy[0]
    return {"x_top": x_top, "x_bot": x_top + sm.size[2], "x_comp": x_top - sm.comp_h, "y0": y0, "y1": y0 + sm.size[1], "z0": z0, "z1": z0 + sm.size[0],
            "button": (by, bz), "button_depth": (x_top - sm.button.top_h) - T["xb"],
            "mounts": [(y0 + my, z0 + mx) for mx, my in sm.mount_holes]}


def _board_mounts(P, T):
    """허브(만능기판) 받침 4개(칸막이 뒷면의 가로 원기둥 + M2 나사가 직접 나사산을 내는 구멍 — 인서트 없음)와 배터리 좌우 막이(칸막이 앞면의 세로 살).
    받침을 인서트 굵기(Ø5.8)로 하면 아래 둘이 고관절 요 서보 뒷면 고리와 겹친다(v0.16, 스스로 정한 것 49)."""
    tp = P.torso_parts
    hs = tp.hub_board.screw
    B = board_frame(P, T)
    e = P.print.fit_clearance
    add, cut = [], []
    r = hs.hole_d / 2 + hs.wall
    for y, z in B["holes"]:
        add.append(Prim.cyl((0.0, y, z), r, "x", B["x1"], T["rib0"]))
        cut.append(Prim.cyl((0.0, y, z), hs.hole_d / 2, "x", B["x1"] - e, B["x1"] + hs.depth))
    bs = tp.battery_stop
    half = (P.battery.cell_l_max + 2 * tp.battery_wrap) / 2 + bs.gap
    for sy in (-1, 1):
        ya, yb = sorted((sy * half, sy * (half + P.frame.rib)))
        add.append(Prim.box((T["rib1"], ya, T["floor1"]), (T["rib1"] + bs.depth, yb, bs.z1)))
    return add, cut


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
    """앞뒤 반쪽을 맞추는 보스(축 x, 가운데 띠, 옆벽 안)와 윗덮개 M3(축 z) 보스.

    v0.16(단계 5-1): 축 x 보스는 M3 나사 대신 평행 핀(torso_parts.split_dowel) 자리다 — 나사 머리가 OpenCR 부품 면 바로 앞(뒤 반쪽 보스 뒤 끝)에
    있어 뒤에서도 앞(배터리 칸)에서도 공구가 닿지 않았다. 핀은 앞 반쪽(insert=True 쪽)에 눌러 박고 뒤 반쪽은 미끄럼 끼움. 반쪽을 당겨 잡는 것은
    윗덮개 M3 4개와 양쪽 반쪽에 걸친 어깨 피치 서보(앞·뒤 판 나사 8개씩)·고관절 요 서보(끝면 나사 2개씩)."""
    tp, m3 = P.torso_parts, P.fasteners_m3
    r = m3.insert.boss_d / 2
    yb = T["hw"] - r
    zs = (T["floor1"] + tp.floor_boss_dz, (T["floor1"] + T["lid0"]) / 2)   # 아래 보스: 요 서보 끝면 나사 머리 자리 아래
    add, cut = [], []
    e = P.print.fit_clearance
    dw = tp.split_dowel
    side_x = 1 if x1 > 0 else -1
    for s in (-1, 1):
        for z in zs:
            add.append(Prim.cyl((0.0, s * yb, z), r, "x", x0, x1))
            d = dw.d + (dw.press if insert else P.print.fit_clearance)
            a, b = sorted((-side_x * e, side_x * (dw.length / 2 + dw.extra)))
            cut.append(Prim.cyl((0.0, s * yb, z), d / 2, "x", a, b))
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
    # 뒤벽 포트(OpenCR 위쪽 띠): 충전 USB-C(+y 쪽 — 충전 모듈이 목 팬 서보 옆 빈 곳으로 들어간다), 주 전원 버튼(−y 쪽). 통풍 홈
    z_port = port_z(P, T)
    w, h = tp.port_usb_c
    y, zc = tp.charger.y, charger_z(P, T)
    cut.append(Prim.box((x0 - e, y - w / 2, zc - h / 2), (x0 + tp.shell + e, y + w / 2, zc + h / 2)))
    # v0.16(단계 5-1): 주 전원 버튼 = 뒷벽 안쪽 면에 붙이는 택트 스위치 — 누름대가 뒷벽 구멍과 같은 면이라 뒤로 누워도 눌리지 않는다. 양옆 세로 살이 몸통을 잡는다
    bt = tp.button
    yb = -P.servo.body[0]
    cut.append(Prim.cyl((0.0, yb, z_port), bt.hole_d / 2, "x", x0 - e, x0 + tp.shell + e))
    for sgn in (-1, 1):
        ya, yc = sorted((yb + sgn * (bt.body[0] / 2 + e), yb + sgn * (bt.body[0] / 2 + e + bt.rail_t)))
        add.append(Prim.box((x0 + tp.shell, ya, z_port - bt.body[1] / 2), (x0 + tp.shell + bt.body[2], yc, z_port + bt.body[1] / 2)))
    # v0.16(SPEC v1.17): 스위치 모듈(Pololu #2813) 받침 2개(가운데 GND 큰 구멍 자리, M2 열압입 인서트)와 강제 끄기 구멍(기판 버튼 누름대 앞)
    sm, ins = tp.switch_module, P.fasteners.m2_insert
    S = switch_frame(P, T)
    for y, z in S["mounts"]:
        add.append(Prim.cyl((0.0, y, z), ins.hole_d / 2 + ins.wall_min, "x", x0 + tp.shell, S["x_top"]))
        cut.append(Prim.cyl((0.0, y, z), ins.hole_d / 2, "x", S["x_top"] - ins.length - ins.hole_extra_depth, S["x_top"] + e))
    cut.append(Prim.cyl((0.0, S["button"][0], S["button"][1]), sm.force_off_hole_d / 2, "x", x0 - e, x0 + tp.shell + e))
    v = tp.vent
    zc = T["zb"] + c.size[1] / 2
    for k in range(v.n):
        yk = (k - (v.n - 1) / 2) * v.pitch
        cut.append(Prim.box((x0 - e, yk - v.w / 2, zc - v.l / 2), (x0 + tp.shell + e, yk + v.w / 2, zc + v.l / 2)))
    ca, cc = _c_plate(P, F, M, -1)
    add += ca + [p.mirror_y() for p in ca]
    cut += cc + [p.mirror_y() for p in cc]
    return Part("torso_back", "base_link", add, cut, kind="shell", print_up="+z",
                note="바닥을 베드에. OpenCR 받침 4개(부품 면이 앞), 요 서보 옆 블록, 뒤벽 포트·통풍, 스위치 모듈 받침 2개·강제 끄기 구멍, 어깨 서보 뒤판")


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
    bw = tp.bulkhead_window                                  # v0.16: 칸막이 배선 창 — 배터리 칸 위쪽(팩·BMS 위)으로 허브의 배터리 선이 나간다
    cut.append(Prim.box((T["rib0"] - e, bw.y[0], bw.z[0]), (T["rib1"] + e, bw.y[1], bw.z[1])))
    ca, cc = _c_plate(P, F, M, 1)
    add += ca + [p.mirror_y() for p in ca]
    cut += cc + [p.mirror_y() for p in cc]
    sa, sc = _shelf_inner(P, T)                              # v0.15 어깨 선반 창·받침턱·벽기둥
    add += sa + [p.mirror_y() for p in sa]
    cut += sc + [p.mirror_y() for p in sc]
    ma, mc = _board_mounts(P, T)                             # v0.16 허브(만능기판) 받침·배터리 막이
    add += ma
    cut += mc
    if bool(tp.get("front_access_holes", False)):            # v0.16 선택: 칸막이 서보 나사 12개의 공구 구멍(앞벽) — 기본은 없음
        for k in ("l_hip_yaw", "r_hip_yaw", "neck_pan"):
            sv = rb.all_mounts(P)[k]
            face = "-x" if sv.base_axis("x")[0] < 0 else "+x"
            for q in face_holes(P, sv, face):
                cut.append(Prim.cyl(q, tp.access_hole_d / 2, "x", x1 - tp.shell - e, x1 + e))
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
    loc = bought_locations(P, F)
    out = [Part("opencr", "base_link", [env], kind="pcb", printed=False, collide=False, mass=c.mass,
                solid_fn=lambda: loc["opencr"] * bought.opencr(P),
                note="OpenCR 1.0 — 모양은 공식 STEP REV H에서 잰 외곽(기판 + 커넥터·헤더·큰 콘덴서), 붙이는 상자는 부품 포함 + 실측 전 여유")]
    for name, box in keepouts(P, T).items():
        out.append(Part(f"keepout_{name}", "base_link", [box], kind="keepout", printed=False, collide=False, mass=0.0,
                        note="짝 플러그 + 케이블 굽힘 금지 공간"))
    cell = T["cell"]
    sw = P.servo.body[0]
    from cad.assemblies.skeleton import battery_cells
    n = battery_cells(P)
    bl = P.battery.cell_l_max + 2 * tp.battery_wrap
    z0 = T["floor1"] + fr.gap_static
    out.append(Part("battery", "base_link", [Prim.box((T["rib1"] + fr.gap_static, -bl / 2, z0),
                                                      (T["rib1"] + fr.gap_static + cell, bl / 2, z0 + n * cell))],
                    kind="battery", printed=False, collide=False, mass=P.mass_budget_g.battery,
                    solid_fn=lambda: loc["battery"] * bought.battery(P),
                    note="Molicel P28A 3S1P, 1열 3단(팩 주문 그림 기준) — 모양은 수축 튜브로 감싼 최대 외곽 + 맨 위 BMS 자리, 붙이는 상자는 셀 칸"))
    # v0.16(SPEC v1.17): 전원 허브 = 만능기판(스루홀 손납땜)을 칸막이 뒷면에 세운다 — 포트는 뒤로 꽂는다(금지 공간 = 짝 플러그 + 굽힘)
    pb = tp.hub_board
    B = board_frame(P, T)
    hb = Prim.box((B["x0"], -B["y"], B["z0"]), (B["x1"], B["y"], B["z1"]))
    out.append(Part("power_hub", "base_link", [hb], kind="pcb", printed=False, collide=False, mass=pb.mass,
                    solid_fn=lambda: loc["power_hub"] * bought.hub(P),
                    note="전원 허브(만능기판 26 × 9 구멍에 스루홀 부품 손납땜 — 주문 기판 없음): JST B3B-EH-A 7, XIAO 소켓, 버튼 다이오드 2, OFF 풀다운, 16 AWG 버스선"))
    cols = sorted(pb.ports.values())
    ya, _ = hub_hole(P, T, cols[0] - 1, 1)
    yb, _ = hub_hole(P, T, cols[-1] + 1, 1)
    _, zt_ = hub_hole(P, T, 1, min(pb.port_rows.values()) - pb.port_body_rows)
    _, zb_ = hub_hole(P, T, 1, max(pb.port_rows.values()) + pb.port_body_rows)
    out.append(Part("keepout_hub_ports", "base_link",
                    [Prim.box((B["x0"] - pb.port_keepout, min(ya, yb), min(zt_, zb_)), (B["x0"], max(ya, yb), max(zt_, zb_)))],
                    kind="keepout", printed=False, collide=False, mass=0.0, note="허브 포트 7개의 짝 플러그 + 케이블 굽힘"))
    # XIAO: 소켓 두 줄 위 — 핀 줄 가운데가 hub_board.xiao_center, 긴 쪽이 좌우. v0.17: 공식 3D 모델 치수 + 핀 헤더 받침만큼 소켓 위로 뜬다.
    # 붙이는 상자 = 외곽 형상의 범위(USB-C가 기판 밖으로 나온 것까지)
    yc, zc_ = hub_hole(P, T, *pb.xiao_center)
    x_ant, x_usb, xhw, xth = bought.xiao_extent(P)
    sgn = -bought.xiao_usb_sign()                            # 허브 X(오른쪽 = base −y)에서 USB-C가 왼쪽이면 base +y 쪽
    ya, yb = sorted((yc + sgn * x_ant, yc + sgn * x_usb))
    x_bot = B["x0"] - pb.header_h - tp.xiao.header_spacer    # XIAO 아랫면
    xb = Prim.box((x_bot - xth, ya, zc_ - xhw), (x_bot, yb, zc_ + xhw))
    out.append(Part("xiao", "base_link", [xb], kind="pcb", printed=False, collide=False, mass=0.0,
                    solid_fn=lambda: loc["xiao"] * bought.xiao(P),
                    note="XIAO ESP32S3(허브의 핀 소켓에 꽂음 — 질량은 허브에). 모양은 Seeed 공식 3D 모델에서 잰 외곽(기판 + USB-C + 차폐 캔)"))
    # v0.16(SPEC v1.17): 스위치 모듈(Pololu #2813) — 뒤벽 안쪽, 부품 면이 벽을 본다. 정밀 형상은 공식 STEP(있을 때)
    sm = tp.switch_module
    S = switch_frame(P, T)
    mb = Prim.box((S["x_comp"], S["y0"], S["z0"]), (S["x_bot"], S["y1"], S["z1"]))
    out.append(Part("switch_module", "base_link", [mb], kind="pcb", printed=False, collide=False, mass=sm.mass,
                    solid_fn=lambda S=S, sm=sm, mb=mb: _switch_solid(P, S, mb),
                    note="주 전원 스위치 모듈 Pololu #2813(Big Pushbutton Power Switch with Reverse Voltage Protection, HP) — 가운데 GND 큰 구멍 2개로 뒤벽 받침에 고정"))
    out.append(Part("keepout_switch_wires", "base_link",
                    [Prim.box((S["x_bot"], S["y0"], S["z0"]), (S["x_bot"] + sm.wire_keepout, S["y1"], S["z1"]))],
                    kind="keepout", printed=False, collide=False, mass=0.0, note="스위치 모듈 뒷면에 납땜한 선이 꺾이는 공간"))
    # 충전 모듈: 뒤벽 USB-C 구멍 안쪽, 목 팬 서보 옆(+y). 붙이는 상자 = 예약 공간(판매처 표기 크기 — 구멍 자리·두께는 구매 뒤 실측),
    # 정밀 형상 = 사용자가 준 모델에서 잰 외곽을 USB-C가 구멍 가운데에 오게 놓은 것(v0.17)
    ch = tp.charger
    zc = charger_z(P, T)
    cb = Prim.box((T["x_back_in"], ch.y - ch.size[1] / 2, zc - ch.size[2] / 2), (T["x_back_in"] + ch.size[0], ch.y + ch.size[1] / 2, zc + ch.size[2] / 2))
    out.append(Part("charger", "base_link", [cb], kind="pcb", printed=False, collide=False, mass=ch.mass,
                    solid_fn=lambda: loc["charger"] * bought.charger(P),
                    note="USB-C PD 충전 모듈(IP2369 45 W 2S~6S, 3셀로 맞춤) — 모양은 사용자가 준 모델에서 잰 외곽(기판 + USB-C + 인덕터 + 콘덴서), "
                         "붙이는 상자는 예약 공간(판매처 표기 크기). 받침은 모듈 실측 뒤(사용자 확인 목록)"))
    eg = tp.electronics_g
    out.append(Part("electronics_misc", "base_link",
                    [Prim.box((-sw / 2, -sw / 2, B["z0"]), (sw / 2 - pb.standoff - pb.t, sw / 2, B["z0"] + pb.t))],
                    kind="pcb", printed=False, collide=False, mass=sum(float(v) for v in eg.values()),
                    note="퓨즈·홀더, 택트·폰 감지 스위치, 몸통 배선(XT30·MR30·신호 커넥터 포함), 배터리 누름 패드(항목별 어림 — params torso_parts.electronics_g)"))
    return out


def _switch_solid(P, S, box):
    """스위치 모듈 정밀 형상: Pololu 공식 STEP(vendor/pololu)을 뒤벽 자리로 옮긴 것. 파일이 없으면 상자."""
    from build123d import Location, Plane, import_step
    from cad import ROOT
    path = ROOT / P.torso_parts.switch_module.step_file
    if not path.exists():
        return box.solid()
    loc = Location(Plane(origin=(S["x_bot"], S["y0"], S["z0"]), x_dir=(0, 0, 1), z_dir=(-1, 0, 0)))   # mx → +z, mz → −x, my → +y
    return loc * import_step(str(path))


def parts(P, F, M) -> list:
    return [back_half(P, F, M), front_half(P, F, M), top_lid(P, F, M)] + shoulder_shelves(P, F) + inner(P, F, M)
