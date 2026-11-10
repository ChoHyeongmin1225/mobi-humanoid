"""몸통 부품(SPEC 7·8장): 뒤 반쪽, 앞 반쪽, 윗덮개 + 속(OpenCR, 배터리, XIAO·전원 허브) + 어깨 피치 서보 자리.

배치(OpenCR 가로, 단계 2 결정): 가운데 띠(x ±서보 폭/2)에 고관절 요 서보 2개(아래)와 목 팬 서보(위),
그 앞 칸막이(frame.rib, 서보 앞면 나사), 칸막이 앞에 배터리(셀 3개를 좌우로 눕혀 3단), 가운데 띠 뒤에
OpenCR(105 = 좌우, 부품 면이 가운데를 보고 아랫면은 뒤판 받침 위). 어깨 피치 서보는 옆벽 밖에 붙고 아이들러는
옆벽 구멍에 들어간다. 출력은 반쪽마다 바닥을 베드에(벽·칸막이가 서고 지붕이 없다), 윗덮개는 판으로.
"""
from __future__ import annotations

from cad.parts.brackets import disc_cuts, face_cuts
from cad.parts.prim import Part, Prim
from cad.parts.servo_mount import cable_cuts, dims
from cad.assemblies import robot as rb


def layout(P, F) -> dict:
    sw, sl, sd, a, b = dims(P)
    fr, tp, oc = P.frame, P.torso_parts, P.opencr
    gs = fr.gap_static
    cell = P.battery.cell_d_max + 2 * tp.battery_wrap
    x_front = sw / 2 + fr.rib + gs + cell + gs + tp.shell
    stack = oc.top_max + oc.pcb[2] + oc.bottom_max + oc.standoff_gap
    x_back = -(sw / 2 + gs + stack + tp.shell)
    half_w = oc.pcb[0] / 2 + gs + tp.shell
    S, zt = F["S"], F["z_top"]
    g = P.servo.geometry
    return {
        "xf": x_front, "xb": x_back, "hw": half_w, "S": S, "zt": zt,
        "floor0": S + tp.floor_gap, "floor1": S + g.horn.face_z - sd / 2,      # 바닥 윗면 = 요 서보 혼 쪽 면
        "lid0": zt - (g.horn.face_z - sd / 2), "lid1": zt - tp.floor_gap,     # 윗덮개 아랫면 = 팬 서보 혼 쪽 면
        "rib0": sw / 2, "rib1": sw / 2 + fr.rib, "cell": cell,
        "pcb_top": -(sw / 2 + gs + oc.top_max),                              # OpenCR 부품 면(가운데를 봄)
    }


def plate_with_holes(x0, x1, y0, y1, z0, z1, holes, r) -> list:
    """z 방향 판(상자)을 구멍(가운데 (x, y), 반지름 r) 둘레 정사각형을 비우고 상자 여러 개로(충돌 형상용).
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


def _shell_boxes(P, T, x0, x1, F):
    tp = P.torso_parts
    hw = T["hw"]
    r = P.servo.geometry.horn.d / 2 + P.frame.gap
    out = [
        Prim.box((x0, -hw, T["floor0"]), (x1, -hw + tp.shell, T["lid0"])),    # 옆벽(−y)
        Prim.box((x0, hw - tp.shell, T["floor0"]), (x1, hw, T["lid0"])),      # 옆벽(+y)
    ]
    out += plate_with_holes(x0, x1, -hw, hw, T["floor0"], T["floor1"], [(0.0, -F["hy"]), (0.0, F["hy"])], r)   # 바닥
    return out


def _common_cuts(P, F, M, T, x0, x1):
    """요 혼 구멍, 어깨 아이들러 구멍(옆벽), 나눔 나사 구멍."""
    fr, tp = P.frame, P.torso_parts
    e = P.print.fit_clearance
    h = P.servo.geometry.horn
    cut = []
    for s in (-1, 1):
        cut.append(Prim.cyl((0.0, s * F["hy"], 0.0), h.d / 2 + fr.gap, "z", T["floor0"] - e, T["floor1"] + e))
        cut.append(Prim.cyl((0.0, 0.0, F["z_sh"]), tp.shoulder_hole_d / 2, "y",
                            *sorted((s * (T["hw"] - tp.shell - e), s * (T["hw"] + e)))))
    return cut


def lid_bolt_xy(P, T) -> list:
    """윗덮개 나사 자리(x, y): 앞·뒤 벽 안쪽 모서리(어깨 아이들러·OpenCR·배터리를 피함)."""
    tp, m3 = P.torso_parts, P.fasteners_m3
    r = m3.insert.boss_d / 2
    yb = T["hw"] - r
    xs = (T["xb"] + tp.shell + r, T["xf"] - tp.shell - r)
    return [(x, s * yb) for x in xs for s in (-1, 1)]


def _bosses(P, T, x0, x1, insert: bool):
    """앞뒤 반쪽을 잇는 M3(축 x) 보스(가운데 띠, 옆벽에 붙임)와 윗덮개 M3(축 z) 보스."""
    tp, m3 = P.torso_parts, P.fasteners_m3
    r = m3.insert.boss_d / 2
    yb = T["hw"] - r
    zs = (T["floor1"] + tp.bolt_inset, (T["floor1"] + T["lid0"]) / 2)
    add, cut = [], []
    e = P.print.fit_clearance
    for s in (-1, 1):
        for z in zs:
            add.append(Prim.cyl((0.0, s * yb, z), r, "x", x0, x1))
            d = m3.insert.hole_d if insert else m3.clear_d
            cut.append(Prim.cyl((0.0, s * yb, z), d / 2, "x", x0 - e, x1 + e))
    side = 1 if x1 > 0 else -1
    for x, y in lid_bolt_xy(P, T):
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


def back_half(P, F, M) -> Part:
    tp, oc, fr = P.torso_parts, P.opencr, P.frame
    T = layout(P, F)
    x0, x1 = T["xb"], 0.0
    add = _shell_boxes(P, T, x0, x1, F)
    add.append(Prim.box((x0, -T["hw"], T["floor0"]), (x0 + tp.shell, T["hw"], T["lid0"])))       # 뒤벽
    cut = _common_cuts(P, F, M, T, x0, x1)
    ba, bc = _bosses(P, T, -P.servo.body[0] / 2, x1, insert=False)
    add += ba
    cut += bc
    # OpenCR 받침(뒤벽에서 4개, 무도금 Ø4 구멍에 M3)
    L, Wd = oc.pcb[0], oc.pcb[1]
    px, pz = oc.holes.pitch
    zc = T["floor1"] + fr.gap_static + Wd / 2
    x_pcb_back = T["pcb_top"] - oc.pcb[2]
    m3 = P.fasteners_m3
    for sy in (-1, 1):
        for sz in (-1, 1):
            p = (0.0, sy * px / 2, zc + sz * pz / 2)
            add.append(Prim.cyl(p, m3.insert.boss_d / 2, "x", x0 + tp.shell, x_pcb_back))
            # M3를 뒤벽 밖에서 받침·기판까지 넣고 기판 윗면에서 너트(OpenCR 구멍 Ø4.0)
            cut.append(Prim.cyl(p, m3.clear_d / 2, "x", x0 - P.print.fit_clearance, x_pcb_back + P.print.fit_clearance))
    # 포트(뒤벽, OpenCR 위쪽 띠): 충전 USB-C, 주 스위치. OpenCR micro-USB는 +y 옆벽(짧은 변 쪽)
    e = P.print.fit_clearance
    z_port = (zc + Wd / 2 + T["lid0"]) / 2
    for (w, h), y in ((tp.port_usb_c, -P.servo.body[0]), (tp.port_switch, P.servo.body[0])):
        cut.append(Prim.box((x0 - e, y - w / 2, z_port - h / 2), (x0 + tp.shell + e, y + w / 2, z_port + h / 2)))
    w, h = tp.port_opencr_usb
    z_usb = zc - Wd / 2 + oc.usb_from_ports_edge
    xu = T["pcb_top"] + oc.usb_h / 2
    cut.append(Prim.box((xu - w / 2, T["hw"] - tp.shell - e, z_usb - h / 2), (xu + w / 2, T["hw"] + e, z_usb + h / 2)))
    # 통풍 홈(뒤벽)
    v = tp.vent
    for k in range(v.n):
        yk = (k - (v.n - 1) / 2) * v.pitch
        cut.append(Prim.box((x0 - e, yk - v.w / 2, zc - v.l / 2), (x0 + tp.shell + e, yk + v.w / 2, zc + v.l / 2)))
    ca, cc = _c_plate(P, F, M, -1)
    add += ca
    cut += cc
    mirrored = [p.mirror_y() for p in ca]
    add += mirrored
    cut += [p.mirror_y() for p in cc]
    return Part("torso_back", "base_link", add, cut, kind="shell", print_up="+z",
                note="바닥을 베드에. OpenCR 받침 4개, 뒤벽 포트·통풍, 어깨 서보 뒤판")


def front_half(P, F, M) -> Part:
    tp, fr = P.torso_parts, P.frame
    T = layout(P, F)
    x0, x1 = 0.0, T["xf"]
    add = _shell_boxes(P, T, x0, x1, F)
    add.append(Prim.box((x1 - tp.shell, -T["hw"], T["floor0"]), (x1, T["hw"], T["lid0"])))       # 앞벽
    add.append(Prim.box((T["rib0"], -T["hw"], T["floor0"]), (T["rib1"], T["hw"], T["lid0"])))   # 칸막이
    cut = _common_cuts(P, F, M, T, x0, x1)
    ba, bc = _bosses(P, T, x0, P.servo.body[0] / 2, insert=True)
    add += ba
    cut += bc
    for k in ("l_hip_yaw", "r_hip_yaw", "neck_pan"):
        sv = rb.all_mounts(P)[k]
        face = "-x" if sv.base_axis("x")[0] < 0 else "+x"      # base +x(앞)를 보는 STEP 옆면
        cut += face_cuts(P, sv, face, fr.rib, seat=False)
        cut += cable_cuts(P, sv, fr.rib + fr.gap)
    # 칸막이 배선 구멍(가운데 띠 ↔ 배터리 칸)
    e = P.print.fit_clearance
    w, h = tp.port_usb_c
    zc = (T["floor1"] + T["lid0"]) / 2
    cut.append(Prim.box((T["rib0"] - e, -w, zc - h), (T["rib1"] + e, w, zc + h)))
    ca, cc = _c_plate(P, F, M, 1)
    add += ca
    cut += cc
    add += [p.mirror_y() for p in ca]
    cut += [p.mirror_y() for p in cc]
    return Part("torso_front", "base_link", add, cut, kind="shell", print_up="+z",
                note="바닥을 베드에. 칸막이(요·팬 서보 앞면 나사), 배터리 칸, 어깨 서보 앞판")


def top_lid(P, F, M) -> Part:
    tp, m3 = P.torso_parts, P.fasteners_m3
    T = layout(P, F)
    h = P.servo.geometry.horn
    add = plate_with_holes(T["xb"], T["xf"], -T["hw"], T["hw"], T["lid0"], T["lid1"], [(0.0, 0.0)],
                           h.d / 2 + P.frame.gap)
    e = P.print.fit_clearance
    cut = [Prim.cyl((0.0, 0.0, 0.0), h.d / 2 + P.frame.gap, "z", T["lid0"] - e, T["lid1"] + e)]
    for x, y in lid_bolt_xy(P, T):
        cut.append(Prim.cyl((x, y, 0.0), m3.clear_d / 2, "z", T["lid0"] - e, T["lid1"] + e))
    return Part("torso_top", "base_link", add, cut, kind="shell", print_up="+z", note="윗덮개(팬 혼 구멍)")


def inner(P, F, M) -> list:
    """속 부품(출력 안 함): OpenCR, 배터리(P28A 셀 3개 가정), XIAO·전원 허브(질량 예산)."""
    oc, tp, fr = P.opencr, P.torso_parts, P.frame
    T = layout(P, F)
    L, Wd = oc.pcb[0], oc.pcb[1]
    z0 = T["floor1"] + fr.gap_static
    x_top = T["pcb_top"]
    pcb = Part("opencr", "base_link", [Prim.box((x_top - oc.pcb[2] - oc.bottom_max, -L / 2, z0),
                                                (x_top + oc.top_max, L / 2, z0 + Wd))],
               kind="pcb", printed=False, collide=False, mass=P.torso.controller.mass, note="OpenCR 1.0(부품 포함 상자)")
    c = T["cell"]
    from cad.assemblies.skeleton import battery_cells
    n = battery_cells(P)
    bl = P.battery.cell_l_max + 2 * tp.battery_wrap
    bat = Part("battery", "base_link", [Prim.box((T["rib1"] + fr.gap_static, -bl / 2, z0),
                                                 (T["rib1"] + fr.gap_static + c, bl / 2, z0 + n * c))],
               kind="battery", printed=False, collide=False, mass=P.mass_budget_g.battery,
               note="Molicel P28A 3S1P 가정(팩 주문 전)")
    e = P.mass_split_g.electronics
    zm = (T["floor1"] + T["lid0"]) / 2
    sw = P.servo.body[0]
    misc = Part("electronics_misc", "base_link", [Prim.box((-sw / 2, -sw / 2, zm - sw / 2), (sw / 2, sw / 2, zm))],
                kind="pcb", printed=False, collide=False, mass=e.torso_misc + e.cables_torso,
                note="XIAO ESP32S3·전원 허브·스위치·충전 모듈·몸통 배선(질량 예산)")
    return [pcb, bat, misc]


def parts(P, F, M) -> list:
    return [back_half(P, F, M), front_half(P, F, M), top_lid(P, F, M)] + inner(P, F, M)
