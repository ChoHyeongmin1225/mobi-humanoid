"""목·머리 부품(SPEC v1.9 5장 MagSafe 받침, v1.11 단계 3.5 스켈레톤 그대로): 목 브래킷, 틸트 브래킷, 받침판(자석 링 모듈 홈·폰 감지 스위치 자리),
아래 받침(막대 + 패드 팔, 세로 홈 + 손나사로 높이), 폰(가장 큰 대상 폰), 링 모듈·마찰 패드·받침 패드(사서 붙임).
머리 뒤 덮개는 없다(v1.10 — 받침판·아래 받침·틸트 브래킷이 그대로 머리 뒤 모양).

자리(영점 자세, base 좌표, 설계 폰 = 가장 큰 대상 폰 phone.envelope_max)
- 받침판 가운데(링 중심)는 설계 폰 가운데. 받침판 앞면 + 마찰 패드(head.friction_pad) = 폰 뒷면.
- 폰 아래 끝(받침 패드 윗면) 높이: 틸트 숙임 정지턱(범위 + stage2_checks.stop_margin)에서 폰 아래 앞 모서리가 틸트 서보 윗면과
  stop_check.servo_gap_min 넘게 떨어지는 가장 낮은 곳(키를 늘리지 않게). 목 높이(몸통 윗면 + neck.height)보다 낮지는 않게.
- 폰 앞뒤 자리: 머리 무게중심(폰 + 받침 부품)이 틸트 축(x = 0) 위에 오게(5장 — 틸트 서보 토크를 작게).
- 아래 받침 막대는 폰 뒤(틸트 브래킷 받침 뒤), 폰 아래 끝보다 위에 있고, 링 중심에서 좌우 head.rest_pads.x 자리 팔만 내려와
  폰 아래 끝을 받친다 — 정면에서는 폰과 패드 두 개 끝만 보인다. 높이는 막대 혀의 세로 홈 + 손나사(head.rest_height_range),
  부품 목록에는 설계 폰(가운데 맞춤) 자리로 둔다. 다른 폰은 rest_shift()만큼 올린다.
- 받침판·아래 받침·틸트 브래킷은 정면에서 가장 작은 대상 폰(가운데 맞춤) 뒤에 숨는다(cad/stage36 hidden_check).
"""
from __future__ import annotations

import math

from cad.parts import phone as phone_mod
from cad.parts.brackets import disc_cuts, face_cuts
from cad.parts.prim import Part, Prim
from cad.parts.servo_mount import body_prim, cable_cuts, dims


def csk_depth(P) -> float:
    m3 = P.fasteners_m3
    return (m3.head_d - m3.clear_d) / 2                    # 90° 접시머리


def rest_height(P, which: str = "max") -> float:
    """링 중심 ~ 받침 패드 윗면(폰 아래 끝): 폰을 링 가운데에 맞출 때 = 폰 폭 / 2, rest_height_range 안으로."""
    lo, hi = P.head.rest_height_range
    return min(max(phone_mod.size(P, which)[1] / 2, lo), hi)


def rest_shift(P, which: str) -> float:
    """설계 폰 자리에서 그 폰 자리로 받침(막대·팔·패드)을 올리는 거리."""
    return rest_height(P, "max") - rest_height(P, which)


def _printed_xm(P, parts) -> tuple[float, float]:
    """(질량 g, 질량 × x) — 출력 부품은 기본 형상 부피 × 밀도 × 채움, 아닌 것은 mass."""
    from cad.units import MM3_PER_CM3
    rho = P.print.density / MM3_PER_CM3
    m = mx = 0.0
    for p in parts:
        if p.printed:
            fill = P.print.fill.get(p.kind, P.print.fill.bracket)
            for pr in p.add:
                w = pr.volume() * rho * fill
                m += w
                mx += w * pr.center[0]
        else:
            m += p.mass or 0.0
            mx += (p.mass or 0.0) * p.add[0].center[0]
    return m, mx


def head_layout(P, F, M, x_pb: float = 0.0) -> dict:
    """머리 치수·자리(mm). x_pb = 폰 뒷면 x(무게중심 맞춤은 parts()가 되풀이로 정한다)."""
    hp, fr = P.head_parts, P.frame
    L, W, T = phone_mod.size(P, "max")
    gap = P.stop_check.servo_gap_min
    tilt = M["neck_tilt"]
    lo_s, hi_s = body_prim(P, tilt).bounds()
    zt = F["z_tilt"]
    th = math.radians(P.joint_ranges.neck_tilt[1] + P.stage2_checks.stop_margin)     # 숙임(+) 정지턱
    x_front = x_pb + T
    h = (hi_s[2] - zt + gap + x_front * math.sin(th)) / math.cos(th)                # 폰 아래 앞 모서리가 틸트 서보 윗면 위로 gap
    z_bottom = max(zt + h, F["z_top"] + P.neck.height)
    z_ring = z_bottom + rest_height(P, "max")
    x_pf = x_pb - P.head.friction_pad                    # 받침판 앞면
    x_pr = x_pf - hp.plate_t                             # 받침판 뒷면 = 틸트 브래킷 받침 앞면
    x_bk = x_pr - hp.backing.t                           # 받침 뒷면
    x_bar1 = x_bk - P.print.fit_clearance                # 막대·혀 앞면(받침 뒷면을 미끄러진다)
    x_bar0 = x_bar1 - hp.bar.d
    z_pad = z_ring - rest_height(P, "max")               # 받침 패드 윗면(설계 폰)
    z_bar0 = z_pad + hp.bar.drop
    y_arm = max(abs(v) for v in P.head.rest_pads.x) + P.head.rest_pads.width / 2
    return {
        "L": L, "W": W, "T": T, "z_bottom": z_bottom, "z_ring": z_ring, "z_pad": z_pad, "x_pb": x_pb, "x_pf": x_pf,
        "x_pr": x_pr, "x_bk": x_bk, "x_bar0": x_bar0, "x_bar1": x_bar1, "z_bar0": z_bar0, "y_arm": y_arm,
        "x_rest_front": x_pb - hp.bar.phone_gap,          # 폰 바로 뒤 좌우 막대 앞면
        "tilt_top": hi_s[2], "tilt_x": (lo_s[0], hi_s[0]),
    }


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
    # v0.16(단계 5-1): 뒷벽 바깥 선반의 계단 받침(v0.15)이 덮는 뒤 끝판 아래 구멍 1개는 뚫지 않는다 — 틸트 서보는 뒤 1 + 앞 4
    cut = disc_cuts(P, pan, "horn", pl) + face_cuts(P, tilt, "+y", pl, part="neck_bracket") + face_cuts(P, tilt, "-y", pl, part="neck_bracket")
    cut += cable_cuts(P, tilt, pl + fr.gap)
    return Part("neck_bracket", "neck", add, cut, kind="bracket", print_up="+z",
                note="팬 혼 판 + 틸트 서보 앞뒤 끝판. 바닥판을 베드에")


def tilt_bracket(P, F, L, M) -> Part:
    """틸트 혼·아이들러 판 두 장이 축에서 올라와 받침판 뒤 받침(backing)에 붙는다. 받침판은 접시머리 M3 2개(앞에서, 받침 인서트),
    아래 받침 막대 혀는 손나사 M3(뒤에서, 받침 인서트). 목 틸트 정지턱이 닿는 두 자리(head_parts.tilt_stop — 옆판 아래 상자 앞 위
    모서리, 가로대 아래 뒤 모서리)는 단계 3.4 A 그대로 둔다."""
    fr, hp = P.frame, P.head_parts
    pl, dr = fr.plate, fr.disc_r
    tilt = M["neck_tilt"]
    g = P.servo.geometry
    ts = hp.tilt_stop
    zt = F["z_tilt"]
    y_h, y_i = g.horn.face_z, g.idler.face_z                # 틸트 혼은 +y, 아이들러는 −y
    xb, xm = L["x_pr"], L["x_bk"]
    zr = L["z_ring"]
    z_hi = zr + hp.backing.h / 2
    xs0, xs1 = ts.x
    add = [Prim.box((xm, y_i - pl, zr - hp.backing.h / 2), (xb, y_h + pl, z_hi)),           # 받침
           Prim.box((xs0, y_i - pl, ts.z0), (xs1, y_h + pl, ts.z0 + ts.h))]                  # 가로대(들기 정지턱)
    for ya, yb in ((y_h, y_h + pl), (y_i - pl, y_i)):
        add.append(Prim.cyl((0.0, 0.0, zt), dr, "y", ya, yb))
        add.append(Prim.box((xs0, ya, zt), (dr, yb, ts.z_side_top)))                         # 옆판 아래(숙임 정지턱 모서리)
        add.append(Prim.box((min(xm, xs0), ya, ts.z_side_top), (max(xb, xs1), yb, z_hi)))     # 옆판 위(폰 뒤로 받침까지)
    cut = disc_cuts(P, tilt, "horn", pl) + disc_cuts(P, tilt, "idler", pl)
    m3 = P.fasteners_m3
    e = P.print.fit_clearance
    for sy in (-1, 1):                                      # 받침판 나사 인서트(앞에서)
        cut.append(Prim.cyl((0.0, sy * hp.bolt_dx, zr), m3.insert.hole_d / 2, "x", xb - m3.insert.length, xb + e))
    zs = zr + hp.thumb_screw_z
    cut.append(Prim.cyl((0.0, 0.0, zs), m3.insert.hole_d / 2, "x", xm - e, xm + m3.insert.length))   # 손나사 인서트(뒤에서)
    return Part("head_tilt_bracket", "head", add, cut, kind="bracket", print_up="+x",
                note="받침 뒷면을 베드에(옆판이 선다). 들기 정지턱 가로대와 아래 옆판의 뒷면(베드 위 3.8 mm)만 서포트. 앞 인서트 2(받침판), 뒤 인서트 1(손나사)")


def mount_plate(P, F, L) -> Part:
    """받침판: 앞면에 링 모듈 홈(앞면과 같은 높이), 가운데 스위치 자리 + 선 구멍, 접시머리 M3 2개."""
    hp = P.head_parts
    r = hp.ring
    zr = L["z_ring"]
    x0, x1 = L["x_pr"], L["x_pf"]
    e = P.print.fit_clearance
    add = [Prim.cyl((0.0, 0.0, zr), hp.plate_d / 2, "x", x0, x1)]
    ro, ri = (r.od + hp.ring_fit) / 2, (r.id - hp.ring_fit) / 2
    cut = [Prim.cyl((0.0, 0.0, zr), ro, "x", x1 - r.t, x1 + e)]
    keep = Prim.cyl((0.0, 0.0, zr), ri, "x", x1 - r.t - e, x1 + e)          # 홈 안쪽 섬(빼는 형상의 빼기 대신 다시 붙임)
    sw = hp.switch
    cut.append(Prim.box((x1 - sw.depth, -sw.size[0] / 2, zr - sw.size[1] / 2), (x1 + e, sw.size[0] / 2, zr + sw.size[1] / 2)))
    cut.append(Prim.cyl((0.0, 0.0, zr), sw.lead_d / 2, "x", x0 - e, x1 - sw.depth + e))
    m3 = P.fasteners_m3
    for sy in (-1, 1):
        pt = (0.0, sy * hp.bolt_dx, zr)
        cut.append(Prim.cyl(pt, m3.clear_d / 2, "x", x0 - e, x1 + e))
        cut.append(Prim.cone(pt, "x", x1 + e, m3.head_d / 2 + e, x1 - csk_depth(P), m3.clear_d / 2))
    part = Part("head_mount", "head", add, cut, kind="head", print_up="+x",
                note="뒷면을 베드에(링 홈·스위치 자리가 위로 열림). 링 모듈은 홈에 끼우고 접착, 앞뒤를 뒤집지 않게 표시(9장)")

    def solid():
        s = add[0].solid() - cut[0].solid() + (keep.solid() & add[0].solid())
        for c in cut[1:]:
            s = s - c.solid()
        return s
    part.solid_fn = solid
    return part


def rest_bar(P, F, L) -> Part:
    """아래 받침: 틸트 브래킷 받침 뒤 가운데 막대(혀·세로 홈·손나사) → 브래킷 옆에서 앞으로 꺾여 폰 바로 뒤로 나와 좌우로 뻗고,
    head.rest_pads.x 자리 다리가 내려와 폰 아래 끝 밑으로 팔(패드)을 내민다. 팔·다리가 폰 가까이 있어 고개를 들 때 덜 쓸고 지나간다."""
    hp, hd = P.head_parts, P.head
    b = hp.bar
    g = P.stop_check.servo_gap_min
    x0, x1 = L["x_bar0"], L["x_bar1"]
    z0 = L["z_bar0"]
    zt = z0 + b.h
    ya = L["y_arm"]
    zp = L["z_pad"] - hp.rest_pad_t                        # 팔 윗면(패드 아랫면)
    yk = P.servo.geometry.horn.face_z + P.frame.plate + g  # 틸트 브래킷 옆판 바깥 + 틈 — 여기서 앞으로 꺾는다
    xf1 = L["x_rest_front"]                                # 앞 끝 = 폰 뒷면 − bar.phone_gap
    xf0 = xf1 - b.d
    add = [Prim.box((x0, -yk - b.d, z0), (x1, yk + b.d, zt))]                       # 가운데(받침 뒤)
    for s_ in (-1, 1):
        y_a, y_b = sorted((s_ * yk, s_ * (yk + b.d)))
        add.append(Prim.box((x1, y_a, z0), (xf1, y_b, zt)))                         # 앞으로 꺾임
        y_a, y_b = sorted((s_ * yk, s_ * ya))
        add.append(Prim.box((xf0, y_a, z0), (xf1, y_b, zt)))                        # 폰 바로 뒤 좌우
    x_front = L["x_pb"] + hd.rest_pads.depth
    for x in hd.rest_pads.x:
        y0, y1 = x - hd.rest_pads.width / 2, x + hd.rest_pads.width / 2
        add.append(Prim.box((xf0, y0, zp - hp.arm_t), (xf1, y1, z0)))               # 내려오는 다리
        add.append(Prim.box((xf1, y0, zp - hp.arm_t), (x_front, y1, zp)))           # 앞으로 뻗는 팔
    add.append(Prim.box((x0, -b.tongue_w / 2, zt), (x1, b.tongue_w / 2, zt + b.tongue_h)))   # 혀
    lo, hi = hd.rest_height_range
    zs = L["z_ring"] + hp.thumb_screw_z
    up = rest_height(P, "max") - lo                      # 작은 폰: 막대가 올라가면 손나사는 혀에서 아래로
    down = hi - rest_height(P, "max")                    # 큰 폰: 막대가 내려가면 손나사는 혀에서 위로
    e = P.print.fit_clearance
    slot = Prim.box((x0 - e, -b.slot_w / 2, zs - b.slot_w / 2 - up), (x1 + e, b.slot_w / 2, zs + b.slot_w / 2 + down))
    return Part("head_rest", "head", add, [slot], kind="head", print_up="+x",
                note="가운데 막대·혀 뒷면을 베드에(꺾임은 벽으로 선다). 폰 뒤로 나온 좌우 막대·다리·팔 아래는 서포트(맞닿지 않는 면 — 초안, "
                     "마감에서 출력 갈비로 줄인다). 패드는 EVA를 팔 윗면에. 세로 홈으로 링 중심 아래 31~44 mm")


def phone_part(P, F, L, which: str = "max") -> Part:
    """폰(케이스 포함) 외곽. 설계·충돌·질량은 가장 큰 대상 폰(mass_max), 그림은 which로."""
    from build123d import Pos
    l_, w_, t_ = phone_mod.size(P, which)
    z0 = L["z_pad"] + rest_shift(P, which)
    x0 = L["x_pb"]
    add = [Prim.box((x0, -l_ / 2, z0), (x0 + t_, l_ / 2, z0 + w_))]

    def solid():
        return Pos(x0 + t_ / 2, 0.0, z0 + w_ / 2) * (phone_mod.mount_location(P) * phone_mod.envelope(P, which))
    return Part("phone", "head", add, kind="phone", printed=False, mass=P.phone.mass_max, solid_fn=solid,
                note=f"폰 + 케이스 외곽({which}: {l_:g} × {w_:g} × {t_:g}), 설계 질량 phone.mass_max")


def bought(P, F, L) -> list:
    """사서 붙이는 것: 링 모듈(질량 ring.mass), 마찰 패드, 받침 패드(EVA) — 충돌 형상 아님."""
    hp, hd = P.head_parts, P.head
    zr, x1 = L["z_ring"], L["x_pf"]
    r = hp.ring
    ring = Prim.cyl((0.0, 0.0, zr), r.od / 2, "x", x1 - r.t, x1)
    pad = Prim.cyl((0.0, 0.0, zr), hp.plate_d / 2, "x", x1, x1 + hd.friction_pad)
    zp = L["z_pad"]
    rests = [Prim.box((L["x_pb"], x - hd.rest_pads.width / 2, zp - hp.rest_pad_t),
                      (L["x_pb"] + hd.rest_pads.depth, x + hd.rest_pads.width / 2, zp)) for x in hd.rest_pads.x]

    def ring_solid():
        return ring.solid() - Prim.cyl((0.0, 0.0, zr), r.id / 2, "x", x1 - r.t - 1, x1 + 1).solid()

    def pad_solid():
        return pad.solid() - Prim.cyl((0.0, 0.0, zr), hp.pad_id / 2, "x", x1 - 1, x1 + hd.friction_pad + 1).solid()
    return [
        Part("magsafe_ring", "head", [ring], kind="magnet", printed=False, collide=False, mass=r.mass, solid_fn=ring_solid,
             note=r.product),
        Part("head_friction_pad", "head", [pad], kind="pad", printed=False, collide=False, mass=0.0, solid_fn=pad_solid,
             note="실리콘·EVA 링(사서 붙임)"),
        Part("head_rest_pads", "head", rests, kind="pad", printed=False, collide=False, mass=0.0, note="EVA 받침 패드 2"),
    ]


def _build(P, F, M, x_pb):
    L = head_layout(P, F, M, x_pb)
    head = [tilt_bracket(P, F, L, M), mount_plate(P, F, L), rest_bar(P, F, L), phone_part(P, F, L)]
    return L, head, bought(P, F, L)


def layout(P, F, M) -> dict:
    """머리 무게중심이 틸트 축 위에 오는 폰 뒷면 자리로 푼 머리 치수."""
    x_pb = 0.0
    while True:                                              # 폰 아래 끝 높이가 x에 따라 조금 바뀌어 되풀이(곧 모인다)
        L, head, extra = _build(P, F, M, x_pb)
        m, mx = _printed_xm(P, head + extra)
        x_pb -= mx / m
        if abs(mx / m) < P.stop_fillet.eps:
            return head_layout(P, F, M, x_pb)


def extent(P, F, M, which: str = "case") -> dict:
    """폰(which) 아래·위 끝 높이와 크기 — 키·머리 크기 보고용."""
    L = layout(P, F, M)
    l_, w_, t_ = phone_mod.size(P, which)
    bottom = L["z_pad"] + rest_shift(P, which)
    return {"bottom": bottom, "top": bottom + w_, "L": l_, "W": w_, "T": t_, "layout": L}


def parts(P, F, M) -> list:
    L = layout(P, F, M)
    return [neck_bracket(P, F, M), tilt_bracket(P, F, L, M), mount_plate(P, F, L), rest_bar(P, F, L),
            phone_part(P, F, L)] + bought(P, F, L)
