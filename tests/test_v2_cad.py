"""v2 CAD(단계 D): 서보 겉모양이 제조사 치수와 맞고, 몸통 안에 서보 다섯 · 배터리 · 보드가 겹치지 않고 들어가고, 혼만 밖으로 나온다.
겉모양(2026-12-09 밤 — 네모 상자가 아니게): 몸통은 곡면이고, 부품은 모두 한 덩어리의 올바른 솔리드이며, 관절 범위 · 출력물 무게 표 · 시뮬 모델이 지금 형상과 맞는다."""
import numpy as np
import pytest

from cad import ROOT
from cad.v2 import hd1910 as sv
from cad.v2 import torso
from cad.v2.params import load

P = load()
PRINTER = (240.0, 190.0, 200.0)           # 큐비콘 싱글플러스 출력 크기(SPEC 2장)


def test_params_have_a_grade_for_every_value():
    assert P.version.startswith("2.") and P.servo.model == "HD-1910-C001"
    assert set(P.grades.values()) <= {"확정", "제안", "초기값", "TBD"}


def test_servo_envelope_matches_the_drawing():
    S = P.servo
    bb = sv.envelope(S).bounding_box()
    assert np.allclose((bb.size.X, bb.size.Y, bb.size.Z), (20.0, 34.0, 29.0))
    assert np.isclose(bb.max.Y, S.axis_from_end) and np.isclose(bb.min.Y, S.axis_from_end - 34.0)
    pts = np.array(sv.mount_points(S, 1))
    assert np.allclose(np.ptp(pts, axis=0), (16.0, 30.0, 0.0)) and np.allclose(pts[:, 2], 11.5)
    assert len(sv.horn_points(S)) == 8


def test_servo_envelope_matches_the_manufacturer_step():
    path = ROOT / "vendor" / "feetech" / "HD-1910-C001.step"
    if not path.exists():
        pytest.skip("제조사 STEP 없음 — python -m cad.vendor fetch")
    from build123d import import_step
    bb = import_step(str(path)).bounding_box().size
    dims = sorted((bb.X, bb.Y, bb.Z))
    assert abs(dims[0] - 20.0) < 0.2 and abs(dims[2] - 34.0) < 0.2
    assert 29.0 - 0.2 < dims[1] < 30.5            # 혼에서 혼까지 29 + 혼 나사 머리


def test_everything_fits_inside_the_trunk_without_overlap():
    rows = torso.check(P)
    assert len(rows) == 60                                    # 안에 드는 것 여덟(서보 다섯 · 배터리 · 보드 묶음 · LED 기판)끼리 28쌍 + 출력 부품 넷과 32쌍
    assert max(rows.values()) < 1e-3, {k: v for k, v in rows.items() if v >= 1e-3}
    T = P.trunk
    lo, hi = np.array([-T.back, -T.w / 2, 0.0]), np.array([T.front[0], T.w / 2, T.h])
    for name, solid in torso.contents(P).items():
        bb = solid.bounding_box()
        if name in torso.PARTS:
            assert np.all(np.array([bb.min.X, bb.min.Y, bb.min.Z]) > lo) and np.all(np.array([bb.max.X, bb.max.Y, bb.max.Z]) < hi), name


def test_only_the_horns_stick_out():
    """서보 몸체는 몸통 안에 있고 출력 혼만 벽 밖으로 나온다(0.3 mm 이상 — 혼에 붙는 부품이 벽에 닿지 않게)."""
    S, T = P.servo, P.trunk
    lo, hi = np.array([-T.back, -T.w / 2, 0.0]), np.array([T.front[0], T.w / 2, T.h])
    frames = torso.servo_frames(P)
    assert sorted(frames) == ["l_hip_yaw", "l_shoulder", "neck_pan", "r_hip_yaw", "r_shoulder"]
    for name, fr in frames.items():
        out = np.array(sv.vec(fr.z_dir))
        tip = sv.to_world(fr, (0, 0, S.body[2] / 2 + S.horn_t))
        k = int(np.argmax(np.abs(out)))
        beyond = (tip[k] - hi[k]) if out[k] > 0 else (lo[k] - tip[k])
        assert 0.3 <= beyond <= 1.5, (name, beyond)
        for corner in ((sx * S.body[0] / 2, sy, sz * S.body[2] / 2) for sx in (-1, 1) for sy in (S.axis_from_end, S.axis_from_end - S.body[1]) for sz in (-1, 1)):
            w = sv.to_world(fr, corner)
            assert np.all(w > lo - 1e-9) and np.all(w < hi + 1e-9), (name, w)


def test_controller_stack_reaches_the_jack_hole_and_leaves_room_for_plugs():
    """보드 묶음(UNO Q + 구동 보드): 충전 잭이 있는 변은 뒷벽에 붙고, 단자 변과 왼쪽 벽 사이에는 플러그 자리가 있다(납땜 없이 꽂기만 한다)."""
    T, R, C = P.trunk, P.print, P.controller
    c = torso.stack_box(P)
    assert 0.0 <= c["x0"] - (-T.back + T.skin) <= 2.0           # 등 벽 안쪽에 붙는다(충전 잭이 벽 구멍으로 나온다) — 받침판에 묶은 채 곧게 내려가도록 1.8 띄웠다
    assert c["x1"] < T.front[0] - T.skin                        # 앞벽 안쪽에 들어간다
    assert (T.w / 2 - R.wall) - c["y1"] >= 15.0                 # 단자 변 ~ 왼쪽 벽: 플러그 + 케이블
    assert c["y0"] > -(T.w / 2 - R.wall)
    servos = torso.servo_frames(P)
    top = min(sv.to_world(servos[n], (0, 0, 0))[2] for n in ("l_shoulder", "r_shoulder")) - P.servo.body[0] / 2
    assert c["z1"] <= top                                       # 어깨 서보 아래
    assert c["z0"] >= T.tray_z + T.tray_t + P.battery.pack[2]   # 배터리 팩 위


def test_inner_parts_are_held_and_reachable():
    """몸통 안쪽 고정(2026-12-10): 배터리 받침판은 통 바닥의 기둥 넷 위에 얹히고(뒤 둘의 못), 보드 받침판은 귀 넷으로 벽에 묶이고, UNO Q는 받침 기둥 넷에 묶인다.

    제조사 자료로 확인한 것: UNO Q 밑면의 긴 커넥터 둘(5 mm)은 받침판의 창으로 내려오고, 왼쪽 벽의 창 둘이 구동 보드의 스위치와 UNO Q의 USB-C 앞에 뚫려 있다.
    """
    from cad.v2 import style
    T, R, C, B = P.trunk, P.print, P.controller, P.battery
    pr, co = torso.parts(P), torso.contents(P)
    tub, tray, deck = pr["tub"], pr["tray"], pr["deck"]
    box = torso._box_
    for px, py, peg in torso.tray_posts(P):                                                      # 기둥 꼭대기 = 받침판 밑면, 뒤 둘은 못이 판 구멍에
        top = style.bbox(tub & box((px - 1.0, py - 1.0, R.floor + 1.0), (px + 1.0, py + 1.0, T.tray_z + 5.0)))[1][2]
        assert abs(top - (T.tray_z + (T.tray_post[3][1] if peg else 0.0))) < 0.05, (px, py, top)
        assert style.vol(tray & box((px - 1.0, py - 1.0, T.tray_z), (px + 1.0, py + 1.0, T.tray_z + T.tray_t))) < (0.5 if peg else 1e9)
    assert abs(style.bbox(tray)[0][2] - T.tray_z) < 0.05 and abs(style.bbox(deck)[0][2] - T.deck_z) < 0.05
    rt, rh, gap = B.rim                                                                          # 턱이 팩의 네 모서리를 잡는다(옆으로 1 mm 넘게 못 움직인다)
    for dx, dy in ((1.5, 0.0), (-1.5, 0.0), (0.0, 1.5), (0.0, -1.5)):
        from build123d import Pos
        assert style.vol((Pos(dx, dy, 0) * co["battery"]) & tray) > 1.0, (dx, dy)
    for e in torso.deck_ears(P):                                                                 # 귀 밑에 받침 턱이 있다(나사를 조이기 전에 얹힌다)
        p, n = e["p"], e["n"]
        under = box((p[0] - 1.0, min(p[1] - n[1] * 2.0, p[1] - n[1] * 0.4), T.deck_z - 1.0), (p[0] + 1.0, max(p[1] - n[1] * 2.0, p[1] - n[1] * 0.4), T.deck_z - 0.05))
        assert style.vol(under & tub) > 0.8 * 2.0 * 1.6 * 0.95, e["name"]
        assert 2.4 <= e["wall"] <= 4.5, e
    c = torso.stack_box(P)
    assert style.vol(co["controller"] & deck) < 0.05 and style.bbox(co["controller"])[0][2] < T.deck_z + T.deck_t      # 밑면 커넥터가 판 속(창)으로 내려온다
    assert style.bbox(co["controller"])[0][2] > T.tray_z + T.tray_t + B.pack[2] + 0.5            # 그래도 배터리 팩 위
    w0, w1, lo, hi = C.window                                                                    # 스위치 앞: 벽이 뚫려 있다
    zt = c["z0"] + C.shield_top
    assert style.vol(box((c["x0"] + w0 + 1.5, T.w / 2 - 4.0, zt + lo + 1.4), (c["x0"] + w1 - 1.5, T.w / 2 + 1.0, zt + hi - 1.4)) & tub) < 0.05
    u0, u1, lo, hi = C.usb_window                                                                # USB-C 플러그(손잡이 12 × 6.5)가 지나가는 길
    zu = c["z0"] + 1.6
    assert style.vol(box((c["x0"] + u0 + 0.5, c["y1"], zu + lo + 0.3), (c["x0"] + u1 - 0.5, T.w / 2 + 1.0, zu + hi - 0.3)) & (tub + deck)) < 0.05
    assert style.vol(tub & box((-21.0, 44.0, 98.0), (-17.0, 49.9, 102.0))) < 0.01                 # 옆벽 안쪽에 얇은 날개가 없다(덮개 귀 받침이 남기던 것)


def test_parts_fit_the_printer():
    for name, solid in torso.parts(P).items():
        bb = solid.bounding_box().size
        assert bb.X < PRINTER[0] and bb.Y < PRINTER[1] and bb.Z < PRINTER[2], name
        assert __import__("cad.v2.style", fromlist=["vol"]).vol(solid) > 1000.0


def test_the_trunk_is_a_curved_body_not_a_box():
    """몸통 겉모양: 가슴이 볼록하고(가운데가 옆보다 앞으로), 위아래 둘레가 안으로 들어가고, 옆에서 보면 배가 안으로 말린다 — 2026-12-09 밤 사용자 결정."""
    T = P.trunk
    xb, xf, b = torso.profile(P, 75.0)
    assert np.isclose(xb, -T.back) and np.isclose(xf, T.front[0]) and np.isclose(b, T.w / 2)       # 가슴 높이: 가장 넓고 가장 나온 곳
    assert torso.profile(P, 0.0)[1] <= xf - 10.0 and torso.profile(P, 0.0)[2] <= b - 4.0             # 밑: 배가 10 mm 넘게 들어가고 폭도 줄어든다
    assert torso.profile(P, T.h)[1] <= xf - 8.0 and torso.profile(P, T.h)[2] <= b - 6.0              # 위: 가슴 위와 어깨선이 안으로 넘어간다
    sk = torso.skin(P)
    bb = sk.bounding_box()
    box = (bb.max.X - bb.min.X) * (bb.max.Y - bb.min.Y) * (bb.max.Z - bb.min.Z)
    from cad.v2 import style
    assert 0.72 < style.vol(sk) / box < 0.90                         # 겉 상자의 9할을 넘지 않는다(상자면 1, 조약돌 모양이면 0.8 안팎)
    ring = np.array(__import__("cad.v2.style", fromlist=["ring"]).ring(xb, xf, b, T.round[1], T.round[0], T.round_n[1], T.round_n[0], 75.0))
    front_mid = ring[np.abs(ring[:, 1]) < 1.0, 0].max()
    front_side = ring[(np.abs(np.abs(ring[:, 1]) - 45.0) < 2.5) & (ring[:, 0] > 0), 0].max()
    assert front_mid - front_side >= 4.0                         # 가슴 가운데가 옆(y = 45)보다 4 mm 넘게 앞에 있다


def test_every_printed_part_is_one_valid_solid():
    from cad.v2 import leg, upper
    for mod in (torso, leg, upper):
        for name, solid in mod.parts(P).items():
            assert solid.is_valid, name
            assert len(solid.solids()) == 1, name


def test_joint_ranges_file_matches_the_shapes_and_covers_walking():
    """ranges.json(겹치지 않는 관절 범위)은 지금 형상으로 잰 것이고, 걷는 데 쓰는 범위를 덮는다 — 형상을 바꾸면 python -m cad.v2.ranges."""
    from cad.v2 import ranges
    R = ranges.load_ranges()
    assert R["fingerprint"] == ranges.fingerprint(P), "형상이 바뀌었다 — python -m cad.v2.ranges"
    need = {"hip_yaw": (-25, 25), "hip_roll": (-20, 25), "hip_pitch": (-60, 25), "knee": (0, 70), "ankle_pitch": (-35, 20), "ankle_roll": (-25, 25)}
    for j, (lo, hi) in need.items():
        assert R["leg"][j][0] <= lo and R["leg"][j][1] >= hi, (j, R["leg"][j])
    arm = {"shoulder_pitch": (-90, 60), "shoulder_roll": (0, 90), "elbow": (-80, 0), "neck_pan": (-60, 60), "neck_tilt": (-20, 15)}
    for j, (lo, hi) in arm.items():
        assert R["arm"][j][0] <= lo and R["arm"][j][1] >= hi, (j, R["arm"][j])


def test_print_mass_file_matches_the_shapes():
    """print_mass.json(슬라이서로 잰 부품 무게)의 부피가 지금 형상과 2% 안으로 같다 — 형상을 바꾸면 python -m cad.v2.slice."""
    from cad.v2 import robot, slice as slicer, style
    rows = robot.sliced()
    assert rows, "print_mass.json 없음 — python -m cad.v2.slice"
    total = 0.0
    for name, solid, n in slicer.unique_prints(P):
        assert name in rows, name
        v = style.vol(solid) / 1000.0
        assert abs(v - rows[name]["volume_cm3"]) <= 0.02 * rows[name]["volume_cm3"], (name, v, rows[name]["volume_cm3"])
        assert 0.6 < rows[name]["g"] / robot.estimate_mass(solid) < 1.15, name          # 어림 식과 크게 다르지 않다
        total += rows[name]["g"] * n
    assert total < 370.0, total                                 # 출력물 합계(서포트 빼고) — 예전 네모 모양은 348 g이었다. 팔 · 손을 리쿠처럼 굵은 소매 + 따로 뽑는 손으로 바꿔(2026-12-10 사용자) 356 g, 다리 강도 보강(2026-12-10, cad.v2.strength)으로 368 g
    assert all(r["fits_bed"] for r in rows.values())            # 놓는 방향 그대로 프린터(240 × 190 × 200)에 들어간다
    support = sum(r["support_g"] * r["count"] for r in rows.values())
    assert support < 60.0, support                              # 슬라이서가 자동으로 세운 받침(45°보다 누운 곳 — 벽의 작은 구멍 밑 기둥까지 센 값이라 위쪽 한계다)
    assert rows["tub"]["support_g"] < 18.0 and rows["lid"]["support_g"] < 2.0, (rows["tub"]["support_g"], rows["lid"]["support_g"])
    assert rows["head_pad"]["support_g"] < 0.5 and rows["foot"]["support_g"] < 0.5


def test_chest_window_takes_a_plug_and_an_led_board_behind_it():
    """가슴 삼각형은 벽을 뚫은 창이다: 조각(레진 · 출력)이 밖에서 턱에 걸려 끼고, 뒤에는 LED 기판(Arduino Modulino Pixels)이 선다 — 2026-12-10 사용자.

    기판 자리: 앞은 기둥 넷(위 둘은 못), 아래 변은 낮은 턱 뒤, 왼쪽 위 모서리는 걸쇠의 코 뒤. 기판 뒤로 나온 살은 보드 묶음의 앞 가장자리보다 앞에 있다.
    """
    from build123d import Pos
    from cad.v2 import style
    T, D = P.trunk, P.led
    tub, plug, led = torso.tub(P), torso.emblem(P), torso.contents(P)["led"]
    assert style.vol(plug & tub) < 0.05 and style.vol(led & tub) < 0.05                           # 기판은 단자 둘 · LED 줄까지 넣은 겉모양이다
    ex, zc = torso.emblem_x(P), T.emblem[0]
    lo, hi = style.bbox(plug)
    assert abs(hi[0] - ex) < 0.05 and abs(lo[0] - (ex - T.skin - torso.BOSS_T)) < 0.05            # 겉면에서 덧살 안쪽 면까지 꽉 찬다
    assert style.vol((Pos(-1.0, 0, 0) * plug) & tub) > 5.0                                        # 안으로는 턱에 걸려 들어가지 않는다
    assert style.vol((Pos(2.0, 0, 0) * plug) & tub) < 0.05                                        # 밖으로는 빠진다(밖에서 끼운다)
    lf = torso.led_frame(P)
    assert abs(lf["zc"] - (zc + T.emblem[2] / 6)) < 1e-6 and len(lf["holes"]) == 4                # LED 줄이 삼각형의 무게중심 높이에
    assert 1.0 < (ex - T.skin - torso.BOSS_T) - (lf["x1"] + D.leds[2]) < 2.5                      # LED 끝에서 조각 뒷면까지(빛이 퍼질 거리)
    c = torso.stack_box(P)
    zone = tub & torso._box_((c["x1"] - 3.0, -lf["y"] - 4.0, lf["z0"] - 12.0), (lf["x1"] + 0.5, lf["y"] + 4.0, lf["z1"] + 1.0))
    assert style.bbox(zone)[0][0] > c["x1"] + 0.7                                                 # 기판 자리의 살(턱 · 걸쇠)은 보드 묶음 앞 가장자리에서 0.7 넘게 떨어져 있다(묶음은 곧게 내려온다)
    back = Pos(-1.0, 0, 0) * led
    assert style.vol(back & (tub & torso.led_nose_box(P))) > 0.5                                  # 뒤로는 걸쇠의 코에 걸린다
    assert style.vol(back & (tub & torso._box_((0, -30, lf["z0"] - 1.0), (lf["x0"], 30, lf["z0"] + D.lip[1] + 0.1)))) > 5.0     # 아래 변은 턱에 걸린다
    assert style.vol(torso.led_plug_zone(P) & tub) < 0.05                                         # 케이블 플러그 자리는 비어 있다
    mold = torso.emblem_mold(P)
    assert mold.is_valid and len(mold.solids()) == 1 and style.vol(mold) > 3000.0


def test_phone_pad_seats_a_magnet_ring_and_leg_plates_have_tie_slots():
    """폰 받침 앞면에 시판 MagSafe 호환 자석 링이 앞면과 같은 높이로 앉고(v1에서 정한 방식), 받침대와 묶는 나사 넷은 링 홈을 피한다. 허벅지 · 정강이 안쪽 판에는 케이블 타이 홈이 둘씩 있다."""
    from cad.v2 import leg, style, upper
    Hd, L = P.head, P.leg
    g = upper.geom(P)
    pad, ring, phone = upper.parts(P)["head_pad"], upper.phone_ring(P), upper.phone(P)
    assert style.vol(ring & pad) < 0.05                                                          # 홈 안에 들어간다
    front = g.px + Hd.pad[2]
    assert abs(style.bbox(ring)[1][0] - front) < 0.02 and abs(style.bbox(phone)[0][0] - front) < 0.02     # 링 앞면 = 받침 앞면 = 폰 뒷면
    assert Hd.pad[2] - Hd.ring[2] >= 1.5                                                          # 홈 밑에 남는 살
    zr = g.T[2] + Hd.phone_up
    r_out, r_in = Hd.ring[0] / 2 + Hd.ring[3], Hd.ring[1] / 2 - Hd.ring[3]
    bolts = upper.head_bolts(P)
    assert len(bolts) == 4
    for b in bolts:                                                                               # 나사 머리 자리(반지름 2.5)가 링 홈 · 가운데 창과 겹치지 않는다
        r = float(np.hypot(b["p"][1], b["p"][2] - zr))
        assert (r + 2.5 < r_in and r - 2.5 > Hd.pad[4]) or r - 2.5 > r_out, (b["p"], r)
    lg = leg.geom(P)
    yi = lg.C[1] - lg.H
    pl = leg.parts(P)
    dx, sw, sl, zf, zt = L.tie
    for name, cx, cz in (("femur", lg.C[0], lg.C[2] - zf), ("tibia", lg.K[0], lg.A[2] + zt)):
        for sgn in (1, -1):                                                                       # 홈 속은 비어 있고, 두 홈 사이(타이가 걸리는 살)는 차 있다
            slot = leg._box((cx + sgn * dx - sw / 2 + 0.2, yi - L.arm_t + 0.1, cz - sl / 2 + 0.2), (cx + sgn * dx + sw / 2 - 0.2, yi - 0.1, cz + sl / 2 - 0.2))
            assert style.vol(slot & pl[name]) < 0.01, (name, sgn)
        bridge = leg._box((cx - dx + sw, yi - L.arm_t + 0.1, cz - 1.0), (cx + dx - sw, yi - 0.1, cz + 1.0))
        assert style.vol(bridge & pl[name]) > 0.95 * style.vol(bridge), name


def test_forearm_is_a_sleeve_and_the_hand_is_a_stubby_mitt():
    """아래팔 · 손 — 2026-12-10 사용자: "토룩의 리쿠나 kebbi 로봇을 참고해서 팔과 손의 크기를 맞춰줘".

    손목이 잘록하지 않다: 아래팔은 위팔만큼 굵은 소매이고 손은 소매 끝에서 나오는 뭉툭한 벙어리장갑(소매의 3/4쯤)이다. 둘을 따로 뽑아 나사 둘로 묶는다 — 둘 다 세워서 받침 없이 뽑힌다.
    """
    from cad.v2 import style, upper
    from cad.v2.leg import _box
    A = P.arm
    g = upper.geom(P)
    pu = upper.parts(P)
    fore, hand = pu["forearm"], pu["hand"]
    assert len(fore.solids()) == 1 and len(hand.solids()) == 1
    (flo, fhi), (hlo, hhi) = style.bbox(fore), style.bbox(hand)
    ft, ch = A.cuff
    z_tip = g.E[2] - A.fore
    z_cuff = z_tip + A.hand[2] + ft
    assert abs(flo[2] - z_cuff) < 0.05 and abs(hhi[2] - z_cuff) < 0.05           # 소매 끝 면과 손 밑판이 한 면에서 만난다
    assert abs(hlo[2] - z_tip) < 0.5                                             # 손끝
    assert flo[1] > P.trunk.w / 2 + 3.0                                          # 몸통 옆(52)에서 3 mm 넘게 떨어져 있다
    assert style.vol(fore & hand) < 0.5                                          # 둘은 맞닿을 뿐 겹치지 않는다
    # 굵기: 소매는 어느 높이에서나 위팔 몸체(27)보다 가늘지 않다 — 손목이 없다(윗면의 둥글린 모서리 아래까지 본다)
    arm_t = 2 * (g.t / 2 + P.leg.wall)
    for z in np.linspace(z_cuff + 1.0, g.E[2] - A.joint_r - sum(A.sleeve_top[:2]) - 1.0, 6):
        lo, hi = style.bbox(fore & _box((-100, -200, z), (100, 200, z + 0.5)))
        assert hi[0] - lo[0] >= arm_t - 0.1 and hi[1] - lo[1] >= arm_t - 0.1, (z, hi - lo)
    # 손은 소매 끝보다 한 둘레 작다(리쿠: 폭의 3/4쯤) — 폭 · 두께 모두 소매 끝의 0.6~0.85
    cuff = style.bbox(fore & _box((-100, -200, z_cuff), (100, 200, z_cuff + 1.0)))
    mitt = style.bbox(hand & _box((-100, -200, z_cuff - ft - 1.5), (100, 200, z_cuff - ft - 0.5)))
    for k in (0, 1):
        ratio = (mitt[1][k] - mitt[0][k]) / (cuff[1][k] - cuff[0][k])
        assert 0.6 < ratio < 0.85, (k, ratio)
    # 세워서 받침 없이: 소매는 손목 끝 면에서 위로 가며 밖으로 나가지 않는다(벌어진 쪽이 베드), 손은 밑판에서 손끝으로 가며 줄어든다
    prev = None
    for z in np.linspace(z_cuff + ch + 0.1, g.E[2] - A.joint_r - 1.5, 8):
        lo, hi = style.bbox(fore & _box((-100, -200, z), (100, 200, z + 0.3)))
        if prev is not None:
            assert np.all(hi[:2] <= prev[1][:2] + 0.05) and np.all(lo[:2] >= prev[0][:2] - 0.05), z
        prev = (lo, hi)
    prev = None
    for z in np.linspace(z_cuff - ft + 0.1, z_tip + 1.0, 10):                    # 밑판 위 → 손끝(베드에서 멀어지는 쪽)
        lo, hi = style.bbox(hand & _box((-100, -200, z - 0.3), (100, 200, z)))
        if prev is not None:
            assert np.all(hi[:2] <= prev[1][:2] + 0.05) and np.all(lo[:2] >= prev[0][:2] - 0.05), z
        prev = (lo, hi)
    # 손 나사 둘: 밑판에 구멍이 뚫려 있고 소매 끝에 밑구멍이 있다
    F = P.fastener
    from build123d import Cylinder, Pos
    for b in upper.hand_bolts(P):
        x, y, z = b["p"]
        assert style.vol(hand & (Pos(x, y, z - ft / 2) * Cylinder(F.d / 2 - 0.1, ft - 0.2))) < 0.01
        assert style.vol(fore & (Pos(x, y, z + 1.5) * Cylinder(0.5, 2.6))) < 0.01
        ring = Pos(x, y, z + 1.5) * Cylinder(F.d / 2 + 0.8, 2.6) - Pos(x, y, z + 1.5) * Cylinder(F.d / 2 - 0.1, 2.8)
        assert style.vol(fore & ring) > 0.95 * style.vol(ring)                   # 밑구멍 둘레에 살이 있다


def test_assembly_check_passes_for_every_servo():
    """assembly.json(조립 검사 결과): 서보마다 넣는 길이 있고, 나사 구멍이 뚫려 있고 드라이버가 닿고, 커넥터 자리를 덮는 부품이 없다 — 형상을 바꾸면 python -m cad.v2.assembly.

    2026-12-10 사용자: "실제로 저렇게 뽑아서 모터랑 결합 가능한지 체크" · "어떻게든 결합이 가능한 형태여야해(실 출력물 결합 및 조립 가능)".
    """
    import json
    from cad.v2 import assembly, ranges
    D = json.loads(assembly.OUT.read_text(encoding="utf-8"))
    assert D["fingerprint"] == ranges.fingerprint(P) and D["inner"] == assembly.inner_fingerprint(P), "형상이 바뀌었다 — python -m cad.v2.assembly"
    assert [s["id"] for s in D["steps"]] == [s["id"] for s in assembly.STEPS]
    for st in D["steps"]:
        assert st["path"]["ok"], (st["id"], st["path"])
        assert st["fit"]["ok"] and st["fit"]["shake_mm"] >= 0.15, (st["id"], st["fit"])       # 맞춤 틈: 옆으로 0.15 mm 흔들어도 닿지 않는다(실제 출력물이 들어간다)
        for r in st["screws"]:
            assert r["hole_ok"] and r["tool_ok"], (st["id"], r)
    servos = {"l_hip_yaw", "l_shoulder", "neck_pan", "l_hip_roll", "l_hip_pitch", "l_knee", "l_ankle_pitch", "l_ankle_roll", "l_shoulder_roll", "l_elbow", "neck_tilt"}
    assert set(D["connectors"]) == servos | {"led(Qwiic)"}       # 왼쪽 아홉 + 목 둘(오른쪽은 거울상) + LED 기판의 케이블 자리
    assert all(not hit for hit in D["connectors"].values()), D["connectors"]
    assert D["screws"] == assembly.screw_count(P) and 200 <= D["screws"]["total"] <= 300


def test_servo_details_match_the_manufacturer_step():
    """나사 구멍 · 혼 구멍 · 커넥터 자리(params servo)가 제조사 STEP과 맞는다."""
    path = ROOT / "vendor" / "feetech" / "HD-1910-C001.step"
    if not path.exists():
        pytest.skip("제조사 STEP 없음 — python -m cad.vendor fetch")
    from build123d import GeomType, import_step
    S = P.servo
    solids = import_step(str(path)).solids()
    z0 = -8.0                                                    # STEP의 z = 우리 서보 좌표 z − 8(몸체 두께 가운데가 −8)
    holes, horn = set(), set()
    for s in solids:
        for f in s.faces():
            if f.geom_type != GeomType.CYLINDER or abs(f.radius - S.hole_d / 2) > 0.02:
                continue
            ax = f.axis_of_rotation
            if abs(abs(ax.direction.Z) - 1.0) > 1e-6:
                continue
            on_horn = abs(np.hypot(ax.position.X, ax.position.Y) - S.horn_bolt_circle / 2) < 0.05
            (horn if on_horn else holes).add((round(ax.position.X, 1), round(ax.position.Y, 1)))
    assert {(8.0, 7.5), (-8.0, 7.5), (8.0, -22.5), (-8.0, -22.5)} <= holes          # 몸체 모서리 나사 구멍
    assert {(round(p[0], 1), round(p[1], 1)) for p in sv.mount_points(S, 1)} <= holes
    assert len(horn) == S.horn_bolt_n
    conn = [s for s in solids if 50.0 < s.volume < 120.0 and abs(abs(s.center().X) - 6.9) < 1.0]      # 커넥터 둘
    assert len(conn) == 2
    for c in conn:
        b = c.bounding_box()
        assert S.connector.y[0] - 1.0 <= b.min.Y and b.max.Y <= S.connector.y[1] + 1.0
        assert S.connector.x[0] - 0.1 <= abs(c.center().X) <= S.connector.x[1]
        assert b.min.Z - z0 < -S.body[2] / 2 + 3.0               # 뒷면 쪽에 있다


def test_sim_model_json_is_up_to_date_with_the_cad():
    """software/sim/v2/model_cad.json(학습이 쓰는 설계 모델 'D')은 CAD에서 다시 뽑은 값과 같다 — CAD나 params를 바꾸면 python -m cad.v2.sim_export."""
    import json
    from cad.v2 import ranges, sim_export
    stored = json.loads(sim_export.OUT.read_text(encoding="utf-8"))
    assert stored["ranges_fingerprint"] == ranges.load_ranges()["fingerprint"]
    fresh = sim_export.build(P)
    assert [l["name"] for l in fresh["links"]] == [l["name"] for l in stored["links"]]
    assert abs(fresh["total_mass"] - stored["total_mass"]) < 1e-6
    for a, b in zip(fresh["links"], stored["links"]):
        assert np.allclose(a["inertial"]["com"], b["inertial"]["com"], atol=1e-7), a["name"]
        assert np.allclose(a.get("anchor", [0, 0, 0]), b.get("anchor", [0, 0, 0]), atol=1e-9), a["name"]
        assert np.allclose(a.get("range", [0, 0]), b.get("range", [0, 0]), atol=1e-9), a["name"]
    assert 1.15 < stored["total_mass"] < 1.35 and len(stored["links"]) == 21


def test_manual_servo_table_matches_servos_yaml():
    """조립 설명서 1-1의 서보 번호 표가 펌웨어의 서보 표(software/firmware/v2/servos.yaml)와 같다 — 번호 · 관절 · P · 줄(왼다리 6 · 오른다리 6 · 상체 8)
    · Monitor 비트(펌웨어 관절 순서). 표나 servos.yaml을 바꾸면 python -m cad.v2.manual."""
    import re
    import yaml
    from cad.v2 import manual
    Y = yaml.safe_load(manual.SERVOS_YAML.read_text(encoding="utf-8"))
    text = manual.OUT.read_text(encoding="utf-8")
    sec = text[text.index("### 1-1."):text.index("### 1-2.")]
    rows = re.findall(r"^\| (\S+) (\d+) \| (\d+) \| [^|]+ \| `(\w+)` \| (\d+) \| 0x([0-9A-F]+) \|$", sec, re.M)
    assert len(rows) == len(Y["joints"]) == 20
    want = {r["joint"]: r for r in Y["joints"]}
    order = manual.joint_order()
    for line, pos, sid, joint, kp, bit in rows:
        assert int(sid) == want[joint]["id"], joint
        assert int(kp) == Y["groups"][want[joint]["group"]]["kp"], joint
        assert int(bit, 16) == 1 << order.index(joint), joint
    assert {j for *_, j, _kp, _b in rows} == set(want)
    lines = [line for line, *_ in rows]
    assert {l: lines.count(l) for l in lines} == {"왼다리": 6, "오른다리": 6, "상체": 8}
    for l in set(lines):
        assert sorted(int(p) for line, p, *_ in rows if line == l) == list(range(1, lines.count(l) + 1))
    assert text == manual.build(), "설명서가 지금 자료와 다르다 — python -m cad.v2.manual"
