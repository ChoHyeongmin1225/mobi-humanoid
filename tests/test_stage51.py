"""단계 5-1 테스트(SPEC 11장 5-1 — 문서만 보고 조립할 수 있다, 공구가 닿지 않는 나사 0, 순서대로 넣을 때 걸리는 곳 0):
나사 목록(규격·물림 길이), 끼움 홈(양쪽을 잡는 관절 15곳 × 판 2장, 출력 방향과 45°), 조립 검사 요약(지금 형상·단계로 돌린 것, 문제 0),
서보 설정 표, 질량(아이들러 세트·서보를 뺀 상한), 문서(설명서·BOM·출력 목록)."""
import json
import math
from collections import Counter

import numpy as np
import pytest

from cad import ROOT
from cad.params import load

DOC = ROOT / "hardware" / "assembly"


@pytest.fixture(scope="module")
def P():
    return load()


@pytest.fixture(scope="module")
def INV(P):
    from cad.fasteners import inventory
    return inventory(P)


def test_screw_lengths_follow_engagement_rules(P, INV):
    """SPEC 9장 물림 규칙: 혼·아이들러 탭(XL430·XC430 깊이 3.5) 2.5~3.5, XM430 혼 탭(2.0)보다 0.3~0.5 짧게, 프레임 구멍(4.0) 3.0~4.0,
    XM430 프레임 탭(3.0)보다 0.3~0.5 짧게. 맞는 표준 길이가 없는 자리(nan)가 없다."""
    te, xm = P.servo.thread_engagement, P.servo_xm430
    assert INV and all("nan" not in s.spec for s in INV)
    for s in INV:
        if s.kind == "disc":
            if "XM430" in s.note:
                assert xm.horn_holes.depth_max - 0.5 - 1e-9 <= s.engage <= xm.horn_holes.depth_max - 0.3 + 1e-9, s
            else:
                assert te.horn_plate[0] - 1e-9 <= s.engage <= te.horn_plate[1] + 1e-9, s
        elif s.kind == "frame":
            if "XM430" in s.note:
                assert s.engage <= xm.frame_thread.depth_max - 0.3 + 1e-9 and s.engage >= 2.0, s
            else:
                assert te.frame_hole[0] - 1e-9 <= s.engage <= te.frame_hole[1] + 1e-9, s


def test_screw_counts_r3(P, INV):
    """1호기 R3 나사 수: XL430·XC430 혼·아이들러 판은 탭 4개씩, XM430(고관절 롤)은 판마다 7개(끼움 홈 방향 1개 없음), 롤 서보 옆판 3개씩,
    몸통 반쪽을 잇던 M3 4개는 없다(평행 핀)."""
    from cad import fasteners as fz
    c = Counter(s.spec for s in INV)
    assert c["접시머리 M2×5"] == 2 * 2 * 7 and c["접시머리 M2.5×5"] == 2 * 2 * 3
    assert c["접시머리 M2×6"] == 4 * (2 * 13 + 5)                      # 양쪽 13관절 × 판 2 + 혼만 쓰는 5관절
    assert c["접시머리 태핑 M2.6×6"] == 2 * 8 and c["둥근머리 태핑 M2.6×6"] == 12
    assert c["둥근머리 태핑 M2.6×5(동봉)"] <= 5 * 20                    # 서보 20개 동봉품 안
    assert not [s for s in INV if s.kind == "m3" and s.part == "torso_back" and "torso_front" in s.into]
    ex = Counter()
    for name, _, n, _ in fz.extras(P):
        ex[name] += n
    assert ex["아이들러 세트(HN11-I101)"] == 13 and ex["아이들러 세트(HN12-I101)"] == 2 and ex["평행 핀 Ø3×12"] == 4
    assert ex["M3 열압입 인서트"] == 9 and ex["M2 열압입 인서트"] == 2            # M2 인서트는 스위치 모듈 받침 2개뿐(허브 받침은 직접 나사 — 스스로 정한 것 49)
    assert ex["둥근머리 M2×5(허브)"] == 4 and ex["나일론 둥근머리 M2×5(스위치 모듈)"] == 2
    assert all(k.endswith(":disc") for k in fz.unmatched(P))          # 나사 목록에 안 잡힌 구멍은 XL430·XC430 혼 판의 빈 45° 구멍뿐


def test_slide_grooves(P):
    """끼움 홈: 양쪽을 잡는 관절마다 혼 판·아이들러 판 안쪽 면에 하나씩. 깊이 = 돌기 높이 + 여유, 방향은 판 면 안이고 출력 방향과 45°(서포트 없이),
    XL430·XC430 탭 자리(0·90·180·270°)는 모두 남고 홈 방향의 45° 구멍만 없다."""
    from cad.assemblies import robot
    from cad.parts.servo_mount import disc_hole_points
    g, fr = P.servo.geometry, P.frame
    sg = fr.slide_groove
    parts = {p.name: p for p in robot.part_list(P)}
    M = robot.all_mounts(P)
    n = 0
    for j, d in sg.dir.items():
        sv = M[j]
        part = next(p for p in parts.values() if p.printed and p.link == sv.horn_link and any(c.kind == "obox" for c in p.cut)
                    and any(np.allclose(np.cross(np.asarray(c.u), np.asarray(d, float) / np.linalg.norm(d)), 0, atol=1e-9) for c in p.cut if c.kind == "obox"))
        k = "xyz".index(sv.base_axis("z")[1])
        u = np.asarray(d, float) / np.linalg.norm(d)
        assert abs(u[k]) < 1e-9                                        # 판 면 안
        up = np.zeros(3)
        up["xyz".index(part.print_up[1])] = 1.0
        assert abs(abs(u @ up) - math.cos(math.radians(45))) < 1e-6    # 출력 방향과 45°
        face_h = np.asarray(sv.point((0, 0, g.horn.face_z)))
        face_i = np.asarray(sv.point((0, 0, g.idler.face_z)))
        near = [c for c in part.cut if c.kind == "obox" and min(abs(np.asarray(c.center) - f)[k] for f in (face_h, face_i)) < 3.0
                and np.linalg.norm(np.delete(np.asarray(c.center) - face_h, k)) < fr.disc_r]
        slit_w = float(sg.cable_slit.w)                                # 케이블 틈(아이들러 판, 폭 2.4 — test_cable_slits_match_cable_routes가 따로 본다)은 끼움 홈이 아니다
        mine = [c for c in near if abs(c.size[1] - slit_w) > 1e-9]
        assert len(mine) == 2, (j, len(mine))
        assert len(near) - len(mine) == (1 if j[2:] in sg.cable_slit.joints else 0), (j, len(near))
        depths = sorted(round(c.size[2] - P.print.fit_clearance, 3) for c in mine)
        hub = g.horn.hub_top_z - g.horn.face_z
        if any(j.endswith(x) for x in P.servo.xm430_ready):
            hub = max(hub, sg.xm_hub_h)
        assert depths == sorted((round(g.idler.face_z - g.idler.cap_top_z + sg.clearance, 3), round(hub + sg.clearance, 3)))
        for side in ("horn", "idler"):
            pts = disc_hole_points(P, sv, side)
            f = face_h if side == "horn" else face_i
            holes = {tuple(np.round(np.delete(np.asarray(c.center), k), 3)) for c in part.cut
                     if c.kind == "cyl" and c.axis == "xyz"[k] and abs(c.size[0] - fr.horn_hole_d / 2) < 1e-9
                     and c.center[k] - c.size[1] / 2 - 1e-6 <= f[k] <= c.center[k] + c.size[1] / 2 + 1e-6}
            have = [tuple(np.round(np.delete(np.asarray(q), k), 3)) in holes for q in pts]
            assert all(have[0::2]) and sum(have) == len(pts) - 1, (j, side, have)
        n += 1
    assert n == 8


def test_assembly_check_is_current_and_clean(P):
    """조립 검사 요약(docs/assembly/check.json)이 지금 형상·단계 파일로 돌린 것이고 문제가 없다: 넣을 때 걸리는 곳 0, 공구가 닿지 않는 나사 0,
    단계에 넣지 않은 나사 0. 다시 만들기: python -m cad.assembly51 check(약 3분)."""
    from cad.assembly51 import fingerprint
    C = json.loads((DOC / "check.json").read_text(encoding="utf-8"))
    assert C["fingerprint"] == fingerprint(P), "형상이나 단계가 바뀜 — python -m cad.assembly51 check"
    assert C["problems"] == [] and C["unassigned"] == {}
    assert "안 닿음" not in C["tool_classes"] and all(s["clash"] == 0 for s in C["steps"])
    assert sum(C["tool_classes"].values()) == 301 and C["tool_classes"].get("오프셋", 0) == 16
    off = {k for s in C["steps"] for k in s["offset"]}
    assert all("hip_yaw" in k or "neck_pan" in k or "hip_pitch" in k for k in off)   # 칸막이 12 + 고관절 피치 뒷면 아래 4


def test_thigh_strap_leaves_hip_pitch_screw_heads_open(P, INV):
    """허벅지 뒤 웹의 덧살(v0.18, 스스로 정한 것 117·118)은 옆판 바깥 면 위로 솟아 있고, 그래도 고관절 피치 혼·아이들러 나사 머리 위가
    열려 있다 — 허벅지만 놓고 본 공구 길이 재는 길이 그대로다(솟은 만큼 머리 자리를 더 뚫는다: brackets.disc_cuts의 over)."""
    from cad.assembly51 import Scene, _screw_key, tool_free_length
    from cad.parts.leg import _horn_x
    from cad.parts.stops import stop_prims
    from cad.assemblies import robot
    M = robot.all_mounts(P)
    y_out = _horn_x(P, M["l_hip_pitch"], "horn")[1] + P.frame.plate_xm
    y_in = _horn_x(P, M["l_hip_pitch"], "idler")[1] - P.frame.plate_xm
    boxes = [q.bounds() for q in stop_prims(P, "l_thigh") if q.kind == "box"]
    assert max(hi[1] for lo, hi in boxes) > y_out and min(lo[1] for lo, hi in boxes) < y_in      # 덧살이 두 옆판 바깥 면 위로 솟음
    sc = Scene(P)
    tool = P.assembly.tool
    n = 0
    for s in INV:
        if _screw_key(s) in ("l_thigh <- l_hip_pitch horn", "l_thigh <- l_hip_pitch idler"):
            free, who = tool_free_length(sc, ["l_thigh"], {}, s, tool.shaft_d, tool.reach)
            assert who is None and free == tool.reach, (_screw_key(s), free, who)
            n += 1
    assert n == 2 * P.servo.geometry.disc_holes.count                                             # XL430 혼 4 + 아이들러 4


def test_every_screw_is_in_a_step(P, INV):
    from cad.assembly51 import Scene, _screw_key, load_steps
    sc = Scene(P)
    keys = Counter()
    for sub in load_steps(sc):
        for st in sub["steps"]:
            for k in st.get("screws", []):
                keys[" <- ".join(t.strip() for t in k.split("<-"))] += 1
    inv = {_screw_key(s) for s in INV}
    assert set(keys) == inv and max(keys.values()) == 1


def test_ankle_roll_slide_is_free(P):
    """끼움 홈으로 넣는 길 하나를 직접 확인(발 ← 발목 롤 서보, 가장 빠른 것): 홈 방향으로 밀어 넣을 때 겹침 0, 홈 반대 방향으로는 걸린다."""
    from cad.assembly51 import Scene, groove_world, slide
    sc = Scene(P)
    d = groove_world(sc, "l_ankle_roll", {})
    assert slide(sc, ["l_ankle_roll_servo"], ["l_foot"], {}, d, 15.0, step=1.5) == []
    assert slide(sc, ["l_ankle_roll_servo"], ["l_foot"], {}, -d, 15.0, step=1.5)


def test_servo_table(P):
    """서보 설정 표: ID 1~20(SPEC 3장), 위치 한계가 관절 범위를 서보 값으로 옮긴 것, XM430만 전류 기반 위치 모드, 아이들러 15개.
    방향이 반대인 서보는 Drive Mode 반대 비트를 켜고, 그러면 서보의 위치 값도 뒤집히므로 한계는 모든 관절이 2048 + 각 ÷ 단위다(단계 4-1에서 고침)."""
    from cad.docs51 import servo_rows
    rows = servo_rows(P)
    assert [r["id"] for r in rows] == list(range(1, 21))
    unit = P.actuators.pulse_deg
    for r in rows:
        lo, hi = r["range"]
        assert r["max"] - r["min"] == pytest.approx((hi - lo) / unit, abs=1.0)
        assert 0 <= r["min"] <= 2048 <= r["max"] <= 4095
        assert r["min"] == pytest.approx(2048 + lo / unit, abs=0.51) and r["max"] == pytest.approx(2048 + hi / unit, abs=0.51)
        if r["reverse"]:                                    # 반대 비트를 켜지 않았다면의 값은 2048을 기준으로 뒤집힌 것
            assert r["raw_min"] == pytest.approx(4096 - r["max"], abs=1) and r["raw_max"] == pytest.approx(4096 - r["min"], abs=1)
        else:
            assert (r["raw_min"], r["raw_max"]) == (r["min"], r["max"])
        assert (r["mode"] == 5) == r["model"].startswith("XM430")
    assert sum(r["idler"] for r in rows) == 15 and sum(r["model"].startswith("XC430") for r in rows) == 2
    by = {r["joint"]: r for r in rows}
    for j in ("shoulder_pitch", "hip_pitch", "knee", "ankle_pitch"):          # y축 관절: 좌우 서보가 거울이라 방향 비트가 반대
        assert by["l_" + j]["reverse"] != by["r_" + j]["reverse"], j
    for j in ("shoulder_roll", "elbow", "hip_yaw", "hip_roll", "ankle_roll"):  # x·z축 관절: 범위 부호가 좌우 반대이고 방향 비트는 같다
        assert by["l_" + j]["reverse"] == by["r_" + j]["reverse"], j
    assert by["l_hip_roll"]["current"] and not by["l_knee"]["current"]


def test_mass_with_idlers_within_limit(P):
    """1호기 R3 모델: 아이들러 세트 15개가 들어가고(혼 링크 쪽), 서보를 뺀 질량이 상한 1,465 g 안. 손 속 비움·발바닥 띠 패드·케이블 길이 맞춤이 켜져 있다."""
    import mujoco
    from cad.assemblies import robot
    from sim.stage3 import model as md
    A = robot.assembly(P)
    fb = md.fastener_by_link(P, A, "xmc")
    fm = P.fastener_mass_g
    assert fb["l_hip_yaw_link"] > fm.idler.XM430 and fb["l_thigh"] > 2 * fm.idler.XL430
    m = mujoco.MjModel.from_xml_path(str(md.OUT / "robot_stage3_xmc.xml"))
    servo = 16 * P.actuators.XL430.mass + 2 * P.actuators.XC430.mass + 2 * P.actuators.XM430.mass
    non_servo = m.body_subtreemass[1] * 1000.0 - servo
    assert non_servo <= P.mass_budget_g.non_servo_max - 10.0          # 어림 값이 섞여 있어 여유 10 g 이상을 지킨다(SPEC v1.17 전원 배선을 넣기 전에는 15 g — 스스로 정한 것 51)
    assert P.arm_parts.hand_cavity.wall >= P.print.min_wall_structural and P.foot_parts.pad_ring_w > 0 and P.cables.cut_to_length


def test_documents(P):
    """문서: 조립 설명서(단계마다 그림), BOM(아이들러 세트·두 줄 선택·확인 날짜), 출력 목록(27개)."""
    from cad.assembly51 import Scene
    from cad.docs51 import _walk
    man = (DOC / "README.md").read_text(encoding="utf-8")
    sc = Scene(P)
    for sub, st, present, moving in _walk(sc):
        assert f"**{st['id']}.**" in man and (DOC / "img" / f"step_{st['id']}.png").exists(), st["id"]
    for word in ("서보 설정 표", "배선", "실물 확인 항목", "취급 주의", "전원이 꺼진 채 다리를 손으로 깊이 접지 않는다", "끼움 홈",
                 "4-2. 전원 허브(만능기판) 만들기", "납땜 순서", "테스터로 확인", "핀 1 GND · 핀 2 VDD · 핀 3 DATA", "4-3. 스위치 모듈(Pololu #2813)",
                 "강제 끄기 구멍", "XT30을 뽑는다", "펌웨어 메모", "걷기 10분 뒤"):                 # SPEC v1.17 6절: 설명서에 넣을 것
        assert word in man, word
    assert "LTC2954 /KILL" in man and "전원 보드" not in man                         # 예전 기판은 극성 비교 한 줄에만 남는다
    for img in ("wiring.png", "hub_layout.png", "force_off.png"):
        assert (DOC / "img" / img).exists() and f"img/{img}" in man, img
    bom = (DOC / "bom.md").read_text(encoding="utf-8")
    for word in ("HN11-I101", "HN12-I101", "XC430-W240-T", "발목 롤 R4", "226,600원", "2026-11-13", "XL430-W250-T", "Pololu #2813", "만능기판", "JST B3B-EH-A",
                 "1N4148", "MR30", "미확인"):
        assert word in bom, word
    assert "LTC2954CTS8" not in bom and "SQD40031EL_GE3" not in bom                 # 직접 만드는 기판 부품은 1호기 목록에 없다(SPEC v1.17)
    assert (ROOT / "hardware" / "power_board_candidate" / "README.md").exists()         # 회로와 계산은 판매판 후보로 남긴다
    pl = (DOC / "print_list.md").read_text(encoding="utf-8")
    assert pl.count("| ") > 17 * 9 and "27개" in pl and "서포트" in pl


def test_xc430_official_step_matches_servo_geometry(P):
    """SPEC 12장 14: 1호기 무릎 XC430-W240의 공식 STEP(ROBOTIS download no=1691)이 브래킷을 그린 서보 형상(params servo.geometry — XL430 공식 STEP에서 잰 값)과
    같다: 몸체 28.5 × 46.5 × 34·축 자리, 혼 면·돌기 끝, 아이들러 면·마개 끝, 혼·아이들러의 M2 탭 4개(PCD 16, 0·90·180·270°). 프레임 구멍(Ø2.1 깊이 4.0)은
    공식 도면(no=1690, 2019-03-07)에서 XL430 도면과 같은 자리·치수임을 눈으로 대조했다(docs/reports/stage51.md)."""
    from build123d import import_step
    f = ROOT / "vendor" / "robotis" / "XC430-W240.step"
    if not f.exists():
        pytest.skip("vendor/robotis/XC430-W240.step 없음 — python -m cad.vendor fetch")
    g = P.servo.geometry
    W, H, D = P.servo.body
    sol = [(s.volume, s.bounding_box()) for s in import_step(str(f)).solids()]
    body = [b for v, b in sol if v > 5000]
    lo = np.min([[b.min.X, b.min.Y, b.min.Z] for b in body], axis=0)
    hi = np.max([[b.max.X, b.max.Y, b.max.Z] for b in body], axis=0)
    assert np.allclose(lo, [-W / 2, g.axis_to_top - H, -D / 2], atol=0.02) and np.allclose(hi, [W / 2, g.axis_to_top, D / 2], atol=0.02)
    horn = next(b for v, b in sol if 900 < v < 1200)
    assert horn.max.Z == pytest.approx(g.horn.hub_top_z, abs=0.02) and horn.size.X == pytest.approx(g.horn.d, abs=0.02)
    idler = next(b for v, b in sol if 600 < v < 900)
    assert idler.min.Z == pytest.approx(g.idler.face_z, abs=0.02) and idler.size.X == pytest.approx(g.idler.d, abs=0.02)
    cap = next(b for v, b in sol if 150 < v < 300 and b.min.Z < g.idler.face_z)
    assert cap.min.Z == pytest.approx(g.idler.cap_top_z, abs=0.02)
    ins = [b for v, b in sol if 8 < v < 10]                              # 황동 인서트(M2 탭) 8개: 혼 4 + 아이들러 4
    assert len(ins) == 8
    r = g.disc_holes.pcd / 2
    want = {(r, 0.0), (-r, 0.0), (0.0, r), (0.0, -r)}
    for z_sign in (1, -1):
        got = {(round((b.min.X + b.max.X) / 2, 1), round((b.min.Y + b.max.Y) / 2, 1)) for b in ins if (b.min.Z + b.max.Z) * z_sign > 0}
        assert got == want
    top = max(b.max.Z for b in ins)
    assert top == pytest.approx(g.horn.face_z, abs=0.02)                 # 혼 면 = 인서트 윗면


def test_connector_keepouts_are_clear(P):
    """커넥터에 손이 닿는지(SPEC 5-1): 쓰는 커넥터의 금지 공간(짝 플러그 + 케이블 굽힘 — OpenCR 4곳, 허브 포트, 스위치 모듈 선)이 다 조립한 상태에서 비어 있다."""
    C = json.loads((DOC / "check.json").read_text(encoding="utf-8"))
    assert C["keepout_clashes"] == []


def test_cable_slits_match_cable_routes(P):
    """케이블 틈(스스로 정한 것 46): 케이블이 축으로 지나는 관절 가운데 아이들러 판이 있는 것 = frame.slide_groove.cable_slit.joints,
    그 관절의 아이들러 판마다 끼움 홈 방향으로 폭 w 틈이 하나씩(왼쪽 6개: 요 링크 1, 허벅지 2, 정강이 1, 위팔 2)."""
    from cad.assemblies import robot
    from cad.cables import lengths
    from cad.fasteners import inventory
    cs = P.frame.slide_groove.cable_slit
    through = {j[2:] for r in lengths(P) for j in r["joints"] if j.startswith("l_")}
    with_idler = {x.into.split(" ")[0][2:] for x in inventory(P) if x.kind == "disc" and x.into.endswith(" idler") and x.into.startswith("l_")}
    assert set(cs.joints) == through & with_idler
    n = {}
    for p in robot.part_list(P):
        if p.printed and p.name.startswith("l_"):
            k = sum(1 for c in p.cut if c.kind == "obox" and abs(c.size[1] - float(cs.w)) < 1e-9)
            if k:
                n[p.name] = k
    assert n == {"l_hip_yaw_link": 1, "l_thigh": 2, "l_shin": 1, "l_upper_arm": 2}


def test_hub_layout_file(P):
    """만능기판 허브(SPEC v1.17 7장): 배치 파일이 스스로 맞고(구멍 겹침·넷 연결·고정 구멍), params와 같고, 포트 7개·핀 순서 1 GND 2 VDD 3 DATA,
    VDD·GND는 16 AWG 이상 버스선, JST EH 3핀(5.00 mm)이 2.54 mm 구멍 두 칸(5.08 mm)에 바깥 핀 0.04 mm 차이로 들어간다."""
    from cad.docs51 import hub_check, hub_data
    assert hub_check(P) == []
    H = hub_data()
    pp = P.battery.power_path
    assert len(H["ports"]) == pp.hub_ports == 7 and pp.switch == "pololu_2813_hp" and pp.hub == "perfboard_tht"
    assert {b["net"] for b in H["bus"]} == {"VDD", "GND"} and all(int(b["awg"]) <= pp.bus_wire_awg_max for b in H["bus"])
    assert H["pin_order"] == {1: "GND", 2: "VDD", 3: "DATA"} and H["rows"]["DATA"] < H["rows"]["VDD"] < H["rows"]["GND"]
    assert (2 * P.torso_parts.hub_board.grid - 5.0) / 2 == pytest.approx(0.04)
    assert {"DATA", "BTN", "A", "OFF", "SENSE", "5V", "5V_X", "TX", "RX", "GND"} <= {w["net"] for w in H["wires"]}   # "OFF"가 참·거짓으로 읽히면 여기서 걸린다
    assert len(H["solder_order"]) >= 6 and len(H["checks"]) >= 5


def test_hub_board_clears_servo_backs(P):
    """허브 자리(스스로 정한 것 49): 아래 받침이 고관절 요 서보 뒷면 고리 위 0.5 mm 이상, 기판 위 끝이 목 팬 서보 뒷면 고리 아래 0.5 mm 이상,
    받침은 인서트 없이 M2 나사가 직접 물리는 구멍(Ø1.7)."""
    from cad.assemblies import robot as rb
    from cad.parts import torso
    F, M = rb.frames(P), rb.all_mounts(P)
    T = torso.layout(P, F)
    B = torso.board_frame(P, T)
    g, hs = P.servo.geometry, P.torso_parts.hub_board.screw
    yaw_ring = M["l_hip_yaw"].point((0, 0, g.idler.face_z))[2]          # 요 서보(혼이 아래) 뒷면 고리 윗면
    pan_ring = M["neck_pan"].point((0, 0, g.idler.face_z))[2]           # 목 팬 서보(혼이 위) 뒷면 고리 아랫면
    low = min(z for _, z in B["holes"]) - (hs.hole_d / 2 + hs.wall)
    assert low - yaw_ring >= 0.5 and pan_ring - B["z1"] >= 0.5
    front = torso.front_half(P, F, M)
    assert sum(1 for c in front.cut if c.kind == "cyl" and c.axis == "x" and abs(c.size[0] - hs.hole_d / 2) < 1e-9) == 4
    assert hs.depth <= P.torso_parts.hub_board.standoff - 0.4          # 구멍이 칸막이까지 뚫리지 않는다


def test_switch_module_and_force_off_hole(P):
    """스위치 모듈(Pololu #2813, SPEC v1.17): 뒤벽의 강제 끄기 구멍이 기판 버튼 누름대 가운데 앞에 있고, 깊이 = 벽 + 받침 − 누름대 높이,
    MOSFET 위로 공기 틈 1 mm 이상(PLA에서 띄운다), 받침 2개는 가운데 GND 큰 구멍 자리. 공식 STEP이 있으면 크기를 대조한다."""
    from cad.assemblies import robot as rb
    from cad.parts import torso
    F, M = rb.frames(P), rb.all_mounts(P)
    T = torso.layout(P, F)
    S = torso.switch_frame(P, T)
    tp = P.torso_parts
    sm = tp.switch_module
    back = torso.back_half(P, F, M)
    holes = [c for c in back.cut if c.kind == "cyl" and c.axis == "x" and abs(c.size[0] - sm.force_off_hole_d / 2) < 1e-9]
    assert len(holes) == 1
    assert holes[0].center[1] == pytest.approx(S["button"][0], abs=0.05) and holes[0].center[2] == pytest.approx(S["button"][1], abs=0.05)
    assert sm.force_off_hole_d <= min(sm.button.size) + 0.6             # 구멍이 누름대보다 크게 벗어나지 않는다(클립이 옆으로 빠지지 않게)
    assert S["button_depth"] == pytest.approx(tp.shell + sm.standoff - sm.button.top_h)
    assert sm.standoff - sm.comp_h >= 1.0
    ins = P.fasteners.m2_insert
    mounts = [c for c in back.cut if c.kind == "cyl" and c.axis == "x" and abs(c.size[0] - ins.hole_d / 2) < 1e-9]
    assert sorted((round(c.center[1], 2), round(c.center[2], 2)) for c in mounts) == sorted((round(y, 2), round(z, 2)) for y, z in S["mounts"])
    assert len(sm.mount_holes) == 2 and S["z1"] <= T["lid0"] and S["z0"] >= T["zb"] + P.torso.controller.size[1]
    f = ROOT / sm.step_file
    if f.exists():
        from build123d import import_step
        b = import_step(str(f)).bounding_box()
        assert (b.size.X, b.size.Y) == pytest.approx((sm.size[0], sm.size[1]), abs=0.02)
        assert b.size.Z == pytest.approx(sm.size[2] + sm.comp_h, abs=0.02)

