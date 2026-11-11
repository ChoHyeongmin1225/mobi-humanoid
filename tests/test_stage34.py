"""단계 3.4 A 테스트: SPEC v1.8 정지턱 설계 하중·전류 제한, 무릎 범위 115(정지턱 120), 질량 상한(3.4 A 사용자 답),
carve(판 국소 홈), 정지턱 힘 표(sim/scripts/stops34.py — 정지 각·서보 틈·응력·처짐), 정지턱 부품의 출력 방향과 서포트."""
import mujoco
import numpy as np
import pytest

from cad.params import load
from sim.stage3 import model as md


@pytest.fixture(scope="module")
def P():
    return load()


def test_spec_v18_values(P):
    """SPEC v1.8: 설계 하중(XL430 12.6 V 스톨 1.59, 무릎 2.0, 고관절 롤 XM430 전류 제한 1.6 N·m), XM430 전류 기반 위치 제어(모드 5),
    EEPROM 전류 제한 값이 그 토크 아래(kt 최댓값 기준), 무릎 범위 0~115."""
    a = P.actuation
    assert P.stop_check.stall_12v6_nm.XL430 == 1.59
    assert a.knee_stop_design_torque == 2.0
    assert a.xm430_mode == 5
    unit = a.current_unit_ma / 1000.0
    kt = {k: max(v) for k, v in a.kt_nm_per_a.items()}
    assert a.hip_roll_current_limit.register * unit * kt["XM430-W350-T"] <= a.hip_roll_current_limit.torque_nm
    for k, reg in a.knee_xm430_current_limit.items():
        assert reg * unit * kt[k] <= a.knee_stop_design_torque
    assert tuple(P.joint_ranges.l_knee) == (0, 115) and tuple(P.joint_ranges.r_knee) == (0, 115)


def test_mass_limits_user_answer(P):
    """3.4 A 사용자 답(2026-11-11): 서보를 뺀 상한 1,385 g(R0 총 2,579 g), 외장 포함 1,445 g. 단계 3 R0 모델(xmr) 질량이 그 안 —
    외장 덮개 자리값(exterior.placeholder_on, 3.4 B~D)이 켜져 있으면 그것을 빼고 1,385, 넣고 1,445와 비교."""
    import re
    b = P.mass_budget_g
    assert b.non_servo_max == 1385 and b.total_max == 2579 and P.exterior.non_servo_max_g == 1445
    assert sum(P.exterior.placeholder_g.values()) * 2 <= P.exterior.cover_max_g
    servo = 18 * P.actuators.XL430.mass + 2 * P.actuators.XM430.mass
    path = md.OUT / "robot_stage3_xmr.xml"
    m = mujoco.MjModel.from_xml_path(str(path))
    cover = sum(float(x) for x in re.findall(r'name="[^"]*__cover\d"[^>]*mass="([0-9.e-]+)"', path.read_text(encoding="utf-8"))) * 1000.0
    r0 = m.body_subtreemass[1] * 1000.0
    assert (cover > 0) == bool(P.exterior.placeholder_on)
    assert r0 - cover <= b.total_max
    assert r0 - cover - servo <= b.non_servo_max
    assert r0 - servo <= P.exterior.non_servo_max_g


def test_design_torque(P):
    from sim.scripts.stops34 import design_torque
    assert design_torque(P, "l_knee")[1] == 2.0
    assert design_torque(P, "r_hip_roll")[1] == P.actuation.hip_roll_current_limit.torque_nm
    for j in ("neck_tilt", "l_ankle_pitch", "r_shoulder_pitch", "l_hip_yaw"):
        assert design_torque(P, j)[1] == 1.59


def test_carve():
    """carve: 상자 목록에서 구멍 상자를 뺀 상자들(STL과 MJCF가 같은 모양). 부피 = 원래 − 겹친 곳, 원기둥이 구멍에 걸리면 오류."""
    from cad.parts.prim import Prim, carve
    a = Prim.box((0.0, 0.0, 0.0), (10.0, 10.0, 3.0))
    hole = Prim.box((2.0, -1.0, 2.0), (5.0, 4.0, 4.0))
    out = carve([a], hole)
    assert 1 <= len(out) <= 6
    vol = sum(float(np.prod(np.array(p.bounds()[1]) - np.array(p.bounds()[0]))) for p in out)
    assert vol == pytest.approx(10 * 10 * 3 - 3 * 4 * 1)
    for p in out:
        lo, hi = (np.array(v) for v in p.bounds())
        ov = np.minimum(hi, (5.0, 4.0, 4.0)) - np.maximum(lo, (2.0, -1.0, 2.0))
        assert np.any(ov <= 1e-9)
    assert carve([Prim.box((20.0, 0.0, 0.0), (30.0, 1.0, 1.0))], hole)[0].bounds() == ((20.0, 0.0, 0.0), (30.0, 1.0, 1.0))
    with pytest.raises(ValueError):
        carve([Prim.cyl((3.0, 0.0, 3.0), 1.0, "y", 0.0, 5.0)], hole)


def test_print_orientations(P):
    """단계 3.4: 정지턱이 붙은 부품 출력 방향 — 어깨 +y(혼 판을 베드에), 윗덮개 +x(뒤 끝을 베드에), 정강이 −x(앞벽을 베드에)."""
    from cad.assemblies import robot as rb
    parts = {p.name: p for p in rb.assembly(P)["parts"]}
    assert parts["l_shoulder"].print_up == "+y"
    assert parts["torso_top"].print_up == "+x"
    assert parts["l_shin"].print_up == "-x"
    assert parts["l_hip_roll_link"].print_up == "-z" and parts["l_ankle_link"].print_up == "+y"


@pytest.mark.slow
def test_stop_parts_need_no_support(P):
    """SPEC 9장: 정지턱이 붙은 부품은 출력 방향에서 서포트 0(오버행은 다리 놓기 20 mm 이하만). 롤 링크는 덮개 높이 출력 갈비로
    윗판(나사 자리 면)을 다리 놓기로 뽑는다."""
    from cad import checks2 as ck
    from cad.assemblies import robot as rb
    parts = {p.name: p for p in rb.assembly(P)["parts"]}
    sc = P.stage2_checks
    bad = {}
    for name in P.stops:
        p = parts[name]
        s = ck.on_bed(p.solid, p.print_up)
        ov = ck.overhangs(s, P.print.overhang_deg, sc.small_hole_r, sc.bed_tol)
        sup = sum(a for a, w, h in ov if w > P.print.max_bridge)
        if sup > 1.0:
            bad[name] = round(sup)
    assert not bad, bad


@pytest.mark.slow
def test_stops_force_table_passes(P):
    """SPEC v1.8: 정지턱마다(왼쪽·목, 어깨 피치는 롤 5개) 범위 + 4.5~5.5°에서 출력물끼리 처음 닿고, 정지 자세 서보 틈 1.0 mm 이상,
    설계 하중 ÷ 닿는 반지름의 힘에서 붙은 면·내민 끝 단면의 σ·τ ≤ 허용, 처짐 < 그 자리 서보 틈. 무릎 120°는 고관절 −90~−25°에서
    서보 틈 1.0 mm 이상."""
    from sim.scripts import stops34 as S
    R = S.check(P)
    bad = []
    for r in R["rows"]:
        g = r.get("servo_gap")
        w = max([S.worst_ratio(f) for f in r.get("forces", [])] or [0.0])
        dmax = max([q.get("deflect_mm", 0.0) for f in r.get("forces", []) for q in f["rows"]] or [0.0])
        ok = (r["beyond"] is not None and 4.5 <= r["beyond"] <= 5.5 and r.get("pla_only")
              and (g is None or (g[0] >= P.stop_check.servo_gap_min and dmax < g[0])) and w <= 1.0)
        if not ok:
            bad.append((r["joint"], r["dir"], r["beyond"], g, round(w, 2), round(dmax, 3)))
    assert not bad, bad
    assert len({(r["joint"], r["dir"]) for r in R["rows"]}) == 22
    gaps = [k["servo_gap"][0] for k in R["knee_scan"] if k["servo_gap"]]
    assert gaps and min(gaps) >= P.stop_check.servo_gap_min


def test_xm430_current_limit_in_sim(P):
    """SPEC v1.8: 시뮬 구동기 토크 상한 = 전류 제한 토크(고관절 롤 1.597, 무릎 XM430 2.0 아래). 순간 최대 한도도 그 값을 넘지 않는다."""
    from sim.stage3.servo import Sim, current_limit_nm
    assert current_limit_nm(P, "l_hip_roll", "XM430") == pytest.approx(328 * 0.00269 * 1.810)
    assert current_limit_nm(P, "r_knee", "XM430") <= 2.0 and current_limit_nm(P, "l_knee", "XM430W210") <= 2.0
    assert current_limit_nm(P, "l_knee", "XL430") == float("inf")
    S = Sim("xmr", P)
    for i, j in enumerate(S.joints):
        if j.endswith("hip_roll"):
            assert S.cur_lim[i] == pytest.approx(1.597, abs=1e-3) and S.sp[i]["peak_lim"] <= S.cur_lim[i]
        else:
            assert S.cur_lim[i] == float("inf")


def test_walk_short_judge():
    """SPEC v1.5 5: 옆걸음 40은 가장 무거운 10초 창을 한 번으로, 나머지를 서기로 채운 1분 창 RMS."""
    from sim.stage3.gate32 import walk_short_judge
    r = {"joints": {"l_knee": {"rms": 0.4, "peak": 0.5, "peak_lim": 0.9, "rms_lim": 0.28, "pass": False}}}
    stand = {"joints": {"l_knee": {"rms_all": 0.2}}}
    walk_short_judge(r, stand, 60.0, 10.0)
    v = r["joints"]["l_knee"]
    assert v["rms60"] == pytest.approx(((0.4 ** 2 * 10 + 0.2 ** 2 * 50) / 60) ** 0.5, abs=1e-3)
    assert v["pass"] is True and v["pass10"] is False


def test_cop_log_and_options(P):
    """3.4 B·D: 발마다 압력 중심 → 발끝 여유(서 있으면 발바닥 앞 끝까지 수십 mm), 엔코더 양자화·서보 안 백래시(다리 앞뒤 관절, 엔코더는 출력축)."""
    import math
    import sim.stage3.servo as sv
    sv.LOG_COP, sv.ENCODER_DEG, sv.BACKLASH_DEG = True, 0.088, 0.25
    try:
        S = sv.Sim("xmr", P)
        S.set_pose({})
        for _ in range(25):
            S.command({})
            S.step_policy()
        tm = S.toe_margin()
        assert tm is not None and 30.0 < tm["min"] < P.foot.size[0]
        bl = [j for j in S.joints if j.endswith(tuple(sv.BACKLASH_JOINTS))]       # 다리 앞뒤 사슬(발목 피치·무릎·고관절 피치) 6개
        assert sorted(S.joints[i] for i in S.gi) == sorted(bl) and len(bl) == 6 and S.bl_output
        q = S.joint_angles()
        step = math.radians(0.088)
        assert np.allclose(np.round(q / step) * step, q)
    finally:
        sv.LOG_COP, sv.ENCODER_DEG, sv.BACKLASH_DEG = False, 0.0, 0.0


def test_cover_placeholder(P):
    """외장 자리값(3.4 B~D): 허벅지·정강이·위팔·아래팔마다 앞 면·바깥 면 가운데에 반씩, 양쪽 합 50 g."""
    from cad.assemblies import robot as rb
    from sim.stage3.model import cover_placeholder
    from sim.stage3.gate import _Override
    A = rb.assembly(P)
    with _Override(P.exterior, {"placeholder_on": True}):
        tot, n = 0.0, 0
        for L in A["links"].values():
            pts = cover_placeholder(P, L, [p for p in A["parts"] if p.link == L.name])
            n += len(pts)
            tot += sum(g for _, g in pts)
            if pts:
                (front, _), (outer, _) = pts
                assert front[0] > 0                                       # 앞 면(+x)
                assert (outer[1] > 0) == L.name.startswith("l_")          # 바깥 면(왼쪽 +y, 오른쪽 −y)
    assert n == 16 and tot == pytest.approx(2 * sum(P.exterior.placeholder_g.values()))


@pytest.mark.slow
def test_estimator_turn_in_place(P):
    """앞뒤 추정 보정은 발(몸) 앞뒤로 잰 값이라 계획 머리 방향으로 돌려 넣는다 — 세계 x로 넣으면 제자리 회전에서 되먹임이 깨져
    무작위 0번 벌이 16 s에 넘어졌다(3.4 B에서 찾음)."""
    import math
    from sim.stage3 import gate31 as g31, gate32 as g32, gate33 as g33
    from sim.stage3.gate import _Override, random_cases
    g33._use_best33()
    gp = g32.gaits_for(P, "R0")[0]["turn_12"]["gp"]
    c = random_cases(P, 1, P.stage3.random.seed)[0]
    rr = dict(c)
    rr["com_mm"] = np.array(c["com_mm"])
    with _Override(P.stage3.com_x_est, {"enabled": True}):
        r, _ = g31.walk31(P, "R0", "turn_12", gp, rand=rr, volts=float(P.actuation.judge_voltage), monitor_every=0, dist_every=0)
    assert r["ok"]
