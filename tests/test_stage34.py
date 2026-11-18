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
    EEPROM 전류 제한 값이 그 토크 아래(kt 최댓값 기준). 무릎 범위는 v0.12(SPEC v1.12)부터 0~103(정지턱 108) — 3.4 때는 0~115."""
    a = P.actuation
    assert P.stop_check.stall_12v6_nm.XL430 == 1.59
    assert a.knee_stop_design_torque == 2.0
    assert a.xm430_mode == 5
    unit = a.current_unit_ma / 1000.0
    kt = {k: max(v) for k, v in a.kt_nm_per_a.items()}
    assert a.hip_roll_current_limit.register * unit * kt["XM430-W350-T"] <= a.hip_roll_current_limit.torque_nm
    for k, reg in a.knee_xm430_current_limit.items():
        assert reg * unit * kt[k] <= a.knee_stop_design_torque
    assert tuple(P.joint_ranges.l_knee) == (0, 103) and tuple(P.joint_ranges.r_knee) == (0, 103)


def test_mass_limits_user_answer(P):
    """SPEC v1.10: 서보를 뺀 상한 1,465 g = 구조 1,385(3.4 A 답) + 머리 +15 + 조립 여유 65(외장 0), R3 총 2,674 g. 단계 3 R3 모델(xmc —
    덮개 없음, 외장 자리값 0)이 그 안이고 자리값 덩어리가 없다."""
    b = P.mass_budget_g
    assert b.non_servo_max == 1465 and b.total_max == 2674 and b.exterior == 0 and b.assembly_margin == 65 and b.head == 325
    assert P.finish.sim_exterior_placeholder_g == 0 and P.finish.covers == "none"
    servo = 16 * P.actuators.XL430.mass + 2 * P.actuators.XC430.mass + 2 * P.actuators.XM430.mass
    path = md.OUT / "robot_stage3_xmc.xml"
    m = mujoco.MjModel.from_xml_path(str(path))
    assert "__cover" not in path.read_text(encoding="utf-8")
    r3 = m.body_subtreemass[1] * 1000.0
    assert r3 <= b.total_max
    assert r3 - servo <= b.non_servo_max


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
    윗판(나사 자리 면)을 다리 놓기로 뽑는다.
    굴림 발판(v0.18)은 예외를 적어 둔 부품이다: 베드에 놓는 발바닥의 굽은 면(support_under 아래에서 시작하는 면)에만 서포트가 서고 —
    고무 패드를 붙이는 면이라 서보와 맞닿지 않는다(SPEC 9장 '남으면 맞닿지 않는 면에만 두고 이유를 적는다') — 그 위의 정지턱 갈비·받침판에는 없어야 한다.
    그런 예외를 적은 부품은 발판뿐이다."""
    from cad import checks2 as ck
    from cad.assemblies import robot as rb
    parts = {p.name: p for p in rb.assembly(P)["parts"]}
    sc = P.stage2_checks
    bad = {}
    for name in P.stops:
        p = parts[name]
        s = ck.on_bed(p.solid, p.print_up)
        ov = ck.overhangs(s, P.print.overhang_deg, sc.small_hole_r, sc.bed_tol)
        low = float(p.support_under or 0.0)
        sup = sum(a for a, w, h in ov if w > P.print.max_bridge and not (low and h <= low))
        if sup > 1.0:
            bad[name] = round(sup)
    assert not bad, bad
    assert {p.name for p in parts.values() if p.support_under} <= {"l_foot", "r_foot"}


@pytest.mark.slow
def test_stops_force_table_passes(P):
    """SPEC v1.8: 정지턱마다(왼쪽·목, 어깨 피치는 롤 5개) 범위 + 4.5~5.5°에서 출력물끼리 처음 닿고, 정지 자세 서보 틈 1.0 mm 이상,
    설계 하중 ÷ 닿는 반지름의 힘에서 붙은 면·내민 끝 단면의 σ·τ ≤ 허용, 처짐 < 그 자리 서보 틈. 무릎 120°는 고관절 −90~−25°에서
    서보 틈 1.0 mm 이상."""
    from sim.scripts import stops34 as S
    R = S.check(P)
    bad = []
    for r in R["rows"]:                                   # v0.15: 판정은 stops34.passes(어깨 선반 뒤 날개 행·선반 끝 위아래 처짐 포함)
        ok, w, dmax = S.passes(P, r)
        if not ok:
            bad.append((r["joint"], r["dir"], r.get("label"), r["beyond"], r.get("servo_gap"), round(float(w), 2), round(float(dmax), 3)))
    assert not bad, bad
    assert len({(r["joint"], r["dir"]) for r in R["rows"]}) == 22
    labels = [r.get("label") for r in R["rows"] if r["joint"] == "l_shoulder_roll" and r["dir"] == "-"]
    assert labels == ["shelf", "wing"]                    # 어깨 롤 안쪽: 선반(팔 내림) + 날개(팔 듦)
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
    """3.4 B·D: 발마다 압력 중심 → 발끝 여유(서 있으면 평평하게 디디는 구간의 앞 끝까지 그 길이의 절반쯤), 엔코더 양자화·서보 안 백래시(다리 앞뒤 관절, 엔코더는 출력축)."""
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
        from cad.parts.leg import support_x
        sx0, sx1 = support_x(P)                                  # 평평하게 디디는 구간(굴림 발판 v0.18이면 가운데 49 mm — 발끝 여유는 그 앞 끝까지)
        assert tm is not None and 0.4 * (sx1 - sx0) < tm["min"] < sx1 - sx0
        bl = [j for j in S.joints if j.endswith(tuple(sv.BACKLASH_JOINTS))]       # 다리 앞뒤 사슬(발목 피치·무릎·고관절 피치) 6개
        assert sorted(S.joints[i] for i in S.gi) == sorted(bl) and len(bl) == 6 and S.bl_output
        q = S.joint_angles()
        step = math.radians(0.088)
        assert np.allclose(np.round(q / step) * step, q)
    finally:
        sv.LOG_COP, sv.ENCODER_DEG, sv.BACKLASH_DEG = False, 0.0, 0.0


def test_no_exterior_placeholder(P):
    """v1.11: 외장 자리값은 0이고, 0이 아니면 모델을 만들지 않는다(덮개 자리값 코드는 git 기록에만)."""
    from sim.stage3.gate import _Override
    assert md.exterior_placeholder_g(P) == 0.0
    with _Override(P.finish, {"sim_exterior_placeholder_g": 50}):
        with pytest.raises(ValueError):
            md.exterior_placeholder_g(P)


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
