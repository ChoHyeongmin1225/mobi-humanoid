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
