"""단계 2(부품 CAD) 테스트: 부품 형상, MJCF, 관절 범위 간섭, 크기·질량, 나사 물림, 발 모양."""
import pytest

from cad.assemblies import robot as rb
from cad.params import load

# 몸통·같은 사슬 접촉이 범위 안에서 남은 관절(사용자 결정 대기 — docs/reports/stage2.md 9장 1번).
# 고쳐지거나 범위가 바뀌면 이 목록을 줄인다.
KNOWN_IN_RANGE = {("l_knee", "+"), ("r_knee", "+")}
# 범위 끝 ~ 범위 + 5° 사이에서 부품끼리 먼저 닿는 곳: v0.8(SPEC v1.4)부터 없음 — 발끝 올림 범위를 43°로 줄여 −48° 접촉이
# 정지턱이 됐고, 관절마다 정지턱이 +5°에 닿는다(tests/test_stage33.py)
KNOWN_BEFORE_STOP: set = set()


@pytest.fixture(scope="module")
def P():
    return load()


@pytest.fixture(scope="module")
def A(P):
    return rb.assembly(P, cad_mass=True)


@pytest.fixture(scope="module")
def model(P, A):
    import mujoco

    from sim.scripts import gen_mjcf2
    return mujoco.MjModel.from_xml_string(gen_mjcf2.to_xml(P, A["links"], A["parts"], A["masses"]))


def test_printed_parts_are_single_valid_solids(A):
    printed = [p for p in A["parts"] if p.printed]
    assert len(printed) >= 20
    for p in printed:
        s = p.solid
        assert s.is_valid, p.name
        assert len(s.solids()) == 1, p.name


def test_left_right_mirror(A):
    m = A["masses"]
    for p in A["parts"]:
        if p.name.startswith("l_") and p.printed:
            assert m[p.name] == pytest.approx(m["r_" + p.name[2:]], rel=1e-6), p.name


def test_generated_mjcf_is_untouched(P):
    from sim.scripts import gen_mjcf2
    path = gen_mjcf2.OUT / "robot_stage2.xml"
    assert path.read_text(encoding="utf-8") == gen_mjcf2.build_xml(P), "python -m sim.scripts.gen_mjcf2 로 다시 만든다"


def test_zero_pose_no_contact(model):
    import mujoco

    from sim.scripts import sweep2
    d = mujoco.MjData(model)
    mujoco.mj_forward(model, d)
    assert not sweep2.contacts(model, d)


def test_range_sweep_same_chain_and_torso(P, model):
    """범위 안에서 몸통·같은 사슬 접촉이 없다(알려진 예외 제외). 다른 팔·다리와 닿는 것은 지나치고 계속 본다(v1.3:
    처음 닿음에서 멈추면 그 뒤 같은 사슬 접촉을 못 본다 — 고관절 롤 안쪽 12°의 요–롤 링크 접촉이 그랬다)."""
    from sim.scripts import sweep2
    rows = sweep2.sweep(model, step=P.sweep.step_deg, margin=0.0, only=("same", "torso"))
    assert {(r["joint"], r["dir"]) for r in rows if r["in_range"]} == KNOWN_IN_RANGE


def test_same_chain_clear_to_stop_margin(P, model):
    """범위 끝 ~ 정지턱 직전(+5° − 1 걸음)까지 몸통·같은 사슬 접촉 — 알려진 것(무릎은 범위 안)만. +5°의 정지턱 자체는
    tests/test_stage33.py가 본다."""
    from sim.scripts import sweep2
    rows = sweep2.sweep(model, step=P.sweep.step_deg, margin=P.stage2_checks.stop_margin - P.sweep.step_deg, only=("same", "torso"))
    assert {(r["joint"], r["dir"]) for r in rows if r["hit"] is not None} == KNOWN_IN_RANGE | KNOWN_BEFORE_STOP


def test_feet_clear_at_yaw(P, model):
    """SPEC 8장: 한쪽 다리만 돌릴 때 고관절 요 ±30°에서 두 발이 닿지 않는다(롤 안쪽은 v1.3부터 자기 충돌 감시가 막는다)."""
    from sim.scripts import sweep2
    joints = [f"{s}_hip_yaw" for s in ("l", "r")]
    rows = sweep2.sweep(model, joints=joints, step=P.sweep.step_deg, margin=0.0)
    for r in rows:
        feet = [p for p in r["pairs"] if "foot" in p[2] and "foot" in p[3]]
        assert not (r["in_range"] and feet), r


def test_hip_roll_outward_target(P, model):
    """고관절 롤 바깥 목표 45°까지 몸통·같은 사슬과 닿지 않는다(필수 30°)."""
    from sim.scripts import sweep2
    for s, sign in (("l", "+"), ("r", "-")):
        r = [x for x in sweep2.sweep(model, joints=[f"{s}_hip_roll"], step=P.sweep.step_deg, margin=0.0)
             if x["dir"] == sign][0]
        assert not any(sweep2.classify(p) in ("same", "torso") for p in r["pairs"])


def test_size_and_mass_within_limits(P, A):
    from cad import stage2
    S = stage2.sizes(P, A)
    lo, hi = P.refs_mm.height_allow
    assert lo <= S["height"] <= hi
    tmax = P.torso.size_max
    assert S["torso"][0] <= tmax[1] and S["torso"][1] <= tmax[0] and S["torso"][2] <= tmax[2]
    assert S["shoulder_w"] <= P.arm.shoulder_outer_width
    M = stage2.mass_table(P, A)
    assert sum(M.values()) <= P.mass_budget_g.total_max
    assert M["prints"] <= P.mass_budget_g.other_prints


def test_screw_engagement_xl_and_xm(P):
    """판 두께·나사 길이로 물림이 SPEC 9장(XL)과 XM430 도면 탭 깊이 안에 든다."""
    fr, xl, xm = P.frame, P.servo.thread_engagement, P.servo_xm430
    # 혼·아이들러: 접시머리 M2, XL = 판 + 3.0, XM = 판 + 2.0
    xl_len, xm_len = fr.plate + xl.horn_plate[0] + (xl.horn_plate[1] - xl.horn_plate[0]) / 2, fr.plate + xm.horn_holes.depth_max
    assert xl.horn_plate[0] <= xl_len - fr.plate <= xl.horn_plate[1]
    assert xm_len - fr.plate <= xm.horn_holes.depth_max
    # 옆면: 동봉 M2.6×5(XL), M2.5×4(XM), 자리 두께 frame_seat
    assert xl.frame_hole[0] <= 5 - fr.frame_seat <= xl.frame_hole[1]
    assert 4 - fr.frame_seat <= xm.frame_thread.depth_max
    # 가운데 구멍: XM 혼 돌기·나사 머리가 지난다
    assert fr.hub_hole_d > xm.horn.hub_d and fr.xm_screw_hole_d > xm.horn.screw_head_d


def test_xm430_hole_pattern_matches_xl430(P):
    """XM430 옆·끝·혼 쪽 면 구멍 자리가 XL430과 같다고 보고 같은 브래킷을 쓴다(공식 STEP에서 확인한 값)."""
    m = P.servo.geometry.mount_holes
    assert sorted(map(tuple, m.side_yz)) == [(-28.0, -6.0), (-28.0, 6.0), (-4.0, -6.0), (-4.0, 6.0)]
    assert sorted(map(tuple, m.bottom_xz)) == [(-8.0, -6.0), (-8.0, 6.0), (8.0, -6.0), (8.0, 6.0)]
    assert P.servo_xm430.horn_holes.pcd == P.servo.geometry.disc_holes.pcd
