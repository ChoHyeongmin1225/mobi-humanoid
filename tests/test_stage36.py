"""단계 3.6(SPEC v1.11) — 머리 CAD 기준(숨음·키·목 틈), 고개 동작 사다리꼴 한계, 폰 하중 프로브, 넘어짐 모델, R4, 영상 모델."""
import math

import mujoco
import numpy as np
import pytest

from cad.params import load


@pytest.fixture(scope="module")
def PA():
    from cad.assemblies import robot as rb
    P = load()
    return P, rb.assembly(P)


def test_head_hidden_and_heights(PA):
    """받침판·머리 부품이 가장 작은 폰 뒤에 숨고(여유 ≥ 0), 패드가 링 10 mm 어긋남에도 폰 끝 안, 키 410~435(세 폰 모두)."""
    from cad import stage36
    P, A = PA
    hid = stage36.hidden_check(P, A)
    for k in ("plate_top", "plate_bottom", "plate_side", "parts_top", "parts_side", "pads_in_end_offset10"):
        assert hid[k] >= 0, (k, hid[k])
    for w, v in stage36.heights(P, A).items():
        assert 410 <= v["height"] <= 435, (w, v)


def test_profile_limits():
    """고개 동작 사다리꼴: 목표에 닿고, 속도·가속(정책 주기 차분)이 한계를 넘지 않는다."""
    from sim.stage3.head36 import Profile
    P = load()
    pr = P.neck.gaze
    dt = 1.0 / P.stage3.policy_hz
    prof = Profile(pr.v_max_dps, pr.a_max_dps2, dt, {"neck_pan": 0.0})
    xs = [prof({"neck_pan": 90.0})["neck_pan"] for _ in range(100)]
    assert xs[-1] == pytest.approx(90.0)
    v = np.diff([0.0] + xs) / dt
    assert np.abs(v).max() <= pr.v_max_dps + 1e-6
    a = np.diff(np.concatenate([[0.0], v])) / dt
    k = next(i for i, x in enumerate(xs) if abs(x - 90.0) < 1e-9)       # 목표에 붙는 표본(마지막 붙임은 한 표본 튈 수 있다)
    assert np.abs(a[:k - 1]).max() <= pr.a_max_dps2 * (1 + 1e-6)
    assert k * dt < 90.0 / pr.v_max_dps + pr.v_max_dps / pr.a_max_dps2 + 3 * dt      # 사다리꼴 시간 안에 닿음


def test_phone_probe_at_rest():
    """서 있는 로봇의 폰: 받침이 주는 힘 ≈ 무게(위), 가운데 당김·젖힘 요구 ≈ 0(고개 0°)."""
    from sim.stage3 import gate31 as g31
    from sim.stage3 import scenarios as sc
    from sim.stage3.head36 import PhoneProbe
    from sim.stage3.servo import Sim
    P = load()
    opt = g31.resolve(P, "R3")
    sim = Sim(opt["variant"], P, None, kinds=opt["kinds"])
    sim.set_pose(sc.stand_pose(P))
    pr = PhoneProbe(sim, P)
    sc.settle(sim, P, 1.0)
    mujoco.mj_forward(sim.m, sim.d)
    pr.max = {k: [0.0, 0.0] for k in pr.max}
    pr(sim)
    assert pr.max["pull"][0] < 0.3 and pr.max["tip"][0] < 0.3
    assert pr.acc[5] == pytest.approx(9.81, abs=0.5)


def test_fall_model_floor_only(PA):
    """넘어짐 모델: 부품 상자가 바닥과만 닿는다(contype 0, conaffinity 1)."""
    from sim.stage3 import head36
    P, _ = PA
    m = mujoco.MjModel.from_xml_path(head36.fall_xml(P))
    parts = [g for g in range(m.ngeom) if m.geom_group[g] == 1]
    assert parts and all(m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 1 for g in parts)
    floor = m.geom("floor").id
    assert m.geom_contype[floor] == 1


def test_r4_variant(PA):
    """R4 = R3 + 발목 롤 XC430-W240(모델 xmca), 걸음새는 R3 것."""
    from sim.stage3 import gate31 as g31
    from sim.stage3 import gate32 as g32
    from sim.stage3 import gate33 as g33
    from sim.stage3 import model as md
    P, _ = PA
    r = g31.resolve(P, "R4")
    assert r["variant"] == "xmca"
    assert all(r["kinds"][f"{s}_ankle_roll"] == "XC430" and r["kinds"][f"{s}_knee"] == "XC430" and r["kinds"][f"{s}_hip_roll"] == "XM430"
               for s in ("l", "r"))
    g33._use_best33()
    assert g32.gaits_for(P, "R4")[0]["fwd_10"] == g32.gaits_for(P, "R3")[0]["fwd_10"]
    m3 = mujoco.MjModel.from_xml_path(str(md.OUT / "robot_stage3_xmc.xml"))
    m4 = mujoco.MjModel.from_xml_path(str(md.OUT / "robot_stage3_xmca.xml"))
    d = (m4.body_subtreemass[1] - m3.body_subtreemass[1]) * 1000
    assert d == pytest.approx(2 * (P.actuators.XC430.mass - P.actuators.XL430.mass), abs=0.01)


def test_case_phone_model(PA):
    """영상 모델: 폰 외곽만 1호기 어림(render_outline), 질량은 params(mass_max) 그대로, 아래 받침을 그 폰 자리로."""
    from sim.stage3 import model as md
    P, A = PA
    xml, info = md.build(P, "xmc", phone="case")
    m = mujoco.MjModel.from_xml_string(xml)
    g = m.geom("phone__0").id
    size = sorted(2 * m.geom_size[g] * 1000)
    assert size == pytest.approx(sorted(P.phone.render_outline), abs=0.01)
    assert info["masses"]["phone"] == P.phone.mass_max


def test_pwm_fraction_limits_torque():
    """Goal PWM 비(넘어짐 반사·토크 끔): 쓸 수 있는 토크 = 스톨 × (PWM 비 − 속도 비), 0이면 토크 0."""
    from sim.stage3 import gate31 as g31
    from sim.stage3 import scenarios as sc
    from sim.stage3.servo import Sim
    P = load()
    opt = g31.resolve(P, "R3")
    sim = Sim(opt["variant"], P, None, kinds=opt["kinds"])
    sim.set_pose(sc.stand_pose(P))
    sim.pwm_frac[:] = 0.0
    tg = {j: 30.0 for j in sim.joints}
    sim.command(tg)
    sim.step_policy(True)
    _, tau, _ = sim.torques()
    assert np.abs(tau).max() == 0.0


def test_reflex_rule_v011():
    """v0.11 넘어짐 머리 반사(safety.fall): 앞 → 지금 돌린 쪽 끝 + 들기(정면 근처도 잰 부호 쪽, 0이면 왼쪽), 뒤 → 숙임, 옆 → 위로 가는 옆."""
    from sim.stage3.head36 import reflex_targets
    P = load()
    sf = P.safety.fall
    lim = float(P.joint_ranges.neck_pan[1])
    rt = lambda d, pan, up=None: reflex_targets(dict(sf.reflex[d]), pan, up, float(sf.center_deg), str(sf.center_rule), lim)
    assert rt("front", 30.0) == {"neck_pan": lim, "neck_tilt": -50.0}
    assert rt("front", -2.0)["neck_pan"] == -lim and rt("front", 0.0)["neck_pan"] == lim
    assert rt("back", 40.0) == {"neck_pan": 0.0, "neck_tilt": 20.0}
    assert rt("side", 10.0, np.array([0.0, 0.5, 0.8]))["neck_pan"] == lim          # 오른쪽으로 넘어짐 → 왼쪽(위)
    assert rt("side", 10.0, np.array([0.0, -0.5, 0.8]))["neck_pan"] == -lim
    assert str(sf.speed) == "servo_max"


def test_v011_needed_poses_match_params():
    """끄기 자세(꼭 써야 하는 자세 shutdown) = safety.shutdown_pose, 가장 깊이 앉기·쪼그려 앉기 균형 자세도 감시가 막지 않는다."""
    from sim.collision import build as bd
    from sim.collision.monitor import Monitor
    P = load()
    sp, sd = P.safety.shutdown_pose, P.stage21_poses.shutdown
    for s in ("l", "r"):
        assert sd[f"{s}_hip_pitch"] == sp.hip_pitch and sd[f"{s}_knee"] == sp.knee and sd[f"{s}_ankle_pitch"] == sp.ankle_pitch
    assert sp.hip_pitch + sp.knee + sp.ankle_pitch == 0                              # 몸통 똑바로
    mon = Monitor()
    for n in ("squat_bal", "sit_deep", "shutdown"):
        assert n in P.stage21_poses.needed and not mon.check(bd.named_pose(P, n)), n


@pytest.mark.slow
def test_squat_bal_is_balanced_squat():
    """stage21_poses.squat_bal = poses.squat + 균형 고관절(시뮬 쪼그려 앉기가 가는 자세)."""
    from sim.scripts import static_torque as stq
    P = load()
    a, _, _, _ = stq.solve_pose(stq.stage2_model(P), P, "squat")
    sb = P.stage21_poses.squat_bal
    assert sb.l_knee == P.poses.squat.knee and sb.l_ankle_pitch == P.poses.squat.ankle_pitch
    assert sb.l_hip_pitch == pytest.approx(a["l_hip_pitch"], abs=0.1)
