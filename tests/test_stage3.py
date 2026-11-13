"""단계 3(시뮬 토크 게이트) 테스트: 생성 모델, 서보 모델, 걸음 계획, 역운동학·앞먹임, 보행, 감시와 보행의 맞물림."""
import math

import mujoco
import numpy as np
import pytest

from cad.params import load
from sim.stage3 import gait
from sim.stage3 import model as md
from sim.stage3 import scenarios as sc
from sim.stage3.servo import Sim, servo_params


@pytest.fixture(scope="module")
def P():
    return load()


@pytest.mark.slow
@pytest.mark.parametrize("variant", list(md.VARIANTS))
def test_generated_models_are_untouched(P, variant):
    """sim/mjcf/robot_stage3_*.xml은 python -m sim.stage3.model 로 만든다(손으로 고치지 않는다)."""
    xml, _ = md.build(P, variant)
    assert (md.OUT / f"robot_stage3_{variant}.xml").read_text(encoding="utf-8") == xml


def test_model_mass_matches_slicer_budget(P):
    """모델 질량 = 슬라이서 출력 질량 + 나사·부속 + 서보 + 전장(단계 2.1 질량표와 같은 값)."""
    kg = {}
    for v in md.VARIANTS:
        m = mujoco.MjModel.from_xml_path(str(md.OUT / f"robot_stage3_{v}.xml"))
        kg[v] = m.body_subtreemass[1]
    n = len(md.XM_JOINTS) * 2
    fm = P.fastener_mass_g
    servo_xm = n * (P.actuators.XM430.mass - P.actuators.XL430.mass + fm.idler.XM430 - fm.idler.XL430) / 1000   # v0.16: 아이들러 세트(HN12-I101 − HN11-I101)도
    assert servo_xm < kg["xm"] - kg["xl"] < servo_xm + 0.005     # + XM430 혼 원판 나사(판마다 탭 7개 — 끼움 홈 방향 1개는 없다)
    assert kg["xc"] - kg["xl"] == pytest.approx(n * (P.actuators.XC430.mass - P.actuators.XL430.mass) / 1000, abs=1e-6)
    assert 2.3 < kg["xl"] < 2.7          # v1.9 머리(폰 + 케이스 280 g까지)


def test_servo_model_formula(P):
    """SPEC 10장: τ = kp(목표 − 현재) − kd·속도, |τ| ≤ 스톨 × (1 − |속도| ÷ 무부하 속도)."""
    a = P.actuators
    s = servo_params(P, "XL430", volts=a.XL430.v_ref)          # 기준 전압(11.1 V)에서 — 단계 3.1부터 기본은 10.2 V
    w0 = a.XL430.no_load_rpm * 2 * math.pi / 60
    assert s["kp"] == pytest.approx((a.p_gain / 128) / a.pwm_full * a.XL430.stall / math.radians(a.pulse_deg))
    assert s["kd"] == pytest.approx(a.XL430.stall / w0)
    sim = Sim("xl", P, volts=a.XL430.v_ref)
    sim.set_pose(sc.stand_pose(P))
    j = sim.joints.index("l_elbow")
    sim.d.qvel[sim.vadr[j]] = 0.5 * w0                       # 무부하 속도의 절반으로 돌고 있을 때
    tgt = {sim.joints[j]: math.degrees(sim.d.qpos[sim.qadr[j]]) + 60.0}
    sim.command(tgt)
    sim.policy_dt = sim.dt                                   # 물리 한 단계만
    sim.step_policy()
    assert abs(sim.log_tau[-1][j]) <= a.XL430.stall * 0.5 + 1e-9


def test_side_step_plan_never_narrower(P):
    """옆걸음: 가는 쪽 발이 먼저 2·vy·T 벌리고 다른 발이 붙는다 — 발 사이가 고관절 간격보다 좁아지지 않는다."""
    T, vy = 0.4, 0.0625
    steps = gait.plan(P, 8, vy=vy, step_s=T)
    assert steps[2].side == "l"                              # 왼쪽으로 가면 왼발부터
    feet = {"l": steps[0], "r": steps[1]}
    hs = P.leg.hip_spacing / 1000
    widths = []
    for st in steps[2:]:
        feet[st.side] = st
        widths.append(feet["l"].y - feet["r"].y)
    assert min(widths) >= hs - 1e-9
    assert max(widths) == pytest.approx(hs + 2 * vy * T)
    assert widths[-1] == pytest.approx(hs)                   # 끝에 두 발 나란히


def test_walker_com_and_hold(P):
    """역운동학 + 전신 무게중심 맞추기가 계획 무게중심에 1 mm 안, 제자리 2초 버티기에서 몸통 피치 0.5° 안(두 발 반력점 고침)."""
    sim = Sim("xl", P)
    w = sc.Walker(sim, P)
    feet = {"l": np.array([0.0, 0.0355, 0.0, 0.0]), "r": np.array([0.0, -0.0355, 0.0, 0.0])}
    com = np.array([0.004, -0.006])
    out, pelvis = w.ik_pose(com, feet)
    c = w._com_of(pelvis, 0.0, 0.0, out)
    assert np.linalg.norm(c[:2] - com) < 1e-3
    sc.settle(sim, P, knee=w.knee)
    steps = gait.plan(P, 0)
    tr = gait.trajectory(P, steps[:2], 1 / P.stage3.policy_hz, zc=w.zc, settle_s=1.0)
    assert w.run_traj(tr)
    roll, pitch, _ = sim.imu()
    assert abs(math.degrees(pitch)) < 0.5 and abs(math.degrees(roll)) < 0.5


@pytest.mark.slow
def test_walk_forward_xl(P):
    """앞으로 0.10 m/s(게이트 시나리오 fwd_10)를 넘어지지 않고 계획 거리의 90% 넘게 간다."""
    from sim.stage3 import gate
    sim, w, ok, probe, tr, cfg = gate.run_walk(P, "xl", "fwd_10", monitor_every=0)
    assert ok
    moved = np.linalg.norm(sim.d.qpos[:2] - w.origin)
    assert moved > 0.9 * np.linalg.norm(tr["com"][-1] - tr["com"][0])


@pytest.mark.slow
def test_gait_commands_pass_monitor():
    """감시 모델(obb.yaml)이 단계 3 이름값 보행의 명령 목표를 막지 않는다(gait_poses.npz에서 200자세 뽑아)."""
    from sim.collision import build as bd
    from sim.collision.monitor import Monitor
    poses, labels = bd.gait_poses()
    assert poses, "python -m sim.stage3.gate --gait-poses"
    mon = Monitor()
    rng = np.random.default_rng(0)
    idx = rng.choice(len(poses), size=min(200, len(poses)), replace=False)
    blocked = [labels[i] for i in idx if mon.check(poses[i])]
    assert not blocked, blocked[:10]
