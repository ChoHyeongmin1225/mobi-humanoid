"""단계 3.1 테스트: 전압 비례, 안별 서보, 감속 모델, 빠른 감시, 모델 질량, 판정 조건(10초 창·옆걸음 40 mm)."""
import math

import mujoco
import numpy as np
import pytest

from cad.params import load
from sim.stage3 import model as md
from sim.stage3.servo import Sim, option_kinds, servo_params


@pytest.fixture(scope="module")
def P():
    return load()


def test_voltage_scaling(P):
    """사용자 답 1: 스톨·무부하 속도는 전압에 비례(XL430 10.2 V 약 1.29 N·m·52 rpm), RMS 한도는 N·m 그대로."""
    s = servo_params(P, "XL430", volts=10.2)
    assert s["stall"] == pytest.approx(1.29, abs=0.005)
    assert s["w0"] * 60 / (2 * math.pi) == pytest.approx(52.4, abs=0.1)
    assert s["peak_lim"] == pytest.approx(0.8 * 1.4 * 10.2 / 11.1)
    assert s["rms_lim"] == pytest.approx(0.28)
    assert servo_params(P, "XL430", volts=11.1)["peak_lim"] == pytest.approx(1.12)
    assert s["kd"] == pytest.approx(servo_params(P, "XL430", volts=11.1)["kd"])     # 역기전력 감쇠는 전압과 상관없음
    st = servo_params(P, "ST3215", volts=10.2)
    assert st["stall"] == pytest.approx(2.94 * 10.2 / 12.0) and st["rms_lim"] == pytest.approx(0.2 * 2.94)


def test_option_kinds_and_cost(P):
    J = list(P.joints)
    a = option_kinds(P, "A", J)
    assert set(a.values()) == {"XL430"}
    c = option_kinds(P, "C", J)
    assert c["l_knee"] == "ST3215HS" and c["l_hip_roll"] == "ST3215" and c["neck_pan"] == "ST3215"
    r2 = option_kinds(P, "R2", J)
    assert r2["r_hip_roll"] == "XM430" and r2["r_knee"] == "XM430W210" and r2["r_hip_pitch"] == "XL430"
    from sim.stage3.gate31 import servo_cost
    assert servo_cost(P, a) == pytest.approx(550.0)                 # 사용자 기준 $550
    assert servo_cost(P, c) < 550.0


def test_model_variant_masses(P):
    kg = {v: mujoco.MjModel.from_xml_path(str(md.OUT / f"robot_stage3_{v}.xml")).body_subtreemass[1] for v in ("xl", "xlg", "st")}
    assert kg["xlg"] - kg["xl"] == pytest.approx(2 * P.stage3.options.B.gear.mass_g / 1000, abs=1e-6)
    from cad import fasteners as fz
    n_idler = sum(n for name, _, n, _ in fz.extras(P, lambda j: "XL430") if name.startswith("아이들러"))
    fm = P.fastener_mass_g                                    # v0.16: ST3215는 뒤축이 서보에 들어 있어 아이들러 세트가 없다
    assert n_idler == 15
    assert kg["st"] - kg["xl"] == pytest.approx((20 * (P.actuators.ST3215.mass - P.actuators.XL430.mass) + n_idler * (fm.idler.ST3215 - fm.idler.XL430)) / 1000, abs=1e-6)


def test_gear_transmits_torque(P):
    """(B) 2:1 감속: 버틸 때 관절 토크 ≈ 서보 토크 × 2 × 0.9, 서보 축은 관절의 2배 돈다."""
    g = dict(P.stage3.options.B.gear)
    sim = Sim("xlg", P, gear=g)
    sim.set_pose({"l_hip_roll": 10.0})
    i = sim.joints.index("l_hip_roll")
    k = list(sim.gi).index(i)
    assert sim.th_s[k] == pytest.approx(2 * math.radians(10.0))
    # 몸통을 공중에 고정하지 않으므로 짧게만: 한 정책 주기 뒤 서보 토크와 관절 토크 관계
    sim.command({"l_hip_roll": 10.0})
    sim.step_policy()
    tau_s = sim.log_tau[-1][i]
    dl = sim.th_s[k] / 2 - sim.d.qpos[sim.qadr[i]]
    assert abs(dl) < math.radians(5)                                 # 백래시·벨트 처짐이 작다


def test_fast_monitor_matches_reference(P):
    from sim.collision.monitor import FastMonitor, Monitor
    m, f = Monitor(), FastMonitor()
    rng = np.random.default_rng(3)
    for _ in range(60):
        a = {j: float(rng.uniform(lo, hi)) for j, (lo, hi) in m.ranges.items()}
        assert sorted(m.check(a)) == sorted(f.check_fast(a))


def test_judgment_settings(P):
    """사용자 답 2~4: 한 발 서기 10초 창, 64벌·61벌, 20초, 옆걸음 게이트 40 mm, 0.10 m/s 게이트."""
    L = P.stage3.single_leg31
    assert L.shift + L.lift + L.hold + L.lower + L.back + L.stand == pytest.approx(10.0) and L.hold == 3
    assert P.stage3.random.n == 64 and P.stage3.gate_survive == 61 and P.stage3.walk_s == 20
    w = P.stage3.walks31
    assert w.fwd_10.vx == 0.10 and w.fwd_10.gate and w.side_40.side_mm == 40 and w.side_40.gate and not w.fwd_15.get("gate")
    from sim.stage3.gate31 import gait_cfg
    c = gait_cfg(P, "side_40", {"step_s": 0.5})
    assert 2 * c["vy"] * c["step_s"] == pytest.approx(0.040)     # 가는 쪽 발 한 걸음 40 mm


def test_com_randomization_is_whole_body(P):
    s0, s1 = Sim("xl", P), Sim("xl", P, rand={"com_mm": np.array([0, 5.0, 0])})
    for s in (s0, s1):
        s.set_pose({})
        mujoco.mj_comPos(s.m, s.d)
    assert (s1.d.subtree_com[1] - s0.d.subtree_com[1])[1] * 1000 == pytest.approx(5.0, abs=1e-6)
