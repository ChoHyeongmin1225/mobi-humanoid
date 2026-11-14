"""보행 연구 W1: 서보 모델(sim.walk.servo) 단위 시험 — 시험대 한 축."""
import math

import numpy as np
import pytest

from sim import walk
from sim.walk import servo as S


@pytest.fixture(scope="module")
def P():
    return walk.robot_params()


def law(P, kind, set_name, volts=10.2):
    return S.ServoLaw([S.kind_values(P, kind, volts, set_name)], spec_exact=set_name == "spec")


def test_spec_set_is_the_spec_servo(P):
    """spec 묶음은 사양서 10장 서보(sim.stage3.servo.Sim)와 비트까지 같다 — 같은 걸음, 같은 토크."""
    from sim.walk import zmp
    gp = {"knee": 35, "step_s": 0.5, "step_height": 10, "double_ratio": 0.1, "sway": 1.2, "lean": 0.0}
    _a, a = zmp.run(P, 0.10, gp, seconds=3.0)
    _b, b = zmp.run(P, 0.10, gp, seconds=3.0, servo_set="spec")
    assert np.array_equal(a.tau, b.tau) and np.array_equal(a.q, b.q)
    assert b.env is not None and a.env is None


def test_spec_envelope_is_the_speed_torque_line(P):
    lw = law(P, "XL430", "spec")
    stall, w0 = 1.4 * 10.2 / 11.1, 57 * 2 * math.pi / 60 * 10.2 / 11.1
    for w in (0.0, 1.0, 3.0, w0, w0 + 1):
        assert lw.drive_limit(np.array([w]))[0] == pytest.approx(stall * max(0.0, 1 - w / w0))
    assert lw.drive_limit(np.array([0.0]), pwm=0.5)[0] == pytest.approx(0.5 * stall)     # Goal PWM 절반이면 직선이 절반만큼 내려온다
    lim, _d = lw.limits(np.array([1.0]), np.array([-2.0]))                                  # 끌려갈 때도 같은 규칙(사양서)
    assert lim[0] == pytest.approx(stall * (1 - 2.0 / w0))


def test_sysid_envelope_has_flat_cap_then_taper_and_brake(P):
    lw = law(P, "XL430", "sysid")
    r = 10.2 / 11.1
    cap, wc, wm, tw = 0.93 * r, 2.0 * r, 5.97 * r, 0.08 * r
    assert lw.drive_limit(np.array([0.0]))[0] == pytest.approx(cap)
    assert lw.drive_limit(np.array([wc]))[0] == pytest.approx(cap)
    mid = 0.5 * (wc + wm)
    assert lw.drive_limit(np.array([mid]))[0] == pytest.approx(0.5 * (cap + tw))
    assert lw.drive_limit(np.array([wm + 0.01]))[0] == 0.0                                 # 무부하 속도 위로는 밀지 못한다
    lim, drive = lw.limits(np.array([1.0]), np.array([-3.0]))                              # 토크 +, 속도 − = 끌려감
    assert lim[0] == pytest.approx(1.4 * r) and drive[0] < lim[0]
    lim2, _ = lw.limits(np.array([1.0]), np.array([3.0]))
    assert lim2[0] == pytest.approx(drive[0])


def test_sysid_low_speed_torque_is_below_datasheet_stall(P):
    """실물로 맞춘 값은 낮은 속도 토크가 데이터시트 스톨보다 작다(XL430 66%, XC430 86%, XM430 78% — 11.1 V)."""
    for kind, stall in (("XL430", 1.4), ("XC430", 1.9 * 11.1 / 12.0), ("XM430", 3.8)):
        v = S.kind_values(P, kind, 11.1, "sysid")
        assert v["cap"] < stall
    assert S.kind_values(P, "XL430", 11.1, "sysid")["cap"] / 1.4 == pytest.approx(0.664, abs=0.005)
    assert S.kind_values(P, "XL430", 12.4, "sysid")["cap"] == pytest.approx(0.93 * 12.4 / 11.1)   # 전압 비례


def test_only_swaps_one_factor(P):
    a, b = S.kind_values(P, "XL430", 10.2, "spec"), S.kind_values(P, "XL430", 10.2, "sysid")
    m = S.kind_values(P, "XL430", 10.2, "sysid", only=("armature",))
    assert m["armature"] == b["armature"] and m["cap"] == a["cap"] and m["kc"] == a["kc"] and m["kd"] == a["kd"]


def test_scale_randomizes_strength_and_speed(P):
    lw = law(P, "XC430", "sysid")
    cap, wm, kp = lw.cap[0], lw.w_max[0], lw.kp[0]
    lw.scale(strength=1.1, speed=0.9)
    assert lw.cap[0] == pytest.approx(1.1 * cap) and lw.w_max[0] == pytest.approx(0.9 * wm) and lw.kp[0] == pytest.approx(1.1 * kp)


def test_bench_yields_at_stall_plus_friction():
    from sim.walk.w1 import hold_torque
    assert hold_torque("XL430", "spec") == pytest.approx(1.286 + 0.01, abs=0.04)
    assert hold_torque("XL430", "spec", 12.4) == pytest.approx(1.4 * 12.4 / 11.1 + 0.01, abs=0.05)


def test_bench_no_load_speed():
    from sim.walk.w1 import no_load_speed
    w0 = 57 * 2 * math.pi / 60 * 10.2 / 11.1
    assert no_load_speed("XL430", "spec") == pytest.approx(w0 * (1 - 0.01 / 1.286), abs=0.03)
    assert no_load_speed("XC430", "sysid") <= 7.0 * 10.2 / 11.1 + 1e-6


def test_bench_breakaway_is_the_dry_friction():
    from sim.walk.w1 import breakaway
    assert breakaway("XL430", "sysid") == pytest.approx(0.069, abs=0.006)
    assert breakaway("XL430", "spec") == pytest.approx(0.010, abs=0.004)


def test_bench_latency_delays_the_response():
    bn = S.Bench("XL430", "spec", length=0.02, load_mass=1e-4, arm_mass=1e-4, gravity=False, latency_s=0.02)
    bn.set(0.0)
    bn.command(0.5)
    log = bn.step(0.06)
    moving = log[np.abs(log[:, 3]) > 1e-9]
    assert moving[0, 0] == pytest.approx(0.02, abs=0.0015)             # 지연 20 ms 뒤에 토크가 처음 난다


def test_bench_backlash_lost_motion():
    """백래시 0.25°: 바깥 토크의 방향을 바꾸면 서보 축과 출력축 사이가 0.25°(+ 기어 처짐)만큼 넘어간다. 엔코더가 출력축에 있어
    멈춘 뒤의 출력 각은 백래시가 없을 때와 같다(위치 제어 처짐뿐) — 백래시는 방향이 바뀌는 동안의 헛돎으로만 나타난다."""
    bn = S.Bench("XL430", "spec", length=0.10, load_mass=0.2, arm_mass=1e-4, gravity=False, backlash_deg=0.25)   # 출력 쪽 관성이 너무 작으면 1 ms 적분이 튄다
    bn.set(0.0)
    rel, out = [], []
    for sg in (1, -1, 1, -1):
        bn.step(0.6, ext_torque=sg * 0.05)
        rel.append(math.degrees(bn.th_s - bn.d.qpos[0]))
        out.append(math.degrees(bn.d.qpos[0]))
    assert abs(rel[2] - rel[3]) == pytest.approx(0.25 + 2 * math.degrees(0.05 / 200.0), abs=0.02)
    assert abs(out[2] - out[3]) == pytest.approx(2 * math.degrees(0.05 / bn.law.kp[0]), abs=0.05)


def test_w1_summary_is_consistent():
    import json
    from cad import ROOT
    s = json.loads((ROOT / "docs" / "reports" / "walk_w1" / "summary.json").read_text())
    f = {r["name"]: r for r in s["factors"]}
    spec, arm, env = f["사양서(spec)"], f["회전자 관성만"], f["한계 모양만"]
    assert arm["joints"]["hip_pitch"]["rms"] > 1.8 * spec["joints"]["hip_pitch"]["rms"]      # 회전자 관성이 토크 RMS를 두 배로
    assert env["joints"]["knee"]["rms"] == pytest.approx(spec["joints"]["knee"]["rms"], abs=0.01)   # 0.10 m/s에서는 한계 모양이 걸리지 않는다
    c = s["ceiling_sysid"]
    assert c["ceiling_no_saturation"] < 0.14 and c["ceiling_walked"] <= 0.18
    b = s["bench"]
    assert b["XL430|sysid"]["cap"] < b["XL430|spec"]["cap"]


def test_calib_generic_models_and_known_speeds():
    """다른 로봇(OP3·OP2)의 단순 모델: 치수·질량이 공개 값과 맞고, 손으로 만든 걸음의 속도는 예산 안, RL 속도는 예산의 1.5배가 넘는다."""
    import json
    from cad import ROOT
    from sim.walk import budget as B
    from sim.walk import calib
    C = walk.cfg()["calib"]["robots"]
    op3, op2 = calib.GenericModel(C["op3"]), calib.GenericModel(C["op2"])
    assert op3.leg == pytest.approx(0.2507, abs=0.0005) and op3.mass == pytest.approx(3.15, abs=0.05)
    assert op2.leg == pytest.approx(0.2195, abs=0.0005) and op2.mass == pytest.approx(2.9, abs=0.05)
    g = B.Gait(kind="crouch", v=0.20, s=calib.human_step(0.20, op2.leg), d=0.1, c=0.006, knee=40)
    r = B.evaluate(op2, g, ("own",))
    assert r["ok"] and r["limit_core"]["own"]["use"] < 1.0                       # OP2 기본 걸음(0.24 m/s)보다 느린 웅크린 걸음은 예산 안
    s = json.loads((ROOT / "docs" / "reports" / "walk_w1" / "summary.json").read_text())["calib"]
    assert abs(s["op2"]["ceil"]["crouch|full"]["v"] - s["op2"]["known"]["default_walk"]) <= 0.06
    assert abs(s["op3"]["ceil"]["crouch|full"]["v"] - s["op3"]["known"]["scripted"]) <= 0.08
    assert s["op3"]["known"]["rl_real"] > 1.5 * s["op3"]["ceil"]["crouch|core"]["v"]
    assert s["op2"]["guero"][0]["core"] < 1.0 < s["op2"]["guero"][0]["full"]      # Dr. GUERO 걸음: 한발 지지 구간은 예산 안, 다리 바뀜은 밖
