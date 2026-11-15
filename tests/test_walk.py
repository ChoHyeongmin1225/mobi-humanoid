"""보행 연구(W0, 브랜치 walk-rl): 지표 계산기·기록기·설정."""
import math

import numpy as np
import pytest

from sim import walk
from sim.walk import metrics as M

G = 9.81


def synth(v=0.3, step=0.08, width=0.07, T=None, ds=0.2, sway=0.008, bob=0.005, lift=0.006, knee_mid=math.radians(8), heel_toe=True,
          n_steps=30, dt=0.002, mass=2.66, leg=0.173, jitter=0.0, seed=0):
    """손으로 만든 걸음 기록: 무게중심은 일정 속도 + 옆·위아래 사인, 발은 번갈아 디디고 디딘 동안 압력 중심이 뒤 끝 → 앞 끝(heel_toe)
    또는 가운데에 머문다. jitter(m)면 발 자리를 걸음마다 흔들고 무게중심 상태와 선형으로 묶는다(발 디딤 예측 R² 시험용)."""
    T = step / v if T is None else T
    rng = np.random.default_rng(seed)
    sole = (-0.038, 0.062, -0.03, 0.03, -0.04)
    N = int(round(n_steps * T / dt))
    t = np.arange(N) * dt
    ph = t / T                                              # 걸음 번호(실수)
    com = np.column_stack([v * t, sway * np.sin(math.pi * ph), 0.21 + bob / 2 * np.cos(2 * math.pi * ph)])
    noise = rng.normal(0, jitter, n_steps + 3) if jitter else np.zeros(n_steps + 3)
    com[:, 0] += np.interp(ph, np.arange(n_steps + 3) - 0.5, noise) * 0.5       # 걸음 가운데의 몸 상태가 다음 발 자리와 함께 움직인다
    vel = np.gradient(com, dt, axis=0)
    pos = {s: np.zeros((N, 3)) for s in "lr"}
    R = {s: np.tile(np.eye(3), (N, 1, 1)) for s in "lr"}
    grf = {s: np.zeros((N, 3)) for s in "lr"}
    cop = {s: np.full((N, 2), np.nan) for s in "lr"}
    knee = {s: np.full(N, math.radians(40)) for s in "lr"}
    # 걸음 i: 발 (i 짝수 왼쪽)이 시각 i·T에 닿아 (i + 1 + ds)·T에 떠난다. 발 자리 = 닿는 순간 무게중심 앞 step/2
    for i in range(-1, n_steps + 2):
        s = "l" if i % 2 == 0 else "r"
        sg = 1.0 if s == "l" else -1.0
        x_land = v * i * T + step / 2 + noise[i + 1]
        t_on, t_off = i * T, (i + 1 + ds) * T
        on = (t >= t_on) & (t < t_off)
        pos[s][on] = [x_land - 0.012, sg * width / 2, 0.04]
        a = (t[on] - t_on) / (t_off - t_on)
        grf[s][on, 2] = mass * G * np.clip(np.minimum(a / (ds / (1 + ds)), (1 - a) / (ds / (1 + ds))), 0, 1)
        u = a if heel_toe else np.full_like(a, 0.5)
        cop[s][on] = np.column_stack([x_land - 0.012 + sole[0] + u * (sole[1] - sole[0]), np.full(on.sum(), sg * width / 2)])
        mid = (t >= t_on + ds * T) & (t < t_on + T)
        knee[s][mid] = knee_mid
        # 휘두르기: 떠난 뒤 (i + 2)·T에 다시 닿을 때까지
        sw = (t >= t_off) & (t < (i + 2) * T)
        b = (t[sw] - t_off) / ((i + 2) * T - t_off)
        x_next = v * (i + 2) * T + step / 2 + noise[min(i + 3, len(noise) - 1)]
        pos[s][sw] = np.column_stack([x_land - 0.012 + (x_next - x_land) * (0.5 - 0.5 * np.cos(math.pi * b)),
                                      np.full(sw.sum(), sg * width / 2), 0.04 + lift * np.sin(math.pi * b)])
    return M.GaitLog(t=t, com=com, com_vel=vel, foot_pos=pos, foot_R=R, grf=grf, cop=cop, mass=mass, leg=leg, sole={"l": sole, "r": sole}, knee=knee)


def test_synthetic_gait_metrics():
    lg = synth()
    m = M.analyze(lg)
    assert m["ok"]
    assert m["speed"] == pytest.approx(0.3, abs=0.002)
    assert m["froude"] == pytest.approx(0.3 ** 2 / (G * 0.173), rel=0.02)
    assert m["step_length"] == pytest.approx(0.08, abs=0.001)
    assert m["step_width"] == pytest.approx(0.07, abs=1e-6)
    assert m["step_time"] == pytest.approx(0.08 / 0.3, abs=0.002)
    assert m["sway"] == pytest.approx(0.008, abs=0.0003)
    assert m["bob"] == pytest.approx(0.005, abs=0.0002)
    assert m["double_support_ratio"] == pytest.approx(0.2, abs=0.02)
    assert m["stance_ratio"] == pytest.approx(0.6, abs=0.01)
    assert m["midstance_knee_deg"] == pytest.approx(8.0, abs=0.01)
    assert m["heel_strike_ratio"] == 1.0 and m["toe_off_ratio"] == 1.0
    assert m["clearance_pass"] == pytest.approx(0.006, abs=0.0006)
    assert m["capture_err_x"] < 5e-4 and m["placement_r2_x"] is None      # 걸음마다 똑같으면 예측 R²는 없다(오차는 표본 간격 2 ms × 속도 안)


def test_flat_contact_is_not_heel_strike():
    m = M.analyze(synth(heel_toe=False))
    assert m["heel_strike_ratio"] == 0.0 and m["toe_off_ratio"] == 0.0


def test_fall_ratio_follows_capture_point():
    """포획점이 디딘 발 앞 끝을 넘는 시간 비율: 느리고 짧은 걸음은 0, 빠르고 긴 걸음은 크다."""
    slow = M.analyze(synth(v=0.10, step=0.05))
    fast = M.analyze(synth(v=0.45, step=0.10))
    assert slow["fall_ratio"] == 0.0
    assert fast["fall_ratio"] > 0.3
    om = math.sqrt(G / 0.21)
    assert fast["omega"] == pytest.approx(om, rel=0.01)


def test_placement_r2_needs_variation():
    m = M.analyze(synth(jitter=0.004, n_steps=60))
    assert m["placement_r2_x"] is not None and m["placement_r2_x"] > 0.5
    assert m["capture_err_x"] > 0.001


def test_debounce_ignores_bounce():
    mask = np.array([0, 0, 1, 1, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0, 1, 0, 0], dtype=bool)
    out = M.debounce(mask, 2, 3)
    assert M.runs(out) == [(2, 9)]


def test_touch_and_go_after_heel_strike_is_one_step():
    """착지 직후 발이 잠깐(40 ms) 떴다 다시 닿는 것은 한 걸음이다 — 두 걸음으로 세면 걸음 시간이 반이 되고 지지 중간 무릎을 엉뚱한 때(착지 직후)에 잰다.
    학습한 굴림 발 정책의 느린 걸음에서 '닿음 80 ms 이하 → 뜸 50 ms 이하 → 디딤'이 나왔다. 진짜 휘두르기는 144 ms 이상이었다(2026-11-15, 결정 103번)."""
    base, lg = synth(), synth()
    T, dt = 0.08 / 0.3, 0.002
    for i in range(30):
        k0 = int(round((i * T + 0.030) / dt))                             # 닿고 30 ms 뒤부터 40 ms 동안 반력이 0
        lg.grf["l" if i % 2 == 0 else "r"][k0:k0 + 20, 2] = 0.0
    a, b = M.analyze(base), M.analyze(lg)
    assert b["n_steps"] == a["n_steps"]
    assert b["step_time"] == pytest.approx(a["step_time"], abs=1e-6)
    assert b["midstance_knee_deg"] == pytest.approx(a["midstance_knee_deg"], abs=0.01)
    two = M.analyze(lg, {"min_gap_s": 0.02})                              # 앞의 기준(20 ms)이면 한 걸음이 둘이 된다
    assert two["n_steps"] > 1.5 * a["n_steps"]


def test_recorder_matches_mujoco():
    """기록기의 무게중심·발 반력이 MuJoCo 값과 같다(서 있을 때 두 발 반력 합 = 몸무게, 무게중심 속도 ≈ 0)."""
    from cad.params import load
    from sim.stage3 import scenarios as sc
    from sim.walk.record import Recorder, sole_rect
    P = load()
    sim = sc.Sim("xmc", P)
    sim.set_pose(sc.stand_pose(P))
    sc.settle(sim, P, 1.0)
    rec = Recorder(sim, every=2)
    sim.on_step = rec
    sc.settle(sim, P, 0.5)
    lg = rec.log(walk.cfg()["robot"]["leg_m"])
    fz = lg.grf["l"][:, 2] + lg.grf["r"][:, 2]
    assert fz[-50:].mean() == pytest.approx(lg.mass * G, rel=0.02)
    assert abs(lg.com_vel[-50:]).max() < 0.01
    assert lg.dt == pytest.approx(0.002)
    x0, x1, y0, y1, z = sole_rect(sim.m, "l")
    assert (x1 - x0) == pytest.approx(P.foot.size[0] / 1000) and (y1 - y0) == pytest.approx(P.foot.size[1] / 1000)
    assert z == pytest.approx(-P.leg.ankle_pitch_height / 1000)
    cu = (lg.cop["l"][-1, 0] - lg.foot_pos["l"][-1, 0] - x0) / (x1 - x0)
    assert 0.0 < cu < 1.0


def test_walk_config_matches_robot():
    from cad.params import load
    P, C = load(), walk.cfg()
    assert C["robot"]["leg_m"] * 1000 == pytest.approx(P.leg.thigh + P.leg.shin + P.leg.ankle_pitch_height)
    assert C["robot"]["volts"] == P.actuation.judge_voltage
    assert C["robot"]["option"] in P.stage3.options
    v = C["targets"]["speed"]
    assert v * v / (G * C["robot"]["leg_m"]) == pytest.approx(0.053, abs=0.001)          # 문서: 0.30 m/s = Fr 0.053
    h = C["human"]
    assert 0.5 * h["alexander"]["a"] * 0.053 ** h["alexander"]["b"] == pytest.approx(0.48, abs=0.01)   # 문서: 걸음 길이 0.48 L


# ---------------------------------------------------------------- 서보 구성·속도 예산
def test_research_servos_are_added_in_memory_only():
    """보행 연구가 견주는 서보·서보 구성은 walk.yaml에 있고, 설계 값 파일(robot.yaml)에는 없다."""
    from cad.params import load
    P0, P = load(), walk.robot_params()
    C = walk.cfg()
    for name in C["servos"]:
        assert name not in P0.actuators and name in P.actuators
    for name in C["options"]:
        assert name not in P0.stage3.options and name in P.stage3.options
    w = P.actuators["XC430W150"]
    assert (w.stall, w.no_load_rpm, w.v_ref) == (1.6, 106, 12.0)             # e-manual 12 V 값


def test_rocker_keeps_ankle_when_flat_and_lifts_it_when_rolling():
    from sim.walk import budget as B
    assert B.rocker(0.1, 0.0, 0.029, 0.052, 0.04) == pytest.approx((0.1, 0.04))
    x, z = B.rocker(0.0, math.radians(20), 0.062, 0.0, 0.04)                 # 발판 앞 끝 모서리를 축으로 뒤꿈치를 20° 들면
    assert z == pytest.approx(0.062 * math.sin(math.radians(20)) + 0.04 * math.cos(math.radians(20)))
    assert x > 0
    x2, z2 = B.rocker(0.0, math.radians(-8), -0.038, 0.0, 0.04)              # 뒤 끝 모서리로 닿으면 발목이 뒤로·위로
    assert x2 < 0 and z2 > 0.04


@pytest.fixture(scope="module")
def budget_model():
    from sim.walk import budget as B
    return B.Model()


def test_budget_crouch_reproduces_current_planner(budget_model):
    """웅크린 걸음 기준 동작이 지금 걸음(게이트 걸음새 0.10 m/s)의 계획과 같은 무릎 속도·옆 흔들림을 낸다."""
    from sim.walk import budget as B
    g = B.Gait(kind="crouch", v=0.10, s=0.05, d=0.1, c=0.010, knee=35, y_cop=1.2 * 0.0355)
    r = B.evaluate(budget_model, g, ("R3",))
    assert r["ok"] and not r["range_over"]
    u = r["use"]["R3"]
    assert u["knee"]["swing"]["speed"] == pytest.approx(0.89, abs=0.05)     # sim.stage3 계획 속도 비 0.87~0.90
    assert u["hip_roll"]["stance"]["speed"] == pytest.approx(0.53, abs=0.06)
    assert r["m"]["midstance_knee_deg"] == pytest.approx(18.5, abs=1.0)      # 계획의 한발 지지 중간 무릎
    assert r["m"]["sway"] == pytest.approx(0.0279, abs=0.002)
    assert r["limit"]["R3"]["feasible"]


def test_budget_straight_knee_on_rocker_beats_crouch(budget_model):
    """W0의 주 결과: 0.24 m/s에서 웅크린 걸음은 한계를 넘고, 굴림 발 + 편 무릎은 한발 지지 구간이 한계 안이다(지금 서보)."""
    from sim.walk import budget as B
    s = B.human_step(0.24) * 0.8
    rs = [B.evaluate(budget_model, B.Gait(kind="crouch", v=0.24, s=s, d=0.1, c=0.006, knee=k), ("R3",)) for k in (30, 40, 50)]
    crouch = min(r["limit_core"]["R3"]["use"] for r in rs if r["ok"])        # 무릎 30은 다리가 닿지 않는다
    rk = dict(kind="roll", load=0.1, pre=0.1, x_heel=-0.020, x_toe=0.029, r_heel=0.052, r_toe=0.052)
    roll = B.evaluate(budget_model, B.Gait(v=0.24, s=s, d=0.1, c=0.006, phi=10, beta_hs=8, beta_to=20, t_ho=0.9, dip_mm=0.0, **rk), ("R3",))
    assert crouch > 1.2
    assert roll["ok"] and roll["limit_core"]["R3"]["use"] < 1.0
    assert roll["m"]["midstance_knee_deg"] == pytest.approx(10.0, abs=0.5)
    assert roll["limit"]["R3"]["use"] > 1.0                                    # 다리가 바뀌는 구간까지 넣으면 넘는다 — W2가 풀 문제


def test_budget_candidates_cover_three_gait_kinds():
    from sim.walk import budget as B
    fams = {f for f, _ in B.candidates()}
    assert fams == {"crouch", "flat", "roll"}
    assert B.human_step(0.30) == pytest.approx(0.48 * 0.173, abs=0.002)


# ---------------------------------------------------------------- 밀기
def test_pusher_applies_force_only_in_window():
    from cad.params import load
    from sim.stage3 import scenarios as sc
    from sim.walk.push import Pusher
    P = load()
    sim = sc.Sim("xmc", P)
    sim.set_pose(sc.stand_pose(P))
    b = sim.m.body("base_link").id
    sim.on_step = Pusher(sim, 0.1, 0.5, 90.0, 0.1)
    seen = []
    for _ in range(15):
        sim.command(sc.stand_pose(P))
        sim.step_policy(False)
        seen.append((sim.d.time, sim.d.xfrc_applied[b, :3].copy()))
    on = [f for t, f in seen if 0.1 <= t < 0.2]
    off = [f for t, f in seen if t < 0.09 or t > 0.21]
    assert all(f[1] == pytest.approx(5.0) and abs(f[0]) < 1e-9 for f in on)
    assert all(np.allclose(f, 0) for f in off)


# ---------------------------------------------------------------- 사람 자료(받아 둔 경우만)
def test_human_trial_converts_to_gait_log():
    from sim.walk import human
    if not (human.ASCII / "WBDS01walkT02mkr.txt").exists():
        pytest.skip("사람 자료 없음 — python -m sim.walk.human fetch")
    row = [r for r in human.info_rows() if r["FileName"].startswith("WBDS01walkT02")][0]
    lg = human.load_trial(row)
    assert lg.mass == pytest.approx(float(row["Mass"]), rel=0.08)             # 힘판 영점을 고친 뒤 몸무게와 맞는다
    C = walk.cfg()
    m = M.analyze(lg, {**C["metrics"], **C["human_data"]["metrics"]})
    assert m["ok"] and 0.6 < m["step_time"] < 0.9
    assert m["froude"] == pytest.approx(0.052, abs=0.004)
    assert m["heel_strike_ratio"] > 0.6 and m["midstance_knee_deg"] < 12
    assert 0.3 < m["fall_ratio"] < 0.7


# ---------------------------------------------------------------- W0 요약(커밋한 결과)
def test_w0_summary_is_consistent():
    import json
    from cad import ROOT
    p = ROOT / "docs" / "reports" / "walk_w0" / "summary.json"
    s = json.loads(p.read_text())
    f = s["facts"]
    assert f["ankle_to_toe_mm"] == 62.0 and f["toe_ankle_torque_nm"] > f["servo_10v2"]["XL430"]["stall_nm"]   # 발끝으로 서면 발목 XL430 스톨을 넘는다
    sw = s["sweep"]
    assert sw["n_runs"] == 5616 and sw["ceiling_no_saturation"] <= sw["ceiling_walked"] < 0.20
    first = next(r for r in sw["rows"] if r.get("sat") and max(r["sat"].values()) > 0)
    assert max(first["sat"], key=first["sat"].get) == "hip_pitch:swing"       # H1: 가장 먼저 포화하는 것은 휘두르는 고관절 피치
    b = s["budget"]["core|c6|human"]
    assert b["roll/R3"]["v"] > b["crouch/R3"]["v"]
    assert "flat/R3" not in b                                                  # 지금 평발로는 편 무릎 기준 동작이 한계 안에 들지 않는다
    assert not any(k.startswith("roll/") and k != "roll/W3" for k in s["budget"]["full|c6|human"])
    h = s["human"]["target"]["young"]
    assert h["fall_ratio"]["median"] == pytest.approx(0.49, abs=0.05) and h["midstance_knee_deg"]["median"] < 10
    assert s["baseline"]["fwd_10"]["m"]["fall_ratio"] == 0.0
    assert s["baseline"]["sweep_18"]["phone_n"] < walk.cfg()["targets"]["phone_load_max_n"]
    assert 0.3 < s["push_b0"]["front"]["min"] < 1.0
