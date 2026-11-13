"""단계 3.2 테스트: 1호기 R0(고관절 롤만 XM430), 동작 두 갈래 판정(1분 창), 무릎 찾기 속도, 벤치 기준값·온도 모델."""
import math

import mujoco
import numpy as np
import pytest

from cad.params import load
from sim.stage3 import gate31 as g31
from sim.stage3 import gate32 as g32
from sim.stage3 import model as md
from sim.stage3.servo import option_kinds


@pytest.fixture(scope="module")
def P():
    return load()


def test_r0_kinds_cost_and_mass(P):
    """R0 = 고관절 롤 XM430-W350 2개 + XL430 18개. 모델 질량은 XL430 판 + 서보 차 2개 + XM 혼 나사(사용자 답 12: 약 +50 g)."""
    k = option_kinds(P, "R0", list(P.joints))
    assert sorted(j for j, v in k.items() if v == "XM430") == ["l_hip_roll", "r_hip_roll"]
    assert sum(v == "XL430" for v in k.values()) == 18
    a = P.actuators
    assert g31.servo_cost(P, k) == pytest.approx(2 * a.XM430.price + 18 * a.XL430.price)
    kg = {v: mujoco.MjModel.from_xml_path(str(md.OUT / f"robot_stage3_{v}.xml")).body_subtreemass[1] for v in ("xl", "xmr")}
    fm = P.fastener_mass_g
    servo = 2 * (a.XM430.mass - a.XL430.mass + fm.idler.XM430 - fm.idler.XL430) / 1000   # v0.16: 아이들러 세트 차(HN12-I101 − HN11-I101)도
    assert servo < kg["xmr"] - kg["xl"] < servo + 0.003
    assert md.servo_kind(P, "l_knee", "xmr") == "XL430" and md.servo_kind(P, "r_hip_roll", "xmr") == "XM430"


def test_motion_classes_cover_scenarios(P):
    """사용자 답 1: 계속하는 동작과 짧은 동작이 겹치지 않고, 게이트 시나리오를 모두 덮는다."""
    m = P.stage3.motions32
    cont, short = set(m.continuous), set(m.short)
    assert not cont & short
    assert set(g32.STATICS) <= cont | short
    assert set(P.stage3.walks31) <= cont | short
    assert "side_40" in short                                         # SPEC v1.5 바꾸는 것 5: 옆걸음 40 mm는 짧은 동작
    assert float(m.short_window_s) == 60


def test_fill_rms_one_minute():
    """그 동작 한 번(10초) + 나머지 50초를 서기로 채운 1분 창."""
    sumsq = 0.7 ** 2 * 10.0
    assert g32.fill_rms(sumsq, 10.0, 0.1, 60) == pytest.approx(math.sqrt((4.9 + 50 * 0.01) / 60))
    assert g32.fill_rms(sumsq, 10.0, 0.1, 10) == pytest.approx(0.7)              # 창이 동작보다 짧으면 그 동작 RMS
    assert g32.fill_rms(sumsq, 10.0, 0.0, 60) == pytest.approx(0.7 / math.sqrt(6))


def test_short_judge_uses_minute_window():
    """10초 RMS로는 넘지만 1분 창이면 들어오는 짧은 동작: 새 판정은 통과, 옛 판정(pass10)은 그대로 남긴다."""
    res = {"duration_s": 10.0, "joints": {"r_hip_roll": {"peak": 1.0, "peak_lim": 1.03, "rms": 0.65, "rms_lim": 0.28,
                                                        "pass": False, "sumsq": 0.65 ** 2 * 10}}}
    stand = {"joints": {"r_hip_roll": {"rms_all": 0.05}}}
    g32.short_judge(res, stand, 60)
    v = res["joints"]["r_hip_roll"]
    assert v["pass"] and not v["pass10"]
    assert v["rms60"] == pytest.approx(math.sqrt((0.65 ** 2 * 10 + 50 * 0.0025) / 60), abs=1e-3)
    assert res["worst"] < 1.0 < res["worst10"]
    res["joints"]["r_hip_roll"]["peak"] = 1.1                                      # 순간 최대는 그대로 본다
    res["joints"]["r_hip_roll"]["pass"] = False
    g32.short_judge(res, stand, 60)
    assert not res["joints"]["r_hip_roll"]["pass"]


def test_gait_speed_override(P):
    """무릎 찾기(답 3)는 걸음새에 속도를 넣는다(0.08 m/s까지). 3.1 걸음새(속도 없음)는 보행 시나리오 속도 그대로."""
    assert g31.gait_cfg(P, "fwd_10", {"vx": 0.08})["vx"] == pytest.approx(0.08)
    assert g31.gait_cfg(P, "fwd_10", {"knee": 30})["vx"] == pytest.approx(0.10)
    assert min(P.stage3.knee32.vx) == pytest.approx(0.08)


def test_square_equivalent_profile():
    """벤치 '걸음처럼' 네모 파형: 같은 RMS·같은 평균 |τ|."""
    x = np.r_[np.full(30, 0.5), np.zeros(70)]
    A, d = g32.square_equiv(x)
    assert A == pytest.approx(0.5) and d == pytest.approx(0.3)
    rng = np.random.default_rng(0)
    y = np.abs(rng.normal(0.3, 0.1, 1000))
    A, d = g32.square_equiv(y)
    assert A * math.sqrt(d) == pytest.approx(math.sqrt(np.mean(y ** 2)))
    assert A * d == pytest.approx(np.mean(y))


def test_heat_time_to_limit():
    """1차 온도 모델(상승 ∝ 토크²): 시험 토크에서 40 °C 오르는 서보, 35 °C 여유."""
    from bench.heat import time_to_limit
    assert time_to_limit(40.0, 300.0, 0.4, 0.4, 35.0) == pytest.approx(300 * math.log(8))
    assert time_to_limit(40.0, 300.0, 0.4, 0.3, 35.0) is None                    # 정상 상승 22.5 °C < 35 °C: 계속 가능
    assert time_to_limit(40.0, 300.0, 0.4, 0.5, 35.0) < time_to_limit(40.0, 300.0, 0.4, 0.45, 35.0)


def test_bench_ref_consistent():
    """bench/sim_ref.json: 걸음처럼 네모 파형이 그 걸음새의 10초 RMS와 같은 RMS(관절 열 순서가 맞는지도 이것으로 본다)."""
    import json
    from pathlib import Path
    p = Path(g32.BENCH_REF)
    if not p.exists():
        pytest.skip("python -m sim.stage3.gate32 bench-ref")
    d = json.loads(p.read_text(encoding="utf-8"))
    rows = [v for k, v in d.items() if isinstance(v, dict) and "walk_like" in v]
    assert rows
    for v in rows:
        w = v["walk_like"]
        assert w["torque_nm"] * math.sqrt(w["duty"]) == pytest.approx(v["rms10_nm"], rel=0.02)
        assert w["torque_nm"] * w["duty"] == pytest.approx(v["mean_abs_nm"], rel=0.02)
        assert v["joint"].endswith("knee")
