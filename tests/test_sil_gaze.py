"""단계 4-3 시선: 고개 속도 프로파일(firmware/core/robot.cpp Gaze::step — 파이썬 기준 sim/sil/gaze.py profile_step)과 펌웨어로 돌린 고개 동작."""
import math
import random

import numpy as np
import pytest

from cad.params import load
from sim.sil import gaze as GZ


def _run(moves, T=5.0, vmax=180.0, a=3000.0, dt=0.02):
    """moves = [(시각, 목표)] → 자리의 시간열."""
    x = u = g = 0.0
    xs, k = [], 0
    for n in range(int(T / dt)):
        while k < len(moves) and moves[k][0] <= n * dt + 1e-9:
            g = moves[k][1]
            k += 1
        x, u = GZ.profile_step(x, u, g, vmax, a, dt)
        xs.append(x)
    return np.array(xs), g


def test_profile_always_settles_and_stays_inside_the_limits():
    """어떤 크기의 계단에서도 목표에 멎고(4-1의 식은 30.00°·2.40° 같은 값에서 ±2.4°로 끝없이 오갔다), 속도 ≤ 180°/s, 가속 ≤ 3000°/s², 사다리꼴 시간 + 두 주기 안에 닿는다."""
    dt = 0.02
    for g in [0.01 * k for k in range(1, 9001, 7)] + [30.0, 2.4, 4.8, 10.8, 90.0]:
        xs, _ = _run([(0.0, g)], T=2.0)
        v = np.diff(np.concatenate([[0.0], xs])) / dt
        assert xs[-1] == pytest.approx(g, abs=1e-9) and np.ptp(xs[-25:]) == 0.0, g
        assert np.all(np.diff(xs) >= -1e-12), g                       # 지나치지 않는다
        assert np.abs(v).max() <= 180.0 + 1e-6 and np.abs(np.diff(np.concatenate([[0.0], v]))).max() / dt <= 3000.0 * 1.5 + 1e-6, g   # 차분 가속(한 주기 평균 속도의 차)은 1.5배까지 나온다
        ideal = g / 180.0 + 180.0 / 3000.0 if g >= 10.8 else 2.0 * math.sqrt(g / 3000.0)
        k = int(np.argmax(np.abs(xs - g) < 1e-9))
        assert (k + 1) * dt <= ideal + 2 * dt + 1e-9, g
    rnd = random.Random(3)
    for _ in range(400):                                              # 가는 도중에 목표가 바뀌어도
        mv = sorted([(0.0, rnd.uniform(-90, 90))] + [(rnd.uniform(0.05, 1.5), rnd.uniform(-90, 90)) for _ in range(3)])
        xs, g = _run(mv, T=4.5)
        assert xs[-1] == pytest.approx(g, abs=1e-9) and np.ptp(xs[-25:]) == 0.0
        assert np.abs(np.diff(xs)).max() / dt <= 180.0 + 1e-6


@pytest.mark.slow
def test_firmware_gaze_reaches_the_goal_and_holds_still():
    """펌웨어: 30.00°(옛 식이 흔들리던 값)를 포함한 목표들에 닿아 멎는다. 주기마다의 목표 변화가 180°/s를 넘지 않는다. 0.01° 단위로 온 값 그대로."""
    from sim.sil.harness import Sil
    s = Sil()
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(4.5)
    ip, it = s.core.joints.index("neck_pan"), s.core.joints.index("neck_tilt")
    for pan, tilt in ((30.0, -10.0), (-62.4, 12.0), (2.4, 0.0), (90.0, -50.0), (0.0, 0.0)):
        out = []
        s.phone.gaze(pan, tilt)
        s.run(2.2, on_cycle=lambda s_: out.append(np.degrees(s_.state()["target"][[ip, it]])) if s_.state()["cycle"] % 2 == 0 else None)
        a = np.array(out)
        assert a[-1] == pytest.approx([pan, tilt], abs=0.01), (pan, tilt, a[-1])
        assert np.ptp(a[-40:], axis=0).max() < 1e-4, (pan, tilt)        # 멎은 뒤 움직이지 않는다
        assert np.abs(np.diff(a, axis=0)).max() / 0.02 <= 180.0 * 1.001
    assert s.state()["mon_blocked"] == 0 and not s.sim.fallen()


@pytest.mark.slow
def test_head_motion_by_firmware_keeps_phone_load_and_neck_torque_in_limits():
    """고개를 끝에서 끝으로(숙임 끝 ↔ 들기 끝): 목 서보가 낸 속도 ≈ 상한, 폰 앞 방향 하중 × 3 < 10 N(SPEC 5장), 목 토크 게이트, 감시 막음 0."""
    P = load()
    r = GZ.motion("tilt_full")
    assert r["ok"] and r["mon_blocked"] == 0 and r["neck_worst"] < 1.0
    assert 150.0 < r["neck_v_dps"][1] < 180.0 * 1.10 and r["phone_x3"] < float(P.head.pull_off_min_n)


@pytest.mark.slow
def test_gaze_and_nod_overlap_on_one_axis_stays_inside_phone_and_neck_limits():
    """시선이 틸트 끝에서 끝으로 가는 동안 끄덕임(150%)을 같이: 목 속도는 180°/s를 넘지만(몸짓이 더하는 값은 시선 상한과 따로다) 폰 하중·목 토크는 한도 안."""
    P = load()
    r = GZ.overlap("nod", sweep=(0.0, 0.0), tilt=(-50.0, 20.0))
    assert r["ok"] and r["gestures"] == ["done"] and r["mon_blocked"] == 0
    assert r["neck_v_dps"][1] > 200.0 and r["neck_worst"] < 1.0 and r["phone_x3"] < float(P.head.pull_off_min_n)


@pytest.mark.slow
def test_board_side_latency_from_gaze_frame_to_neck_motion():
    """GAZE 프레임이 보드에 닿은 뒤 목이 움직이기 시작할 때까지 — SPEC의 150 ms(카메라부터) 가운데 보드 쪽 몫이 60 ms 안."""
    r = GZ.latency(6)
    assert r["to_target_ms"]["max"] <= 30.0 and r["to_motion_ms"]["max"] <= 60.0, r
