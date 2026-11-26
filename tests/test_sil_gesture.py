"""단계 4-3 몸짓: params gestures → 펌웨어 표(firmware/gen/gesture_data.h) → 펌웨어 재생기(firmware/core/robot.cpp Gesture)를 SIL로 돌려 본다.
길(자기 충돌 감시 · 그만두는 길)과 묶음은 sim/sil/gestures.py가 한다 — 여기서는 약속(받는 때·거절·그만두기·좌우·알림)과 그 도구가 맞게 도는지를 본다."""
import math

import numpy as np
import pytest

from sim.sil import gestures as G
from sim.sil.harness import GESTURE, Sil


def _flag(name):
    from sim.sil.harness import PROTO
    return 1 << PROTO["flags"][name]


def _standing(**kw):
    s = Sil(**kw)
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(4.5)
    assert s.state()["act"] == "HOLD" and not s.sim.fallen()
    return s


def _deg(s, name):
    return math.degrees(float(s.state()["target"][s.core.joints.index(name)]))


def _until_done(s, seconds=9.0):
    n = len(s.phone.gesture_results())
    s.run(seconds, until=lambda s_: len(s_.phone.gesture_results()) > n and not s_.state()["gesture"])
    return s.phone.gesture_results()[-1]


# ---------------------------------------------------------------- 표
def test_tables_cover_the_protocol_list_and_end_at_the_stand_pose():
    S = G.spec()
    assert set(S["moves"]) == set(GESTURE) and {m["id"] for m in S["moves"].values()} == set(GESTURE.values())
    base = S["base"]
    for name, mv in S["moves"].items():
        assert len(mv["t"]) == len(mv["keys"]) and all(t > 0 for t in mv["t"])
        assert mv["keys"][-1] == pytest.approx(base), name          # 마지막 열쇠는 서기 자세
    F = {k: bool(S["moves"]["nod"]["flags"] & v) for k, v in __import__("sim.sil.gen", fromlist=["x"]).GEST_FLAG.items()}
    assert F == {"right": False, "left": False, "legs": False, "neck": True}       # 끄덕임은 고개만 — 걷는 중에도 받는다
    assert S["moves"]["bow"]["flags"] & 4 and not S["moves"]["bow"]["flags"] & 3
    hug = S["moves"]["hug"]["keys"][1]
    assert hug[9] > 2.0 and 0.4 * hug[9] < hug[10] < 0.6 * hug[9]                   # 두 팔을 뻗으면 발목을 3.6° 펴 몸을 뒤로 — 한 팔이면 그 절반
    bow = S["moves"]["bow"]["keys"][0]
    assert bow[8] == 25.0 and 12.0 < bow[9] < 18.0                                  # 인사: 몸통 25°에 발목 15°


def test_balance_keeps_the_centre_of_mass_over_the_stand_position():
    from sim.sil import gen
    from cad.params import load
    com_x, stand = gen._com_fn(load())
    c0 = com_x(stand)
    for name in G.names():
        for side in G.variants(name):
            worst = max(abs(com_x(G.targets(name, row, side)) - c0) for _t, row in G.values(name, dt=0.1))
            # 열쇠에서는 0, 사이(관절 각을 곧게 이은 곳)에서도 2 mm 안. 고개만 쓰는 끄덕임은 보정하지 않는다(머리 15°에 1.9 mm)
            assert worst < (0.0025 if name == "nod" else 0.002), (name, side, worst)
    hug = dict(stand)
    hug.update(l_shoulder_pitch=-90, r_shoulder_pitch=-90, l_elbow=-90, r_elbow=90)
    assert com_x(hug) - c0 > 0.006        # 보정이 없으면 두 팔을 뻗을 때 6 mm 넘게 앞으로 간다(서기가 버티는 오차 ±6 mm)


def test_neck_keys_stay_inside_the_gaze_limits_at_full_speed():
    from cad.params import load
    gz = load().neck.gaze
    for name in G.names():
        r = G.peak_rates(name, 150)
        for j in ("neck_pan", "neck_tilt"):
            if j in r:
                assert r[j]["v_dps"] <= float(gz.v_max_dps) and r[j]["a_dps2"] <= float(gz.a_max_dps2), (name, r[j])
        assert all(v["ratio_no_load"] < 0.8 for v in r.values()), (name, r)       # 서보 무부하 속도(10.2 V)의 80% 안


def test_one_arm_path_is_monitor_free_for_every_head_pose():
    r = G.path_check("wave", 1)
    assert r["samples"] > 20000 and r["blocked"] == 0 and r["aborts"] > 20 and r["abort_blocked"] == 0, r


@pytest.mark.slow
def test_every_path_and_every_abort_path_is_monitor_free():
    for name in G.names():
        for side in G.variants(name):
            r = G.path_check(name, side)
            assert r["blocked"] == 0 and r["abort_blocked"] == 0, r


# ---------------------------------------------------------------- 펌웨어 재생기
@pytest.mark.slow
def test_firmware_player_follows_the_reference_and_reports_done():
    """펌웨어가 낸 팔 목표가 파이썬 기준(G.values → G.targets — 길 검사가 쓰는 것)과 같다. 도는 동안 '제스처 중' 표시, 끝나면 EVENT 7(번호, 윗바이트 0)."""
    s = _standing()
    ref = {round(t, 2): G.targets("wave", row, 1) for t, row in G.values("wave")}
    arm = ("r_shoulder_roll", "r_elbow", "r_shoulder_pitch", "l_shoulder_roll", "l_elbow")
    seen = {"err": 0.0, "n": 0, "flag": 0, "k": 0}

    def cyc(s_):
        x = s_.state()
        if not x["gesture"]:
            return
        seen["flag"] += bool(x["flags"] & _flag("GESTURE"))
        if x["cycle"] % 2:
            return
        seen["k"] += 1
        q = ref.get(round(0.02 * seen["k"], 2))
        if q is not None:
            seen["n"] += 1
            seen["err"] = max(seen["err"], max(abs(_deg(s_, j) - q[j]) for j in arm))
    s.phone.gesture("wave", 1)
    s.run(8.0, on_cycle=cyc, until=lambda s_: bool(s_.phone.gesture_results()) and not s_.state()["gesture"])
    assert s.phone.gesture_results()[-1][1:] == (GESTURE["wave"], "done")
    assert seen["n"] > 200 and seen["err"] < 0.3, seen          # 한 주기(20 ms) 어긋남 안에서 같다
    assert seen["flag"] > 400
    s.run(0.5)
    x = s.state()
    assert not x["flags"] & _flag("GESTURE") and x["act"] == "HOLD" and x["mon_blocked"] == 0 and not s.sim.fallen()
    assert _deg(s, "r_shoulder_roll") == pytest.approx(-10.0, abs=0.01) and _deg(s, "r_elbow") == pytest.approx(0.0, abs=0.01)
    assert [e for e in s.phone.event_names() if e != "GESTURE_DONE"] == []


@pytest.mark.slow
def test_side_two_mirrors_side_one_and_speed_scales_time():
    peak = {}
    for side in (1, 2):
        s = _standing()
        s.phone.gesture("point", side, 150)
        lo = {"r": 0.0, "l": 0.0}

        def cyc(s_):
            for k in lo:
                lo[k] = min(lo[k], _deg(s_, f"{k}_shoulder_pitch"))
        t0 = s.bus.t
        s.run(8.0, on_cycle=cyc, until=lambda s_: bool(s_.phone.gesture_results()))
        peak[side] = (lo, s.phone.gesture_results()[-1][0] - t0)
    assert peak[1][0]["r"] == pytest.approx(-90.0, abs=0.1) and peak[1][0]["l"] == pytest.approx(0.0, abs=0.1)
    assert peak[2][0]["l"] == pytest.approx(-90.0, abs=0.1) and peak[2][0]["r"] == pytest.approx(0.0, abs=0.1)
    T = sum(G.spec()["moves"]["point"]["t"])
    assert peak[1][1] == pytest.approx(T / 1.5, abs=0.15)        # 150% → 걸리는 시간이 1/1.5


@pytest.mark.slow
def test_refused_when_not_standing_or_busy_or_unknown():
    s = Sil()
    s.run(0.3)
    s.phone.gesture("wave")                                      # 토크가 꺼진 채
    s.run(0.3)
    s.phone.set_mode("SIT")
    s.run(4.5)
    assert s.state()["act"] == "HOLD" and s.state()["mode"] == 1
    s.phone.gesture("wave")                                      # 앉아서는 팔 몸짓을 받지 않는다
    s.run(0.3)
    s.phone.gesture("nod")                                       # 고개만 쓰는 몸짓은 받는다
    r = _until_done(s, 3.0)
    assert r[1:] == (GESTURE["nod"], "done")
    s.phone.set_mode("STAND")
    s.run(4.0)
    s.phone.gesture(99)                                          # 모르는 번호
    s.run(0.2)
    s.phone.gesture("hug")
    s.run(1.0)
    s.phone.gesture("wave")                                      # 다른 몸짓이 도는 중
    s.run(0.2)
    res = [(g[1], g[2]) for g in s.phone.gesture_results()]
    assert res == [(GESTURE["wave"], "refused"), (GESTURE["wave"], "refused"), (GESTURE["nod"], "done"), (99, "refused"), (GESTURE["wave"], "refused")]
    assert _until_done(s)[1:] == (GESTURE["hug"], "done")        # 거절은 도는 몸짓을 건드리지 않는다
    assert s.state()["mon_blocked"] == 0 and not s.sim.fallen()


@pytest.mark.slow
def test_stop_walk_and_mode_change_abort_then_carry_on():
    """멈춤(STOP 0)이면 서기 자세로 돌아간다. 걷기·앉기 명령이면 먼저 돌아간 뒤에 걷고 앉는다."""
    s = _standing()
    s.phone.gesture("hug")
    s.run(2.5)
    assert _deg(s, "r_elbow") > 60.0
    s.phone.stop(0)
    t0 = s.bus.t
    r = _until_done(s, 3.0)
    assert r[2] == "aborted" and r[0] - t0 == pytest.approx(G.spec()["abort_s"], abs=0.1)
    assert _deg(s, "r_elbow") == pytest.approx(0.0, abs=0.01) and _deg(s, "l_shoulder_pitch") == pytest.approx(0.0, abs=0.01) and s.state()["act"] == "HOLD"
    s.phone.gesture("point", 1)
    s.run(1.5)
    s.phone.set_mode("WALK")
    s.phone.walk(0.15)
    s.run(0.5)
    assert s.state()["act"] == "HOLD" and s.state()["gesture_aborting"]          # 아직 팔을 내리는 중 — 걷지 않는다
    s.run(1.5)
    assert s.state()["act"] == "WALK" and s.phone.gesture_results()[-1][2] == "aborted"
    s.run(2.0)
    s.phone.walk(0.0)
    s.phone.stop(0)
    s.run(3.5)
    assert s.state()["act"] == "HOLD" and not s.sim.fallen()
    s.phone.gesture("bow")
    s.run(1.6)
    assert s.state()["gesture_lean"] == pytest.approx(math.radians(25.0), abs=1e-3)
    s.phone.set_mode("SIT")
    s.run(1.4)
    assert s.phone.gesture_results()[-1][2] == "aborted"
    s.run(3.5)
    assert s.state()["act"] == "HOLD" and s.state()["mode"] == 1 and s.state()["mon_blocked"] == 0 and not s.sim.fallen()


@pytest.mark.slow
def test_link_loss_phone_out_and_freeze_stop_the_gesture():
    s = _standing()
    s.phone.gesture("wave", 0)
    s.run(2.0)
    s.phone.alive = False                                        # BLE 끊김
    s.run(2.0)
    assert not s.state()["gesture"] and _deg(s, "r_shoulder_roll") == pytest.approx(-10.0, abs=0.01)
    s.phone.alive = True
    s.run(0.6)
    assert [g[2] for g in s.phone.gesture_results()] == ["aborted"]              # 다시 붙은 뒤에 알림이 온다
    s.phone.gesture("hug")
    s.run(2.0)
    s.board.phone = False                                        # 폰 감지 스위치 열림
    s.run(1.5)
    assert s.phone.gesture_results()[-1][2] == "aborted" and "PHONE_OUT" in s.phone.event_names() and _deg(s, "r_elbow") == pytest.approx(0.0, abs=0.01)
    s.phone.gesture("hug")
    s.run(0.3)
    assert s.phone.gesture_results()[-1][2] == "refused"                         # 폰이 없으면 받지 않는다
    s.board.phone = True
    s.run(0.3)
    s.phone.gesture("hug")
    s.run(2.6)
    held = _deg(s, "r_elbow")
    assert held > 80.0
    s.phone.stop(1)                                              # 지금 자세 고정
    s.run(1.0)
    x = s.state()
    assert x["act"] == "FROZEN" and not x["gesture"] and _deg(s, "r_elbow") == pytest.approx(held, abs=3.0) and s.phone.gesture_results()[-1][2] == "aborted"
    s.phone.set_mode("STAND")                                    # 고정에서 나와 서기 자세로(3초)
    s.run(4.0)
    x = s.state()
    assert x["act"] == "HOLD" and _deg(s, "r_elbow") == pytest.approx(0.0, abs=0.01) and x["mon_blocked"] == 0 and not s.sim.fallen()


@pytest.mark.slow
def test_power_button_during_a_gesture_puts_the_arms_down_before_shutting_down():
    s = _standing()
    s.run(2.5)
    s.phone.gesture("wave", 1)
    s.run(2.5)
    s.board.button = True
    s.run(0.2)
    s.board.button = False
    s.run(1.3)
    assert s.phone.gesture_results()[-1][2] == "aborted" and s.state()["act"] in ("MOVE", "HOLD")
    s.run(25.0, until=lambda s_: s_.state()["powering_off"])          # 앉기 3초 + 끄기 동작 16.5초 + 0.5초
    x = s.state()
    assert x["powering_off"] and x["torque_on"] == 0 and x["mon_blocked"] == 0 and s.board.off_pin


@pytest.mark.slow
def test_nod_while_walking_and_gesture_refused_for_arms():
    s = _standing()
    s.phone.set_mode("WALK")
    s.phone.walk(0.20)
    s.run(3.0)
    s.phone.gesture("wave")
    s.run(0.2)
    assert s.phone.gesture_results()[-1][2] == "refused"                         # 걷는 정책이 어깨를 쓴다
    s.phone.gaze(30.0, -10.0)
    s.run(1.0)
    tilt = []
    s.phone.gesture("nod", 0, 150)
    s.run(1.2, on_cycle=lambda s_: tilt.append(_deg(s_, "neck_tilt")))
    assert s.phone.gesture_results()[-1][2] == "done"
    assert max(tilt) == pytest.approx(-10.0 + 15.0, abs=0.5) and _deg(s, "neck_pan") == pytest.approx(30.0, abs=0.5)      # 시선에 더해진다
    s.run(2.0)
    assert s.state()["act"] == "WALK" and not s.sim.fallen() and s.state()["mon_blocked"] == 0


@pytest.mark.slow
def test_gate_bundle_tools_on_one_gesture():
    """묶음 도구(sim.sil.gestures.run_one)가 이름값 인사에서 내는 값: 감시 0, 넘어짐·반사 0, 게이트 통과, 폰 하중 × 3 < 10 N, 기울기는 숙임 + 서보 처짐."""
    r = G.run_one("bow", 0, 150)
    assert r["ok"] and r["result"] == "done" and r["mon_blocked"] == 0 and not r["reflex"] and not r["tilted_slow"]
    assert r["gate"]["pass"] and r["gate"]["worst"] < 0.7 and r["gate"]["worst_joint"].endswith("hip_pitch")
    assert 27.0 < r["tilt_max_deg"] < 36.0 and r["foot_lift_deg"] < 1.0 and r["phone_x3"] < 10.0
    assert r["seconds"] == pytest.approx(3.2 / 1.5, abs=0.15)


@pytest.mark.slow
def test_slow_topple_out_of_a_bow_still_triggers_the_reflex():
    """인사로 숙인 채 약한 힘으로 천천히 밀려 넘어가면 기우는 각속도가 기준(1.5 rad/s)에 못 미친다 — 숙이는 몸짓 동안에는 각속도 없이도 반사를 건다(스스로 정한 것 132)."""
    from cad.params import load
    from sim.sil.falls import fall_run_sil
    case = {"dir": "front", "i": 0, "angle_deg": 0.0, "impulse_ns": 3.2 * 4.0, "push_s": 4.0, "pan": 0.0, "tilt": 0.0}
    r = fall_run_sil(load(), case, gesture=("bow", 0, 50, 3.4))
    assert r["gesture_at_push"]["lean_deg"] == pytest.approx(25.0, abs=0.5)
    assert r["fell"] and r["fw"]["reflex_dt"] is not None and r["fw"]["reflex_dt"] < 0.0 and r["fw"]["act"] == "FALLEN"
    assert r["fw"]["rate_peak"] < float(load().safety.fall.lift_inhibit.rate_min_rad_s)        # 각속도 조건만으로는 켜지지 않았을 넘어짐
    assert not r["screen_first"] and not r["screen_first_spec"] and "aborted" in r["gesture_results"]


@pytest.mark.slow
def test_reflex_is_released_when_the_robot_did_not_fall():
    """빠르게 젖혀 목 반사가 켜졌지만(47°) 넘어지지 않고 바로 서면 반사를 풀고 목을 다시 시선에 맡긴다."""
    from sim.sil.falls import lift_run_sil
    r = lift_run_sil("pitch+", 200.0, "STAND", angle_deg=47.0)
    assert r["reflex"] and not r["fallen"] and not r["reflex_end"] and r["end"] == "HOLD" and not r["end_fallen_sim"]


@pytest.mark.slow
def test_shutdown_motion_no_longer_trips_the_monitor():
    """끄기 동작(눕기): IMU 발목 보정에 한도(params safety.shutdown_motion.feedback_max_deg)를 두어 감시가 목표를 버리는 일이 없다."""
    from sim.sil.falls import shutdown_run_sil
    r = shutdown_run_sil("lie")
    assert r["mon_blocked"] == 0 and r["act"] == "IDLE" and r["torque_on"] == 0 and r["off_pin"] and r["phone_n"] == 0.0 and not r["reflex"] and not r["fallen_event"]
    assert r["peak_n"] < 180.0
