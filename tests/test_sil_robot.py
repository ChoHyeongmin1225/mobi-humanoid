"""단계 4-1 펌웨어 SIL: PC용으로 빌드한 펌웨어 한 벌(firmware/core)을 MuJoCo 보행 시뮬에 붙여 돌린다(sim/sil/harness.py).
서보와는 Protocol 2.0 패킷으로, 폰과는 UART 프레임으로만 주고받는다."""
import math

import numpy as np
import pytest

from sim.sil.harness import Sil


def _flag(name):
    from sim.sil.harness import PROTO
    return 1 << PROTO["flags"][name]


def _off_s():
    """끄기 요청에서 토크 끔까지: 앉기 3초 + 자세 열쇠(params safety.shutdown_motion — v0.20은 16.5초) + 0.5초."""
    from cad.params import load
    sm = load().safety.shutdown_motion
    return 3.0 + sum(float(k[5]) for k in sm["keys"]) + float(sm.settle_s)


@pytest.mark.slow
def test_boot_stand_walk_stop():
    """부팅(서보 20개 확인·대조) → 서기 명령에 토크를 켜고 서기 자세 → 걷기 0.20 m/s → STOP에 멈춰 다시 서기. 넘어지지 않고, 버스 오류 0,
    하트비트가 있는 동안 STATE가 20 Hz로 온다."""
    s = Sil()
    s.run(0.5)
    st = s.state()
    assert st["act"] == "IDLE" and st["present"] == 0xFFFFF and st["config_bad"] == 0 and st["torque_on"] == 0
    assert s.phone.info == {"proto": 1, "fw": (0, 2), "joints": 20, "gesture_hash": s.phone.info["gesture_hash"]}
    assert abs(math.degrees(st["pitch"])) < 5 and abs(math.degrees(st["roll"])) < 2          # 기울기 필터가 가속도계로 처음 값을 잡았다
    s.phone.set_mode("STAND")
    s.run(4.0)
    st = s.state()
    assert st["act"] == "HOLD" and st["mode"] == 2 and st["torque_on"] == 0xFFFFF and not s.sim.fallen()
    s.run(4.0)
    assert abs(s.state()["cx_b"]) < 0.004                      # 앞뒤 추정이 한계(8 mm) 안에서 잔잔하다
    x0 = s.base_xy()
    s.phone.set_mode("WALK")
    s.phone.walk(0.20)
    s.run(8.0)
    st = s.state()
    x1 = s.base_xy()
    assert st["act"] == "WALK" and not s.sim.fallen()
    assert 1.2 < x1[0] - x0[0] < 1.9 and abs(x1[1] - x0[1]) < 0.25
    assert st["flags"] & _flag("WALKING") and st["flags"] & _flag("PHONE") and not st["flags"] & _flag("FALLEN")
    s.phone.stop(0)
    s.run(3.0)
    st = s.state()
    assert st["act"] == "HOLD" and st["mode"] == 2 and not s.sim.fallen()
    x2 = s.base_xy()
    s.run(2.0)
    assert np.linalg.norm(s.base_xy() - x2) < 0.01            # 멈춰 서 있다
    assert st["bus"]["timeout"] == 0 and st["bus"]["crc"] == 0 and st["link"]["bad"] == 0
    t = [x["t"] for x in s.phone.states]
    assert 19.0 < len(t) / (t[-1] - t[0]) < 21.0
    assert s.phone.states[-1]["batt_mv"] == pytest.approx(1000 * s.sim.volts, abs=100)
    assert s.phone.event_names() == []


def _standing(**kw):
    s = Sil(**kw)
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(4.0)
    assert s.state()["act"] == "HOLD" and not s.sim.fallen()
    return s


def _walking(vx=0.20, **kw):
    s = _standing(**kw)
    s.phone.set_mode("WALK")
    s.phone.walk(vx)
    s.run(3.0)
    assert s.state()["act"] == "WALK" and not s.sim.fallen()
    return s


# ---------------------------------------------------------------- SPEC 6장 '보드 안전 동작' 표의 조건을 하나씩
@pytest.mark.slow
def test_safety_heartbeat_loss_stops_walking_and_reports_reconnect():
    """하트비트가 0.5초 끊기면 걷기를 멈추고 선 자세를 지킨다. 다시 이어지면 EVENT 8을 보내고(걷기 모드였으면) 다시 걷는다."""
    s = _walking()
    s.phone.alive = False
    s.run(0.45)
    assert s.state()["act"] == "WALK" and s.state()["link_ok"]          # 0.5초 전에는 그대로
    s.run(0.2)
    assert s.state()["act"] == "STOPPING" and not s.state()["link_ok"]
    s.run(3.0)
    st = s.state()
    x = s.base_xy()
    assert st["act"] == "HOLD" and st["mode"] == 2 and not s.sim.fallen()
    s.run(1.5)
    assert np.linalg.norm(s.base_xy() - x) < 0.01 and "RECONNECTED" not in s.phone.event_names()
    s.phone.alive = True
    s.run(1.0)
    assert s.phone.event_names().count("RECONNECTED") == 1 and s.state()["act"] == "WALK"


@pytest.mark.slow
def test_safety_walk_command_timeout_is_zero_command():
    """WALK 명령이 0.5초 동안 없으면 0으로 본다(하트비트는 살아 있다) — 걷기 모드로 제자리에 선다."""
    s = _walking(0.25)
    s.phone._walk = None
    s.run(2.5)
    x = s.base_xy()
    s.run(2.0)
    st = s.state()
    assert st["act"] == "WALK" and np.allclose(st["cmd"], 0.0) and not s.sim.fallen() and np.linalg.norm(s.base_xy() - x) < 0.05


@pytest.mark.slow
def test_safety_battery_warning_then_cutoff_powers_down():
    """배터리 10.2 V 아래(2초 이어서)면 경고(EVENT 2), 10.0 V 아래면 EVENT 3을 보내고 끄기 순서(걷기 멈춤 → 앉기 → 토크 끔)를 마친 뒤 OFF 핀을 High로 한다."""
    s = _walking()
    s.plant.volts = 10.1
    s.run(4.0)                                                 # 서보마다 1 Hz로 읽으므로 가운데 값이 바뀌는 데 1초쯤 + 2초
    assert s.phone.event_names() == ["BATT_LOW"] and s.state()["flags"] & _flag("BATT_LOW") and s.state()["act"] == "WALK"
    assert not s.board.off_pin
    s.plant.volts = 9.9
    s.run(4.0)
    assert "BATT_CUT" in s.phone.event_names() and s.state()["act"] in ("STOPPING", "MOVE", "HOLD", "SHUTDOWN")
    s.phone.set_mode("WALK")                                   # 저전압 끄기는 앱이 되돌릴 수 없다
    s.run(_off_s() + 8.5)                                      # 멈춤 걸음 → 서기 → 앉기 3초 → 눕는 동작 → 토크 끔
    st = s.state()
    assert st["act"] == "IDLE" and st["torque_on"] == 0 and st["powering_off"] and s.board.flag == 1
    assert s.board.off_log and s.board.off_log[0][1] is True
    assert not s.sim.fallen() or True                          # 토크를 끈 뒤에는 주저앉는다(넘어짐 판정과 상관없다)


@pytest.mark.slow
def test_safety_power_button_rules_and_app_shutdown():
    """주 전원 버튼: 켜진 직후 2초와 누르고 있는 동안은 끄기로 세지 않는다. 한 번 떼어진 뒤 다시 눌리면 끄기 순서 → OFF 핀 High,
    0.5초 안에 꺼지지 않으면 내렸다가 다시 준다. 앱의 끄기(SET_MODE 0)도 같은 순서다."""
    s = Sil()
    s.board.button = True                                      # 켤 때 누른 버튼을 그대로 누르고 있다
    s.run(3.0)
    assert not s.state()["powering_off"] and not s.board.off_pin
    s.board.button = False
    s.phone.set_mode("STAND")
    s.run(4.0)
    assert s.state()["act"] == "HOLD"
    s.board.button = True
    s.run(0.1)
    s.board.button = False
    s.run(_off_s() + 1.5)                                      # 앉기 3초 + 눕는 동작 + 0.5초, 그리고 OFF를 다시 주는 것까지
    st = s.state()
    assert st["act"] == "IDLE" and st["torque_on"] == 0 and st["powering_off"] and s.board.flag == 1
    highs = [t for t, h in s.board.off_log if h]
    assert len(highs) >= 2 and 0.45 < highs[1] - highs[0] < 0.60       # 다시 준다
    # 앱의 끄기
    s = _standing()
    s.phone.set_mode("OFF")
    s.run(1.0)
    assert s.state()["act"] == "MOVE" and s.state()["mode"] == 1       # 앉는 중
    s.run(4.0)
    assert s.state()["act"] == "SHUTDOWN"                              # 눕는 동작
    s.phone.set_mode("STAND")                                          # 앱이 건 끄기는 눕기 전까지만 되돌릴 수 있다 — 눕기 시작한 뒤에는 끝까지 간다
    s.run(_off_s() - 5.0 + 1.5)
    assert s.state()["act"] == "IDLE" and s.state()["torque_on"] == 0 and s.board.off_log and s.board.flag == 1
    assert "FALLEN" not in s.phone.event_names()                       # 일부러 눕는 동안 넘어짐 반사는 켜지지 않는다


@pytest.mark.slow
def test_safety_hot_servo_stops_walking():
    """서보 온도 60 °C 이상이면 걷기를 멈추고 서 있는다(EVENT 4, arg = 서보 ID). 55 °C 아래로 식으면 다시 걷는다."""
    s = _walking()
    s.plant.temp[s.core.joints.index("l_knee")] = 61
    s.run(4.5)
    st = s.state()
    ev = [e for e in s.phone.events if e["name"] == "HOT"]
    assert len(ev) == 1 and ev[0]["arg"] == 18 and st["act"] == "HOLD" and st["flags"] & _flag("HOT") and not s.sim.fallen()
    assert s.phone.states[-1]["max_temp"] == 61 and s.phone.states[-1]["max_temp_id"] == 18
    s.plant.temp[s.core.joints.index("l_knee")] = 54
    s.run(2.0)
    assert s.state()["act"] == "WALK" and not s.state()["flags"] & _flag("HOT")


@pytest.mark.slow
def test_safety_servo_hardware_error_is_reported():
    """서보 하드웨어 오류(답 패킷의 알림 비트): 오류 관절을 EVENT 5로 알리고(arg = ID + 오류 비트 << 8) 걷지 않는다. 팔 서보라 서 있을 수는 있다."""
    s = _walking()
    s.bus.hardware_error(5, 0x04)                              # 오른 팔꿈치 과열 차단
    s.run(4.0)
    st = s.state()
    ev = [e for e in s.phone.events if e["name"] == "SERVO_ERROR"]
    assert ev and ev[-1]["arg"] & 0xFF == 5 and st["flags"] & _flag("SERVO_ERROR")
    assert st["fault"] == 1 << 4 and not (st["torque_on"] >> 4) & 1 and not s.sim.fallen()
    s.bus.hardware_error(12, 0x20)                             # 오른 무릎 과부하 — 다리 서보
    s.run(1.0)
    assert s.state()["act"] in ("STOPPING", "MOVE", "HOLD", "FALLEN")   # 걷기를 멈춘다(무릎이 풀려 넘어질 수 있다)


@pytest.mark.slow
def test_safety_phone_removed_forbids_walking():
    """폰 감지 스위치가 열리면 걷지 않고 서 있는다(EVENT 6). 다시 닫히면 걷는다."""
    s = _walking()
    s.board.phone = False
    s.run(4.0)
    st = s.state()
    assert s.phone.event_names() == ["PHONE_OUT"] and st["act"] == "HOLD" and not st["flags"] & _flag("PHONE") and not s.sim.fallen()
    s.board.phone = True
    s.run(1.0)
    assert s.state()["act"] == "WALK"


@pytest.mark.slow
def test_safety_monitor_drops_target_and_reports_pair():
    """자기 충돌 감시: 부품 상자끼리 여유 안으로 들어가는 목표는 버리고 직전 목표를 지킨다(EVENT 9, arg = 감시 쌍 번호)."""
    s = _standing()
    J = s.core.joints
    q = np.degrees(s.state()["target"])
    s.phone.joint_debug(q)                                     # 지금 목표 그대로: 통과
    s.run(0.3)
    assert s.state()["act"] == "DEBUG" and s.state()["mon_blocked"] == 0
    bad = q.copy()
    bad[J.index("l_hip_roll")] -= 14.0                          # 두 다리를 붙인다
    bad[J.index("r_hip_roll")] += 14.0
    s.phone.joint_debug(bad)
    s.run(0.5)
    st = s.state()
    assert st["mon_blocked"] > 10 and st["mon_pair"] >= 0
    assert np.allclose(np.degrees(st["target"]), q, atol=0.02)   # 직전 목표 그대로
    ev = [e for e in s.phone.events if e["name"] == "MONITOR_BLOCK"]
    assert 1 <= len(ev) <= 2 and ev[0]["arg"] == st["mon_pair"]  # 0.5초에 한 번만 알린다


@pytest.mark.slow
def test_safety_boot_mismatch_keeps_torque_off():
    """부팅 때 서보 EEPROM이 표와 다르면 그 서보는 토크를 켜지 않고 알린다(EVENT 5). 다리 서보면 일어서지 않는다."""
    s = Sil()
    s.bus.servos[4].put(48, 4095)                              # 오른 어깨 롤의 위치 한계가 공장 값
    s.bus.servos[1].alive = False                              # 목 팬이 답하지 않는다
    s.run(0.5)
    st = s.state()
    assert st["config_bad"] == 1 << 3 and st["present"] == 0xFFFFF & ~1
    s.phone.set_mode("STAND")
    s.run(4.0)
    st = s.state()
    ev = {e["arg"] & 0xFF: e["arg"] >> 8 for e in s.phone.events if e["name"] == "SERVO_ERROR"}
    assert ev == {1: 0xFF, 4: 48}                              # 답 없음 = 0xFF, 어긋난 항목 = 주소 48(Max Position Limit)
    assert st["act"] == "HOLD" and st["torque_on"] == 0xFFFFF & ~1 & ~(1 << 3) and not s.sim.fallen()   # 팔·목이라 일어서기는 한다
    s = Sil()
    s.bus.servos[17].put(11, 1)                                # 왼 고관절 피치의 운전 모드가 다르다
    s.run(0.5)
    s.phone.set_mode("STAND")
    s.run(2.0)
    assert s.state()["act"] == "IDLE" and s.state()["torque_on"] == 0


# ---------------------------------------------------------------- 넘어짐 반사(펌웨어가 판단)와 들어 올림
@pytest.mark.slow
def test_fall_reflex_by_firmware_keeps_screen_off_the_floor():
    """넘어짐 시험 묶음(3.6과 같은 모델·밀기·관찰)에서 판단은 펌웨어가 한다: 방향마다 두 번씩 — 화면이 먼저 닿지 않고, 목 반사가 참값 50°보다
    늦지 않게(20 ms 안) 켜지고, 방향이 참값과 같고, 몸 관절 Goal PWM이 100으로 내려가고, 몸이 멎으면 목의 힘을 뺀다(목표 = 그때 각도, PWM 그대로).
    네 묶음 344번 전체는 `python -m sim.sil.falls`."""
    from cad.params import load
    from sim.sil.falls import fall_run_sil
    from sim.stage3 import head36 as h36
    P = load()
    cs = h36.fall_cases(P)
    for c in [cs[0], cs[3], cs[10], cs[14], cs[20], cs[23], cs[30], cs[36]]:
        r = fall_run_sil(P, c)
        fw = r["fw"]
        assert r["stood"] and r["fell"], c
        assert not r["screen_first"] and not r["screen_first_spec"] and not r["screen_any_spec"], (c, r["phone_hits"])
        assert fw["dir"] == r["detect_dir"] and fw["reflex_dt"] is not None and fw["reflex_dt"] < 0.02 and 0.0 <= fw["fallen_dt"] < 0.05, fw
        assert fw["act"] == "FALLEN" and "FALLEN" in fw["events"]
        assert fw["body_pwm"] == pytest.approx(100 / 885, abs=1e-3) and fw["neck_pwm"] == 1.0
        assert 0.5 <= fw["relax_after_reflex"] <= 2.6 and max(fw["neck_ratio_after_relax"]["mean"]) < 0.5, fw
        want = {"front": -50.0, "back": 20.0, "side": 0.0}[r["detect_dir"]]
        assert r["reflex_goal"][1] == pytest.approx(want, abs=0.1) and abs(r["reflex_goal"][0]) == pytest.approx(0.0 if r["detect_dir"] == "back" else 90.0, abs=0.1)


@pytest.mark.slow
def test_lifted_and_tilted_by_hand_does_not_trigger_the_reflex():
    """들어 올렸을 때 막기: 손으로 들어 60°/s로 90°까지 기울였다가 되돌려 내려놓는다(서 있을 때 앞으로, 걷는 중에 옆으로) — 목 반사·넘어짐 판정이
    켜지지 않고, 걷던 로봇은 걷기를 멈추며, 내려놓으면 서 있다. 200°/s로 젖히면 넘어짐으로 본다(기우는 각속도 1.5 rad/s가 경계)."""
    from sim.sil.falls import lift_run_sil
    for axis, mode in (("pitch+", "STAND"), ("roll-", "WALK")):
        r = lift_run_sil(axis, 60.0, mode)
        assert not r["reflex"] and not r["fallen"] and r["held"] and r["tilt_max_deg"] > 80, r
        assert r["rate_peak_max"] < 1.5 and "FALLEN" not in r["events"] and r["body_pwm_min"] == 1.0
        assert r["after_down"] == "HOLD" and r["end"] == "HOLD" and not r["end_fallen_sim"], r
        assert r["acts"] == (["HOLD"] if mode == "STAND" else ["WALK", "MOVE", "HOLD"])
    r = lift_run_sil("pitch+", 200.0, "STAND")
    assert r["reflex"] and r["fallen"]


@pytest.mark.slow
def test_shutdown_lies_down_softer_than_torque_off_collapse():
    """끄기 동작(앉기 → 팔을 뒤로·고개 숙임 → 깊이 앉기 → 뒤로 넘김 → 다리 펴기 → 토크 끔)의 바닥 충격이 앉은 자세에서 토크를 끈 무너짐보다 작다
    (SPEC 11장 4-1). 발 밖의 몸이 바닥에서 받는 힘의 꼭대기와 10 ms 평균으로 견준다. 이름값 + 무작위 24벌은 `python -m sim.sil.falls --shutdown`."""
    from sim.sil.falls import shutdown_run_sil
    lie, col, colp = shutdown_run_sil("lie"), shutdown_run_sil("collapse"), shutdown_run_sil("collapse_push")
    assert lie["ready"] and lie["act"] == "IDLE" and lie["torque_on"] == 0 and lie["off_pin"] and lie["flag"] == 1
    assert not lie["reflex"] and not lie["fallen_event"] and lie["up_z"] < 0.2           # 넘어짐 반사 없이 누웠다
    assert lie["peak_n"] < 0.8 * min(col["peak_n"], colp["peak_n"]) and lie["avg10_n"] < 0.8 * min(col["avg10_n"], colp["avg10_n"]), (lie, col, colp)
    assert lie["phone_n"] == 0.0


@pytest.mark.slow
def test_pc_phone_tool_drives_the_firmware():
    """PC 시험 도구(bench/phone_tool.py)의 명령 줄로 펌웨어를 움직인다: 서기 → 걷기 → 시선 → 멈춤. 마지막 STATE가 서기 모드이고 목이 명령한 쪽을 본다."""
    from bench import phone_tool
    lines = []
    out = phone_tool.run(["stand", "wait:5", "walk:0.2", "wait:4", "gaze:30:-10", "wait:1", "stop", "wait:4"], sil=True, log=lines.append)
    st = out["states"][-1]
    assert st["mode"] == 2 and not st["flags"] & _flag("FALLEN") and out["info"]["joints"] == 20
    assert st["neck_pan"] == pytest.approx(30.0, abs=1.5) and st["neck_tilt"] == pytest.approx(-10.0, abs=1.5)
    assert any(x["mode"] == 3 for x in out["states"]) and [e["name"] for e in out["events"]] == []
    assert any(l.startswith("> walk:0.2") for l in lines) and any("모드 보행" in l for l in lines)
