"""v2 단계 F 상태 기계 + 묶음 시험: 펌웨어 코어 전체(software/firmware/v2/core — C++)를 가짜 서보 버스 · CPU 물리 · 가짜 폰에 붙여 돌린다
(sim/v2/fw/harness.py — 시간은 모두 흉내 낸 시간: 버스 바이트 · 서보 답 지연 · 정책 계산 시간 config.yaml sim.policy_ms).
끄기 · 서기 · 걷기 · 앉기, 살아 있음 끊김, 밀림 · 넘어짐, 배터리, 서보 오류, 시선, 지연을 본다. CPU만 쓴다."""
import math

import numpy as np
import pytest

from sim.v2.fw import gen
from sim.v2.fw.harness import Sil, note
from sim.v2.fw.phone import FLAGS, MODES

def _cfg():
    import yaml
    return yaml.safe_load(gen.CONFIG.read_text(encoding="utf-8"))


def standing(seconds: float = 1.0, **kw) -> Sil:
    """켜서(붙든 채) 자이로 영점 → STAND → 정책이 맡으면 손을 놓고 seconds 동안 선다."""
    s = Sil(**kw)
    s.run(1.2)
    s.phone.set_mode("STAND")
    assert s.run_until(lambda s: s.dev()["act"] == "POLICY", 8.0), s.dev()["act"]
    s.release()
    s.run(seconds)
    return s


def walking(seconds: float = 2.0, vx: float = 0.2, **kw) -> Sil:
    s = standing(**kw)
    s.phone.set_mode("WALK")
    s.phone.walk(vx)
    s.run(seconds)
    return s


class Track:
    """주기마다 물리의 참값을 적는다: 가장 크게 기운 각, 몸통 앞 속도, 모드."""

    def __init__(self, s: Sil):
        self.tilt, self.vx, self.modes, self.t = 0.0, [], [], []
        s.on_cycle = self

    def __call__(self, s):
        self.tilt = max(self.tilt, s.tilt_deg())
        self.vx.append(s.body_vel()[0])
        self.modes.append(s.dev()["mode"])
        self.t.append(s.t)


# ------------------------------------------------------------ 생성 헤더

def test_config_header_is_current(tmp_path):
    """gen/config_data.h는 config.yaml에서 다시 만든 것과 글자 하나까지 같다 — yaml을 고치면 `python -m sim.v2.fw.gen`."""
    p = gen.render_config(tmp_path / "config_data.h")
    assert p.read_bytes() == gen.CONFIG_OUT.read_bytes(), "software/firmware/v2/gen/config_data.h가 낡았다 — python -m sim.v2.fw.gen"
    assert gen.render_config(tmp_path / "again.h").read_bytes() == p.read_bytes()
    txt = p.read_text(encoding="utf-8")
    Y = _cfg()
    assert f"#define CFG_CYCLE_US {1000000 // Y['cycle_hz']}u" in txt
    assert "#define CFG_LEG_P 5" in txt and "#define CFG_MOVE_P 16" in txt


# ------------------------------------------------------------ 켜기 · 서기 · 걷기

def test_boot_off_no_torque_gyro_zero_and_state_rate():
    """켜면: 모드 OFF, 힘 없음(물리의 kp 0), 자이로 영점이 잡히고, 폰과 이어지면 INFO, STATE는 25 Hz, store의 '정상 종료'는 0으로."""
    s = Sil()
    s.run(1.5)
    d = s.dev()
    Y = _cfg()
    assert d["act"] == "OFF" and d["mode"] == "OFF" and d["torque_on"] == 0
    assert np.all(s.kp() == 0.0)
    assert d["gyro_ok"] and d["zero_last"] == 0 and d["imu_have"] & 1
    assert d["present"] == (1 << 20) - 1 and d["missing"] == 0
    assert s.phone.info is not None and s.phone.info["joints"] == 20
    t0 = s.t
    s.run(2.0)
    st = s.phone.states_since(t0)
    hz = Y["cycle_hz"] / Y["state_div"]
    assert abs(len(st) - 2.0 * hz) <= 1, len(st)
    assert all(x["mode"] == MODES["OFF"] for x in st)
    assert abs(st[-1]["batt_mv"] - 7400) <= 50
    assert s.store is not None and len(s.store) == 27 and s.store[26] == 0 and bytes(s.store[:2]) == b"IM"
    assert s.events() == []
    print(f"\n  STATE {len(st) / 2.0:.1f} Hz, 서보 20개, 자이로 영점 {d['zero_last']}(0 = 됨)")


def test_stand_held_then_released_stands():
    """붙든 채 STAND → 다리 P 16으로 서기 자세까지 → P 5로 내리고 정책이 맡는다 → 손을 놓아도 5초 동안 기울기 5° 안."""
    s = Sil()
    s.run(1.2)
    s.phone.set_mode("STAND")
    seen = set()
    s.on_cycle = lambda s: seen.add((s.dev()["act"], s.dev()["leg_p"]))
    assert s.run_until(lambda s: s.dev()["act"] == "POLICY", 8.0)
    assert ("RISE", 16) in seen and ("SETTLE", 16) in seen
    d = s.dev()
    assert d["leg_p"] == 5 and d["torque_on"] == (1 << 20) - 1 and d["mode"] == "STAND"
    legs = [s.spec["joints"].index(j) for j in s.spec["action_joints"]]
    arms = [s.spec["joints"].index(j) for j in s.spec["gesture_joints"]]
    assert np.allclose(s.kp()[legs], 5 * 0.2001) and np.allclose(s.kp()[arms], 16 * 0.2001)
    s.release()
    tr = Track(s)
    s.run(5.0)
    d = s.dev()
    print(f"\n  손을 놓은 뒤 5초: 가장 크게 기운 각 {tr.tilt:.2f}°, 모드 {d['mode']}, 정책 {d['n_policy']}번")
    note(stand_tilt_deg=tr.tilt)
    assert tr.tilt < 5.0 and d["act"] == "POLICY" and set(tr.modes) == {"STAND"}
    assert np.all(d["cmd_used"] == 0.0)


def test_walk_with_gaze_and_latency():
    """WALK 0.2 m/s 8초(넘어지지 않고 0.14~0.24 m/s), 그동안 GAZE로 목을 ±30°. 정책의 몸짓 8칸 = 팔 · 목에 준 목표 그대로.
    지연: 주기마다 서보 읽기 시작 → 목표 쓰기 끝 < 15 ms(정책 계산 8 ms 포함), 20 ms를 넘은 주기 없음."""
    s = standing(1.0)
    s.phone.set_mode("WALK")
    s.phone.walk(0.2)
    J = s.spec["joints"]
    pan = J.index("neck_pan")
    ges = [J.index(j) for j in s.spec["gesture_joints"]]
    default = np.array(s.spec["default_pose"])
    tr = Track(s)
    pans, slot_err = [], []
    c0 = len(s.cycles)

    def on(s):
        tr(s)
        d = s.dev()
        pans.append(math.degrees(d["q"][pan]))
        if d["act"] == "POLICY":
            slot_err.append(np.abs(s.obs()[-8:] + default[ges] - d["target"][ges]).max())
    s.on_cycle = on
    for k in range(8):
        s.phone.gaze(30.0 if k % 2 == 0 else -30.0, 0.0)
        s.run(1.0)
    d = s.dev()
    vx = float(np.mean(tr.vx[100:]))
    L = s.latency()
    rows = [c for c in s.cycles[c0:] if c[5]]
    lat = np.array([(c[4] - c[3]) & 0xFFFFFFFF for c in rows], float) / 1e3
    gap = np.diff(np.array([c[2] for c in s.cycles[c0:]], float)) / 1e3
    print(f"\n  걷기 8초(코어 전체 + 버스 + CPU 물리): 앞 속도 {vx:.3f} m/s, 가장 크게 기운 각 {tr.tilt:.1f}°, 목 팬 {min(pans):.1f}~{max(pans):.1f}°")
    print(f"  읽기 시작 → 쓰기 끝: 평균 {lat.mean():.2f} ms · 최대 {lat.max():.2f} ms(정책 {s.policy_s * 1e3:.0f} ms 포함), 주기 간격 {gap.min():.2f}~{gap.max():.2f} ms, "
          f"20 ms 넘은 주기 {d['overruns']}, 몸짓 칸 오차 {max(slot_err):.1e}")
    note(walk_vx=vx, walk_tilt_deg=tr.tilt, walk_pan_deg=[round(min(pans), 1), round(max(pans), 1)], lat_mean_ms=lat.mean(), lat_max_ms=lat.max(),
         gap_max_ms=gap.max(), overruns=d["overruns"], policy_ms=s.policy_s * 1e3)
    assert d["act"] == "POLICY" and d["mode"] == "WALK" and d["flags"] & FLAGS["WALKING"]
    assert 0.14 < vx < 0.24, vx
    assert tr.tilt < 20.0
    assert max(pans) > 28.0 and min(pans) < -28.0
    assert max(slot_err) < 1e-6
    assert lat.max() < 15.0 and d["overruns"] == 0 and gap.max() <= 20.0 + 1e-3
    assert len(L["lat_ms"]) > 0


def test_heartbeat_loss_stops_walking():
    """걷는 중 살아 있음이 끊기면(WALK 명령은 계속 와도) 1초 안에 속도 명령 0 · 모드 STAND. 다시 이어지면 RECONNECTED, 스스로 걷지는 않는다."""
    s = walking(2.0)
    assert s.dev()["mode"] == "WALK"
    s.phone.alive = False
    t0 = s.t
    assert s.run_until(lambda s: s.dev()["mode"] == "STAND" and np.all(s.dev()["cmd_used"] == 0.0), 1.0)
    dt = s.t - t0
    s.run(2.0)
    d = s.dev()
    assert d["act"] == "POLICY" and d["mode"] == "STAND" and not d["link_ok"]
    s.phone.alive = True
    s.run(1.0)
    print(f"\n  살아 있음 끊김 → 서기까지 {dt:.2f} s")
    note(heartbeat_stand_s=dt)
    assert "RECONNECTED" in s.events() and s.dev()["mode"] == "STAND"


def test_walk_timeout_and_stop():
    """WALK 명령이 끊기면(0.5초) 속도 0(모드는 WALK 그대로), STOP이면 서기. GESTURE는 받지 않음으로 답하고, JOINT_DEBUG는 무시한다."""
    s = walking(2.0)
    s.phone.walk(None)
    s.run(0.8)
    d = s.dev()
    assert d["mode"] == "WALK" and np.all(d["cmd_used"] == 0.0)
    s.phone.stop(0)
    s.phone.gesture("wave")
    s.phone.joint_debug([10.0] * 20)
    s.run(0.5)
    d = s.dev()
    assert d["mode"] == "STAND" and d["act"] == "POLICY"
    assert s.phone.gesture_results()[-1][2] == "refused"


def test_push_while_walking_no_false_fall():
    """걷는 중 옆으로 0.3 m/s 밀어도 넘어지지 않고 FALLEN도 없다."""
    s = walking(2.0)
    tr = Track(s)
    s.push(0.3)
    s.run(3.0)
    d = s.dev()
    print(f"\n  0.3 m/s 밀림: 가장 크게 기운 각 {tr.tilt:.1f}°")
    note(push03_tilt_deg=tr.tilt, push03_fallen="FALLEN" in s.events())
    assert d["act"] == "POLICY" and "FALLEN" not in s.events() and not d["flags"] & FLAGS["FALLEN"]
    assert tr.tilt < 30.0


@pytest.mark.parametrize("dv", [(0.0, 1.2), (1.2, 0.0)])
def test_hard_push_falls_and_torque_off(dv):
    """세게 밀면(1.2 m/s) 넘어짐: 모든 서보 힘을 빼고 FALLEN(사건 + 표시), 모드 OFF. 끄기를 받으면 풀린다."""
    s = walking(2.0)
    s.push(dv)
    t0 = s.t
    assert s.run_until(lambda s: s.dev()["act"] == "FALLEN", 3.0)
    t_fall = s.t - t0
    s.run(1.0)
    d = s.dev()
    ev = [e for e in s.event_list() if e[1] == "FALLEN"]
    print(f"\n  {dv} m/s 밀림 → {t_fall:.2f} s 뒤 넘어짐 판정, 방향 {d['fall_dir']}, 물리 기울기 {s.tilt_deg():.0f}°")
    note(**{f"hard_push_{'side' if dv[1] else 'front'}_s": t_fall})
    assert d["torque_on"] == 0 and np.all(s.kp() == 0.0) and d["mode"] == "OFF" and d["flags"] & FLAGS["FALLEN"]
    assert len(ev) == 1 and ev[0][2] in (0, 1, 2)
    assert s.phone.states[-1]["flags"] & FLAGS["FALLEN"] and s.phone.states[-1]["mode"] == MODES["OFF"]
    s.phone.set_mode("STAND")                                   # 넘어진 뒤 STAND는 받지 않는다
    s.run(0.5)
    assert s.dev()["act"] == "FALLEN"
    s.phone.set_mode("OFF")
    s.run(0.5)
    d = s.dev()
    assert d["act"] == "OFF" and not d["flags"] & FLAGS["FALLEN"]


# ------------------------------------------------------------ 배터리 · 서보

def test_low_battery_refuses_walking():
    """6.3 V(걷기 한계 6.4 아래 · 알림 6.8 아래): 2초 뒤 BATT_LOW(한 번) + 걷기를 멈추고 서기, 다시 WALK를 보내도 서기."""
    s = walking(2.0)
    s.pb.volts = 6.3
    s.run(4.0)
    d = s.dev()
    assert s.events().count("BATT_LOW") == 1 and d["batt_low"] and d["batt_nowalk"] and d["flags"] & FLAGS["BATT_LOW"]
    assert d["mode"] == "STAND" and d["act"] == "POLICY" and np.all(d["cmd_used"] == 0.0)
    s.phone.set_mode("WALK")
    s.run(1.0)
    d = s.dev()
    assert d["mode"] == "STAND" and np.all(d["cmd_used"] == 0.0)
    assert s.events().count("BATT_LOW") == 1 and "FALLEN" not in s.events()


def test_cut_battery_sits_then_torque_off():
    """5.9 V(끄기 6.0 아래): BATT_CUT → 앉고 → 힘을 뺀다. 다시 STAND는 받지 않는다."""
    s = standing(1.0)
    s.pb.volts = 5.9
    tr = Track(s)
    s.run(9.0)
    d = s.dev()
    print(f"\n  5.9 V: 사건 {s.events()}, 모드 차례 {list(dict.fromkeys(tr.modes))}")
    assert "BATT_CUT" in s.events() and d["shutdown"]
    assert "SIT" in tr.modes and d["act"] == "OFF" and d["torque_on"] == 0
    assert "FALLEN" not in s.events()
    s.phone.set_mode("STAND")
    s.run(0.5)
    assert s.dev()["act"] == "OFF" and s.dev()["torque_on"] == 0


def test_servo_missing_at_boot_refuses_stand():
    """켤 때 답하지 않는 서보(18 = 왼무릎): SERVO_ERROR(arg = ID + 0xFF00), 표시, STAND는 받지 않는다(힘 없음)."""
    s = Sil(offline=[18])
    s.run(1.5)
    d = s.dev()
    assert d["missing"] != 0 and d["flags"] & FLAGS["SERVO_ERROR"]
    ev = s.event_list()
    assert ev and ev[0][1] == "SERVO_ERROR" and ev[0][2] == 18 | 0xFF00
    s.phone.set_mode("STAND")
    s.run(1.0)
    d = s.dev()
    assert d["act"] == "OFF" and d["torque_on"] == 0 and d["want"] == "OFF"
    assert s.events().count("SERVO_ERROR") == 2


def test_servo_silent_while_walking_torque_off():
    """걷는 중 서보 하나(12 = 오른무릎)가 답을 끊으면 10주기 뒤 모든 서보 힘을 빼고 SERVO_ERROR."""
    s = walking(2.0)
    s.bus.offline.add(12)
    t0 = s.t
    assert s.run_until(lambda s: s.dev()["act"] == "OFF", 1.0)
    dt = s.t - t0
    s.run(0.5)
    d = s.dev()
    print(f"\n  서보 12 끊김 → {dt * 1e3:.0f} ms 뒤 힘 빼기")
    note(servo_silent_off_ms=dt * 1e3)
    assert d["torque_on"] == 0 and d["lost"] != 0 and d["flags"] & FLAGS["SERVO_ERROR"]
    assert "SERVO_ERROR" in s.events() and 0.15 < dt < 0.3


# ------------------------------------------------------------ 앉기 · 끄기

def test_sit_holds_then_off_from_sit():
    """서 있다가 SIT: 앉은 자세로 옮겨(3초) 3초 버틴다(넘어지지 않음). 그다음 OFF: 힘을 빼면 어떻게 되는지 적는다.
    store의 '정상 종료'가 1이 되고, 다음에 켤 때 읽힌다. 앉은 데서 다시 STAND로 일어선다(다른 실행)."""
    s = standing(1.0)
    s.phone.set_mode("SIT")
    tr = Track(s)
    s.run(3.0)
    assert s.dev()["act"] == "SIT" and s.dev()["leg_p"] == 16
    t_hold = len(tr.t)
    s.run(3.0)
    d = s.dev()
    hold_pitch = math.degrees(d["pitch"])
    z_sit = s.pos()[2]
    assert d["act"] == "SIT" and d["mode"] == "SIT" and "FALLEN" not in s.events()
    assert max(tr.modes[t_hold:]) == "SIT" and tr.tilt < 30.0
    sit_tilt = tr.tilt
    # 끄기
    peak, log = [0.0], []
    s.on_cycle = lambda s: (peak.__setitem__(0, max(peak[0], s.tilt_deg())), log.append((s.t, s.dev()["pitch"], s.pos()[2])))
    s.phone.set_mode("OFF")
    s.run(3.0)
    d = s.dev()
    pitch = math.degrees(d["pitch"])
    way = "뒤로" if pitch < -30 else ("앞으로" if pitch > 30 else ("옆으로" if abs(math.degrees(d["roll"])) > 30 else "앉은 채"))
    print(f"\n  앉기: 가장 크게 기운 각 {sit_tilt:.1f}°(앉은 자세의 몸통 피치 {hold_pitch:+.1f}° — 앞 +), 몸통 높이 {z_sit * 1e3:.0f} mm")
    print(f"  힘을 빼면: {way} — 몸통 피치 {pitch:.0f}° · 롤 {math.degrees(d['roll']):.0f}°, 가장 크게 기운 각 {peak[0]:.0f}°, 몸통 높이 {s.pos()[2] * 1e3:.0f} mm")
    note(sit_tilt_deg=sit_tilt, sit_pitch_deg=hold_pitch, sit_height_mm=z_sit * 1e3, off_from_sit=way, off_height_mm=s.pos()[2] * 1e3)
    assert d["act"] == "OFF" and d["torque_on"] == 0 and "FALLEN" not in s.events()
    assert s.store[26] == 1
    s2 = Sil(store=bytes(s.store))
    s2.run(0.1)
    assert s2.dev()["last_clean"] and s2.store[26] == 0


def test_rise_from_sit():
    """앉은 데서 STAND: 다시 일어서 정책이 맡고 넘어지지 않는다."""
    s = standing(1.0)
    s.phone.set_mode("SIT")
    s.run(4.0)
    assert s.dev()["act"] == "SIT"
    s.phone.set_mode("STAND")
    tr = Track(s)
    assert s.run_until(lambda s: s.dev()["act"] == "POLICY", 5.0)
    s.run(2.0)
    assert s.dev()["act"] == "POLICY" and s.dev()["mode"] == "STAND" and tr.tilt < 30.0


def test_tilt_zero_is_stored_and_reloaded():
    """개발 빌드의 기울기 영점: 붙든 채 잡고 store(0~25)에 남긴다 → 다음에 켤 때 되살린다(자이로 영점은 켤 때마다)."""
    s = Sil()
    s.run(1.5)
    s.zero_tilt()
    s.run(1.5)
    d = s.dev()
    assert d["zero_last"] == 0 and d["imu_have"] == 3 and s.store[3] == 3
    s2 = Sil(store=bytes(s.store))
    s2.run(0.1)
    assert s2.dev()["imu_have"] & 2 and not s2.dev()["last_clean"]


def test_gyro_zero_retries_while_moving():
    """붙들지 않고 켜면 힘 없는 몸이 주저앉는다 — 그동안은 자이로 영점을 받지 않고(움직임) 다시 모은다(그 전의 STAND는 기다린다).
    누운 몸은 팔다리가 천천히 미끄러져 멎지 않는다 — 사람이 들어 가만히 붙들면 그때 잡는다. 기울어 있으니 STAND는 받지 않는다(FALLEN)."""
    s = Sil(hold=False)
    seen = []
    s.on_cycle = lambda s: seen.append(s.dev()["zero_last"])
    s.phone.set_mode("STAND")
    s.run(2.1)
    assert s.dev()["act"] == "OFF" and not s.dev()["gyro_ok"] and 2 in seen
    t0 = s.t
    s.hold()
    assert s.run_until(lambda s: s.dev()["gyro_ok"], 2.5)
    print(f"\n  주저앉는 동안 영점 결과 {sorted(set(seen))}(2 = 움직임), 붙든 뒤 {s.t - t0:.1f} s에 잡음")
    note(gyro_zero_after_hold_s=s.t - t0)
    s.run(0.5)
    d = s.dev()
    assert d["zero_last"] == 0 and d["act"] == "OFF" and d["torque_on"] == 0 and "FALLEN" in s.events()


def test_hot_servo_stops_walking_until_cool():
    """서보 하나(12)가 60 °C: HOT(arg = 12) + 표시, 걷기를 멈추고 서기. 55 °C 아래로 식으면 다시 WALK를 받는다."""
    s = walking(2.0)
    s.bus.providers["temperature"] = lambda i: 61 if i == 12 else 35
    s.run(3.0)                                                  # 전압 · 온도는 서보마다 2초에 한 번
    d = s.dev()
    ev = [e for e in s.event_list() if e[1] == "HOT"]
    assert len(ev) == 1 and ev[0][2] == 12 and d["hot"] and d["flags"] & FLAGS["HOT"]
    assert d["mode"] == "STAND" and np.all(d["cmd_used"] == 0.0)
    assert s.phone.states[-1]["max_temp"] == 61 and s.phone.states[-1]["max_temp_id"] == 12
    s.bus.providers["temperature"] = lambda i: 50
    s.run(3.0)
    assert not s.dev()["hot"]
    s.phone.set_mode("WALK")
    s.run(1.0)
    assert s.dev()["mode"] == "WALK"


def test_off_while_walking_sits_first():
    """걷는 중 OFF: 정책이 명령 0으로 멈춰 선 뒤(motion.stop_s) 앉고(SIT) 힘을 뺀다 — 넘어짐 판정 없이, store에 정상 종료.
    걸음 박자를 바꿔 몇 번(걸음 도중에 바로 앉으면 넘어졌다)."""
    for wt in (2.0, 2.13, 2.27, 2.41):
        s = walking(wt)
        tr = Track(s)
        s.phone.set_mode("OFF")
        s.run(6.0)
        d = s.dev()
        assert list(dict.fromkeys(tr.modes)) == ["STAND", "SIT", "OFF"], tr.modes
        assert d["torque_on"] == 0 and "FALLEN" not in s.events() and s.store[26] == 1


def test_core_builds_without_dev_flag(tmp_path):
    """보드 빌드처럼 FW_DEV 없이도 코어가 경고 없이 넘어간다(C++11 · 예외 없음)."""
    import subprocess
    from sim.v2.fw import build
    src = [str(build.CORE / f) for f in ("robot.cpp", "servo.cpp", "scs.cpp", "imu.cpp", "policy.cpp", "proto.cpp")]
    flags = [f for f in build.FLAGS if f not in ("-DFW_DEV", "-shared", "-fPIC")]
    r = subprocess.run(["g++", *flags, "-c", *src], cwd=tmp_path, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-3000:]


# ------------------------------------------------------------ 서보 전원이 늦게 · 다시 들어올 때(스스로 정한 것 197)

def _search_cycles(s, i0=0):
    """다시 찾기가 도는 동안(힘 없음 · 빠진 서보 있음)의 주기 길이(ms)."""
    return np.array([c[7] for c in s.cycles[i0:] if c[6] in (0, 6)], float) / 1e3


def test_servo_power_late_then_stand_and_walk():
    """보드만 먼저 켜진 채(USB-C) 서보 전원이 3초 뒤에 들어온다: 그동안은 OFF · SERVO_ERROR이고 STAND는 받지 않는다(힘 없음),
    전원이 들어오면 1초 남짓 안에 20개를 다시 찾고(설정을 다시 쓰고 자이로 영점을 다시 잡는다) STAND → 서기 → WALK로 걷는다.
    다시 찾기는 스스로 힘을 넣지 않는다. 찾는 동안의 주기는 20 ms 안."""
    s = Sil(unpowered="all")
    s.run(2.0)
    d = s.dev()
    assert d["act"] == "OFF" and d["present"] == 0 and d["missing"] == (1 << 20) - 1 and d["flags"] & FLAGS["SERVO_ERROR"]
    assert d["gyro_ok"] and s.events()[0] == "SERVO_ERROR"
    s.phone.set_mode("STAND")                                  # 서보가 없으니 받지 않는다
    s.run(1.0)
    d = s.dev()
    assert d["act"] == "OFF" and d["want"] == "OFF" and d["torque_on"] == 0
    s.power(True)
    t0 = s.t
    assert s.run_until(lambda s: s.dev()["missing"] == 0, 1.0)
    t_found = s.t - t0
    d = s.dev()
    assert d["present"] == (1 << 20) - 1 and not d["flags"] & FLAGS["SERVO_ERROR"] and d["torque_on"] == 0 and not d["gyro_ok"]
    assert all(s.bus.servos[i].get("kp_ram") == (5 if i >= 9 else 16) for i in s.pb.T.ids)   # 다리 P 5 · 팔과 목 16을 다시 썼다
    assert s.run_until(lambda s: s.dev()["gyro_ok"], 2.0)
    t_ready = s.t - t0
    s.run(1.0)
    d = s.dev()
    assert d["act"] == "OFF" and d["torque_on"] == 0 and np.all(s.kp() == 0.0)   # 스스로 힘을 넣지 않는다
    worst = _search_cycles(s).max()
    s.phone.set_mode("STAND")
    assert s.run_until(lambda s: s.dev()["act"] == "POLICY", 6.0)
    s.release()
    s.run(1.0)
    s.phone.set_mode("WALK")
    s.phone.walk(0.2)
    x0 = s.pos()[0]
    s.run(4.0)
    d = s.dev()
    vx = (s.pos()[0] - x0) / 4.0
    print(f"\n  서보 전원 3초 뒤: {t_found * 1e3:.0f} ms 뒤 20개 다시 찾음, {t_ready:.2f} s 뒤 서기를 받을 수 있음(자이로 영점 포함), "
          f"찾는 동안 가장 긴 주기 {worst:.2f} ms, 걷기 {vx:.3f} m/s")
    note(late_found_ms=t_found * 1e3, late_ready_s=t_ready, late_search_cycle_ms=worst, late_walk_vx=vx)
    assert t_found < 0.3 and t_ready < 1.5 and worst < 15.0 and d["overruns"] == 0
    assert d["mode"] == "WALK" and 0.12 < vx < 0.26


def test_servo_power_lost_while_walking_comes_back():
    """걷는 중 서보 전원이 끊긴다: 예전처럼 힘을 빼고 OFF(SERVO_ERROR). 답 없는 서보를 '없음'으로 돌려 주기가 다시 가벼워지고 배터리 값은 지운다.
    로봇을 들어 붙든 채 전원을 다시 넣으면 다시 찾아 서기를 받는다(보드를 다시 켜지 않고)."""
    s = walking(2.0)
    s.power(False)
    t0 = s.t
    assert s.run_until(lambda s: s.dev()["act"] == "OFF", 1.0)
    t_off = s.t - t0
    s.run(0.5)
    d = s.dev()
    assert d["torque_on"] == 0 and d["lost"] == (1 << 20) - 1 and d["missing"] == (1 << 20) - 1 and d["present"] == 0
    assert d["flags"] & FLAGS["SERVO_ERROR"] and d["battery_v"] == 0.0 and "SERVO_ERROR" in s.events()
    i0 = len(s.cycles)
    s.run(1.0)
    s.pick_up()
    s.run(1.0)
    worst_off = _search_cycles(s, i0).max()
    s.power(True)
    t1 = s.t
    assert s.run_until(lambda s: s.dev()["missing"] == 0 and s.dev()["gyro_ok"], 2.0)
    t_ready = s.t - t1
    d = s.dev()
    assert d["lost"] == 0 and not d["flags"] & FLAGS["SERVO_ERROR"] and d["act"] == "OFF" and d["torque_on"] == 0
    s.phone.set_mode("STAND")
    assert s.run_until(lambda s: s.dev()["act"] == "POLICY", 6.0)
    s.release()
    s.run(2.0)
    print(f"\n  걷다가 전원 끊김 → {t_off * 1e3:.0f} ms 뒤 힘 빼기, 찾는 동안 가장 긴 주기 {worst_off:.2f} ms, 전원을 다시 넣고 {t_ready:.2f} s 뒤 준비")
    note(lost_off_ms=t_off * 1e3, lost_search_cycle_ms=worst_off, lost_ready_s=t_ready)
    assert s.dev()["act"] == "POLICY" and s.tilt_deg() < 10.0 and worst_off < 15.0 and t_ready < 1.5


def test_one_servo_answers_late():
    """서보 하나(18 = 왼무릎)만 2초 늦게 답한다: 그때까지 SERVO_ERROR · STAND 거절, 답하면 그 서보의 P · D를 쓰고 서기를 받는다.
    나머지 19개는 다시 부르지 않는다(이미 있다)."""
    s = Sil(unpowered=[18])
    s.run(1.5)
    d = s.dev()
    assert d["missing"] == 1 << s.pb.T.index[18] and d["flags"] & FLAGS["SERVO_ERROR"]
    pings = sum(1 for _t, inst, sid, _n in s.bus.log if inst == 0x01 and sid != 18)
    s.power(True, [18])
    t0 = s.t
    assert s.run_until(lambda s: s.dev()["missing"] == 0 and s.dev()["gyro_ok"], 2.0)
    t_ready = s.t - t0
    assert s.bus.servos[18].get("kp_ram") == 5
    assert sum(1 for _t, inst, sid, _n in s.bus.log if inst == 0x01 and sid != 18) == pings
    s.phone.set_mode("STAND")
    assert s.run_until(lambda s: s.dev()["act"] == "POLICY", 6.0)
    print(f"\n  서보 18이 늦게 답함 → {t_ready:.2f} s 뒤 준비, 서기 됨")
    note(one_late_ready_s=t_ready)
    assert t_ready < 1.5
