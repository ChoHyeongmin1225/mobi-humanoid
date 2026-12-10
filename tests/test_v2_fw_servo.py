"""v2 단계 F 서보 층: 펌웨어의 Servos(software/firmware/v2/core/servo.* — C++)를 가짜 서보 버스(sim/v2/fw/bus.py)에 붙여 본다.
서보 표는 software/firmware/v2/servos.yaml(실물 확인 전) → gen/servo_data.h. 마지막 시험은 걷기 정책이 서보 층의 바이트로 CPU 물리를 걷게 한다
(sim/v2/fw/plant_bus.py — 읽기 · 쓰기 모두 버스를 지난다)."""
import json
import math
import re
import subprocess
from pathlib import Path

import numpy as np
import pytest

from sim.v2.fw import build, gen_servo
from sim.v2.fw.bus import REGS, FakeBus
from sim.v2.fw.harness import note
from sim.v2.fw.plant_bus import PlantBus, ServoLib, Table

ROOT = build.ROOT
POLICY = ROOT / "software" / "sim" / "v2" / "policy"
MODEL = ROOT / "software" / "sim" / "v2" / "model_cad.json"
V1_SERVO_H = ROOT / "software" / "firmware" / "gen" / "servo_data.h"
SOURCES = ["scs.cpp", "servo.cpp", "capi_servo.cpp"]


@pytest.fixture(scope="module")
def table():
    return Table()


@pytest.fixture(scope="module")
def srv():
    return ServoLib(build.lib_path("servo", SOURCES))


def rig(srv, table, **kw):
    bus = FakeBus(ids=table.ids)
    srv.attach(bus, **kw)
    return bus


def _spec():
    return json.loads((POLICY / "policy.json").read_text(encoding="utf-8"))


# ------------------------------------------------------------ 표

def test_generated_header_is_current(tmp_path):
    """gen/servo_data.h는 servos.yaml에서 다시 만든 것과 글자 하나까지 같다 — yaml을 고치면 `python -m sim.v2.fw.gen_servo`."""
    p = gen_servo.render(tmp_path / "servo_data.h")
    assert p.read_bytes() == gen_servo.OUT.read_bytes(), "software/firmware/v2/gen/servo_data.h가 낡았다 — python -m sim.v2.fw.gen_servo"
    assert gen_servo.render(tmp_path / "again.h").read_bytes() == p.read_bytes()


def test_yaml_matches_its_sources():
    """servos.yaml의 칸이 출처와 같다: 확인 전 표시, 관절 순서(정책), 번호(v1), 묶음(학습 물리), 범위(시뮬 모델), 방향(CAD 서보 자리)."""
    Y = gen_servo.load()
    S = _spec()
    assert Y["verified"] is False
    assert gen_servo.joint_order() == S["joints"]
    # 번호: v1 SERVO_TABLE의 줄 끝 주석(관절 이름)과 번호
    v1 = {n: int(i) for i, n in re.findall(r"\{(\d+), \d+, .*?\},\s*// (\w+)", V1_SERVO_H.read_text(encoding="utf-8"))}
    assert len(v1) == 20
    assert {r["joint"]: r["id"] for r in Y["joints"]} == v1
    # 묶음: policy.json plant.groups와 같은 관절
    assert sorted(sorted(g["joints"]) for g in Y["groups"].values()) == sorted(sorted(g["joints"]) for g in S["plant"]["groups"])
    assert (Y["groups"]["leg"]["kp"], Y["groups"]["arm_neck"]["kp"]) == (5, 16)          # v2_walk.md 9절
    # 범위: model_cad.json의 링크 range(rad)
    M = json.loads(MODEL.read_text(encoding="utf-8"))
    rng = {L["joint"]: L["range"] for L in M["links"] if L.get("joint")}
    for r in gen_servo.rows(Y):
        assert abs(r["lo"] - rng[r["joint"]][0]) < 1e-6 and abs(r["hi"] - rng[r["joint"]][1]) < 1e-6, r["joint"]
        assert r["offset"] == 0
    # 방향: CAD에서 다시 구한 것과 같다
    assert gen_servo.compare_cad(Y) == []


def test_library_table_matches_yaml(srv, table):
    assert srv.nj == 20
    for j, r in enumerate(table.rows):
        got = srv.row(j)
        assert (got["id"], got["sign"], got["offset"], got["group"]) == (r["id"], r["sign"], r["offset"], r["gi"])
        assert abs(got["lo"] - r["lo"]) < 1e-6 and abs(got["hi"] - r["hi"]) < 1e-6
    for gi, g in enumerate(table.Y["groups"].values()):
        assert srv.gains(gi) == (g["kp"], g["kd"])


# ------------------------------------------------------------ 변환

def _check_conversion(srv, table):
    half = table.rad_per_step / 2
    for j in range(20):
        for q in np.linspace(table.lo[j], table.hi[j], 41):
            s = srv.rad_to_steps(j, float(q))
            assert abs(s - table.to_steps(j, q)) <= 1, (j, q)                   # float32와 배정밀도의 반올림 차 한 걸음까지
            assert abs(srv.steps_to_rad(j, s) - q) <= half + 1e-6
            assert abs(table.to_rad(j, s) - srv.steps_to_rad(j, s)) < 1e-6
        # 방향: 관절이 +로 가면 서보 값은 sign 쪽으로
        d = srv.rad_to_steps(j, 0.1) - srv.rad_to_steps(j, 0.0)
        assert np.sign(d) == table.sign[j] and abs(d) == round(0.1 / table.rad_per_step)
        assert srv.rad_to_steps(j, 0.0) == table.centre + table.offset[j]
        # 속도 눈금
        assert abs(srv.speed_to_rad(j, 7) - table.sign[j] * 7 * table.speed_unit) < 1e-6


def test_round_trip_every_joint(srv, table):
    """관절마다 rad → 서보 값 → rad가 반 걸음(0.044°) 안, 방향 · 영점이 표대로."""
    _check_conversion(srv, table)


def test_round_trip_through_the_bus(srv, table):
    """목표를 버스로 쓰고(가짜 서보는 토크가 켜지면 목표를 바로 따라간다) 한꺼번에 읽으면 같은 각이 돌아온다 — 바이트 · 부호 · 방향까지."""
    bus = rig(srv, table)
    assert srv.boot() == 20
    srv.torque()
    rng = np.random.default_rng(5)
    for _ in range(5):
        q = rng.uniform(table.lo, table.hi)
        assert srv.write_goal(q) == 0
        for j, sid in enumerate(table.ids):
            assert bus.servos[sid].get("goal_position") == table.to_steps(j, q[j]) or abs(bus.servos[sid].get("goal_position") - table.to_steps(j, q[j])) <= 1
        pos, vel = srv.read_state()
        assert srv.masks()["fresh"] == srv.all
        assert np.max(np.abs(pos - q)) <= table.rad_per_step / 2 + 1e-6
        assert np.all(vel == 0)


def test_offset_and_direction_assumption(tmp_path, table):
    """영점(offset)이 있는 표, 서보가 세는 방향을 반대로 가정한 표(ccw_positive: false)로 헤더를 만들어 빌드해도 변환이 맞다 — 가정 하나로 모든 부호가 뒤집힌다."""
    Y = gen_servo.load()
    Y["ccw_positive"] = False
    for k, r in enumerate(Y["joints"]):
        r["offset"] = (k * 7) % 41 - 20
    core, gdir = tmp_path / "core", tmp_path / "gen"
    core.mkdir()
    gdir.mkdir()
    for f in ["hal.h", "scs.h", "scs.cpp", "servo.h", "servo.cpp", "capi_servo.cpp"]:
        (core / f).write_bytes((build.CORE / f).read_bytes())
    (gdir / "servo_data.h").write_text(gen_servo.header(Y), encoding="utf-8")
    so = tmp_path / "libservo_flip.so"
    r = subprocess.run(["g++", *build.FLAGS, "-o", str(so), *(str(core / f) for f in SOURCES)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-3000:]
    flip, T2 = ServoLib(so), Table(Y)
    assert np.all(T2.sign == -table.sign)
    _check_conversion(flip, T2)
    bus = FakeBus(ids=T2.ids)
    flip.attach(bus)
    assert flip.boot() == 20
    flip.torque()
    q = (T2.lo + T2.hi) / 2
    flip.write_goal(q)
    pos, _vel = flip.read_state()
    assert np.max(np.abs(pos - q)) <= T2.rad_per_step / 2 + 1e-6


def test_goals_are_clamped_to_limits(srv, table):
    """범위 밖 목표는 범위 끝으로 잘려 나간다(NaN은 아래 끝)."""
    bus = rig(srv, table)
    srv.boot()
    srv.torque()
    for q, want in ((table.hi + 0.5, table.hi), (table.lo - 0.5, table.lo), (np.full(20, np.nan), table.lo)):
        srv.write_goal(q)
        for j, sid in enumerate(table.ids):
            got = bus.servos[sid].get("goal_position")
            assert abs(got - table.to_steps(j, want[j])) <= 1, (table.joints[j], got)
            assert srv.joint(j)["goal"] == got
    # 고른 관절만 쓴다
    before = {sid: bus.servos[sid].get("goal_position") for sid in table.ids}
    srv.write_goal(np.zeros(20), mask=1 << 0)
    after = {sid: bus.servos[sid].get("goal_position") for sid in table.ids}
    assert [sid for sid in table.ids if after[sid] != before[sid]] == [table.ids[0]]


# ------------------------------------------------------------ 부팅 · 읽기 · 상태

def test_boot_reports_missing_servo_and_sets_both_gain_groups(srv, table):
    bus = rig(srv, table)
    j_off = table.joints.index("r_knee")
    bus.offline.add(table.ids[j_off])
    assert srv.boot() == 19
    m = srv.masks()
    assert m["missing"] == 1 << j_off and m["present"] == srv.all & ~(1 << j_off) and m["gain_bad"] == 0
    groups = list(table.Y["groups"].values())
    for j, sid in enumerate(table.ids):
        s = bus.servos[sid]
        kp, kd = s.get("kp_ram"), s.get("kd_ram")
        if j == j_off:
            assert (kp, kd) == (REGS["kp_ram"]["default"], REGS["kd_ram"]["default"])          # 답하지 않은 서보는 건드리지 않는다
        else:
            g = groups[table.rows[j]["gi"]]
            assert (kp, kd) == (g["kp"], g["kd"]), table.joints[j]
    leg = table.joints.index("l_knee")
    arm = table.joints.index("neck_tilt")
    assert bus.servos[table.ids[leg]].get("kp_ram") == 5 and bus.servos[table.ids[arm]].get("kp_ram") == 16
    # 토크는 답한 서보에만
    srv.torque()
    assert srv.masks()["torque_on"] == m["present"]
    assert all(bus.servos[sid].get("torque_enable") == (0 if j == j_off else 1) for j, sid in enumerate(table.ids))
    srv.torque(on=False)
    assert srv.masks()["torque_on"] == 0


def test_read_state_marks_silent_servo_and_keeps_its_value(srv, table):
    bus = rig(srv, table)
    srv.boot()
    srv.torque()
    q = (table.lo + table.hi) / 2
    srv.write_goal(q)
    pos0, _ = srv.read_state()
    assert srv.masks()["fresh"] == srv.all
    j = table.joints.index("l_ankle_roll")
    bus.offline.add(table.ids[j])
    q2 = q + 0.05 * table.sign            # 다른 서보는 움직인다
    srv.write_goal(q2)
    for k in range(3):
        pos, _ = srv.read_state()
        m = srv.masks()
        assert m["fresh"] == srv.all & ~(1 << j)
        assert pos[j] == pos0[j]                                              # 지난 값 그대로
        others = [i for i in range(20) if i != j]
        assert np.max(np.abs(pos[others] - np.clip(q2, table.lo, table.hi)[others])) <= table.rad_per_step / 2 + 1e-6
        assert srv.joint(j)["stale"] == k + 1
    bus.offline.discard(table.ids[j])
    srv.read_state()
    assert srv.masks()["fresh"] == srv.all and srv.joint(j)["stale"] == 0
    # 답 하나를 잃으면 0xFF를 붙여 한 번 더 묻는다(retries 1) — 값은 온다
    bus.drop(table.ids[j])
    srv.read_state()
    assert srv.masks()["fresh"] == srv.all


def test_health_round_robin_and_battery(srv, table):
    bus = rig(srv, table)
    volts = {sid: 70 + (k % 5) for k, sid in enumerate(table.ids)}            # 7.0~7.4 V
    bus.providers = {"voltage": lambda i: volts[i], "temperature": lambda i: 40 + i}
    j_off = 0
    bus.offline.add(table.ids[j_off])
    srv.boot()
    assert srv.battery_v() == 0.0
    seen = [srv.read_health_next() for _ in range(19)]
    assert sorted(seen) == list(range(1, 20))                                # 답한 서보만 한 바퀴
    assert srv.read_health_next() == seen[0]
    for j in range(1, 20):
        h = srv.joint(j)
        assert h["volt_dv"] == volts[table.ids[j]] and h["temp_c"] == 40 + table.ids[j]
    vals = sorted(volts[table.ids[j]] for j in range(1, 20))
    assert abs(srv.battery_v() - 0.1 * vals[len(vals) // 2]) < 1e-5
    assert srv.read_health(j_off) != 0
    # ERR 바이트(과열)는 표시가 남는다
    bus.error_bits[table.ids[5]] = 0x04
    srv.read_health(5)
    assert srv.joint(5)["err"] == 0x04 and srv.masks()["fault"] & (1 << 5)


# ------------------------------------------------------------ 닫힌 고리

def _walk(srv=None, seconds=8.0):
    """앞 0.2 m/s 명령으로 seconds 동안 걷는다. srv가 있으면 관절 값 · 목표가 서보 층과 가짜 버스를 지나고, 없으면 물리 값을 그대로 쓴다(견줄 기준)."""
    from sim.v2.cpu_walk import Plant
    from sim.v2.policy_net import Policy
    S = _spec()
    pol = Policy(POLICY)
    plant = Plant(S)
    J = S["joints"]
    act = [J.index(j) for j in S["action_joints"]]
    ges = [J.index(j) for j in S["gesture_joints"]]
    pb = None
    if srv is not None:
        pb = PlantBus(plant)
        srv.attach(pb.bus)
        assert srv.boot() == 20
        srv.torque()
        pb.tick()
    hz, dec = S["policy_hz"], S["plant"]["decimation"]
    goal = np.array(S["default_pose"], np.float32)                           # 팔 · 목은 서기 자세
    cmd = np.array([0.2, 0.0, 0.0], np.float32)
    up_min = math.cos(math.radians(70.0))
    r = {"vel": [], "fell": False, "err_q": [], "err_qd": [], "stale": 0}
    for k in range(int(seconds * hz)):
        s = plant.read()                                                     # IMU는 물리에서 그대로
        if pb is not None:
            pos, qd = srv.read_state()
            r["stale"] += 20 - srv.answered
            r["err_q"].append(np.abs(pos - s["q"]).max())
            r["err_qd"].append(np.abs(qd - s["qd"]).max())
        else:
            pos, qd = s["q"], s["qd"]
        goal[act] = pol.step(s["gyro"], s["gravity"], pos, qd, cmd, goal[ges])
        if pb is not None:
            assert srv.write_goal(goal) == 0
            if k % 5 == 0:
                srv.read_health_next()                                      # 10 Hz로 하나씩
            pb.tick()
        else:
            plant.write(J, goal)
        for _ in range(dec):
            plant.step()
        _p, vb, up = plant.base()
        if k >= 2.0 * hz:
            r["vel"].append(vb[0])
        if up < up_min:
            r["fell"] = True
            break
    r["vx"] = float(np.mean(r["vel"])) if r["vel"] else 0.0
    r["pb"] = pb
    return r


def test_closed_loop_walks_through_the_bus(srv):
    """50 Hz: 서보 층이 버스로 읽은 관절 값 → numpy 정책(IMU는 물리의 이상 값) → 서보 층이 버스로 쓴 목표 → 물리 4걸음.
    앞 0.2 m/s 명령 8초 — 넘어지지 않고 앞 속도 0.14~0.24 m/s(2초 뒤부터 평균). 주기마다의 선 위 바이트 · 버스 시간과 양자화 오차를 적는다."""
    r = _walk(srv)
    ref = _walk(None)
    cyc = np.array(r["pb"].cycles[1:])
    plain = [c for i, c in enumerate(cyc) if i % 5 != 0]                    # 건강 읽기가 없는 주기
    nb, dt = np.mean([c[0] for c in plain]), np.mean([c[1] for c in plain]) * 1e3
    print(f"\n  서보 층 + 버스 + CPU 물리: 넘어짐 {r['fell']}, 앞 속도 {r['vx']:.3f} m/s (버스 없이 이상 값: {ref['vx']:.3f} m/s), 전압 {srv.battery_v():.1f} V")
    note(servo_layer_vx=r["vx"], servo_layer_fell=r["fell"], no_bus_vx=ref["vx"])
    print(f"  주기마다 선 위 {nb:.0f} 바이트 · 버스 시간 {dt:.2f} ms(건강 읽기가 낀 주기 {np.max(cyc[:, 1]) * 1e3:.2f} ms), 놓친 답 {r['stale']}")
    print(f"  양자화: 위치 최대 {math.degrees(max(r['err_q'])):.3f}° (반 걸음 {math.degrees(math.pi / 4096):.3f}°), "
          f"속도 최대 {max(r['err_qd']):.3f} rad/s · 중앙 {np.median(r['err_qd']):.3f} (1눈금 {Table().speed_unit:.4f} rad/s)")
    assert not r["fell"] and 0.14 < r["vx"] < 0.24, (r["fell"], r["vx"])
    assert r["stale"] == 0 and max(r["err_q"]) <= math.pi / 4096 + 1e-6
    assert dt < 10.0
