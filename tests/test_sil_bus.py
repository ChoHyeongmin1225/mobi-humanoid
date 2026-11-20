"""단계 4-1 서보 통신: 펌웨어의 Protocol 2.0 코드(firmware/core/dxl2.cpp)와 서보 층(servo.cpp)을 가짜 버스(sim/sil/bus.py)에 붙여 본다.
패킷은 파이썬 드라이버(bench/servo_bus.py — 따로 쓴 구현)와 바이트까지 견준다."""
import math

import numpy as np
import pytest

from bench.servo_bus import crc16, dxl_packet, dxl_parse
from sim.sil import gen
from sim.sil.bus import ERR_ACCESS, ERR_LIMIT, TICK, FakePlant, SimBus
from sim.sil.lib import Board, Core


@pytest.fixture(scope="module")
def core():
    return Core()


def _rig(core, **kw):
    rows = gen.servo_table()
    bus = SimBus(rows, gen.SERVO_COMMON, **kw)
    board = Board(bus)
    core.attach(board)
    return rows, bus, board


def test_packets_match_known_bytes_and_python_driver(core):
    """e-manual의 본보기 패킷(ID 1 PING, 현재 위치 읽기)과 같고, 아무 매개변수(FF FF FD가 든 것 포함)로 만든 패킷이 파이썬 드라이버와 같다."""
    assert core.dxl_build(1, 0x01, b"") == bytes.fromhex("FFFFFD000103000119 4E".replace(" ", ""))
    assert core.dxl_build(1, 0x02, bytes([0x84, 0x00, 0x04, 0x00])) == bytes.fromhex("FFFFFD0001070002840004001D15")
    rng = np.random.default_rng(2)
    for k in range(300):
        n = int(rng.integers(0, 60))
        p = bytes(rng.integers(0, 256, n, dtype=np.uint8))
        if k % 3 == 0 and n >= 6:                             # 머리와 같은 바이트 줄을 끼운다(바이트 채우기)
            i = int(rng.integers(0, n - 3))
            p = p[:i] + b"\xff\xff\xfd" + p[i + 3:]
        if k % 7 == 0 and n >= 8:
            p = p[:2] + b"\xff\xff\xfd\xfd\xff\xff\xfd" + p[9:]
        sid, inst = int(rng.integers(0, 253)), int(rng.choice([0x02, 0x03, 0x55, 0x82, 0x83]))
        a, b = core.dxl_build(sid, inst, p), dxl_packet(sid, inst, p)
        assert a == b
        assert core.L.fw_dxl_crc((__import__("ctypes").c_uint8 * len(a))(*a), len(a) - 2) == crc16(a[:-2])
        rc, i2, inst2, p2, used = core.dxl_parse(b"\x00\x17" + a + b"\xff")        # 앞뒤에 쓰레기 바이트가 있어도
        assert (rc, i2, inst2, p2, used) == (0, sid, inst, p, len(a) + 2)
        if inst == 0x55 and n >= 1:                           # 상태 패킷은 파이썬 드라이버의 풀이와도 같다(오류 바이트 + 매개변수)
            assert dxl_parse(a) == (sid, p[0], p[1:])
    rc, *_ = core.dxl_parse(a[:-1])
    assert rc == -1                                           # 덜 온 패킷
    bad = bytearray(a)
    bad[-1] ^= 0x10
    assert core.dxl_parse(bytes(bad))[0] == -2                # CRC 틀림


def test_boot_checks_every_servo_against_the_table(core):
    """부팅: 20개가 다 답하고 EEPROM이 표와 같으면 20. 하나를 빼면 19, 설정이 다른 서보(방향·운전 모드·위치 한계·PWM 한계·전류 제한·모델)는
    표시하고 토크를 켜지 않는다(SPEC 6장)."""
    rows, bus, _ = _rig(core)
    assert core.L.fw_servos_boot() == 20
    assert core.L.fw_servos_mask(0) == 0xFFFFF and core.L.fw_servos_mask(1) == 0
    assert [bus.servos[i].get(84) for i in range(1, 21)] == [640] * 20 and bus.servos[5].get(80) == 4000     # 위치 이득을 썼다
    assert bus.servos[10].get(102) == rows[9]["current_limit"] == 328                                       # 전류 기반 위치 모드의 Goal Current
    # 하나 빠짐
    rows, bus, _ = _rig(core)
    bus.servos[7].alive = False
    assert core.L.fw_servos_boot() == 19 and core.L.fw_servos_mask(0) == 0xFFFFF & ~(1 << 6)
    # 설정이 다른 서보들: (ID, 주소, 값)
    cases = [(18, 10, 0), (12, 11, 1), (3, 48, 4095), (4, 52, 0), (9, 36, 500), (16, 38, 1193), (2, 0, 1080)]
    rows, bus, _ = _rig(core)
    for sid, addr, val in cases:
        bus.servos[sid].put(addr, val)
    assert core.L.fw_servos_boot() == 20 - len(cases)
    bad = core.L.fw_servos_mask(1)
    assert bad == sum(1 << (sid - 1) for sid, _a, _v in cases)
    items = core.servos_health()["bad_item"]
    assert [items[sid - 1] for sid, _a, _v in cases] == [10, 11, 48, 52, 36, 38, 1]
    core.L.fw_servos_torque(0xFFFFF, 1)
    assert core.L.fw_servos_mask(3) == 0xFFFFF & ~bad
    assert [bool(bus.servos[i].get(64)) for i in range(1, 21)] == [not (bad >> (i - 1)) & 1 for i in range(1, 21)]
    # 공장에서 나온 그대로의 서보(57,600 bps, ID 1)는 2 Mbps에서 아무도 답하지 않는다
    rows, bus, _ = _rig(core, configured=False)
    assert core.L.fw_servos_boot() == 0 and core.L.fw_servos_mask(0) == 0


def test_goal_and_state_round_trip(core):
    """목표 위치는 표의 위치 한계로 잘려 서보 값으로 가고(방향이 반대인 관절도 같은 식), 현재 위치·속도가 관절 단위로 돌아온다."""
    rows, bus, _ = _rig(core)
    assert core.L.fw_servos_boot() == 20
    core.L.fw_servos_torque(0xFFFFF, 1)
    J = core.joints
    q = np.zeros(20)
    q[J.index("l_knee")], q[J.index("r_knee")] = math.radians(60.0), math.radians(60.0)
    q[J.index("l_hip_roll")], q[J.index("r_hip_roll")] = math.radians(30.0), math.radians(-30.0)
    q[J.index("neck_tilt")] = math.radians(40.0)                # 범위(−50~20°) 밖 → 한계로 자른다
    assert core.servos_write_goal(q) == 0
    s = bus.servos
    assert s[18].get(116) == s[12].get(116) == 2048 + round(60 / 0.087890625)       # 왼 무릎(반대 비트)도 오른 무릎과 같은 값
    assert s[16].get(116) == 2048 + round(30 / 0.087890625) and s[10].get(116) == 2048 - round(30 / 0.087890625)
    assert s[2].get(116) == rows[1]["max_pos"]
    bus.plant.v[J.index("l_knee")] = 1.0
    rc, pos, vel, fresh = core.servos_read()
    assert rc == 0 and fresh == 0xFFFFF
    want = q.copy()
    want[J.index("neck_tilt")] = (rows[1]["max_pos"] - 2048) * TICK
    assert np.allclose(pos, want, atol=TICK)
    assert vel[J.index("l_knee")] == pytest.approx(1.0, abs=0.013) and abs(vel[J.index("r_knee")]) < 1e-6
    # 넘어진 뒤 몸 관절 PWM 100, 목은 그대로
    body = 0xFFFFF & ~0b11
    core.L.fw_servos_write_pwm(body, 100)
    assert bus.plant.pwm[J.index("l_knee")] == pytest.approx(100 / 885) and bus.plant.pwm[0] == 1.0
    core.L.fw_servos_torque(body, 0)
    assert not bus.plant.torque[J.index("l_knee")] and bus.plant.torque[0]
    # 서보 규칙: 토크가 켜진 서보의 EEPROM은 못 쓰고, 위치 제어 모드에서 한계 밖 목표는 버린다
    assert bus._write(s[1], 11, bytes([3])) == ERR_ACCESS
    assert bus._write(s[1], 116, (4000).to_bytes(4, "little")) == ERR_LIMIT


def test_health_and_hardware_error(core):
    """전압·온도를 한 서보씩 읽고, 하드웨어 오류가 난 서보는 알림 비트로 알아채 오류 표시를 하고 다시 토크를 켜지 않는다."""
    rows, bus, _ = _rig(core)
    assert core.L.fw_servos_boot() == 20
    core.L.fw_servos_torque(0xFFFFF, 1)
    c0 = core.bus_counts()
    bus.plant.volts, bus.plant.temp[11] = 10.4, 63
    for j in range(20):
        assert core.L.fw_servos_read_health(j) == 0
    h = core.servos_health()
    assert h["volt_mv"] == [10400] * 20 and h["temp"][11] == 63 and h["temp"][0] == 30
    assert core.L.fw_servos_battery() == pytest.approx(10.4)
    bus.hardware_error(13, 0x04)                               # 오른 발목 피치 과열
    rc, pos, vel, fresh = core.servos_read()
    assert core.L.fw_servos_mask(2) == 1 << 12
    core.L.fw_servos_read_health(12)
    assert core.servos_health()["hw_err"][12] == 0x04
    core.L.fw_servos_torque(0xFFFFF, 1)
    assert not bus.servos[13].get(64) and bus.servos[12].get(64)
    c1 = core.bus_counts()
    assert c1["timeout"] == c0["timeout"] and c1["crc"] == c0["crc"] and c1["rx"] > c0["rx"] + 40


def test_bus_time_fits_the_100hz_cycle(core):
    """2 Mbps에서 한 주기(20개 읽기 + 20개 목표 쓰기)에 걸리는 버스 시간이 10 ms 주기의 절반 아래다(Return Delay Time 10 = 20 µs)."""
    rows, bus, _ = _rig(core)
    core.L.fw_servos_boot()
    core.L.fw_servos_torque(0xFFFFF, 1)
    t0 = bus.t
    core.servos_read()
    t1 = bus.t
    core.servos_write_goal(np.zeros(20))
    t2 = bus.t
    assert 0.0018 < t1 - t0 < 0.0030 and 0.0004 < t2 - t1 < 0.0008, (t1 - t0, t2 - t1)
    # 서보 하나가 빠지면 그 자리에서 기다린 시간만큼만 늘어난다
    bus.servos[9].alive = False
    t0 = bus.t
    rc, pos, vel, fresh = core.servos_read()
    assert rc != 0 and fresh == 0xFFFFF & ~(1 << 8) and bus.t - t0 < 0.0050
