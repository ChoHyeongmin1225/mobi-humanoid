"""v2 단계 F 서보 버스: 펌웨어의 FEETECH 통신 층(software/firmware/v2/core/scs.cpp)을 가짜 버스(sim/v2/fw/bus.py)에 붙여 본다.
레지스터 표 · 규약은 software/firmware/v2/hd1910.yaml(실물 확인 전)과 대조한다."""
import pytest

from sim.v2.fw import build
from sim.v2.fw.bus import INST, MAP, PROTO, REGS, FakeBus, ScsLib, packet, reg_decode, reg_encode, sm_decode, sm_encode

OK, TIMEOUT, BAD_CHECKSUM, SERVO_ERROR, WRONG_ID = 0, -1, -2, -4, -6
IDS = list(range(1, 21))
A = {n: r["addr"] for n, r in REGS.items()}


@pytest.fixture(scope="module")
def lib():
    return ScsLib(build.lib_path("scs", ["scs.cpp", "capi_scs.cpp"]))


def rig(lib, **kw):
    bus = FakeBus(**{k: v for k, v in kw.items() if k in ("ids", "return_delay_us")})
    lib.attach(bus, **{k: v for k, v in kw.items() if k in ("lead_ff", "retries", "reply_timeout_us")})
    return bus


def goal_row(steps):
    return reg_encode("goal_position", steps) + bytes(4)        # 42..47 = 위치, 0, 0


def test_register_map_matches_yaml(lib):
    """C++의 레지스터 표 · 상수가 hd1910.yaml과 같다(실물에서 고칠 때 한쪽만 고치지 않게). yaml은 아직 확인 전이라고 적혀 있다."""
    assert MAP["verified"] is False
    want = [(r["name"], r["addr"], r["size"], r["sign_bit"]) for r in MAP["registers"]]
    assert lib.regs() == want
    for r in MAP["registers"]:
        assert set(r["src"]) <= set(MAP["sources"]), r["name"]
    c = lib.L.fw2_scs_const
    assert [c(k) for k in range(3)] == [MAP["blocks"][b]["size"] for b in ("state", "state_full", "goal")]
    assert MAP["blocks"]["state"]["addr"] == A["present_position"] and MAP["blocks"]["goal"]["addr"] == A["goal_position"]
    assert c(3) == PROTO["broadcast_id"]
    assert [c(k) for k in range(4, 10)] == [INST[k] for k in ("ping", "read", "write", "calibrate", "sync_read", "sync_write")]
    assert PROTO["byte_order"] == "little"


def test_packet_framing(lib):
    """FF FF ID LEN INST P… CHK, CHK = ~합. 손으로 센 바이트와 파이썬 쪽 만들기와 같다. 머리 앞 0xFF 하나를 붙일 수 있다."""
    assert lib.build(1, 0x01) == bytes.fromhex("FFFF010201FB")
    assert lib.build(1, 0x02, bytes([56, 2])) == bytes.fromhex("FFFF0104023802BE")
    assert lib.build(1, 0x02, bytes([56, 2]), lead_ff=True) == bytes.fromhex("FFFFFF0104023802BE")
    import random
    rnd = random.Random(3)
    for _ in range(200):
        p = bytes(rnd.randrange(256) for _ in range(rnd.randrange(40)))
        sid, inst = rnd.randrange(254), rnd.choice([1, 2, 3, 0x0B, 0x82, 0x83])
        ff = rnd.random() < 0.5
        assert lib.build(sid, inst, p, ff) == packet(sid, inst, p, ff)


def test_sign_magnitude_and_byte_order(lib):
    """16비트 값은 낮은 바이트 먼저, 부호는 부호-크기(위치 · 속도 비트 15, 부하 비트 10) — C++과 파이썬이 같다."""
    for bit in (15, 10):
        for v in (0, 1, -1, 1000, -1000, 2047, -2047, (1 << bit) - 1, -((1 << bit) - 1)):
            if abs(v) >= 1 << bit:
                continue
            raw = sm_encode(v, bit)
            assert lib.L.fw2_scs_sm_encode(v, bit) == raw
            assert lib.L.fw2_scs_sm_decode(raw, bit) == v == sm_decode(raw, bit)
        assert lib.L.fw2_scs_sm_encode(1 << 20, bit) == (1 << bit) - 1          # 넘치면 최대
    assert sm_encode(-5, 15) == 0x8005 and sm_encode(-5, 10) == 0x0405
    assert reg_encode("goal_position", -100) == bytes([100, 0x80])
    assert reg_encode("present_load", -3) == bytes([3, 0x04])
    assert reg_decode("present_speed", bytes([0x10, 0x80])) == -16

    bus = rig(lib)
    rc, _ = lib.write(3, A["goal_position"], reg_encode("goal_position", 3000))
    assert rc == OK and bytes(bus.servos[3].mem[42:44]) == bytes([0xB8, 0x0B])     # 3000 = 0x0BB8
    bus.servos[3].put("present_load", -250)
    rc, d, _ = lib.read(3, A["present_load"], 2)
    assert rc == OK and d == bytes([250, 0x04]) and reg_decode("present_load", d) == -250


def test_round_trip_every_instruction(lib):
    """ping · read · write(하나 · 브로드캐스트) · sync write · sync read · 가운데 맞추기가 가짜 서보와 주고받힌다."""
    bus = rig(lib)
    goals = []
    bus.on_goal = lambda sid, steps: goals.append((sid, steps))
    for i in IDS:
        assert lib.ping(i) == (OK, 0)
    assert lib.read(7, A["id"], 1)[:2] == (OK, bytes([7]))

    assert lib.write(5, A["torque_enable"], b"\x01") == (OK, 0)
    assert lib.write(5, A["goal_position"], goal_row(1500)) == (OK, 0)
    assert goals == [(5, 1500)] and bus.servos[5].get("present_position") == 1500    # 공급자가 없으면 바로 따라간다
    rc, d, _ = lib.read(5, A["goal_position"], 6)
    assert rc == OK and d == goal_row(1500)

    n_tx = bus.bytes_tx
    rx0 = bus.bytes_rx
    assert lib.write(0xFE, A["torque_enable"], b"\x01")[0] == OK                  # 브로드캐스트 — 답 없음
    assert bus.bytes_rx == rx0 and bus.bytes_tx > n_tx
    assert all(s.get("torque_enable") == 1 for s in bus.servos.values())

    goals.clear()
    want = {i: 2048 + 37 * i - 400 for i in IDS}
    assert lib.sync_write(A["goal_position"], {i: goal_row(want[i]) for i in IDS}) == OK
    assert bus.bytes_rx == rx0                                                     # 한꺼번에 쓰기도 답 없음
    assert goals == [(i, want[i]) for i in IDS]
    assert {i: s.get("goal_position") for i, s in bus.servos.items()} == want

    # 가운데 맞추기: 매개변수 없음 → 가운데(2048로 둠), 목표 있음 → 그 값. offset이 바뀐다
    s = bus.servos[9]
    s.put("torque_enable", 0)
    s.put("present_position", 3100)
    assert lib.calibrate(9) == (OK, 0)
    assert s.get("present_position") == PROTO["calibrate_mid_steps"] == 2048 and s.get("offset") == 1052
    assert lib.calibrate(9, 1000) == (OK, 0)
    assert s.get("present_position") == 1000 and s.get("offset") == 2100 - 4096     # ±2047 안으로 돈다
    assert bus.log[-1][1] == INST["calibrate"]
    assert lib.counters()["timeout"] == 0 and lib.counters()["checksum"] == 0


def test_sync_read_20_servos_in_id_order(lib):
    """20개를 한 번에 읽으면 ID 순서의 값이 돌아온다(속도 · 부하는 음수도). 목록 순서를 섞어도 자리가 맞는다."""
    bus = rig(lib)
    pos = {i: 100 * i + 7 for i in IDS}
    spd = {i: (-1) ** i * 3 * i for i in IDS}
    load = {i: -10 * i for i in IDS}
    bus.providers = {"position": pos.get, "speed": spd.get, "load": load.get, "voltage": lambda i: 74, "temperature": lambda i: 30 + i}
    rc, got = lib.sync_read(A["present_position"], 4, IDS)
    assert rc == 20 and list(got) == IDS
    assert [(reg_decode("present_position", d[:2]), reg_decode("present_speed", d[2:])) for d in got.values()] == [(pos[i], spd[i]) for i in IDS]

    rc, got = lib.sync_read(A["present_position"], MAP["blocks"]["state_full"]["size"], IDS)
    assert rc == 20
    for i, d in got.items():
        assert reg_decode("present_load", d[4:6]) == load[i] and d[6] == 74 and d[7] == 30 + i

    order = IDS[::-1][:7] + IDS[:13]
    rc, got = lib.sync_read(A["present_position"], 2, order)
    assert rc == 20 and all(reg_decode("present_position", got[i]) == pos[i] for i in IDS)
    assert lib.counters()["timeout"] == 0


def test_timeout_and_offline_servo(lib):
    """답이 없으면 기다림(6 ms) 뒤 TIMEOUT, 읽기는 한 번 더 묻는다. 꺼진 서보는 한꺼번에 읽기에서 그 자리만 빈다."""
    bus = rig(lib, retries=1)
    bus.offline.add(12)
    t0 = bus.t
    assert lib.ping(12)[0] == TIMEOUT
    dt = bus.t - t0
    assert 2 * PROTO["reply_timeout_us"] * 1e-6 <= dt < 2 * PROTO["reply_timeout_us"] * 1e-6 + 1e-3
    assert lib.counters()["timeout"] == 2

    lib.reset_counters()
    lib.config(retries=0)
    rc, got = lib.sync_read(A["present_position"], 4, IDS)
    assert rc == 19 and 12 not in got and list(got) == [i for i in IDS if i != 12]
    assert lib.counters()["timeout"] == 1

    # 한 번 잃은 답: 읽기는 다시 물어 받고, 쓰기는 다시 보내지 않는다(서보는 받았다)
    lib.config(retries=1)
    lib.reset_counters()
    bus.drop(4)
    assert lib.read(4, A["id"], 1)[:2] == (OK, b"\x04")
    assert lib.counters()["timeout"] == 1
    bus.drop(4)
    assert lib.write(4, A["kp_ram"], b"\x05")[0] == TIMEOUT and bus.servos[4].get("kp_ram") == 5


def test_checksum_error(lib):
    """체크섬이 틀린 답은 버리고 센다. 하나 읽기는 다시 물어 받는다. 한꺼번에 읽기에서는 그 서보만 빠지고 나머지는 그대로 읽힌다."""
    bus = rig(lib, retries=0)
    bus.corrupt(6)
    assert lib.read(6, A["id"], 1)[0] == BAD_CHECKSUM
    assert lib.counters()["checksum"] == 1
    lib.config(retries=1)
    bus.corrupt(6)
    assert lib.read(6, A["id"], 1)[:2] == (OK, b"\x06")
    assert lib.counters()["checksum"] == 2

    lib.config(retries=0)
    bus.corrupt(10)
    rc, got = lib.sync_read(A["present_position"], 4, IDS)
    assert rc == 19 and 10 not in got and lib.counters()["checksum"] == 3
    lib.config(retries=1)
    bus.corrupt(10)
    rc, got = lib.sync_read(A["present_position"], 4, IDS)
    assert rc == 20 and list(got) == IDS                                      # 빠진 서보만 다시 물었다
    assert bus.log[-1][1] == INST["sync_read"]


def test_extra_lead_ff(lib):
    """쉬다 읽으면 머리 앞 0xFF가 하나 더 있어야 답하는 서보: 붙이지 않으면 답이 없고, 다시 물을 때 붙여서 받는다. 늘 붙이면 처음부터 받는다."""
    bus = rig(lib, lead_ff=False, retries=0)
    bus.need_ff.add(8)
    assert lib.ping(8)[0] == TIMEOUT
    lib.config(lead_ff=False, retries=1)
    assert lib.ping(8)[0] == OK
    assert [e[3] for e in bus.log[-2:]] == [2, 3]                             # 처음은 FF FF, 다시 물을 때는 FF FF FF
    lib.reset_counters()
    lib.config(lead_ff=True, retries=0)
    assert lib.ping(8)[0] == OK and lib.read(8, A["id"], 1)[:2] == (OK, b"\x08")
    rc, got = lib.sync_read(A["present_position"], 4, IDS)
    assert rc == 20 and lib.counters()["timeout"] == 0
    assert lib.sync_write(A["goal_position"], {8: goal_row(1234)}) == OK and bus.servos[8].get("goal_position") == 1234


def test_echo_wrong_id_and_error_byte(lib):
    """반이중 줄로 되돌아온 자기 패킷은 건너뛴다. 남의 ID의 답은 세고 기다린다. 답의 ERR 바이트는 서보마다 남고 데이터는 그대로 온다."""
    bus = rig(lib, retries=0)
    bus.echo = True
    assert lib.read(2, A["id"], 1)[:2] == (OK, b"\x02")
    rc, got = lib.sync_read(A["present_position"], 4, IDS)
    assert rc == 20 and lib.counters()["echo"] == 2
    bus.echo = False

    bus.wrong_id(3, 9)
    assert lib.ping(3)[0] == WRONG_ID and lib.counters()["wrong_id"] == 1

    bus.error_bits[4] = 0x04                                                   # 과열(STS 계열의 비트 — 확인 전)
    rc, d, e = lib.read(4, A["id"], 1)
    assert (rc, d, e) == (SERVO_ERROR, b"\x04", 0x04) and lib.last_err(4) == 0x04
    rc, got = lib.sync_read(A["present_position"], 2, IDS)
    assert rc == 20 and lib.last_err(4) == 0x04 and lib.last_err(5) == 0
    del bus.error_bits[4]
    assert lib.ping(4) == (OK, 0) and lib.last_err(4) == 0


def test_wire_time_per_control_cycle(lib):
    """제어 주기 한 번의 통신: 20개의 위치 + 속도 한꺼번에 읽기 + 목표 위치 20개 한꺼번에 쓰기(42..47 6바이트) — 1 Mbps에서 10 ms 안."""
    bus = rig(lib)
    ids = IDS
    t0, b0 = bus.t, bus.wire_bytes()
    rc, got = lib.sync_read(A["present_position"], 4, ids)
    assert rc == 20
    assert lib.sync_write(A["goal_position"], {i: goal_row(2048) for i in ids}) == OK
    dt_ms = (bus.t - t0) * 1e3
    nbytes = bus.wire_bytes() - b0
    ff = 1 if PROTO["extra_lead_ff"] else 0
    want = (ff + 6 + 2 + 20) + 20 * (6 + 4) + (ff + 6 + 2 + 20 * 7)          # 읽기 요청 + 답 20개 + 쓰기
    assert nbytes == want
    wire_ms = nbytes * PROTO["bits_per_byte"] / PROTO["baud"] * 1e3
    print(f"\n제어 주기 통신: {nbytes} 바이트 = 선 위 {wire_ms:.2f} ms, 답 지연 {bus.return_delay_us:.0f} µs × 20 포함 {dt_ms:.2f} ms (1 Mbps)")
    assert dt_ms < 10.0
