"""v2 펌웨어의 폰 연결(software/firmware/v2/core/proto.* — C++)을 가짜 폰(sim.v2.fw.phone — 파이썬, 따로 구현)과 대조한다.
생성 헤더(gen/proto_gen.h)가 ble.yaml과 맞는지, 모든 메시지가 양쪽으로 단위까지 맞게 오가는지, 깨진 바이트에서 다시 맞추는지 본다."""
import ctypes as C
import math
import random
import re

import pytest

from sim.v2.fw import gen
from sim.v2.fw import phone as P
from sim.v2.fw.build import lib_path

IP, FP, BP, UP = C.POINTER(C.c_int), C.POINTER(C.c_float), C.POINTER(C.c_uint8), C.POINTER(C.c_uint32)
DEG = math.pi / 180
CDEG = 0.01 * DEG          # 선 위 각의 한 칸(rad)


class Core:
    """C++ Link + 메시지 함수(ctypes)."""

    def __init__(self):
        L = C.CDLL(str(lib_path("proto", ["proto.cpp", "capi_proto.cpp"])))
        sig = {
            "fw2_proto_crc16": ([BP, C.c_int], C.c_int), "fw2_proto_pack": ([BP, C.c_int, C.c_int, BP, C.c_int], C.c_int),
            "fw2_proto_feed": ([BP, C.c_int], C.c_int), "fw2_proto_poll": ([IP, IP, BP, IP], C.c_int),
            "fw2_proto_counts": ([UP], None), "fw2_proto_take": ([BP, C.c_int], C.c_int),
            "fw2_proto_set_chunk": ([C.c_int], None), "fw2_proto_set_tx_seq": ([C.c_int], None),
            "fw2_proto_send_walk": ([C.c_float] * 3, None), "fw2_proto_send_gaze": ([C.c_float, C.c_float, C.c_int], None),
            "fw2_proto_send_joint_debug": ([FP], None), "fw2_proto_send_state": ([IP, FP], None),
            "fw2_proto_load": ([C.c_int, BP, C.c_int], None),
            "fw2_proto_dec_walk": ([FP], C.c_int), "fw2_proto_dec_gaze": ([FP, IP], C.c_int), "fw2_proto_dec_gesture": ([IP], C.c_int),
            "fw2_proto_dec_set_mode": ([IP], C.c_int), "fw2_proto_dec_stop": ([IP], C.c_int), "fw2_proto_dec_joint_debug": ([FP], C.c_int),
            "fw2_proto_dec_state": ([IP, FP], C.c_int), "fw2_proto_dec_event": ([IP], C.c_int), "fw2_proto_dec_info": ([IP], C.c_int),
        }
        for k, (a, r) in sig.items():
            getattr(L, k).argtypes, getattr(L, k).restype = a, r
        self.L = L
        self.reset()

    def reset(self):
        self.L.fw2_proto_reset()

    @staticmethod
    def _buf(b: bytes):
        return (C.c_uint8 * max(1, len(b))).from_buffer_copy(bytes(b) or b"\0")

    def feed(self, b: bytes):
        assert self.L.fw2_proto_feed(self._buf(b), len(b)) == len(b)

    def poll_all(self) -> list:
        """읽을 바이트가 남아 있는 동안 poll을 거듭 — 받은 [(type, seq, payload)]."""
        out = []
        t, s, n = C.c_int(), C.c_int(), C.c_int()
        p = (C.c_uint8 * 256)()
        while True:
            if self.L.fw2_proto_poll(C.byref(t), C.byref(s), p, C.byref(n)):
                out.append((t.value, s.value, bytes(p[:n.value])))
            elif not self.counts()["pending"]:
                return out

    def counts(self) -> dict:
        u = (C.c_uint32 * 7)()
        self.L.fw2_proto_counts(u)
        return dict(zip(("rx", "bad", "old", "skip", "pending", "held", "lost"), u))

    def take(self) -> bytes:
        b = (C.c_uint8 * 8192)()
        return bytes(b[:self.L.fw2_proto_take(b, 8192)])

    def send(self, name: str, **v):
        """코어 쪽 encode_* → Link::send(칸은 SI 단위)."""
        L = self.L
        if name == "HEARTBEAT":
            L.fw2_proto_send_heartbeat()
        elif name == "SET_MODE":
            L.fw2_proto_send_set_mode(v["mode"])
        elif name == "WALK":
            L.fw2_proto_send_walk(v["vx"], v["vy"], v["wz"])
        elif name == "GAZE":
            L.fw2_proto_send_gaze(v["pan"], v["tilt"], v["speed"])
        elif name == "GESTURE":
            L.fw2_proto_send_gesture(v["id"], v["side"], v["speed"])
        elif name == "STOP":
            L.fw2_proto_send_stop(v["level"])
        elif name == "JOINT_DEBUG":
            L.fw2_proto_send_joint_debug((C.c_float * 20)(*v["q"]))
        elif name == "STATE":
            L.fw2_proto_send_state((C.c_int * 4)(v["mode"], v["flags"], v["max_temp"], v["max_temp_id"]),
                                   (C.c_float * 5)(v["batt_v"], v["roll"], v["pitch"], v["neck_pan"], v["neck_tilt"]))
        elif name == "EVENT":
            L.fw2_proto_send_event(v["code"], v["arg"])
        elif name == "INFO":
            L.fw2_proto_send_info(v["proto"], v["fw_major"], v["fw_minor"], v["joints"], v["gesture_hash"])
        else:
            raise KeyError(name)

    def decode(self, name: str):
        """마지막으로 받은 프레임을 코어의 decode_*로 — 칸 dict(SI 단위) 또는 None."""
        L = self.L
        i, f, k = (C.c_int * 8)(), (C.c_float * 20)(), C.c_int()
        if name == "HEARTBEAT":
            return {} if L.fw2_proto_dec_heartbeat() else None
        if name == "SET_MODE":
            return {"mode": k.value} if L.fw2_proto_dec_set_mode(C.byref(k)) else None
        if name == "STOP":
            return {"level": k.value} if L.fw2_proto_dec_stop(C.byref(k)) else None
        if name == "WALK":
            return dict(zip(("vx", "vy", "wz"), f[:3])) if L.fw2_proto_dec_walk(f) else None
        if name == "GAZE":
            return {"pan": f[0], "tilt": f[1], "speed": k.value} if L.fw2_proto_dec_gaze(f, C.byref(k)) else None
        if name == "GESTURE":
            return dict(zip(("id", "side", "speed"), i[:3])) if L.fw2_proto_dec_gesture(i) else None
        if name == "JOINT_DEBUG":
            return {"q": list(f[:20])} if L.fw2_proto_dec_joint_debug(f) else None
        if name == "STATE":
            if not L.fw2_proto_dec_state(i, f):
                return None
            return {**dict(zip(("mode", "flags", "max_temp", "max_temp_id"), i[:4])), **dict(zip(("batt_v", "roll", "pitch", "neck_pan", "neck_tilt"), f[:5]))}
        if name == "EVENT":
            return dict(zip(("code", "arg"), i[:2])) if L.fw2_proto_dec_event(i) else None
        if name == "INFO":
            return dict(zip(("proto", "fw_major", "fw_minor", "joints", "gesture_hash"), i[:5])) if L.fw2_proto_dec_info(i) else None
        raise KeyError(name)


@pytest.fixture()
def core():
    c = Core()
    c.reset()
    return c


# ---- 생성 헤더 · 규약

def test_generated_header_is_current(tmp_path):
    """gen/proto_gen.h는 ble.yaml · gestures.yaml에서 다시 만든 것과 글자 하나까지 같다 — 바꾸면 `python -m sim.v2.fw.gen`."""
    p = gen.render_proto(tmp_path / "proto_gen.h")
    assert p.read_bytes() == gen.PROTO_OUT.read_bytes(), "software/firmware/v2/gen/proto_gen.h가 낡았다 — python -m sim.v2.fw.gen"
    assert gen.render_proto(tmp_path / "again.h").read_bytes() == p.read_bytes()


def test_header_keeps_v1_constants():
    """v1 헤더(software/firmware/gen/proto_gen.h)의 #define은 v2 헤더에 같은 값으로 모두 있다."""
    v1 = (gen.ROOT / "software" / "firmware" / "gen" / "proto_gen.h").read_text(encoding="utf-8")
    v2 = gen.PROTO_OUT.read_text(encoding="utf-8")
    d1 = [ln for ln in v1.splitlines() if ln.startswith("#define")]
    d2 = set(ln.split("//")[0].rstrip() for ln in v2.splitlines() if ln.startswith("#define"))
    assert d1 and [ln for ln in d1 if ln not in d2] == []


def test_units_follow_yaml_comments():
    """가짜 폰의 단위 표(SCALE)가 ble.yaml 주석의 단위와 같다: 걷기 mm/s · mm/s · mrad/s, 각은 0.01°."""
    lines = {m.group(1): ln for ln in P.BLE.read_text(encoding="utf-8").splitlines() if (m := re.match(r"\s+([A-Z_]+):\s+\[0x", ln))}
    assert "mm/s, mm/s, mrad/s" in lines["WALK"]
    assert [P.SCALE["WALK"][k] for k in ("vx", "vy", "wz")] == [(1e-3, "m/s"), (1e-3, "m/s"), (1e-3, "rad/s")]
    for name in ("GAZE", "JOINT_DEBUG", "STATE"):
        assert "0.01°" in lines[name], name
        assert all(v == (0.01, "deg") for v in P.SCALE[name].values()), name
    assert set(P.SCALE) <= set(lines)


def test_crc_and_pack_match_python(core):
    """CRC-16은 DYNAMIXEL 2.0과 같은 식(ROBOTIS 설명서의 핑 예 FF FF FD 00 01 03 00 01 → 0x4E19), 프레임 포장은 가짜 폰과 바이트까지 같다."""
    ping = bytes.fromhex("FFFFFD0001030001")
    assert P.crc16(ping) == 0x4E19 == core.L.fw2_proto_crc16(core._buf(ping), len(ping))
    rng = random.Random(1)
    out = (C.c_uint8 * 128)()
    for _ in range(200):
        pl = bytes(rng.randrange(256) for _ in range(rng.randrange(0, P.MAX_FRAME - 3)))
        typ, seq = rng.randrange(256), rng.randrange(65536)
        assert core.L.fw2_proto_crc16(core._buf(pl), len(pl)) == P.crc16(pl)
        n = core.L.fw2_proto_pack(out, typ, seq, core._buf(pl), len(pl))
        assert bytes(out[:n]) == P.wire(typ, seq, pl)


# ---- 모든 메시지가 양쪽으로

TO_BOARD = [  # (이름, 가짜 폰 부르기, 기대 값 — SI 단위)
    ("HEARTBEAT", lambda ph: ph.heartbeat(), {}),
    ("SET_MODE", lambda ph: ph.set_mode("WALK"), {"mode": P.MODES["WALK"]}),
    ("SET_MODE", lambda ph: ph.set_mode("OFF"), {"mode": 0}),
    ("WALK", lambda ph: ph.walk(0.2346, -0.0504, -1.2), {"vx": 0.2346, "vy": -0.0504, "wz": -1.2}),
    ("WALK", lambda ph: ph.walk(-0.15, 0.08, 0.5), {"vx": -0.15, "vy": 0.08, "wz": 0.5}),
    ("GAZE", lambda ph: ph.gaze(-35.27, 12.5, 90), {"pan": -35.27 * DEG, "tilt": 12.5 * DEG, "speed": 90}),
    ("GESTURE", lambda ph: ph.gesture("hug", 2, 150), {"id": P.GESTURE["hug"], "side": 2, "speed": 150}),
    ("STOP", lambda ph: ph.stop(1), {"level": 1}),
    ("JOINT_DEBUG", lambda ph: ph.joint_debug([(-1) ** j * 7.13 * j for j in range(20)]), {"q": [(-1) ** j * 7.13 * j * DEG for j in range(20)]}),
]
# 걷기 mm/s 한 칸 = 0.5e-3 안, 각 0.01° 한 칸의 반 + float 오차
TOL = {"vx": 0.5e-3, "vy": 0.5e-3, "wz": 0.5e-3, "pan": 0.5 * CDEG + 1e-6, "tilt": 0.5 * CDEG + 1e-6, "q": 0.5 * CDEG + 1e-6,
       "roll": 0.5 * CDEG + 1e-6, "pitch": 0.5 * CDEG + 1e-6, "neck_pan": 0.5 * CDEG + 1e-6, "neck_tilt": 0.5 * CDEG + 1e-6, "batt_v": 0.5e-3 + 1e-6}


def _close(got: dict, want: dict, name: str):
    assert set(got) == set(want), (name, got)
    for k, w in want.items():
        g = got[k]
        if isinstance(w, list):
            assert max(abs(a - b) for a, b in zip(g, w)) <= TOL[k], (name, k)
        elif k in TOL:
            assert abs(g - w) <= TOL[k], (name, k, g, w)
        else:
            assert g == w, (name, k, g, w)


@pytest.mark.parametrize("name,call,want", TO_BOARD, ids=[f"{n}{i}" for i, (n, *_r) in enumerate(TO_BOARD)])
def test_phone_to_core(core, name, call, want):
    """가짜 폰 → 코어: 받고, 코어의 decode_*가 SI 단위로 기대 값을 낸다. 코어가 같은 값을 encode하면 가짜 폰과 바이트까지 같다."""
    ph = P.Phone(seq=41)
    w = call(ph)
    core.feed(ph.take())
    got = core.poll_all()
    assert [(t, s) for t, s, _p in got] == [(P.MSG[name], 42)]
    assert len(got[0][2]) == P.S["messages"][name]["size"]
    _close(core.decode(name), want, name)
    for other in P.MSG:                                       # 다른 메시지의 decode는 받지 않는다
        if other != name:
            assert core.decode(other) is None, other
    core.L.fw2_proto_set_tx_seq(41)
    core.send(name, **want)
    assert core.take() == w


TO_PHONE = [
    ("STATE", {"mode": P.MODES["WALK"], "flags": P.FLAGS["PHONE"] | P.FLAGS["WALKING"] | P.FLAGS["HOT"], "batt_v": 7.413, "roll": -3.21 * DEG,
               "pitch": 1.07 * DEG, "neck_pan": 44.44 * DEG, "neck_tilt": -12.0 * DEG, "max_temp": 61, "max_temp_id": 9}),
    ("EVENT", {"code": P.EVENTS["GESTURE_DONE"], "arg": P.GESTURE["wave"] | (2 << 8)}),
    ("EVENT", {"code": P.EVENTS["SERVO_ERROR"], "arg": 0xFF14}),
    ("INFO", {"proto": P.VERSION, "fw_major": 2, "fw_minor": 0, "joints": 20, "gesture_hash": P.S["gesture_hash"]}),
]
PHONE_UNITS = {"roll": 1 / DEG, "pitch": 1 / DEG, "neck_pan": 1 / DEG, "neck_tilt": 1 / DEG}   # 가짜 폰은 각을 도로 낸다


@pytest.mark.parametrize("name,v", TO_PHONE, ids=[f"{n}{i}" for i, (n, _v) in enumerate(TO_PHONE)])
def test_core_to_phone(core, name, v):
    """코어 → 가짜 폰: 칸이 ble.yaml 단위(0.01° · mV)로 실려 가짜 폰이 같은 값을 읽는다. 같은 바이트를 코어에 되넣으면 decode_*도 같은 값."""
    core.send(name, **v)
    b = core.take()
    ph = P.Phone()
    got = ph.feed(b, t=1.5)
    assert len(got) == 1 and got[0]["name"] == name and got[0]["seq"] == 1 and got[0]["t"] == 1.5
    m = got[0]
    for k, w in v.items():
        if k == "batt_v":
            assert m["batt_mv"] == round(w * 1000)
        elif k in PHONE_UNITS:
            assert abs(m[k] - w * PHONE_UNITS[k]) <= 0.005 + 1e-9, k
        else:
            assert m[k] == w, k
    if name == "STATE":
        assert ph.states == [m]
    elif name == "EVENT":
        assert ph.events == [m] and m["event"] in P.EVENTS
        if m["event"] == "GESTURE_DONE":
            assert ph.gesture_results() == [(1.5, P.GESTURE["wave"], "aborted")]
    else:
        assert ph.info == m
    core.feed(b)
    assert len(core.poll_all()) == 1
    _close(core.decode(name), v, name)


def test_every_message_is_covered():
    assert {n for n, *_r in TO_BOARD} | {n for n, _v in TO_PHONE} == set(P.MSG)
    assert {n for n, m in P.S["messages"].items() if m["dir"] == "to_board"} == {n for n, *_r in TO_BOARD}


def test_values_saturate_and_round(core):
    """선 위 형을 넘는 값은 끝 값으로 자른다(코어와 가짜 폰이 같게), 반올림도 같다."""
    for name, v in [("WALK", {"vx": 40.0, "vy": -40.0, "wz": 0.0004999}), ("GAZE", {"pan": 400 * DEG, "tilt": -400 * DEG, "speed": 0})]:
        core.reset()
        core.send(name, **v)
        ph = P.Phone()
        ph.send(name, **({k: x / DEG if k in ("pan", "tilt") else x for k, x in v.items()}))
        assert core.take() == ph.take()
    i16 = P.decode("WALK", P.encode("WALK", vx=40.0, vy=-40.0))
    assert (round(i16["vx"] * 1000), round(i16["vy"] * 1000)) == (32767, -32768)


def test_gesture_with_id_only_and_short_payloads(core):
    """GESTURE는 v1처럼 id만 와도 받는다(side · speed 0). 다른 메시지는 payload가 모자라면 받지 않는다."""
    core.L.fw2_proto_load(P.MSG["GESTURE"], core._buf(b"\x04"), 1)
    assert core.decode("GESTURE") == {"id": 4, "side": 0, "speed": 0}
    for name, m in P.S["messages"].items():
        if m["size"] and name != "GESTURE":
            short = bytes(m["size"] - 1)
            core.L.fw2_proto_load(m["type"], core._buf(short), len(short))
            assert core.decode(name) is None, name
    longer = P.encode("WALK", vx=0.1) + b"\x99\x98"          # 길면 앞만 읽는다
    core.L.fw2_proto_load(P.MSG["WALK"], core._buf(longer), len(longer))
    assert abs(core.decode("WALK")["vx"] - 0.1) < 1e-6


# ---- 깨진 바이트 · 다시 맞추기

def _frames(n: int, seq0: int = 0) -> tuple:
    """여러 메시지를 섞은 프레임 n개(payload에 0xAA 0x55가 없게) → (바이트 목록, 기대 (type, seq))."""
    ph = P.Phone(seq=seq0)
    calls = [lambda: ph.heartbeat(), lambda: ph.walk(0.1, 0.02, -0.3), lambda: ph.gaze(10, -5, 60), lambda: ph.set_mode("STAND"),
             lambda: ph.gesture("wave", 1, 100), lambda: ph.stop(0), lambda: ph.joint_debug([3.0] * 20)]
    ws = [calls[i % len(calls)]() for i in range(n)]
    assert all(b"\xaa\x55" not in w[2:] for w in ws)
    return ws, [(w[4], w[5] | (w[6] << 8)) for w in ws]


def test_corrupted_crc_is_rejected_and_counted(core):
    """CRC가 틀린 프레임은 버리고 n_bad를 하나 센다 — 뒤의 프레임은 그대로 받는다. 판(version)이 틀려도 같다."""
    ws, want = _frames(4)
    bad = bytearray(ws[1])
    bad[-1] ^= 0x01
    core.feed(ws[0] + bytes(bad) + ws[2])
    got = core.poll_all()
    assert [(t, s) for t, s, _p in got] == [want[0], want[2]]
    assert core.counts()["bad"] == 1 and core.counts()["rx"] == 2
    body = bytearray(ws[3])                                   # payload 한 비트
    body[8] ^= 0x10
    core.feed(bytes(body))
    assert core.poll_all() == [] and core.counts()["bad"] == 2
    ph = P.Phone(seq=100)                                     # 판이 다르다(CRC는 맞음)
    fr = bytes([P.VERSION + 1, P.MSG["HEARTBEAT"], 101, 0])
    core.feed(P.SYNC + bytes([len(fr)]) + fr + P.crc16(fr).to_bytes(2, "little") + ph.heartbeat())
    assert [(t, s) for t, s, _p in core.poll_all()] == [(P.MSG["HEARTBEAT"], 101)]
    assert core.counts()["bad"] == 3


def test_resync_after_garbage(core):
    """프레임 사이에 쓰레기 바이트(0xAA · 0xAA 0x55 + 말이 안 되는 길이 · 무작위)를 끼워도 프레임을 모두 받는다."""
    rng = random.Random(5)
    ws, want = _frames(60)
    junk = [b"\x00\x13\xff", b"\xaa", b"\xaa\xaa", b"\xaa\x55\x02", b"\xaa\x55\xff\x01", b"\xaa\x55\x08\x01\x11"]
    stream = b""
    for w in ws:
        g = rng.choice(junk) if rng.random() < 0.5 else bytes(rng.randrange(256) for _ in range(rng.randrange(1, 30)))
        stream += g + w
    core.feed(stream)
    got = core.poll_all()
    assert [(t, s) for t, s, _p in got] == want
    c = core.counts()
    assert c["rx"] == 60 and c["skip"] > 0 and c["held"] == 0
    ph = P.Phone()                                            # 가짜 폰의 받는 쪽도 같은 쓰레기를 넘는다(seq 거르기는 없음)
    assert [(m["seq"]) for m in ph.feed(stream)] == [s for _t, s in want]


def test_resync_after_truncated_frame(core):
    """잘린 프레임 뒤의 온전한 프레임은 다음 바이트를 기다리지 않고 바로 받는다(잘린 것은 n_bad 하나)."""
    ws, want = _frames(7)
    for cut in range(1, len(ws[0])):
        core.reset()
        core.feed(ws[0][:cut] + ws[1])
        got = core.poll_all()
        assert [(t, s) for t, s, _p in got] == [want[1]], cut
        assert core.counts()["held"] == 0, cut
    core.reset()                                              # 긴 프레임(JOINT_DEBUG)이 잘리고 짧은 것들이 뒤에
    core.feed(ws[6][:20] + ws[0] + ws[1])
    assert [(t, s) for t, s, _p in core.poll_all()] == [want[0], want[1]]
    assert core.counts()["bad"] == 1


def test_split_at_every_byte_boundary(core):
    """프레임 넷을 이은 흐름을 모든 바이트 자리에서 둘로 나눠 넣어도, 한 번에 한 바이트씩 읽혀도 모두 받는다."""
    ws, want = _frames(4)
    stream = b"".join(ws)
    for k in range(len(stream) + 1):
        core.reset()
        core.feed(stream[:k])
        a = core.poll_all()
        core.feed(stream[k:])
        b = core.poll_all()
        assert [(t, s) for t, s, _p in a + b] == want, k
        assert core.counts()["bad"] == 0 and core.counts()["skip"] == 0
    for chunk in (1, 2, 3, 7):
        core.reset()
        core.L.fw2_proto_set_chunk(chunk)
        core.feed(stream)
        assert [(t, s) for t, s, _p in core.poll_all()] == want, chunk


def test_old_seq_is_dropped_until_forgotten(core):
    """이미 본 seq 이하는 버린다(n_old). seq는 0xFFFF → 0으로 넘어가도 이어진다. forget_seq(다시 연결) 뒤에는 처음부터 받는다."""
    ph = P.Phone(seq=0xFFFD)
    a, b, c = ph.heartbeat(), ph.heartbeat(), ph.heartbeat()   # 0xFFFE, 0xFFFF, 0
    core.feed(a + b + a + c)
    assert [s for _t, s, _p in core.poll_all()] == [0xFFFE, 0xFFFF, 0]
    assert core.counts()["old"] == 1
    core.feed(a)
    assert core.poll_all() == []
    core.L.fw2_proto_forget_seq()
    core.feed(a)
    assert [s for _t, s, _p in core.poll_all()] == [0xFFFE]


def test_phone_parser_counts_bad_frames():
    """가짜 폰의 받는 쪽: 깨진 프레임은 세고 버린다, 덜 온 것은 기다린다."""
    ph = P.Phone()
    good = P.wire(P.MSG["EVENT"], 7, P.encode("EVENT", code=P.EVENTS["FALLEN"], arg=3))
    bad = bytearray(good)
    bad[-2] ^= 0xFF
    assert ph.feed(bytes(bad) + good[:5]) == []
    assert ph.rx.n_bad == 1
    assert [m["event"] for m in ph.feed(good[5:])] == ["FALLEN"]
    assert ph.event_names() == ["FALLEN"]
