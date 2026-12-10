"""가짜 FEETECH 서보 버스(PC 시험) — 펌웨어(software/firmware/v2/core/scs.cpp)가 보낸 바이트를 받아 HD-1910 N개(기본 ID 1~20)를 흉내 내고 답 바이트를 돌려준다.

규약과 레지스터 표는 software/firmware/v2/hd1910.yaml에서 읽는다(실물 확인 전 — 고칠 곳은 그 파일). 서보의 움직임은 아직 붙이지 않는다:
- on_goal(id, steps): 목표 위치가 써질 때 부른다(부호 있는 걸음)
- providers['position' | 'speed' | 'load' | 'voltage' | 'temperature'](id) → 레지스터 단위 정수(걸음 · 50걸음/s 눈금 · 부하 눈금 · 0.1 V · °C)
  없으면 위치는 토크가 켜졌을 때 목표를 바로 따라가고, 나머지는 레지스터에 든 값.
시간: 바이트 하나 = 10비트(1 Mbps면 10 µs). 보낸 · 받은 바이트를 세고 그만큼 시계(self.t, 초)를 보낸다 — 제어 주기의 통신 시간 어림.
고장 넣기: drop(id) 답 하나 잃기 · corrupt(id) 답 하나의 체크섬 깨기 · offline(id) 아무것도 안 함 · need_ff(id) 머리 앞 0xFF가 더 있어야 들음 ·
wrong_id(id, 다른 id) 답의 ID 바꾸기 · error_bits[id] 답의 ERR 바이트 · echo 보낸 바이트가 되돌아옴(반이중).
전원: power(False, ids) 서보 전원을 끊는다(아무것도 듣지 않음) · power(True, ids) 다시 넣는다 — RAM 레지스터는 처음 값으로(토크 끔, 임시 P · D는
EEPROM 값에서 옮겨 옴), EEPROM(번호 · offset 등)은 남는다. ids를 안 주면 버스의 모든 서보.
ScsLib: 펌웨어의 Scs를 ctypes로 이 버스에 거는 얇은 감싸개.
"""
from __future__ import annotations

import ctypes as C
from pathlib import Path

import yaml

YAML = Path(__file__).resolve().parents[3] / "firmware" / "v2" / "hd1910.yaml"


def load_map(path: Path = YAML) -> dict:
    return yaml.safe_load(Path(path).read_text())


MAP = load_map()
PROTO = MAP["protocol"]
INST = PROTO["instructions"]
REGS = {r["name"]: r for r in MAP["registers"]}
BROADCAST = PROTO["broadcast_id"]
EEPROM_END = min(r["addr"] for r in MAP["registers"] if r["area"] == "ram")   # 이 주소 아래는 EEPROM(잠금을 풀어야 바뀐다 — 가정)


def checksum(body: bytes) -> int:
    return (~sum(body)) & 0xFF


def packet(sid: int, inst_or_err: int, params=b"", lead_ff: bool = False) -> bytes:
    """보내는 패킷이나 답 패킷(가운데 바이트가 명령 또는 ERR)."""
    body = bytes([sid, len(params) + 2, inst_or_err, *params])
    return (b"\xff" if lead_ff else b"") + b"\xff\xff" + body + bytes([checksum(body)])


def sm_decode(raw: int, sign_bit: int) -> int:
    s = 1 << sign_bit
    return -(raw & (s - 1)) if raw & s else raw & (s - 1)


def sm_encode(v: int, sign_bit: int) -> int:
    s = 1 << sign_bit
    return min(abs(int(v)), s - 1) | (s if v < 0 else 0)


def reg_encode(name: str, value: int) -> bytes:
    """레지스터 값 → 바이트(부호-크기, 낮은 바이트 먼저)."""
    r = REGS[name]
    raw = sm_encode(value, r["sign_bit"]) if r["sign_bit"] is not None else int(value) & ((1 << (8 * r["size"])) - 1)
    return raw.to_bytes(r["size"], PROTO["byte_order"])


def reg_decode(name: str, data: bytes) -> int:
    r = REGS[name]
    raw = int.from_bytes(bytes(data[:r["size"]]), PROTO["byte_order"])
    return sm_decode(raw, r["sign_bit"]) if r["sign_bit"] is not None else raw


class Servo:
    def __init__(self, sid: int):
        self.id = sid
        self.mem = bytearray(256)
        for r in MAP["registers"]:
            self.put(r["name"], r["default"])
        self.put("id", sid)
        self.encoder = self.get("present_position")   # 엔코더 값(위치 = 엔코더 − offset)

    def put(self, name, value):
        r = REGS[name]
        self.mem[r["addr"]:r["addr"] + r["size"]] = reg_encode(name, value)

    def get(self, name):
        r = REGS[name]
        return reg_decode(name, self.mem[r["addr"]:r["addr"] + r["size"]])


class FakeBus:
    def __init__(self, ids=range(1, 21), baud: int | None = None, return_delay_us: float = 10.0):
        self.servos = {i: Servo(i) for i in ids}
        self.baud = int(baud or PROTO["baud"])
        self.bits = PROTO["bits_per_byte"]
        self.return_delay_us = return_delay_us
        self.t = 0.0                    # 버스 시계(s)
        self.rx = []                    # 펌웨어가 읽을 바이트 [(도착 시각, 값)]
        self.inbuf = bytearray()
        self.bytes_tx = self.bytes_rx = 0
        self.log = []                   # (시각, 명령, ID, 머리 앞 0xFF 수) — 시험용
        self.on_goal = None             # (id, steps) → None
        self.providers = {}             # 'position' 등 → (id) → 정수
        # 고장
        self.offline, self.need_ff = set(), set()
        self.unpowered = set()         # 전원이 없는 서보(power)
        self.drops, self.corrupts, self.wrong = {}, {}, {}
        self.error_bits = {}
        self.echo = False
        self.cal_mid = PROTO["calibrate_mid_steps"]

    # ------------------------------------------------------------ 고장 넣기
    def drop(self, sid, n=1):
        self.drops[sid] = self.drops.get(sid, 0) + n

    def corrupt(self, sid, n=1):
        self.corrupts[sid] = self.corrupts.get(sid, 0) + n

    def wrong_id(self, sid, other, n=1):
        self.wrong[sid] = (other, n)

    def power(self, on: bool, ids=None):
        """서보 전원 스위치. 다시 켜면 RAM 레지스터가 처음 값으로 돌아간다(실물 서보와 같게 — 가정: 임시 P · D는 EEPROM 21 · 22 · 23에서 옮겨 온다)."""
        for i in (list(self.servos) if ids is None else [int(x) for x in ids]):
            s = self.servos.get(i)
            if s is None:
                continue
            if not on:
                self.unpowered.add(i)
            elif i in self.unpowered:
                self.unpowered.discard(i)
                for r in MAP["registers"]:
                    if r["area"] == "ram":
                        s.put(r["name"], r["default"])
                for ram, rom in (("kp_ram", "kp"), ("kd_ram", "kd"), ("ki_ram", "ki")):
                    s.put(ram, s.get(rom))

    # ------------------------------------------------------------ 시간
    def byte_s(self, n=1) -> float:
        return n * self.bits / self.baud

    def wire_bytes(self) -> int:
        return self.bytes_tx + self.bytes_rx

    # ------------------------------------------------------------ 펌웨어 쪽(HAL)
    def write(self, data: bytes):
        """펌웨어가 보낸 바이트. 다 보낸 시각에 서보들이 받는다."""
        t0 = self.t
        self.t += self.byte_s(len(data))
        self.bytes_tx += len(data)
        self.rx.clear()                 # 새 명령 앞에 남은 답은 버린다(펌웨어도 그렇게 한다)
        if self.echo:
            self.rx += [(t0 + self.byte_s(k + 1), x) for k, x in enumerate(data)]
        self.inbuf += data
        while True:
            pkt = self._take()
            if pkt is None:
                break
            self._handle(*pkt)

    def read(self, n: int, timeout_us: int) -> bytes:
        """timeout 안에 도착하는 바이트를 n개까지. 시계는 마지막 바이트의 도착 시각(없으면 timeout 끝)까지 간다."""
        lim = self.t + timeout_us * 1e-6
        out = bytearray()
        while self.rx and len(out) < n and self.rx[0][0] <= lim + 1e-12:
            t, b = self.rx.pop(0)
            out.append(b)
            self.t = max(self.t, t)
        if not out:
            self.t = max(self.t, lim)
        self.bytes_rx += len(out)
        return bytes(out)

    def micros(self) -> int:
        return int(round(self.t * 1e6)) & 0xFFFFFFFF

    # ------------------------------------------------------------ 패킷
    def _take(self):
        """inbuf에서 명령 패킷 하나 → (ID, 명령, 매개변수, 머리의 0xFF 수). 덜 왔으면 None. 깨진 패킷은 ID 0xFF(아무도 안 답함)."""
        b = self.inbuf
        i = b.find(b"\xff\xff")
        if i < 0:
            del b[:max(0, len(b) - 1)]
            return None
        j = i
        while j < len(b) and b[j] == 0xFF:
            j += 1
        if len(b) < j + 2:
            return None
        nff, ln = j - i, b[j + 1]
        end = j + 2 + ln
        if len(b) < end:
            return None
        body = bytes(b[j:end - 1])
        ok = ln >= 2 and checksum(body) == b[end - 1]
        del b[:end]
        if not ok:
            return (0xFF, 0, b"", nff)
        return body[0], body[2], body[3:], nff

    def _reply(self, s: Servo, err=0, data=b"", t0=None) -> float:
        """서보 s의 답을 줄에 넣는다 → 다 보낸 시각."""
        t = (self.t if t0 is None else t0) + self.return_delay_us * 1e-6
        if self.drops.get(s.id, 0) > 0:
            self.drops[s.id] -= 1
            return t
        sid = s.id
        if s.id in self.wrong and self.wrong[s.id][1] > 0:
            other, n = self.wrong[s.id]
            self.wrong[s.id] = (other, n - 1)
            sid = other
        pkt = bytearray(packet(sid, err | self.error_bits.get(s.id, 0), bytes(data)))
        if self.corrupts.get(s.id, 0) > 0:
            self.corrupts[s.id] -= 1
            pkt[-1] ^= 0x5A
        for k, x in enumerate(pkt):
            self.rx.append((t + self.byte_s(k + 1), x))
        return t + self.byte_s(len(pkt))

    def _hears(self, sid, nff):
        s = self.servos.get(sid)
        if s is None or sid in self.offline or sid in self.unpowered:
            return None
        if sid in self.need_ff and nff < 3:
            return None
        return s

    def _targets(self, sid, nff):
        ids = list(self.servos) if sid == BROADCAST else [sid]
        return [s for s in (self._hears(i, nff) for i in ids) if s is not None]

    def _refresh(self, s: Servo):
        """읽기 전에 현재 값을 채운다(공급자가 있으면 그 값)."""
        p = self.providers
        if "position" in p:
            s.put("present_position", p["position"](s.id))
        for key, name in (("speed", "present_speed"), ("load", "present_load"), ("voltage", "present_voltage"),
                          ("temperature", "present_temperature")):
            if key in p:
                s.put(name, p[key](s.id))

    def _write_reg(self, s: Servo, addr: int, data: bytes):
        if addr < EEPROM_END and s.get("lock"):
            return                                   # 잠긴 EEPROM — 바뀌지 않는다(가정)
        old_id = s.id
        s.mem[addr:addr + len(data)] = data
        goal = REGS["goal_position"]["addr"]
        if addr <= goal < addr + len(data) - 1:
            steps = s.get("goal_position")
            if self.on_goal:
                self.on_goal(s.id, steps)
            if "position" not in self.providers and s.get("torque_enable"):
                s.put("present_position", steps)
        new_id = s.get("id")
        if new_id != old_id and new_id not in self.servos:
            del self.servos[old_id]
            s.id = new_id
            self.servos[new_id] = s

    def _calibrate(self, s: Servo, target: int):
        """지금 자세가 target으로 읽히게 offset을 고친다(위치 = 엔코더 − offset)."""
        pos = s.get("present_position")
        enc = pos + s.get("offset")
        off = ((enc - target + 2048) % 4096) - 2048
        s.put("offset", off)
        s.put("present_position", (enc - off) % 4096)

    def _handle(self, sid, inst, p, nff):
        if len(self.log) < 4096:
            self.log.append((self.t, inst, sid, nff))
        live = self._targets(sid, nff)
        unicast = sid != BROADCAST
        if inst == INST["ping"]:
            for s in live[:1] if unicast else []:
                self._reply(s)
        elif inst == INST["read"] and len(p) == 2:
            addr, n = p
            for s in live[:1] if unicast else []:
                self._refresh(s)
                if addr + n <= len(s.mem):
                    self._reply(s, 0, s.mem[addr:addr + n])
        elif inst == INST["write"] and len(p) >= 2:
            for s in live:
                self._write_reg(s, p[0], bytes(p[1:]))
                if unicast:
                    self._reply(s)
        elif inst == INST["calibrate"] and len(p) in (0, 2) and unicast:
            for s in live[:1]:
                self._calibrate(s, self.cal_mid if not p else p[0] | (p[1] << 8))
                self._reply(s)
        elif inst == INST["sync_write"] and sid == BROADCAST and len(p) >= 2:
            addr, n = p[0], p[1]
            rows = p[2:]
            for k in range(0, len(rows) - n, n + 1):
                s = self._hears(rows[k], nff)
                if s is not None:
                    self._write_reg(s, addr, bytes(rows[k + 1:k + 1 + n]))
        elif inst == INST["sync_read"] and sid == BROADCAST and len(p) >= 3:
            addr, n = p[0], p[1]
            t = self.t
            for i in p[2:]:                          # 목록 순서로 차례차례(빠진 서보는 자리 없이 건너뜀 — 실물에서 확인할 것)
                s = self._hears(i, nff)
                if s is None:
                    continue
                self._refresh(s)
                t = self._reply(s, 0, s.mem[addr:addr + n], t0=t)


# ------------------------------------------------------------ 펌웨어 감싸개
U8P = C.POINTER(C.c_uint8)


class HalCallbacks(C.Structure):
    _fields_ = [("micros", C.CFUNCTYPE(C.c_uint32)), ("bus_write", C.CFUNCTYPE(None, U8P, C.c_uint16)),
                ("bus_read", C.CFUNCTYPE(C.c_uint16, U8P, C.c_uint16, C.c_uint32))]


class ScsLib:
    """펌웨어의 서보 버스 층(Scs)을 가짜 버스에 건다. 반환 코드는 scs.h의 SCS_*(0 = 됨)."""

    COUNTERS = ("tx", "rx", "timeout", "checksum", "wrong_id", "bad", "echo")

    def __init__(self, so_path):
        L = self.L = C.CDLL(str(so_path))
        L.fw2_scs_reg.restype = C.c_char_p
        L.fw2_scs_sm_decode.restype = C.c_int32
        L.fw2_scs_sm_decode.argtypes = [C.c_uint16, C.c_uint8]
        L.fw2_scs_sm_encode.restype = C.c_uint16
        L.fw2_scs_sm_encode.argtypes = [C.c_int32, C.c_uint8]
        L.fw2_scs_build.restype = C.c_uint16
        L.fw2_scs_last_err.restype = C.c_uint8
        L.fw2_scs_calibrate.argtypes = [C.c_uint8, C.c_int32, U8P]
        L.fw2_scs_config.argtypes = [C.c_uint32, C.c_uint32, C.c_int, C.c_int]
        self.bus = None

    def attach(self, bus: FakeBus, reply_timeout_us=None, lead_ff=True, retries=1):
        self.bus = bus

        def bus_write(p, n):
            bus.write(bytes(p[:n]))

        def bus_read(p, n, timeout):
            d = bus.read(n, timeout)
            for i, x in enumerate(d):
                p[i] = x
            return len(d)

        F = dict(HalCallbacks._fields_)
        self._keep = HalCallbacks(F["micros"](bus.micros), F["bus_write"](bus_write), F["bus_read"](bus_read))
        self.L.fw2_scs_hal_set(C.byref(self._keep))
        self.config(reply_timeout_us=reply_timeout_us, lead_ff=lead_ff, retries=retries)
        self.L.fw2_scs_reset_counters()

    def config(self, reply_timeout_us=None, lead_ff=True, retries=1):
        self.L.fw2_scs_config(self.bus.baud, int(reply_timeout_us or PROTO["reply_timeout_us"]), int(lead_ff), int(retries))

    # 명령
    def ping(self, sid):
        e = C.c_uint8(0)
        return self.L.fw2_scs_ping(sid, C.byref(e)), e.value

    def read(self, sid, addr, n):
        out, e = (C.c_uint8 * n)(), C.c_uint8(0)
        rc = self.L.fw2_scs_read(sid, addr, n, out, C.byref(e))
        return rc, bytes(out), e.value

    def write(self, sid, addr, data: bytes):
        e = C.c_uint8(0)
        return self.L.fw2_scs_write(sid, addr, (C.c_uint8 * len(data))(*data), len(data), C.byref(e)), e.value

    def sync_write(self, addr, rows: dict):
        """rows = {id: 바이트}(모두 같은 길이)."""
        ids = list(rows)
        n = len(next(iter(rows.values())))
        data = b"".join(bytes(rows[i]) for i in ids)
        return self.L.fw2_scs_sync_write(addr, n, (C.c_uint8 * len(ids))(*ids), (C.c_uint8 * len(data))(*data), len(ids))

    def sync_read(self, addr, n, ids):
        """→ (답한 수, {id: 바이트 — 답한 서보만})."""
        k = len(ids)
        out, ok = (C.c_uint8 * (k * n))(), (C.c_uint8 * k)()
        rc = self.L.fw2_scs_sync_read(addr, n, (C.c_uint8 * k)(*ids), k, out, ok)
        raw = bytes(out)
        return rc, {i: raw[j * n:(j + 1) * n] for j, i in enumerate(ids) if ok[j]}

    def calibrate(self, sid, target=-1):
        e = C.c_uint8(0)
        return self.L.fw2_scs_calibrate(sid, target, C.byref(e)), e.value

    def counters(self) -> dict:
        a = (C.c_uint32 * 7)()
        self.L.fw2_scs_counters(a)
        return dict(zip(self.COUNTERS, a))

    def reset_counters(self):
        self.L.fw2_scs_reset_counters()

    def last_err(self, sid) -> int:
        return self.L.fw2_scs_last_err(sid)

    # 시험용
    def build(self, sid, inst, params=b"", lead_ff=False) -> bytes:
        out = (C.c_uint8 * (len(params) + 8))()
        n = self.L.fw2_scs_build(out, sid, inst, (C.c_uint8 * max(1, len(params)))(*params), len(params), int(lead_ff))
        return bytes(out[:n])

    def regs(self) -> list:
        res = []
        for i in range(self.L.fw2_scs_nregs()):
            a, s, b = C.c_uint8(), C.c_uint8(), C.c_int8()
            name = self.L.fw2_scs_reg(i, C.byref(a), C.byref(s), C.byref(b)).decode()
            res.append((name, a.value, s.value, None if b.value < 0 else b.value))
        return res
