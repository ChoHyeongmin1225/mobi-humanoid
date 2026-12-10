"""HD-1910 버스 하나 — 같은 함수로 실물(USB 어댑터)과 가짜(드라이런)를 다룬다.

| 층 | 무엇 |
| --- | --- |
| `Hd1910` | 명령(핑 · 읽기 · 쓰기 · 가운데 맞추기 · 상태 묶음). 패킷과 레지스터 변환은 `sim.v2.fw.bus`(펌웨어 시험과 같은 파이썬 규약 코드 — hd1910.yaml을 읽는다) |
| `SerialPort` | 실물: 반이중 USB 어댑터. 보낸 바이트가 되돌아오면(에코) 알아서 떼어 낸다. pyserial은 열 때만 읽는다 |
| `DryPort` | 가짜: `FakeBus`(바이트 단위 흉내) + `fake.SimServo`(학습 모델과 같은 움직임). 시계도 가짜라 기다림이 즉시 끝난다 |

시각은 늘 `port.now()`(초)로 잰다 — 실물은 `time.monotonic`, 가짜는 버스 시계.
실물로 확인한 것은 없다(hd1910.yaml `verified: false`).
"""
from __future__ import annotations

import time

from bench.hd1910.fake import RAD, SimServo, Truth
from sim.v2.fw.bus import BROADCAST, INST, MAP, PROTO, REGS, FakeBus, checksum, packet, reg_decode, reg_encode

BAUDS = [1_000_000, 500_000, 250_000, 128_000, 115_200, 76_800, 57_600, 38_400]   # baud 레지스터(6) 0~7 — hd1910.yaml 주석(jerrycheng)
STATE = MAP["blocks"]["state_full"]


class BusError(IOError):
    pass


# ------------------------------------------------------------ 답 패킷 풀기
def strip_echo(buf: bytes, sent: bytes) -> bytes | None:
    """buf가 보낸 패킷(의 앞부분)으로 시작하면 떼어 낸다. 아직 덜 왔으면 None."""
    if buf.startswith(sent):
        return buf[len(sent):]
    if len(buf) < len(sent) and sent.startswith(buf) and buf:
        return None
    return buf


def parse_reply(buf: bytes):
    """답 하나 → (ID, ERR, 데이터). 덜 왔으면 None, 체크섬이 틀리면 BusError. 머리 뒤의 0xFF가 더 있어도 건너뛴다."""
    i = buf.find(b"\xff\xff")
    if i < 0:
        return None
    j = i
    while j < len(buf) and buf[j] == 0xFF:
        j += 1
    if len(buf) < j + 2:
        return None
    ln = buf[j + 1]
    end = j + 2 + ln
    if len(buf) < end:
        return None
    body = bytes(buf[j:end - 1])
    if ln < 2 or checksum(body) != buf[end - 1]:
        raise BusError("체크섬 틀림")
    return body[0], body[2], body[3:]


# ------------------------------------------------------------ 실물
class SerialPort:
    dry = False

    def __init__(self, device: str, baud: int = PROTO["baud"]):
        import serial                                        # pyserial — 실물에서만
        self.ser = serial.Serial(device, baud, timeout=0.001)
        self.baud = baud
        self.echo_seen = False

    def now(self) -> float:
        return time.monotonic()

    def sleep(self, s: float):
        time.sleep(max(0.0, s))

    def set_baud(self, bps: int):
        self.ser.baudrate = int(bps)
        self.baud = int(bps)
        time.sleep(0.02)

    def close(self):
        self.ser.close()

    def rig(self, **_):
        """가짜에서만 쓴다(실물은 사람이 준비한다)."""

    def observe(self, key: str, **_):
        return None

    def xfer(self, pkt: bytes, expect: bool, timeout_s: float):
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        self.ser.flush()
        if not expect:
            return None
        buf, t0 = b"", time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            buf += self.ser.read(max(1, self.ser.in_waiting))
            rest = strip_echo(buf, pkt)
            if rest is None:
                continue
            if rest is not buf:
                self.echo_seen = True
            r = parse_reply(rest)
            if r:
                return r
        return None


# ------------------------------------------------------------ 가짜
class DryPort:
    """FakeBus + 서보 움직임. ids의 서보가 모두 같은 참값(truth)을 갖는다."""
    dry = True

    def __init__(self, ids=(1,), truth: Truth | None = None, baud: int = PROTO["baud"], echo: bool = False):
        self.truth = truth or Truth()
        self.bus = FakeBus(ids=list(ids))
        self.bus.echo = echo
        self.bus.cal_mid = self.truth.cal_mid
        self.baud = baud
        self.sim = {i: SimServo(self.truth, enc=2048.0) for i in ids}
        for i, s in self.bus.servos.items():
            s._sim_key = i                                   # ID를 바꿔도 같은 움직임
        self.bus.on_goal = self._on_goal
        self.bus.providers = {"position": self._pos, "speed": self._speed, "load": self._load,
                              "voltage": lambda i: int(round(self.sim_of(i).volts() * 10)),
                              "temperature": lambda i: int(round(self.sim_of(i).temp))}
        self.echo_seen = False

    def sim_of(self, sid: int) -> SimServo:
        """ID가 바뀐 서보도 같은 움직임을 쓴다(FakeBus 안의 Servo 객체로 찾는다)."""
        return self.sim[self.bus.servos[sid]._sim_key]

    # ---- 레지스터 ← 움직임
    def _offset(self, sid):
        return self.bus.servos[sid].get("offset")

    def _pos(self, sid):
        return int(round(self.sim_of(sid).enc - self._offset(sid))) % 4096

    def _speed(self, sid):
        m = self.sim_of(sid)
        return int(round(self.truth.speed_sign * m.w / RAD / 50.0))

    def _load(self, sid):
        m = self.sim_of(sid)
        return int(round(max(-1.0, min(1.0, m.duty())) * self.truth.load_full)) if m.torque_on else 0

    def _on_goal(self, sid, steps):
        m = self.sim_of(sid)
        m.command(self.bus.t, steps + self._offset(sid))

    def _sync(self):
        """레지스터에서 토크 · P를 읽어 움직임에 넣고, 움직임을 버스 시각까지 보낸다."""
        for sid, s in self.bus.servos.items():
            m = self.sim_of(sid)
            m.p_gain = s.get("kp_ram")
            m.set_torque(bool(s.get("torque_enable")), s.get("goal_position") + s.get("offset"))
            m.advance(self.bus.t)
            s.put("present_position", self._pos(sid))
            s.put("present_current", int(round(m.current_a() * 1000 / self.truth.current_ma)) if m.torque_on else 0)
            s.put("moving", 1 if abs(m.w) > 0.05 else 0)

    # ---- 공통 함수
    def now(self) -> float:
        return self.bus.t

    def sleep(self, s: float):
        self.bus.t += max(0.0, s)
        self._sync()

    def set_baud(self, bps: int):
        self.baud = int(bps)

    def close(self):
        pass

    def rig(self, sid: int = None, **kw):
        """사람이 하는 준비를 흉내: supply_v=전원 V · lever=dict(g0, j, q_h, up) · lever=None · j_extra=kg·m² · enc=손으로 돌린 자리."""
        self._sync()
        for i in ([sid] if sid is not None else list(self.bus.servos)):
            m = self.sim_of(i)
            if "supply_v" in kw:
                self.truth.supply_v = float(kw["supply_v"])
            if "lever" in kw:
                m.lever = kw["lever"]
            if "j_extra" in kw:
                m.j_extra = float(kw["j_extra"])
            if "enc" in kw:
                m.enc, m.w = float(kw["enc"]), 0.0

    def observe(self, key: str, sid: int = 1, **kw):
        """사람의 눈 — 드라이런에서 질문의 답을 움직임에서 꺼낸다."""
        m = self.sim_of(sid)
        if key == "horn_turn":                               # kw: before = 움직이기 전의 위치(걸음)
            d = self._pos(sid) - kw["before"]
            if abs(d) < 5:
                return "x"
            ccw = (d > 0) == self.truth.ccw_positive
            return "c" if ccw else "w"
        if key == "supply_v":
            return f"{m.volts():.2f}"
        return ""

    def xfer(self, pkt: bytes, expect: bool, timeout_s: float):
        bus = self.bus
        bus.offline = {i for i, s in bus.servos.items() if BAUDS[min(s.get("baud"), len(BAUDS) - 1)] != self.baud}
        bus.baud = self.baud
        bus.t += self.truth.usb_ms * 5e-4
        self._sync()
        bus.write(pkt)
        if not expect:
            bus.t += self.truth.usb_ms * 5e-4
            return None
        data = bus.read(1024, int(timeout_s * 1e6))
        bus.t += self.truth.usb_ms * 5e-4
        rest = strip_echo(data, pkt)
        if rest is not None and rest is not data:
            self.echo_seen = True
        try:
            return parse_reply(rest or b"")
        except BusError:
            return None


# ------------------------------------------------------------ 명령
class Hd1910:
    """서보 명령. 실패하면 BusError. 마지막 시도에는 머리 앞 0xFF를 하나 더 붙인다(hd1910.yaml extra_lead_ff)."""

    def __init__(self, port, retries: int = 2, timeout_s: float | None = None):
        self.port = port
        self.retries = retries
        self.timeout_s = timeout_s or PROTO["reply_timeout_us"] * 1e-6
        self.last_err = {}

    def _ask(self, sid, inst, params=b"", expect=True):
        for k in range(self.retries + 1):
            lead = PROTO.get("extra_lead_ff") and k == self.retries and k > 0
            try:
                r = self.port.xfer(packet(sid, inst, bytes(params), lead_ff=bool(lead)), expect and sid != BROADCAST, self.timeout_s)
            except BusError:
                r = None
            if not expect or sid == BROADCAST:
                return None
            if r is not None and r[0] == sid:
                self.last_err[sid] = r[1]
                return r
        raise BusError(f"ID {sid} 답 없음(명령 0x{inst:02X})")

    # 기본 명령
    def ping(self, sid: int, tries: int | None = None) -> bool:
        old = self.retries
        if tries is not None:
            self.retries = tries
        try:
            self._ask(sid, INST["ping"])
            return True
        except BusError:
            return False
        finally:
            self.retries = old

    def read_raw(self, sid: int, addr: int, n: int) -> bytes:
        _, _, d = self._ask(sid, INST["read"], bytes([addr, n]))
        if len(d) != n:
            raise BusError(f"ID {sid} 읽기 길이 {len(d)} ≠ {n}")
        return d

    def write_raw(self, sid: int, addr: int, data: bytes, reply: bool = True):
        self._ask(sid, INST["write"], bytes([addr, *data]), expect=reply)

    def get(self, sid: int, name: str) -> int:
        r = REGS[name]
        return reg_decode(name, self.read_raw(sid, r["addr"], r["size"]))

    def put(self, sid: int, name: str, value: int):
        self.write_raw(sid, REGS[name]["addr"], reg_encode(name, value))

    def calibrate(self, sid: int, target: int | None = None):
        p = b"" if target is None else bytes([target & 0xFF, (target >> 8) & 0xFF])
        self._ask(sid, INST["calibrate"], p)

    # 편의
    def unlock(self, sid):
        self.put(sid, "lock", 0)

    def lock(self, sid):
        self.put(sid, "lock", 1)

    def torque(self, sid, on: bool):
        self.put(sid, "torque_enable", 1 if on else 0)

    def goal(self, sid, steps: int, reply: bool = False):
        """42..47 = 위치, 0, 0(펌웨어 · runtime과 같게). 답을 기다리지 않으면 쓰기 시간만 든다."""
        self.write_raw(sid, REGS["goal_position"]["addr"], reg_encode("goal_position", int(steps)) + bytes(4), reply=reply)

    def hold_here(self, sid, p_gain: int) -> int:
        """지금 자리를 목표로 두고 P를 쓴 뒤 토크를 켠다 → 그 자리(걸음)."""
        pos = self.get(sid, "present_position")
        self.goal(sid, pos, reply=True)
        self.put(sid, "kp_ram", p_gain)
        self.torque(sid, True)
        return pos

    def state(self, sid: int) -> dict:
        """56..70 묶음 한 번 읽기 → 값(레지스터 단위) + 't'(주고받기 가운데 시각)."""
        t0 = self.port.now()
        d = self.read_raw(sid, STATE["addr"], STATE["size"])
        t1 = self.port.now()
        out = {"t": 0.5 * (t0 + t1), "dt": t1 - t0}
        for name, r in REGS.items():
            k = r["addr"] - STATE["addr"]
            if 0 <= k and k + r["size"] <= STATE["size"]:
                out[name] = reg_decode(name, d[k:k + r["size"]])
        return out


def open_port(args, ids=None):
    """인자(--dry-run · --port · --baud · --dry-truth · --dry-ids)로 포트를 연다 → (포트, Hd1910)."""
    if args.dry_run:
        truth = Truth.parse(getattr(args, "dry_truth", None))
        ids = ids or getattr(args, "dry_ids_list", None) or [getattr(args, "id", 1) or 1]
        port = DryPort(ids=ids, truth=truth, baud=args.baud, echo=getattr(args, "dry_echo", False))
        default_ms = PROTO["reply_timeout_us"] / 1000
    else:
        if not args.port:
            raise SystemExit("--port가 필요하다(예: 리눅스 /dev/ttyUSB0 · 맥 /dev/cu.usbserial-…). 하드웨어 없이 보려면 --dry-run")
        port = SerialPort(args.port, args.baud)
        default_ms = 30.0                                    # USB 어댑터는 받은 바이트를 모아 보낸다(FTDI 기본 16 ms) — 서보의 6 ms보다 넉넉히
    ms = getattr(args, "timeout_ms", None) or default_ms
    return port, Hd1910(port, timeout_s=ms / 1000)
