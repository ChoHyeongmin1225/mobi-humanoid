"""벤치 시험용 서보 버스(파이썬 표준 라이브러리 + pyserial만).

- Feetech STS(ST3215·ST3215-HS): 0xFF 0xFF ID LEN INST P… CHK, 체크섬 = ~(ID+LEN+INST+ΣP) & 0xFF, 리틀 엔디언,
  부호는 '부호 비트'(위치·속도 bit15, 하중 bit10). 기본 1 Mbps. Waveshare Bus Servo Adapter (A)가 방향을 알아서 바꾼다.
- Dynamixel Protocol 2.0(XL430): 0xFF 0xFF 0xFD 0x00 ID LEN(2) INST P… CRC16(0x8005), 바이트 채우기, 2의 보수.
- FakeBus: 하드웨어 없이 스크립트를 돌려 보는 가짜 서보(온도가 I²로 오르고, 1차 지연으로 목표를 따라감).

레지스터는 모델 표(MODELS)에서 이름으로 읽고 쓴다. 단위 변환은 read_state()가 한다: 각 deg, 속도 rpm(위치로 계산),
전압 V, 온도 °C, 전류 A(Feetech만), 하중 %(PWM 비율 — 토크가 아니다).
"""
from __future__ import annotations

import math
import time

# ---------------------------------------------------------------- 모델 표
# (주소, 바이트 수, 부호 방식): 부호 방식 None = 부호 없음, ("bit", n) = n번 비트가 부호, "twos" = 2의 보수
MODELS = {
    "sts3215": {
        "proto": "feetech", "steps": 4096, "baud": 1_000_000,
        "regs": {
            "id": (5, 1, None), "baud": (6, 1, None), "min_angle": (9, 2, None), "max_angle": (11, 2, None),
            "max_temp": (13, 1, None), "max_volt": (14, 1, None), "min_volt": (15, 1, None), "max_torque": (16, 2, None),
            "p_gain": (21, 1, None), "d_gain": (22, 1, None), "i_gain": (23, 1, None), "protect_current": (28, 2, None),
            "mode": (33, 1, None), "torque_enable": (40, 1, None), "acc": (41, 1, None),
            "goal_pos": (42, 2, ("bit", 15)), "goal_pwm": (44, 2, ("bit", 10)), "goal_speed": (46, 2, ("bit", 15)),
            "torque_limit": (48, 2, None), "lock": (55, 1, None),
            "pos": (56, 2, ("bit", 15)), "speed": (58, 2, ("bit", 15)), "load": (60, 2, ("bit", 10)),
            "volt": (62, 1, None), "temp": (63, 1, None), "status": (65, 1, None), "moving": (66, 1, None),
            "current": (69, 2, ("bit", 15)),
        },
        "units": {"volt": 0.1, "load_pct": 0.1, "current_a": 0.0065},
        "modes": {"position": 0, "wheel": 1, "pwm": 2},
        "stall_ref": (2.94, 12.0), "no_load_ref": (45.0, 12.0),
    },
    "xl430": {
        "proto": "dxl2", "steps": 4096, "baud": 57_600,
        "regs": {
            "id": (7, 1, None), "baud": (8, 1, None), "mode": (11, 1, None), "temp_limit": (31, 1, None),
            "max_volt": (32, 2, None), "min_volt": (34, 2, None), "pwm_limit": (36, 2, None), "vel_limit": (44, 4, None),
            "torque_enable": (64, 1, None), "d_gain": (80, 2, None), "i_gain": (82, 2, None), "p_gain": (84, 2, None),
            "goal_pwm": (100, 2, "twos"), "goal_vel": (104, 4, "twos"), "prof_acc": (108, 4, None), "prof_vel": (112, 4, None),
            "goal_pos": (116, 4, "twos"), "moving": (122, 1, None), "pwm": (124, 2, "twos"), "load": (126, 2, "twos"),
            "vel": (128, 4, "twos"), "pos": (132, 4, "twos"), "volt": (144, 2, None), "temp": (146, 1, None),
            "hw_error": (70, 1, None),
        },
        "units": {"volt": 0.1, "load_pct": 0.1, "vel_rpm": 0.229, "pwm_full": 885},
        "modes": {"velocity": 1, "position": 3, "pwm": 16},
        "stall_ref": (1.4, 11.1), "no_load_ref": (57.0, 11.1),
    },
}
MODELS["sts3215hs"] = dict(MODELS["sts3215"], stall_ref=(1.96, 12.0), no_load_ref=(106.0, 12.0))


def to_raw(v: int, size: int, sign) -> int:
    if sign is None:
        return int(v) & ((1 << (8 * size)) - 1)
    if sign == "twos":
        return int(v) & ((1 << (8 * size)) - 1)
    bit = sign[1]
    return (abs(int(v)) & ((1 << bit) - 1)) | ((1 << bit) if v < 0 else 0)


def from_raw(raw: int, size: int, sign) -> int:
    if sign is None:
        return raw
    if sign == "twos":
        top = 1 << (8 * size - 1)
        return raw - (1 << (8 * size)) if raw & top else raw
    bit = sign[1]
    mag = raw & ((1 << bit) - 1)
    return -mag if raw & (1 << bit) else mag


def le_bytes(v: int, size: int) -> list:
    return [(v >> (8 * i)) & 0xFF for i in range(size)]


def le_int(b) -> int:
    return sum(x << (8 * i) for i, x in enumerate(b))


# ---------------------------------------------------------------- Feetech
def fee_checksum(body) -> int:
    return (~sum(body)) & 0xFF


def fee_packet(sid: int, inst: int, params=()) -> bytes:
    body = [sid, len(params) + 2, inst, *params]
    return bytes([0xFF, 0xFF, *body, fee_checksum(body)])


def fee_parse(buf: bytes):
    """상태 패킷 하나 → (ID, 오류, 매개변수) 또는 None(덜 옴·깨짐)."""
    i = buf.find(b"\xff\xff")
    if i < 0 or len(buf) < i + 6:
        return None
    sid, ln = buf[i + 2], buf[i + 3]
    end = i + 4 + ln
    if len(buf) < end:
        return None
    body = list(buf[i + 2:end - 1])
    if fee_checksum(body) != buf[end - 1]:
        raise IOError("Feetech 체크섬 틀림")
    return sid, buf[i + 4], bytes(buf[i + 5:end - 1])


# ---------------------------------------------------------------- Dynamixel 2.0
def crc16(data) -> int:
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _stuff(params) -> list:
    out = []
    for b in params:
        out.append(b)
        if len(out) >= 3 and out[-3:] == [0xFF, 0xFF, 0xFD]:
            out.append(0xFD)
    return out


def dxl_packet(sid: int, inst: int, params=()) -> bytes:
    p = _stuff(list(params))
    ln = len(p) + 3
    head = [0xFF, 0xFF, 0xFD, 0x00, sid, ln & 0xFF, ln >> 8, inst, *p]
    c = crc16(head)
    return bytes(head + [c & 0xFF, c >> 8])


def dxl_parse(buf: bytes):
    i = buf.find(b"\xff\xff\xfd\x00")
    if i < 0 or len(buf) < i + 11:
        return None
    ln = buf[i + 5] | (buf[i + 6] << 8)
    end = i + 7 + ln
    if len(buf) < end:
        return None
    pkt = buf[i:end]
    if crc16(pkt[:-2]) != (pkt[-2] | (pkt[-1] << 8)):
        raise IOError("Dynamixel CRC 틀림")
    raw = list(pkt[9:-2])
    params, k = [], 0
    while k < len(raw):                       # 채운 0xFD 빼기
        params.append(raw[k])
        if len(params) >= 3 and params[-3:] == [0xFF, 0xFF, 0xFD] and k + 1 < len(raw) and raw[k + 1] == 0xFD:
            k += 1
        k += 1
    return pkt[4], pkt[8], bytes(params)


# ---------------------------------------------------------------- 버스
class Bus:
    """시리얼 버스 하나(서보 한 종류). 반이중 어댑터가 보낸 바이트를 되돌려 주면 echo=True."""

    def __init__(self, model: str, port: str, baud: int | None = None, timeout=0.05, echo=False, fake=False):
        self.model = MODELS[model]
        self.name = model
        self.echo = echo
        self.fake = FakeServo(self.model) if fake else None
        if not fake:
            import serial                       # pyserial
            self.ser = serial.Serial(port, baud or self.model["baud"], timeout=timeout)
        self.t_last = time.monotonic()

    def close(self):
        if not self.fake:
            self.ser.close()

    def _xfer(self, pkt: bytes, expect: bool):
        if self.fake:
            return self.fake.handle(pkt, self.model["proto"])
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        if self.echo:
            self.ser.read(len(pkt))
        if not expect:
            return None
        buf = b""
        t0 = time.monotonic()
        parse = fee_parse if self.model["proto"] == "feetech" else dxl_parse
        while time.monotonic() - t0 < 0.1:
            buf += self.ser.read(64)
            r = parse(buf)
            if r:
                return r
        raise TimeoutError("서보 응답 없음(ID·통신 속도·전원 확인)")

    def ping(self, sid: int) -> bool:
        try:
            if self.model["proto"] == "feetech":
                self._xfer(fee_packet(sid, 0x01), True)
            else:
                self._xfer(dxl_packet(sid, 0x01), True)
            return True
        except (TimeoutError, IOError):
            return False

    def read(self, sid: int, name: str) -> int:
        addr, size, sign = self.model["regs"][name]
        if self.model["proto"] == "feetech":
            _, err, p = self._xfer(fee_packet(sid, 0x02, (addr, size)), True)
        else:
            _, err, p = self._xfer(dxl_packet(sid, 0x02, (*le_bytes(addr, 2), *le_bytes(size, 2))), True)
        if self.model["proto"] == "dxl2" and err & 0x7F:
            raise IOError(f"서보 오류 0x{err:02x}")
        return from_raw(le_int(p[:size]), size, sign)

    def write(self, sid: int, name: str, value: int):
        addr, size, sign = self.model["regs"][name]
        data = le_bytes(to_raw(value, size, sign), size)
        if self.model["proto"] == "feetech":
            self._xfer(fee_packet(sid, 0x03, (addr, *data)), sid != 0xFE)
        else:
            self._xfer(dxl_packet(sid, 0x03, (*le_bytes(addr, 2), *data)), sid != 0xFE)

    # ------------------------------------------------------------ 편의
    def steps_per_deg(self):
        return self.model["steps"] / 360.0

    def pos_deg(self, sid):
        return self.read(sid, "pos") / self.steps_per_deg()

    def set_mode(self, sid, mode: str):
        self.torque(sid, False)
        self.write(sid, "mode", self.model["modes"][mode])

    def torque(self, sid, on: bool):
        self.write(sid, "torque_enable", 1 if on else 0)

    def goto_deg(self, sid, deg: float):
        self.write(sid, "goal_pos", int(round(deg * self.steps_per_deg())))

    def read_state(self, sid) -> dict:
        u = self.model["units"]
        st = {"t": time.monotonic(), "pos_deg": self.pos_deg(sid), "volt_v": self.read(sid, "volt") * u["volt"],
              "temp_c": self.read(sid, "temp"), "load_pct": self.read(sid, "load") * u["load_pct"]}
        if "current" in self.model["regs"]:
            st["current_a"] = abs(self.read(sid, "current")) * u["current_a"]
        return st


class FakeServo:
    """가짜 서보(시험용): 목표 위치를 1차 지연으로 따라가고, 하중(가정한 팔 토크)에 따라 온도가 오른다."""

    def __init__(self, model):
        self.m = model
        self.mem = {}
        self.pos = 2048.0
        self.temp = 25.0
        self.t = time.monotonic()
        self.ext_torque_frac = 0.4               # 스톨 대비 걸린 토크(시험 대본이 바꿔도 됨)
        self.mem[model["regs"]["volt"][0]] = 111 if model["proto"] == "dxl2" else 111

    def _tick(self):
        now = time.monotonic()
        dt = max(0.0, now - self.t)
        self.t = now
        goal = self.mem.get(self.m["regs"]["goal_pos"][0], int(self.pos))
        mode = self.mem.get(self.m["regs"]["mode"][0], self.m["modes"]["position"])
        if mode == self.m["modes"]["position"]:
            g = from_raw(goal, self.m["regs"]["goal_pos"][1], self.m["regs"]["goal_pos"][2])
            self.pos += (g - self.pos) * min(1.0, dt * 20)
        else:
            self.pos += dt * 4096 * 0.8              # 돌기(약 48 rpm)
        heat = (self.ext_torque_frac ** 2) * 2.5   # °C/s 쯤(빠른 시험용으로 크게)
        self.temp += dt * (heat - (self.temp - 25.0) / 120.0)

    def handle(self, pkt: bytes, proto: str):
        self._tick()
        if proto == "feetech":
            sid, inst, params = pkt[2], pkt[4], pkt[5:-1]
        else:
            sid, inst, params = pkt[4], pkt[7], pkt[8:-2]
        regs = {a: (n, s, sz, sg) for n, (a, sz, sg) in self.m["regs"].items() for s in [n]}
        if inst == 0x03:
            addr = params[0] if proto == "feetech" else params[0] | (params[1] << 8)
            data = params[1:] if proto == "feetech" else params[2:]
            self.mem[addr] = le_int(data)
            return (sid, 0, b"")
        if inst == 0x02:
            addr = params[0] if proto == "feetech" else params[0] | (params[1] << 8)
            size = params[1] if proto == "feetech" else params[2] | (params[3] << 8)
            name = regs.get(addr, (None,))[0]
            if name == "pos":
                v = to_raw(int(self.pos) % self.m["steps"] if proto == "feetech" else int(self.pos), size, self.m["regs"]["pos"][2])
            elif name == "temp":
                v = int(self.temp)
            elif name == "current":
                v = int(self.ext_torque_frac * 2.7 / 0.0065)
            elif name == "volt":
                v = self.mem.get(addr, 111)
            elif name == "load":
                v = to_raw(int(self.ext_torque_frac * 1000), size, self.m["regs"]["load"][2])
            else:
                v = self.mem.get(addr, 0)
            return (sid, 0, bytes(le_bytes(v, size)))
        return (sid, 0, b"")


def model_ref(model: str, volts: float):
    """기준 전압 값을 전압에 비례해 줄인 스톨(N·m)·무부하 속도(rpm) — 시뮬과 같은 규칙(단계 3.1 사용자 답 1)."""
    m = MODELS[model]
    (ts, vs), (ws, vw) = m["stall_ref"], m["no_load_ref"]
    return ts * volts / vs, ws * volts / vw


def gravity_torque(mass_g: float, arm_mm: float, arm_mass_g: float, arm_com_mm: float, angle_deg: float) -> float:
    """팔이 수평에서 angle_deg만큼 위(+)·아래(−)일 때 무게와 팔 자체가 거는 토크(N·m)."""
    g = 9.81
    return (mass_g / 1000 * arm_mm / 1000 + arm_mass_g / 1000 * arm_com_mm / 1000) * g * math.cos(math.radians(angle_deg))


def angle_for_torque(torque_nm: float, mass_g, arm_mm, arm_mass_g, arm_com_mm) -> float:
    """그 토크가 걸리는 팔 각도(수평 기준 deg). 최대(수평)보다 크면 ValueError."""
    full = gravity_torque(mass_g, arm_mm, arm_mass_g, arm_com_mm, 0.0)
    if torque_nm > full + 1e-9:
        raise ValueError(f"추가 가벼움: 수평에서도 {full:.3f} N·m < {torque_nm:.3f} N·m")
    return math.degrees(math.acos(torque_nm / full))

