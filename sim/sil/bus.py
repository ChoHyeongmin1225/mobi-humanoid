"""가짜 DYNAMIXEL 버스(SIL) — 펌웨어가 보낸 Protocol 2.0 패킷을 바이트 단위로 받아, 서보 20개의 제어 표를 흉내 내고 답 패킷을 돌려준다.

펌웨어의 서보 통신 코드(firmware/core/dxl2.cpp·servo.cpp)가 실물과 같은 바이트를 주고받게 하려는 것이다. 서보의 움직임은 '플랜트'가 맡는다:
- FakePlant: 목표를 바로 따라가는 가짜(통신 시험용)
- SimPlant(sim/sil/harness.py): MuJoCo 보행 시뮬(WalkSim)의 서보 모델

시간: 통신 속도(기본 2 Mbps — 1바이트 = 10비트 = 5 µs)와 서보의 Return Delay Time(2 µs 단위)으로 패킷마다 걸리는 시간을 세고,
그만큼 시계(self.t)를 보낸다 — 플랜트(물리)는 그 시계를 따라간다. 패킷 형식은 bench/servo_bus.py(파이썬 드라이버)의 것을 쓴다.
서보 규칙(ROBOTIS e-manual X 시리즈): EEPROM(0~63)은 토크가 꺼져 있을 때만 쓴다(아니면 Access Error 0x07), 위치 제어 모드(3)에서 위치 한계 밖의
Goal Position은 Data Limit Error(0x06)로 버린다, 하드웨어 오류가 있으면 답의 오류 바이트에 알림 비트(0x80)가 서고 토크가 꺼진다(REBOOT으로만 푼다).
"""
from __future__ import annotations

import math

from bench.servo_bus import crc16, dxl_packet, le_bytes, le_int

TICK = 2 * math.pi / 4096
VEL_UNIT = 0.229 * 2 * math.pi / 60

# 주소: (바이트 수, 공장 값)
TABLE = {0: (2, 0), 6: (1, 45), 7: (1, 1), 8: (1, 1), 9: (1, 250), 10: (1, 0), 11: (1, 3), 20: (4, 0), 31: (1, 80), 32: (2, 160), 34: (2, 60),
         36: (2, 885), 38: (2, 1193), 44: (4, 306), 48: (4, 4095), 52: (4, 0), 63: (1, 52), 64: (1, 0), 65: (1, 0), 68: (1, 2), 70: (1, 0),
         80: (2, 0), 82: (2, 0), 84: (2, 700), 98: (1, 0), 100: (2, 885), 102: (2, 1193), 104: (4, 0), 108: (4, 0), 112: (4, 0), 116: (4, 2048),
         122: (1, 0), 124: (2, 0), 126: (2, 0), 128: (4, 0), 132: (4, 2048), 144: (2, 111), 146: (1, 30)}
BAUD = {0: 9600, 1: 57600, 2: 115200, 3: 1_000_000, 4: 2_000_000, 5: 3_000_000, 6: 4_000_000}
ERR_RANGE, ERR_LENGTH, ERR_LIMIT, ERR_ACCESS, ALERT = 0x04, 0x05, 0x06, 0x07, 0x80
SIGNED = {100, 102, 104, 116, 124, 126, 128, 132, 20}


def signed(v: int, size: int) -> int:
    top = 1 << (8 * size - 1)
    return v - (1 << (8 * size)) if v & top else v


class FakePlant:
    """목표를 바로 따라가는 가짜 서보들(통신 시험용). joint = 관절 색인(서보 ID − 1)."""

    def __init__(self, n=20):
        self.q = [0.0] * n
        self.v = [0.0] * n
        self.goal = [None] * n
        self.torque = [False] * n
        self.pwm = [1.0] * n
        self.volts, self.temp = 11.1, [30] * n
        self.t = 0.0

    def advance_to(self, t: float):
        self.t = t

    def set_goal(self, j, rad):
        self.goal[j] = rad
        if self.torque[j]:
            self.q[j] = rad

    def set_torque(self, j, on):
        self.torque[j] = bool(on)

    def set_pwm(self, j, frac):
        self.pwm[j] = frac

    def sample(self, j):
        """→ (각 rad, 각속도 rad/s, 입력 전압 V, 온도 °C)."""
        return self.q[j], self.v[j], self.volts, self.temp[j]


class Servo:
    def __init__(self, sid: int, model: int, joint: int, has_current: bool):
        self.id, self.joint, self.has_current = sid, joint, has_current
        self.mem = bytearray(160)
        for a, (n, v) in TABLE.items():
            self.put(a, v, n)
        self.put(0, model, 2)
        self.put(7, sid, 1)
        self.alive = True

    def put(self, addr, value, size=None):
        size = size or TABLE[addr][0]
        self.mem[addr:addr + size] = bytes(le_bytes(int(value) & ((1 << (8 * size)) - 1), size))

    def get(self, addr, size=None, sign=None):
        size = size or TABLE[addr][0]
        v = le_int(self.mem[addr:addr + size])
        return signed(v, size) if (addr in SIGNED if sign is None else sign) else v

    def configure(self, row: dict, common: dict):
        """서보 설정 표대로 EEPROM을 채운다(설정을 마친 서보)."""
        self.put(8, common["baud_code"]); self.put(9, common["return_delay"]); self.put(10, row["reverse"]); self.put(11, row["op_mode"])
        self.put(31, common["temp_limit"]); self.put(36, row["pwm_limit"]); self.put(48, row["max_pos"]); self.put(52, row["min_pos"])
        if row["current_limit"]:
            self.put(38, row["current_limit"])


class SimBus:
    def __init__(self, rows: list, common: dict, plant=None, baud: int = 2_000_000, configured: bool = True):
        self.plant = plant or FakePlant(len(rows))
        self.servos = {}
        for r in rows:
            s = Servo(r["id"], r["model"], r["id"] - 1, bool(r["current_limit"]))
            if configured:
                s.configure(r, common)
            self.servos[r["id"]] = s
        self.baud = baud
        self.t = 0.0                     # 버스 시계(s)
        self.rx = []                     # 펌웨어가 읽을 바이트 [(도착 시각, 값)]
        self.inbuf = bytearray()
        self.log = []                    # (시각, 명령, ID) — 시험용
        self.compute_us = 0.0            # 펌웨어의 계산 시간(상태를 읽은 뒤 목표를 쓰기까지) — 목표 쓰기(Sync Write 116) 앞에 이만큼 시계를 보낸다
        self.bytes_tx = self.bytes_rx = 0

    # ------------------------------------------------------------ 펌웨어 쪽(HAL)
    def set_baud(self, bps: int):
        self.baud = int(bps)

    def write(self, data: bytes):
        """펌웨어가 보낸 바이트. 다 보낸 시각에 서보들이 받아 움직인다."""
        self.t += len(data) * 10.0 / self.baud
        self.bytes_tx += len(data)
        self.plant.advance_to(self.t)
        self.rx.clear()                  # 새 명령 앞에 남은 답은 버린다(펌웨어도 그렇게 한다)
        self.inbuf += data
        while True:
            pkt = self._take()
            if pkt is None:
                break
            self._handle(*pkt)

    def read(self, n: int, timeout_us: int) -> bytes:
        """timeout 안에 도착하는 바이트를 n개까지. 시계는 마지막으로 준 바이트의 도착 시각(없으면 timeout)까지 간다."""
        lim = self.t + timeout_us * 1e-6
        out = bytearray()
        while self.rx and len(out) < n and self.rx[0][0] <= lim + 1e-12:
            t, b = self.rx.pop(0)
            out.append(b)
            self.t = max(self.t, t)
        if not out:
            self.t = lim
        self.bytes_rx += len(out)
        self.plant.advance_to(self.t)
        return bytes(out)

    # ------------------------------------------------------------ 패킷
    def _take(self):
        """inbuf에서 명령 패킷 하나 → (ID, 명령, 매개변수). 덜 왔으면 None."""
        b = self.inbuf
        i = b.find(b"\xff\xff\xfd\x00")
        if i < 0:
            del b[:max(0, len(b) - 3)]
            return None
        if len(b) < i + 7:
            return None
        ln = b[i + 5] | (b[i + 6] << 8)
        end = i + 7 + ln
        if len(b) < end:
            return None
        pkt = bytes(b[i:end])
        del b[:end]
        if crc16(pkt[:-2]) != (pkt[-2] | (pkt[-1] << 8)):
            return (0xFF, 0, b"")       # 깨진 패킷 — 아무도 답하지 않는다
        raw, params, k = pkt[8:-2], [], 0
        while k < len(raw):               # 채운 FD 빼기
            params.append(raw[k])
            if params[-3:] == [0xFF, 0xFF, 0xFD] and k + 1 < len(raw) and raw[k + 1] == 0xFD:
                k += 1
            k += 1
        return pkt[4], pkt[7], bytes(params)

    def _reply(self, s: Servo, err: int, data=b"", t0=None):
        """서보 s의 상태 패킷을 줄에 넣는다 → 다 보낸 시각."""
        if s.get(70):
            err |= ALERT
        pkt = dxl_packet(s.id, 0x55, (err, *data))
        t = (self.t if t0 is None else t0) + s.get(9) * 2e-6
        for k, x in enumerate(pkt):
            self.rx.append((t + (k + 1) * 10.0 / self.baud, x))
        return t + len(pkt) * 10.0 / self.baud

    def _targets(self, sid):
        if sid == 0xFE:
            return [s for s in self.servos.values() if s.alive]
        s = self.servos.get(sid)
        return [s] if s is not None and s.alive else []

    def _handle(self, sid, inst, p):
        if len(self.log) < 4096:
            self.log.append((self.t, inst, sid))
        live = [s for s in self._targets(sid) if BAUD.get(s.get(8)) == self.baud]
        if inst == 0x01:                                                    # PING
            for s in live[:1] if sid != 0xFE else live:
                self._reply(s, 0, (*le_bytes(s.get(0), 2), s.get(6)))
        elif inst == 0x02 and len(p) >= 4:                                  # READ
            addr, n = p[0] | (p[1] << 8), p[2] | (p[3] << 8)
            for s in live[:1]:
                self._refresh(s)
                ok = addr + n <= len(s.mem)
                self._reply(s, 0 if ok else ERR_RANGE, bytes(s.mem[addr:addr + n]) if ok else b"")
        elif inst == 0x03 and len(p) >= 3:                                  # WRITE
            addr = p[0] | (p[1] << 8)
            for s in live:
                err = self._write(s, addr, p[2:])
                if sid != 0xFE:
                    self._reply(s, err)
        elif inst == 0x08:                                                  # REBOOT
            for s in live[:1]:
                s.put(70, 0); s.put(64, 0)
                self.plant.set_torque(s.joint, False)
                self._reply(s, 0)
        elif inst == 0x83 and len(p) >= 4:                                  # SYNC WRITE
            addr, n = p[0] | (p[1] << 8), p[2] | (p[3] << 8)
            if addr == 116 and self.compute_us:
                self.t += self.compute_us * 1e-6
                self.plant.advance_to(self.t)
            for k in range(4, len(p) - n, n + 1):
                s = self.servos.get(p[k])
                if s is not None and s.alive and BAUD.get(s.get(8)) == self.baud:
                    self._write(s, addr, p[k + 1:k + 1 + n])
        elif inst == 0x82 and len(p) >= 4:                                  # SYNC READ — 목록 순서대로 답한다
            addr, n = p[0] | (p[1] << 8), p[2] | (p[3] << 8)
            t = self.t
            for i_ in p[4:]:
                s = self.servos.get(i_)
                if s is None or not s.alive or BAUD.get(s.get(8)) != self.baud:
                    continue                                                # 빠진 서보의 자리는 비고, 다음 서보가 제 차례에 답한다
                self._refresh(s)
                ok = addr + n <= len(s.mem)
                t = self._reply(s, 0 if ok else ERR_RANGE, bytes(s.mem[addr:addr + n]) if ok else b"", t0=t)

    # ------------------------------------------------------------ 서보
    def _refresh(self, s: Servo):
        """현재 값(위치·속도·전압·온도)을 플랜트에서 가져와 제어 표에 적는다."""
        q, v, volts, temp = self.plant.sample(s.joint)
        s.put(132, int(round(2048 + q / TICK)))
        s.put(128, int(round(v / VEL_UNIT)))
        s.put(144, int(round(volts * 10)))
        s.put(146, int(round(temp)))

    def _write(self, s: Servo, addr: int, data: bytes) -> int:
        n = len(data)
        if addr + n > len(s.mem):
            return ERR_RANGE
        if addr < 64 and s.get(64):
            return ERR_ACCESS                                               # EEPROM은 토크가 꺼져 있을 때만
        if s.get(70) and addr == 64 and data[0]:
            return ERR_ACCESS                                               # 하드웨어 오류 상태에서는 토크를 켤 수 없다
        if addr == 116 and n == 4 and s.get(11) == 3:
            g = signed(le_int(data), 4)
            if not (s.get(52) <= g <= s.get(48)):
                return ERR_LIMIT
        s.mem[addr:addr + n] = data
        if addr <= 7 < addr + n and s.get(7) != s.id:                        # ID를 바꿨다 — 그 뒤로는 새 ID로 답한다
            self.servos.pop(s.id, None)
            s.id = s.get(7)
            self.servos[s.id] = s
        if addr <= 64 < addr + n:
            self._drive(s)
        if addr <= 100 < addr + n:
            self._drive(s)
        if addr <= 116 < addr + n:
            self.plant.set_goal(s.joint, (s.get(116) - 2048) * TICK)
        return 0

    def _drive(self, s: Servo):
        on = bool(s.get(64))
        self.plant.set_torque(s.joint, on)
        self.plant.set_pwm(s.joint, min(abs(s.get(100)), s.get(36)) / 885.0 if on else 0.0)

    # ------------------------------------------------------------ 시험이 쓰는 것
    def hardware_error(self, sid: int, bits: int = 0x04):
        """그 서보에 하드웨어 오류(기본 과열 0x04)를 일으킨다 — 토크가 꺼지고 답에 알림 비트가 선다."""
        s = self.servos[sid]
        s.put(70, bits); s.put(64, 0)
        self.plant.set_torque(s.joint, False)


def factory_bus(row: dict) -> SimBus:
    """공장에서 나온 그대로의 서보 하나(ID 1 · 57,600 bps · 그 관절의 모델)만 꽂은 버스 — 서보 설정 스크립트의 --dry-run과 시험용."""
    bus = SimBus([{**row, "id": 1}], {}, configured=False, baud=57600)
    bus.servos[1].joint = 0
    return bus
