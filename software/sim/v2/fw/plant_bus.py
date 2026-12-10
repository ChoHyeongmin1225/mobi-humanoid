"""가짜 서보 버스(bus.FakeBus)를 CPU 물리(sim.v2.cpu_walk.Plant)에 잇는다 — 펌웨어의 서보 층이 바이트로 로봇을 움직이게.

    pb = PlantBus(plant)                        # 서보 20개(servos.yaml의 번호) + 물리
    srv = ServoLib(lib_path("servo", [...])); srv.attach(pb.bus)
    srv.boot(); srv.torque(ALL, True)
    pos, vel = srv.read_state()                 # 버스로 읽은 관절 각 · 속도(rad, rad/s — 관절 순서)
    srv.write_goal(q)                           # 버스로 쓴 목표 → plant.write(...)
    plant.step() × 4; pb.tick()                 # 한 제어 주기의 바이트 · 버스 시간을 적는다

- 목표 위치가 버스에 써지면(on_goal) 같은 서보 표(servos.yaml — gen_servo.rows)로 관절 각으로 되돌려 plant.write에 넣는다. 토크가 꺼진 서보의 목표는 넣지 않는다
  (Plant에는 힘 빼기가 없다 — 지난 목표를 붙잡는다).
- 현재 위치 · 속도 레지스터는 Plant.read()의 값을 서보 값으로 바꾼 것(위치 1걸음 = 0.088°, 속도 1눈금 = 50걸음/s — 반올림). 전압은 volts(0.1 V), 온도는 temp_c.
- 버스 시계는 물리 시계와 따로 간다(통신 시간을 재는 데만 쓴다).
- servo_model=True(펌웨어 묶음 시험 — sim.v2.fw.harness): 서보 레지스터가 물리를 바꾼다 — 임시 KP(50)를 쓰면 위치 제어 세기 kp = KP_PER_P × P
  (× 전압 배율 Plant.vscale), 토크를 끄면 그 관절은 힘이 빠진다(kp · kd = 0 — 모터가 풀려 기어 마찰만 남는다), 켜면 그때의 목표 위치 레지스터부터 따라간다.
  처음에는 모든 서보의 토크가 꺼져 있다(가짜 버스의 처음 값). 기본(False)은 예전 그대로(Plant의 kp를 건드리지 않는다).
- power(on, ids): 서보 전원 스위치(가짜 버스의 power) — 끊으면 그 관절은 힘이 빠지고(servo_model), 다시 넣으면 RAM이 처음 값(토크 끔)이라 힘이 빠진 채다.
"""
from __future__ import annotations

import ctypes as C
import math

import numpy as np

from sim.v2.fw import gen_servo
from sim.v2.fw.bus import PROTO, REGS, FakeBus, HalCallbacks

U8P = C.POINTER(C.c_uint8)
FP = C.POINTER(C.c_float)
KP_PER_P = 0.2001         # 서보 P 1 = 위치 제어 세기 0.2001 N·m/rad(P 5 ↔ 1.0, P 16 ↔ 3.2 — 학습 물리 plant.groups의 kp와 맞춘 값)


class Table:
    """servos.yaml의 서보 표(관절 순서) — 파이썬 쪽 변환(펌웨어 servo.cpp와 같은 식, 배정밀도)."""

    def __init__(self, Y: dict | None = None):
        self.Y = Y = Y or gen_servo.load()
        self.rows = gen_servo.rows(Y)
        self.joints = [r["joint"] for r in self.rows]
        self.ids = [int(r["id"]) for r in self.rows]
        self.index = {i: k for k, i in enumerate(self.ids)}                    # 서보 번호 → 관절 색인
        self.sign = np.array([r["sign"] for r in self.rows], float)
        self.offset = np.array([r["offset"] for r in self.rows], float)
        self.lo = np.array([r["lo"] for r in self.rows])
        self.hi = np.array([r["hi"] for r in self.rows])
        self.centre = int(Y["centre_steps"])
        self.rad_per_step = 2 * math.pi / Y["steps_per_rev"]
        self.speed_unit = Y["speed_steps_per_count"] * self.rad_per_step      # rad/s per 눈금

    def to_steps(self, j: int, q: float) -> int:
        return int(self.centre + self.offset[j] + round(self.sign[j] * q / self.rad_per_step))

    def to_rad(self, j: int, steps: int) -> float:
        return float(self.sign[j] * (steps - self.centre - self.offset[j]) * self.rad_per_step)

    def speed_count(self, j: int, qd: float) -> int:
        return int(round(self.sign[j] * qd / self.speed_unit))


class PlantBus:
    def __init__(self, plant, volts: float | None = None, temp_c: int = 35, return_delay_us: float = 10.0, table: Table | None = None,
                 servo_model: bool = False):
        self.plant = plant
        self.T = T = table or Table()
        assert list(plant.joints) == T.joints, "물리의 관절 순서가 서보 표와 다르다"
        self.volts = float(volts if volts is not None else plant.P.get("volts", 7.4))
        self.temp_c = int(temp_c)
        self.bus = bus = FakeBus(ids=T.ids, return_delay_us=return_delay_us)
        bus.on_goal = self._on_goal
        bus.providers = {"position": self._pos, "speed": self._speed, "voltage": lambda _i: int(round(self.volts * 10)),
                         "temperature": lambda _i: self.temp_c}
        self.goals = {}                       # 이번 주기에 버스로 온 목표 {관절 색인: rad}
        self._snap, self._snap_t = None, None
        self.cycles = []                      # 주기마다 (선 위 바이트, 버스 시간 s)
        self._mark = (bus.wire_bytes(), bus.t)
        self.servo_model = bool(servo_model)
        if self.servo_model:
            self.kd_on = plant.kd.copy()      # 토크가 켜졌을 때의 kd(물리 값 그대로)
            self.kp_on = plant.kp.copy()      # 토크가 켜졌을 때의 kp(KP 레지스터에서)
            write_reg = bus._write_reg

            def _write_reg(s, addr, data):
                write_reg(s, addr, data)
                self._regs(s, addr, len(data))

            bus._write_reg = _write_reg
            for sid in T.ids:
                self._regs(bus.servos[sid], 0, 256)

    # ---- 서보 전원
    def power(self, on: bool, ids=None):
        ids = list(self.T.ids) if ids is None else [int(i) for i in ids]
        self.bus.power(on, ids)
        if not self.servo_model:
            return
        for sid in ids:
            j = self.T.index[sid]
            if on:
                self._regs(self.bus.servos[sid], 0, 256)          # RAM이 처음 값 — 토크 끔이라 힘이 빠진 채
            else:
                self.plant.kp[j] = self.plant.kd[j] = 0.0         # 모터에 전기가 없다

    # ---- 버스 → 물리
    def _on_goal(self, sid: int, steps: int):
        j = self.T.index[sid]
        if not self.bus.servos[sid].get("torque_enable"):
            return
        q = self.T.to_rad(j, steps)
        self.goals[j] = q
        self.plant.write([self.T.joints[j]], [q])

    def _regs(self, s, addr: int, n: int):
        """servo_model: 써진 레지스터가 KP · 토크면 물리의 위치 제어를 바꾼다."""
        if s.id not in self.T.index:
            return
        j = self.T.index[s.id]
        p = self.plant
        kp_reg, tq_reg = REGS["kp_ram"]["addr"], REGS["torque_enable"]["addr"]
        if addr <= kp_reg < addr + n:
            self.kp_on[j] = KP_PER_P * s.get("kp_ram") * getattr(p, "vscale", 1.0)
        if not (addr <= kp_reg < addr + n or addr <= tq_reg < addr + n):
            return
        on = bool(s.get("torque_enable"))
        was = p.kp[j] > 0.0 or p.kd[j] > 0.0
        p.kp[j] = self.kp_on[j] if on else 0.0
        p.kd[j] = self.kd_on[j] if on else 0.0
        if on and not was:                    # 켜는 순간: 목표 위치 레지스터부터(지연 줄의 옛 목표도 바꾼다)
            q = self.T.to_rad(j, s.get("goal_position"))
            p.target[j] = q
            for row in p.line:
                row[j] = q

    # ---- 물리 → 버스
    def _state(self) -> dict:
        t = float(self.plant.d.time)
        if self._snap_t != t:
            self._snap, self._snap_t = self.plant.read(), t
        return self._snap

    def _pos(self, sid: int) -> int:
        j = self.T.index[sid]
        return self.T.to_steps(j, float(self._state()["q"][j]))

    def _speed(self, sid: int) -> int:
        j = self.T.index[sid]
        return self.T.speed_count(j, float(self._state()["qd"][j]))

    # ---- 기록
    def tick(self) -> tuple:
        """지난 tick 뒤로 선 위를 지난 바이트 수와 버스 시간(s)을 적고 돌려준다."""
        b, t = self.bus.wire_bytes(), self.bus.t
        row = (b - self._mark[0], t - self._mark[1])
        self.cycles.append(row)
        self._mark = (b, t)
        self.goals = {}
        return row


class ServoLib:
    """펌웨어의 서보 층(Servos)을 ctypes로 가짜 버스에 건다. 반환 코드는 scs.h의 SCS_*(0 = 됨)."""

    MASKS = ("present", "missing", "gain_bad", "torque_on", "fresh", "fault")
    COUNTERS = ("tx", "rx", "timeout", "checksum", "wrong_id", "bad", "echo")

    def __init__(self, so_path):
        L = self.L = C.CDLL(str(so_path))
        L.fw2_servo_config.argtypes = [C.c_uint32, C.c_uint32, C.c_int, C.c_int]
        L.fw2_servo_torque.argtypes = [C.c_uint32, C.c_int]
        L.fw2_servo_read_state.argtypes = [FP, FP]
        L.fw2_servo_write_goal.argtypes = [FP, C.c_uint32]
        L.fw2_servo_battery_v.restype = C.c_float
        L.fw2_servo_rad_to_steps.argtypes = [C.c_int, C.c_float]
        L.fw2_servo_rad_to_steps.restype = C.c_int32
        L.fw2_servo_steps_to_rad.argtypes = [C.c_int, C.c_int32]
        L.fw2_servo_steps_to_rad.restype = C.c_float
        L.fw2_servo_speed_to_rad.argtypes = [C.c_int, C.c_int32]
        L.fw2_servo_speed_to_rad.restype = C.c_float
        L.fw2_servo_clamp.argtypes = [C.c_int, C.c_float]
        L.fw2_servo_clamp.restype = C.c_float
        self.nj = L.fw2_servo_nj()
        self.all = (1 << self.nj) - 1
        self.bus = None
        self.pos = np.zeros(self.nj, np.float32)
        self.vel = np.zeros(self.nj, np.float32)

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
        self.L.fw2_servo_hal_set(C.byref(self._keep))
        self.L.fw2_servo_config(bus.baud, int(reply_timeout_us or PROTO["reply_timeout_us"]), int(lead_ff), int(retries))
        self.L.fw2_servo_reset()
        self.L.fw2_servo_reset_counters()

    # 명령
    def boot(self) -> int:
        return self.L.fw2_servo_boot()

    def torque(self, mask=None, on=True) -> int:
        return self.L.fw2_servo_torque(self.all if mask is None else mask, int(on))

    def read_state(self) -> tuple:
        n = self.L.fw2_servo_read_state(self.pos.ctypes.data_as(FP), self.vel.ctypes.data_as(FP))
        self.answered = n
        return self.pos.copy(), self.vel.copy()

    def write_goal(self, q, mask=None) -> int:
        q = np.ascontiguousarray(q, np.float32)
        assert q.shape == (self.nj,)
        return self.L.fw2_servo_write_goal(q.ctypes.data_as(FP), self.all if mask is None else mask)

    def read_health(self, j) -> int:
        return self.L.fw2_servo_read_health(j)

    def read_health_next(self) -> int:
        return self.L.fw2_servo_read_health_next()

    def battery_v(self) -> float:
        return self.L.fw2_servo_battery_v()

    # 살펴보기
    def masks(self) -> dict:
        a = (C.c_uint32 * 6)()
        self.L.fw2_servo_masks(a)
        return dict(zip(self.MASKS, a))

    def joint(self, j) -> dict:
        g, e, v, t, s = C.c_int32(), C.c_uint8(), C.c_uint8(), C.c_uint8(), C.c_uint8()
        self.L.fw2_servo_joint(j, C.byref(g), C.byref(e), C.byref(v), C.byref(t), C.byref(s))
        return {"goal": g.value, "err": e.value, "volt_dv": v.value, "temp_c": t.value, "stale": s.value}

    def row(self, j) -> dict:
        i, s, o, lo, hi, g = C.c_uint8(), C.c_int8(), C.c_int16(), C.c_float(), C.c_float(), C.c_uint8()
        self.L.fw2_servo_row(j, C.byref(i), C.byref(s), C.byref(o), C.byref(lo), C.byref(hi), C.byref(g))
        return {"id": i.value, "sign": s.value, "offset": o.value, "lo": lo.value, "hi": hi.value, "group": g.value}

    def gains(self, g) -> tuple:
        kp, kd = C.c_uint8(), C.c_uint8()
        self.L.fw2_servo_gains(g, C.byref(kp), C.byref(kd))
        return kp.value, kd.value

    def rad_to_steps(self, j, q) -> int:
        return self.L.fw2_servo_rad_to_steps(j, q)

    def steps_to_rad(self, j, s) -> float:
        return self.L.fw2_servo_steps_to_rad(j, s)

    def speed_to_rad(self, j, c) -> float:
        return self.L.fw2_servo_speed_to_rad(j, c)

    def clamp(self, j, q) -> float:
        return self.L.fw2_servo_clamp(j, q)

    def counters(self) -> dict:
        a = (C.c_uint32 * 7)()
        self.L.fw2_servo_counters(a)
        return dict(zip(self.COUNTERS, a))
