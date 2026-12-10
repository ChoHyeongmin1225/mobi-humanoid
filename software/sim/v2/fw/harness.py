"""v2 펌웨어 코어 전체를 PC에서 돌린다(묶음 시험, 단계 F 일감 7) — 코어(out/v2/fw/libfw2.so) + 가짜 서보 버스(PlantBus) + CPU 물리(Plant) + 가짜 폰.

    from sim.v2.fw.harness import Sil
    s = Sil()                                  # 몸통을 손으로 붙든 채 켠다(자이로 영점 · 일어서기 동안)
    s.phone.set_mode("STAND"); s.run_until(lambda s: s.dev()["act"] == "POLICY", 8)
    s.release(); s.run(5)                      # 손을 놓는다 — 정책이 선다
    s.phone.set_mode("WALK"); s.phone.walk(0.2); s.run(8)

시간은 모두 흉내 낸 시간이다(버스 시계 하나 — FakeBus.t):
- 서보 버스: 바이트 하나 = 10비트(1 Mbps면 10 µs) + 서보의 답 지연. 버스로 오가는 동안에도 물리가 간다.
- 물리: 흉내 낸 시간 5 ms마다 Plant.step 한 번. 서보 목표는 버스에 써진 때 물리에 들어간다(그 뒤 Plant의 명령 지연 lag 걸음).
- 정책: 코어가 정책 한 걸음을 마치면 config.yaml sim.policy_ms만큼 시계를 보낸다(마이크로컨트롤러의 계산 시간 어림).
- IMU: 지난번 읽은 뒤의 물리 걸음마다의 Plant.imu_raw() 평균(붙든 동안은 가만히 있는 값).
- 서보 P · 토크: 레지스터가 물리를 바꾼다(PlantBus servo_model — P 5 ↔ kp 1.0, P 16 ↔ 3.2, 토크 끔 = 힘 빠짐).
- 손(hold): 몸통의 자리와 자세를 그대로 붙든다(물리 걸음마다 몸통을 제자리로 — 다리 · 팔은 움직인다). release()로 놓는다.
명령 지연: 학습한 지연(10~35 ms)은 센서를 읽은 때부터 서보가 따르기까지다. 여기서는 읽기 → 쓰기(코어가 쓰는 시간, 약 12 ms)가 따로 흐르므로
Plant의 지연은 서보 안의 몫만 둔다(기본 lag 2 = 10 ms — 합쳐서 22~27 ms, 학습 범위의 가운데).
"""
from __future__ import annotations

import ctypes as C
import json
import math
import os
from pathlib import Path

import numpy as np
import yaml

from sim.v2.fw import build
from sim.v2.fw.bus import PROTO as BUS_PROTO
from sim.v2.fw.phone import EVENT_NAME, MODES, Phone
from sim.v2.fw.plant_bus import PlantBus

POLICY = build.ROOT / "software" / "sim" / "v2" / "policy"
CONFIG = build.ROOT / "software" / "firmware" / "v2" / "config.yaml"
ACT = ("OFF", "RISE", "SETTLE", "POLICY", "SIT_MOVE", "SIT", "FALLEN")
MODE_NAME = {v: k for k, v in MODES.items()}
U8P = C.POINTER(C.c_uint8)
FP = C.POINTER(C.c_float)


class HalRobot(C.Structure):
    _fields_ = [("micros", C.CFUNCTYPE(C.c_uint32)), ("bus_write", C.CFUNCTYPE(None, U8P, C.c_uint16)),
                ("bus_read", C.CFUNCTYPE(C.c_uint16, U8P, C.c_uint16, C.c_uint32)), ("imu_read", C.CFUNCTYPE(C.c_int, FP, FP)),
                ("link_read", C.CFUNCTYPE(C.c_uint16, U8P, C.c_uint16)), ("link_write", C.CFUNCTYPE(None, U8P, C.c_uint16)),
                ("store_read", C.CFUNCTYPE(C.c_int, U8P, C.c_uint16)), ("store_write", C.CFUNCTYPE(None, U8P, C.c_uint16)),
                ("after_policy", C.CFUNCTYPE(None))]


def config() -> dict:
    return yaml.safe_load(CONFIG.read_text(encoding="utf-8"))


NOTES = "V2_FW_NOTES"


def note(**values) -> None:
    """시험이 잰 값을 남긴다 — 환경 변수 V2_FW_NOTES에 json 경로가 있을 때만(python -m sim.v2.fw.record가 건다). 없으면 아무것도 하지 않는다."""
    path = os.environ.get(NOTES)
    if not path:
        return
    p = Path(path)
    D = json.loads(p.read_text(encoding="utf-8")) if p.exists() else {}
    for k, v in values.items():
        D[k] = round(float(v), 4) if isinstance(v, (float, np.floating)) else (int(v) if isinstance(v, (np.integer,)) else v)
    p.write_text(json.dumps(D, indent=1, ensure_ascii=False), encoding="utf-8")


_LIB = None


def lib():
    """코어 전체 라이브러리(한 프로세스에 하나 — 코어는 전역 Robot 하나를 쓴다)."""
    global _LIB
    if _LIB is None:
        L = C.CDLL(str(build.lib_path()))
        L.fw2_robot_bus_config.argtypes = [C.c_uint32, C.c_uint32, C.c_int, C.c_int]
        L.fw2_robot_next_us.restype = C.c_uint32
        L.fw2_robot_dev.argtypes = [C.POINTER(C.c_uint32), FP]
        L.fw2_robot_obs.argtypes = [FP]
        L.fw2_robot_set_sit.argtypes = [C.c_float, C.c_float, C.c_float]
        L.fw2_robot_set_balance.argtypes = [C.c_float, C.c_float]
        _LIB = L
    return _LIB


class SilPhone(Phone):
    """가짜 폰 + 폰 앱이 늘 하는 것: 살아 있음 5 Hz, 걷기 명령은 걸 때마다 10 Hz로 다시 보낸다.
    alive = False면 살아 있음을 보내지 않는다(걷기 명령은 그대로 — 살아 있음 끊김만 보려고). walk(None)은 다시 보내기를 멈춘다."""

    def __init__(self):
        super().__init__()
        self.alive = True
        self.heartbeat_hz = 5.0
        self.walk_hz = 10.0
        self._walk = None
        self._next_hb = 0.0
        self._next_walk = 0.0

    def walk(self, vx=0.0, vy=0.0, wz=0.0):
        if vx is None:
            self._walk = None
            return b""
        self._walk = (vx, vy, wz)
        self._next_walk = -1.0
        return b""

    def tick(self, t: float):
        if self.alive and t >= self._next_hb:
            self.heartbeat()
            self._next_hb = t + 1.0 / self.heartbeat_hz
        if self._walk is not None and t >= self._next_walk:
            Phone.walk(self, *self._walk)
            self._next_walk = t + 1.0 / self.walk_hz

    def states_since(self, t0: float) -> list:
        return [s for s in self.states if s["t"] is not None and s["t"] >= t0]

    def events_since(self, t0: float) -> list:
        return [e["event"] for e in self.events if e["t"] is not None and e["t"] >= t0]


class Sil:
    def __init__(self, hold: bool = True, lag: int = 2, policy_ms: float | None = None, volts: float | None = None, temp_c: int = 35,
                 offline=(), store: bytes | None = None, load: float | None = None, unpowered=()):
        from sim.v2.cpu_walk import Plant
        self.cfg = config()
        self.spec = S = json.loads((POLICY / "policy.json").read_text(encoding="utf-8"))
        self.plant = Plant(S, lag=lag, load=load)
        self.pb = PlantBus(self.plant, volts=volts, temp_c=temp_c, servo_model=True)
        self.bus = self.pb.bus
        for sid in offline:
            self.bus.offline.add(int(sid))
        if unpowered:                             # 서보 전원 없이 켠다("all" = 모두 — USB-C로 보드만 먼저 켠 것). 넣는 것은 s.power(True)
            self.pb.power(False, None if unpowered == "all" else unpowered)
        self.phone = SilPhone()
        self.policy_s = 1e-3 * float(self.cfg["sim"]["policy_ms"] if policy_ms is None else policy_ms)
        self.dt = float(S["plant"]["physics_dt"])
        self.store = None if store is None else bytearray(store)
        self.n_store_writes = 0
        self.held = None
        self.imu_sum = np.zeros(6)
        self.imu_n = 0
        self.cycles = []                          # 주기마다 (t, cycle, 시작, 읽기 시작, 쓰기 끝(µs), 썼는가, act, 주기 길이(µs — loop 하나가 버스 시계를 보낸 만큼)) — record_cycles가 켜졌을 때
        self.record_cycles = True
        self.on_cycle = None                      # 주기마다 on_cycle(self)
        self.trunk = self.plant.trunk
        self.L = L = lib()
        F = dict(HalRobot._fields_)
        self._cb = HalRobot(F["micros"](self._micros), F["bus_write"](self._bus_write), F["bus_read"](self._bus_read),
                            F["imu_read"](self._imu_read), F["link_read"](self._link_read), F["link_write"](self._link_write),
                            F["store_read"](self._store_read), F["store_write"](self._store_write), F["after_policy"](self._after_policy))
        L.fw2_robot_hal_set(C.byref(self._cb))
        L.fw2_robot_bus_config(self.bus.baud, int(BUS_PROTO["reply_timeout_us"]), 1, 1)
        L.fw2_robot_create()
        self.qpos0 = self.plant.d.qpos.copy()     # 켤 때의 자세(pick_up이 되돌린다)
        if hold:
            self.hold()
        self._u = (C.c_uint32 * 32)()
        self._f = (C.c_float * 64)()
        L.fw2_robot_begin()

    # ------------------------------------------------------------ 시계 · 물리
    @property
    def t(self) -> float:
        return self.bus.t

    def _advance(self):
        """버스 시계까지 물리를 5 ms씩 따라 보낸다."""
        p, d = self.plant, self.plant.d
        while d.time + self.dt <= self.bus.t + 1e-9:
            if self.held is not None:
                d.qpos[:7] = self.held
                d.qvel[:6] = 0.0
            p.step()
            if self.held is not None:
                d.qpos[:7] = self.held
                d.qvel[:6] = 0.0
                R = d.xmat[self.trunk].reshape(3, 3)
                self.imu_sum += np.r_[0.0, 0.0, 0.0, R.T @ np.array([0.0, 0.0, 9.81])]
            else:
                g, a = p.imu_raw()
                self.imu_sum += np.r_[g, a]
            self.imu_n += 1

    def power(self, on: bool, ids=None):
        """서보 전원 스위치(ids를 안 주면 모두) — 끊으면 답하지 않고 힘이 빠진다, 넣으면 RAM이 처음 값(토크 끔)."""
        self.pb.power(on, ids)

    def hold(self):
        """몸통을 지금 자리 · 자세 그대로 붙든다(사람이 들고 있는 것처럼)."""
        self.held = self.plant.d.qpos[:7].copy()

    def pick_up(self):
        """사람이 쓰러진 로봇을 들어 켤 때의 자세로 붙든다(몸통 · 관절 모두 처음 자리, 속도 0 — 힘이 빠진 채라야 한다)."""
        d = self.plant.d
        d.qpos[:] = self.qpos0
        d.qvel[:] = 0.0
        import mujoco
        mujoco.mj_forward(self.plant.m, d)
        self.hold()

    def release(self):
        self.held = None

    def push(self, dv):
        """몸 전체의 속도를 dv(m/s, 세계 x · y — 숫자 하나면 옆 +y)만큼 바꾼다."""
        self.plant.push((0.0, float(dv)) if np.isscalar(dv) else dv)

    # ------------------------------------------------------------ HAL(코어가 부른다)
    def _micros(self):
        self._advance()
        return self.bus.micros()

    def _bus_write(self, p, n):
        self.bus.write(bytes(p[:n]))
        self._advance()

    def _bus_read(self, p, n, timeout):
        d = self.bus.read(n, timeout)
        for i, x in enumerate(d):
            p[i] = x
        self._advance()
        return len(d)

    def _imu_read(self, g, a):
        if not self.imu_n:
            return 0
        m = self.imu_sum / self.imu_n
        for i in range(3):
            g[i], a[i] = float(m[i]), float(m[3 + i])
        self.imu_sum[:] = 0.0
        self.imu_n = 0
        return 1

    def _link_read(self, p, n):
        k = min(n, len(self.phone.out))
        for i in range(k):
            p[i] = self.phone.out[i]
        del self.phone.out[:k]
        return k

    def _link_write(self, p, n):
        self.phone.feed(bytes(p[:n]), self.bus.t)

    def _store_read(self, p, n):
        if self.store is None or len(self.store) < n:
            return 0
        for i in range(n):
            p[i] = self.store[i]
        return 1

    def _store_write(self, p, n):
        self.store = bytearray(p[:n])
        self.n_store_writes += 1

    def _after_policy(self):
        self.bus.t += self.policy_s
        self._advance()

    # ------------------------------------------------------------ 돌리기
    def run(self, seconds: float, until=None) -> float:
        """seconds 동안(흉내 낸 시간). until(self) → True면 그 주기 뒤에 멈춘다. → 실제로 돌린 시간."""
        L = self.L
        t0 = self.bus.t
        t_end = t0 + seconds
        while self.bus.t < t_end:
            self.phone.tick(self.bus.t)
            t_call = self.bus.t
            if L.fw2_robot_loop():
                if self.record_cycles:
                    L.fw2_robot_dev(self._u, self._f)
                    u = self._u
                    self.cycles.append((self.bus.t, int(u[4]), int(u[6]), int(u[7]), int(u[8]), bool(u[9]), int(u[0]),
                                        (self.bus.t - t_call) * 1e6))
                if self.on_cycle is not None:
                    self.on_cycle(self)
                if until is not None and until(self):
                    break
            else:
                wait = (int(L.fw2_robot_next_us()) - self.bus.micros()) & 0xFFFFFFFF
                if wait > 0x7FFFFFFF:
                    wait = 0
                self.bus.t += max(wait, 1) * 1e-6
                self._advance()
        return self.bus.t - t0

    def run_until(self, cond, timeout: float) -> bool:
        """cond(self)가 참이 될 때까지(최대 timeout 초) → 됐는가."""
        hit = [False]

        def u(s):
            hit[0] = bool(cond(s))
            return hit[0]

        self.run(timeout, until=u)
        return hit[0]

    # ------------------------------------------------------------ 살펴보기
    def dev(self) -> dict:
        u, f = self._u, self._f
        self.L.fw2_robot_dev(u, f)
        fa = np.array(f[:], float)
        return {"act": ACT[u[0]], "want": MODE_NAME[u[1]], "mode": MODE_NAME[u[2]], "flags": int(u[3]), "cycle": int(u[4]), "overruns": int(u[5]),
                "t_cycle": int(u[6]), "t_read": int(u[7]), "t_write": int(u[8]), "wrote": bool(u[9]), "n_policy": int(u[10]),
                "gyro_ok": bool(u[11]), "zero_last": int(u[12]) - 1, "imu_have": int(u[13]), "link_ok": bool(u[14]),
                "present": int(u[15]), "missing": int(u[16]), "torque_on": int(u[17]), "lost": int(u[18]), "fault": int(u[19]),
                "leg_p": int(u[20]), "fall_dir": ("front", "back", "side")[u[21]], "shutdown": bool(u[22]), "batt_low": bool(u[23]),
                "batt_nowalk": bool(u[24]), "hot": bool(u[25]), "last_clean": bool(u[26]),
                "target": fa[0:20], "cmd": fa[20:23], "cmd_used": fa[23:26], "roll": fa[26], "pitch": fa[27], "tilt": fa[28],
                "g": fa[29:32], "w": fa[32:35], "battery_v": fa[35], "gaze": fa[36:38], "gaze_goal": fa[38:40], "q": fa[40:60]}

    def obs(self) -> np.ndarray:
        n = self.L.fw2_robot_nobs()
        out = (C.c_float * n)()
        self.L.fw2_robot_obs(out)
        return np.array(out[:], float)

    def set_sit(self, hip: float, knee: float, ankle: float):
        """앉은 자세(rad)를 이 실행에서만 바꾼다(config.yaml sit_pose 고르기)."""
        self.L.fw2_robot_set_sit(hip, knee, ankle)

    def set_balance(self, kp: float, kd: float):
        """자세 이동 · 앉기 동안의 발목 균형 되먹임(rad/rad, rad/(rad/s))을 이 실행에서만 바꾼다."""
        self.L.fw2_robot_set_balance(kp, kd)

    def zero_tilt(self):
        self.L.fw2_robot_zero_tilt()

    def tilt_deg(self) -> float:
        """몸통이 기운 각(물리의 참값, °)."""
        _p, _v, up = self.plant.base()
        return math.degrees(math.acos(max(-1.0, min(1.0, up))))

    def body_vel(self) -> np.ndarray:
        """몸통 좌표의 속도(m/s — 앞 · 옆 · 위)."""
        return self.plant.base()[1]

    def pos(self) -> np.ndarray:
        return self.plant.base()[0]

    def kp(self) -> np.ndarray:
        return self.plant.kp.copy()

    def events(self) -> list:
        return self.phone.event_names()

    def event_list(self) -> list:
        return [(e["t"], e["event"], e["arg"]) for e in self.phone.events]

    def latency(self) -> dict:
        """목표를 쓴 주기마다: 서보 읽기 시작 → 목표 쓰기 끝(ms), 주기 사이 간격(ms)."""
        rows = [c for c in self.cycles if c[5]]
        lat = np.array([(c[4] - c[3]) & 0xFFFFFFFF for c in rows], float) / 1e3
        starts = np.array([c[2] for c in self.cycles], float)
        gap = np.diff(starts) / 1e3 if len(starts) > 1 else np.zeros(0)
        return {"lat_ms": lat, "gap_ms": gap}

