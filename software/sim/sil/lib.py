"""PC용으로 빌드한 펌웨어 코어(out/sil/libfw.so)를 파이썬에서 부른다(ctypes). 관절 배열은 모두 펌웨어 관절 순서(서보 ID − 1)다."""
from __future__ import annotations

import ctypes as C

import numpy as np

from sim.sil.build import lib_path

FP = C.POINTER(C.c_float)


def _f(a) -> np.ndarray:
    return np.ascontiguousarray(a, dtype=np.float32)


def _p(a: np.ndarray):
    return a.ctypes.data_as(FP)


U8P = C.POINTER(C.c_uint8)


class HalCallbacks(C.Structure):
    _fields_ = [("micros", C.CFUNCTYPE(C.c_uint32)), ("bus_write", C.CFUNCTYPE(None, U8P, C.c_uint16)), ("bus_read", C.CFUNCTYPE(C.c_uint16, U8P, C.c_uint16, C.c_uint32)),
                ("bus_baud", C.CFUNCTYPE(None, C.c_uint32)), ("imu_read", C.CFUNCTYPE(C.c_int, FP, FP)), ("link_read", C.CFUNCTYPE(C.c_uint16, U8P, C.c_uint16)),
                ("link_write", C.CFUNCTYPE(None, U8P, C.c_uint16)), ("phone_present", C.CFUNCTYPE(C.c_int)), ("power_button", C.CFUNCTYPE(C.c_int)),
                ("power_off", C.CFUNCTYPE(None, C.c_int)), ("flag_get", C.CFUNCTYPE(C.c_uint8)), ("flag_set", C.CFUNCTYPE(None, C.c_uint8))]


class Board:
    """PC 쪽 가짜 보드(HAL): 서보 버스(sim.sil.bus.SimBus), IMU, BLE 브리지 UART, 스위치·버튼·OFF 핀, 꺼져도 남는 표시.
    시계는 버스의 것을 쓴다(통신에 걸린 시간만큼 간다) — 그 밖의 계산 시간은 tick(us)로 더한다."""

    def __init__(self, bus):
        self.bus = bus
        self.imu = None                # () → (gyro[3], accel[3]) 또는 None
        self.link_in = bytearray()     # 폰 → 보드(펌웨어가 읽을 것)
        self.link_out = bytearray()    # 보드 → 폰
        self.phone, self.button, self.off_pin, self.flag = True, False, False, 0
        self.off_log = []              # (시각, High?) — OFF 핀이 바뀐 때

    def tick(self, us: float):
        self.bus.t += us * 1e-6
        self.bus.plant.advance_to(self.bus.t)

    def callbacks(self) -> HalCallbacks:
        F = dict(HalCallbacks._fields_)

        def bus_write(p, n):
            self.bus.write(bytes(p[:n]))

        def bus_read(p, n, timeout):
            d = self.bus.read(n, timeout)
            for i, x in enumerate(d):
                p[i] = x
            return len(d)

        def imu_read(g, a):
            v = self.imu() if self.imu else None
            if v is None:
                return 0
            for i in range(3):
                g[i], a[i] = float(v[0][i]), float(v[1][i])
            return 1

        def link_read(p, n):
            k = min(n, len(self.link_in))
            for i in range(k):
                p[i] = self.link_in[i]
            del self.link_in[:k]
            return k

        def link_write(p, n):
            self.link_out += bytes(p[:n])

        def power_off(h):
            if bool(h) != self.off_pin:
                self.off_log.append((self.bus.t, bool(h)))
            self.off_pin = bool(h)

        def flag_set(v):
            self.flag = int(v)

        self._keep = HalCallbacks(F["micros"](lambda: int(self.bus.t * 1e6) & 0xFFFFFFFF), F["bus_write"](bus_write), F["bus_read"](bus_read),
                                  F["bus_baud"](lambda b: self.bus.set_baud(b)), F["imu_read"](imu_read), F["link_read"](link_read), F["link_write"](link_write),
                                  F["phone_present"](lambda: int(self.phone)), F["power_button"](lambda: int(self.button)), F["power_off"](power_off),
                                  F["flag_get"](lambda: int(self.flag)), F["flag_set"](flag_set))
        return self._keep


class Core:
    """펌웨어 코어의 계산을 하나씩 부르는 얇은 층(대조 시험용). 전역 상태를 쓰므로 프로세스에 하나만 둔다."""

    def __init__(self, force_build: bool = False):
        L = self.L = C.CDLL(str(lib_path(force_build)))
        L.fw_joint_name.restype = C.c_char_p
        L.fw_joint_name.argtypes = [C.c_int]
        L.fw_step_time.restype = C.c_float
        L.fw_step_time.argtypes = [C.c_float]
        L.fw_kin.argtypes = [FP, FP, C.c_float, C.c_float, FP, FP]
        L.fw_est_reset.argtypes = [C.c_float]
        L.fw_est_set.argtypes = [C.c_float, C.c_float, C.c_float]
        L.fw_est_update.argtypes = [FP, C.c_float, C.c_float, FP, C.c_int, FP, FP, FP]
        L.fw_policy_act.argtypes = [FP, FP]
        L.fw_walk_step.argtypes = [FP, FP, FP, FP, FP, FP, FP, FP, C.c_int]
        L.fw_walk_commit.argtypes = [FP, FP]
        L.fw_walk_state.argtypes = [FP, FP, FP]
        L.fw_monitor_check.argtypes = [FP, C.POINTER(C.c_uint32)]
        L.fw_monitor_check.restype = C.c_int
        L.fw_hal_set.argtypes = [C.POINTER(HalCallbacks)]
        L.fw_dxl_crc.argtypes = [U8P, C.c_uint16]
        L.fw_dxl_crc.restype = C.c_uint16
        L.fw_dxl_build.argtypes = [U8P, C.c_uint8, C.c_uint8, U8P, C.c_uint16]
        L.fw_dxl_build.restype = C.c_uint16
        L.fw_dxl_parse.argtypes = [U8P, C.c_uint16, U8P, U8P, U8P, C.POINTER(C.c_uint16), C.POINTER(C.c_uint16)]
        L.fw_servos_torque.argtypes = [C.c_uint32, C.c_int]
        L.fw_servos_read.argtypes = [FP, FP, C.POINTER(C.c_uint32)]
        L.fw_servos_write_goal.argtypes = [FP, C.c_uint32]
        L.fw_servos_write_pwm.argtypes = [C.c_uint32, C.c_uint16]
        L.fw_servos_write_profile.argtypes = [C.c_uint32, C.c_uint32, C.c_uint32]
        L.fw_servos_read_health.argtypes = [C.c_int]
        L.fw_servos_mask.argtypes = [C.c_int]
        L.fw_servos_mask.restype = C.c_uint32
        L.fw_servos_health.argtypes = [U8P, C.POINTER(C.c_uint16), U8P, U8P]
        L.fw_servos_battery.restype = C.c_float
        L.fw_bus_counts.argtypes = [C.POINTER(C.c_uint32)]
        self.board = None
        self.nj = int(L.fw_nj())
        self.joints = [L.fw_joint_name(i).decode() for i in range(self.nj)]

    def order(self, names) -> np.ndarray:
        """names(다른 순서의 관절 이름 목록)에서 펌웨어 순서로 뽑는 색인: x_fw = x[order]."""
        names = list(names)
        return np.array([names.index(j) for j in self.joints])

    def kin(self, q, qd, roll, pitch, gyro) -> dict:
        out = np.zeros(12, np.float32)
        q, qd, g = _f(q), _f(qd), _f(gyro)
        self.L.fw_kin(_p(q), _p(qd), float(roll), float(pitch), _p(g), _p(out))
        return {"com": out[0:3].copy(), "vcom": out[3:6].copy(), "sole_l": out[6:9].copy(), "sole_r": out[9:12].copy()}

    def est_reset(self, dt: float, sigma=None, sigma_v=None, tau=None):
        self.L.fw_est_reset(float(dt))
        if sigma is not None:
            self.L.fw_est_set(float(sigma), float(sigma_v), float(tau))

    def est_update(self, q, roll, pitch, gyro, dv=None):
        cap, diag = np.zeros(4, np.float32), np.zeros(3, np.float32)
        q, g = _f(q), _f(gyro)
        d = _f(dv if dv is not None else (0.0, 0.0))
        self.L.fw_est_update(_p(q), float(roll), float(pitch), _p(g), int(dv is not None), _p(d), _p(cap), _p(diag))
        return cap, diag

    def policy_act(self, obs, n_act: int) -> np.ndarray:
        act = np.zeros(n_act, np.float32)
        o = _f(obs)
        self.L.fw_policy_act(_p(o), _p(act))
        return act

    def step_time(self, v: float) -> float:
        return float(self.L.fw_step_time(float(v)))

    def walk_reset(self):
        self.L.fw_walk_reset()

    def walk_step(self, cmd, gyro, grav, q, qd, cap, n_aj: int, accept=True):
        want, tgt = np.zeros(n_aj, np.float32), np.zeros(self.nj, np.float32)
        a = [_f(x) for x in (cmd, gyro, grav, q, qd, cap)]
        self.L.fw_walk_step(*[_p(x) for x in a], _p(want), _p(tgt), int(bool(accept)))
        return want, tgt

    def walk_commit(self, cmd, accepted):
        c, a = _f(cmd), _f(accepted)
        self.L.fw_walk_commit(_p(c), _p(a))

    def walk_state(self, n_obs: int):
        ph, T, obs = C.c_float(), C.c_float(), np.zeros(n_obs, np.float32)
        self.L.fw_walk_state(C.byref(ph), C.byref(T), _p(obs))
        return float(ph.value), float(T.value), obs

    def monitor_check(self, q):
        """자기 충돌 감시: (−1 통과 · −2 범위 밖 · 아니면 막는 쌍 번호, (굵은 검사 수, 고운 검사 수))."""
        t = (C.c_uint32 * 2)()
        a = _f(q)
        r = int(self.L.fw_monitor_check(_p(a), t))
        return r, (int(t[0]), int(t[1]))

    # ---- HAL·서보 통신
    def attach(self, board: Board):
        """가짜 보드를 펌웨어의 HAL로 건다."""
        self.board = board
        self.L.fw_hal_set(C.byref(board.callbacks()))

    def dxl_build(self, sid: int, inst: int, params: bytes) -> bytes:
        out = (C.c_uint8 * (len(params) * 2 + 32))()
        prm = (C.c_uint8 * max(1, len(params)))(*params)
        n = self.L.fw_dxl_build(out, sid, inst, prm, len(params))
        return bytes(out[:n])

    def dxl_parse(self, buf: bytes):
        """→ (결과 코드, ID, 명령, 매개변수, 쓴 바이트 수)."""
        b = (C.c_uint8 * max(1, len(buf)))(*buf)
        prm = (C.c_uint8 * 256)()
        i, inst, n, used = C.c_uint8(), C.c_uint8(), C.c_uint16(), C.c_uint16()
        rc = self.L.fw_dxl_parse(b, len(buf), C.byref(i), C.byref(inst), prm, C.byref(n), C.byref(used))
        return rc, i.value, inst.value, bytes(prm[:n.value]), used.value

    def servos_read(self):
        pos, vel, fresh = np.zeros(self.nj, np.float32), np.zeros(self.nj, np.float32), C.c_uint32()
        rc = self.L.fw_servos_read(_p(pos), _p(vel), C.byref(fresh))
        return rc, pos, vel, int(fresh.value)

    def servos_write_goal(self, q, mask=0xFFFFF) -> int:
        a = _f(q)
        return int(self.L.fw_servos_write_goal(_p(a), mask))

    def servos_health(self) -> dict:
        t, v, h, b = (C.c_uint8 * self.nj)(), (C.c_uint16 * self.nj)(), (C.c_uint8 * self.nj)(), (C.c_uint8 * self.nj)()
        self.L.fw_servos_health(t, v, h, b)
        return {"temp": list(t), "volt_mv": list(v), "hw_err": list(h), "bad_item": list(b)}

    def bus_counts(self) -> dict:
        c = (C.c_uint32 * 4)()
        self.L.fw_bus_counts(c)
        return dict(zip(("tx", "rx", "timeout", "crc"), map(int, c)))
