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
