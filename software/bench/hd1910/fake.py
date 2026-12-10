"""가짜 HD-1910 한 개의 움직임(드라이런용) — 학습 모델(`software/sim/v2/stage_e.yaml`, `sim.v2.cpu_walk.Plant.step`)과 같은 식.

한 걸음(0.5 ms):
| 차례 | 계산 |
| --- | --- |
| 1 | 목표 위치는 `lag_ms` 뒤에 들어간다(명령 지연) |
| 2 | 모터 토크 τ = kp(P, V) × (목표 − 위치) − kd × 속도. kp = `kp_per_p` × P × V ÷ 7.4, kd = kt · ke ÷ R |
| 3 | 모터 곡선으로 자른다: 스톨 kt·V/R, 무부하 속도 V/ke, 상한 `limit` |
| 4 | 마른 마찰 = 기본 × s(ω) + 배율 × (load + load_stribeck × s(ω)) × \\|τ\\| — 멈춰 있으면 붙는다 |
| 5 | 팔 · 추(`rig`)의 중력과 관성 |
| 6 | 온도: 1차(코일 열 I²R, I = τ ÷ kt) |

실물로 확인한 식이 아니다 — 측정 스크립트가 잴 거리를 주려는 것. 참값(`Truth`)을 바꿔 `fit.py`가 되찾는지 본다.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, fields

STEPS = 4096
RAD = 2 * math.pi / STEPS          # 1걸음(rad)
G = 9.81


@dataclass
class Truth:
    """가짜 서보의 참값. 기본은 stage_e.yaml(HD1910_bam · servo_model.friction)과 같다."""
    R: float = 4.910
    kt: float = 0.605
    ke: float = 0.643
    limit: float = 0.912             # 토크 상한(N·m)
    armature: float = 0.00178        # 출력축에서 본 회전자 관성(kg·m²)
    base: float = 0.0158
    stribeck: float = 0.0096
    load: float = 0.2267
    load_stribeck: float = 0.2007
    w_stribeck: float = 0.9465
    alpha: float = 1.522
    load_scale: float = 0.9          # 학습은 0.6~1.2에서 뽑는다 — 가운데
    kp_per_p: float = 0.2001         # 서보 P 1 → N·m/rad(7.4 V) — sim.v2.fw.plant_bus.KP_PER_P
    v_ref: float = 7.4
    lag_ms: float = 6.0              # 목표를 받은 뒤 움직이기 시작할 때까지(서보 안)
    supply_v: float = 7.4
    ccw_positive: bool = True        # 위치 값이 느는 쪽 = 혼 쪽에서 보아 반시계
    speed_sign: int = 1              # 현재 속도의 부호(+1 = 위치가 느는 쪽이 +)
    cal_mid: int = 2048              # 가운데 맞추기(0x0B)의 목표
    therm_r: float = 15.0            # 열저항(K/W)
    therm_tau: float = 300.0         # 열 시간 상수(s)
    ambient_c: float = 25.0
    current_ma: float = 6.5          # 현재 전류 1눈금(mA)
    load_full: int = 1000            # 현재 부하 1000 = 듀티 100%
    usb_ms: float = 1.0              # 어댑터 한 번 주고받기에 더해지는 시간(USB)

    @classmethod
    def parse(cls, text: str | None) -> "Truth":
        """'kt=0.58,lag_ms=4,ccw_positive=0' → Truth."""
        t = cls()
        if not text:
            return t
        kinds = {f.name: f.type for f in fields(cls)}
        for item in text.split(","):
            if not item.strip():
                continue
            k, v = (s.strip() for s in item.split("=", 1))
            if k not in kinds:
                raise SystemExit(f"--dry-truth: 모르는 이름 {k} (쓸 수 있는 것: {', '.join(kinds)})")
            kind = kinds[k]
            if kind == "bool":
                val = v.lower() in ("1", "true", "yes", "y")
            elif kind == "int":
                val = int(float(v))
            else:
                val = float(v)
            setattr(t, k, val)
        return t

    def kd(self) -> float:
        return self.kt * self.ke / self.R


class SimServo:
    """서보 하나. 위치는 엔코더 걸음(실수)으로 들고, 레지스터 값은 DryPort가 이것에서 만든다."""

    DT = 0.0005

    def __init__(self, truth: Truth, enc: float = 2048.0):
        self.T = truth
        self.enc = float(enc)        # 엔코더(걸음)
        self.w = 0.0                 # 속도(rad/s, 위치가 느는 쪽 +)
        self.tau = 0.0               # 모터 토크(N·m, 직전 걸음)
        self.temp = truth.ambient_c
        self.t = 0.0
        self.goal = self.enc         # 지금 쓰는 목표(엔코더 걸음)
        self.queue = deque()         # (들어갈 시각, 목표)
        self.torque_on = False
        self.p_gain = 32
        self.lever = None            # {"g0": N·m(수평), "j": kg·m², "q_h": 수평일 때 엔코더, "up": ±1} — 축이 수평일 때
        self.j_extra = 0.0

    # ---- 바깥에서
    def command(self, t: float, goal_enc: float):
        self.queue.append((t + self.T.lag_ms * 1e-3, float(goal_enc)))

    def set_torque(self, on: bool, goal_enc: float):
        if on and not self.torque_on:
            self.goal = float(goal_enc)
            self.queue.clear()
        self.torque_on = bool(on)

    def volts(self) -> float:
        return self.T.supply_v

    def current_a(self) -> float:
        return self.tau / self.T.kt

    def duty(self) -> float:
        V = self.volts()
        return (self.tau * self.T.R / self.T.kt + self.T.ke * self.w) / V if V > 0 else 0.0

    # ---- 물리
    def _ext(self, enc: float) -> float:
        L = self.lever
        if not L:
            return 0.0
        phi = L["up"] * (enc - L["q_h"]) * RAD
        return -L["up"] * L["g0"] * math.cos(phi)

    def _motor(self, enc: float, w: float) -> float:
        T = self.T
        if not self.torque_on:
            return 0.0
        V = self.volts()
        kp = T.kp_per_p * self.p_gain * V / T.v_ref
        tau = kp * (self.goal - enc) * RAD - T.kd() * w
        stall, w0 = T.kt * V / T.R, V / T.ke
        edge = w0 * (1.0 + T.limit / stall)
        wc = max(-edge, min(edge, w))
        lo = max(stall * (-1.0 - wc / w0), -T.limit)
        hi = min(stall * (1.0 - wc / w0), T.limit)
        return max(lo, min(hi, tau))

    def _friction(self, w: float, tau: float) -> float:
        T = self.T
        e = math.exp(-(abs(w) / T.w_stribeck) ** T.alpha)
        return T.base + T.stribeck * e + T.load_scale * (T.load + T.load_stribeck * e) * abs(tau)

    def _heat(self, dt: float):
        T = self.T
        p = self.current_a() ** 2 * T.R
        inf = T.ambient_c + p * T.therm_r
        self.temp = inf + (self.temp - inf) * math.exp(-dt / T.therm_tau)

    def _stuck(self) -> bool:
        if self.w != 0.0:
            return False
        tau = self._motor(self.enc, 0.0)
        return abs(tau + self._ext(self.enc)) <= self._friction(0.0, tau)

    def advance(self, t_end: float):
        dt = self.DT
        J = self.T.armature + (self.lever or {}).get("j", 0.0) + self.j_extra
        while self.t < t_end - 1e-12:
            if self.queue and self.queue[0][0] <= self.t:
                self.goal = self.queue.popleft()[1]
            nxt = self.queue[0][0] if self.queue else math.inf
            if self._stuck() and nxt > self.t + dt:          # 붙어 있다 — 다음 목표나 끝까지 한 번에(열만)
                until = min(t_end, nxt)
                self.tau = self._motor(self.enc, 0.0)
                self._heat(until - self.t)
                self.t = until
                continue
            tau = self._motor(self.enc, self.w)
            self.tau = tau
            net = tau + self._ext(self.enc)
            f = self._friction(self.w, tau)
            if self.w == 0.0:
                a = (net - math.copysign(f, net)) / J if abs(net) > f else 0.0
                w_new = self.w + a * dt
            else:
                w_new = self.w + (net - math.copysign(f, self.w)) / J * dt
                if w_new * self.w < 0.0:                     # 마찰이 멈춰 세웠다
                    w_new = 0.0
            self.w = w_new
            self.enc += w_new * dt / RAD
            self._heat(dt)
            self.t += dt
