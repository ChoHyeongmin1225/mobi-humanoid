"""v2: 내보낸 걷기 정책을 numpy만으로 돌린다 — 보드(리눅스 쪽)가 할 계산과 같은 것이다.

    from sim.v2.policy_net import Policy
    p = Policy("software/sim/v2/policy")                 # policy.npz + policy.json(`sim.v2.export`가 쓴다)
    target = p.step(gyro, gravity, q, qd, command, gesture)      # 다리 관절의 목표 각(rad) — p.spec["action_joints"] 순서

한 번 부르는 것이 제어 한 주기(spec["policy_hz"] — 50 Hz)다. 넣는 값:
- gyro: 몸통의 각속도(rad/s, 몸통 좌표 — x 앞 · y 왼쪽 · z 위).
- gravity: 몸통 좌표에서 본 중력 방향(길이 1 — 똑바로 서면 0, 0, −1).
- q · qd: 관절 각(rad) · 속도(rad/s), spec["joints"] 순서(20개 — 서보에서 되읽은 값).
- command: 걷기 명령(앞 m/s, 옆 m/s — 왼쪽 +, 돌기 rad/s — 왼쪽으로 +).
- gesture: 팔 · 목이 지금 받고 있는 목표 각(rad), spec["gesture_joints"] 순서(8개). 몸짓이 없으면 None(서기 자세).
관측 한 줄의 순서는 spec["obs"]에 있다: 각속도 · 중력 방향 · (관절 각 − 서기 자세) · 관절 속도 · 직전 행동 · 명령 · (몸짓 목표 − 서기 자세).
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np


class Policy:
    def __init__(self, folder, weights: str = "float32"):
        """weights: 가중치 정밀도 — "float32"(내보낸 그대로, 기본) 또는 "float16"(가중치 넷만 반정밀도로 반올림한 값 — 펌웨어
        gen/policy_data.h가 쓰는 바로 그 수. 계산은 그대로 float32)."""
        assert weights in ("float32", "float16"), weights
        folder = Path(folder)
        self.spec = S = json.loads((folder / "policy.json").read_text(encoding="utf-8"))
        z = np.load(folder / "policy.npz")
        self.mean, self.std = z["mean"].astype(np.float32), z["std"].astype(np.float32)
        self.W = [z[f"W{i}"].astype(np.float32) for i in range(S["layers"])]
        if weights == "float16":
            self.W = [w.astype(np.float16).astype(np.float32) for w in self.W]
        self.b = [z[f"b{i}"].astype(np.float32) for i in range(S["layers"])]
        self.default = np.array(S["default_pose"], np.float32)                     # spec["joints"] 순서
        self.act_ids = [S["joints"].index(j) for j in S["action_joints"]]
        self.ges_ids = [S["joints"].index(j) for j in S.get("gesture_joints", [])]
        self.n_obs, self.n_act = int(self.mean.shape[0]), int(self.b[-1].shape[0])
        assert self.n_obs == sum(n for _name, n in S["obs"]), "관측 칸 수가 설명과 다르다"
        self.prev = np.zeros(self.n_act, np.float32)

    def reset(self):
        self.prev[:] = 0.0

    def act(self, obs) -> np.ndarray:
        """관측(…, 칸 수) → 행동(…, 관절 수). 정규화 → 선형 · ELU → 선형."""
        h = (np.asarray(obs, np.float32) - self.mean) / (self.std + np.float32(self.spec["eps"]))
        last = len(self.W) - 1
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            h = h @ W.T + b
            if i < last:
                h = np.where(h > 0, h, np.expm1(np.minimum(h, 0)))                 # ELU
        return h

    def observe(self, gyro, gravity, q, qd, command, gesture=None, prev=None) -> np.ndarray:
        q, qd = np.asarray(q, np.float32), np.asarray(qd, np.float32)
        parts = [np.asarray(gyro, np.float32), np.asarray(gravity, np.float32), q - self.default, qd, self.prev if prev is None else np.asarray(prev, np.float32),
                 np.asarray(command, np.float32)]
        if self.ges_ids:
            g = self.default[self.ges_ids] if gesture is None else np.asarray(gesture, np.float32)
            parts.append(g - self.default[self.ges_ids])
        return np.concatenate(parts, axis=-1)

    def targets(self, action) -> np.ndarray:
        """행동 → 관절 목표 각(rad): 서기 자세 + 배율 × 행동."""
        return self.default[self.act_ids] + np.float32(self.spec["action_scale"]) * np.asarray(action, np.float32)

    def step(self, gyro, gravity, q, qd, command, gesture=None) -> np.ndarray:
        a = self.act(self.observe(gyro, gravity, q, qd, command, gesture))
        self.prev = a.astype(np.float32)
        return self.targets(a)
