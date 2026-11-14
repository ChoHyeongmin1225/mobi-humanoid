"""학습한 보행 정책의 신경망 계산(numpy만 — 설계 환경과 학습 환경이 같이 쓴다, OpenCR의 계산과 같은 꼴).

정책 = 관측 정규화((x − 평균) ÷ (표준편차 + eps)) → 선형·ELU 층들 → 선형(행동 평균). 파일은 sim/walk/rl/export.py가 만든다.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np


class Policy:
    def __init__(self, run):
        run = Path(run)
        self.spec = json.loads((run / "policy.json").read_text(encoding="utf-8"))
        z = np.load(run / "policy.npz")
        self.mean, self.std = z["mean"], z["std"]
        self.layers = [(z[f"W{i}"], z[f"b{i}"]) for i in range(self.spec["layers"])]

    def act(self, obs: np.ndarray) -> np.ndarray:
        h = (obs - self.mean) / (self.std + self.spec["eps"])
        for i, (W, b) in enumerate(self.layers):
            h = h @ W.T + b
            if i < len(self.layers) - 1:
                h = np.where(h > 0, h, np.expm1(np.minimum(h, 0.0)))        # ELU
        return h
