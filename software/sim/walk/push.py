"""밀림 회복(보행 연구 지표): 걷는 중에 몸통을 밀었을 때 넘어지지 않는 가장 큰 충격량(N·s) — 앞·뒤·옆.

    python -m sim.walk.push b0 [--jobs N]     # 조건 B0(지금 걸음, 1호기 게이트 걸음새 0.10 m/s) → out/reports/walk_w0_push.json

방법: 몸통(base_link)에 수평 힘을 push_s 동안 고르게 건다(충격량 = 힘 × 시간). 미는 때는 걸음 위상 n개(한 활보를 고르게 나눈 시각)이고,
방향마다 위상마다 이분법으로 '버티는 가장 큰 충격량'을 찾는다. 버팀 = 민 뒤 끝까지 넘어지지 않고 계획 거리의 moved_min 넘게 간 것.
방향의 값은 위상들 가운데 가장 작은 값(가장 불리한 때)과 가운데 값을 같이 낸다. 걷는 방법은 run(impulse_fn)으로 바꿔 끼운다(W2에서 정책).
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import time

import numpy as np
import yaml

from cad import ROOT
from sim import walk

OUT = ROOT / "out" / "reports" / "walk_w0_push.json"
DIRS = {"front": 0.0, "back": 180.0, "left": 90.0, "right": -90.0}     # 미는 방향(로봇 x에서 y 쪽으로 deg). front = 앞으로 밀림


class Pusher:
    """on_step에 걸어 t0부터 push_s 동안 몸통에 수평 힘을 건다."""

    def __init__(self, sim, t0: float, impulse: float, deg: float, push_s: float, chain=None):
        self.b = sim.m.body("base_link").id
        self.t0, self.t1 = t0, t0 + push_s
        f = impulse / push_s
        self.f = np.array([f * math.cos(math.radians(deg)), f * math.sin(math.radians(deg)), 0.0])
        self.chain = chain

    def __call__(self, sim):
        t = sim.d.time
        sim.d.xfrc_applied[self.b, :3] = self.f if self.t0 <= t < self.t1 else 0.0
        if self.chain is not None:
            self.chain(sim)


def b0_trial(args) -> bool:
    """지금 걸음(B0)으로 한 번 밀어 본다 → 버텼는가."""
    from sim.walk import zmp
    vx, gp, seconds, t_push, impulse, deg = args
    C = walk.cfg()
    P = walk.robot_params()

    def on_start(sim, w):
        sim.on_step = Pusher(sim, sim.d.time + t_push, impulse, deg, C["push"]["push_s"], chain=sim.on_step)
    info, _lg = zmp.run(P, vx, gp, seconds=seconds, on_start=on_start, every=1000)
    return bool(info.get("ok") and info["moved_mm"] >= C["push"]["moved_min"] * info["plan_mm"])


def search(trial, base_args: tuple, t_pushes, log=print, jobs=8) -> dict:
    """trial(base_args + (t_push, impulse, deg)) → bool. 방향 × 위상마다 이분법."""
    C = walk.cfg()["push"]
    lo0, hi0, iters = 0.0, float(C["impulse_max"]), int(C["iters"])
    state = {(d, i): [lo0, hi0] for d in DIRS for i in range(len(t_pushes))}
    with mp.get_context("spawn").Pool(jobs) as pool:
        # 먼저 상한에서도 버티는지
        keys = list(state)
        res = pool.map(trial, [base_args + (t_pushes[i], hi0, DIRS[d]) for d, i in keys])
        for k, ok in zip(keys, res):
            if ok:
                state[k] = [hi0, hi0]
        for _ in range(iters):
            keys = [k for k, (a, b) in state.items() if b - a > 1e-9]
            if not keys:
                break
            mids = [0.5 * sum(state[k]) for k in keys]
            res = pool.map(trial, [base_args + (t_pushes[i], m, DIRS[d]) for (d, i), m in zip(keys, mids)])
            for k, m, ok in zip(keys, mids, res):
                if ok:
                    state[k][0] = m
                else:
                    state[k][1] = m
    out = {}
    for d in DIRS:
        vals = [state[(d, i)][0] for i in range(len(t_pushes))]
        out[d] = {"min": round(min(vals), 3), "median": round(float(np.median(vals)), 3), "by_phase": [round(v, 3) for v in vals]}
        log(f"  {d:5s} 버티는 충격량: 가장 불리한 때 {out[d]['min']:.2f} N·s, 가운데 {out[d]['median']:.2f} N·s  {out[d]['by_phase']}")
    return out


def b0(jobs=8, log=print):
    C = walk.cfg()
    best = yaml.safe_load((ROOT / "software" / "sim" / "stage3" / "best33.yaml").read_text())["R3"]["fwd_10"]["gp"]
    T = float(best["step_s"])
    n = int(C["push"]["phases"])
    t_pushes = [float(C["push"]["after_s"] + 2 * T * i / n) for i in range(n)]
    t0 = time.time()
    log(f"B0(게이트 걸음새 0.10 m/s) 밀림 회복: 방향 4 × 위상 {n}, 이분법 {C['push']['iters']}번")
    res = search(b0_trial, (0.10, best, float(C["push"]["seconds"])), t_pushes, log, jobs)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps({"condition": "B0", "vx": 0.10, "gp": best, "push": C["push"], "result": res}, ensure_ascii=False, indent=1))
    log(f"→ {OUT} ({time.time() - t0:.0f}s)")
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("b0",))
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    b0(a.jobs)


if __name__ == "__main__":
    main()
