"""조건 B1(ToddlerBot식: ZMP 참조를 따라 하는 PPO)의 참조 동작 표 — 지금 걸음 생성기(ZMP 미리보기 + LIPM, 1호기 게이트 걸음새)의 관절 계획.

    python -m sim.walk.rl_ref          # → sim/walk/rl/zmp_ref.npz (생성 파일)

속도마다 꾸준한 걸음 한 활보(왼발 휘두르기부터)의 역운동학 관절각을 위상으로 나눠 담는다. 시뮬은 돌리지 않는다(계획만).
참조는 걸음 생성기가 풀리는 속도까지만 있다(params/walk.yaml rl.ref.speeds) — 그 위 명령에는 가장 빠른 참조를 쓴다.
걸음 위상의 약속은 학습 환경과 같다: 위상 0~0.5가 왼발의 반 주기이고 0.25가 왼발 휘두르기 가운데.
"""
from __future__ import annotations

import math

import numpy as np

from cad import ROOT
from sim import walk

DST = ROOT / "software" / "sim" / "walk" / "rl" / "zmp_ref.npz"


def build() -> dict:
    from sim.stage3 import scenarios as sc
    from sim.stage3.gate31 import resolve
    C = walk.cfg()
    P = walk.robot_params()
    g = P.stage3.gait
    opt = resolve(P, C["robot"]["option"])
    sim = sc.Sim(opt["variant"], P, None, volts=float(C["robot"]["volts"]), kinds=opt["kinds"], gear=opt["gear"])
    w = sc.Walker(sim, P)
    T = float(g.step_s)
    hz = P.stage3.policy_hz
    n_step = int(round(T * hz))
    speeds = [float(v) for v in C["rl"]["ref"]["speeds"]]
    qs, sts = [], []
    for vx in speeds:
        w.ik_miss = 0
        steps = sc.gait.plan(P, 12, vx=vx, step_s=T)
        tr = sc.gait.trajectory(P, steps, 1.0 / hz, zc=w.zc, step_s=T, sway=float(g.sway))
        Q, _ff, _lead = w.precompute(tr, w.origin, None, None, None)
        if w.ik_miss:
            raise ValueError(f"참조 걸음이 풀리지 않는다: {vx} m/s (역운동학 실패 {w.ik_miss})")
        ph = list(tr["phase"])
        k0 = next(k for k in range(6 * n_step, len(ph)) if ph[k] == "ss_r" and ph[k - 1] != "ss_r")     # 꾸준해진 뒤 왼발 휘두르기(오른발 지지) 시작
        seg = slice(k0, k0 + 2 * n_step)
        qs.append(np.radians(np.asarray(Q)[seg]))
        sts.append(np.array([[p in ("ds", "ss_l"), p in ("ds", "ss_r")] for p in ph[seg]]))
        n_ss = sum(1 for p in ph[k0:k0 + n_step] if p == "ss_r")
    st = sc.stand_pose(P, w.knee)
    stand = np.array([math.radians(st.get(j, 0.0)) for j in sim.joints])
    # 표본 0의 위상: 왼발 휘두르기 가운데(표본 n_ss ÷ 2)가 위상 0.25가 되게
    phase0 = 0.25 - 0.5 * n_ss / (2 * n_step)
    return {"joints": np.array(sim.joints), "speeds": np.array(speeds), "q": np.array(qs), "stance": np.array(sts), "T": T, "phase0": phase0, "stand": stand}


def main():
    r = build()
    np.savez_compressed(DST, **r)
    print(DST.name, "속도", r["speeds"], "표본", r["q"].shape, "걸음 시간", r["T"], "위상0", round(float(r["phase0"]), 4),
          "무릎 범위°", np.degrees(r["q"][..., list(r["joints"]).index("l_knee")]).min().round(1), np.degrees(r["q"][..., list(r["joints"]).index("l_knee")]).max().round(1))


if __name__ == "__main__":
    main()
