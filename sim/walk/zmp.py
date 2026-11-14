"""조건 B0: 지금 걸음(ZMP 미리보기 + LIPM, 열린 루프 + IMU 발목 보정 — sim.stage3.scenarios.Walker)을 기록기와 함께 돌린다.

sim.stage3.gate31.walk31과 같은 순서(서보 구성 → 서기 → 앞뒤 추정 수렴 → 걷기)이고, 걷기 시작 때 기록기를 건다.
"""
from __future__ import annotations

import math

import numpy as np

from sim import walk
from sim.stage3 import scenarios as sc
from sim.stage3.gate import _Override
from sim.stage3.gate31 import resolve
from sim.walk.record import Recorder

GAIT_KEYS = ("knee", "step_s", "double_ratio", "step_height", "sway", "lean")


def gait_params(P, gp: dict | None = None) -> dict:
    g = P.stage3.gait
    out = {k: float(g.get(k, 0.0)) for k in GAIT_KEYS}
    out.update({k: float(v) for k, v in (gp or {}).items() if k in GAIT_KEYS})
    return out


def run(P, vx: float, gp: dict | None = None, seconds: float = 16.0, option: str | None = None, volts: float | None = None,
        rand: dict | None = None, every: int | None = None, phone: bool = False, on_start=None, servo_set: str | None = None,
        backlash_deg: float = 0.0, only=None):
    """한 번 걷기. 반환: {"ok", "fell_at", "cfg", "plan_mm", "moved_mm", "ik_miss", "plan_speed_ratio"}, GaitLog(못 걸으면 None).
    on_start(sim, walker): 걷기 직전에 부른다(밀기 시험이 힘을 거는 자리).
    servo_set: W1 서보 묶음 이름(params/walk.yaml servo_model.sets 또는 'spec'). 없으면 사양서 서보(sim.stage3.servo.Sim) 그대로.
    걸음을 만드는 쪽(Walker)은 어느 묶음이든 사양서의 이름값 게인만 안다."""
    C = walk.cfg()
    option = option or C["robot"]["option"]
    volts = float(C["robot"]["volts"] if volts is None else volts)
    every = int(C["metrics"]["record_every"] if every is None else every)
    cfg = gait_params(P, gp)
    cfg["vx"] = float(vx)
    opt = resolve(P, option)
    with _Override(P.stage3.gait, {"step_height": cfg["step_height"], "double_ratio": cfg["double_ratio"]}):
        if servo_set is None and not backlash_deg:
            sim = sc.Sim(opt["variant"], P, rand, volts=volts, kinds=opt["kinds"], gear=opt["gear"])
        else:
            from sim.walk.servo import WalkSim
            sim = WalkSim(opt["variant"], P, rand, volts=volts, kinds=opt["kinds"], gear=opt["gear"], servo_set=servo_set or "spec",
                          backlash_deg=backlash_deg, only=only)
        try:
            w = sc.Walker(sim, P, knee=cfg["knee"])
        except ValueError as e:
            return {"ok": False, "error": str(e)[:80], "cfg": cfg}, None
        sc.settle(sim, P, knee=w.knee)
        w.pre_stand()
        T = cfg["step_s"]
        steps = sc.gait.plan(P, int(round(seconds / T)), vx=cfg["vx"], step_s=T)
        tr = sc.gait.trajectory(P, steps, 1.0 / P.stage3.policy_hz, zc=w.zc, step_s=T, sway=cfg["sway"])
        fy = P.leg.hip_spacing / 2 / 1000
        lean = math.radians(cfg["lean"])

        def roll_fn(k, ph):
            if not lean:
                return 0.0
            fl, fr = tr["foot"]["l"][k], tr["foot"]["r"][k]
            mid = (fl[:2] + fr[:2]) / 2
            yw = 0.5 * (fl[3] + fr[3])
            d = float(np.dot(tr["com"][k] - mid, [-math.sin(yw), math.cos(yw)]))
            return -lean * float(np.clip(d / fy, -1.0, 1.0))
        rec = Recorder(sim, every=every, phone=phone, chain=sim.on_step)
        sim.on_step = rec
        if on_start is not None:
            on_start(sim, w)
        try:
            ok = w.run_traj(tr, roll_fn=roll_fn)
        except ValueError as e:
            return {"ok": False, "error": str(e)[:80], "cfg": cfg}, None
    qd = np.abs(np.gradient(np.radians(w.plan_Q), float(tr["t"][1] - tr["t"][0]), axis=0))
    vr = {j: round(float(qd[:, i].max() / sim.w0[i]), 3) for i, j in enumerate(sim.joints) if any(x in j for x in ("hip", "knee", "ankle"))}
    info = {"ok": bool(ok), "fell_at": None if ok else round(float(sim.d.time), 2), "cfg": cfg,
            "plan_mm": round(float(np.linalg.norm(tr["com"][-1] - tr["com"][0])) * 1000, 1),
            "moved_mm": round(float(np.linalg.norm(sim.d.qpos[:2] - w.origin)) * 1000, 1), "ik_miss": int(w.ik_miss),
            "plan_speed_ratio": vr, "z_pelvis": round(float(w.z_pelvis), 4), "zc": round(float(w.zc), 4)}
    lg = rec.log(C["robot"]["leg_m"])
    lg.meta.update({"plan": {"vx": cfg["vx"], **{k: cfg[k] for k in GAIT_KEYS}}})
    return info, lg
