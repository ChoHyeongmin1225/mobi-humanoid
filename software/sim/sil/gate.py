"""3단계 게이트의 서기(앞뒤 무게중심 추정 켬)를 펌웨어로 다시 돌려 파이썬 게이트와 견준다(SPEC 11장 4-1: '앞뒤 추정이 3.4 게이트와 같은 결과').

같은 무작위 벌(sim.stage3.gate.random_cases — 머리 질량·무게중심·마찰·서보 세기·이득·지연·IMU 잡음)마다:
  파이썬: sim.stage3.scenarios.stand(게이트의 제어 — 서기 자세 + IMU 발목 보정 + 앞뒤 추정)
  펌웨어: 같은 모델·같은 서보 값(사양서 묶음)에 펌웨어를 붙여 서기 모드로(펌웨어가 토크를 켜고 3초에 서기 자세로 간 뒤 버틴다)
넘어지지 않는지와 앞뒤 추정이 가라앉은 값(계획 무게중심 이동 mm)을 견준다.

    python -m sim.sil.gate [--n 64] [--jobs 8]      # → out/reports/stage41_stand_gate.json
"""
from __future__ import annotations

import argparse
import json
import multiprocessing as mp

import numpy as np

from cad import ROOT
from cad.params import load

OUT = ROOT / "out" / "reports" / "stage41_stand_gate.json"


def stand_job(args) -> dict:
    from sim.sil.harness import Sil
    from sim.stage3 import gate31 as g31
    from sim.stage3 import scenarios as sc
    from sim.walk.servo import WalkSim
    idx, case = args
    P = load()
    opt = g31.resolve(P, "R3")
    kw = {"volts": float(P.actuation.judge_voltage), "kinds": opt["kinds"], "gear": opt["gear"]}
    rand = None
    if case is not None:
        rand = dict(case)
        rand["com_mm"] = np.array(case["com_mm"])
    hold_s = 10.0
    # 파이썬 게이트(pre_s 동안 추정이 가라앉은 뒤 hold_s 버팀)
    sim, ok = sc.stand(P, opt["variant"], seconds=hold_s, rand=rand, sim_kw=kw)
    b_py = float(sim._cx.b) if getattr(sim, "_cx", None) is not None else 0.0
    # 펌웨어
    ws = WalkSim(opt["variant"], P, rand, volts=float(P.actuation.judge_voltage), kinds=opt["kinds"], servo_set="spec")
    ws.set_pose(sc.stand_pose(P))
    imu = {"imu_noise_deg": float(case["imu_noise_deg"]), "seed": int(case["seed"])} if case is not None else {}
    if case is not None:
        imu["servo_delay_s"] = max(0.0, float(case["latency_s"]) - 0.0043)
    s = Sil(sim=ws, imu=imu)
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(3.0 + float(P.stage3.com_x_est.pre_s) + hold_s)
    x = s.state()
    return {"case": idx, "py_ok": bool(ok), "fw_ok": bool(x["act"] == "HOLD" and not ws.fallen()), "b_py_mm": round(1000 * b_py, 3), "b_fw_mm": round(1000 * x["cx_b"], 3),
            "events": s.phone.event_names(), "mon_blocked": x["mon_blocked"]}


def run(n=64, jobs=8, log=print) -> dict:
    from sim.stage3.gate import random_cases
    P = load()
    cases = [(-1, None)] + list(enumerate(random_cases(P, n, int(P.stage3.random.seed))))
    with mp.get_context("spawn").Pool(jobs, maxtasksperchild=8) as pool:
        rows = pool.map(stand_job, cases, chunksize=1)
    d = np.array([r["b_fw_mm"] - r["b_py_mm"] for r in rows])
    out = {"n": len(rows), "py_ok": sum(r["py_ok"] for r in rows), "fw_ok": sum(r["fw_ok"] for r in rows),
           "b_diff_mm": {"mean": round(float(d.mean()), 3), "abs_max": round(float(np.abs(d).max()), 3), "rms": round(float(np.sqrt((d ** 2).mean())), 3)},
           "b_py_range_mm": [round(float(min(r["b_py_mm"] for r in rows)), 2), round(float(max(r["b_py_mm"] for r in rows)), 2)],
           "com_limit_events": sum("COM_LIMIT" in r["events"] for r in rows), "rows": rows}
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False), encoding="utf-8")
    log({k: v for k, v in out.items() if k != "rows"})
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=64)
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    run(a.n, a.jobs)
