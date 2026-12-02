"""보행 평가를 펌웨어로 다시(SIL, 단계 4-1) — sim/walk/w2.py의 무작위 1,000회·속도 스윕과 같은 무작위화·같은 명령·같은 밀기이고,
정책 계산·추정기·자기 충돌 감시·서보 통신은 펌웨어(firmware/core)가 한다. 펌웨어에 들어 있는 정책(firmware/data)만 평가한다.

    python -m sim.sil.eval robust [--n 1000] [--jobs 9]     # → out/reports/stage41_sil_robust.json
    python -m sim.sil.eval sweep                             # → out/reports/stage41_sil_sweep.json

파이썬 평가(Runner)와 다른 점: 서보와는 패킷으로(위치 0.088°·속도 0.229 rpm 눈금, 버스·계산 시간 4 ms쯤), IMU는 칩 자리의 원시값을 기울기 필터로,
걷기 전에 펌웨어가 일어서서(서기 모드) 걷기 모드로 넘어간다. 무작위 지연(5~25 ms)은 서보가 목표를 따르기 시작할 때까지의 지연으로 넣는다.
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import zlib

import mujoco
import numpy as np

from cad import ROOT
from sim import walk

REP = ROOT / "out" / "reports"
BUS_S = 0.0043            # 상태를 읽고 목표를 쓰기까지의 버스 + 계산 시간(SIL에서 따로 흐르는 몫 — 무작위 지연에서 뺀다)


def fw_run() -> str:
    return json.loads((ROOT / "software" / "firmware" / "data" / "policy.json").read_text(encoding="utf-8"))["run"]


def make_sil(rand=None, volts=None, backlash_deg=0.0, imu_bias=True):
    """파이썬 평가(Runner)와 같은 시뮬(판정 모델·서보 값 묶음·무작위화)에 펌웨어를 붙인다."""
    from sim.sil.harness import Sil
    from sim.stage3 import scenarios as sc
    from sim.stage3.gate31 import resolve
    from sim.walk import w2
    from sim.walk.servo import WalkSim
    spec = json.loads((ROOT / "software" / "firmware" / "data" / "policy.json").read_text(encoding="utf-8"))
    P = walk.robot_params()
    C = walk.cfg()
    opt = resolve(P, spec["option"])
    sim = WalkSim(opt["variant"], P, rand, volts=volts, kinds=opt["kinds"], xml_path=w2.judge_xml(spec["foot"]),
                  servo_set=spec.get("servo_set") or C["servo_model"]["default_set"], backlash_deg=backlash_deg)
    mujoco.mj_setConst(sim.m, sim.d)
    sim.set_pose(sc.stand_pose(P))
    imu = {}
    if rand and imu_bias:                                    # 파이썬 평가와 같은 값(같은 씨앗 규칙)
        Z = C["randomize"]["imu_bias"]
        g = np.random.default_rng(zlib.crc32(json.dumps(rand, sort_keys=True, default=str).encode()))
        imu = {"tilt_bias": tuple(g.uniform(-Z["tilt"], Z["tilt"], 2)), "gyro_bias": tuple(g.uniform(-Z["gyro"], Z["gyro"], 3))}
    if rand:
        imu["servo_delay_s"] = max(0.0, float(rand.get("latency_s", 0.0)) - BUS_S)
    return Sil(sim=sim, imu=imu)


def walk_schedule(s, seconds, cmd_fn, on_step=None, ramp_s=1.0):
    """일어서서(서기) 걷기 모드로 넘어간 뒤 cmd_fn(t)의 명령으로 seconds 동안 걷는다. → (넘어지지 않음, 넘어진 시각, 자취 [(t, x, y, yaw)])."""
    sim = s.sim
    d = sim.d
    s.run(0.3)
    s.phone.set_mode("STAND")
    s.run(5.0)                                               # 3초에 일어서고, 0.5초 뒤 잡은 손을 놓고, 1.5초 서 있는다
    if s.state()["act"] != "HOLD" or sim.fallen():
        return False, 0.0, []
    s.phone.set_mode("WALK")
    t0 = float(d.time)
    if on_step is not None:
        s.plant.on_step = on_step(t0)
    st = {"fell": None}
    trace = []
    root = sim.m.body("base_link").id

    def cyc(s_):
        t = float(d.time) - t0
        c = np.asarray(cmd_fn(t), float) * min(1.0, t / max(ramp_s, 1e-6))
        s_.phone._walk = (float(c[0]), float(c[1]), float(c[2]))
        if s_.state()["cycle"] % 2 == 0:
            R = d.xmat[root].reshape(3, 3)
            trace.append((t, float(d.qpos[0]), float(d.qpos[1]), math.atan2(R[1, 0], R[0, 0])))
        if st["fell"] is None and sim.fallen():
            st["fell"] = t
    s.phone.walk(0.0)
    s.run(seconds, on_cycle=cyc, until=lambda s_: st["fell"] is not None)
    if st["fell"] is not None:
        s.run(0.6)                                           # 펌웨어의 넘어짐 판정(50°)이 켜지는지 보려고 조금 더
    return st["fell"] is None, st["fell"], trace


def robust_job(args) -> dict:
    """무작위 한 번 — sim.walk.w2.robust_job과 같은 뽑기 순서."""
    from sim.walk import w2
    from sim.walk.push import Pusher
    name, seed = args
    C, Z = walk.cfg()["w2"], walk.cfg()["randomize"]
    R = C["robust"]
    rng = np.random.default_rng(seed)
    sp = w2.spec_of(name)
    rand, volts = w2._rand(rng, Z, list(sp["default_pose"]))
    bl = float(rng.uniform(0.0, R["backlash_deg"])) if rng.random() < R.get("backlash_prob", 1.0) else 0.0
    s = make_sil(rand, volts, bl)
    seg, nseg = float(R["segment_s"]), int(R["segments"])
    speeds = [float(rng.choice(C["speeds"])) for _ in range(nseg)]
    wz = [float(rng.uniform(-R["wz"], R["wz"])) if rng.random() < R["turn_prob"] else 0.0 for _ in range(nseg)]
    t_push = float(rng.uniform(1.5, nseg * seg - 1.5))
    imp, deg = float(rng.uniform(0.0, R["impulse_max"])), float(rng.uniform(-180.0, 180.0))
    cmd = lambda t: (speeds[min(int(t // seg), nseg - 1)], 0.0, wz[min(int(t // seg), nseg - 1)])
    ok, fell_at, _tr = walk_schedule(s, nseg * seg, cmd, on_step=lambda t0: Pusher(s.sim, t0 + t_push, imp, deg, walk.cfg()["push"]["push_s"]))
    x = s.state()
    ev = s.phone.event_names()
    return {"run": name, "seed": seed, "fell": not ok, "fell_at": None if ok else round(float(fell_at), 2), "speeds": speeds, "wz": [round(w, 2) for w in wz],
            "push": {"t": round(t_push, 2), "ns": round(imp, 3), "deg": round(deg, 1)},
            "rand": {"friction": round(rand["friction"], 2), "volts": round(volts, 2), "latency_ms": round(rand["latency_s"] * 1000, 1), "backlash_deg": round(bl, 4)},
            "fw": {"act": x["act"], "fallen_event": "FALLEN" in ev, "events": sorted(set(ev)), "monitor_blocked_ratio": round(x["mon_blocked"] / max(1, x["mon_checks"]), 5),
                   "bus_timeout": x["bus"]["timeout"], "bus_crc": x["bus"]["crc"], "overruns": x["overruns"], "link_bad": x["link"]["bad"]}}


def robust(n=1000, jobs=9, log=print) -> dict:
    name = fw_run()
    todo = [(name, 100000 + k) for k in range(n)]
    with mp.get_context("spawn").Pool(jobs, maxtasksperchild=25) as pool:
        rows = pool.map(robust_job, todo, chunksize=2)
    lim = float(walk.cfg()["targets"]["robust_push_max_ns"])
    fell = [r for r in rows if r["fell"]]
    out = {"run": name, "n": len(rows), "fell": len(fell), "fell_under": sum(r["push"]["ns"] < lim for r in fell), "n_under": sum(r["push"]["ns"] < lim for r in rows),
           "push_max_ns": lim,
           # 펌웨어의 넘어짐 판정: 시뮬이 넘어지지 않았는데 판정이 켜진 것(잘못 켜짐), 넘어졌는데 안 켜진 것
           "false_fallen": sum(r["fw"]["fallen_event"] and not r["fell"] for r in rows), "missed_fallen": sum(r["fell"] and not r["fw"]["fallen_event"] for r in rows),
           "monitor_blocked_ratio": [round(float(np.mean([r["fw"]["monitor_blocked_ratio"] for r in rows])), 5), round(float(np.max([r["fw"]["monitor_blocked_ratio"] for r in rows])), 5)],
           "bus_errors": sum(r["fw"]["bus_timeout"] + r["fw"]["bus_crc"] for r in rows), "events": sorted({e for r in rows for e in r["fw"]["events"]}), "rows": rows}
    (REP / "stage41_sil_robust.json").write_text(json.dumps(out, ensure_ascii=False), encoding="utf-8")
    log({k: v for k, v in out.items() if k != "rows"})
    return out


def sweep_job(args) -> dict:
    vx, wz = args
    s = make_sil()
    ok, fell_at, tr = walk_schedule(s, 12.0, lambda t: (vx, 0.0, wz), ramp_s=0.3 if wz else 1.0)      # 돌기는 파이썬 평가(w2.turn)와 같게 0.3초에 올린다
    tr = np.array(tr) if tr else np.zeros((0, 4))
    k = tr[:, 0] > 5.0 if len(tr) else np.zeros(0, bool)
    sp = float(np.hypot(tr[k][-1, 1] - tr[k][0, 1], tr[k][-1, 2] - tr[k][0, 2]) / (tr[k][-1, 0] - tr[k][0, 0])) if ok and k.sum() > 5 else None
    yaw = np.unwrap(tr[:, 3]) if len(tr) else np.zeros(0)
    hit = np.nonzero(np.abs(yaw - yaw[0]) >= math.pi)[0] if len(yaw) else []
    x = s.state()
    return {"vx": vx, "wz": wz, "fell": not ok, "speed": None if sp is None else round(sp, 4), "t_180": round(float(tr[hit[0], 0]), 2) if len(hit) else None,
            "monitor_blocked_ratio": round(x["mon_blocked"] / max(1, x["mon_checks"]), 5), "events": sorted(set(s.phone.event_names()))}


def sweep(jobs=9, log=print) -> dict:
    C = walk.cfg()["w2"]
    todo = [(float(v), 0.0) for v in C["speeds"]] + [(0.15, 1.2), (0.0, 1.2), (0.15, -1.2), (0.0, -1.2)]
    with mp.get_context("spawn").Pool(jobs, maxtasksperchild=25) as pool:
        rows = pool.map(sweep_job, todo, chunksize=1)
    out = {"run": fw_run(), "rows": rows}
    (REP / "stage41_sil_sweep.json").write_text(json.dumps(out, ensure_ascii=False), encoding="utf-8")
    for r in rows:
        log(r)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("robust", "sweep"))
    ap.add_argument("--n", type=int, default=1000)
    ap.add_argument("--jobs", type=int, default=9)
    a = ap.parse_args()
    robust(a.n, a.jobs) if a.cmd == "robust" else sweep(a.jobs)
