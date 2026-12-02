"""W1 서보 모델(보행 연구): 시험대 단위 값, 서보 묶음에 따른 지금 걸음의 차이, 요인 가르기.

    python -m sim.walk.w1 bench       # 서보 종류 × 묶음(spec·sysid)의 시험대 값(버티는 토크, 무부하 속도, 움직이기 시작하는 토크) → out/reports/walk_w1_bench.json
    python -m sim.walk.w1 factors     # 게이트 걸음새(0.10 m/s)를 spec, sysid, 요인 하나씩 바꾼 것으로 → out/reports/walk_w1_factors.json
    python -m sim.walk.w1 ceiling     # W0 스윕에서 걸은 걸음새(속도마다 여유 큰 순 top개)를 sysid로 다시 → out/reports/walk_w1_ceiling.json
    python -m sim.walk.w1 summary     # → docs/reports/walk_w1/summary.json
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
from sim.walk import metrics, zmp
from sim.walk import servo as S

OUT = ROOT / "out" / "reports"
BENCH, FACT, CEIL = OUT / "walk_w1_bench.json", OUT / "walk_w1_factors.json", OUT / "walk_w1_ceiling.json"
KINDS = ("XL430", "XC430", "XM430", "XC430W150")
LEGJ = ("hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")


def hold_torque(kind, set_name, volts=None, rate=0.5) -> float:
    """목표 0을 지키는 축에 바깥 토크를 천천히(rate N·m/s) 올려 가며 축이 20° 넘게 밀리는 순간의 토크(N·m) — 서서히 실린 하중을 버티는 한계."""
    bn = S.Bench(kind, set_name, volts=volts, length=0.02, load_mass=1e-4, arm_mass=1e-4, gravity=False)
    bn.set(0.0)
    tq = 0.0
    while tq < 8.0:
        tq += rate * 0.02
        bn.step(0.02, ext_torque=tq)
        if abs(bn.d.qpos[0]) > math.radians(20):
            return round(tq, 2)
    return math.nan


def sudden_load(kind, set_name, volts=None) -> float:
    """수평 팔 끝에 추를 갑자기 실었을 때 2초 뒤에도 30° 안에 서 있는 가장 큰 하중 토크(N·m, 눈금 0.01)."""
    lo, hi = 0.0, 6.0
    while hi - lo > 0.01:
        mid = 0.5 * (lo + hi)
        bn = S.Bench(kind, set_name, volts=volts, length=0.10, load_mass=mid / (9.81 * 0.10), arm_mass=1e-4)
        bn.set(0.0)
        log = bn.step(2.0)
        if abs(log[:, 1]).max() < math.radians(30) and abs(log[-100:, 2]).max() < 0.05:
            lo = mid
        else:
            hi = mid
    return round(lo, 2)


def no_load_speed(kind, set_name, volts=None) -> float:
    bn = S.Bench(kind, set_name, volts=volts, length=0.02, load_mass=1e-4, arm_mass=1e-4, gravity=False)
    bn.set(0.0)
    bn.command(200.0)
    log = bn.step(1.5)
    return round(float(log[-1, 2]), 2)


def breakaway(kind, set_name) -> float:
    """서보를 끈 채(PWM 0) 바깥 토크를 올려 가며 축이 돌기 시작하는 토크(N·m, 눈금 0.002)."""
    for tq in np.arange(0.002, 0.3, 0.002):
        bn = S.Bench(kind, set_name, length=0.02, load_mass=1e-4, arm_mass=1e-4, gravity=False)
        bn.pwm = 0.0
        bn.set(0.0)
        log = bn.step(0.3, ext_torque=float(tq))
        if abs(log[-1, 1]) > math.radians(0.5):
            return round(float(tq), 3)
    return math.nan


def bench(log=print):
    C = walk.cfg()
    out = {}
    for kind in KINDS:
        for sn in ("spec", "sysid"):
            v = S.kind_values(walk.robot_params(), kind, C["robot"]["volts"], sn)
            row = {"hold_nm": hold_torque(kind, sn), "sudden_nm": sudden_load(kind, sn), "no_load_rad_s": no_load_speed(kind, sn),
                   "breakaway_nm": breakaway(kind, sn), "hold_nm_12v4": hold_torque(kind, sn, 12.4), "no_load_rad_s_12v4": no_load_speed(kind, sn, 12.4),
                   "cap": round(v["cap"], 3), "w_max": round(v["w_max"], 2), "brake": None if math.isnan(v["brake"]) else round(v["brake"], 3),
                   "armature": v["armature"], "kc": v["kc"], "kv": v["kv"], "kd": round(v["kd"], 3)}
            out[f"{kind}|{sn}"] = row
            log(f"{kind:10s} {sn:6s} 서서히 {row['hold_nm']:.2f} N·m (12.4 V {row['hold_nm_12v4']:.2f}) 갑자기 {row['sudden_nm']:.2f}  무부하 {row['no_load_rad_s']:.2f} rad/s  "
                f"움직이기 시작 {row['breakaway_nm']:.3f} N·m")
    OUT.mkdir(parents=True, exist_ok=True)
    BENCH.write_text(json.dumps(out, ensure_ascii=False, indent=1))
    return out


def _walk(args):
    name, vx, gp, kw, seconds = args
    P = walk.robot_params()
    info, lg = zmp.run(P, vx, gp, seconds=seconds, **kw)
    res = {"name": name, "vx": vx, "gp": gp, "kw": {k: (list(v) if isinstance(v, tuple) else v) for k, v in kw.items()},
           "ok": bool(info.get("ok")), "fell_at": info.get("fell_at"), "moved": None}
    if lg is None or not info.get("ok"):
        return res
    res["moved"] = round(info["moved_mm"] / max(info["plan_mm"], 1e-9), 3)
    m = metrics.analyze(lg, walk.cfg()["metrics"])
    if not m.get("ok"):
        res["ok"] = False
        return res
    sv = m["servo"]
    res.update({"speed": round(m["speed"], 4), "margin": round(m["speed_margin"], 3), "margin_joint": m["speed_margin_joint"],
                "cot_act": round(m["cot_act"], 3), "power_act_w": round(m["power_act_w"], 2), "sway": round(m["sway"], 4),
                "joints": {j: {"rms": round(max(sv[f"{s}_{j}"]["torque_rms"] for s in "lr"), 3),
                               "max": round(max(sv[f"{s}_{j}"]["torque_max"] for s in "lr"), 3),
                               "load": round(max(sv[f"{s}_{j}"]["load_max"] for s in "lr"), 3),
                               "sat": round(max(sv[f"{s}_{j}"]["sat_ratio"] for s in "lr"), 4)} for j in LEGJ}})
    return res


def factors(jobs=8, log=print):
    best = yaml.safe_load((ROOT / "software" / "sim" / "stage3" / "best33.yaml").read_text())["R3"]["fwd_10"]["gp"]
    cases = [("사양서(spec)", {}), ("실물 값(sysid) 전부", {"servo_set": "sysid"}),
             ("한계 모양만", {"servo_set": "sysid", "only": ("envelope",)}), ("회전자 관성만", {"servo_set": "sysid", "only": ("armature",)}),
             ("마찰만", {"servo_set": "sysid", "only": ("friction",)}), ("역기전력 감쇠만", {"servo_set": "sysid", "only": ("kd",)}),
             ("sysid, 11.1 V", {"servo_set": "sysid", "volts": 11.1}), ("sysid, 12.4 V", {"servo_set": "sysid", "volts": 12.4}),
             ("사양서 + 백래시 0.25°", {"servo_set": "spec", "backlash_deg": 0.25}), ("sysid + 백래시 0.25°", {"servo_set": "sysid", "backlash_deg": 0.25})]
    with mp.get_context("spawn").Pool(jobs) as pool:
        res = pool.map(_walk, [(n, 0.10, best, kw, 20.0) for n, kw in cases])
    for r in res:
        if not r["ok"]:
            log(f"{r['name']:22s} 넘어짐 {r['fell_at']}")
            continue
        j = r["joints"]
        log(f"{r['name']:22s} 간 거리 {r['moved']:.2f} 여유 {r['margin']:5.2f} | RMS 고관절 피치 {j['hip_pitch']['rms']:.2f} 무릎 {j['knee']['rms']:.2f} 발목 피치 {j['ankle_pitch']['rms']:.2f} "
            f"고관절 롤 {j['hip_roll']['rms']:.2f} 발목 롤 {j['ankle_roll']['rms']:.2f} | 포화 {max(v['sat'] for v in j.values()):.3f} | 일률 {r['power_act_w']:.1f} W")
    FACT.write_text(json.dumps(res, ensure_ascii=False, indent=1))
    return res


def ceiling(jobs=10, top=12, log=print):
    """W0 스윕에서 걸은 걸음새를 속도마다 여유 큰 순으로 top개 골라 sysid로 다시 돌린다 → sysid에서의 천장."""
    from sim.walk import w0
    C = walk.cfg()
    runs = json.loads(w0.SWEEP.read_text())["runs"]
    tasks = []
    for vx in sorted({r["vx"] for r in runs}):
        ok = sorted([r for r in runs if r["vx"] == vx and w0.walked(r, C)], key=lambda r: -r["m"]["speed_margin"])[:top]
        tasks += [(f"{vx:.2f}", vx, r["gp"], {"servo_set": "sysid"}, float(C["sweep"]["seconds"])) for r in ok]
    t0 = time.time()
    with mp.get_context("spawn").Pool(jobs) as pool:
        res = pool.map(_walk, tasks, chunksize=2)
    rows = []
    for vx in sorted({r["vx"] for r in res}):
        rs = [r for r in res if r["vx"] == vx]
        wk = [r for r in rs if r["ok"] and r["moved"] >= C["sweep"]["moved_min"]]
        clean = [r for r in wk if max(v["sat"] for v in r["joints"].values()) == 0.0]
        row = {"vx": vx, "n": len(rs), "n_walked": len(wk), "n_clean": len(clean)}
        if wk:
            b = max(wk, key=lambda r: r["margin"])
            row["best"] = {"gp": b["gp"], "margin": b["margin"], "joints": b["joints"], "power_act_w": b["power_act_w"]}
        rows.append(row)
        log(f"vx {vx:.2f}: sysid로 걸음 {len(wk)}/{len(rs)} (포화 없이 {len(clean)})" + (f"  여유 {row['best']['margin']:.2f}" if wk else ""))
    out = {"top": top, "rows": rows, "ceiling_walked": max((r["vx"] for r in rows if r["n_walked"]), default=None),
           "ceiling_no_saturation": max((r["vx"] for r in rows if r["n_clean"]), default=None)}
    CEIL.write_text(json.dumps(out, ensure_ascii=False, indent=1))
    log(f"sysid 천장: 걸은 것 {out['ceiling_walked']}, 포화 없이 {out['ceiling_no_saturation']} ({time.time() - t0:.0f}s)")
    return out


def summary(log=print):
    out = {"walk_version": walk.cfg()["version"], "bench": json.loads(BENCH.read_text()), "factors": json.loads(FACT.read_text()),
           "ceiling_sysid": json.loads(CEIL.read_text())}
    cal = OUT / "walk_w1_calib.json"
    if cal.exists():
        out["calib"] = json.loads(cal.read_text())
    dst = ROOT / "docs" / "reports" / "walk_w1" / "summary.json"
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(json.dumps(out, ensure_ascii=False, indent=1))
    log(f"→ {dst}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("bench", "factors", "ceiling", "summary"))
    ap.add_argument("--jobs", type=int, default=10)
    a = ap.parse_args()
    {"bench": bench, "factors": lambda: factors(a.jobs), "ceiling": lambda: ceiling(a.jobs), "summary": summary}[a.cmd]()


if __name__ == "__main__":
    main()
