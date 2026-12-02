"""W0 기준선(보행 연구): 지금 걸음(조건 B0) 속도 스윕과 H1 판정, 기준 걸음의 지표.

    python -m sim.walk.w0 sweep [--jobs N] [--quick]   # 속도 × 걸음새 격자 → out/reports/walk_w0_sweep.json (약 20분, 10프로세스)
    python -m sim.walk.w0 h1                           # 스윕 결과에서 속도마다 가장 나은 걸음새와 먼저 막히는 관절 → out/reports/walk_w0_h1.json
    python -m sim.walk.w0 baseline                     # 1호기 게이트 걸음새(0.10·0.15)와 스윕의 가장 나은 걸음새의 지표·폰 하중 → out/reports/walk_w0_baseline.json
    python -m sim.walk.w0 summary                      # 스윕·기준 걸음·밀림·속도 예산·사람 기준을 docs/reports/walk_w0/summary.json 하나로(커밋)

H1(문서): '웅크린 걸음은 휘두르는 엉덩이·지지 엉덩이·지지 무릎이 함께 한계에 붙는다. 다른 관절이 먼저 포화하면 기각.'
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import multiprocessing as mp
import time

import numpy as np
import yaml

from cad import ROOT
from cad.params import load
from sim import walk
from sim.walk import metrics, zmp

OUT = ROOT / "out" / "reports"
SWEEP = OUT / "walk_w0_sweep.json"
H1 = OUT / "walk_w0_h1.json"
BASE = OUT / "walk_w0_baseline.json"
LEGJ = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
KEEP = ("speed", "froude", "step_time", "step_length", "step_length_L", "step_width", "step_width_L", "double_support_ratio", "stance_ratio",
        "sway", "sway_L", "bob", "bob_L", "com_height", "midstance_knee_deg", "heel_strike_ratio", "toe_off_ratio", "clearance_pass",
        "clearance_pass_min", "foot_lift_max", "fall_ratio", "xi_ahead_max", "capture_err_x", "capture_err_y", "placement_r2_x",
        "placement_r2_y", "push_ratio", "push_peak", "push_onset_s", "speed_margin", "speed_margin_joint", "power_w", "cot", "power_act_w",
        "cot_act", "face_w_rms_dps", "face_w_max_dps", "face_a_rms", "face_a_max", "n_steps")


def _r(v, n=4):
    if isinstance(v, (float, np.floating)):
        return None if not math.isfinite(v) else round(float(v), n)
    return v


def leg_use(servo: dict) -> dict:
    """관절 종류마다(좌우 가운데 큰 쪽) 디딤·휘두름의 속도 비·쓰임·포화 비율."""
    out = {}
    for j in LEGJ:
        row = {}
        for ph in ("stance", "swing"):
            vals = [servo[f"{s}_{j}"][ph] for s in ("l", "r") if ph in servo[f"{s}_{j}"]]
            if vals:
                row[ph] = {k: round(max(v[k] for v in vals), 3) for k in ("speed_ratio_max", "use_max", "sat_ratio")}
        row["margin"] = round(min(servo[f"{s}_{j}"]["margin"] for s in ("l", "r")), 3)
        row["torque_rms"] = round(max(servo[f"{s}_{j}"]["torque_rms"] for s in ("l", "r")), 3)
        out[j] = row
    return out


def one(args):
    vx, gp, seconds, phone = args
    P = load()
    info, lg = zmp.run(P, vx, gp, seconds=seconds, phone=phone)
    res = {"vx": vx, "gp": gp, "ok": bool(info.get("ok")), "fell_at": info.get("fell_at"), "error": info.get("error"),
           "plan_mm": info.get("plan_mm"), "moved_mm": info.get("moved_mm"), "ik_miss": info.get("ik_miss")}
    if lg is None:
        return res
    plan = info["plan_speed_ratio"]
    res["plan_speed_ratio"] = {j: max(plan[f"l_{j}"], plan[f"r_{j}"]) for j in LEGJ}
    if lg.meta.get("phone"):
        res["phone_n"] = lg.meta["phone"]["worst_n"]
    if not info["ok"]:
        return res
    m = metrics.analyze(lg, walk.cfg()["metrics"])
    if not m.get("ok"):
        res["ok"] = False
        res["error"] = "걸음이 모자람"
        return res
    res["m"] = {k: _r(m.get(k)) for k in KEEP if k in m}
    res["use"] = leg_use(m["servo"])
    return res


def grid(C, quick=False):
    s = C["sweep"]
    keys = ("knee", "step_s", "double_ratio", "step_height", "sway")
    vals = [s[k] for k in keys]
    vxs = s["vx"]
    if quick:
        vals = [v[::2] for v in vals]
        vxs = vxs[::3]
    return [(float(vx), dict(zip(keys, map(float, c)), lean=0.0), float(s["seconds"]), False) for vx in vxs for c in itertools.product(*vals)]


def sweep(jobs=None, quick=False, log=print):
    C = walk.cfg()
    jobs = int(jobs or C["sweep"]["jobs"])
    tasks = grid(C, quick)
    log(f"스윕 {len(tasks)}번, {jobs}프로세스")
    t0 = time.time()
    out = []
    with mp.get_context("spawn").Pool(jobs) as pool:
        for i, r in enumerate(pool.imap_unordered(one, tasks, chunksize=4)):
            out.append(r)
            if (i + 1) % 500 == 0:
                log(f"  {i + 1}/{len(tasks)}  {time.time() - t0:.0f}s")
    out.sort(key=lambda r: (r["vx"], json.dumps(r["gp"], sort_keys=True)))
    OUT.mkdir(parents=True, exist_ok=True)
    SWEEP.write_text(json.dumps({"params_version": load().version, "walk_version": C["version"], "quick": quick, "runs": out}, ensure_ascii=False))
    log(f"→ {SWEEP} ({time.time() - t0:.0f}s)")
    return out


# ---------------------------------------------------------------- H1
def walked(r, C) -> bool:
    """넘어지지 않고, 계획 거리의 moved_min 넘게 갔고, 역운동학이 닿지 않은 표본이 없다."""
    return bool(r["ok"] and r.get("m") and not r.get("ik_miss") and r["moved_mm"] >= C["sweep"]["moved_min"] * r["plan_mm"])


def limiters(use: dict, thr: float) -> list:
    """쓰임(|ω|/ω₀ + |τ|/스톨)이 thr 넘는 관절·구간, 큰 순서."""
    hit = []
    for j, row in use.items():
        for ph in ("stance", "swing"):
            if ph in row and row[ph]["use_max"] >= thr:
                hit.append((row[ph]["use_max"], f"{j}:{ph}"))
    return [n for _, n in sorted(hit, reverse=True)]


def h1(log=print):
    C = walk.cfg()
    data = json.loads(SWEEP.read_text())
    runs = data["runs"]
    by = {}
    for r in runs:
        by.setdefault(r["vx"], []).append(r)
    rows = []
    for vx in sorted(by):
        rs = by[vx]
        ok = [r for r in rs if walked(r, C)]
        row = {"vx": vx, "n": len(rs), "n_walked": len(ok), "n_fell": sum(1 for r in rs if not r["ok"] and r.get("fell_at")),
               "n_unreach": sum(1 for r in rs if r.get("error"))}
        if ok:
            clean = [r for r in ok if max(v[ph]["sat_ratio"] for v in r["use"].values() for ph in ("stance", "swing") if ph in v) == 0.0]
            best = max(ok, key=lambda r: r["m"]["speed_margin"])                   # 속도 여유가 가장 큰 걸음새
            row.update({"n_clean": len(clean), "best": {"gp": best["gp"], "m": best["m"], "use": best["use"],
                                                         "plan_speed_ratio": best["plan_speed_ratio"]},
                        "limit_95": limiters(best["use"], 0.95), "limit_90": limiters(best["use"], 0.90)})
        rows.append(row)
    ceil_any = max((r["vx"] for r in rows if r["n_walked"]), default=None)
    ceil_clean = max((r["vx"] for r in rows if r.get("n_clean")), default=None)
    out = {"rows": rows, "ceiling_walked": ceil_any, "ceiling_no_saturation": ceil_clean}
    H1.write_text(json.dumps(out, ensure_ascii=False, indent=1))
    for r in rows:
        if r["n_walked"]:
            b = r["best"]
            log(f"vx {r['vx']:.2f}: 걸음 {r['n_walked']}/{r['n']} (포화 없음 {r['n_clean']})  여유 {b['m']['speed_margin']:.2f} "
                f"{b['m']['speed_margin_joint']}  gp {b['gp']}  막힘 {r['limit_95']}")
        else:
            log(f"vx {r['vx']:.2f}: 걸은 걸음새 없음 ({r['n']}번 중 넘어짐 {r['n_fell']}, 닿지 않음 {r['n_unreach']})")
    log(f"천장: 걸은 것 {ceil_any}, 포화 없이 {ceil_clean} → {H1}")
    return out


# ---------------------------------------------------------------- 기준 걸음 지표
def baseline(log=print):
    """1호기(R3) 게이트 걸음새(sim/stage3/best33.yaml)의 지표 한 벌 — 폰 하중 포함."""
    P = load()
    best = yaml.safe_load((ROOT / "software" / "sim" / "stage3" / "best33.yaml").read_text())["R3"]
    out = {}
    cases = [("fwd_10", 0.10, best["fwd_10"]["gp"]), ("fwd_15", 0.15, best["fwd_15"]["gp"])]
    if H1.exists():                                     # 스윕에서 속도마다 가장 여유가 큰 걸음새(폰 하중을 같이 본다)
        for row in json.loads(H1.read_text())["rows"]:
            if row.get("best") and row["vx"] in (0.10, 0.14, 0.18):
                cases.append((f"sweep_{int(round(row['vx'] * 100)):02d}", row["vx"], row["best"]["gp"]))
    for name, vx, gp in cases:
        r = one((vx, gp, 20.0, True))
        out[name] = r
        m = r.get("m") or {}
        log(f"{name}: ok {r['ok']} 속도 {m.get('speed')} 걸음 {m.get('step_length')} 폭 {m.get('step_width')} 옆 {m.get('sway')} 무릎 {m.get('midstance_knee_deg')} "
            f"낙하 {m.get('fall_ratio')} CoT {m.get('cot')} 폰 {r.get('phone_n')} N")
    BASE.write_text(json.dumps(out, ensure_ascii=False, indent=1))
    log(f"→ {BASE}")
    return out


# ---------------------------------------------------------------- 사실 대조·요약
def facts() -> dict:
    """문서 값과 견줄 저장소 값(MJCF·params에서)."""
    import mujoco
    from sim.stage3 import scenarios as sc
    from sim.stage3.servo import servo_params
    from sim.walk.record import sole_rect
    P = walk.robot_params()
    C = walk.cfg()
    sim = sc.Sim(P.stage3.options[C["robot"]["option"]].variant, P)
    sim.set_pose(sc.stand_pose(P, 0.0))
    mujoco.mj_comPos(sim.m, sim.d)
    x0, x1, y0, y1, _z = sole_rect(sim.m, "l")
    mass = float(sim.m.body_subtreemass[1])
    out = {"mass_kg": round(mass, 4), "leg_m": C["robot"]["leg_m"], "com_height_straight_m": round(float(sim.d.subtree_com[1][2]), 4),
           "thigh_mm": P.leg.thigh, "shin_mm": P.leg.shin, "ankle_height_mm": P.leg.ankle_pitch_height, "hip_spacing_mm": P.leg.hip_spacing,
           "foot_center_spacing_mm": P.leg.hip_spacing + 2 * P.foot.offset_out, "foot_size_mm": list(P.foot.size),
           "ankle_to_toe_mm": round(x1 * 1000, 1), "ankle_to_heel_mm": round(-x0 * 1000, 1),
           "toe_ankle_torque_nm": round(mass * 9.81 * x1, 3), "omega": round(math.sqrt(9.81 / 0.21), 3), "servo_10v2": {}}
    for kind in ("XL430", "XC430", "XC430W150", "XM430"):
        sp = servo_params(P, kind, volts=C["robot"]["volts"])
        out["servo_10v2"][kind] = {"stall_nm": round(sp["stall"], 3), "no_load_rad_s": round(sp["w0"], 2)}
    v = C["targets"]["speed"]
    out["froude_target"] = round(v * v / (9.81 * C["robot"]["leg_m"]), 4)
    return out


def summary(log=print):
    """W0 결과를 한 파일로(docs/reports/walk_w0/summary.json — 커밋한다, 뒤 단계가 견준다)."""
    from sim.walk import budget as B
    C = walk.cfg()
    out = {"walk_version": C["version"], "params_version": str(load().version), "facts": facts()}
    h = json.loads(H1.read_text())
    out["sweep"] = {"n_runs": sum(r["n"] for r in h["rows"]), "ceiling_walked": h["ceiling_walked"], "ceiling_no_saturation": h["ceiling_no_saturation"],
                    "rows": [{"vx": r["vx"], "n": r["n"], "n_walked": r["n_walked"], "n_clean": r.get("n_clean", 0),
                              **({"gp": r["best"]["gp"], "speed_margin": r["best"]["m"]["speed_margin"],
                                  "use": {f"{j}:{ph}": v[ph]["use_max"] for j, v in r["best"]["use"].items() for ph in ("stance", "swing") if ph in v},
                                  "sat": {f"{j}:{ph}": v[ph]["sat_ratio"] for j, v in r["best"]["use"].items() for ph in ("stance", "swing") if ph in v}}
                                 if r.get("best") else {})} for r in h["rows"]]}
    base = json.loads(BASE.read_text())
    out["baseline"] = {k: {"gp": r["gp"], "phone_n": r.get("phone_n"), "m": r.get("m")} for k, r in base.items()}
    push = OUT / "walk_w0_push.json"
    if push.exists():
        out["push_b0"] = json.loads(push.read_text())["result"]
    rows = json.loads((OUT / "walk_w0_budget.json").read_text())["rows"]
    bud = {}
    for mode in ("core", "full"):
        for c in C["budget"]["c"]:
            for human in (True, False):
                ce = B.ceilings(rows, C, mode, human, c)
                bud[f"{mode}|c{int(round(c * 1000))}|{'human' if human else 'any'}"] = {
                    f"{fam}/{o}": {"v": v["v"], "joint": v["joint"], "k": v["k"], "knee_mid": v["m"]["midstance_knee_deg"], "fall_ratio": v["m"]["fall_ratio"]}
                    for (fam, o), v in sorted(ce.items())}
    out["budget"] = bud
    ref = OUT / "walk_w0_human_ref.json"
    if ref.exists():
        out["human"] = json.loads(ref.read_text())["at"]
    dst = ROOT / "docs" / "reports" / "walk_w0" / "summary.json"
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(json.dumps(out, ensure_ascii=False, indent=1))
    log(f"→ {dst}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("sweep", "h1", "baseline", "summary"))
    ap.add_argument("--jobs", type=int)
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    if a.cmd == "sweep":
        sweep(a.jobs, a.quick)
    elif a.cmd == "h1":
        h1()
    elif a.cmd == "summary":
        summary()
    else:
        baseline()


if __name__ == "__main__":
    main()
