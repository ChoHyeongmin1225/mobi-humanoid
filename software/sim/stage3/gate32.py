"""단계 3.2: 1호기 R0(고관절 롤 XM430-W350 2개 + XL430 18개)와 고친 판정(사용자 답 2026-11-10, 단계 3.1 검토).

    python -m sim.stage3.gate32 search      # R0 걸음새 찾기(3.1과 같은 방법) → sim/stage3/best32.yaml (약 3분)
    python -m sim.stage3.gate32 knee        # R0 무릎 10초 RMS가 가장 낮은 걸음새(속도마다) → sim/stage3/knee32.yaml (약 3분)
    python -m sim.stage3.gate32 knee-side   # 옆걸음 40 mm도 같은 방법 → knee32.yaml의 side_40 (약 1분, knee 다음에)
    python -m sim.stage3.gate32 gate        # R0·R1·R2·C2: 고친 판정, 10.2·11.1 V + 64벌 → out/reports/stage32.json (약 15분)
    python -m sim.stage3.gate32 stand       # (제안 자료) 서기 무릎 20°면 R0 서기·짧은 동작·한 발 서기 무작위 → out/reports/stage32_stand.json
    python -m sim.stage3.gate32 bench-ref   # 벤치에 걸 R0 무릎 토크(정지 버티기·걸음처럼) → bench/sim_ref.json

판정(사용자 답 1, params stage3.motions32):
- 계속하는 동작(서기·보행·옆걸음·제자리 회전): 순간 최대 < 그 전압(10.2 V) 스톨의 80%, 10초 창 RMS ≤ 연속 한도
  (기준 전압 스톨의 20%, N·m 고정).
- 가끔 하는 짧은 동작(한 발 서기·쪼그려 앉기·손 흔들기·가리키기·안기): 순간 최대 < 80%, 그 동작 한 번(시나리오 10초 전체) +
  나머지를 서기로 채운 1분 창 RMS ≤ 연속 한도. 서기 RMS는 같은 안·같은 전압·같은 무작위 벌의 서기 시나리오 값이다.
  한 발 서기에 몸통 기울임(3.1의 6°)·고관절 롤 감속은 쓰지 않는다.
걸음새는 R0만 새로 찾는다. R1·R2·C2는 3.1에서 고른 것(sim/stage3/best31.yaml)을 그대로 쓴다(모델과 보행 판정이 같다).
C2는 사용자 답 9(1호기 결과가 바뀔 때마다 같이 돌린다)로 넣는다.
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import yaml

from cad import ROOT
from cad.params import load
from sim.stage3 import gate31 as g31
from sim.stage3 import scenarios as sc
from sim.stage3.gate import _clean, judge, random_cases

OUT = ROOT / "out" / "reports" / "stage32.json"
TRACES = ROOT / "out" / "reports" / "stage32_traces.npz"
BEST = ROOT / "software" / "sim" / "stage3" / "best32.yaml"
KNEE = ROOT / "software" / "sim" / "stage3" / "knee32.yaml"
KNEE_GRID = ROOT / "out" / "reports" / "knee32_grid.json"
BENCH_REF = ROOT / "software" / "bench" / "sim_ref.json"
OPTIONS = ("R0", "R1", "R2", "C2")
NEW = ("R0",)                       # 걸음새를 새로 찾는 안
STATICS = ("stand", "single_l", "single_r", "squat", "wave", "point", "hug")


# ---------------------------------------------------------------- 판정
def fill_rms(sumsq, dur, stand_rms, window_s):
    """그 동작 한 번(Σ τ² dt, 길이 dur) + 나머지를 서기 RMS로 채운 창의 RMS."""
    if dur >= window_s:
        return math.sqrt(sumsq / dur)
    return math.sqrt((sumsq + (window_s - dur) * stand_rms ** 2) / window_s)


def short_judge(res, stand, window_s):
    """짧은 동작 결과(res)에 1분 창 RMS와 새 판정을 더한다. stand = 같은 조건 서기 결과."""
    worst, worst10 = 0.0, 0.0
    for j, v in res["joints"].items():
        s = stand["joints"][j]["rms_all"] if stand else 0.0
        v["rms60"] = round(fill_rms(v["sumsq"], res["duration_s"], s, window_s), 3)
        v["stand_rms"] = round(s, 3)
        v["pass10"] = v["pass"]
        v["pass"] = bool(v["peak"] < v["peak_lim"] and v["rms60"] <= v["rms_lim"])
        worst = max(worst, v["peak"] / v["peak_lim"], v["rms60"] / v["rms_lim"])
        worst10 = max(worst10, v["peak"] / v["peak_lim"], v["rms"] / v["rms_lim"])
    res["worst"], res["worst10"] = round(worst, 3), round(worst10, 3)
    res["window_s"] = window_s
    return res


def walk_short_judge(res, stand, window_s, walk_s):
    """걷는 짧은 동작(옆걸음 40 mm, SPEC v1.5 바꾸는 것 5): 한 번은 walk_s(10초) 이하 — 가장 무거운 10초 창 RMS를 그 한 번으로 보고
    나머지를 같은 조건 서기로 채운 창(window_s) RMS ≤ 연속 한도, 순간 최대 < 80%. stand = 같은 안·전압·무작위 벌 서기 결과."""
    worst, worst10 = 0.0, 0.0
    for j, v in res["joints"].items():
        s = stand["joints"][j]["rms_all"] if stand else 0.0
        v["rms60"] = round(math.sqrt((v["rms"] ** 2 * walk_s + s * s * (window_s - walk_s)) / window_s), 3)
        v["stand_rms"] = round(s, 3)
        v["pass10"] = v["pass"]
        v["pass"] = bool(v["peak"] < v["peak_lim"] and v["rms60"] <= v["rms_lim"])
        worst = max(worst, v["peak"] / v["peak_lim"], v["rms60"] / v["rms_lim"])
        worst10 = max(worst10, v["peak"] / v["peak_lim"], v["rms"] / v["rms_lim"])
    res["worst"], res["worst10"] = round(worst, 3), round(worst10, 3)
    res["window_s"], res["short_walk_s"] = window_s, walk_s
    return res


def _static32(args):
    """정적 시나리오 하나. 관절마다 순간 최대·10초 RMS(judge) + Σ τ² dt·전체 RMS(1분 창 계산용).
    args[5](있으면) = 서기 무릎 각(stand_knee 덮어쓰기, 서기 자세 비교용)."""
    option, name, volts, idx, rand = args[:5]
    P = load()
    if len(args) > 5 and args[5] is not None:
        from sim.stage3.gate import _Override
        with _Override(P.stance, {"stand_knee_deg": float(args[5])}):
            return _static_body(P, option, name, volts, idx, rand)
    return _static_body(P, option, name, volts, idx, rand)


def _static_body(P, option, name, volts, idx, rand):
    opt = g31.resolve(P, option)
    kw = {"volts": volts, "kinds": opt["kinds"], "gear": opt["gear"]}
    if rand is not None:
        rr = dict(rand)
        rr["com_mm"] = np.array(rand["com_mm"])
        rand = rr
    lean = None
    if name.startswith("single"):
        L = P.stage3.single_leg31
        phases = [(L.shift, "shift"), (L.lift, "lift"), (L.hold, "hold"), (L.lower, "lower"), (L.back, "back"), (L.stand, "stand")]
        sim, ok, lean = sc.single_leg(P, opt["variant"], name[-1], rand=rand, lean_min=0.0, phases=phases, sim_kw=kw)
    elif name == "stand":
        sim, ok = sc.stand(P, opt["variant"], rand=rand, sim_kw=kw)
    elif name == "squat":
        sim, ok = sc.squat(P, opt["variant"], rand=rand, sim_kw=kw)
    else:
        sim, ok = sc.arms(P, opt["variant"], name, rand=rand, sim_kw=kw)
    st, (t, tau, q) = judge(P, sim)
    dt = float(np.median(np.diff(t))) if len(t) > 1 else sim.dt
    dur = len(t) * dt
    empty = np.ndim(tau) < 2                              # 기록이 시작되기 전에 넘어진 실행(서기의 추정 수렴 구간 등) — 값이 없다(gate_stats는 한도 넘음으로 적는다)
    for i, j in enumerate(sim.joints):
        ss = 0.0 if empty else float(np.sum(tau[:, i].astype(float) ** 2) * dt)
        st[j]["sumsq"] = ss
        st[j]["rms_all"] = math.sqrt(ss / dur) if dur > 0 else 0.0
    worst = max(max(v["peak"] / v["peak_lim"], v["rms"] / v["rms_lim"]) for v in st.values())
    res = {"ok": bool(ok), "fell_at": None if ok else round(sim.d.time, 2), "joints": st, "worst": round(worst, 3),
           "duration_s": round(dur, 3), "volts": volts, "cost": g31.servo_cost(P, opt["kinds"]),
           "lean_deg": None if lean is None else round(float(lean), 2)}
    return option, name, volts, idx, res


def _walk32(args):
    """3.1 보행 실행에 이름표만 바꿔 단다(knee_10·09·08 = 무릎 찾기 걸음새로 fwd_10, 속도는 걸음새 안에)."""
    label, inner = args
    option, scen, volts, rnd, r, trace = g31._gate_walk(inner)
    return option, label, volts, rnd, r, trace


# ---------------------------------------------------------------- 무릎 찾기(사용자 답 3)
def knee_rms(r):
    return max(v["rms"] for j, v in r["joints"].items() if j.endswith("knee"))


def knee_valid(r):
    """무릎 찾기 답의 조건: 20초 안 넘어짐, 역운동학 다 닿음, 계획 거리 85% 넘게 감, 무릎 순간 최대 통과,
    무릎 말고 모든 관절 판정 통과."""
    if not r.get("ok") or r.get("ik_miss", 1) > 0:
        return False
    if r["plan_mm"] > 50 and r["moved_mm"] < 0.85 * r["plan_mm"]:
        return False
    for j, v in r["joints"].items():
        if j.endswith("knee"):
            if v["peak"] >= v["peak_lim"]:
                return False
        elif not v["pass"]:
            return False
    return True


def _krun(args):
    option, gp, rand, seconds = args[:4]
    scen = args[4] if len(args) > 4 else "fwd_10"
    P = load()
    rr = None
    if rand is not None:
        rr = dict(rand)
        rr["com_mm"] = np.array(rand["com_mm"])
    r, _ = g31.walk31(P, option, scen, gp, rand=rr, seconds=seconds, dist_every=0)
    row = {"gp": gp, "ok": bool(r.get("ok")), "error": r.get("error")}
    if "joints" in r:
        J = r["joints"]
        others = [max(v["peak"] / v["peak_lim"], v["rms"] / v["rms_lim"]) for j, v in J.items() if not j.endswith("knee")]
        row.update({"valid": knee_valid(r), "knee_rms": round(knee_rms(r), 4),
                    "knee_peak": round(max(v["peak"] for j, v in J.items() if j.endswith("knee")), 3),
                    "worst_other": round(max(others), 3), "ik_miss": r["ik_miss"], "moved_mm": r["moved_mm"],
                    "plan_mm": r["plan_mm"], "vsat_ms": max(v["vsat_ms"] for v in J.values()),
                    "speed_ratio": max(r["plan_speed_ratio"].values()) if r["plan_speed_ratio"] else None,
                    "min_ankle_pitch_cmd": r["min_ankle_pitch_cmd"]})
    else:
        row.update({"valid": False})
    return row


def knee_search(jobs=8, log=print):
    """1단: 무릎 굽힘 × 걸음 주기 × 속도(0.08~0.10) × 두 발 비율 × 옆 흔들림(20초, 이름값) → 2단: 앞 후보에 몸통 기울임 →
    3단: 속도마다 앞 4개를 무작위 16벌로. 답 = 16벌 중 15벌 이상 버티는 것 가운데 이름값 무릎 10초 RMS가 가장 낮은 것."""
    P = load()
    K = P.stage3.knee32
    option = K.option
    from sim.stage3.servo import servo_params
    target = servo_params(P, "XL430")["rms_lim"]
    seconds = float(P.stage3.walk_s)
    t0 = time.time()
    g1 = [{"knee": k, "step_s": T, "vx": v, "double_ratio": ds, "step_height": K.step_height, "sway": sw, "lean": 0.0}
          for k, T, v, ds, sw in itertools.product(K.knee, K.step_s, K.vx, K.double_ratio, K.sway)]
    with ProcessPoolExecutor(jobs) as ex:
        r1 = list(ex.map(_krun, [(option, gp, None, seconds) for gp in g1], chunksize=4))
        log(f"1단 {len(r1)}개, 맞는 것 {sum(r['valid'] for r in r1)} ({time.time() - t0:.0f} s)")
        valid = sorted([r for r in r1 if r["valid"]], key=lambda r: r["knee_rms"])
        g2 = []
        for r in valid[:int(K.top)]:
            for ln in K.lean:
                if ln:
                    gp = dict(r["gp"])
                    gp["lean"] = float(ln)
                    g2.append(gp)
        r2 = list(ex.map(_krun, [(option, gp, None, seconds) for gp in g2]))
        log(f"2단 {len(r2)}개 ({time.time() - t0:.0f} s)")
        allr = r1 + r2
        valid = sorted([r for r in allr if r["valid"]], key=lambda r: r["knee_rms"])
        cases = random_cases(P, int(K.random), 101)
        pick = []
        for v in K.vx:
            pick += [r for r in valid if abs(r["gp"]["vx"] - v) < 1e-9][:4]
        jobs_ = [(option, r["gp"], c, seconds) for r in pick for c in cases]
        rr = list(ex.map(_krun, jobs_, chunksize=2))
    n = len(cases)
    cand = []
    for i, r in enumerate(pick):
        xs = rr[i * n:(i + 1) * n]
        ok = [x for x in xs if x["ok"]]
        cand.append({"gp": r["gp"], "knee_rms": r["knee_rms"], "knee_peak": r["knee_peak"], "worst_other": r["worst_other"],
                     "step_mm": round(r["gp"]["vx"] * r["gp"]["step_s"] * 1000, 1),
                     "random_survive": len(ok), "random_n": n,
                     "random_knee_rms_max": round(max([x["knee_rms"] for x in ok if "knee_rms" in x], default=math.nan), 4),
                     "random_valid": sum(x["valid"] for x in xs)})
    good = [c for c in cand if c["random_survive"] >= n - 1]
    best = min(good, key=lambda c: c["knee_rms"]) if good else None
    by_speed = {}
    for v in K.vx:
        cs = [c for c in good if abs(c["gp"]["vx"] - v) < 1e-9]
        by_speed[f"{v:.2f}"] = min(cs, key=lambda c: c["knee_rms"]) if cs else None
    # 무릎 굽힘마다 가장 낮은 값(그림·보고서): 이름값에서 맞는 것 가운데
    by_knee = {}
    for k in K.knee:
        for v in K.vx:
            cs = [r for r in valid if r["gp"]["knee"] == k and abs(r["gp"]["vx"] - v) < 1e-9]
            if cs:
                c = cs[0]
                by_knee.setdefault(str(k), {})[f"{v:.2f}"] = {"knee_rms": c["knee_rms"], "gp": c["gp"]}
    out = {"option": option, "target_rms": target, "found": bool(best and best["knee_rms"] < target), "best": best,
           "by_speed": by_speed, "by_knee": by_knee, "candidates": cand,
           "counts": {"stage1": len(r1), "stage1_valid": sum(r["valid"] for r in r1), "stage2": len(r2)}}
    KNEE.write_text("# 자동 생성 — python -m sim.stage3.gate32 knee. R0 무릎 10초 RMS가 가장 낮은 걸음새(단계 3.2 답 3)\n"
                    + yaml.safe_dump(_clean(out), allow_unicode=True, sort_keys=False), encoding="utf-8")
    KNEE_GRID.parent.mkdir(parents=True, exist_ok=True)
    KNEE_GRID.write_text(json.dumps(_clean({"rows": allr}), ensure_ascii=False), encoding="utf-8")
    if best:
        log(f"답: {best['gp']} 무릎 RMS {best['knee_rms']} (목표 < {target:.2f}), 무작위 {best['random_survive']}/{n}")
    else:
        log("15/16 넘게 버티는 후보 없음")
    return out


def knee_side(jobs=8, log=print):
    """옆걸음 40 mm(게이트)도 같은 방법: 무릎 굽힘 × 걸음 주기 × 두 발 비율 × 옆 흔들림 × 몸통 기울임 → 앞 6개를 무작위 16벌로.
    결과는 knee32.yaml의 side_40에 더한다(앞으로 걷기 결과는 그대로)."""
    P = load()
    K = P.stage3.knee32
    option, scen = K.option, "side_40"
    seconds = float(P.stage3.walk_s)
    t0 = time.time()
    grid = [{"knee": k, "step_s": T, "double_ratio": ds, "step_height": K.step_height, "sway": sw, "lean": ln}
            for k, T, ds, sw, ln in itertools.product(K.side.knee, K.side.step_s, K.double_ratio, K.sway, K.side.lean)]
    with ProcessPoolExecutor(jobs) as ex:
        r1 = list(ex.map(_krun, [(option, gp, None, seconds, scen) for gp in grid], chunksize=4))
        valid = sorted([r for r in r1 if r["valid"]], key=lambda r: r["knee_rms"])
        log(f"옆걸음 1단 {len(r1)}개, 맞는 것 {len(valid)} ({time.time() - t0:.0f} s)")
        pick = valid[:6]
        cases = random_cases(P, int(K.random), 101)
        rr = list(ex.map(_krun, [(option, r["gp"], c, seconds, scen) for r in pick for c in cases], chunksize=2))
    n = len(cases)
    cand = []
    for i, r in enumerate(pick):
        xs = rr[i * n:(i + 1) * n]
        ok = [x for x in xs if x["ok"]]
        cand.append({"gp": r["gp"], "knee_rms": r["knee_rms"], "knee_peak": r["knee_peak"], "worst_other": r["worst_other"],
                     "random_survive": len(ok), "random_n": n, "random_valid": sum(x["valid"] for x in xs),
                     "random_knee_rms_max": round(max([x["knee_rms"] for x in ok if "knee_rms" in x], default=math.nan), 4)})
    good = [c for c in cand if c["random_survive"] >= n - 1]
    best = min(good, key=lambda c: c["knee_rms"]) if good else None
    k = yaml.safe_load(KNEE.read_text(encoding="utf-8")) if KNEE.exists() else {}
    k["side_40"] = {"best": best, "candidates": cand, "counts": {"stage1": len(r1), "stage1_valid": len(valid)}}
    KNEE.write_text("# 자동 생성 — python -m sim.stage3.gate32 knee(·knee-side). R0 무릎 10초 RMS가 가장 낮은 걸음새(단계 3.2 답 3)\n"
                    + yaml.safe_dump(_clean(k), allow_unicode=True, sort_keys=False), encoding="utf-8")
    log(f"옆걸음 답: {best}")
    return best


# ---------------------------------------------------------------- 게이트
BEST_FILES = [BEST]                 # best31 위에 차례로 덮는 걸음새 파일(단계 3.3이 best33을 더한다)


def gaits_for(P, option):
    best = yaml.safe_load(g31.BEST.read_text(encoding="utf-8")) or {}
    for f in BEST_FILES:
        if f.exists():
            best.update(yaml.safe_load(f.read_text(encoding="utf-8")) or {})
    B = best.get(option) or best.get((P.stage3.options[option].get("gaits_from") if option in P.stage3.options else None)) or {}
    g = {"fwd_10": B.get("fwd_10"), "fwd_15": B.get("fwd_15"), "side_40": B.get("side_40")}
    g["side_60"] = g["side_40"]
    g["turn_12"] = g["fwd_10"]
    if option == "R0" and KNEE.exists():                 # 답 3: 속도마다 무릎 RMS가 가장 낮은 걸음새(knee_10·09·08)
        k = yaml.safe_load(KNEE.read_text(encoding="utf-8")) or {}
        for v, c in (k.get("by_speed") or {}).items():
            if c:
                g[knee_label(float(v))] = {"gp": c["gp"]}
        if (k.get("side_40") or {}).get("best"):        # 옆걸음 40 mm도 무릎 낮춘 걸음새로
            g["knee_side40"] = {"gp": k["side_40"]["best"]["gp"]}
        c10 = (k.get("by_speed") or {}).get("0.10")
        if c10:                                          # 제자리 회전도 0.10 m/s 무릎 낮춘 걸음새로(속도 없이)
            g["knee_turn"] = {"gp": {a: b for a, b in c10["gp"].items() if a != "vx"}}
    return g, best


def knee_label(v: float) -> str:
    return f"knee_{int(round(v * 100)):02d}"


def is_knee(scen: str) -> bool:
    return scen.startswith("knee_")


def base_scen(scen: str) -> str:
    """무릎 낮춘 걸음새 줄의 실제 보행 시나리오."""
    return {"knee_side40": "side_40", "knee_turn": "turn_12"}.get(scen, "fwd_10" if is_knee(scen) else scen)


def gate(options=OPTIONS, jobs=8, n_random=None, log=print, out=None, traces_path=None, statics_only=()):
    """statics_only: 보행은 돌리지 않고 서기·짧은 동작만(단계 3.3 R1·R2 '표만 갱신')."""
    out = OUT if out is None else out
    traces_path = TRACES if traces_path is None else traces_path
    P = load()
    n_random = P.stage3.random.n if n_random is None else n_random
    cases = random_cases(P, n_random, P.stage3.random.seed)
    V, Vn = float(P.actuation.judge_voltage), float(P.stage3.voltage.nominal)
    W = float(P.stage3.motions32.short_window_s)
    res = {o: {"walk": {}, "walk_nominal_v": {}, "random": {}, "static": {}, "static_nominal_v": {}} for o in options}
    traces, used = {}, {}
    walk_jobs, rjobs, sjobs, rsjobs = [], [], [], []
    for o in options:
        gaits, _ = gaits_for(P, o)
        if o in statics_only:
            gaits = {}
        used[o] = {k: (v or {}).get("gp") for k, v in gaits.items()}
        for scen, g in gaits.items():
            if not g:
                continue
            base = base_scen(scen)
            keep = scen == "fwd_10" or is_knee(scen)
            walk_jobs.append((scen, (o, base, g["gp"], V, 1, None, keep)))
            walk_jobs.append((scen, (o, base, g["gp"], Vn, 0, None, False)))
            if scen in g31.SEARCH_SCEN or (is_knee(scen) and scen != "knee_turn"):
                rjobs += [(scen, (o, base, g["gp"], V, 5, c, False)) for c in cases]
        for name in STATICS:
            sjobs.append((o, name, V, None, None))
            sjobs.append((o, name, Vn, None, None))
        rsjobs += [(o, name, V, i, c) for i, c in enumerate(cases) for name in ("stand", "single_r")]
    t0 = time.time()
    with ProcessPoolExecutor(jobs) as ex:
        for o, scen, v, rnd, r, trace in ex.map(_walk32, walk_jobs):
            res[o]["walk" if v == V else "walk_nominal_v"][scen] = r
            if trace is not None:
                traces[f"{o}__{scen}"] = trace
            log(f"[{time.time() - t0:6.0f}s] {o} {scen} {v} V: ok {r['ok']} 최악 {r.get('worst')}")
        for o, name, v, idx, r in ex.map(_static32, sjobs):
            res[o]["static" if v == V else "static_nominal_v"][name] = r
        log(f"[{time.time() - t0:6.0f}s] 정적 시나리오 끝")
        rstat = {}
        for o, name, v, idx, r in ex.map(_static32, rsjobs, chunksize=2):
            rstat[(o, name, idx)] = r
        log(f"[{time.time() - t0:6.0f}s] 무작위 정적 끝")
        for o, scen, v, rnd, r, _ in ex.map(_walk32, rjobs, chunksize=2):
            res[o]["random"].setdefault(scen, []).append(r)
        log(f"[{time.time() - t0:6.0f}s] 무작위 보행 끝")
    short = set(P.stage3.motions32.short)
    for o in options:                                   # 짧은 동작: 1분 창(같은 조건 서기로 채움)
        for key in ("static", "static_nominal_v"):
            stand = res[o][key].get("stand")
            for name, r in res[o][key].items():
                if name in short:
                    short_judge(r, stand, W)
        sr = []
        for i in range(len(cases)):
            r = rstat[(o, "single_r", i)]
            stand = rstat[(o, "stand", i)]
            sr.append(short_judge(r, stand if stand["ok"] else None, W))
        res[o]["random"]["single_r"] = sr
        res[o]["random"]["stand"] = [rstat[(o, "stand", i)] for i in range(len(cases))]
    walk_s = float(P.stage3.motions32.walk_short_s)
    for o in options:                                   # 걷는 짧은 동작(옆걸음 40): 한 번 10초 + 서기로 채운 1분 창
        for wkey, skey in (("walk", "static"), ("walk_nominal_v", "static_nominal_v")):
            stand = res[o][skey].get("stand")
            for scen, r in res[o][wkey].items():
                if base_scen(scen) in short and r.get("joints"):
                    walk_short_judge(r, stand if stand and stand.get("ok") else None, W, walk_s)
        for scen, rows in res[o]["random"].items():
            if scen in short and scen not in STATICS:
                for i, r in enumerate(rows):
                    st = rstat.get((o, "stand", i))
                    if r.get("joints"):
                        walk_short_judge(r, st if st and st.get("ok") else None, W, walk_s)
    for o in options:                                   # 보고서·그림에 쓰지 않는 큰 값은 덜어 낸다
        for key in ("static", "static_nominal_v"):
            for r in res[o][key].values():
                for v in r["joints"].values():
                    v.pop("sumsq", None)
        for name in ("single_r", "stand"):
            for r in res[o]["random"][name]:
                for v in r["joints"].values():
                    v.pop("sumsq", None)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(_clean({"options": res, "gaits": used, "n_random": n_random, "window_s": W, "statics_only": list(statics_only),
                                      "motions": {"continuous": list(P.stage3.motions32.continuous), "short": sorted(short)},
                                      "volts": {"gate": V, "nominal": Vn}}), ensure_ascii=False), encoding="utf-8")
    flat = {}
    for k, (t, tau, I) in traces.items():
        flat[k + "__t"], flat[k + "__tau"], flat[k + "__i"] = t, tau, I
    from sim.stage3.servo import Sim
    order = Sim(P.stage3.options[options[0]].variant, P).joints      # 열 순서 = MJCF 관절 순서(params 순서와 다르다)
    np.savez_compressed(traces_path, joints=np.array(order), **flat)
    log(f"끝: {out.relative_to(ROOT)}")
    return res


def stand_compare(knees=(20,), option="R0", jobs=8, n_random=None, log=print):
    """서기 자세 무릎 각(params stance.stand_knee_deg)을 바꾸면 서기·짧은 동작(1분 창)·한 발 서기 무작위가 어떻게
    되는지(10.2 V). 정할 것(제안) 자료 — 게이트 결과(stage32.json)는 30 그대로."""
    P = load()
    n_random = P.stage3.random.n if n_random is None else n_random
    cases = random_cases(P, n_random, P.stage3.random.seed)
    V = float(P.actuation.judge_voltage)
    W = float(P.stage3.motions32.short_window_s)
    jobs_ = [(option, name, V, None, None, k) for k in knees for name in STATICS]
    jobs_ += [(option, name, V, i, c, k) for k in knees for i, c in enumerate(cases) for name in ("stand", "single_r")]
    keys = [(a[5], a[1], a[3]) for a in jobs_]
    out = {}
    with ProcessPoolExecutor(jobs) as ex:
        res = dict(zip(keys, (r for *_, r in ex.map(_static32, jobs_, chunksize=2))))
    short = set(P.stage3.motions32.short)
    for k in knees:
        st = {name: res[(k, name, None)] for name in STATICS}
        for name, r in st.items():
            if name in short:
                short_judge(r, st["stand"], W)
        rnd = []
        for i in range(len(cases)):
            stand = res[(k, "stand", i)]
            rnd.append(short_judge(res[(k, "single_r", i)], stand if stand["ok"] else None, W))
        for r in list(st.values()) + rnd + [res[(k, "stand", i)] for i in range(len(cases))]:
            for v in r["joints"].values():
                v.pop("sumsq", None)
        out[str(k)] = {"static": st, "random_single_r": rnd, "random_stand": [res[(k, "stand", i)] for i in range(len(cases))]}
        knee_st = max(v["rms"] for j, v in st["stand"]["joints"].items() if j.endswith("knee"))
        log(f"서기 무릎 {k}°: 서기 무릎 RMS {knee_st:.3f}, 한 발 서기 무작위 {sum(x['ok'] for x in rnd)}/{len(rnd)}")
    path = OUT.with_name("stage32_stand.json")
    path.write_text(json.dumps(_clean({"option": option, "knees": list(knees), "volts": V, "results": out}), ensure_ascii=False),
                    encoding="utf-8")
    log(f"끝: {path.relative_to(ROOT)}")
    return out


# ---------------------------------------------------------------- 벤치 기준값(사용자 답 5)
def square_equiv(x):
    """같은 RMS(발열)와 같은 평균 |τ|를 갖는 네모 파형(짐 A를 duty 동안, 나머지 0): A = E[τ²]/E[|τ|], duty = E[|τ|]²/E[τ²]."""
    x = np.abs(np.asarray(x, float))
    m1, m2 = float(x.mean()), float((x * x).mean())
    return m2 / m1, m1 * m1 / m2


def bench_ref(log=print):
    R = json.loads(OUT.read_text(encoding="utf-8"))
    Z = np.load(TRACES)
    joints = [str(j) for j in Z["joints"]]
    P = load()
    out = {"_note": "자동 생성 — python -m sim.stage3.gate32 bench-ref. 단계 3.2 R0 시뮬(10.2 V 이름값)에서 벤치에 걸 토크. "
                    "walk_like = 같은 RMS·같은 평균 |τ|의 네모 파형(짐 torque_nm를 duty 동안, 주기 cycle_s = 걸음 두 번).",
           "limits_nm": {"XL430_rms": round(0.2 * float(P.actuators.XL430.stall), 3),
                         "XM430_rms": round(0.2 * float(P.actuators.XM430.stall), 3)}}
    O = R["options"]["R0"]
    for label in ["fwd_10", "side_40"] + sorted((k for k in O["walk"] if is_knee(k)), reverse=True):
        r = O["walk"].get(label)
        key = f"R0__{label}"
        if not r or key + "__t" not in Z:
            continue
        t, tau = Z[key + "__t"].astype(float), Z[key + "__tau"].astype(float)
        dt = float(np.median(np.diff(t)))
        w = int(round(float(P.stage3.gate.rms_window_s) / dt))
        kj = max((j for j in joints if j.endswith("knee")), key=lambda j: r["joints"][j]["rms"])
        x = tau[:, joints.index(kj)]
        sq = np.concatenate([[0.0], np.cumsum(x * x)])
        k0 = int(np.argmax(sq[w:] - sq[:-w])) if len(x) > w else 0
        seg = x[k0:k0 + w]
        A, d = square_equiv(seg)
        gp = r["cfg"]
        rnd = [max(v["rms"] for j, v in x["joints"].items() if j.endswith("knee"))
               for x in O["random"].get(label, []) if x.get("ok")]
        out[label] = {"joint": kj, "rms10_nm": r["joints"][kj]["rms"], "peak_nm": r["joints"][kj]["peak"],
                      "random": {"n_ok": len(rnd), "n": len(O["random"].get(label, [])),
                                 "rms10_p50_nm": round(float(np.percentile(rnd, 50)), 3) if rnd else None,
                                 "rms10_p90_nm": round(float(np.percentile(rnd, 90)), 3) if rnd else None,
                                 "rms10_max_nm": round(float(max(rnd)), 3) if rnd else None},
                      "mean_abs_nm": round(float(np.abs(seg).mean()), 3),
                      "walk_like": {"torque_nm": round(A, 3), "duty": round(d, 3), "cycle_s": round(2 * gp["step_s"], 3)},
                      "gait": {k: gp[k] for k in ("knee", "step_s", "double_ratio", "step_height", "sway", "lean", "vx")},
                      "hip_roll_rms10_nm": max(v["rms"] for j, v in r["joints"].items() if j.endswith("hip_roll"))}
    st = O["static"].get("stand")
    if st:
        out["stand"] = {"knee_rms_nm": max(v["rms"] for j, v in st["joints"].items() if j.endswith("knee")),
                        "knee_deg": float(P.stance.stand_knee_deg)}
    BENCH_REF.write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    log(f"벤치 기준값: {BENCH_REF.relative_to(ROOT)}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("search", "knee", "knee-side", "gate", "stand", "bench-ref"))
    ap.add_argument("--knees", default="20", help="stand: 서기 무릎 각(쉼표)")
    ap.add_argument("--options", default=",".join(OPTIONS))
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--n", type=int, default=None, help="무작위 벌 수(기본 params 64)")
    a = ap.parse_args()
    t0 = time.time()
    log = lambda s: print(f"[{time.time() - t0:7.1f}s] {s}", flush=True)
    if a.what == "search":
        g31.search(NEW, jobs=a.jobs, log=log, out=BEST, stage="3.2")
    elif a.what == "knee":
        knee_search(jobs=a.jobs, log=log)
    elif a.what == "knee-side":
        knee_side(jobs=a.jobs, log=log)
    elif a.what == "gate":
        gate(tuple(a.options.split(",")), jobs=a.jobs, n_random=a.n, log=log)
    elif a.what == "stand":
        stand_compare(tuple(float(x) for x in a.knees.split(",")), jobs=a.jobs, n_random=a.n, log=log)
    else:
        bench_ref(log=log)


if __name__ == "__main__":
    main()
