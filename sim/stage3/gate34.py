"""단계 3.4 B~D(SPEC v1.5 3.4 할 일): 1호기 앞뒤 무게중심 목표·관절별 무작위 분포·추정 견고성. 외장 덮개 질량 자리값을 넣은 모델
(params exterior.placeholder_g, 3.5에서 실제 덮개로 바꿈), XM430 전류 제한, 옆걸음 40은 짧은 동작.

    python -m sim.stage3.gate34 target      # B: 목표 0·2·4·6·8 mm(추정 켬) × R0 두 걸음새·R3 × 보행 0.10·회전·서기·한 발·쪼그려 앉기 (무작위 64벌, 약 50분)
    python -m sim.stage3.gate34 gate        # 3.4 게이트 표(params target_mm = 고른 값으로 바꾼 뒤): R0·R3·C2 + R1·R2 짧은 동작 (약 15분)
    python -m sim.stage3.gate34 joints      # C: 고른 목표에서 R0·R3·C2 관절별 무작위 중앙·90%(RMS 비·순간 비 따로), 옆 쏠림 적분 켬/끔
    python -m sim.stage3.gate34 robust      # D: 엔코더 0.088° 양자화 + 백래시(다리 앞뒤 관절, XM430 0.25° 표기, XL430 표기 없음 → 0.25·0.5°)
    python -m sim.stage3.gate34 bench-ref   # 3.4 게이트 출력에서 R0 무릎 판단 토크 → bench/sim_ref.json

판정·고르기(SPEC v1.5): 목표마다 관절별 이름값과 무작위 중앙·90%(RMS 비·순간 비 따로), 버틴 수, 발끝 쪽 ZMP 여유(발마다 무게의 30% 넘게
실린 순간의 압력 중심 → 발바닥 앞 끝). 보행·회전 61/64 이상, 서기 64/64, 무릎 말고 관절 90% 비 ≤ 1을 지키는 목표 가운데 R0 게이트 걸음새
무릎 판단 토크(무작위를 앞뒤 무게중심 오차 0으로 맞춘 예측의 90%)가 가장 낮은 것.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from cad import ROOT
from cad.params import load
from sim.stage3 import gate31 as g31
from sim.stage3 import gate32 as g32
from sim.stage3 import gate33 as g33
from sim.stage3 import scenarios as sc
from sim.stage3.gate import _Override, _clean, judge, random_cases

OUT_B = ROOT / "out" / "reports" / "stage34_target.json"
OUT_C = ROOT / "out" / "reports" / "stage34_joints.json"
OUT_D = ROOT / "out" / "reports" / "stage34_robust.json"
OUT_G = ROOT / "out" / "reports" / "stage34_gate.json"
TRACES_G = ROOT / "out" / "reports" / "stage34_traces.npz"
TARGETS = (0.0, 2.0, 4.0, 6.0, 8.0)
CONFIGS = {"R0": ("R0", ("fwd_10", "turn_12")), "R0_knee": ("R0", ("knee_10", "knee_turn")), "R3": ("R3", ("fwd_10", "turn_12"))}
STATICS = ("stand", "single_r", "squat")


def _init_worker():
    import sim.stage3.servo as sv
    sv.LOG_COP = True


def _case(c):
    if c is None:
        return None
    rr = dict(c)
    rr["com_mm"] = np.array(c["com_mm"])
    return rr


def _arm_fn(P, gp, case):
    if case is None:
        return None
    out_roll = P.arm.walk_shoulder_roll_out
    T = gp["step_s"]

    def arm_fn(t, r=case):
        a = r["arm_amp_deg"] * math.sin(math.pi / T * t + r["arm_phase"])
        return {"l_shoulder_pitch": a, "r_shoulder_pitch": -a, "l_shoulder_roll": out_roll, "r_shoulder_roll": -out_roll}
    return arm_fn


def _compact(r, sim=None):
    out = {"ok": bool(r.get("ok")), "worst": r.get("worst"),
           "joints": {j: {k: v[k] for k in ("peak", "rms", "peak_lim", "rms_lim", "rms_all", "sumsq", "pass") if k in v}
                      for j, v in (r.get("joints") or {}).items()}}
    if "duration_s" in r:
        out["duration_s"] = r["duration_s"]
    if sim is not None:
        out["toe_margin_mm"] = sim.toe_margin()
        cx = getattr(sim, "_cx", None)
        if cx is not None and cx.on:
            out["comx_b_mm"] = round(float(cx.b) * 1000, 2)
            out["comx_events"] = int(cx.events)
    return out


def _walk(args):
    target, label, option, scen, gp, idx, case, extra = args
    P = load()
    over = {"enabled": True, "target_mm": float(target)}
    with _Override(P.stage3.com_x_est, over):
        r, tr = g31.walk31(P, option, g32.base_scen(scen), gp, rand=_case(case), volts=float(P.actuation.judge_voltage),
                           monitor_every=0, dist_every=0, arm_fn=_arm_fn(P, gp, case), keep_trace=True, bias=extra.get("bias"))
    sim = tr[0] if tr else None
    return target, label, scen, idx, _compact(r, sim)


def _static(args):
    target, label, option, name, idx, case, extra = args
    P = load()
    opt = g31.resolve(P, option)
    kw = {"volts": float(P.actuation.judge_voltage), "kinds": opt["kinds"], "gear": opt["gear"]}
    rand = _case(case)
    try:
        with _Override(P.stage3.com_x_est, {"enabled": True, "target_mm": float(target)}):
            if name.startswith("single"):
                L = P.stage3.single_leg31
                phases = [(L.shift, "shift"), (L.lift, "lift"), (L.hold, "hold"), (L.lower, "lower"), (L.back, "back"), (L.stand, "stand")]
                sim, ok, _ = sc.single_leg(P, opt["variant"], name[-1], rand=rand, lean_min=0.0, phases=phases, sim_kw=kw)
            elif name == "stand":
                sim, ok = sc.stand(P, opt["variant"], rand=rand, sim_kw=kw)
            else:
                sim, ok = sc.squat(P, opt["variant"], rand=rand, sim_kw=kw)
    except ValueError as e:                       # 역운동학이 범위 안 자세를 못 찾음(목표 무게중심이 닿지 않는 곳) = 못 버팀
        return target, label, name, idx, {"ok": False, "error": str(e)[:60], "joints": {}}
    st, (t, tau, q) = judge(P, sim)
    dt = float(np.median(np.diff(t))) if len(t) > 1 else sim.dt
    dur = len(t) * dt
    empty = np.ndim(tau) < 2                              # 기록이 시작되기 전에 넘어진 실행 — 값이 없다(gate32._static_body와 같이)
    for i, j in enumerate(sim.joints):
        ss = 0.0 if empty else float(np.sum(tau[:, i].astype(float) ** 2) * dt)
        st[j]["sumsq"] = ss
        st[j]["rms_all"] = math.sqrt(ss / dur) if dur > 0 else 0.0
    worst = max(max(v["peak"] / v["peak_lim"], v["rms"] / v["rms_lim"]) for v in st.values())
    r = {"ok": bool(ok), "joints": st, "worst": round(worst, 3), "duration_s": round(dur, 3)}
    return target, label, name, idx, _compact(r, sim)


def ratios(r, short=False):
    """관절마다 (RMS 비, 순간 비). 짧은 동작은 1분 창 RMS(rms60)."""
    out = {}
    for j, v in r["joints"].items():
        rms = v.get("rms60", v["rms"]) if short else v["rms"]
        out[j] = (rms / v["rms_lim"], v["peak"] / v["peak_lim"])
    return out


def summarize_set(nominal, rand_rows, short=False):
    ok = [r for r in rand_rows if r["ok"]]
    joints = sorted(nominal["joints"]) if nominal and nominal.get("joints") else sorted(ok[0]["joints"]) if ok else []
    per = {}
    for j in joints:
        rr = [ratios(r, short)[j] for r in ok]
        nm = ratios(nominal, short)[j] if nominal and nominal.get("ok") else (None, None)
        per[j] = {"nominal_rms": None if nm[0] is None else round(nm[0], 3), "nominal_peak": None if nm[1] is None else round(nm[1], 3),
                  "rms_p50": round(float(np.percentile([a for a, _ in rr], 50)), 3) if rr else None,
                  "rms_p90": round(float(np.percentile([a for a, _ in rr], 90)), 3) if rr else None,
                  "peak_p50": round(float(np.percentile([b for _, b in rr], 50)), 3) if rr else None,
                  "peak_p90": round(float(np.percentile([b for _, b in rr], 90)), 3) if rr else None}
    tmin = [r["toe_margin_mm"]["min"] for r in ok if r.get("toe_margin_mm")]
    tp5 = [r["toe_margin_mm"]["p5"] for r in ok if r.get("toe_margin_mm")]
    pc = lambda v, q: round(float(np.percentile(v, q)), 1) if v else None
    return {"survive": len(ok), "n": len(rand_rows), "nominal_ok": bool(nominal and nominal.get("ok")), "joints": per,
            "toe_min_mm": {"nominal": (nominal or {}).get("toe_margin_mm"), "random_p10": pc(tmin, 10), "random_min": min(tmin) if tmin else None,
                           "random_p5_p10": pc(tp5, 10), "random_p5_p50": pc(tp5, 50),
                           "zero_runs": sum(1 for v in tmin if v <= 0.5)},
            "worst_p50": round(float(np.percentile([max(max(a, b) for a, b in ratios(r, short).values()) for r in ok], 50)), 3) if ok else None}


def knee_vals(rand_rows, short=False):
    return [round(max(v.get("rms60", v["rms"]) if short else v["rms"] for j, v in r["joints"].items() if j.endswith("knee")), 4)
            if r["ok"] else None for r in rand_rows]


def knee_judge(rand_rows, cases, short=False):
    """무릎 판단 토크: 무작위 벌 무릎 RMS를 무작위 값 8개로 선형 맞춘 뒤 앞뒤 무게중심 오차만 0으로 둔 예측의 분포(3.3과 같은 방법).
    살아남은 벌이 12개보다 적으면 맞춤 없이 그대로의 분위수만."""
    vals = knee_vals(rand_rows, short)
    ok = [v for v in vals if v is not None]
    if len(ok) < 12:
        p90 = round(float(np.percentile(ok, 90)), 3) if ok else None
        return {"n": len(ok), "p90": p90, "raw_p90": p90, "vals": vals, "fit": False}
    return {**g33.com0_prediction(vals, cases), "vals": vals, "fit": True}


def target_sweep(jobs=8, n_random=None, targets=TARGETS, log=print):
    P = load()
    n = P.stage3.random.n if n_random is None else n_random
    cases = random_cases(P, n, P.stage3.random.seed)
    g33._use_best33()
    gaits = {o: g32.gaits_for(P, o)[0] for o in ("R0", "R3")}
    wjobs, sjobs = [], []
    for t in targets:
        for label, (o, scens) in CONFIGS.items():
            for scen in scens:
                gp = gaits[o][scen]["gp"]
                wjobs.append((t, label, o, scen, gp, -1, None, {}))
                wjobs += [(t, label, o, scen, gp, i, c, {}) for i, c in enumerate(cases)]
        for o in ("R0", "R3"):
            for name in STATICS:
                sjobs.append((t, o, o, name, -1, None, {}))
                sjobs += [(t, o, o, name, i, c, {}) for i, c in enumerate(cases)]
    t0 = time.time()
    res = {}
    with ProcessPoolExecutor(jobs, initializer=_init_worker) as ex:
        for t, label, scen, idx, r in ex.map(_walk, wjobs, chunksize=2):
            res.setdefault((t, label, scen), {})[idx] = r
        log(f"[{time.time() - t0:6.0f}s] 보행 {len(wjobs)}개")
        for t, label, name, idx, r in ex.map(_static, sjobs, chunksize=2):
            res.setdefault((t, label, name), {})[idx] = r
        log(f"[{time.time() - t0:6.0f}s] 정적 {len(sjobs)}개")
    W = float(P.stage3.motions32.short_window_s)
    out = {"targets": list(targets), "n_random": n, "rows": {}}
    for t in targets:
        row = {}
        for label, (o, scens) in CONFIGS.items():
            for scen in scens:
                d = res[(t, label, scen)]
                row[f"{label}/{scen}"] = {**summarize_set(d.get(-1), [d[i] for i in range(n)]),
                                          "knee_judge": knee_judge([d[i] for i in range(n)], cases)}
        for o in ("R0", "R3"):
            st = res[(t, o, "stand")]
            for name in STATICS:
                d = res[(t, o, name)]
                if name != "stand":
                    for i in [-1] + list(range(n)):
                        if d[i]["ok"]:
                            g32.short_judge(d[i], st[i] if st[i]["ok"] else None, W)
                row[f"{o}/{name}"] = {**summarize_set(d.get(-1), [d[i] for i in range(n)], short=name != "stand"),
                                      "knee_judge": knee_judge([d[i] for i in range(n)], cases, short=name != "stand")}
        row["choice"] = check_target(row)
        out["rows"][str(t)] = row
        log(f"목표 {t:+.0f} mm: " + ", ".join(f"{k} 버팀 {v['survive']}/{v['n']} 무릎 판단 {v['knee_judge']['p90']}"
                                           for k, v in row.items() if k != "choice") + f" | 조건 {row['choice']}")
    ok_t = [t for t in targets if out["rows"][str(t)]["choice"]["ok"]]
    best = min(ok_t, key=lambda t: out["rows"][str(t)]["R0/fwd_10"]["knee_judge"]["p90"]) if ok_t else None
    out["chosen_mm"] = best
    OUT_B.parent.mkdir(parents=True, exist_ok=True)
    OUT_B.write_text(json.dumps(_clean(out), ensure_ascii=False, indent=1), encoding="utf-8")
    log(f"고른 목표: {best} mm → {OUT_B.relative_to(ROOT)}")
    return out


def check_target(row):
    """SPEC v1.5: 보행·회전 61/64 이상, 서기 64/64, 무릎 말고 관절 90% 비(RMS·순간) ≤ 1 — R0 두 걸음새 기준(R3는 참고)."""
    why = []
    for k in ("R0/fwd_10", "R0/turn_12", "R0_knee/knee_10", "R0_knee/knee_turn"):
        if row[k]["survive"] < 61:
            why.append(f"{k} 버팀 {row[k]['survive']}")
    if row["R0/stand"]["survive"] < row["R0/stand"]["n"]:
        why.append(f"서기 {row['R0/stand']['survive']}")
    for k, v in row.items():
        if not k.startswith("R0") or k == "choice":
            continue
        for j, s in v["joints"].items():
            if j.endswith("knee"):
                continue
            for key in ("rms_p90", "peak_p90"):
                if s[key] is not None and s[key] > 1.0:
                    why.append(f"{k} {j} {key} {s[key]}")
    return {"ok": not why, "why": why[:8]}


def chosen_target(P=None):
    """B에서 고른 목표(stage34_target.json), 없으면 params 값."""
    if OUT_B.exists():
        c = json.loads(OUT_B.read_text(encoding="utf-8")).get("chosen_mm")
        if c is not None:
            return float(c)
    P = P or load()
    return float(P.stage3.com_x_est.target_mm)


def worst_driver(rows, short=False):
    """무작위 벌마다 최악 비를 정하는 (관절, RMS/순간) — 몇 번씩."""
    cnt = {}
    for r in rows:
        if not r["ok"]:
            continue
        best = None
        for j, (a, b) in ratios(r, short).items():
            for key, v in (("rms", a), ("peak", b)):
                if best is None or v > best[0]:
                    best = (v, j, key)
        k = f"{best[1]} {best[2]}"
        cnt[k] = cnt.get(k, 0) + 1
    return dict(sorted(cnt.items(), key=lambda kv: -kv[1]))


def joint_tables(jobs=8, n_random=None, log=print):
    """C: 고른 목표에서 R0·R3·C2 관절별 무작위 분포 + 최악 비를 정하는 관절·지표 + 옆 쏠림 적분(ki_y) 켬/끔."""
    P = load()
    n = P.stage3.random.n if n_random is None else n_random
    cases = random_cases(P, n, P.stage3.random.seed)
    g33._use_best33()
    t = chosen_target(P)
    ki = float(P.stage3.gait.bias.get("ki_y", 0.0)) or 0.3
    wjobs, sjobs = [], []
    for o in ("R0", "R3", "C2"):
        gp_all = g32.gaits_for(P, o)[0]
        for scen in ("fwd_10", "turn_12"):
            gp = gp_all[scen]["gp"]
            for bias, tag in ((False, "off"), ({"ki_y": ki}, "on")):
                lab = f"{o}/{scen}/bias_{tag}"
                wjobs.append((t, lab, o, scen, gp, -1, None, {"bias": bias}))
                wjobs += [(t, lab, o, scen, gp, i, c, {"bias": bias}) for i, c in enumerate(cases)]
        for name in STATICS:
            sjobs.append((t, o, o, name, -1, None, {}))
            sjobs += [(t, o, o, name, i, c, {}) for i, c in enumerate(cases)]
    res = {}
    t0 = time.time()
    with ProcessPoolExecutor(jobs, initializer=_init_worker) as ex:
        for _, lab, scen, idx, r in ex.map(_walk, wjobs, chunksize=2):
            res.setdefault(lab, {})[idx] = r
        for _, lab, name, idx, r in ex.map(_static, sjobs, chunksize=2):
            res.setdefault(f"{lab}/{name}", {})[idx] = r
    log(f"[{time.time() - t0:6.0f}s] {len(wjobs) + len(sjobs)}개")
    W = float(P.stage3.motions32.short_window_s)
    out = {"target_mm": t, "ki_y_on": ki, "n_random": n, "rows": {}}
    for o in ("R0", "R3", "C2"):
        st = res[f"{o}/stand"]
        for name in ("single_r", "squat"):
            d = res[f"{o}/{name}"]
            for i in [-1] + list(range(n)):
                if d[i]["ok"]:
                    g32.short_judge(d[i], st[i] if st[i]["ok"] else None, W)
    for lab, d in res.items():
        short = lab.endswith(("single_r", "squat"))
        rows = [d[i] for i in range(n)]
        out["rows"][lab] = {**summarize_set(d.get(-1), rows, short), "worst_driver": worst_driver(rows, short)}
    OUT_C.write_text(json.dumps(_clean(out), ensure_ascii=False, indent=1), encoding="utf-8")
    log(f"끝: {OUT_C.relative_to(ROOT)}")
    return out


ROBUST = {"base": {}, "enc": {"encoder_deg": 0.088},
          "enc_bl25": {"encoder_deg": 0.088, "backlash_deg": 0.25}, "enc_bl50": {"encoder_deg": 0.088, "backlash_deg": 0.5}}


def _robust_walk(args):
    tag, rest = args[0], args[1:]
    import sim.stage3.servo as sv
    sv.ENCODER_DEG = ROBUST[tag].get("encoder_deg", 0.0)
    sv.BACKLASH_DEG = ROBUST[tag].get("backlash_deg", 0.0)
    try:
        return (tag,) + _walk(rest)
    finally:
        sv.ENCODER_DEG = sv.BACKLASH_DEG = 0.0


def _robust_static(args):
    tag, rest = args[0], args[1:]
    import sim.stage3.servo as sv
    sv.ENCODER_DEG = ROBUST[tag].get("encoder_deg", 0.0)
    sv.BACKLASH_DEG = ROBUST[tag].get("backlash_deg", 0.0)
    try:
        return (tag,) + _static(rest)
    finally:
        sv.ENCODER_DEG = sv.BACKLASH_DEG = 0.0


def robust(jobs=8, n_random=None, log=print):
    """D: 고른 목표에서 R0 게이트 걸음새 보행·서기·한 발 서기를 그대로 / 엔코더 0.088° / + 백래시 0.25° / + 0.5°로 — 앞뒤 추정 값과 무릎 판단이
    같은지. XM430 백래시 0.25°(e-manual 15 arcmin), XL430은 표기 없음 → 0.25°(같은 X 계열 표기)와 0.5°(플라스틱 기어 어림). 백래시는
    servo.BACKLASH_JOINTS(발목 피치·무릎·고관절 피치 — 앞뒤 추정이 읽는 사슬)에만: 서보 축을 따로 적분하는 결합은 가벼운 끝 링크(발목 롤·팔)에서
    불안정해(백래시 0.05°에서도 넘어짐) 넣지 않는다."""
    P = load()
    n = P.stage3.random.n if n_random is None else n_random
    cases = random_cases(P, n, P.stage3.random.seed)
    g33._use_best33()
    t = chosen_target(P)
    gp = g32.gaits_for(P, "R0")[0]["fwd_10"]["gp"]
    wjobs, sjobs = [], []
    for tag in ROBUST:
        wjobs.append((tag, t, "R0", "R0", "fwd_10", gp, -1, None, {}))
        wjobs += [(tag, t, "R0", "R0", "fwd_10", gp, i, c, {}) for i, c in enumerate(cases)]
        for name in ("stand", "single_r"):
            sjobs.append((tag, t, "R0", "R0", name, -1, None, {}))
            sjobs += [(tag, t, "R0", "R0", name, i, c, {}) for i, c in enumerate(cases)]
    res = {}
    t0 = time.time()
    with ProcessPoolExecutor(jobs, initializer=_init_worker) as ex:
        for tag, _, lab, scen, idx, r in ex.map(_robust_walk, wjobs, chunksize=2):
            res.setdefault((tag, scen), {})[idx] = r
        for tag, _, lab, name, idx, r in ex.map(_robust_static, sjobs, chunksize=2):
            res.setdefault((tag, name), {})[idx] = r
    log(f"[{time.time() - t0:6.0f}s] {len(wjobs) + len(sjobs)}개")
    W = float(P.stage3.motions32.short_window_s)
    out = {"target_mm": t, "variants": ROBUST, "n_random": n, "rows": {}}
    for tag in ROBUST:
        st, sl = res[(tag, "stand")], res[(tag, "single_r")]
        for i in [-1] + list(range(n)):
            if sl[i]["ok"]:
                g32.short_judge(sl[i], st[i] if st[i]["ok"] else None, W)
        for scen in ("fwd_10", "stand", "single_r"):
            d = res[(tag, scen)]
            rows = [d[i] for i in range(n)]
            short = scen == "single_r"
            out["rows"][f"{tag}/{scen}"] = {**summarize_set(d.get(-1), rows, short), "knee_judge": knee_judge(rows, cases, short),
                                            "comx_b_mm": {"nominal": d[-1].get("comx_b_mm"),
                                                          "p50": _pct([r.get("comx_b_mm") for r in rows if r["ok"]], 50)}}
    OUT_D.write_text(json.dumps(_clean(out), ensure_ascii=False, indent=1), encoding="utf-8")
    log(f"끝: {OUT_D.relative_to(ROOT)}")
    return out


def _pct(vals, q):
    v = [x for x in vals if x is not None]
    return round(float(np.percentile(v, q)), 2) if v else None


def bench_ref(log=print, gate_path=None, traces_path=None, label=None):
    """3.4 게이트 출력(stage34_gate.json·흔적)에서 R0 무릎 판단 토크(무작위를 앞뒤 오차 0으로 맞춘 예측의 90%)와 걸음처럼 파형
    → bench/sim_ref.json(3.3과 같은 꼴, 같은 방법). 1호기 설정(앞뒤 추정 켬·목표 params, 옆 쏠림 적분 params) 그대로.
    gate_path·traces_path·label: 다른 단계 게이트(3.6)에서 같은 방법으로."""
    P = load()
    R = json.loads((gate_path or OUT_G).read_text(encoding="utf-8"))
    Z = np.load(traces_path or TRACES_G)
    joints = [str(j) for j in Z["joints"]]
    cases = random_cases(P, R["n_random"], P.stage3.random.seed)
    O = R["options"]["R0"]
    label = label or "python -m sim.stage3.gate34 bench-ref. 단계 3.4 R0 시뮬(10.2 V, 서기 무릎 20°, 정지턱·외장 덮개 자리값 50 g, "
    out = {"_note": "자동 생성 — " + label +
                    f"앞뒤 추정 켬·목표 {float(P.stage3.com_x_est.target_mm):+.0f} mm, 옆 쏠림 적분 ki_y {float(P.stage3.gait.bias.ki_y)}). "
                    "rms10_nm = 이름값, com0 = 무작위 64벌을 앞뒤 무게중심 오차 0으로 맞춘 선형 예측(판단 토크 = p90, 사용자 답 1). "
                    "walk_like = 같은 RMS·같은 평균 |τ|의 네모 파형(짐 torque_nm를 duty 동안, 주기 cycle_s = 걸음 두 번).",
           "limits_nm": {"XL430_rms": round(0.2 * float(P.actuators.XL430.stall), 3),
                         "XC430_rms": round(0.2 * float(P.actuators.XC430.stall) * 11.1 / 12.0, 3),
                         "XM430_rms": round(0.2 * float(P.actuators.XM430.stall), 3)}}
    for label in ["fwd_10", "knee_10", "knee_09", "knee_08", "knee_side40"]:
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
        A, d = g32.square_equiv(x[k0:k0 + w])
        vals = [g33.knee_of(x_) for x_ in O["random"].get(label, [])]
        gp = r["cfg"]
        ok = [v for v in vals if v is not None]
        out[label] = {"joint": kj, "rms10_nm": r["joints"][kj]["rms"], "peak_nm": r["joints"][kj]["peak"],
                      "mean_abs_nm": round(float(np.abs(x[k0:k0 + w]).mean()), 3),
                      "walk_like": {"torque_nm": round(A, 3), "duty": round(d, 3), "cycle_s": round(2 * gp["step_s"], 3)},
                      "random": {"n_ok": len(ok), "n": len(vals),
                                 "rms10_p50_nm": round(float(np.percentile(ok, 50)), 3) if ok else None,
                                 "rms10_p90_nm": round(float(np.percentile(ok, 90)), 3) if ok else None,
                                 "rms10_max_nm": round(float(max(ok)), 3) if ok else None},
                      "com0": g33.com0_prediction(vals, cases) if len(ok) >= 12 else None,
                      "gait": {k: gp[k] for k in ("knee", "step_s", "double_ratio", "step_height", "sway", "lean", "vx") if k in gp}}
    st = O["static"].get("stand")
    stand_vals = [g33.knee_of(x_) for x_ in O["random"].get("stand", [])]
    out["stand"] = {"knee_rms_nm": g33.knee_of(st), "knee_deg": float(P.stance.stand_knee_deg),
                    "com0": g33.com0_prediction(stand_vals, cases)}
    out["judge"] = {"gate_gait_nm": out["fwd_10"]["com0"]["p90"], "low_gait_nm": out["knee_10"]["com0"]["p90"],
                    "stand_nm": out["stand"]["com0"]["p90"], "walk_share": 0.2, "ambient_ref_c": 25.0, "ambient_hot_c": 30.0,
                    "max_temp_c": 60.0, "walk_minutes_min": 10.0,
                    "rule": "사용자 답 1(2026-11-10): C ≥ 게이트 걸음새 → XL430 + 게이트 걸음새, 무릎 낮춘 걸음새 ≤ C < 게이트 → XL430 + "
                            "무릎 낮춘 걸음새, 그보다 작으면 ①·② 둘 다 맞으면 XL430 + 온도 감시, 아니면 무릎 교체"}
    g32.BENCH_REF.write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    log(f"벤치 기준값: {g32.BENCH_REF.relative_to(ROOT)} — 판단 토크 게이트 {out['judge']['gate_gait_nm']}·"
        f"낮춘 {out['judge']['low_gait_nm']}·서기 {out['judge']['stand_nm']} N·m")
    return out


def gate(jobs=8, n_random=None, log=print):
    """3.4 게이트 표(SPEC 11장 3.4): 3.3과 같은 게이트(R0·R3·C2 + R1·R2 짧은 동작)를 지금 모델(정지턱·외장 자리값·XM430 전류 제한)과
    params 앞뒤 추정(켬, target_mm = B에서 고른 값을 params에 써 둔 뒤)으로. 옆걸음 40은 짧은 동작."""
    P = load()
    t = chosen_target(P)
    if abs(float(P.stage3.com_x_est.target_mm) - (t or 0.0)) > 1e-9:
        raise SystemExit(f"params stage3.com_x_est.target_mm({P.stage3.com_x_est.target_mm})를 B에서 고른 {t} mm로 먼저 바꾼다")
    g33._use_best33()
    return g32.gate(g33.OPTIONS, jobs=jobs, n_random=n_random, log=log, out=OUT_G, traces_path=TRACES_G, statics_only=g33.STATICS_ONLY)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("target", "gate", "joints", "robust", "bench-ref"))
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--n", type=int, default=None)
    ap.add_argument("--targets", default=None, help="B 목표 mm 쉼표 목록(기본 0,2,4,6,8)")
    a = ap.parse_args()
    if a.what == "target":
        tg = TARGETS if a.targets is None else tuple(float(x) for x in a.targets.split(","))
        target_sweep(a.jobs, a.n, tg)
    elif a.what == "gate":
        gate(a.jobs, a.n)
    elif a.what == "joints":
        joint_tables(a.jobs, a.n)
    elif a.what == "robust":
        robust(a.jobs, a.n)
    else:
        bench_ref()


if __name__ == "__main__":
    main()
