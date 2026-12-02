"""단계 3.3: SPEC v1.4(서기 무릎 20°, 발끝 올림 43°, 정지턱 질량 포함) — 사용자 지시 2026-11-10 밤.

    python -m sim.stage3.gate33 search      # R3(R0 + 무릎 XC430-W240) 걸음새 → sim/stage3/best33.yaml (약 2분)
    python -m sim.stage3.gate33 gate        # R0·R3·C2 게이트·짧은 동작 + R1·R2 짧은 동작 → out/reports/stage33.json (약 12분)
    python -m sim.stage3.gate33 comx        # 앞뒤 무게중심 추정 켬/끔(R0, 무작위 64벌) → out/reports/stage33_comx.json (약 6분)
    python -m sim.stage3.gate33 bench-ref   # 벤치 기준값(이름값 + 무게중심 오차 0 예측 90%) → bench/sim_ref.json

판정은 3.2와 같다(동작 두 갈래, 10.2 V, 64벌). 바뀐 것: 서기 자세 무릎 20°(1분 창의 서기 채움도), 정지턱 질량(+22.9 g),
R3 무릎 XC430-W240(연속 한도 0.35 N·m — 11.1 V 환산 스톨 1.76의 20%, 사용자 결정). R1·R2는 서기·짧은 동작만 다시(사용자: 표만 갱신).
벤치 판단 토크(사용자 답 1) = 무작위 64벌 무릎 RMS를 무게중심 앞뒤 오차 0으로 맞춘 선형 예측의 90% 값.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import yaml

from cad import ROOT
from cad.params import load
from sim.stage3 import gate31 as g31
from sim.stage3 import gate32 as g32
from sim.stage3.gate import _clean, _Override, random_cases

OUT = ROOT / "out" / "reports" / "stage33.json"
TRACES = ROOT / "out" / "reports" / "stage33_traces.npz"
COMX = ROOT / "out" / "reports" / "stage33_comx.json"
BEST = ROOT / "software" / "sim" / "stage3" / "best33.yaml"
OPTIONS = ("R0", "R3", "C2", "R1", "R2")
STATICS_ONLY = ("R1", "R2")
FEATURES = ("com_x", "com_y", "head_mass", "latency_ms", "friction", "kp_knee", "str_knee", "arm_amp")


def _use_best33():
    if BEST not in g32.BEST_FILES:
        g32.BEST_FILES.append(BEST)


# ---------------------------------------------------------------- 무게중심 오차 0 예측(사용자 답 1의 판단 토크)
def features(c: dict) -> list:
    return [c["com_mm"][0], c["com_mm"][1], c["head_mass"], c["latency_s"] * 1000, c["friction"],
            0.5 * (c["kp"]["l_knee"] + c["kp"]["r_knee"]), 0.5 * (c["strength"]["l_knee"] + c["strength"]["r_knee"]),
            c["arm_amp_deg"]]


def com0_prediction(values, cases) -> dict:
    """values[i](넘어진 벌은 None) ~ 무작위 값 선형 맞춤 → 앞뒤 무게중심 오차만 0으로 둔 예측의 분포."""
    rows = [(features(c), v) for c, v in zip(cases, values) if v is not None]
    X = np.array([r[0] + [1.0] for r in rows], float)
    y = np.array([r[1] for r in rows], float)
    coef, *_ = np.linalg.lstsq(X, y, rcond=None)
    r2 = 1 - float(np.sum((y - X @ coef) ** 2) / np.sum((y - y.mean()) ** 2))
    X0 = X.copy()
    X0[:, 0] = 0.0
    p0 = X0 @ coef
    return {"n": len(y), "r2": round(r2, 3), "per_mm_com_x": round(float(coef[0]), 4),
            "p50": round(float(np.percentile(p0, 50)), 3), "p90": round(float(np.percentile(p0, 90)), 3),
            "max": round(float(p0.max()), 3), "raw_p50": round(float(np.percentile(y, 50)), 3),
            "raw_p90": round(float(np.percentile(y, 90)), 3), "raw_max": round(float(y.max()), 3)}


def knee_of(r, key="rms"):
    if not r or not r.get("ok"):
        return None
    return max(v[key] for j, v in r["joints"].items() if j.endswith("knee"))


# ---------------------------------------------------------------- 앞뒤 무게중심 추정 켬/끔(사용자 지시 3.3-3)
def _comx_walk(args):
    on, label, base, gp, case = args
    P = load()
    rr = dict(case)
    rr["com_mm"] = np.array(case["com_mm"])
    out_roll = P.arm.walk_shoulder_roll_out
    T = gp["step_s"]

    def arm_fn(t, r=case):
        a = r["arm_amp_deg"] * math.sin(math.pi / T * t + r["arm_phase"])
        return {"l_shoulder_pitch": a, "r_shoulder_pitch": -a, "l_shoulder_roll": out_roll, "r_shoulder_roll": -out_roll}
    with _Override(P.stage3.com_x_est, {"enabled": bool(on)}):
        r, _ = g31.walk31(P, "R0", base, gp, rand=rr, volts=float(P.actuation.judge_voltage), monitor_every=0,
                          dist_every=0, arm_fn=arm_fn)
    return on, label, {"ok": r.get("ok", False), "knee_rms": knee_of(r), "worst": r.get("worst")}


def _comx_static(args):
    on, name, idx, case = args
    P = load()
    rr = dict(case)
    rr["com_mm"] = np.array(case["com_mm"])
    with _Override(P.stage3.com_x_est, {"enabled": bool(on), "stand_imu": True}):   # 서기는 끔도 IMU 발목 보정(추정만 다르게)
        res = g32._static_body(P, "R0", name, float(P.actuation.judge_voltage), idx, rr)[4]
    return on, name, idx, res


def comx(jobs=8, n_random=None, log=print):
    P = load()
    n = P.stage3.random.n if n_random is None else n_random
    cases = random_cases(P, n, P.stage3.random.seed)
    _use_best33()
    gaits, _ = g32.gaits_for(P, "R0")
    walks = {"fwd_10": gaits["fwd_10"]["gp"], "knee_10": gaits["knee_10"]["gp"]}
    wjobs = [(on, lab, "fwd_10", gp, c) for on in (False, True) for lab, gp in walks.items() for c in cases]
    sjobs = [(on, name, i, c) for on in (False, True) for name in ("stand", "single_r") for i, c in enumerate(cases)]
    t0 = time.time()
    with ProcessPoolExecutor(jobs) as ex:
        wres = list(ex.map(_comx_walk, wjobs, chunksize=2))
        log(f"보행 {len(wres)}개 ({time.time() - t0:.0f} s)")
        sres = list(ex.map(_comx_static, sjobs, chunksize=2))
        log(f"정적 {len(sres)}개 ({time.time() - t0:.0f} s)")
    W = float(P.stage3.motions32.short_window_s)
    out = {"cases": n, "gaits": walks, "params": dict(P.stage3.com_x_est), "rows": {}}
    for on in (False, True):
        key = "on" if on else "off"
        row = {}
        for lab in walks:
            vals = [r["knee_rms"] if r["ok"] else None for o, l_, r in wres if o == on and l_ == lab]
            ok = [v for v in vals if v is not None]
            row[lab] = {"survive": len(ok), "p50": round(float(np.percentile(ok, 50)), 3), "p90": round(float(np.percentile(ok, 90)), 3),
                        "max": round(float(max(ok)), 3), "com0": com0_prediction(vals, cases)}
        st = {i: r for o, nm, i, r in sres if o == on and nm == "stand"}
        sl = {i: r for o, nm, i, r in sres if o == on and nm == "single_r"}
        stand_v = [knee_of(st[i]) for i in range(n)]
        okst = [v for v in stand_v if v is not None]
        row["stand"] = {"survive": len(okst), "p50": round(float(np.percentile(okst, 50)), 3),
                        "p90": round(float(np.percentile(okst, 90)), 3), "max": round(float(max(okst)), 3),
                        "com0": com0_prediction(stand_v, cases)}
        sv, sv10 = [], []
        for i in range(n):
            r = sl[i]
            if r["ok"]:
                g32.short_judge(r, st[i] if st[i]["ok"] else None, W)
            sv.append(knee_of(r, "rms60") if r["ok"] else None)
            sv10.append(knee_of(r) if r["ok"] else None)
        ok60 = [v for v in sv if v is not None]
        row["single_r"] = {"survive": len(ok60), "p50": round(float(np.percentile(ok60, 50)), 3),
                           "p90": round(float(np.percentile(ok60, 90)), 3), "max": round(float(max(ok60)), 3),
                           "p90_10s": round(float(np.percentile([v for v in sv10 if v is not None], 90)), 3),
                           "pass": sum(1 for i in range(n) if sl[i]["ok"] and sl[i]["worst"] <= 1.0)}
        out["rows"][key] = row
        log(f"추정 {key}: " + ", ".join(f"{k} 버팀 {v['survive']}/{n} 무릎 중앙 {v['p50']}·90% {v['p90']}" for k, v in row.items()))
    COMX.parent.mkdir(parents=True, exist_ok=True)
    COMX.write_text(json.dumps(_clean(out), ensure_ascii=False, indent=1), encoding="utf-8")
    return out


# ---------------------------------------------------------------- 벤치 기준값(사용자 답 1·벤치 고침)
def bench_ref(log=print):
    P = load()
    R = json.loads(OUT.read_text(encoding="utf-8"))
    Z = np.load(TRACES)
    joints = [str(j) for j in Z["joints"]]
    cases = random_cases(P, R["n_random"], P.stage3.random.seed)
    O = R["options"]["R0"]
    out = {"_note": "자동 생성 — python -m sim.stage3.gate33 bench-ref. 단계 3.3 R0 시뮬(10.2 V, 서기 무릎 20°, 정지턱 포함). "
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
        runs = O["random"].get(label, [])
        vals = [knee_of(x_) for x_ in runs]
        gp = r["cfg"]
        out[label] = {"joint": kj, "rms10_nm": r["joints"][kj]["rms"], "peak_nm": r["joints"][kj]["peak"],
                      "mean_abs_nm": round(float(np.abs(x[k0:k0 + w]).mean()), 3),
                      "walk_like": {"torque_nm": round(A, 3), "duty": round(d, 3), "cycle_s": round(2 * gp["step_s"], 3)},
                      "random": {"n_ok": sum(v is not None for v in vals), "n": len(vals),
                                 "rms10_p50_nm": round(float(np.percentile([v for v in vals if v is not None], 50)), 3),
                                 "rms10_p90_nm": round(float(np.percentile([v for v in vals if v is not None], 90)), 3),
                                 "rms10_max_nm": round(float(max(v for v in vals if v is not None)), 3)},
                      "com0": com0_prediction(vals, cases),
                      "gait": {k: gp[k] for k in ("knee", "step_s", "double_ratio", "step_height", "sway", "lean", "vx")}}
    st = O["static"].get("stand")
    stand_vals = [knee_of(x_) for x_ in O["random"].get("stand", [])]
    out["stand"] = {"knee_rms_nm": knee_of(st), "knee_deg": float(P.stance.stand_knee_deg),
                    "com0": com0_prediction(stand_vals, cases)}
    out["judge"] = {"gate_gait_nm": out["fwd_10"]["com0"]["p90"], "low_gait_nm": out["knee_10"]["com0"]["p90"],
                    "stand_nm": out["stand"]["com0"]["p90"], "walk_share": 0.2, "ambient_ref_c": 25.0, "ambient_hot_c": 30.0,
                    "max_temp_c": 60.0, "walk_minutes_min": 10.0,
                    "rule": "사용자 답 1(2026-11-10): C ≥ 게이트 걸음새 → XL430 + 게이트 걸음새, 무릎 낮춘 걸음새 ≤ C < 게이트 → XL430 + "
                            "무릎 낮춘 걸음새, 그보다 작으면 ①·② 둘 다 맞으면 XL430 + 온도 감시, 아니면 무릎 교체"}
    g32.BENCH_REF.write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    log(f"벤치 기준값: {g32.BENCH_REF.relative_to(ROOT)} — 판단 토크 게이트 {out['judge']['gate_gait_nm']}·"
        f"낮춘 {out['judge']['low_gait_nm']}·서기 {out['judge']['stand_nm']} N·m")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("search", "gate", "comx", "bench-ref"))
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--n", type=int, default=None)
    a = ap.parse_args()
    t0 = time.time()
    log = lambda s: print(f"[{time.time() - t0:7.1f}s] {s}", flush=True)
    if a.what == "search":
        g31.search(("R3",), jobs=a.jobs, log=log, out=BEST, stage="3.3")
    elif a.what == "gate":
        _use_best33()
        g32.gate(OPTIONS, jobs=a.jobs, n_random=a.n, log=log, out=OUT, traces_path=TRACES, statics_only=STATICS_ONLY)
    elif a.what == "comx":
        comx(jobs=a.jobs, n_random=a.n, log=log)
    else:
        bench_ref(log=log)


if __name__ == "__main__":
    main()
