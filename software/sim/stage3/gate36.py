"""단계 3.6 질량 게이트(SPEC v1.11 11장 3.6): 실제 질량(덮개 없음·외장 자리값 0, 머리 뒤 덮개 뺌, 몸통 깊이 +2)으로
R3·R0·R4·C2 게이트와 짧은 동작(R1·R2는 짧은 동작만), 관절별 무작위 90% 비, R4(R3 + 발목 롤 XC430-W240)가 발목 롤에 주는 차이,
벤치 판단 토크(bench/sim_ref.json). 1호기 설정은 3.4 그대로(10.2 V, 서기 무릎 20°, 앞뒤 추정 켬·목표 0 mm, 옆 쏠림 적분 ki_y 0.3,
XM430 전류 제한, 회전·한 발 서기 중 추정 유지).

    python -m sim.stage3.gate36 gate       # 약 20분 → out/reports/stage36_gate.json, stage36_traces.npz
    python -m sim.stage3.gate36 joints     # 약 12분 → out/reports/stage36_joints.json (R3·R0·R4·C2 × 보행 0.10·회전·서기·한 발·쪼그려 앉기)
    python -m sim.stage3.gate36 bench-ref  # → bench/sim_ref.json (R0 무릎 판단 토크, 3.4와 같은 방법)
    python -m sim.stage3.gate36 tables     # → out/reports/stage36_tables.md (보고서 표)
"""
from __future__ import annotations

import argparse
import json
import time
from concurrent.futures import ProcessPoolExecutor

from cad import ROOT
from cad.params import load
from sim.stage3 import gate32 as g32
from sim.stage3 import gate33 as g33
from sim.stage3 import gate34 as g34
from sim.stage3.gate import _clean, random_cases

OUT_G = ROOT / "out" / "reports" / "stage36_gate.json"
TRACES_G = ROOT / "out" / "reports" / "stage36_traces.npz"
OUT_J = ROOT / "out" / "reports" / "stage36_joints.json"
TABLES = ROOT / "out" / "reports" / "stage36_tables.md"
OPTIONS = ("R3", "R0", "R4", "C2", "R1", "R2")
STATICS_ONLY = ("R1", "R2")
JOINT_OPTIONS = ("R3", "R0", "R4", "C2")
JOINT_WALKS = ("fwd_10", "turn_12")
JOINT_STATICS = ("stand", "single_r", "squat")


def gate(jobs=8, n_random=None, log=print):
    g33._use_best33()
    return g32.gate(OPTIONS, jobs=jobs, n_random=n_random, log=log, out=OUT_G, traces_path=TRACES_G, statics_only=STATICS_ONLY)


def joints(jobs=8, n_random=None, log=print):
    """관절별 무작위 중앙·90%(RMS 비·순간 비) — 3.4 C와 같은 방법, 옆 쏠림 적분은 params(켬)만."""
    P = load()
    n = P.stage3.random.n if n_random is None else n_random
    cases = random_cases(P, n, P.stage3.random.seed)
    g33._use_best33()
    t = float(P.stage3.com_x_est.target_mm)
    wjobs, sjobs = [], []
    for o in JOINT_OPTIONS:
        gp_all = g32.gaits_for(P, o)[0]
        for scen in JOINT_WALKS:
            gp = gp_all[scen]["gp"]
            lab = f"{o}/{scen}"
            wjobs.append((t, lab, o, scen, gp, -1, None, {}))
            wjobs += [(t, lab, o, scen, gp, i, c, {}) for i, c in enumerate(cases)]
        for name in JOINT_STATICS:
            sjobs.append((t, o, o, name, -1, None, {}))
            sjobs += [(t, o, o, name, i, c, {}) for i, c in enumerate(cases)]
    res = {}
    t0 = time.time()
    with ProcessPoolExecutor(jobs, initializer=g34._init_worker) as ex:
        for _, lab, scen, idx, r in ex.map(g34._walk, wjobs, chunksize=2):
            res.setdefault(lab, {})[idx] = r
        log(f"[{time.time() - t0:6.0f}s] 보행 끝")
        for _, lab, name, idx, r in ex.map(g34._static, sjobs, chunksize=2):
            res.setdefault(f"{lab}/{name}", {})[idx] = r
    log(f"[{time.time() - t0:6.0f}s] {len(wjobs) + len(sjobs)}개")
    W = float(P.stage3.motions32.short_window_s)
    out = {"target_mm": t, "ki_y": float(P.stage3.gait.bias.ki_y), "n_random": n, "rows": {}}
    for o in JOINT_OPTIONS:
        st = res[f"{o}/stand"]
        for name in ("single_r", "squat"):
            d = res[f"{o}/{name}"]
            for i in [-1] + list(range(n)):
                if d[i]["ok"]:
                    g32.short_judge(d[i], st[i] if st[i]["ok"] else None, W)
    for lab, d in res.items():
        short = lab.endswith(("single_r", "squat"))
        rows = [d[i] for i in range(n)]
        out["rows"][lab] = {**g34.summarize_set(d.get(-1), rows, short), "worst_driver": g34.worst_driver(rows, short)}
    OUT_J.write_text(json.dumps(_clean(out), ensure_ascii=False, indent=1), encoding="utf-8")
    log(f"끝: {OUT_J.relative_to(ROOT)}")
    return out


def bench_ref(log=print):
    label = ("python -m sim.stage3.gate36 bench-ref. 단계 3.6 R0 시뮬(10.2 V, 서기 무릎 20°, 정지턱, 덮개 없음 — 외장 자리값 0, "
             "머리 뒤 덮개 뺌, ")
    return g34.bench_ref(log, gate_path=OUT_G, traces_path=TRACES_G, label=label)


# ---------------------------------------------------------------- 보고서 표
def _f(v, d=3):
    return "–" if v is None else f"{v:.{d}f}"


def tables(log=print):
    P = load()
    G = json.loads(OUT_G.read_text(encoding="utf-8"))
    J = json.loads(OUT_J.read_text(encoding="utf-8")) if OUT_J.exists() else None
    L = ["# 단계 3.6 게이트 표(자동 생성 — python -m sim.stage3.gate36 tables)\n"]
    cont = list(G["motions"]["continuous"])
    short = list(G["motions"]["short"])
    L.append("## 1. 게이트(10.2 V, 이름값) — 최악 비(순간 ÷ 순간 한도, RMS ÷ 연속 한도 중 큰 것)와 그 관절\n")
    L.append("| 안 | " + " | ".join(cont + short) + " |")
    L.append("| --- |" + " --- |" * (len(cont) + len(short)))
    for o in OPTIONS:
        O = G["options"][o]
        cells = []
        for name in cont + short:
            r = O["walk"].get(name) or O["static"].get(name)
            if not r:
                cells.append("–")
                continue
            if not r.get("ok"):
                cells.append("넘어짐")
                continue
            js = r["joints"]
            key = "rms60" if name in short else "rms"
            j = max(js, key=lambda k: max(js[k]["peak"] / js[k]["peak_lim"], js[k].get(key, js[k]["rms"]) / js[k]["rms_lim"]))
            v = max(js[j]["peak"] / js[j]["peak_lim"], js[j].get(key, js[j]["rms"]) / js[j]["rms_lim"])
            cells.append(f"{v:.2f} {j}{' ✗' if v >= 1 else ''}")
        L.append(f"| {o} | " + " | ".join(cells) + " |")
    L.append("")
    L.append("## 2. 무작위 64벌 버틴 수\n")
    L.append("| 안 | " + " | ".join(sorted({k for o in OPTIONS for k in G['options'][o]['random']})) + " |")
    keys = sorted({k for o in OPTIONS for k in G['options'][o]['random']})
    L.append("| --- |" + " --- |" * len(keys))
    for o in OPTIONS:
        rr = G["options"][o]["random"]
        L.append(f"| {o} | " + " | ".join(f"{sum(1 for r in rr[k] if r.get('ok'))}/{len(rr[k])}" if k in rr else "–" for k in keys) + " |")
    L.append("")
    if J:
        L.append("## 3. 관절별 무작위 90% 비(RMS · 순간) — 1을 넘는 것(다음 병목)\n")
        L.append("| 안/동작 | 버팀 | 90% 비 > 1 |")
        L.append("| --- | --- | --- |")
        for lab, row in J["rows"].items():
            over = [f"{j} {_f(v['rms_p90'], 2)}·{_f(v['peak_p90'], 2)}" for j, v in row["joints"].items()
                    if (v["rms_p90"] or 0) > 1 or (v["peak_p90"] or 0) > 1]
            L.append(f"| {lab} | {row['survive']}/{row['n']} | {', '.join(over) or '없음'} |")
        L.append("")
        L.append("## 4. 발목 롤 R3 ↔ R4(90% 비, RMS · 순간)\n")
        L.append("| 동작 | R3 | R4 |")
        L.append("| --- | --- | --- |")
        for scen in JOINT_WALKS + JOINT_STATICS:
            cells = []
            for o in ("R3", "R4"):
                row = J["rows"].get(f"{o}/{scen}")
                if not row:
                    cells.append("–")
                    continue
                vals = [row["joints"][j] for j in row["joints"] if j.endswith("ankle_roll")]
                cells.append(f"{max(_f(v['rms_p90'], 2) for v in vals)} · {max(_f(v['peak_p90'], 2) for v in vals)}")
            L.append(f"| {scen} | " + " | ".join(cells) + " |")
    TABLES.write_text("\n".join(L) + "\n", encoding="utf-8")
    log(f"표: {TABLES.relative_to(ROOT)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=("gate", "joints", "bench-ref", "tables"))
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--n", type=int, default=None)
    a = ap.parse_args()
    if a.what == "gate":
        gate(a.jobs, a.n)
    elif a.what == "joints":
        joints(a.jobs, a.n)
    elif a.what == "bench-ref":
        bench_ref()
    else:
        tables()


if __name__ == "__main__":
    main()
