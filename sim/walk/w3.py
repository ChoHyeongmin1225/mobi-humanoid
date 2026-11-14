"""보행 연구 W3 공동 설계(문서 H4): 서보 3조합 × 발 3종 × 발 간격 2를 조건 B5로 학습한 정책으로 견준다.

    python -m sim.walk.w3 squat      # 서보 구성마다 서기·쪼그려 앉기 토크(무릎을 W150으로 바꿔도 되는가) → out/reports/walk_w3_squat.json
    python -m sim.walk.w3 table      # 평가 결과(docs/reports/walk_w2/summary.json과 같은 틀)에서 조합 표 → docs/reports/walk_w3/summary.json

학습은 `.venv-rl/bin/python -m sim.walk.rl.batch w3 --seeds 1 2`, 평가는 sim.walk.w2의 명령을 `--match` 없이(모든 정책) 또는 조합 이름으로 돌린다.
서보 구성: R3(지금) · W1(고관절 피치 → XC430-W150) · W2(+ 무릎 → XC430-W150). 발: flat · rocker · toe(앞꿈치만 굴림), 뒤에 66이 붙으면 발 간격 66 mm.
"""
from __future__ import annotations

import argparse
import json

from cad import ROOT
from sim import walk

REP = ROOT / "out" / "reports"
OPTIONS = ("R3", "W1", "W2")
FEET = ("flat", "rocker", "toe", "flat66", "rocker66", "toe66")


def squat(options=OPTIONS) -> dict:
    """서기·쪼그려 앉기(params poses.squat)의 관절 토크: 순간 최대 ÷ 한도, 1분 창 RMS ÷ 한도 — 단계 3의 짧은 동작 판정(gate32)과 같은 계산.
    서보 구성 W1·W2는 params/walk.yaml의 것이라 walk.robot_params()로 읽은 P를 넘긴다."""
    from sim.stage3 import gate32 as g32
    P = walk.robot_params()
    V = float(P.actuation.judge_voltage)
    W = float(P.stage3.motions32.short_window_s)
    out = {}
    for o in options:
        res = {n: g32._static_body(P, o, n, V, None, None)[-1] for n in ("stand", "squat")}
        sq, st = res["squat"], res["stand"]
        if sq["ok"]:
            g32.short_judge(sq, st if st["ok"] else None, W)
        rows = {}
        for j, v in sq["joints"].items():
            if j.startswith("l_") and any(k in j for k in ("hip", "knee", "ankle")):
                rows[j[2:]] = {"peak_ratio": round(v["peak"] / v["peak_lim"], 3), "rms60_ratio": round(v.get("rms60", v["rms"]) / v["rms_lim"], 3), "pass": bool(v["pass"])}
        out[o] = {"ok": bool(sq["ok"]), "worst": sq.get("worst"), "joints": rows, "pass": bool(sq["ok"] and all(v["pass"] for v in sq["joints"].values()))}
        print(o, "통과" if out[o]["pass"] else "미달", {j: (r["peak_ratio"], r["rms60_ratio"]) for j, r in rows.items() if j in ("knee", "hip_pitch", "ankle_pitch")}, flush=True)
    (REP / "walk_w3_squat.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("squat",))
    a = ap.parse_args()
    if a.cmd == "squat":
        squat()


if __name__ == "__main__":
    main()
