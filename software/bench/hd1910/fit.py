"""측정 JSON들 → stage_e.yaml에 넣을 서보 블록(같은 열쇠) + 값마다 판정(학습 범위 안 / 밖).

    python -m bench.hd1910.fit                       # 결과 폴더에서 시험마다 가장 새 JSON
    python -m bench.hd1910.fit --dir <결과 폴더>
    python -m bench.hd1910.fit --dry-run             # 가짜로 measure all을 돌린 뒤 맞춘다(참값과 견준 표도)

stage_e.yaml을 고치지는 않는다 — 제안(`fit_proposal_*.yaml`)과 판정 표만 쓴다. 고칠지는 사람이 정한다.

| 판정 | 뜻 | 할 일 |
| --- | --- | --- |
| 안 | 학습 때 흔든 범위 안 | 정책 그대로 |
| 밖 — 펌웨어 P를 …로 | 위치 제어 세기만 다르다 | servos.yaml groups의 kp를 바꾼다(다시 학습 없이) |
| 밖 — 다시 학습 | 정책이 겪지 못한 서보 | 제안 블록을 stage_e.yaml에 넣고 본 학습을 다시(docs/reports/v2_walk.md 11절) |
| 잼 없음 | 그 시험을 안 했다 | measure의 그 시험 |
"""
from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import yaml

from bench.hd1910 import analysis as an
from bench.hd1910.common import latest, results_dir, table
from bench.hd1910.measure import TESTS


def load_all(folder: Path | None = None) -> dict:
    return {t: latest(t, folder) for t in TESTS}


def truth_table(X: dict, truth) -> list:
    """드라이런: 가짜 서보의 참값과 맞춘 값."""
    kt_R = X["kt_R"]
    st = X.get("step") or {}
    fr = X["fr"]
    rows = [["kt/R(N·m/V)", truth.kt / truth.R, kt_R],
            ["ke", truth.ke, X["ke"]],
            ["armature", truth.armature, st.get("J")],
            ["P 1 → N·m/rad(7.4 V)", truth.kp_per_p, None if not st.get("kp", {}).get(5) else st["kp"][5] * truth.v_ref / st["volts"] / 5],
            ["P 1 → N·m/rad(P 16에서)", truth.kp_per_p, None if not st.get("kp", {}).get(16) else st["kp"][16] * truth.v_ref / st["volts"] / 16],
            ["base", truth.base, fr["base"]],
            ["stribeck", truth.stribeck, fr["stribeck"]],
            ["부하 비례(멈춤, 배율 포함)", truth.load_scale * (truth.load + truth.load_stribeck), fr["c0"] + fr["cs"]],
            ["서보 지연(ms)", truth.lag_ms, (X.get("latency") or {}).get("lag_ms")],
            ["열저항(K/W)", truth.therm_r, (X.get("heat") or {}).get("R_th")],
            ["열 시간 상수(s)", truth.therm_tau, (X.get("heat") or {}).get("tau_s")]]
    for r in rows:
        r.append(None if r[2] is None else (r[2] - r[1]) / r[1] * 100)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--dir", default=None, help="결과 폴더(기본 software/bench/results/hd1910 또는 BENCH_RESULTS)")
    ap.add_argument("--dry-run", action="store_true", help="가짜로 measure all을 먼저 돌린다")
    ap.add_argument("--dry-truth", default="", help="가짜 서보의 참값(fake.Truth)")
    a = ap.parse_args(argv)
    folder = Path(a.dir) if a.dir else None
    if a.dry_run:
        from bench.hd1910 import measure
        extra = ["--dry-truth", a.dry_truth] if a.dry_truth else []
        if folder:
            os.environ["BENCH_RESULTS"] = str(folder)
        measure.main(["all", "--dry-run", *extra])
    R = load_all(folder)
    have = [t for t, v in R.items() if v]
    if not have:
        raise SystemExit("결과가 없다 — 먼저 python -m bench.hd1910.measure …")
    dry = [t for t in have if R[t].get("dry_run")]
    X = an.analyse(R)
    print(f"\n쓴 결과: {', '.join(have)}" + (f"  (가짜: {', '.join(dry)} — 실물 값이 아니다)" if dry else ""))
    for k, v in X["src"].items():
        print(f"  {k}: {v}")
    V = an.verdicts(X)
    print()
    print(table(V, ["값", "가정(stage_e.yaml)", "잰 값", "학습 범위", "판정"]))
    P = an.proposal(X)
    print("\nstage_e.yaml에 넣을 블록(제안 — 고치지 않았다):\n")
    text = yaml.safe_dump({k: v for k, v in P.items() if k in ("servos", "servo_model", "control")}, allow_unicode=True, sort_keys=False)
    print(text)
    for k, v in P.get("note", {}).items():
        print(f"  # {k}: {v}")
    if P.get("firmware"):
        f = P["firmware"]
        print(f"\n펌웨어(servos.yaml groups): P 1 = {f['kp_per_p']} N·m/rad — 학습한 세기를 내려면 다리 P {f['leg_p_for_trained_stiffness']} · 팔과 목 P {f['arm_neck_p_for_trained_stiffness']}")
    out = {"verdicts": V, "proposal": P, "used": have, "dry": dry}
    truth = None
    if dry:
        from bench.hd1910.fake import Truth
        truth = Truth.parse(R[dry[0]].get("dry_truth", ""))
        T = truth_table(X, truth)
        print("\n가짜 서보의 참값과 견줌:\n")
        print(table(T, ["값", "참값", "맞춘 값", "차(%)"]))
        out["truth"] = T
    stamp = time.strftime("%Y%m%d_%H%M%S")
    d = folder or results_dir()
    (d / f"fit_proposal_{stamp}.yaml").write_text("# python -m bench.hd1910.fit — 제안(실물 확인 전이면 쓰지 않는다)\n" + text, encoding="utf-8")
    (d / f"fit_{stamp}.json").write_text(json.dumps(out, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    print(f"\n결과: {d / f'fit_{stamp}.json'}")
    out["X"] = X
    return out


if __name__ == "__main__":
    main()
