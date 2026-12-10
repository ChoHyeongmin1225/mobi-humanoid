"""v2 본 학습(단계 E) 보고서의 표와 숫자: out/v2/rl의 평가 결과 → docs/reports/v2_walk/summary.json + 표(마크다운 조각).

    python -m sim.v2.walk_report            # 요약 파일을 쓰고 표를 찍는다(보고서 본문 docs/reports/v2_walk.md는 이 숫자를 옮겨 손으로 쓴다)

학습 결과(out/)는 저장소에 넣지 않는다 — 보고서에 쓴 숫자는 summary.json에 남긴다. 테스트는 그 파일과 보고서 본문이 맞는지만 본다.
"""
from __future__ import annotations

import json
from pathlib import Path

from sim.v2 import compare

ROOT = Path(__file__).resolve().parents[3]
DOC = ROOT / "docs" / "reports" / "v2_walk"
RL = ROOT / "out" / "v2" / "rl"

# 묶음: 꼬리표 → (몸, 씨앗들, 이름)
SETS = {
    "box": ("D", (1, 2), "style3", "상자 모양으로 학습(예전, 1,303 g)"),
    "cad": ("D", (1, 2), "cad", "실제 모양 · 지금 발"),
    "f1": ("D", (1, 2), "f1", "실제 모양 · 네모 평발"),
    "r0": ("D", (1, 2), "r0", "실제 모양 · 굴림발"),
    "f2": ("D", (1, 2), "f2", "실제 모양 · 둥근 네모 평발"),
    "r1": ("D", (1, 2), "r1", "실제 모양 · 굴림발(네모 윤곽)"),
    "ref_box": ("ref", (1, 2), "", "잣대(상자 모양, 예전)"),
    "ref": ("ref", (1, 2), "cad", "잣대(그쪽 충돌 모양)"),
    "e": ("D", (1, 2, 3), "e", "본 학습 조건"),
}
GAIT_COMMANDS = ["앞 0.3", "앞 0.2", "앞 0.1", "뒤 0.2", "옆 0.15", "돌기 0.8", "서기", "서기 + 몸짓", "앞 0.2 + 몸짓", "돌기 0.8 + 몸짓"]


def collect() -> dict:
    out = {}
    for key, (body, seeds, tag, label) in SETS.items():
        s = compare.summary(tag, body, seeds)
        if not s:
            continue
        out[key] = {"label": label, "body": body, "tag": tag, "eval": s, "gait": compare.gait(tag, body, seeds)}
    # 상자로 배운 정책을 실제 모양에서 다시 평가한 것(씨앗 1)
    p = RL / "D_s1_style3"
    if (p / "eval_cad.json").exists():
        a, b = json.loads((p / "eval.json").read_text(encoding="utf-8")), json.loads((p / "eval_cad.json").read_text(encoding="utf-8"))
        row = lambda e: {"push_walk": {str(r["v"]): r["fell"] for r in e["push_walk"]}, "push_stand": {str(r["v"]): r["fell"] for r in e["push_stand"]},
                         "speed": {str(r["cmd"]): r["speed"] for r in e["speeds"]}}
        out["mismatch"] = {"trained_and_run_on_boxes": row(a), "same_policy_on_real_shapes": row(b)}
    # 지금 발로 배운 정책(씨앗 1)을 다른 조건에서 돌린 것: 딱딱한 네모 발(eval_on_f1) · 본 학습의 서보 물리(eval_physics_e)
    p = RL / "D_s1_cad"
    cross = {}
    for name in ("eval", "eval_on_f1", "eval_physics_e"):
        if (p / f"{name}.json").exists():
            e = json.loads((p / f"{name}.json").read_text(encoding="utf-8"))
            cross[name] = {"speed": {str(r["cmd"]): r["speed"] for r in e["speeds"]}, "push_walk": {str(r["v"]): r["fell"] for r in e["push_walk"]},
                           "push_stand": {str(r["v"]): r["fell"] for r in e["push_stand"]}, "limit": e["servo_values"]["limit"],
                           "tau_p99": {j: v["tau_p99"] for j, v in e["servo_at_0.3"].items()}, "at_limit": max(v["at_limit"] for v in e["servo_at_0.3"].values())}
    if cross:
        out["cross"] = cross
    return out


def tables(S: dict) -> str:
    L = []

    def block(title: str, keys: list):
        have = [k for k in keys if k in S]
        if not have:
            return
        tags = [S[k]["tag"] for k in have]
        body = S[have[0]]["body"]
        if len({S[k]["body"] for k in have}) > 1:               # 몸이 섞이면 묶음마다 따로 뽑아 옆으로 잇는다
            cols = [compare.table([S[k]["tag"]], S[k]["body"], SETS[k][1], {S[k]["tag"]: S[k]["label"]}).splitlines() for k in have]
            merged = [cols[0][i] + "".join(" " + c[i].split("|", 2)[2].strip() for c in cols[1:]) for i in range(len(cols[0]))]
            L.extend([f"### {title}", "", *merged, ""])
            return
        L.extend([f"### {title}", "", compare.table(tags, body, SETS[have[0]][1], {S[k]["tag"]: S[k]["label"] for k in have}), ""])

    block("실제 모양 — 다시 학습", ["cad", "box", "ref", "ref_box"])
    block("발 모양", ["cad", "f2", "f1", "r0", "r1"])
    block("본 학습 조건", ["e", "cad"])
    for title, keys in (("걸음 — 발 모양", ["cad", "f2", "f1", "r0", "r1"]), ("걸음 — 본 학습 조건", ["e"])):
        have = [k for k in keys if k in S]
        if have:
            L.extend([f"### {title}", "", compare.gait_table([S[k]["tag"] for k in have], GAIT_COMMANDS, S[have[0]]["body"], SETS[have[0]][1], {S[k]["tag"]: S[k]["label"] for k in have}), ""])
    return "\n".join(L)


def main():
    S = collect()
    DOC.mkdir(parents=True, exist_ok=True)
    (DOC / "summary.json").write_text(json.dumps(S, indent=1, ensure_ascii=False), encoding="utf-8")
    print(tables(S))
    print(f"→ {DOC / 'summary.json'} (묶음 {', '.join(S)})")


if __name__ == "__main__":
    main()
