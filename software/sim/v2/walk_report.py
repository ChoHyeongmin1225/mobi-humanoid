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
    "r2": ("D", (1, 2), "r2", "실제 모양 · 굴림발(밑창 덧대기)"),
    "e3": ("D", (1,), "e3", "본 학습 조건의 시험 · 지금 발"),
    "er0": ("D", (1,), "er0", "본 학습 조건의 시험 · 굴림발"),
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
    block("발 모양", ["cad", "f2", "f1", "r0", "r2"])
    block("본 학습 조건의 시험(씨앗 1, 2,500번 · IMU 오차와 발 마찰 조건을 넣기 전)", ["e3", "er0"])
    block("본 학습", ["e"])
    for title, keys in (("걸음 — 발 모양", ["cad", "f2", "f1", "r0", "r2"]), ("걸음 — 본 학습 조건의 시험", ["e3", "er0"]), ("걸음 — 본 학습", ["e"])):
        have = [k for k in keys if k in S]
        if have:
            L.extend([f"### {title}", "", compare.gait_table([S[k]["tag"] for k in have], GAIT_COMMANDS, S[have[0]]["body"], SETS[have[0]][1], {S[k]["tag"]: S[k]["label"] for k in have}), ""])
    return "\n".join(L)


def criteria(run: str) -> dict:
    """통과 기준(스스로 정한 것 189의 (나)) — 실행 하나의 평가 · 걸음 결과로 ①~④를 본다. ⑤(CPU 물리)는 내보낸 뒤 `cpu_checks`."""
    e = json.loads((RL / run / "eval.json").read_text(encoding="utf-8"))
    g = json.loads((RL / run / "gait.json").read_text(encoding="utf-8"))["commands"]
    sp = {r["cmd"]: r["speed"] for r in e["speeds"]}
    pw = {r["v"]: r["fell"] for r in e["push_walk"]}
    ps = {r["v"]: r["fell"] for r in e["push_stand"]}
    sv = e["servo_at_0.3"]
    tau, lim = max(v["tau_p99"] for v in sv.values()), max(v["at_limit"] for v in sv.values())
    ges = {k: v["fell"] for k, v in g.items() if "몸짓" in k}
    c = {"1 속도": sp[0.2] >= 0.16 and sp[0.3] >= 0.24 and sp[0.1] >= 0.05, "2 밀림 0.3": pw[0.3] < 0.02 and ps[0.3] < 0.02,
         "3 몸짓": bool(ges) and max(ges.values()) == 0.0, "4 서보": tau < 0.8 and lim < 0.005}
    return {"run": run, "pass": c, "all": all(c.values()), "speed": sp, "push_walk": pw, "push_stand": ps, "tau_p99": tau, "at_limit": lim, "gesture_fell": ges,
            "score": pw[0.4] + pw[0.5] + ps[0.4] + ps[0.5]}


def cpu_checks(folder) -> dict:
    """통과 기준 ⑤: 내보낸 정책을 CPU 물리에서 — 걷는지, 학습 범위의 나쁜 끝과 IMU 2° 오차에서 0.3 m/s 밀림에 얼마나 넘어지는지(조건마다 32번)."""
    import numpy as np

    from sim.v2.cpu_walk import walk
    out = {"walk": {}, "push": {}}
    for label, cmd in (("서기", (0.0, 0.0, 0.0)), ("앞 0.2", (0.2, 0.0, 0.0)), ("앞 0.3", (0.3, 0.0, 0.0)), ("뒤 0.2", (-0.2, 0.0, 0.0)), ("옆 0.15", (0.0, 0.15, 0.0)), ("돌기 0.8", (0.0, 0.0, 0.8))):
        r = walk(folder, cmd, seconds=10.0)
        out["walk"][label] = {k: r[k] for k in ("fell", "vx", "vy", "wz", "tilt_max_deg", "tau_p99")}
    hard = {"가운데 값": {}, "나쁜 끝(지연 35 ms · 마찰 1.2배 · 6.4 V)": {"lag": 7, "load": 1.2, "volts": 6.4}, "IMU 앞뒤 +2° · 좌우 +2°": {"imu_tilt_deg": (2.0, 2.0)},
            "IMU 앞뒤 −2° · 좌우 −2°": {"imu_tilt_deg": (-2.0, -2.0)}, "나쁜 끝 + IMU 2°": {"lag": 7, "load": 1.2, "volts": 6.4, "imu_tilt_deg": (2.0, 2.0)}}
    for label, kw in hard.items():
        fell = []
        for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            for ph in range(8):
                fell.append(walk(folder, (0.2, 0.0, 0.0), seconds=8.0, push=(0.3 * d[0], 0.3 * d[1]), push_t=4.0 + 0.09 * ph, seed=1 + ph, **kw)["fell"])
        out["push"][label] = float(np.mean(fell))
    out["pass"] = (not any(v["fell"] for v in out["walk"].values())) and max(out["push"].values()) < 0.05
    out["no_imu"] = {}                                          # IMU가 없는 것처럼(각속도 0 · 중력 방향 고정) — 서기와 걷기
    for label, cmd in (("서기", (0.0, 0.0, 0.0)), ("앞 0.2", (0.2, 0.0, 0.0)), ("돌기 0.8", (0.0, 0.0, 0.8))):
        r = walk(folder, cmd, seconds=10.0, imu=False)
        out["no_imu"][label] = {"fell": r["fell"], "seconds": r["seconds"], "tilt_max_deg": r["tilt_max_deg"]}
    return out


POLICY = ROOT / "software" / "sim" / "v2" / "policy"


def main():
    S = collect()
    DOC.mkdir(parents=True, exist_ok=True)
    # 본 학습: 씨앗마다의 통과 기준, 고른 정책, 내보낸 정책의 CPU 확인
    main_runs = [f"D_s{k}_e" for k in SETS["e"][1] if (RL / f"D_s{k}_e" / "eval.json").exists() and (RL / f"D_s{k}_e" / "gait.json").exists()]
    if main_runs:
        C = [criteria(r) for r in main_runs]
        ok = [c for c in C if c["all"]] or C
        S["main"] = {"runs": C, "picked": min(ok, key=lambda c: c["score"])["run"]}
    if (POLICY / "policy.json").exists():
        spec = json.loads((POLICY / "policy.json").read_text(encoding="utf-8"))
        S["policy"] = {"run": spec["run"], "ckpt": spec["ckpt"], "check": spec["check"], "cpu": cpu_checks(POLICY)}
    for name in ("sensitivity", "cpu_pushes", "cpu_pushes_pilot"):
        if (DOC / f"{name}.json").exists():
            S[name] = json.loads((DOC / f"{name}.json").read_text(encoding="utf-8"))
    (DOC / "summary.json").write_text(json.dumps(S, indent=1, ensure_ascii=False), encoding="utf-8")
    print(tables(S))
    if "main" in S:
        print("### 본 학습 — 통과 기준\n")
        for c in S["main"]["runs"]:
            print(f"- {c['run']}: {'통과' if c['all'] else '미달'} {c['pass']} | 0.4 · 0.5 m/s 밀림(걷는 중 · 서서) {100 * c['push_walk'][0.4]:.0f} · {100 * c['push_walk'][0.5]:.0f} · {100 * c['push_stand'][0.4]:.0f} · {100 * c['push_stand'][0.5]:.0f}% | 토크 {100 * c['tau_p99']:.0f}%")
        print(f"- 고른 것: {S['main']['picked']}")
    if "policy" in S:
        k = S["policy"]["cpu"]
        print("\n### 내보낸 정책 — CPU 확인\n")
        print("- 걷기:", {a: (round(b["vx"], 2), round(b["vy"], 2), round(b["wz"], 2), b["fell"]) for a, b in k["walk"].items()})
        print("- 0.3 m/s 밀림에 넘어진 비율:", {a: f"{100 * b:.0f}%" for a, b in k["push"].items()}, "→", "통과" if k["pass"] else "미달")
        print("- IMU 없이:", k["no_imu"])
    print(f"→ {DOC / 'summary.json'} (묶음 {', '.join(S)})")


if __name__ == "__main__":
    main()
