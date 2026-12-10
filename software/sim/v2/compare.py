"""v2 본 학습: 실행 묶음끼리 견주는 표 — 잣대(evaluate) + 걸음(gait).

    python -m sim.v2.compare cad f1 r0 [--body D] [--seeds 1 2] [--json out.json]

꼬리표마다 씨앗들의 평균을 낸다(없는 씨앗은 뺀다). 꼬리표 ''(빈 글자)는 꼬리표 없는 실행(D_s1 …)이다. 이 모듈은 숫자만 읽는다(학습 환경이 필요 없다).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
RL = ROOT / "out" / "v2" / "rl"
PUSH = (0.3, 0.4, 0.5, 0.6)          # 표에 싣는 밀기 세기(m/s)


def runs(tag: str, body: str = "D", seeds=(1, 2), name: str = "eval") -> list:
    out = []
    for s in seeds:
        p = RL / (f"{body}_s{s}" + (f"_{tag}" if tag else "")) / f"{name}.json"
        if p.exists():
            out.append(json.loads(p.read_text(encoding="utf-8")))
    return out


def _mean(xs: list):
    xs = [x for x in xs if x is not None]
    return sum(xs) / len(xs) if xs else None


def summary(tag: str, body: str = "D", seeds=(1, 2)) -> dict:
    """잣대의 요약: 속도(명령 0.2 · 0.3 · 0.4), 밀림에 넘어진 비율(걷는 중 · 서 있을 때), 서보 토크 · 속도의 가장 센 1%(씨앗 가운데 큰 값)."""
    E = runs(tag, body, seeds)
    if not E:
        return {}
    by = lambda rows, key, val, field: _mean([next((r[field] for r in e[rows] if abs(r[key] - val) < 1e-9), None) for e in E])
    out = {"n": len(E), "speed": {c: by("speeds", "cmd", c, "speed") for c in (0.1, 0.2, 0.3, 0.4)}, "fell_walking": {c: by("speeds", "cmd", c, "fell") for c in (0.3, 0.4)},
           "push_walk": {v: by("push_walk", "v", v, "fell") for v in PUSH}, "push_stand": {v: by("push_stand", "v", v, "fell") for v in PUSH}}
    servo = [e["servo_at_0.3"] for e in E if "servo_at_0.3" in e]
    if servo:
        out["tau_p99"] = max(max(v["tau_p99"] for v in s.values()) for s in servo)
        out["tau_joint"] = max(((v["tau_p99"], j) for s in servo for j, v in s.items()))[1]
        out["w_p99"] = max(max(v["w_p99"] for v in s.values()) for s in servo)
        out["at_limit"] = max(max(v["at_limit"] for v in s.values()) for s in servo)
    return out


def gait(tag: str, body: str = "D", seeds=(1, 2), name: str = "gait") -> dict:
    """걸음의 요약(명령마다 씨앗 평균): 속도 · 걸음 수 · 디딤 · 발 높이 · 몸 흔들림 · 토크."""
    G = runs(tag, body, seeds, name)
    out = {}
    for label in (G[0]["commands"] if G else {}):
        rows = [g["commands"][label] for g in G if label in g["commands"] and g["commands"][label].get("vel")]
        if not rows:
            out[label] = {"fell": _mean([g["commands"][label]["fell"] for g in G if label in g["commands"]])}
            continue
        m = lambda f: _mean([f(r) for r in rows])
        out[label] = {"fell": _mean([g["commands"][label]["fell"] for g in G if label in g["commands"]]), "vx": m(lambda r: r["vel"]["vx"]), "vy": m(lambda r: r["vel"]["vy"]), "wz": m(lambda r: r["vel"]["wz"]),
                      "hz": m(lambda r: r["step"]["per_foot_hz"]), "stance": m(lambda r: r["step"]["stance"]), "double": m(lambda r: r["step"]["double"]), "lift_mm": m(lambda r: r["step"]["lift_mm"]),
                      "slip": m(lambda r: r["step"]["slip_mm_s"]), "pitch": m(lambda r: r["trunk"]["pitch_mean"]), "pitch_sway": m(lambda r: r["trunk"]["pitch_sway"]),
                      "roll_sway": m(lambda r: r["trunk"]["roll_sway"]), "bob": m(lambda r: r["trunk"]["bob_mm"]), "rate": m(lambda r: r["smooth"]["leg_action_rate"]),
                      "tau_p99": max(r["servo"]["tau_p99"] for r in rows), "tau_mean": m(lambda r: r["servo"]["tau_mean"]), "at_limit": max(r["servo"]["at_limit"] for r in rows)}
    return out


def pct(x) -> str:
    return "–" if x is None else f"{100 * x:.0f}%"


def table(tags: list, body: str = "D", seeds=(1, 2), labels: dict | None = None) -> str:
    """꼬리표들을 나란히 놓은 표(마크다운)."""
    S = {t: summary(t, body, seeds) for t in tags}
    S = {t: s for t, s in S.items() if s}
    name = lambda t: (labels or {}).get(t, t or "(꼬리표 없음)")
    rows = [("학습 횟수(씨앗)", lambda s: str(s["n"])),
            ("0.2 · 0.3 · 0.4 m/s 명령의 속도", lambda s: " · ".join("–" if s["speed"][c] is None else f"{s['speed'][c]:.2f}" for c in (0.2, 0.3, 0.4))),
            ("0.1 m/s 명령의 속도", lambda s: "–" if s["speed"][0.1] is None else f"{s['speed'][0.1]:.2f}"),
            ("걷는 중 0.3 · 0.4 · 0.5 · 0.6 m/s로 밀었을 때 넘어진 비율", lambda s: " · ".join(pct(s["push_walk"][v]) for v in PUSH)),
            ("서 있을 때 〃", lambda s: " · ".join(pct(s["push_stand"][v]) for v in PUSH)),
            ("걸을 때 서보 토크(상한 대비, 가장 센 1% 순간)", lambda s: f"{pct(s.get('tau_p99'))}({s.get('tau_joint', '')})"),
            ("상한에 닿은 시간", lambda s: "–" if s.get("at_limit") is None else f"{100 * s['at_limit']:.1f}%"),
            ("걸을 때 서보 속도(무부하 대비, 가장 빠른 1% 순간)", lambda s: pct(s.get("w_p99")))]
    out = ["| | " + " | ".join(name(t) for t in S) + " |", "| --- |" + " --- |" * len(S)]
    out += [f"| {label} | " + " | ".join(f(s) for s in S.values()) + " |" for label, f in rows]
    return "\n".join(out)


def gait_table(tags: list, commands: list, body: str = "D", seeds=(1, 2), labels: dict | None = None, name: str = "gait") -> str:
    G = {t: gait(t, body, seeds, name) for t in tags}
    G = {t: g for t, g in G.items() if g}
    nm = lambda t: (labels or {}).get(t, t or "(꼬리표 없음)")
    out = ["| 명령 | 묶음 | 속도(앞 · 옆 · 돌기) | 한 발 걸음 수(1초) | 디딤 · 두 발 디딤 | 발 높이(mm) | 몸 기울기(앞뒤 평균 ± 흔들림 · 좌우 흔들림, °) | 토크(가장 센 1%) | 넘어짐 |", "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for c in commands:
        for t, g in G.items():
            r = g.get(c)
            if not r:
                continue
            if "vx" not in r:
                out.append(f"| {c} | {nm(t)} | – | – | – | – | – | – | {pct(r['fell'])} |")
                continue
            out.append(f"| {c} | {nm(t)} | {r['vx']:+.2f} · {r['vy']:+.2f} · {r['wz']:+.2f} | {r['hz']:.2f} | {pct(r['stance'])} · {pct(r['double'])} | {r['lift_mm']:.0f} | "
                       f"{r['pitch']:+.1f} ± {r['pitch_sway']:.1f} · ±{r['roll_sway']:.1f} | {pct(r['tau_p99'])} | {pct(r['fell'])} |")
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tags", nargs="+")
    ap.add_argument("--body", default="D")
    ap.add_argument("--seeds", nargs="+", type=int, default=[1, 2])
    ap.add_argument("--gait", nargs="*", default=None, help="걸음 표에 실을 명령 이름들(없으면 잣대 표만)")
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    tags = ["" if t in ("-", "none") else t for t in a.tags]
    print(table(tags, a.body, tuple(a.seeds)))
    if a.gait is not None:
        print()
        print(gait_table(tags, a.gait or ["앞 0.3", "앞 0.1", "옆 0.15", "돌기 0.8", "서기"], a.body, tuple(a.seeds)))
    if a.json:
        Path(a.json).write_text(json.dumps({t: {"eval": summary(t, a.body, tuple(a.seeds)), "gait": gait(t, a.body, tuple(a.seeds))} for t in tags}, indent=1, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
