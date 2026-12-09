"""v2 크기 정하기 결과 모으기: out/v2/rl/*/eval.json → 표(마크다운)와 그림.

    python -m sim.v2.report [--tag pilot2] [--out docs/reports/v2_sizing]

표는 화면에 찍고 <out>/tables.md에도 쓴다. 그림은 <out>/push.png(밀림 세기마다 넘어진 비율)와 <out>/speed.png(명령 속도와 실제 속도).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

from sim.v2 import skeleton as sk  # noqa: E402

_KR = [f.name for f in font_manager.fontManager.ttflist if "CJK KR" in f.name or "Nanum" in f.name]
if _KR:
    plt.rcParams["font.family"] = sorted(_KR, key=lambda n: ("Sans" not in n, n))[0]
plt.rcParams["axes.unicode_minus"] = False
COLORS = {"ref": "#555555", "S": "#1f77b4", "M": "#2ca02c", "L": "#d62728", "S0": "#9467bd"}


def collect(tag: str | None = None) -> list:
    rows = []
    for run in sorted((sk.OUT / "rl").glob("*")):
        ev, meta = run / "eval.json", run / "run.json"
        if not ev.exists() or not meta.exists():
            continue
        m = json.loads(meta.read_text(encoding="utf-8"))
        parts = run.name.split("_")
        rtag = "_".join(parts[2:]) if len(parts) > 2 else None
        if rtag != tag:
            continue
        rows.append({"run": run.name, "body": m["body"], "seed": m["seed"], "iters": m["iters"], "summary": m["summary"], "eval": json.loads(ev.read_text(encoding="utf-8"))})
    return rows


def _mean(xs):
    xs = [x for x in xs if x is not None]
    return sum(xs) / len(xs) if xs else None


def by_body(rows: list) -> dict:
    out: dict = {}
    for r in rows:
        out.setdefault(r["body"], []).append(r)
    return out


def tables(rows: list, Y: dict) -> str:
    B = by_body(rows)
    order = [b for b in ("ref", "S", "M", "L", "S0") if b in B] + [b for b in B if b not in ("ref", "S", "M", "L", "S0")]
    L = ["### 몸", "", "| 몸 | 서보 | 질량 g | 키 mm | 다리 mm | 무게중심 mm | 무게중심 ÷ 다리 | 한 발 서기 부담(고관절 롤 · 무릎 30°) |", "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for b in order:
        s = B[b][0]["summary"]
        o = s["one_leg_knee30"]
        L.append(f"| {b} | {s['servo']} | {s['mass_g']:.0f} | {s['height_mm']:.0f} | {s['leg_mm']:.0f} | {s['com_h_mm']:.0f} | {s['com_h_mm'] / s['leg_mm']:.2f} | "
                 f"{100 * o['hip_roll']['use']:.0f}% · {100 * o['knee']['use']:.0f}% |")
    speeds = Y["evaluate"]["speeds"]
    L += ["", "### 속도 — 앞으로 가라는 명령과 실제 속도(m/s), 괄호는 넘어진 비율", "", "| 몸 | 씨앗 수 | " + " | ".join(f"명령 {v:.1f}" for v in speeds) + " |", "| --- | --- |" + " --- |" * len(speeds)]
    for b in order:
        cells = []
        for i, _ in enumerate(speeds):
            sp = _mean([r["eval"]["speeds"][i]["speed"] for r in B[b]])
            fl = _mean([r["eval"]["speeds"][i]["fell"] for r in B[b]])
            cells.append("—" if sp is None else f"{sp:.2f} ({100 * fl:.0f}%)")
        L.append(f"| {b} | {len(B[b])} | " + " | ".join(cells) + " |")
    pv = Y["evaluate"]["push_v"]
    for key, title in (("push_walk", "밀림 — 0.2 m/s로 걷는 중에 한 번 밀었을 때 넘어진 비율"), ("push_stand", "밀림 — 서 있을 때 한 번 밀었을 때 넘어진 비율")):
        L += ["", f"### {title}", "", "| 몸 | " + " | ".join(f"{v:.1f} m/s" for v in pv) + " |", "| --- |" + " --- |" * len(pv)]
        for b in order:
            cells = []
            for i, _ in enumerate(pv):
                f = _mean([r["eval"][key][i]["fell"] for r in B[b]])
                cells.append("—" if f is None else f"{100 * f:.0f}%")
            L.append(f"| {b} | " + " | ".join(cells) + " |")
    L += ["", "### 서보 — 0.3 m/s로 걸을 때 다리 관절(상한 대비 토크의 평균 · 99번째 백분위 · 상한에 닿은 시간, 무부하 속도 대비 속도의 99번째 백분위)", "",
          "| 몸 | 고관절 요 | 고관절 롤 | 고관절 피치 | 무릎 | 발목 피치 | 발목 롤 |", "| --- | --- | --- | --- | --- | --- | --- |"]
    for b in order:
        cells = []
        for j in sk.LEG:
            vals = [r["eval"].get("servo_at_0.3", {}).get(j) for r in B[b]]
            vals = [x for x in vals if x]
            if not vals:
                cells.append("—")
                continue
            g = lambda k: sum(x[k] for x in vals) / len(vals)
            cells.append(f"{100 * g('tau_mean'):.0f}% · {100 * g('tau_p99'):.0f}% · {100 * g('at_limit'):.1f}% / {100 * g('w_p99'):.0f}%")
        L.append(f"| {b} | " + " | ".join(cells) + " |")
    return "\n".join(L) + "\n"


def figures(rows: list, Y: dict, out: Path):
    B = by_body(rows)
    out.mkdir(parents=True, exist_ok=True)
    pv, speeds = Y["evaluate"]["push_v"], Y["evaluate"]["speeds"]
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.8), sharey=True)
    for ax, key, title in zip(axes, ("push_walk", "push_stand"), ("0.2 m/s로 걷는 중에 밀기", "서 있을 때 밀기")):
        for b, rs in B.items():
            y = [_mean([r["eval"][key][i]["fell"] for r in rs]) for i in range(len(pv))]
            ax.plot(pv, [None if v is None else 100 * v for v in y], "o-", color=COLORS.get(b, None), label=f"{b} ({rs[0]['summary']['mass_g']:.0f} g)")
        ax.set_title(title)
        ax.set_xlabel("민 세기 — 몸 전체 속도 변화 (m/s)")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("넘어진 비율 (%)")
    axes[0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "push.png", dpi=130)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(4.6, 3.8))
    ax.plot([0, max(speeds)], [0, max(speeds)], "--", color="#aaaaaa", label="명령대로")
    for b, rs in B.items():
        y = [_mean([r["eval"]["speeds"][i]["speed"] for r in rs]) for i in range(len(speeds))]
        ax.plot(speeds, y, "o-", color=COLORS.get(b, None), label=b)
    ax.set_xlabel("명령 속도 (m/s)")
    ax.set_ylabel("실제 속도 (m/s)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "speed.png", dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    Y = sk.sizing()
    rows = collect(a.tag)
    if not rows:
        raise SystemExit(f"평가 결과 없음(tag={a.tag})")
    out = Path(a.out) if a.out else sk.OUT / ("report" + (f"_{a.tag}" if a.tag else ""))
    md = tables(rows, Y)
    out.mkdir(parents=True, exist_ok=True)
    (out / "tables.md").write_text(md, encoding="utf-8")
    figures(rows, Y, out)
    print(md)
    print(out)


if __name__ == "__main__":
    main()
