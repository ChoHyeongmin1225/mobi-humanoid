"""W3 보고서 그림 — 평가가 남긴 파일(sim.walk.w3_report.load)에서.

    python -m sim.walk.w3_figures --tag _w3all     # docs/reports/walk_w3/{combos,effects,cost_speed}.png

색은 검증된 기본 팔레트의 범주 순서 1~3(파랑·주황·청록). 한 그림 안에서 색은 한 가지 뜻만 갖는다(발 간격, 또는 요인의 수준).
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

from cad import ROOT
from cad.figures import plt
from sim.walk import w3_report as W
from sim.walk.w0_figures import AXIS, C1, C2, C3, GRID, INK, MUTE, SUB, SURF, _ax

FIG = ROOT / "docs" / "reports" / "walk_w3"
REP = ROOT / "out" / "reports"
SPACING = {83: (C1, "o", "발 간격 83 mm (지금)"), 66: (C2, "s", "발 간격 66 mm")}


def _save(fig, name: str, out: Path | None = None) -> Path:
    dst = Path(out or FIG)
    dst.mkdir(parents=True, exist_ok=True)
    fig.savefig(dst / f"{name}.png", dpi=170, facecolor=SURF)
    plt.close(fig)
    return dst / f"{name}.png"


def combos(P: dict, keys=(("top", "넘어지지 않고 낸 가장 빠른 속도 (m/s)"), ("cot", "이동 비용 — 실제 0.30 m/s에서")), out=None,
           title="하드웨어 조합마다: 씨앗 하나하나(옅은 점)와 조합 평균(진한 점)") -> Path:
    """발마다 한 칸(열), 값마다 한 줄(행). 가로는 서보 구성, 색·모양은 발 간격. 옅은 점 = 정책 하나, 진한 점과 선 = 조합 평균."""
    fig, axes = plt.subplots(len(keys), len(W.FEET), figsize=(11.2, 3.5 * len(keys) + 0.9), sharey="row", facecolor=SURF, squeeze=False)
    for i, (key, ylabel) in enumerate(keys):
        for j, foot in enumerate(W.FEET):
            ax = axes[i][j]
            _ax(ax, ylabel=ylabel if j == 0 else None)
            for sp, (col, mk, name) in SPACING.items():
                dx = -0.11 if sp == 83 else 0.11
                xs, ms = [], []
                for k, o in enumerate(W.OPTIONS):
                    vals = [p[key] for p in P.values() if (p["option"], p["foot"], p["spacing"]) == (o, foot, sp) and p.get(key) is not None]
                    if not vals:
                        continue
                    ax.scatter([k + dx] * len(vals), vals, s=20, color=col, alpha=0.38, marker=mk, lw=0, zorder=2)
                    xs.append(k + dx)
                    ms.append(sum(vals) / len(vals))
                if xs:
                    ax.plot(xs, ms, color=col, lw=2, marker=mk, ms=7.5, mec=SURF, mew=1.4, label=name, solid_capstyle="round", zorder=3)
            ax.set_xticks(range(len(W.OPTIONS)))
            ax.set_xticklabels(["R3\n지금 서보", "W1\n고관절 피치 W150", "W2\n+ 무릎 W150"], fontsize=8.5, color=SUB)
            ax.set_xlim(-0.5, len(W.OPTIONS) - 0.5)
            if i == 0:
                ax.set_title(W.FOOT_KO[foot], fontsize=10.5, color=INK, loc="left")
    h, lb = axes[0][0].get_legend_handles_labels()
    fig.legend(h, lb, fontsize=9, frameon=False, loc="upper left", bbox_to_anchor=(0.045, 0.945), ncol=2)
    fig.suptitle(title, fontsize=12, color=INK, x=0.05, ha="left", y=0.985)
    n2 = sum(1 for p in P.values() if p["seed"] <= 2)
    fig.text(0.05, 0.012, f"정책 {len(P)}개. R3 평발·굴림 발의 83 mm 칸은 W2 단계의 B5(씨앗 5개), 나머지는 씨앗 2개. 판정 모델, 무작위화 없는 속도 스윕.", fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.03, 1, 0.9))
    return _save(fig, "combos", out)


FOREST = (("top", "가장 빠른 속도 (m/s)", 3), ("cot", "이동 비용, 실제 0.30 m/s", 2), ("knee", "지지 중간 무릎 (°)", 1), ("face_w", "얼굴 각속도 (°/s)", 1),
          ("face_a", "얼굴 가속도 RMS (m/s²)", 2), ("phone", "폰 앞 방향 하중 (N)", 2), ("fell_pct", "무작위 넘어짐 (%)", 2), ("stop_knee_pct", "무릎 정지턱에 닿은 실행 (%)", 1),
          ("push_min", "밀림 회복 최소 (N·s)", 2), ("t180", "180° 도는 시간 (s)", 2))


def effects(P: dict, keys=FOREST, out=None, title="요인의 효과(수준 사이의 차)와 95% 구간 — 구간이 0을 지나면 씨앗 차이 안") -> Path:
    """값마다 한 칸: 다섯 가지 차(서보 W1 − R3, W2 − R3, 굴림 발 − 평발, 앞꿈치 굴림 − 평발, 발 간격 66 − 83)를 점과 95% 구간으로.
    채운 점 = 구간이 0을 지나지 않는다(씨앗 차이보다 크다), 빈 점 = 지난다."""
    Es = [(k, n, d, W.effects(P, k)) for k, n, d in keys]
    Es = [x for x in Es if x[3] is not None and x[3]["contrasts"]]
    ncol = 5 if len(Es) > 6 else 3
    nrow = (len(Es) + ncol - 1) // ncol
    fig, axes = plt.subplots(nrow, ncol, figsize=(2.72 * ncol + 2.0, 2.25 * nrow + 1.25), facecolor=SURF, squeeze=False)
    labels = [c[3] for c in W.CONTRASTS]
    for ax in axes.ravel():
        ax.axis("off")
    for n_ax, (ax, (key, name, dg, E)) in enumerate(zip(axes.ravel(), Es)):
        ax.axis("on")
        _ax(ax)
        ax.grid(axis="y", lw=0)
        ax.grid(axis="x", color=GRID, lw=0.8)
        ax.axvline(0.0, color=AXIS, lw=1.2, zorder=1)
        cs = {c["label"]: c for c in E["contrasts"]}
        for r, lab in enumerate(labels):
            c = cs.get(lab)
            if c is None:
                continue
            y = len(labels) - 1 - r
            if c["half"] is not None:
                ax.plot([c["diff"] - c["half"], c["diff"] + c["half"]], [y, y], color=C1, lw=2, solid_capstyle="round", zorder=2)
            ax.plot([c["diff"]], [y], marker="o", ms=7.5, mec=C1, mew=1.8, mfc=C1 if c["beyond_seed"] else SURF, zorder=3)
            ax.annotate(W._num(c["diff"], dg, sign=True), (c["diff"], y), xytext=(0, 7), textcoords="offset points", fontsize=7.8, color=INK, ha="center")
        ax.set_ylim(-0.6, len(labels) - 0.25)
        ax.set_yticks(range(len(labels)))
        ax.set_yticklabels(list(reversed(labels)) if n_ax % ncol == 0 else [""] * len(labels), fontsize=8.5, color=SUB)
        ax.set_title(name, fontsize=9.5, color=INK, loc="left")
        lo, hi = ax.get_xlim()
        m = max(abs(lo), abs(hi)) * 1.08
        ax.set_xlim(-m, m)
        ax.tick_params(axis="x", labelsize=7.5)
    fig.suptitle(title, fontsize=12, color=INK, x=0.02, ha="left", y=0.985)
    fig.text(0.02, 0.012, "채운 점 = 차가 95% 구간의 반폭보다 크다(씨앗만 바꿔서는 잘 나오지 않는 차), 빈 점 = 씨앗 차이 안. 구간은 같은 조합 안 씨앗 분산에서 낸다.", fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.035, 1, 0.94))
    return _save(fig, "effects", out)


def cost_speed(rows, out=None, key="cot", ylabel="이동 비용 (전기 에너지 ÷ m·g·거리)", title="실제 속도와 이동 비용 — 요인의 수준마다", name="cost_speed") -> Path:
    """요인마다 한 칸, 수준마다 선 하나: 가로는 실제 속도(명령마다의 평균), 세로는 값. 조합마다 씨앗 평균 → 수준마다 조합 평균."""
    by = {}
    for r in rows:
        m = re.fullmatch(W.NAME, r["run"])
        if m and r.get("model", "judge") == "judge" and not r.get("fell") and r.get("speed") is not None and r.get(key) is not None:
            by.setdefault((m.group(3), m.group(1), int(m.group(2) or 83)), {}).setdefault(round(float(r["vx"]), 2), []).append((r["speed"], r[key]))
    cell = {c: {v: (sum(a for a, _b in xs) / len(xs), sum(b for _a, b in xs) / len(xs)) for v, xs in d.items()} for c, d in by.items()}
    facs = (("서보 구성", 0, W.OPTIONS, {"R3": "R3 지금 서보", "W1": "W1 고관절 피치 W150", "W2": "W2 + 무릎 W150"}), ("발", 1, W.FEET, W.FOOT_KO),
            ("발 간격", 2, W.SPACINGS, {83: "83 mm (지금)", 66: "66 mm"}))
    fig, axes = plt.subplots(1, 3, figsize=(11.6, 4.2), sharey=True, facecolor=SURF)
    for ax, (fname, idx, lvs, names) in zip(axes, facs):
        _ax(ax, xlabel="실제 속도 (m/s)", ylabel=ylabel if idx == 0 else None)
        ends = []
        for col, lv in zip((C1, C2, C3), lvs):
            cs = [c for c in cell if c[idx] == lv]
            vs = sorted(set.intersection(*[set(cell[c]) for c in cs])) if cs else []
            pts = [(sum(cell[c][v][0] for c in cs) / len(cs), sum(cell[c][v][1] for c in cs) / len(cs)) for v in vs]
            if pts:
                ax.plot([p[0] for p in pts], [p[1] for p in pts], color=col, lw=2, marker="o", ms=5.5, mec=SURF, mew=1.2, label=names[lv], solid_capstyle="round")
                ends.append((pts[-1], names[lv]))
        ax.set_title(fname, fontsize=10.5, color=INK, loc="left")
        ax.legend(fontsize=8.5, frameon=False, loc="upper right")
        ax.axvline(W.V_GOAL, color=AXIS, lw=1.0)
    axes[0].text(W.V_GOAL, axes[0].get_ylim()[0], "관문 G1의 0.30 m/s ", fontsize=8.2, color=SUB, va="bottom", ha="right")   # 선들이 지나지 않는 왼쪽 아래 빈 곳에
    fig.suptitle(title, fontsize=12, color=INK, x=0.05, ha="left", y=0.985)
    fig.text(0.05, 0.012, "점 = 명령 0.10~0.45 m/s(여덟 단계)에서의 평균. 넘어진 씨앗이 있는 명령은 뺐다.", fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.03, 1, 0.94))
    return _save(fig, name, out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="_w3all")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    P = W.load(a.tag)
    rows = json.loads((REP / f"walk_w2_sweep{a.tag}.json").read_text(encoding="utf-8"))["rows"]
    for f in (combos(P, out=a.out), effects(P, out=a.out), cost_speed(rows, out=a.out)):
        print("[w3_figures]", f)


if __name__ == "__main__":
    main()
