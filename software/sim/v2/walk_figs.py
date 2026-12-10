"""v2 본 학습 보고서의 그림: 발 모양 후보 · 학습 곡선 · 실물 쪽 오차 훑기 → docs/reports/v2_walk/*.png.

    python -m sim.v2.walk_figs feet                       # 발 모양 후보(옆모습 · 위에서 본 발바닥)
    python -m sim.v2.walk_figs curves D_s1_e D_s2_e D_s3_e   # 학습 곡선(out/v2/logs/<실행>.log)
    python -m sim.v2.walk_figs sensitivity                # docs/reports/v2_walk/sensitivity.json

색은 계열 구분에만 쓴다(파랑 · 주황 · 청록 — 색각 이상에서도 갈리는지 확인한 묶음). 글자는 검정 · 회색, 격자는 옅게.
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import font_manager  # noqa: E402

from sim.v2 import skeleton as sk  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
DOC = ROOT / "docs" / "reports" / "v2_walk"
LOGS = ROOT / "out" / "v2" / "logs"
SERIES = ("#257de0", "#f47230", "#00b894")          # 계열 1 · 2 · 3
INK, MUTE, GRID, BAND = "#191919", "#666666", "#e6e6e6", "#f1f1f1"

_KR = [f.name for f in font_manager.fontManager.ttflist if "CJK KR" in f.name or "Nanum" in f.name]
if _KR:
    plt.rcParams["font.family"] = sorted(_KR, key=lambda n: ("Sans" not in n, n))[0]
plt.rcParams.update({"axes.unicode_minus": False, "axes.edgecolor": GRID, "axes.labelcolor": MUTE, "xtick.color": MUTE, "ytick.color": MUTE, "text.color": INK,
                     "axes.spines.top": False, "axes.spines.right": False, "font.size": 9, "axes.titlesize": 10, "axes.titleweight": "bold", "axes.titlelocation": "left"})


def _ax(ax):
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(length=0)


# ---------------------------------------------------------------- 발 모양
FEET = [(None, "지금 발", "평평한 발판, 앞뒤가 둥글다"), ("f2", "둥근 네모 평발", "윤곽만 겉 상자에 가깝게"), ("f1", "네모 평발", "윤곽 = 겉 상자(꼭짓점 넷)"),
        ("r0", "굴림발(이상적인 모양)", "발판이 앞뒤로 굽는다(만들 수 없다)"), ("r2", "굴림발(만들 수 있는 모양)", "지금 발판 밑에 5 mm 밑창을 덧댄다")]


def feet(path: Path = DOC / "feet.png") -> Path:
    from scipy.spatial import ConvexHull
    fig, axes = plt.subplots(2, len(FEET), figsize=(13.5, 4.3), gridspec_kw={"height_ratios": [1.0, 1.25]})
    base = None
    for k, (prof, name, note) in enumerate(FEET):
        Y = sk.sizing(prof)
        lf = next(l for l in sk.links("D", Y) if l.name == "l_foot")
        b = next(x for x in lf.boxes if x.name == "plate")
        h, ax_x = b.hull, float(lf.anchor[0])
        z0 = float(h[:, 2].min())
        base = z0 if base is None else base
        u, y, z = (h[:, 0] - ax_x) * 1e3, (h[:, 1] - b.c[1]) * 1e3, (h[:, 2] - base) * 1e3
        a = axes[0, k]                                             # 옆모습(볼록 껍질의 윤곽)
        side = np.c_[u, z]
        hv = side[ConvexHull(side).vertices]
        a.fill(hv[:, 0], hv[:, 1], color=BAND, edgecolor=MUTE, linewidth=0.8)
        low = hv[hv[:, 1] < hv[:, 1].min() + 13.5]
        low = low[np.argsort(low[:, 0])]
        keep = [i for i, p in enumerate(low) if not any((q[0] == p[0] and q[1] < p[1]) for q in low)]
        low = low[keep]
        lower = [p for p in low if p[1] <= np.interp(p[0], [low[0, 0], low[-1, 0]], [low[0, 1], low[-1, 1]]) + 1e-6]
        lower = np.array(lower)
        a.plot(lower[:, 0], lower[:, 1], color=SERIES[0], linewidth=2, solid_capstyle="round")
        a.axhline((z0 - base) * 1e3, color=GRID, linewidth=0.8)
        a.plot([0], [24.0 + (0 if prof != "r2" else 0)], marker="o", markersize=4, color=INK)
        a.annotate("발목 축", (0, 24.0), xytext=(5, 2), textcoords="offset points", fontsize=7.5, color=MUTE)
        a.set_xlim(-56, 52)
        a.set_ylim(-8, 36)
        a.set_aspect("equal")
        a.set_title(name)
        a.set_xticks([-50, 0, 46])
        a.set_yticks([0] if prof != "r2" else [-5, 0])
        a.tick_params(length=0, labelsize=7.5)
        for s_ in ("left", "bottom"):
            a.spines[s_].set_visible(False)
        a = axes[1, k]                                             # 위에서 본 발바닥(바닥에 닿는 면)
        top = np.c_[u, y]
        ov = top[ConvexHull(top).vertices]
        a.fill(ov[:, 0], ov[:, 1], color=BAND, edgecolor=MUTE, linewidth=0.8)
        flat = top[h[:, 2] < z0 + 1e-4]
        fv = flat[ConvexHull(flat).vertices]
        a.fill(fv[:, 0], fv[:, 1], color=SERIES[0], alpha=0.22, edgecolor=SERIES[0], linewidth=2)
        area = ConvexHull(flat).volume
        a.text(0.5, -0.20, f"평평하게 닿는 넓이 {area / 100:.0f} cm²", transform=a.transAxes, ha="center", fontsize=8, color=INK)
        a.text(0.5, -0.36, note, transform=a.transAxes, ha="center", fontsize=7.2, color=MUTE, wrap=True)
        a.set_xlim(-56, 52)
        a.set_ylim(-30, 30)
        a.set_aspect("equal")
        a.axis("off")
    fig.text(0.008, 0.80, "옆모습\n(mm)", fontsize=8, color=MUTE, va="center")
    fig.text(0.008, 0.36, "위에서 본\n발바닥", fontsize=8, color=MUTE, va="center")
    fig.subplots_adjust(left=0.05, right=0.995, top=0.93, bottom=0.14, wspace=0.08, hspace=0.05)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


# ---------------------------------------------------------------- 학습 곡선
def _log(run: str) -> dict:
    txt = (LOGS / f"{run}.log").read_text(errors="ignore")
    out = {"it": [], "err": [], "fell": [], "reward": []}
    for i, blk in enumerate(txt.split("Learning iteration")[1:], 1):
        v = lambda k: (lambda m: float(m.group(1)) if m else np.nan)(re.search(rf"{re.escape(k)}:\s*(-?[0-9.]+)", blk))
        out["it"].append(i)
        out["err"].append(v("Metrics/twist/error_vel_xy"))
        out["fell"].append(v("Episode_Termination/fell_over"))
        out["reward"].append(v("Mean reward"))
    return {k: np.array(x) for k, x in out.items()}


def _smooth(x: np.ndarray, n: int = 25) -> np.ndarray:
    x = np.where(np.isfinite(x), x, 0.0)
    k = np.ones(n) / n
    return np.convolve(np.pad(x, (n // 2, n - 1 - n // 2), mode="edge"), k, mode="valid")


def curves(runs: list, labels: list | None = None, path: Path = DOC / "curves.png", marks: dict | None = None) -> Path:
    """실행들의 학습 곡선: 속도를 따라가지 못한 정도 · 넘어져 끝난 횟수(둘 다 25번 이동 평균). marks = {번째: 글자}(조건이 바뀌는 때)."""
    labels = labels or [f"학습 {i + 1}" for i in range(len(runs))]
    marks = marks if marks is not None else {500: "마찰 ↑", 800: "몸짓 시작", 1500: "마찰 끝 값", 2400: "추종 폭 끝 값"}
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 3.5))
    for ax, key, title, unit in ((axes[0], "err", "명령 속도와 실제 속도의 차(평균)", "m/s"), (axes[1], "fell", "한 번의 갱신 동안 넘어져 끝난 횟수", "번")):
        top = 0.0
        for c, run, lab in zip(SERIES, runs, labels):
            L = _log(run)
            ysm = _smooth(L[key])
            ax.plot(L["it"], ysm, color=c, linewidth=2, solid_capstyle="round", label=lab)
            top = max(top, float(np.nanmax(ysm[50:])) if len(ysm) > 60 else float(np.nanmax(ysm)))
        ax.set_ylim(0, top * 1.12)
        for it, text in marks.items():
            ax.axvline(it, color=GRID, linewidth=1.0)
            ax.text(it, top * 1.10, " " + text, fontsize=7.5, color=MUTE, va="top", ha="left", rotation=90)
        ax.set_title(f"{title} ({unit})")
        ax.set_xlabel("학습 번째(갱신)")
        _ax(ax)
    axes[0].legend(frameon=False, loc="upper right", fontsize=8.5, handlelength=1.6)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


# ---------------------------------------------------------------- 실물 쪽 오차 훑기
def sensitivity(src: Path = DOC / "sensitivity.json", path: Path = DOC / "sensitivity.png") -> Path:
    S = json.loads(src.read_text(encoding="utf-8"))["sweeps"]
    keys = list(S)
    cols = 5
    rows = int(np.ceil(len(keys) / cols))
    fig, axes = plt.subplots(rows, cols, figsize=(13.5, 2.75 * rows), squeeze=False)
    for ax in axes.ravel()[len(keys):]:
        ax.axis("off")
    for ax, key in zip(axes.ravel(), keys):
        K = S[key]
        xs = [float(v) for v in K["rows"]]
        ys = [100 * r["fell"] for r in K["rows"].values()]
        if K.get("trained"):
            lo, hi = (5 * K["trained"][0], 5 * K["trained"][1]) if key == "lag" else K["trained"]
            ax.axvspan(lo, hi, color=BAND, linewidth=0)
            ax.text((lo + hi) / 2, 97, "학습 범위", fontsize=7.5, color=MUTE, ha="center", va="top")
        ax.plot(xs, ys, color=SERIES[0], linewidth=2, marker="o", markersize=6, markeredgecolor="white", markeredgewidth=1.5, solid_capstyle="round", clip_on=False)
        worst = int(np.argmax(ys))
        if ys[worst] > 0:
            ax.annotate(f"{ys[worst]:.0f}%", (xs[worst], ys[worst]), xytext=(8, 5) if worst == 0 else (0, 7), textcoords="offset points",
                        ha="left" if worst == 0 else "center", fontsize=8, color=INK)
        ax.set_ylim(0, 100)
        ax.set_yticks([0, 25, 50, 75, 100])
        ax.set_xticks(xs)
        ax.tick_params(labelsize=7.5)
        ax.set_title(K["label"], fontsize=8.8)
        _ax(ax)
    for r in range(rows):
        axes[r, 0].set_ylabel("넘어진 비율(%)")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return path


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else "feet"
    if what == "feet":
        print(feet())
    elif what == "curves":
        print(curves(sys.argv[2:]))
    elif what == "sensitivity":
        print(sensitivity(*(Path(a) for a in sys.argv[2:4])))


if __name__ == "__main__":
    main()
