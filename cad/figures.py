"""보고서 그림(matplotlib): 렌더 판 묶기, 윤곽 겹침. 글꼴은 Noto Sans CJK KR."""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

_KR = [f.name for f in font_manager.fontManager.ttflist if "CJK KR" in f.name or "Nanum" in f.name]
if _KR:
    plt.rcParams["font.family"] = sorted(_KR, key=lambda n: ("Sans" not in n, n))[0]
plt.rcParams["axes.unicode_minus"] = False


def panel_sheet(panels, out_path, title: str, ncols: int = 4, note: str | None = None, cell_in: float = 4.2):
    """panels: [(이미지, 제목, mm당 픽셀 또는 None)]. mm 눈금이 있으면 축을 mm로 그린다."""
    n = len(panels)
    nrows = (n + ncols - 1) // ncols
    fig, axes = plt.subplots(nrows, ncols, figsize=(cell_in * ncols, cell_in * nrows + (0.6 if note else 0.2)),
                             squeeze=False)
    for ax in axes.ravel():
        ax.axis("off")
    for ax, (img, sub, ppm) in zip(axes.ravel(), panels):
        h, w = img.shape[:2]
        if ppm:
            ax.imshow(img, extent=(0, w / ppm, 0, h / ppm))
            ax.axis("on")
            ax.tick_params(labelsize=7)
            for s in ax.spines.values():
                s.set_visible(False)
            ax.set_xlabel("mm", fontsize=7)
        else:
            ax.imshow(img)
        ax.set_title(sub, fontsize=10)
    fig.suptitle(title, fontsize=13)
    if note:
        fig.text(0.01, 0.005, note, fontsize=8, va="bottom", ha="left", wrap=True)
    fig.tight_layout(rect=(0, 0.03 if note else 0, 1, 0.96))
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=110)
    plt.close(fig)
    return out_path


def _draw_poly(ax, geom, **kw):
    parts = list(getattr(geom, "geoms", [geom]))
    for p in parts:
        x, y = p.exterior.xy
        ax.plot(x, y, **kw)


def outline_sheet(results: dict, out_path, title: str, labels: dict):
    """세 방향 바깥 윤곽 겹침: 원본(검은 실선), 모델(빨간 점선), 들여다보이는 통로(회색)."""
    from cad.compare import outer

    fig, axes = plt.subplots(1, 3, figsize=(15, 6.2))
    for ax, (axis, r) in zip(axes, results.items()):
        _draw_poly(ax, outer(r["vendor"]), color="black", lw=1.6, label="공식 STEP")
        _draw_poly(ax, outer(r["model"]), color="#d62728", lw=1.2, ls="--", label="모델(params)")
        for h in r["holes_vendor"]:
            x, y = h.exterior.xy
            ax.fill(x, y, color="0.6", alpha=0.6, label="옆으로 뚫린 통로(원본)")
        ax.set_aspect("equal")
        ax.grid(alpha=0.25)
        ax.set_title(f"{labels[axis]}\n바깥 윤곽 최대 차 {r['hausdorff']:.3f} mm", fontsize=10)
        ax.tick_params(labelsize=8)
        h_, l_ = ax.get_legend_handles_labels()
        uniq = dict(zip(l_, h_))
        ax.legend(uniq.values(), uniq.keys(), fontsize=7, loc="upper center", bbox_to_anchor=(0.5, -0.07), ncol=3)
    fig.suptitle(title, fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=110)
    plt.close(fig)
    return out_path


# ---- 정적 토크 차트(dataviz 지침: 자세마다 작은 그림, 한 가지 색, 기준선 직접 표시, 넘은 막대만 상태색 + 기호·값) ----
SERIES = "#2a78d6"      # 범주 1(파랑)
SERIOUS = "#ec835a"     # 상태: 연속 기준 넘음
CRITICAL = "#d03b3b"    # 상태: 순간 기준 넘음
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"


def torque_chart(groups, poses, values, cont, peak, out_path, title, pose_labels):
    """values[pose][group] = |τ| N·m(좌우 중 큰 값). groups = 관절 종류(위에서 아래로)."""
    n = len(poses)
    fig, axes = plt.subplots(1, n, figsize=(3.1 * n, 0.36 * len(groups) + 1.9), sharey=True)
    xmax = max(peak * 1.12, max(max(v.values()) for v in values.values()) * 1.15)
    y = list(range(len(groups)))[::-1]
    for ax, pose in zip(axes, poses):
        vals = [values[pose][g] for g in groups]
        cols = [CRITICAL if v >= peak else SERIOUS if v > cont else SERIES for v in vals]
        ax.barh(y, vals, height=0.62, color=cols, edgecolor="white", linewidth=0.8)
        for lim, lab in ((cont, f"연속 {cont:.2f}"), (peak, f"순간 {peak:.2f}")):
            ax.axvline(lim, color=INK2, lw=0.9, ls=(0, (3, 2)))
            ax.text(lim + xmax * 0.012, len(groups) - 0.45, lab, fontsize=7, color=INK2, ha="left", va="bottom")
        for yy, v in zip(y, vals):
            if v > cont:
                mark = "×" if v >= peak else "▲"
                ax.text(v + xmax * 0.015, yy, f"{mark} {v:.2f}", fontsize=8, color=INK, va="center")
        ax.set_xlim(0, xmax)
        ax.set_title(pose_labels[pose], fontsize=10, color=INK)
        ax.grid(axis="x", color=GRID, lw=0.6)
        ax.set_axisbelow(True)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        ax.tick_params(labelsize=8, colors=INK2)
        ax.set_xlabel("N·m", fontsize=8, color=INK2)
    axes[0].set_yticks(y)
    axes[0].set_yticklabels(groups, fontsize=8, color=INK)
    fig.suptitle(title, fontsize=12, color=INK)
    fig.text(0.01, 0.01, "▲ 연속 기준(스톨의 20%) 넘음   × 순간 기준(스톨의 80%) 넘음   좌우 관절은 큰 쪽 값",
             fontsize=8, color=INK2)
    fig.tight_layout(rect=(0, 0.04, 1, 0.93))
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=120)
    plt.close(fig)
    return out_path
