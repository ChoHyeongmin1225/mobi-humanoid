"""W1 보고서 그림 — python -m sim.walk.w1_figures → docs/reports/walk_w1/envelope.png

서보 종류마다 토크-속도 한계: 사양서 직선(spec), 실물로 맞춘 값(sysid)의 미는 쪽과 끌려가는 쪽. 10.2 V.
"""
from __future__ import annotations

import numpy as np

from cad import ROOT
from cad.figures import plt
from sim import walk
from sim.walk import servo as S
from sim.walk.w0_figures import AXIS, C1, C2, C3, INK, SUB, SURF, _ax

FIG = ROOT / "docs" / "reports" / "walk_w1"
NAMES = {"XL430": "XL430-W250 (발목·고관절 피치·요 등 16개)", "XC430": "XC430-W240 (무릎)", "XM430": "XM430-W350 (고관절 롤)"}


def envelope():
    P = walk.robot_params()
    V = walk.cfg()["robot"]["volts"]
    fig, axes = plt.subplots(1, 3, figsize=(10.4, 3.9), facecolor=SURF)
    for ax, kind in zip(axes, NAMES):
        _ax(ax, xlabel="관절 속도 (rad/s)", ylabel="낼 수 있는 토크 (N·m)" if kind == "XL430" else None)
        a = S.ServoLaw([S.kind_values(P, kind, V, "spec")], spec_exact=True)
        b = S.ServoLaw([S.kind_values(P, kind, V, "sysid")])
        w = np.linspace(0, max(a.w_max[0], b.w_max[0]) * 1.02, 300)
        ya = np.array([a.drive_limit(np.array([x]))[0] for x in w])
        yb = np.array([b.drive_limit(np.array([x]))[0] for x in w])
        ax.plot(w, ya, color=C1, lw=2, label="사양서 직선(데이터시트 스톨 × 전압 비)", solid_capstyle="round")
        ax.plot(w, yb, color=C2, lw=2, label="실물로 맞춘 값 — 밀 때", solid_capstyle="round")
        ax.plot([0, w[-1]], [b.brake[0], b.brake[0]], color=C3, lw=2, label="실물로 맞춘 값 — 끌려갈 때", solid_capstyle="round")
        ax.annotate(f"{ya[0]:.2f}", (0, ya[0]), xytext=(5, 3), textcoords="offset points", fontsize=8.5, color=INK)
        ax.annotate(f"{yb[0]:.2f}", (0, yb[0]), xytext=(5, -11), textcoords="offset points", fontsize=8.5, color=INK)
        ax.annotate(f"{b.brake[0]:.2f}", (w[-1], b.brake[0]), xytext=(-4, 4), textcoords="offset points", fontsize=8.5, color=INK, ha="right")
        ax.set_title(NAMES[kind], fontsize=9.5, color=INK, loc="left")
        ax.set_ylim(0, max(ya[0], b.brake[0]) * 1.18)
        ax.set_xlim(0, w[-1])
    h, lb = axes[0].get_legend_handles_labels()
    fig.legend(h, lb, fontsize=8.5, frameon=False, loc="upper left", bbox_to_anchor=(0.045, 0.9), ncol=3)
    fig.suptitle("실물로 맞춘 값은 낮은 속도 토크가 데이터시트 스톨보다 작다 (XL430은 66%)", fontsize=12, color=INK, x=0.05, ha="left", y=0.98)
    fig.text(0.05, 0.905, "", fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0, 1, 0.84))
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / "envelope.png", dpi=170, facecolor=SURF)
    plt.close(fig)


if __name__ == "__main__":
    envelope()
    print(f"→ {FIG}")
