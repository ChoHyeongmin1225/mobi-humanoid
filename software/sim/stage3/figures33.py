"""단계 3.3 그림 — out/reports/stage33.json·stage33_comx.json에서(gate33 gate·comx 다음에).

    python -m sim.stage3.figures33     # docs/reports/stage33/{options,short,comx}.png (정지턱 그림은 python -m cad.stage33)
"""
from __future__ import annotations

import json

import numpy as np

from cad import ROOT
from cad.figures import plt
from sim.stage3.figures31 import CRIT, GRID, INK, MUTE, SLOT, options_matrix
from sim.stage3.figures32 import short_matrix
from sim.stage3.gate33 import COMX, OUT

FIG = ROOT / "docs" / "reports" / "stage33"
WALK_OPTS = ("R0", "R3", "C2")
NOTE = ("열 머리: 안, 서보 20개 값, 무작위 64벌 중 넘어지지 않은 수. 1 넘으면 ×. R0 1호기(롤 XM430-W350 + XL430 18개), "
        "R3 R0 + 무릎 XC430-W240(연속 한도 0.35), C2 공개판 후보. 서기 무릎 20°, 정지턱 질량 포함.")


def comx_plot(C, path):
    """앞뒤 무게중심 추정 끔/켬: 무릎 RMS 중앙·90%(점·막대)와 버틴 수."""
    rows = [("fwd_10", "보행 0.10 m/s\n게이트 걸음새(무릎 40°)"), ("knee_10", "보행 0.10 m/s\n무릎 낮춘 걸음새(35°)"),
            ("single_r", "한 발 서기(오른발)\n무릎 1분 창"), ("stand", "서기(무릎 20°)\n무릎 10초")]
    fig, ax = plt.subplots(figsize=(11, 5))
    n = C["cases"]
    for k, (key, label) in enumerate(rows):
        for d, (st, col) in enumerate((("off", SLOT[0]), ("on", SLOT[1]))):
            v = C["rows"][st][key]
            x = k + (d - 0.5) * 0.32
            ax.bar(x, v["p90"], width=0.28, color=col, alpha=0.35 if d == 0 else 0.55, edgecolor=col, lw=1.2,
                   label=("끔" if d == 0 else "켬") + " 90%" if k == 0 else None)
            ax.plot([x - 0.12, x + 0.12], [v["p50"], v["p50"]], color=INK, lw=2, label="중앙" if (k == 0 and d == 0) else None)
            ax.text(x, v["p90"] + 0.006, f"{v['p90']:.3f}\n{v['survive']}/{n}", ha="center", va="bottom", fontsize=8, color=INK)
    ax.axhline(0.28, color=CRIT, lw=1, ls="--")
    ax.text(1.6, 0.283, "XL430 연속 한도 0.28(가정)", ha="center", va="bottom", fontsize=8.5, color=CRIT)   # 두 번째·세 번째 묶음 사이(숫자와 겹치지 않게)
    ax.set_xticks(range(len(rows)), [r[1] for r in rows], fontsize=9)
    ax.set_ylabel("무릎 RMS (N·m, 무작위 64벌)", fontsize=9.5)
    ax.grid(axis="y", color=GRID, lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    top = max(C["rows"][st][k]["p90"] for st in ("off", "on") for k, _ in rows)
    ax.set_ylim(0, top * 1.22)                 # 막대 위 숫자가 제목에 닿지 않게
    ax.legend(fontsize=8.5, frameon=False, loc="upper right", ncol=3)
    ax.set_title("앞뒤 무게중심 쏠림 추정 끔/켬(R0, 10.2 V) — 막대 = 90% 값, 검은 선 = 중앙, 숫자 = 90%·버틴 수", fontsize=11, loc="left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    R = json.loads(OUT.read_text(encoding="utf-8"))
    FIG.mkdir(parents=True, exist_ok=True)
    options_matrix(R, FIG / "options.png", options=WALK_OPTS, note=NOTE)
    short_matrix(R, FIG / "short.png", options=("R0", "R3", "C2", "R1", "R2"))
    if COMX.exists():
        comx_plot(json.loads(COMX.read_text(encoding="utf-8")), FIG / "comx.png")
    print("그림:", ", ".join(str((FIG / f).relative_to(ROOT)) for f in ("options.png", "short.png", "comx.png")))


if __name__ == "__main__":
    main()
