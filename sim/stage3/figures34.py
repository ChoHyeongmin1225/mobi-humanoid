"""단계 3.4 B~D 그림 → docs/reports/stage34/*.png.

    python -m sim.stage3.figures34
"""
from __future__ import annotations

import json

import numpy as np

from cad import ROOT
from cad.figures import plt
from sim.stage3.figures31 import CRIT, GRID, INK, MUTE, SLOT
from sim.stage3.gate34 import OUT_B, OUT_C, OUT_D

FIG = ROOT / "docs" / "reports" / "stage34"
CFG = [("R0/fwd_10", "R0 게이트 걸음새(무릎 40°)"), ("R0_knee/knee_10", "R0 무릎 낮춘 걸음새(35°)"), ("R3/fwd_10", "R3(무릎 XC430)")]


def target_plot(B, path):
    T = [float(t) for t in B["targets"]]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 4.6))
    for k, (key, lab) in enumerate(CFG):
        y = [B["rows"][str(t)][key]["knee_judge"]["p90"] for t in T]
        a1.plot(T, y, color=SLOT[k], lw=2, marker="o", ms=8, mec="white", mew=1.5, label=lab)
        a1.text(T[-1] + 0.25, y[-1], f"{y[-1]:.3f}", va="center", fontsize=8.5, color=INK)
        z = [B["rows"][str(t)][key]["toe_min_mm"]["random_p5_p10"] for t in T]
        a2.plot(T, z, color=SLOT[k], lw=2, marker="o", ms=8, mec="white", mew=1.5, label=lab)
    a1.axhline(0.28, color=CRIT, lw=1, ls="--")
    a1.text(T[0], 0.282, "XL430 연속 한도 0.28(가정)", fontsize=8.5, color=CRIT, va="bottom")
    c = B.get("chosen_mm")
    for ax in (a1, a2):
        if c is not None:
            ax.axvline(float(c), color=MUTE, lw=1, ls=":")
        ax.set_xticks(T, [f"{t:+.0f}" for t in T])
        ax.set_xlim(T[0] - 1.0, T[-1] + 1.6)
        ax.set_xlabel("앞뒤 무게중심 목표 target_mm (앞 +, mm)", fontsize=9.5)
        ax.grid(axis="y", color=GRID, lw=0.6)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
    a1.set_ylabel("무릎 판단 토크 N·m(무작위 64벌, 오차 0 예측 90%)", fontsize=9.5)
    a2.set_ylabel("발끝 쪽 ZMP 여유 mm(벌마다 5% 값의 10% 값)", fontsize=9.5)
    a1.legend(fontsize=8.5, frameon=False, loc="upper right")
    a1.set_title("보행 0.10 m/s 무릎 판단 토크", fontsize=11, loc="left")
    a2.set_title("발끝 쪽 여유(작을수록 앞으로 넘어지기 쉬움)", fontsize=11, loc="left")
    if c is not None:
        fig.suptitle(f"단계 3.4 B — 앞뒤 무게중심 목표 훑기(추정 켬, 10.2 V, 외장 자리값 포함). 점선 = 고른 목표 {c:+.0f} mm", fontsize=11.5, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def joints_plot(C, path):
    rows = C["rows"]
    keys = [("R0/fwd_10/bias_off", "R0"), ("R3/fwd_10/bias_off", "R3"), ("C2/fwd_10/bias_off", "C2")]
    joints = [j for j in rows[keys[0][0]]["joints"] if j.startswith("l_") or not j.startswith("r_")]
    x = np.arange(len(joints))
    fig, axes = plt.subplots(2, 1, figsize=(13, 7.2), sharex=True)
    for ax, metric, lab in ((axes[0], "rms_p90", "10초 RMS ÷ 연속 한도(90% 값)"), (axes[1], "peak_p90", "순간 최대 ÷ 순간 한도(90% 값)")):
        for k, (key, name) in enumerate(keys):
            v = [rows[key]["joints"][j][metric] or 0.0 for j in joints]
            ax.bar(x + (k - 1) * 0.27, v, width=0.25, color=SLOT[k], label=name)
        ax.axhline(1.0, color=CRIT, lw=1, ls="--")
        ax.set_ylabel(lab, fontsize=9.5)
        ax.grid(axis="y", color=GRID, lw=0.6)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
    axes[0].legend(fontsize=9, frameon=False, ncol=3, loc="upper right")
    axes[1].set_xticks(x, [j.replace("l_", "") for j in joints], rotation=30, ha="right", fontsize=9)
    axes[0].set_title(f"단계 3.4 C — 보행 0.10 m/s 관절별 무작위 90% 값(왼쪽·목, 목표 {C['target_mm']:+.0f} mm)", fontsize=11, loc="left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def robust_plot(D, path):
    rows = D["rows"]
    tags = list(D["variants"])
    names = {"base": "그대로", "enc": "엔코더 0.088°", "enc_bl25": "+ 백래시 0.25°", "enc_bl50": "+ 백래시 0.5°"}
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 4.3))
    for k, scen in enumerate(("fwd_10", "stand")):
        y = [rows[f"{t}/{scen}"]["knee_judge"]["p90"] for t in tags]
        a1.bar(np.arange(len(tags)) + (k - 0.5) * 0.36, y, width=0.34, color=SLOT[k], label={"fwd_10": "보행 0.10", "stand": "서기"}[scen])
        for i, v in enumerate(y):
            a1.text(i + (k - 0.5) * 0.36, v + 0.004, f"{v:.3f}", ha="center", fontsize=8, color=INK)
    surv = [rows[f"{t}/fwd_10"]["survive"] for t in tags]
    b = [rows[f"{t}/fwd_10"]["comx_b_mm"]["p50"] for t in tags]
    a2.bar(np.arange(len(tags)), b, width=0.5, color=SLOT[2])
    for i, (v, s) in enumerate(zip(b, surv)):
        a2.text(i, (v or 0.0) / 2, f"{v} mm\n버팀 {s}/{D['n_random']}", ha="center", va="center", fontsize=8.5, color="white")
    for ax in (a1, a2):
        ax.set_xticks(range(len(tags)), [names[t] for t in tags], fontsize=9)
        ax.grid(axis="y", color=GRID, lw=0.6)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
    a1.set_ylabel("무릎 판단 토크 N·m", fontsize=9.5)
    a1.set_ylim(0, max(y for y in a1.get_ylim()) * 1.18)
    a1.legend(fontsize=9, frameon=False, loc="upper right", ncol=2)
    a2.set_ylabel("보행 끝 앞뒤 추정 값 중앙 mm", fontsize=9.5)
    a1.set_title("단계 3.4 D — 엔코더·백래시를 넣어도 무릎 판단이 같은지", fontsize=11, loc="left")
    a2.set_title("앞뒤 추정 값(무작위 중앙)과 버틴 수", fontsize=11, loc="left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    FIG.mkdir(parents=True, exist_ok=True)
    out = []
    if OUT_B.exists():
        target_plot(json.loads(OUT_B.read_text(encoding="utf-8")), FIG / "target_sweep.png")
        out.append("target_sweep.png")
    if OUT_C.exists():
        joints_plot(json.loads(OUT_C.read_text(encoding="utf-8")), FIG / "joints.png")
        out.append("joints.png")
    if OUT_D.exists():
        robust_plot(json.loads(OUT_D.read_text(encoding="utf-8")), FIG / "robust.png")
        out.append("robust.png")
    print("그림:", out)


if __name__ == "__main__":
    main()
