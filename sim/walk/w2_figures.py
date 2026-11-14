"""W2 보고서 그림 — docs/reports/walk_w2/summary.json(python -m sim.walk.w2 summary)과 학습 기록(out/rl/*.log)에서.

    python -m sim.walk.w2_figures     # docs/reports/walk_w2/{knee,speed,human,learning,robust,h3,h5}.png

색은 검증된 기본 팔레트의 범주 순서 1~4(조건 B2~B5 — 파랑·주황·청록·노랑), 기준선(B0·B1)은 회색. 발(평발·굴림 발)은 칸을 나눈다.
"""
from __future__ import annotations

import json
import re

import numpy as np

from cad import ROOT
from cad.figures import plt
from sim import walk
from sim.walk.w0_figures import AXIS, C1, C2, C3, C4, GRID, INK, MUTE, SUB, SURF, _ax

OUT = ROOT / "out" / "reports"
RL = ROOT / "out" / "rl"
FIG = ROOT / "docs" / "reports" / "walk_w2"
COND = {"B2": (C1, "B2 과제 + 효율·안전, 서보 속도 한계 없음"), "B3": (C2, "B3 = B2 + 정확한 속도-토크 한계"), "B4": (C3, "B4 = B3 + 포획 구조 + 옆 방향"),
        "B5": (C4, "B5 = B4 + 낙하 모양")}
BASE = {"B0": ("#898781", "B0 지금 걸음(ZMP 열린 루프)"), "B1": ("#52514e", "B1 ZMP 참조 따라 하기")}
FOOT = {"flat": "평발 (지금 발)", "rocker": "굴림 발 (후보)"}


SUMMARY = None                     # 다른 요약 파일로 그려 볼 때(시험) 경로를 넣는다


def _summary() -> dict:
    return json.loads((SUMMARY or FIG / "summary.json").read_text(encoding="utf-8"))


def _series(S, g, key):
    """묶음 g의 속도마다 (속도, 평균, 표준편차) — 지표가 있는 속도만."""
    out = []
    for v, a in sorted(S["groups"][g]["by_speed"].items(), key=lambda x: float(x[0])):
        if key in a:
            out.append((float(v), a[key][0], a[key][1]))
    return np.array(out) if out else np.zeros((0, 3))


MATCH = r"_[A-Z]\d"                # 본 묶음 이름의 꼬리(서보 구성). 시험 묶음을 그릴 때는 r"_[A-Z]\d_try14"처럼 바꾼다


def _main_groups(S, foot):
    """발 하나의 (조건, 묶음 이름) — 변형(태그)이 없는 본 묶음과 기준선. B0(지금 걸음)은 평발뿐이라 두 칸에 같이 그린다."""
    out = []
    for c in ("B0", "B1", "B2", "B3", "B4", "B5"):
        for g, e in S["groups"].items():
            if c == "B0" and e["cond"] == "B0" and g.endswith("sysid"):
                out.append((c, g))
            elif e["cond"] == c and e["foot"] == foot and re.fullmatch(rf"{c}_{foot}{MATCH}", g):
                out.append((c, g))
    return out


def _lines(ax, S, foot, key, scale=1.0, band=True):
    for c, g in _main_groups(S, foot):
        col, name = COND.get(c) or BASE[c]
        d = _series(S, g, key)
        if not len(d):
            continue
        base = c in BASE
        ax.plot(d[:, 0], d[:, 1] * scale, color=col, lw=1.5 if base else 2, ls=(0, (4, 2)) if base else "-", marker="o", ms=4 if base else 5.5, mec=SURF, mew=1.2,
                label=name, solid_capstyle="round", zorder=2 if base else 3)
        if band and not base:
            ax.fill_between(d[:, 0], (d[:, 1] - d[:, 2]) * scale, (d[:, 1] + d[:, 2]) * scale, color=col, alpha=0.13, lw=0)


def _panel_pair(key, ylabel, title, name, scale=1.0, ref=None, ref_text=None, ylim=None, sub=None):
    S = _summary()
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.3), sharey=True, facecolor=SURF)
    for ax, foot in zip(axes, FOOT):
        _ax(ax, xlabel="명령 속도 (m/s)", ylabel=ylabel if foot == "flat" else None)
        _lines(ax, S, foot, key, scale)
        if ref is not None:
            ax.axhline(ref, color=AXIS, lw=1.0)
            if ref_text and foot == "flat":
                ax.text(0.455, ref, ref_text, fontsize=8.5, color=SUB, va="bottom", ha="right")
        ax.set_title(FOOT[foot], fontsize=10, color=INK, loc="left")
        ax.set_xlim(0.03, 0.47)
        if ylim:
            ax.set_ylim(*ylim)
    h, lb = axes[0].get_legend_handles_labels()
    h2, lb2 = axes[1].get_legend_handles_labels()
    for a, b in zip(h2, lb2):
        if b not in lb:
            h.append(a)
            lb.append(b)
    fig.legend(h, lb, fontsize=8.5, frameon=False, loc="upper left", bbox_to_anchor=(0.045, 0.905), ncol=3)
    fig.suptitle(title, fontsize=12, color=INK, x=0.05, ha="left", y=0.985)
    if sub:
        fig.text(0.05, 0.02, sub, fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.04 if sub else 0, 1, 0.82))
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / f"{name}.png", dpi=170, facecolor=SURF)
    plt.close(fig)


def knee(title="지지 중간 무릎: 조건과 속도에 따라"):
    _panel_pair("midstance_knee_deg", "한발 지지 가운데의 무릎 굽힘 (°)", title, "knee", ref=10.0, ref_text="문서 목표 10° 이하",
                sub="점 = 씨앗 평균(넘어지지 않은 실행), 띠 = 씨앗 표준편차. 판정 모델, 무작위화 없음.")


def swing_knee(title="휘두르는 무릎 꼭대기: 조건과 속도에 따라"):
    _panel_pair("swing_knee_peak_deg", "휘두르는 동안 무릎 굽힘의 최대 (°)", title, "swing_knee", sub="점 = 씨앗 평균, 띠 = 씨앗 표준편차. 판정 모델, 무작위화 없음.")


def speed(title="명령한 속도와 실제 속도"):
    S = _summary()
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.3), sharey=True, facecolor=SURF)
    for ax, foot in zip(axes, FOOT):
        _ax(ax, xlabel="명령 속도 (m/s)", ylabel="실제 속도 (m/s)" if foot == "flat" else None)
        ax.plot([0.03, 0.47], [0.03, 0.47], color=AXIS, lw=1.0)
        _lines(ax, S, foot, "speed")
        ax.set_title(FOOT[foot], fontsize=10, color=INK, loc="left")
        ax.set_xlim(0.03, 0.47)
        ax.set_ylim(0.0, 0.47)
    axes[0].text(0.44, 0.452, "명령 = 실제", fontsize=8.5, color=SUB, ha="right", va="bottom", rotation=0)
    h, lb = axes[0].get_legend_handles_labels()
    h2, lb2 = axes[1].get_legend_handles_labels()
    for a, b in zip(h2, lb2):
        if b not in lb:
            h.append(a)
            lb.append(b)
    fig.legend(h, lb, fontsize=8.5, frameon=False, loc="upper left", bbox_to_anchor=(0.045, 0.905), ncol=3)
    fig.suptitle(title, fontsize=12, color=INK, x=0.05, ha="left", y=0.985)
    fig.text(0.05, 0.02, "점 = 씨앗 평균(넘어지지 않은 실행만). 판정 모델, 무작위화 없음.", fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.04, 1, 0.82))
    fig.savefig(FIG / "speed.png", dpi=170, facecolor=SURF)
    plt.close(fig)


# ---------------------------------------------------------------- 학습 곡선
def read_log(path) -> dict:
    """학습 기록에서 갱신마다 값: 번호, 속도 추종 보상, 걸음 박자 보상, 평균 속도, 걸음 길이(벌 걸음 수)."""
    s = path.read_text(encoding="utf-8", errors="replace")
    out = {"it": [], "track": [], "clock": [], "len": []}
    for b in s.split("Learning iteration")[1:]:
        m = re.match(r"\s*(\d+)/", b)
        if not m:
            continue
        g = lambda k: (re.search(re.escape(k) + r":\s*(-?[\d.]+)", b) or [None, "nan"])[1]
        out["it"].append(int(m.group(1)))
        out["track"].append(float(g("Episode_Reward/track_lin_vel")))
        out["clock"].append(float(g("Episode_Reward/gait_clock")))
        out["len"].append(float(g("Mean episode length")))
    return {k: np.array(v) for k, v in out.items()}


def learning(pattern=r"(B\d)_(flat|rocker)_R3_s(\d+)\.log", title="학습 곡선: 속도 추종 보상(가장 높으면 3.0)"):
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.1), sharey=True, facecolor=SURF)
    C = walk.cfg()["rl"]["command"]["stages"]
    for ax, foot in zip(axes, FOOT):
        _ax(ax, xlabel="정책 갱신 횟수", ylabel="속도 추종 보상 (초당)" if foot == "flat" else None)
        by = {}
        for p in sorted(RL.glob("*.log")):
            m = re.fullmatch(pattern, p.name)
            if not m or m.group(2) != foot:
                continue
            d = read_log(p)
            if len(d["it"]) > 20:
                by.setdefault(m.group(1), []).append(d)
        for c in ("B1", "B2", "B3", "B4", "B5"):
            if c not in by:
                continue
            col, name = COND.get(c) or BASE[c]
            n = min(len(d["it"]) for d in by[c])
            y = np.array([d["track"][:n] for d in by[c]])
            k = max(1, n // 200)
            sm = lambda a: np.convolve(a, np.ones(k) / k, mode="valid")
            x = sm(by[c][0]["it"][:n].astype(float))
            ax.plot(x, sm(y.mean(axis=0)), color=col, lw=2, label=name, ls=(0, (4, 2)) if c in BASE else "-", solid_capstyle="round")
            if len(by[c]) > 1:
                ax.fill_between(x, sm(y.min(axis=0)), sm(y.max(axis=0)), color=col, alpha=0.13, lw=0)
        for st in C[1:]:
            ax.axvline(st["iter"], color=GRID, lw=1.0)
            ax.text(st["iter"], 0.05, f" 명령 ≤ {st['vx'][1]:.2f}", fontsize=8, color=MUTE, va="bottom")
        ax.set_title(FOOT[foot], fontsize=10, color=INK, loc="left")
        ax.set_ylim(0, 3.05)
    h, lb = axes[0].get_legend_handles_labels()
    fig.legend(h, lb, fontsize=8.5, frameon=False, loc="upper left", bbox_to_anchor=(0.045, 0.9), ncol=3)
    fig.suptitle(title, fontsize=12, color=INK, x=0.05, ha="left", y=0.985)
    fig.text(0.05, 0.02, "선 = 씨앗 평균, 띠 = 씨앗 최소~최대. 세로 선에서 명령 속도 범위가 넓어진다(교육 과정).", fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.04, 1, 0.82))
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / "learning.png", dpi=170, facecolor=SURF)
    plt.close(fig)


if __name__ == "__main__":
    import argparse
    from pathlib import Path
    ap = argparse.ArgumentParser()
    ap.add_argument("which", nargs="*", default=["knee", "swing_knee", "speed", "learning"])
    ap.add_argument("--summary", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--match", default=None)
    a = ap.parse_args()
    if a.summary:
        SUMMARY = Path(a.summary)
    if a.out:
        FIG = Path(a.out)
    if a.match:
        MATCH = a.match
    for w in a.which:
        globals()[w]()
    print(f"→ {FIG}")
