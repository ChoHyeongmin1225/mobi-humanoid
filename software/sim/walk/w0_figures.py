"""W0 보고서 그림 — out/reports/walk_w0_*.json에서(sweep·h1·baseline·budget·human을 돌린 뒤).

    python -m sim.walk.w0_figures     # docs/reports/walk_w0/{sweep,budget,knee,human}.png

색은 검증된 기본 팔레트의 범주 순서 1~4(파랑·주황·청록·노랑 — 4개라 선 끝에 이름을 직접 단다), 글자는 잉크 색.
"""
from __future__ import annotations

import json
import math

import numpy as np

from cad import ROOT
from cad.figures import plt
from sim import walk
from sim.walk import budget as B

OUT = ROOT / "out" / "reports"
FIG = ROOT / "docs" / "reports" / "walk_w0"
SURF, INK, SUB, MUTE, GRID, AXIS = "#fcfcfb", "#0b0b0b", "#52514e", "#898781", "#e1e0d9", "#c3c2b7"
C1, C2, C3, C4 = "#2a78d6", "#eb6834", "#1baf7a", "#eda100"
GRAV = 9.81


def _ax(ax, xlabel=None, ylabel=None):
    ax.set_facecolor(SURF)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    for sp in ("left", "bottom"):
        ax.spines[sp].set_color(AXIS)
    ax.tick_params(colors=MUTE, labelsize=8.5, length=3)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    if xlabel:
        ax.set_xlabel(xlabel, fontsize=9.5, color=SUB)
    if ylabel:
        ax.set_ylabel(ylabel, fontsize=9.5, color=SUB)


def _end_label(ax, x, y, text, dy=0.0):
    ax.annotate(text, (x, y), xytext=(6, dy), textcoords="offset points", fontsize=8.5, color=INK, va="center")


def sweep():
    h = json.loads((OUT / "walk_w0_h1.json").read_text())
    rows = [r for r in h["rows"] if r["n_walked"]]
    vx = [r["vx"] for r in rows]
    series = [("hip_pitch", "swing", "휘두르는 고관절 피치", C1), ("knee", "swing", "휘두르는 무릎", C2),
              ("ankle_pitch", "swing", "휘두르는 발목 피치", C3), ("hip_pitch", "stance", "디딘 고관절 피치", MUTE), ("knee", "stance", "디딘 무릎", C4)]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.6, 6.4), height_ratios=[3, 1.25], sharex=True, facecolor=SURF)
    _ax(a1, ylabel="쓰임 = |속도| ÷ 무부하 속도 + |토크| ÷ 스톨 (1이면 한계)")
    a1.axhline(1.0, color=AXIS, lw=1.0)
    a1.text(0.258, 1.012, "서보 속도-토크 한계", fontsize=8.5, color=SUB, va="bottom", ha="right")
    for j, ph, name, col in series:
        y = [r["best"]["use"][j][ph]["use_max"] for r in rows]
        a1.plot(vx, y, color=col, lw=2, marker="o", ms=5.5, mec=SURF, mew=1.2, label=name, solid_capstyle="round")
    a1.annotate("0.16 m/s에서 먼저 한계", (0.16, 1.0), xytext=(0.118, 1.055), fontsize=8.5, color=INK, arrowprops={"arrowstyle": "-", "color": MUTE, "lw": 0.8})
    a1.annotate("0.18 m/s에서 무릎과 발목도 한계", (0.18, 1.0), xytext=(0.188, 0.93), fontsize=8.5, color=INK, va="center")
    a1.set_ylim(0.15, 1.1)
    a1.set_xlim(0.04, 0.262)
    a1.legend(fontsize=8.5, frameon=False, loc="center right", bbox_to_anchor=(1.0, 0.45), title="0.16 m/s에서 큰 순서", title_fontsize=8.5)
    a1.set_title("지금 걸음은 0.16 m/s부터 휘두르는 고관절 피치가 먼저 막힌다", fontsize=12, color=INK, loc="left", pad=22)
    a1.text(0.0, 1.035, "속도마다 속도 여유가 가장 큰 걸음새의 관절·구간별 쓰임 최대 · R3, 10.2 V, 이름값 모델", transform=a1.transAxes, fontsize=8.5, color=SUB)
    _ax(a2, xlabel="명령 속도 (m/s)", ylabel="걸은 걸음새 수")
    allv = [r["vx"] for r in h["rows"]]
    w = 0.0075
    a2.bar([v - w / 2 - 0.0005 for v in allv], [r["n_walked"] for r in h["rows"]], width=w, color=MUTE, label="걸음(넘어지지 않고 계획의 90% 넘게 감)")
    a2.bar([v + w / 2 + 0.0005 for v in allv], [r.get("n_clean", 0) for r in h["rows"]], width=w, color=SUB, label="그중 포화 없이")
    a2.legend(fontsize=8.5, frameon=False, loc="upper right")
    a2.text(0.20, 28, "0.20부터 432개 모두 넘어짐", fontsize=8.5, color=INK)
    a2.set_xticks(allv[::1])
    a2.set_xticklabels([f"{v:.2f}" for v in allv], fontsize=7.5)
    fig.tight_layout()
    fig.savefig(FIG / "sweep.png", dpi=170, facecolor=SURF)
    plt.close(fig)


def budget():
    C = walk.cfg()
    rows = json.loads((OUT / "walk_w0_budget.json").read_text())["rows"]
    lo, hi = C["budget"]["human_k"]
    vs = sorted({r["v"] for r in rows})

    def curve(fam, opt, c=0.006):
        out = []
        for v in vs:
            u = [r["core"][opt][0] for r in rows if r["fam"] == fam and r["ok"] and not r["over"] and r["v"] == v and abs(r["c"] - c) < 1e-9
                 and lo - 1e-9 <= r["k"] <= hi + 1e-9]
            out.append(min(u) if u else np.nan)
        return np.array(out)
    series = [("crouch", "R3", "웅크린 걸음 · 지금 서보", C1), ("roll", "R3", "굴림 발 + 편 무릎 · 지금 서보", C2),
              ("roll", "W2", "굴림 발 + 편 무릎 · 고관절 피치·무릎 W150", C3), ("crouch", "W3", "웅크린 걸음 · 고관절 피치·무릎·발목 피치 W150", C4)]
    fig, ax = plt.subplots(figsize=(7.6, 4.6), facecolor=SURF)
    _ax(ax, xlabel="속도 (m/s)", ylabel="가장 나은 기준 동작의 쓰임 최대 (1이면 한계)")
    ax.axhline(1.0, color=AXIS, lw=1.0)
    ax.text(0.102, 1.015, "서보 속도-토크 한계", fontsize=8.5, color=SUB, va="bottom")
    for fam, opt, name, col in series:
        y = curve(fam, opt)
        ax.plot(vs, y, color=col, lw=2, label=name, solid_capstyle="round")
        k = int(np.nanargmax(np.where(y <= 1.0, np.array(vs), -1)))        # 한계 안의 가장 빠른 속도
        ax.plot([vs[k]], [y[k]], "o", color=col, ms=8, mec=SURF, mew=2)
        ax.annotate(f"{vs[k]:.2f}", (vs[k], y[k]), xytext=(0, -13), textcoords="offset points", fontsize=8.5, color=INK, ha="center")
    ax.set_xlim(0.10, 0.44)
    ax.set_ylim(0.4, 1.6)
    ax.legend(fontsize=8.5, frameon=False, loc="upper left", bbox_to_anchor=(0.0, 0.94))
    ax.set_title("굴림 발 + 편 무릎은 한발 지지 구간 기준 0.30 m/s, 웅크린 걸음은 0.16 m/s에서 막힌다", fontsize=11.5, color=INK, loc="left", pad=22)
    ax.text(0.0, 1.035, "속도 예산(기준 동작의 역동역학, 한발 지지 가운데만) · 발 여유 6 mm · 걸음 길이는 사람 기준의 0.8~1.25배 · 10.2 V", transform=ax.transAxes,
            fontsize=8.5, color=SUB)
    fig.tight_layout()
    fig.savefig(FIG / "budget.png", dpi=170, facecolor=SURF)
    plt.close(fig)


def knee():
    P = walk.robot_params()
    a, b = float(P.leg.thigh), float(P.leg.shin)
    phi = np.radians(np.linspace(0, 60, 241))
    ell = np.sqrt(a * a + b * b + 2 * a * b * np.cos(phi))
    short = (a + b) - ell
    fig, ax = plt.subplots(figsize=(7.6, 4.2), facecolor=SURF)
    _ax(ax, xlabel="다리(고관절 피치 축 ~ 발목 축)가 다 편 길이 133 mm보다 줄어든 양 (mm)", ylabel="무릎 굽힘 (°)")
    ax.plot(short, np.degrees(phi), color=C1, lw=2, solid_capstyle="round")
    for deg, dy in ((5, -3), (10, -5), (20, -10), (35, -12), (50, -12)):
        s_ = (a + b) - math.sqrt(a * a + b * b + 2 * a * b * math.cos(math.radians(deg)))
        slope = math.degrees((a + b - s_) / (a * b * math.sin(math.radians(deg))))       # ° / mm
        ax.plot([s_], [deg], "o", color=C1, ms=8, mec=SURF, mew=2)
        ax.annotate(f"{deg}° — {s_:.1f} mm, 여기서 1 mm에 {slope:.0f}°", (s_, deg), xytext=(11, dy), textcoords="offset points", fontsize=8.5, color=INK, va="center")
    ax.set_xlim(-0.3, 17)
    ax.set_ylim(0, 62)
    ax.set_title("거의 편 다리는 길이 1 mm에 무릎 20°가 걸려 있다", fontsize=12, color=INK, loc="left", pad=22)
    ax.text(0.0, 1.035, "허벅지 61 mm, 정강이 72 mm · 다리 길이가 초당 18 mm만 바뀌어도 무릎 5°에서는 서보 무부하 속도(6.2 rad/s)를 넘는다", transform=ax.transAxes,
            fontsize=8.5, color=SUB)
    fig.tight_layout()
    fig.savefig(FIG / "knee.png", dpi=170, facecolor=SURF)
    plt.close(fig)


def human():
    C = walk.cfg()
    res = json.loads((OUT / "walk_w0_human.json").read_text())["trials"]
    base = json.loads((OUT / "walk_w0_baseline.json").read_text())
    L = C["robot"]["leg_m"]
    panels = [("fall_ratio", "낙하 비율 (포획점이 지지 영역 앞에 있는 시간)", 1.0), ("midstance_knee_deg", "한발 지지 중간 무릎 굽힘 (°)", 1.0),
              ("sway_L", "옆 흔들림 ÷ 다리 길이 (한쪽)", 1.0), ("step_length_L", "걸음 길이 ÷ 다리 길이", 1.0)]
    fig, axes = plt.subplots(2, 2, figsize=(8.4, 6.2), facecolor=SURF)
    for ax, (key, name, _s) in zip(axes.ravel(), panels):
        _ax(ax, xlabel="프루드 수 v²/(gL)")
        xs, med, q1, q3 = [], [], [], []
        for tr in ("T01", "T02", "T03", "T04", "T05", "T06"):
            rs = [r for r in res if r.get("ok") and r["group"] == "Young" and r["trial"] == tr and r["m"].get(key) is not None]
            if len(rs) < 8:
                continue
            xs.append(float(np.median([r["froude_belt"] for r in rs])))
            q = np.percentile([r["m"][key] for r in rs], [25, 50, 75])
            q1.append(q[0]); med.append(q[1]); q3.append(q[2])
        ax.errorbar(xs, med, yerr=[np.array(med) - np.array(q1), np.array(q3) - np.array(med)], color=C1, lw=2, marker="o", ms=6, mec=SURF, mew=1.5,
                    elinewidth=1.2, capsize=2.5, label="사람(젊은 어른 24명) 가운데 값과 사분위")
        robot = [(b["m"]["froude"], b["m"][key]) for k, b in base.items() if k in ("fwd_10", "sweep_14", "sweep_18") and b.get("m") and b["m"].get(key) is not None]
        ax.plot([p[0] for p in robot], [p[1] for p in robot], "s", color=C2, ms=7, mec=SURF, mew=1.5, label="지금 로봇(0.10 · 0.14 · 0.18 m/s)")
        for v, nm in ((C["targets"]["speed"], "목표 0.30"),):
            fr = v * v / (GRAV * L)
            ax.axvline(fr, color=AXIS, lw=1.0)
            ax.text(fr, ax.get_ylim()[1], f" {nm} m/s", fontsize=8, color=SUB, va="top")
        ax.set_title(name, fontsize=9.5, color=INK, loc="left")
        ax.set_xlim(0, 0.27)
    h, lb = axes[0, 0].get_legend_handles_labels()
    fig.legend(h, lb, fontsize=8.5, frameon=False, loc="upper left", bbox_to_anchor=(0.06, 0.945), ncol=2)
    fig.suptitle("같은 프루드 수의 사람은 절반의 시간을 '낙하' 상태로 걷고, 지금 로봇은 0이다", fontsize=12, color=INK, x=0.065, ha="left", y=0.985)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(FIG / "human.png", dpi=170, facecolor=SURF)
    plt.close(fig)


def main():
    FIG.mkdir(parents=True, exist_ok=True)
    sweep()
    budget()
    knee()
    human()
    print(f"→ {FIG}")


if __name__ == "__main__":
    main()
