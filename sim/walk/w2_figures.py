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
BASE = {"B0": ("#898781", "B0 지금 걸음(ZMP 열린 루프, 평발)"), "B1": ("#52514e", "B1 ZMP 참조 따라 하기")}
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
                ax.text(0.034, ref, ref_text, fontsize=8.5, color=SUB, va="bottom", ha="left")   # 선이 시작하는 0.10 m/s 왼쪽의 빈 곳에(오른쪽 끝은 B2 선과 겹친다)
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
    fig.legend(h, lb, fontsize=8.5, frameon=False, loc="upper left", bbox_to_anchor=(0.045, 0.93), ncol=3)
    fig.suptitle(title, fontsize=12, color=INK, x=0.05, ha="left", y=0.985)
    if sub:
        fig.text(0.05, 0.02, sub, fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.04 if sub else 0, 1, 0.86))
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / f"{name}.png", dpi=170, facecolor=SURF)
    plt.close(fig)


def knee(title="지지 중간 무릎: 조건과 속도에 따라"):
    _panel_pair("midstance_knee_deg", "한발 지지 가운데의 무릎 굽힘 (°)", title, "knee", ref=10.0, ref_text="목표 10°",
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


# ---------------------------------------------------------------- 사람과 견주기
HUMAN = (  # 지표 키, 이름, 단위 배율, 사람 자료 키(W0 요약 — 같은 프루드 수), 문서 목표(아래·위, 없으면 None)
    ("step_length_L", "걸음 길이 ÷ L", 1.0, "step_length_L", (0.4, 0.6)),
    ("midstance_knee_deg", "지지 중간 무릎 (°)", 1.0, "midstance_knee_deg", (None, 10.0)),
    ("heel_strike_ratio", "뒤꿈치로 닿은 걸음 비율", 1.0, "heel_strike_ratio", (0.9, None)),
    ("toe_off_ratio", "앞꿈치로 떠난 걸음 비율", 1.0, "toe_off_ratio", (0.9, None)),
    ("sway", "옆 흔들림 (mm)", 1000.0, "sway_L", (None, 9.0)),
    ("fall_ratio", "낙하 비율", 1.0, "fall_ratio", None),
    ("double_support_ratio", "양발 지지 비율", 1.0, "double_support_ratio", None),
    ("clearance_pass", "발 여유 (mm)", 1000.0, "clearance_pass_L", (3.0, 6.0)),
)


def human(v="0.30", title=None):
    """명령 0.30 m/s(프루드 수 0.053)에서 조건마다 사람다움 지표 — 사람 자료(젊은 어른 24명의 가운데 값과 사분위 범위)와 문서 목표와 함께."""
    S = _summary()
    W0 = json.loads((ROOT / "docs" / "reports" / "walk_w0" / "summary.json").read_text(encoding="utf-8"))
    hu = W0["human"]["target"]["young"]
    L = walk.cfg()["robot"]["leg_m"]
    rows = [(c, f, g) for f in FOOT for c, g in _main_groups(S, f) if (c != "B0" or f == "flat") and v in S["groups"][g]["by_speed"]]
    fig, axes = plt.subplots(2, 4, figsize=(11.4, 5.6), facecolor=SURF)
    for ax, (key, name, sc, hk, target) in zip(axes.ravel(), HUMAN):
        _ax(ax)
        ax.grid(axis="y", visible=False)
        ax.grid(axis="x", color=GRID, lw=0.8)
        h = hu.get(hk)
        if h:
            k = L * 1000.0 if hk.endswith("_L") and sc == 1000.0 else 1.0     # ÷L로 적힌 사람 값을 로봇 크기 mm로
            ax.axvspan(h["q25"] * k, h["q75"] * k, color=MUTE, alpha=0.18, lw=0)
            ax.axvline(h["median"] * k, color=MUTE, lw=1.2)
        if target:
            for t in target:
                if t is not None:
                    ax.axvline(t, color=AXIS, lw=1.0, ls=(0, (2, 2)))
        ys, labels = [], []
        for i, (c, f, g) in enumerate(rows):
            a = S["groups"][g]["by_speed"].get(v) or {}
            y = len(rows) - 1 - i
            ys.append(y)
            labels.append(f"{c} {'평발' if f == 'flat' else '굴림 발'}")
            if key not in a:
                continue
            col = (COND.get(c) or BASE[c])[0]
            ax.errorbar(a[key][0] * sc, y, xerr=a[key][1] * sc, fmt="o", color=col, ms=6, mec=SURF, mew=1.2, elinewidth=1.4, capsize=0)
        ax.set_yticks(ys)
        ax.set_yticklabels(labels if ax in axes[:, 0] else [], fontsize=8.5, color=INK)
        ax.set_ylim(-0.7, len(rows) - 0.3)
        ax.set_title(name, fontsize=9.5, color=INK, loc="left")
    fig.suptitle(title or f"명령 {float(v):.2f} m/s에서 사람과 견주기", fontsize=12, color=INK, x=0.03, ha="left", y=0.985)
    fig.text(0.03, 0.02, "점 = 씨앗 평균, 가로 막대 = 씨앗 표준편차. 회색 띠와 선 = 사람(같은 프루드 수, 젊은 어른 24명의 사분위 범위와 가운데 값 — Fukuchi 2018). 점선 = 문서의 목표.",
             fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.045, 1, 0.94))
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / "human.png", dpi=170, facecolor=SURF)
    plt.close(fig)


# ---------------------------------------------------------------- 무작위 평가
def robust(title=None):
    from matplotlib.ticker import PercentFormatter
    S = _summary()
    R = S.get("robust") or {}
    ns = sorted({e["n"] for e in R.values()})
    title = title or f"무작위 {ns[0]:,}회: 밀기 세기마다 넘어진 비율" if ns else "무작위 실행: 밀기 세기마다 넘어진 비율"
    top = 0.0
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 4.1), sharey=True, facecolor=SURF)
    for ax, foot in zip(axes, FOOT):
        _ax(ax, xlabel="밀기 충격량 (N·s)", ylabel="넘어진 비율" if foot == "flat" else None)
        for c, g in _main_groups(S, foot):
            if g not in R:
                continue
            col, name = COND.get(c) or BASE[c]
            bins = R[g]["fell_by_push_ns"]
            xs = [0.5 * (float(k.split("~")[0]) + min(float(k.split("~")[1]), 1.2)) for k in bins]
            ys = [a / b if b else np.nan for a, b in bins.values()]
            ok = [i for i, (a, b) in enumerate(bins.values()) if b >= 10]
            top = max([top] + [ys[i] for i in ok])
            ax.plot([xs[i] for i in ok], [ys[i] for i in ok], color=col, lw=2, marker="o", ms=5.5, mec=SURF, mew=1.2, label=f"{name} (모두 {R[g]['fell']}/{R[g]['n']})",
                    ls=(0, (4, 2)) if c in BASE else "-", solid_capstyle="round")
        ax.set_title(FOOT[foot], fontsize=10, color=INK, loc="left")
        ax.legend(fontsize=8, frameon=False, loc="upper left")
    ymax = max(0.10, 1.6 * top)                              # 넘어짐이 적으면 0~10%로 넓혀 본다(0~100%로 두면 선이 바닥에 붙는다). 범례 자리만큼 위를 비운다
    for ax in axes:
        ax.set_ylim(-0.02 * ymax, ymax)
        ax.yaxis.set_major_formatter(PercentFormatter(1.0, decimals=0))
    fig.suptitle(title, fontsize=12, color=INK, x=0.05, ha="left", y=0.985)
    fig.text(0.05, 0.02, "판정 모델. 한 번 = 속도 단계 셋(6초씩) + 밀기 한 번(아무 방향) + 무작위화(마찰·질량·서보 세기·전압·지연·백래시).", fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.045, 1, 0.93))
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / "robust.png", dpi=170, facecolor=SURF)
    plt.close(fig)


# ---------------------------------------------------------------- 가설 H5·H3
def _variants(S, base: str, tags: dict) -> list:
    """[(값, 묶음 이름)] — base(변형 없는 묶음)와 base_<태그>들을 값 순서로."""
    out = [(v, base if t is None else f"{base}_{t}") for v, t in tags.items()]
    return sorted((v, g) for v, g in out if g in S["groups"])


def h5(base="B3_flat_R3", speeds=("0.15", "0.25"), title="H5: 고관절 롤 토크 한계를 낮추면 몸통이 더 기우나"):
    """고관절 롤 한계 0.6·0.8·1.0배(조건 B3 — 옆 방향 보상 없음)에서 몸통 좌우 기울기 진폭과 옆 흔들림."""
    S = _summary()
    vs = _variants(S, base, {1.0: None, 0.8: "h5x08", 0.6: "h5x06"})
    fig, axes = plt.subplots(1, 2, figsize=(8.6, 3.9), facecolor=SURF)
    for ax, (key, name, sc) in zip(axes, (("trunk_roll_amp_deg", "몸통 좌우 기울기 진폭 (°)", 1.0), ("sway", "무게중심 옆 흔들림 (mm)", 1000.0))):
        _ax(ax, xlabel="고관절 롤 토크 한계 (지금의 몇 배)", ylabel=name)
        for col, v in zip((C1, C2, C3), speeds):
            pts = [(x, S["groups"][g]["by_speed"].get(v, {}).get(key)) for x, g in vs]
            pts = [(x, y) for x, y in pts if y]
            if not pts:
                continue
            ax.errorbar([x for x, _ in pts], [y[0] * sc for _, y in pts], yerr=[y[1] * sc for _, y in pts], color=col, lw=2, marker="o", ms=5.5, mec=SURF, mew=1.2,
                        elinewidth=1.2, label=f"명령 {float(v):.2f} m/s", solid_capstyle="round")
        ax.set_xticks([x for x, _ in vs])
        ax.set_ylim(bottom=0)
    axes[0].legend(fontsize=8.5, frameon=False, loc="upper right")
    fig.suptitle(title, fontsize=12, color=INK, x=0.05, ha="left", y=0.985)
    fig.text(0.05, 0.02, "점 = 씨앗 평균, 세로 막대 = 씨앗 표준편차. 판정 모델, 무작위화 없음.", fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.045, 1, 0.93))
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / "h5.png", dpi=170, facecolor=SURF)
    plt.close(fig)


def h3(base="B4_rocker_R3", speeds=("0.30", "0.40"), title="H3: 낙하 보상을 키우면 낙하 비율 · 이동 비용 · 밀림 회복이 어떻게 바뀌나"):
    """낙하 보상 가중치 −1·0·+1(조건 B4 굴림 발)에서 실제 낙하 비율, 이동 비용(CoT), 밀림 회복 — 칸 셋, 가로축은 모두 가중치.
    (낙하 비율을 가로축에 두면 0.30 m/s 아래에서는 세 변형이 모두 0 근처라 점이 겹친다 — 낙하 비율이 갈리는 것은 0.40 m/s부터다.)"""
    S = _summary()
    vs = _variants(S, base, {0.0: None, 1.0: "h3p1", -1.0: "h3m1"})
    ticks = [w for w, _ in vs]
    fig, axes = plt.subplots(1, 3, figsize=(11.6, 3.9), facecolor=SURF)
    for ax, (key, name) in zip(axes[:2], (("fall_ratio", "낙하 비율 (포획점이 지지 영역 앞에 있는 시간)"), ("cot", "이동 비용 (전기 에너지 ÷ m·g·거리)"))):
        _ax(ax, xlabel="낙하 보상 가중치", ylabel=name)
        for col, v in zip((C1, C2, C3), speeds):
            pts = [(w, S["groups"][g]["by_speed"].get(v, {}).get(key)) for w, g in vs]
            pts = [(w, y) for w, y in pts if y]
            if pts:
                ax.errorbar([w for w, _ in pts], [y[0] for _, y in pts], yerr=[y[1] for _, y in pts], color=col, lw=2, marker="o", ms=5.5, mec=SURF, mew=1.2,
                            elinewidth=1.2, label=f"명령 {float(v):.2f} m/s", solid_capstyle="round")
    axes[0].legend(fontsize=8.5, frameon=False, loc="upper left")
    _ax(axes[2], xlabel="낙하 보상 가중치", ylabel="걷는 중 버티는 충격량 (N·s, 가장 불리한 때)")
    P = S.get("push") or {}
    for mk, ds, name in (("o", ("front",), "앞으로 밀림"), ("s", ("back",), "뒤로 밀림"), ("^", ("left", "right"), "옆으로 밀림")):      # 색은 속도에만 쓴다 — 방향은 표식과 줄 끝 이름으로
        pts = [(w, float(np.mean([P[g][d][0] for d in ds]))) for w, g in vs if g in P and all(d in P[g] for d in ds)]
        if pts:
            axes[2].plot([q[0] for q in pts], [q[1] for q in pts], color=MUTE, lw=2, marker=mk, ms=6, mec=SURF, mew=1.2, solid_capstyle="round")
            axes[2].annotate(name, pts[-1], xytext=(9, 0), textcoords="offset points", fontsize=8.5, color=INK, va="center")
    axes[2].set_ylim(bottom=0)
    for ax in axes:
        ax.set_xticks(ticks)
        ax.set_xticklabels(["0 (기본)" if not w else f"{w:+.0f}".replace("-", "−") for w in ticks])
        ax.set_xlim(min(ticks) - 0.25, max(ticks) + (1.05 if ax is axes[2] else 0.25))
    fig.suptitle(title, fontsize=12, color=INK, x=0.04, ha="left", y=0.985)
    fig.text(0.04, 0.02, "점 = 씨앗 평균(기본 5개, ±1은 3개씩), 세로 막대 = 씨앗 표준편차. 판정 모델, 무작위화 없음. 밀림 회복은 씨앗 평균.", fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.045, 1, 0.93))
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / "h3.png", dpi=170, facecolor=SURF)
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
    broken = []
    for ax, foot in zip(axes, FOOT):
        _ax(ax, xlabel="정책 갱신 횟수", ylabel="속도 추종 보상 (초당)" if foot == "flat" else None)
        by = {}
        for p in sorted(RL.glob("*.log")):
            m = re.fullmatch(pattern, p.name)
            if not m or m.group(2) != foot:
                continue
            d = read_log(p)
            if len(d["it"]) <= 20:
                continue
            if d["it"][0] != 0 or (np.diff(d["it"]) != 1).any():     # 번호가 끊긴 기록(겹쳐 시작해 앞부분이 덮어써진 실행 — 결정 104번)은 그리지 않는다
                broken.append(f"{m.group(1)} {FOOT[foot].split(' (')[0]} 씨앗 {m.group(3)}")
                continue
            by.setdefault(m.group(1), []).append(d)
        for c in ("B1", "B2", "B3", "B4", "B5"):
            if c not in by:
                continue
            col, name = COND.get(c) or BASE[c]
            longest = max(len(d["it"]) for d in by[c])
            by[c] = [d for d in by[c] if len(d["it"]) >= 0.99 * longest]   # 아직 도는 실행은 끝난 실행이 있으면 뺀다(가장 짧은 것에 맞춰 선이 잘리지 않게)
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
    fig.text(0.05, 0.02, "선 = 씨앗 평균, 띠 = 씨앗 최소~최대. 세로 선에서 명령 속도 범위가 넓어진다(교육 과정)."
             + (f" 기록이 끊긴 실행은 뺐다({', '.join(broken)})." if broken else ""), fontsize=8.5, color=SUB)
    fig.tight_layout(rect=(0, 0.04, 1, 0.82))
    FIG.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG / "learning.png", dpi=170, facecolor=SURF)
    plt.close(fig)


if __name__ == "__main__":
    import argparse
    from pathlib import Path
    ap = argparse.ArgumentParser()
    ap.add_argument("which", nargs="*", default=["knee", "swing_knee", "speed", "human", "robust", "h5", "h3", "learning"])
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
