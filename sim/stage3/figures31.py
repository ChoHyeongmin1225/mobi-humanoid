"""단계 3.1 그림 — out/reports/stage31.json에서(python -m sim.stage3.gate31 gate 다음에).

    python -m sim.stage3.figures31     # docs/reports/stage31/{options,value,currents}.png
"""
from __future__ import annotations

import json

import numpy as np

from cad import ROOT
from cad.figures import plt
from sim.stage3.gate31 import OPTIONS, OUT

FIG = ROOT / "docs" / "reports" / "stage31"
INK, MUTE, GRID, CRIT = "#0b0b0b", "#52514e", "#e8e7e2", "#d03b3b"
SLOT = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#6250d6"]      # 범주 순서(검증된 기본 팔레트)
GROUPS = [("hip_yaw", "고관절 요"), ("hip_roll", "고관절 롤"), ("hip_pitch", "고관절 피치"), ("knee", "무릎"),
          ("ankle_pitch", "발목 피치"), ("ankle_roll", "발목 롤")]
SCEN = [("fwd_10", "보행 0.10 m/s(게이트)"), ("side_40", "옆걸음 40 mm(게이트)"), ("fwd_15", "보행 0.15 m/s(목표)")]


def ratio(r, g):
    js = [v for j, v in r["joints"].items() if j[2:] == g]
    return max(max(v["peak"] / v["peak_lim"], v["rms"] / v["rms_lim"]) for v in js)


NOTE31 = ("열 머리: 안, 서보 20개 값, 무작위 64벌 중 넘어지지 않은 수. 1 넘으면 ×. A XL430, B XL430 + 롤 2:1, C·C2 ST3215 계열, "
          "R1·R2 XM430(참고). 감속 관절은 서보 축 토크.")


def options_matrix(R, path, options=OPTIONS, note=NOTE31, scens=SCEN):
    O = R["options"]
    n = R["n_random"]
    fig, axes = plt.subplots(1, len(scens), figsize=(19 if len(options) > 4 else 15, 5.4), sharey=True)
    for ax, (scen, title) in zip(axes, scens):
        M = np.full((len(GROUPS), len(options)), np.nan)
        Mr = np.full_like(M, np.nan)
        heads = []
        for c, o in enumerate(options):
            r = O[o]["walk"].get(scen)
            runs = [x for x in O[o]["random"].get(scen, []) if x.get("ok")]
            surv = len(runs)
            if r and r.get("ok"):
                for k, (g, _) in enumerate(GROUPS):
                    M[k, c] = ratio(r, g)
                    if runs:
                        Mr[k, c] = max(ratio(x, g) for x in runs)
            cost = (r or {}).get("cost", 0)
            heads.append(f"{o}\n${cost:.0f}\n{surv}/{n}")
        ax.imshow(np.clip(M, 0, 1), cmap="Blues", vmin=0, vmax=1.6, aspect="auto")
        for k in range(M.shape[0]):
            for c in range(M.shape[1]):
                x, xr = M[k, c], Mr[k, c]
                if np.isnan(x):
                    ax.text(c, k, "넘어짐", ha="center", va="center", fontsize=8, color=CRIT)
                    continue
                bad = x > 1.0
                ax.text(c, k - 0.12, f"{x:.2f}" + (" ×" if bad else ""), ha="center", va="center", fontsize=8.5,
                        color=CRIT if bad else INK, fontweight="bold" if bad else "normal")
                if not np.isnan(xr):
                    ax.text(c, k + 0.25, f"무작위 {xr:.2f}", ha="center", va="center", fontsize=6.8,
                            color=CRIT if xr > 1 else MUTE)
                if bad:
                    ax.add_patch(plt.Rectangle((c - 0.5, k - 0.5), 1, 1, fill=False, ec=CRIT, lw=1.4))
        ax.set_xticks(range(len(options)), heads, fontsize=8.5)
        ax.xaxis.tick_top()
        ax.set_yticks(range(len(GROUPS)), [g for _, g in GROUPS], fontsize=9.5)
        ax.set_title(title, fontsize=11, pad=46)
        ax.tick_params(length=0)
        for s in ax.spines.values():
            s.set_visible(False)
    fig.suptitle("안별 관절 묶음 max(순간 ÷ 10.2 V 스톨 80%, 10초 RMS ÷ 연속 한도) — 위: 이름값, 아래: 무작위 64벌 중 넘어지지 않은 것의 최악",
                 fontsize=12, x=0.01, ha="left")
    fig.text(0.01, 0.01, note, fontsize=8.5, color=MUTE)
    fig.tight_layout(rect=(0, 0.03, 1, 0.93))
    fig.savefig(path, dpi=130)
    plt.close(fig)


def value(R, path):
    from matplotlib.ticker import NullFormatter
    O = R["options"]
    fig, ax = plt.subplots(figsize=(9.4, 5.2))
    seen = {}
    for c, o in enumerate(OPTIONS):
        r = O[o]["walk"].get("fwd_10")
        if not r or not r.get("ok"):
            continue
        runs = [x for x in O[o]["random"].get("fwd_10", []) if x.get("ok")]
        y, yr = r["worst"], max([x["worst"] for x in runs], default=r["worst"])
        k = seen.get(round(r["cost"]), 0)                  # 같은 값의 안은 좌우로 조금 벌린다
        seen[round(r["cost"])] = k + 1
        x = r["cost"] * (0.96 if k == 0 and o in ("A", "R1") else 1.04 if k else 1.0)
        ax.plot([x, x], [y, yr], color=SLOT[c], lw=1.5, alpha=0.7)
        ax.plot(x, y, "o", ms=10, color=SLOT[c], mec="white", mew=1.5)
        ax.plot(x, yr, "_", ms=14, color=SLOT[c], mew=2)
        ax.annotate(f"{o}  {len(runs)}/{R['n_random']}", (x, y), xytext=(-8 if o in ("A", "R1", "C2") else 8, 0),
                    textcoords="offset points", ha="right" if o in ("A", "R1", "C2") else "left", va="center", fontsize=9.5,
                    color=INK)
    ax.axhline(1.0, color=CRIT, lw=1, ls="--")
    ax.text(3300, 1.02, "판정 한도(1 넘으면 실패)", fontsize=8.5, color=CRIT, va="bottom", ha="right")
    ax.axvline(550, color=MUTE, lw=1, ls=":")
    ax.text(565, 2.55, "XL430 20개 $550(값 상한)", fontsize=8.5, color=MUTE, va="top")
    ax.set_xscale("log")
    ax.set_xticks([300, 400, 550, 1000, 1700], ["$300", "$400", "$550", "$1000", "$1700"])
    ax.xaxis.set_minor_formatter(NullFormatter())
    ax.set_xlim(250, 3500)
    ax.set_ylim(0.4, 2.6)
    ax.set_xlabel("서보 20개 값(US$, 로그)", fontsize=9.5)
    ax.set_ylabel("관절 최악 비(0.10 m/s, 10.2 V)", fontsize=9.5)
    ax.grid(axis="y", color=GRID, lw=0.6)
    for sd in ("top", "right"):
        ax.spines[sd].set_visible(False)
    ax.set_title("값과 여유(보행 0.10 m/s): 점 = 이름값, 가로 막대 = 무작위 64벌 중 최악, 글자 = 안·버틴 수", fontsize=11, loc="left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def currents(R, path, conn_a=3.0):
    O = R["options"]
    fig, ax = plt.subplots(figsize=(9.4, 4.6))
    xs = np.arange(len(OPTIONS))
    pk, rm, names = [], [], []
    for o in OPTIONS:
        r = O[o]["walk"].get("fwd_10") or {}
        br = r.get("branch", {})
        if not br:
            pk.append(0)
            rm.append(0)
            names.append("")
            continue
        b = max(br, key=lambda k: br[k]["peak_a"])
        pk.append(br[b]["peak_a"])
        rm.append(max(v["rms10_a"] for v in br.values()))
        names.append(b)
    ax.bar(xs - 0.18, pk, width=0.34, color="#2a78d6", label="가지 순간 최대(1 ms)")
    ax.bar(xs + 0.18, rm, width=0.34, color="#86b6ef", label="가지 10초 RMS 최대")
    for x, p, n in zip(xs, pk, names):
        ax.text(x - 0.18, p + 0.05, f"{p:.1f}\n{n}", ha="center", fontsize=8, color=INK)
    ax.axhline(conn_a, color=CRIT, lw=1, ls="--")
    ax.text(len(OPTIONS) - 0.5, conn_a + 0.05, f"JST EH 핀 정격 {conn_a:.0f} A", ha="right", fontsize=8.5, color=CRIT, va="bottom")
    ax.set_xticks(xs, OPTIONS)
    ax.set_ylabel("공급 전류 (A)", fontsize=9.5)
    ax.legend(fontsize=8.5, frameon=False, loc="center left", bbox_to_anchor=(0.0, 0.72))
    # 모든 보행·무작위 중 가장 큰 가지 전류
    best = (0.0, 0.0, "", "", "")
    for o in OPTIONS:
        allr = [(s_, r) for s_, r in O[o]["walk"].items()] + [("무작위 " + s_, x) for s_, xs_ in O[o]["random"].items() for x in xs_]
        for s_, r in allr:
            if r.get("ok") and r.get("branch"):
                for b, v in r["branch"].items():
                    if v["peak_a"] > best[0]:
                        best = (v["peak_a"], best[1], o, s_, b)
                    best = (best[0], max(best[1], v["rms10_a"]), best[2], best[3], best[4])
    ax.text(0.99, 0.6, f"모든 보행·무작위(넘어지지 않은 것) 중\n가지 순간 최대 {best[0]:.1f} A({best[2]} {best[3]}, {best[4]}, 1 ms)\n"
            f"가지 10초 RMS 최대 {best[1]:.2f} A", transform=ax.transAxes, ha="right", fontsize=8.5, color=INK)
    ax.grid(axis="y", color=GRID, lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.set_title("보행 0.10 m/s(10.2 V) 서보 가지 전류 — 가지당 서보 3개, 허브 포트 하나", fontsize=11.5, loc="left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    R = json.loads(OUT.read_text(encoding="utf-8"))
    FIG.mkdir(parents=True, exist_ok=True)
    options_matrix(R, FIG / "options.png")
    value(R, FIG / "value.png")
    from cad.params import load
    currents(R, FIG / "currents.png", float(load().stage3.connector_a))
    print("그림:", ", ".join(str((FIG / f).relative_to(ROOT)) for f in ("options.png", "value.png", "currents.png")))


if __name__ == "__main__":
    main()
