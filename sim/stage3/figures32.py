"""단계 3.2 그림 — out/reports/stage32.json·stage32_traces.npz·sim/stage3/knee32.yaml에서(gate32 gate·knee 다음에).

    python -m sim.stage3.figures32     # docs/reports/stage32/{options,short,knee,knee_trace}.png
"""
from __future__ import annotations

import json

import numpy as np
import yaml

from cad import ROOT
from cad.figures import plt
from sim.stage3.figures31 import CRIT, GRID, INK, MUTE, SLOT, options_matrix
from sim.stage3.gate32 import BENCH_REF, KNEE, KNEE_GRID, OPTIONS, OUT, TRACES

FIG = ROOT / "docs" / "reports" / "stage32"
JN = {"hip_yaw": "고관절 요", "hip_roll": "고관절 롤", "hip_pitch": "고관절 피치", "knee": "무릎", "ankle_pitch": "발목 피치",
      "ankle_roll": "발목 롤", "shoulder_pitch": "어깨 피치", "shoulder_roll": "어깨 롤", "elbow": "팔꿈치", "neck_pan": "목 팬",
      "neck_tilt": "목 틸트"}


def jname(j):
    side = {"l_": "왼 ", "r_": "오른 "}.get(j[:2], "")
    return side + JN.get(j[2:] if side else j, j)
SHORT = [("stand", "서기(계속)"), ("single_l", "한 발 서기 왼발"), ("single_r", "한 발 서기 오른발"), ("squat", "쪼그려 앉기"),
         ("wave", "손 흔들기"), ("point", "가리키기"), ("hug", "안기")]
NOTE = ("열 머리: 안, 서보 20개 값, 무작위 64벌 중 넘어지지 않은 수. 1 넘으면 ×. R0 1호기(롤 XM430-W350 + XL430 18개), "
        "R1 무릎도 W350, R2 무릎 W210(무릎 바꿀 때 후보), C2 공개판 후보(ST3215 + HS 고관절 피치).")


def short_matrix(R, path, options=OPTIONS):
    """짧은 동작: 새 판정(1분 창) 최악 비와 옛 판정(10초 창). 서기는 계속하는 동작(10초)."""
    O = R["options"]
    M = np.full((len(SHORT), len(options)), np.nan)
    M10 = np.full_like(M, np.nan)
    who = [[""] * len(options) for _ in SHORT]
    for c, o in enumerate(options):
        for k, (name, _) in enumerate(SHORT):
            r = O[o]["static"].get(name)
            if not r or not r.get("ok"):
                continue
            M[k, c] = r["worst"]
            M10[k, c] = r.get("worst10", r["worst"])
            key = "rms60" if "rms60" in next(iter(r["joints"].values())) else "rms"
            j, v = max(r["joints"].items(), key=lambda kv: max(kv[1]["peak"] / kv[1]["peak_lim"], kv[1][key] / kv[1]["rms_lim"]))
            part = "순간" if v["peak"] / v["peak_lim"] >= v[key] / v["rms_lim"] else ("1분" if key == "rms60" else "10초")
            who[k][c] = f"{jname(j)} {part}"
    fig, ax = plt.subplots(figsize=(11.5, 6.2))
    ax.imshow(np.clip(M, 0, 1), cmap="Blues", vmin=0, vmax=1.6, aspect="auto")
    for k in range(M.shape[0]):
        for c in range(M.shape[1]):
            x = M[k, c]
            if np.isnan(x):
                ax.text(c, k, "넘어짐", ha="center", va="center", fontsize=9, color=CRIT)
                continue
            bad = x > 1.0
            ax.text(c, k - 0.2, f"{x:.2f}" + (" ×" if bad else ""), ha="center", va="center", fontsize=10,
                    color=CRIT if bad else INK, fontweight="bold" if bad else "normal")
            ax.text(c, k + 0.08, who[k][c], ha="center", va="center", fontsize=7.2, color=MUTE)
            if SHORT[k][0] != "stand":
                ax.text(c, k + 0.32, f"10초 창이면 {M10[k, c]:.2f}", ha="center", va="center", fontsize=7.2,
                        color=CRIT if M10[k, c] > 1 else MUTE)
            if bad:
                ax.add_patch(plt.Rectangle((c - 0.5, k - 0.5), 1, 1, fill=False, ec=CRIT, lw=1.4))
    heads = [f"{o}\n${(O[o]['static'].get('stand') or {}).get('cost', 0):.0f}" for o in options]
    ax.set_xticks(range(len(options)), heads, fontsize=9)
    ax.xaxis.tick_top()
    ax.set_yticks(range(len(SHORT)), [s for _, s in SHORT], fontsize=10)
    ax.tick_params(length=0)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_title("짧은 동작: max(순간 ÷ 10.2 V 스톨 80%, 1분 창 RMS ÷ 연속 한도) — 그 동작 한 번 + 나머지 50초 서기",
                 fontsize=11.5, loc="left", pad=34)
    fig.text(0.01, 0.01, "칸: 최악 비, 그 관절과 걸린 항목(순간·1분), 옛 판정(3.1의 10초 창). 서기는 계속하는 동작이라 10초 창 그대로. "
             "몸통 기울임·롤 감속 없음.", fontsize=8.3, color=MUTE)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(path, dpi=130)
    plt.close(fig)


def knee_plot(R, path):
    """R0 무릎 10초 RMS ↔ 무릎 굽힘(속도마다, 이름값에서 맞는 걸음새 가운데 가장 낮은 값) + 무작위로 확인한 후보."""
    K = yaml.safe_load(KNEE.read_text(encoding="utf-8"))
    rows = json.loads(KNEE_GRID.read_text(encoding="utf-8"))["rows"]
    fig, ax = plt.subplots(figsize=(10.5, 5.6))
    speeds = sorted({r["gp"]["vx"] for r in rows})
    for i, v in enumerate(speeds):
        ks, ys = [], []
        for k in sorted({r["gp"]["knee"] for r in rows}):
            cs = [r["knee_rms"] for r in rows if r.get("valid") and r["gp"]["knee"] == k and abs(r["gp"]["vx"] - v) < 1e-9]
            if cs:
                ks.append(k)
                ys.append(min(cs))
        ax.plot(ks, ys, "-o", color=SLOT[i], lw=2, ms=8, label=f"{v:.2f} m/s(이름값 최저)", zorder=3)
        ax.annotate(f"{ys[-1]:.3f}", (ks[-1], ys[-1]), textcoords="offset points", xytext=(8, -4), fontsize=8, color=INK)
    tested = [c for c in K.get("candidates", []) if c]
    for c in tested:
        good = c["random_survive"] >= c["random_n"] - 1
        ax.scatter([c["gp"]["knee"] + 0.6], [c["knee_rms"]], s=60, marker="D" if good else "x",
                   color=INK if good else CRIT, zorder=4, lw=1.5)
    ax.scatter([], [], s=60, marker="D", color=INK, label="무작위 16벌 중 15벌 이상 버팀")
    ax.scatter([], [], s=60, marker="x", color=CRIT, label="무작위에서 더 넘어짐")
    tgt = K["target_rms"]
    ax.axhline(tgt, color=CRIT, lw=1.2, ls="--")
    ax.text(26.0, tgt + 0.0015, f"XL430 연속 한도 {tgt:.2f} N·m(스톨 20% 가정)", color=CRIT, fontsize=9)
    b = K.get("best")
    if b:
        ax.annotate(f"답: 무릎 {b['gp']['knee']}°, {b['gp']['step_s']} s, {b['gp']['vx']:.2f} m/s, 두 발 {b['gp']['double_ratio']}\n"
                    f"→ {b['knee_rms']:.3f} N·m(무작위 {b['random_survive']}/{b['random_n']})",
                    (b["gp"]["knee"] + 0.6, b["knee_rms"]), textcoords="data", xytext=(32.6, 0.2255), fontsize=9,
                    arrowprops={"arrowstyle": "-", "color": MUTE}, color=INK)
    s10 = R["options"]["R0"]["walk"].get("fwd_10")
    if s10:
        kr = max(v["rms"] for j, v in s10["joints"].items() if j.endswith("knee"))
        ax.scatter([s10["cfg"]["knee"]], [kr], s=110, marker="*", color=SLOT[3], zorder=5, label="게이트 걸음새(0.10 m/s, 답 2)")
    ax.set_xlabel("보행 무릎 굽힘(°, 서기 자세 기준)")
    ax.set_ylabel("무릎 10초 RMS(N·m, 10.2 V 이름값)")
    ax.grid(color=GRID, lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.legend(fontsize=8.5, frameon=False, loc="upper left")
    ax.set_title("R0 무릎 10초 RMS를 낮추는 걸음새(무릎 굽힘·걸음 주기·보폭·두 발 비율·옆 흔들림, 0.08~0.10 m/s)", fontsize=11, loc="left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def knee_trace(R, path):
    """R0 보행 무릎 토크(10.2 V 이름값) 4초 + 벤치 '걸음처럼' 네모 파형(같은 RMS·같은 평균)."""
    Z = np.load(TRACES)
    joints = [str(j) for j in Z["joints"]]
    fig, axes = plt.subplots(1, 2, figsize=(14, 4.4), sharey=True)
    for ax, label, title in zip(axes, ("fwd_10", "knee_10"), ("게이트 걸음새(답 2)", "무릎 낮춘 걸음새(답 3)")):
        key = f"R0__{label}"
        r = R["options"]["R0"]["walk"].get(label)
        if key + "__t" not in Z or not r:
            ax.set_visible(False)
            continue
        t, tau = Z[key + "__t"].astype(float), Z[key + "__tau"].astype(float)
        kj = max((j for j in joints if j.endswith("knee")), key=lambda j: r["joints"][j]["rms"])
        x = np.abs(tau[:, joints.index(kj)])
        sel = (t >= t[0] + 8) & (t < t[0] + 12)
        ref = json.loads(BENCH_REF.read_text(encoding="utf-8"))[label]["walk_like"]      # 벤치 기준값과 같은 값(가장 센 10초 창)
        T2, A, d = ref["cycle_s"], ref["torque_nm"], ref["duty"]
        ax.plot(t[sel] - t[sel][0], x[sel], color=SLOT[0], lw=1.2, label=f"{kj} |τ|")
        tt = np.linspace(0, 4, 2000)
        sq = np.where((tt % T2) / T2 < d, A, 0.0)
        ax.plot(tt, sq, color=SLOT[1], lw=1.6, label=f"벤치 걸음처럼: {A:.3f} N·m, duty {d:.2f}, 주기 {T2:.1f} s")
        rms = r["joints"][kj]["rms"]
        ax.axhline(rms, color=INK, lw=1, ls=":", label=f"10초 RMS {rms:.3f} N·m")
        ax.axhline(0.28, color=CRIT, lw=1, ls="--", label="XL430 연속 한도 0.28 N·m")
        g = r["cfg"]
        ax.set_title(f"{title}: 무릎 {g['knee']}°, {g['step_s']} s, {g['vx']:.2f} m/s, 두 발 {g['double_ratio']}", fontsize=10.5, loc="left")
        ax.set_xlabel("시간(s, 8초부터 4초)")
        ax.grid(color=GRID, lw=0.6)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        ax.legend(fontsize=8, frameon=True, framealpha=0.9, edgecolor="none", loc="upper right")
        ax.set_ylim(0, 0.75)
    axes[0].set_ylabel("무릎 |토크| (N·m)")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    R = json.loads(OUT.read_text(encoding="utf-8"))
    FIG.mkdir(parents=True, exist_ok=True)
    options_matrix(R, FIG / "options.png", options=OPTIONS, note=NOTE)
    short_matrix(R, FIG / "short.png")
    knee_plot(R, FIG / "knee.png")
    knee_trace(R, FIG / "knee_trace.png")
    print("그림:", ", ".join(str((FIG / f).relative_to(ROOT)) for f in ("options.png", "short.png", "knee.png", "knee_trace.png")))


if __name__ == "__main__":
    main()
