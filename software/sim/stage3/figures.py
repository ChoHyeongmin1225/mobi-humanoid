"""단계 3 보고서 그림 — out/reports/stage3.json·stage3_traces.npz에서(python -m sim.stage3.gate 다음에).

    python -m sim.stage3.figures     # docs/reports/stage3/{gate,walk_torque,speed}.png
"""
from __future__ import annotations

import json

import numpy as np

from cad import ROOT
from cad.figures import plt
from sim.stage3.gate import OUT, TRACES, VARIANTS

FIG = ROOT / "docs" / "reports" / "stage3"
INK, MUTE, GRID = "#0b0b0b", "#52514e", "#e8e7e2"
SERIES = {"xl": "#2a78d6", "xm": "#eb6834", "xc": "#1baf7a"}          # 범주 순서 1·2·3(검증된 기본 팔레트)
CRIT = "#d03b3b"
VNAME = {"xl": "XL430만", "xm": "고관절 롤·무릎 XM430", "xc": "고관절 롤·무릎 XC430"}
SCEN = [("stand", "서기"), ("single", "한 발 서기"), ("squat", "쪼그려 앉기"), ("fwd_10", "보행 0.10"),
        ("fwd_15", "보행 0.15"), ("side_50", "옆 50 mm"), ("side_60", "옆 60 mm"), ("turn_12", "회전"),
        ("wave", "손 흔들기"), ("point", "가리키기"), ("hug", "안기")]
GROUPS = [("hip_yaw", "고관절 요"), ("hip_roll", "고관절 롤"), ("hip_pitch", "고관절 피치"), ("knee", "무릎"),
          ("ankle_pitch", "발목 피치"), ("ankle_roll", "발목 롤"), ("shoulder_pitch", "어깨 피치"),
          ("shoulder_roll", "어깨 롤"), ("elbow", "팔꿈치"), ("neck", "목")]


def _ratio(r, group):
    """그 관절 묶음(좌우)의 max(순간 최대 ÷ 한도, 10초 RMS ÷ 한도)."""
    best = 0.0
    for j, v in r["joints"].items():
        if (group == "neck" and j.startswith("neck")) or j[2:] == group:
            best = max(best, v["peak"] / v["peak_lim"], v["rms"] / v["rms_lim"])
    return best


def gate_matrix(R, path):
    G = R["gate"]
    fig, axes = plt.subplots(1, len(VARIANTS), figsize=(16.5, 5.6), sharey=True)
    for ax, v in zip(axes, VARIANTS):
        M = np.full((len(GROUPS), len(SCEN)), np.nan)
        fell = []
        for c, (key, _) in enumerate(SCEN):
            rs = [G[v][k] for k in (("single_l", "single_r") if key == "single" else (key,))]
            for r_, (g, _) in enumerate(GROUPS):
                M[r_, c] = max(_ratio(x, g) for x in rs)
            if not all(x["ok"] for x in rs):
                fell.append(c)
        ax.imshow(np.clip(M, 0, 1.0), cmap="Blues", vmin=0, vmax=1.6, aspect="auto")
        for r_ in range(M.shape[0]):
            for c in range(M.shape[1]):
                x = M[r_, c]
                bad = x > 1.0
                ax.text(c, r_, f"{x:.2f}" + (" ×" if bad else ""), ha="center", va="center", fontsize=7.5,
                        color=CRIT if bad else INK, fontweight="bold" if bad else "normal")
                if bad:
                    ax.add_patch(plt.Rectangle((c - 0.5, r_ - 0.5), 1, 1, fill=False, ec=CRIT, lw=1.4))
        for c in fell:
            ax.text(c, -0.85, "넘어짐", ha="center", va="bottom", fontsize=8, color=CRIT)
        ax.set_xticks(range(len(SCEN)), [s for _, s in SCEN], rotation=55, ha="right", fontsize=8.5)
        ax.set_yticks(range(len(GROUPS)), [g for _, g in GROUPS], fontsize=9)
        ax.set_title(VNAME[v], fontsize=11, color=SERIES[v], pad=14)
        ax.tick_params(length=0)
        for s in ax.spines.values():
            s.set_visible(False)
    fig.suptitle("토크 게이트: 관절 묶음(좌우 중 큰 쪽)마다 max(순간 최대 ÷ 스톨 80%, 10초 RMS ÷ 스톨 20%) — 1 넘으면 실패(×)",
                 fontsize=12, x=0.01, ha="left")
    fig.text(0.01, 0.01, "한도는 그 관절의 서보 스톨 기준: XL430 1.12·0.28, XM430 3.04·0.76, XC430 1.36·0.34 N·m. "
             "고관절 롤·무릎만 서보가 바뀌고 나머지는 세 경우 모두 XL430.", fontsize=8.5, color=MUTE)
    fig.tight_layout(rect=(0, 0.04, 1, 0.94))
    fig.savefig(path, dpi=130)
    plt.close(fig)


def walk_torque(R, Z, path, scen="fwd_10", window=(4.0, 7.0)):
    J = [str(j) for j in Z["joints"]]
    fig, axes = plt.subplots(2, 1, figsize=(11, 6.4), sharex=True)
    for ax, (j, name) in zip(axes, (("l_hip_roll", "왼쪽 고관절 롤"), ("l_knee", "왼쪽 무릎"))):
        i = J.index(j)
        for v in VARIANTS:
            t, tau = Z[f"{v}__{scen}__t"], Z[f"{v}__{scen}__tau"][:, i]
            m = (t >= window[0]) & (t <= window[1])
            st = R["gate"][v][scen]["joints"][j]
            ax.plot(t[m], tau[m], lw=1.6 if v == "xl" else 1.3, color=SERIES[v],
                    label=f"{VNAME[v]} — 10초 RMS {st['rms']:.2f} (한도 {st['rms_lim']:.2f}), 최대 {st['peak']:.2f}")
        for y in (0.28, -0.28):
            ax.axhline(y, color=MUTE, lw=0.8, ls="--")
        ax.text(window[1], 0.30, " XL430 연속 한도 ±0.28", fontsize=8, color=MUTE, va="bottom", ha="right")
        ax.set_ylabel(f"{name} 토크 (N·m)", fontsize=9.5)
        ax.grid(axis="y", color=GRID, lw=0.6)
        ax.legend(fontsize=8.5, frameon=False, loc="lower left")
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
    axes[-1].set_xlabel("시간 (s)", fontsize=9.5)
    fig.suptitle("앞으로 0.10 m/s 보행 중 3초: 디딤 때 고관절 롤이 몸을 받친다(걸음 0.5 s, 무릎 50)", fontsize=12, x=0.01,
                 ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(path, dpi=130)
    plt.close(fig)


def single_leg(R, Z, path):
    """한 발 서기(오른발 디딤) 고관절 롤 토크 — 세 서보, 단계 표시."""
    J = [str(j) for j in Z["joints"]]
    i = J.index("r_hip_roll")
    fig, ax = plt.subplots(figsize=(11, 4.4))
    for v in VARIANTS:
        t, tau = Z[f"{v}__single_r__t"], Z[f"{v}__single_r__tau"][:, i]
        st = R["gate"][v]["single_r"]["joints"]["r_hip_roll"]
        ax.plot(t, -tau, lw=1.5, color=SERIES[v],
                label=f"{VNAME[v]} — 10초 RMS {st['rms']:.2f} (한도 {st['rms_lim']:.2f}), 최대 {st['peak']:.2f}")
    t0 = float(Z["xl__single_r__t"][0])
    edges, x = [], t0
    for dur, name in ((2.0, "무게 옮기기"), (1.0, "기다림"), (1.0, "발 들기"), (3.0, "버티기 3초"), (1.0, "내리기"),
                      (2.0, "돌아오기"), (1.0, "쉼")):
        ax.axvspan(x, x + dur, color=GRID if len(edges) % 2 else "#f6f5f2", lw=0)
        ax.text(x + dur / 2, 1.12, name, ha="center", fontsize=8.5, color=MUTE)
        edges.append(x)
        x += dur
    ax.axhline(0.28, color=MUTE, lw=0.8, ls="--")
    ax.text(t0 + 0.05, 0.30, "XL430 연속 한도 0.28", fontsize=8, color=MUTE, va="bottom")
    ax.set_ylim(-0.1, 1.2)
    ax.set_xlabel("시간 (s)", fontsize=9.5)
    ax.set_ylabel("디딤(오른쪽) 고관절 롤 토크 (N·m)", fontsize=9.5)
    ax.legend(fontsize=8.5, frameon=False, loc="center left", bbox_to_anchor=(0.0, 0.62))
    for sd in ("top", "right"):
        ax.spines[sd].set_visible(False)
    ax.set_title("한 발 서기(무게중심이 디딤 발 가운데, 두 롤 20° + 몸통 1.5°): 디딤 고관절 롤이 0.95~1.0 N·m를 계속 받는다",
                 fontsize=11.5, loc="left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def speed(R, path):
    G = R["gate"]["xl"]
    names = [("fwd_10", 0.10), ("fwd_15", 0.15), ("fwd_20", 0.20)]
    fig, ax = plt.subplots(figsize=(8.4, 4.6))
    joints = (("hip_pitch", "고관절 피치", "#2a78d6"), ("knee", "무릎", "#eb6834"), ("ankle_pitch", "발목 피치", "#1baf7a"))
    for key, label, col in joints:
        ys = [max(G[n]["plan_speed_ratio"][f"{s}_{key}"] for s in ("l", "r")) for n, _ in names]
        xs = [v for _, v in names]
        ax.plot(xs, ys, marker="o", ms=8, lw=2, color=col, label=label)
        ax.text(xs[-1] + 0.004, ys[-1], f" {label} {ys[-1]:.2f}", fontsize=9, color=INK, va="center")
    ax.axhline(1.0, color=CRIT, lw=1, ls="--")
    ax.text(0.098, 1.02, "무부하 속도(57 rpm) — 여기서 토크 0", fontsize=8.5, color=CRIT, va="bottom")
    for n, v in names:
        ok = G[n]["ok"]
        ax.text(v, 0.05, "걸음" if ok else f"넘어짐 {G[n]['fell_at']:.1f} s", ha="center", fontsize=8.5,
                color=MUTE if ok else CRIT)
    ax.set_xticks([v for _, v in names], [f"{v:.2f} m/s\n걸음 {G[n]['cfg']['vx'] * G[n]['cfg']['step_s'] * 1000:.0f} mm, "
                                          f"{G[n]['cfg']['step_s']:.1f} s" for n, v in names], fontsize=8.5)
    ax.set_xlim(0.09, 0.225)
    ax.set_ylim(0, max(1.3, ax.get_ylim()[1]))
    ax.set_ylabel("계획의 최대 관절 속도 ÷ 무부하 속도", fontsize=9.5)
    ax.grid(axis="y", color=GRID, lw=0.6)
    ax.legend(fontsize=9, frameon=False, loc="upper left")
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.set_title("앞으로 걷는 속도와 흔드는 다리의 관절 속도(XL430, 계획 궤적)", fontsize=11.5, loc="left")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def poses(R, path):
    """게이트에서 남긴 자세 넷(XL430만): 옆 60 mm 손–다리 가장 가까운 순간(정면), 0.15 m/s 흔들기 가운데(옆),
    한 발 서기 버티기(정면), 쪼그려 앉기(옆)."""
    import mujoco

    from cad import render
    from cad.figures import panel_sheet
    from sim.stage3.model import OUT as MJCF
    xml = (MJCF / "robot_stage3_xl.xml").read_text(encoding="utf-8")
    xml = "\n".join(line for line in xml.splitlines() if '<geom name="floor"' not in line) + "\n"
    G = R["gate"]["xl"]
    items = [(G["side_60"]["min_hand_leg_qpos"], (1, 0, 0), f"옆 60 mm: 손–다리 가장 가까움 {G['side_60']['min_hand_leg_mm']:.1f} mm (정면)"),
             (G["fwd_15"]["swing_qpos"], (0, 1, 0), "보행 0.15 m/s: 흔드는 다리 가운데 (왼쪽에서)"),
             (G["single_r"]["pose_qpos"], (1, 0, 0), "한 발 서기 버티기 (정면, 오른발 디딤)"),
             (G["squat"]["pose_qpos"], (0, 1, 0), "쪼그려 앉기 버티기 (왼쪽에서)")]
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    panels = []
    for q, direction, label in items:
        if q is None:
            continue
        d.qpos[:] = q
        mujoco.mj_forward(m, d)
        x0, y0 = d.qpos[0] * 1000, d.qpos[1] * 1000
        lo, hi = (x0 - 130, y0 - 150, -5), (x0 + 130, y0 + 150, 445)
        img, _, info = render.render_mjcf(xml, direction, (0, 0, 1), 2.2, (lo, hi), qpos=np.asarray(q))
        panels.append((img, label, info["px_per_mm"]))
    panel_sheet(panels, path, "단계 3 게이트 자세(XL430만, 시뮬에서 남긴 실제 자세)", ncols=len(panels),
                note="MuJoCo 정사영. 바닥은 z = 0(안 그림). 자세는 out/reports/stage3.json의 qpos.", cell_in=4.0)


def main():
    R = json.loads(OUT.read_text(encoding="utf-8"))
    Z = np.load(TRACES)
    FIG.mkdir(parents=True, exist_ok=True)
    gate_matrix(R, FIG / "gate.png")
    walk_torque(R, Z, FIG / "walk_torque.png")
    speed(R, FIG / "speed.png")
    single_leg(R, Z, FIG / "single_leg.png")
    poses(R, FIG / "poses.png")
    print("그림:", ", ".join(str((FIG / f).relative_to(ROOT)) for f in ("gate.png", "walk_torque.png", "speed.png",
                                                                       "single_leg.png", "poses.png")))


if __name__ == "__main__":
    main()
