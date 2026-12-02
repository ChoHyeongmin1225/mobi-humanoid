"""단계 3.6 다시 확인 그림(sim/stage3/recheck36.py 결과 → docs/reports/stage36_recheck/).

    python -m sim.stage3.recheck36 summary

- knee_gap.png: 고관절 피치 서보 ~ 발목 피치 서보 거리(고관절 범위 안 가장 가까운 값, MJCF 부품 상자)를 무릎 × 발목 지도로,
  끄기 자세에서 토크를 끈 뒤 왼다리가 지나간 길(밀기 없음·뒤)과 쪼그려 앉기·가장 깊이 앉기·끄기 자세 점.
- reflex_contact.png: 폰이 처음 바닥에 닿는 순간의 목 팬·틸트(40번, 서보 최대 / 시선 한계), 화면이 먼저 닿은 경우 표시.
"""
from __future__ import annotations

import json
import math

import numpy as np

from cad import ROOT
from cad.params import load

FIG_DIR = ROOT / "docs" / "reports" / "stage36_recheck"


def _font():
    import matplotlib
    from matplotlib import font_manager as fm
    for name in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans KR", "UnDotum"):
        if any(f.name == name for f in fm.fontManager.ttflist):
            matplotlib.rcParams["font.family"] = name
            break
    matplotlib.rcParams["axes.unicode_minus"] = False


def gap_grid(P, knees, ankles, hip_step=2.0):
    import mujoco
    from sim.stage3 import gate31 as g31
    m = mujoco.MjModel.from_xml_path(str(ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{g31.resolve(P, 'R3')['variant']}.xml"))
    d = mujoco.MjData(m)
    ga, gb = m.geom("l_hip_pitch_servo__0").id, m.geom("l_ankle_pitch_servo__0").id
    adr = [m.jnt_qposadr[m.joint(j).id] for j in ("l_hip_pitch", "l_knee", "l_ankle_pitch")]
    lo, hi = P.joint_ranges.l_hip_pitch
    hips = np.arange(lo, hi + 1e-9, hip_step)
    ft = np.zeros(6)
    G = np.full((len(ankles), len(knees)), np.inf)
    for i, a in enumerate(ankles):
        for j, k in enumerate(knees):
            for h in hips:
                d.qpos[:] = m.qpos0
                d.qpos[adr[0]], d.qpos[adr[1]], d.qpos[adr[2]] = math.radians(h), math.radians(k), math.radians(a)
                mujoco.mj_kinematics(m, d)
                G[i, j] = min(G[i, j], mujoco.mj_geomDistance(m, d, ga, gb, 0.05, ft) * 1000)
    return G


def fig_knee_gap(P, R):
    import matplotlib.pyplot as plt
    from matplotlib.colors import TwoSlopeNorm
    knees = np.arange(70, 122, 1.0)
    ankles = np.arange(-50, 46, 1.0)
    G = gap_grid(P, knees, ankles)
    fig, ax = plt.subplots(figsize=(9.5, 6.2), dpi=130)
    im = ax.pcolormesh(knees, ankles, np.clip(G, -10, 15), cmap="RdBu", norm=TwoSlopeNorm(vmin=-10, vcenter=0, vmax=15), shading="nearest")
    cs = ax.contour(knees, ankles, G, levels=[0.0, float(P.stop_check.servo_gap_min), float(P.collision_build.margin_min_mm)],
                    colors=["k", "k", "0.4"], linestyles=["-", "--", ":"], linewidths=[1.6, 1.2, 1.0])
    ax.clabel(cs, fmt={0.0: "닿음 0", float(P.stop_check.servo_gap_min): "1 mm", float(P.collision_build.margin_min_mm): "3 mm"}, fontsize=8)
    cb = fig.colorbar(im, ax=ax)
    cb.set_label("고관절 피치 서보 ~ 발목 피치 서보 거리(mm, 고관절 범위 안 가장 가까운 값)")
    sd = R["shutdown"]["rows"]
    for push, col in (("none", "#222222"), ("back", "#7a3db8")):
        r = next(x for x in sd if x["phone"] == "max" and x["push"] == push)
        pth = np.array(r["path_l"])
        ax.plot(pth[:, 1], pth[:, 2], "-o", ms=2.5, color=col, lw=1.4, label=f"토크 끈 뒤 왼다리 길({'밀기 없음' if push == 'none' else '뒤로 밀기'})")
        hit = next((h for h in r["servo_servo"] if h["pair"][0].startswith("l_")), None)
        if hit:
            ax.plot([hit["at"]["knee"]], [hit["at"]["ankle_pitch"]], "x", color=col, ms=10, mew=2.2)
    sp, sq = P.safety.shutdown_pose, P.poses.squat
    deep = P.stage21_poses.sit_deep
    for (k, a, lab, mk) in ((float(sp.knee), float(sp.ankle_pitch), "끄기 자세", "s"), (float(sq.knee), float(sq.ankle_pitch), "쪼그려 앉기", "^"),
                            (float(deep.l_knee), float(deep.l_ankle_pitch), "가장 깊이 앉기", "D")):
        if knees[0] <= k <= knees[-1]:
            ax.plot([k], [a], mk, color="#e6a100", mec="k", ms=9, label=lab)
    ax.axhline(float(P.joint_ranges.l_ankle_pitch[0]), color="0.5", lw=0.8, ls="--")
    ax.text(knees[0] + 0.5, float(P.joint_ranges.l_ankle_pitch[0]) + 0.6, "발목 범위 끝 −43°(정지턱은 −48°)", fontsize=8, color="0.3")
    ax.axvline(float(P.joint_ranges.l_knee[1]), color="0.5", lw=0.8, ls="--")
    ax.set_xlim(knees[0] - 0.5, knees[-1] + 0.5)
    ax.set_ylim(ankles[0] - 0.5, ankles[-1] + 0.5)
    ax.set_xlabel("무릎(°)")
    ax.set_ylabel("발목 피치(°, − = 발끝 듦)")
    ax.set_title("무릎을 깊게 접고 발끝을 들면 고관절 피치·발목 피치 서보가 닿는다(× = 시뮬에서 처음 닿은 곳)")
    ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    out = FIG_DIR / "knee_gap.png"
    fig.savefig(out)
    plt.close(fig)
    return out


def fig_reflex(R):
    import matplotlib.pyplot as plt
    rows = R["reflex"]["rows_main"]
    fig, ax = plt.subplots(figsize=(8.5, 6.2), dpi=130)
    cols = {"front": "#2f6db5", "back": "#c0392b", "left": "#2e8b57", "right": "#d68910"}
    names = {"front": "앞", "back": "뒤", "left": "왼쪽", "right": "오른쪽"}
    for dr, c in cols.items():
        pts = [(r["at_phone_contact"]["pan"], r["at_phone_contact"]["tilt"]) for r in rows if r["case"]["dir"] == dr and r.get("at_phone_contact")]
        if pts:
            p = np.array(pts)
            ax.scatter(p[:, 0], p[:, 1], s=36, color=c, edgecolor="white", linewidth=0.6, label=f"{names[dr]}으로 넘어짐 ({len(pts)}/10번 폰이 닿음)")
    ax.set_xlim(-95, 95)
    ax.set_ylim(-58, 25)
    ax.axhline(0, color="0.8", lw=0.8)
    ax.axvline(0, color="0.8", lw=0.8)
    ax.set_xlabel("폰이 처음 바닥에 닿는 순간 목 팬(°, + = 왼쪽)")
    ax.set_ylabel("목 틸트(°, − = 들기, + = 숙임)")
    s = R["reflex"]["sets"]["main/servo_max"]
    ax.set_title(f"넘어짐 40번(반사 서보 최대): 화면이 먼저 닿음 {s['screen_first']}번, 화면이 닿음 {s['screen_any']}번")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=2, fontsize=8, frameon=False)
    fig.tight_layout()
    out = FIG_DIR / "reflex_contact.png"
    fig.savefig(out)
    plt.close(fig)
    return out


def write():
    _font()
    P = load()
    R = json.loads((ROOT / "out" / "reports" / "stage36_recheck.json").read_text(encoding="utf-8"))
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    for f in (fig_knee_gap(P, R), fig_reflex(R)):
        print(f.relative_to(ROOT))
