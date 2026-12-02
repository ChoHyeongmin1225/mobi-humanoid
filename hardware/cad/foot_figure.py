"""굴림 발판의 옆모습 그림(params foot_parts.rocker — v0.18): 발바닥 면, 고무 패드, 윗면 덧살·앞 턱·받침판, 그리고 맨 출력물 끝이 바닥에 닿는 기울기.

    python -m cad.foot_figure                      # → docs/reports/walk_foot_plate/profile.png
    python -m cad.foot_figure --params <yaml> --out <png> [--compare 이름=yaml ...]

숫자는 모두 params와 cad.parts.leg(sole_height·sole_x)에서 읽는다 — 그림에 손으로 적은 치수는 없다.
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

from cad import ROOT
from cad.params import load
from cad.parts import leg

OUT = ROOT / "docs" / "reports" / "walk_foot_plate" / "profile.png"
INK, SUB, LINE = "#1f2328", "#5b636d", "#c9ced6"
C_PRINT, C_PAD, C_ACC = "#aeb6c2", "#2f3640", "#2f6fde"


def _font():
    for name in ("Noto Sans CJK KR", "NanumGothic", "Malgun Gothic", "AppleGothic"):
        if any(f.name == name for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = name
            break
    plt.rcParams["axes.unicode_minus"] = False


def touch_deg(P, R, end: str) -> float:
    """맨 출력물 끝의 아래 모서리가 바닥에 닿는 발 기울기(°): end = 'tip'(발끝 내림) | 'strip'(발끝 올림). 그 앞에서는 호로 구르고,
    호가 끝난 뒤로는 호의 끝 모서리를 축으로 돈다고 보고 둘 가운데 먼저 닿는 각."""
    x0, xm, x1 = leg.sole_x(P)
    xa, xb = (float(v) for v in R.flat)
    if end == "tip":
        c, r, p, e = (xb, float(R.toe_r)), float(R.toe_r), (x1, leg.sole_height(P, x1)), (float(R.toe_end), leg.sole_height(P, float(R.toe_end)))
    else:
        c, r, p, e = (xa, float(R.heel_r)), float(R.heel_r), (x0, leg.sole_height(P, x0)), (xm, leg.sole_height(P, xm))
    dx, dz = abs(p[0] - c[0]), c[1] - p[1]
    roll = math.degrees(math.atan2(dx, dz) - math.acos(min(1.0, r / math.hypot(dx, dz))))      # 호로 구르는 동안 닿는 각
    arc_end = math.degrees(math.asin(abs(e[0] - c[0]) / r))
    if roll <= arc_end:
        return roll
    return math.degrees(math.atan2(p[1] - e[1], abs(p[0] - e[0])))                              # 호 끝 모서리를 축으로


def facts(P) -> dict:
    """그림과 보고서에 쓰는 값(모두 params에서)."""
    R = leg.rocker(P)
    x0, xm, x1 = leg.sole_x(P)
    xa, xb = (float(v) for v in R.flat)
    t = float(P.skeleton.foot_plate)
    thick = lambda x: t - leg.sole_height(P, x, printed=True)
    return {"x0": x0, "xm": xm, "x1": x1, "flat": (xa, xb), "flat_len": xb - xa,
            "heel_deg": math.degrees(math.asin((xa - xm) / float(R.heel_r))), "toe_deg": math.degrees(math.asin((float(R.toe_end) - xb) / float(R.toe_r))),
            "heel_rise": leg.sole_height(P, xm), "toe_rise": leg.sole_height(P, float(R.toe_end)),
            "t_heel_end": thick(xm), "t_toe_end": thick(float(R.toe_end)), "t_tip": thick(x1), "t_strip_end": thick(x0), "t_strip_front": thick(xm - 1e-6),
            "tip_touch_deg": touch_deg(P, R, "tip"), "strip_touch_deg": touch_deg(P, R, "strip")}


def draw(P, ax, title: str | None = None):
    R = leg.rocker(P)
    F = facts(P)
    x0, xm, x1 = F["x0"], F["xm"], F["x1"]
    xa, xb = F["flat"]
    te = float(R.toe_end)
    pad, t = float(P.foot.sole_pad), float(P.skeleton.foot_plate)
    top = pad + t                                             # 발판 윗면(평평한 접촉면 위)
    pl = float(P.frame.plate)
    xs = np.linspace(x0, x1, 600)
    printed = np.array([leg.sole_height(P, float(x), printed=True) + pad for x in xs])
    # 출력물(발판 옆모습) — 바깥 띠 쪽에서 본 모습
    ax.fill_between(xs, printed, top, color=C_PRINT, lw=0, zorder=2)
    # 고무 패드(굽은 면을 따라 뒤꿈치 호 끝 ~ 앞꿈치 호 끝)
    xp = np.linspace(xm, te, 400)
    c = np.array([leg.sole_height(P, float(x)) for x in xp])
    ax.fill_between(xp, c, c + pad, color=C_PAD, lw=0, zorder=3)
    # 윗면: 덧살, 앞 턱, 받침판 둘
    rib = R.rib
    ax.fill([float(rib.x0), x1 - pl, x1 - pl, float(rib.x0)], [top, top, top + float(rib.h), top + float(rib.h)], color=C_PRINT, lw=0, zorder=2)
    web_top = top + 13.0
    roll = P.foot_parts.roll_servo_pocket
    xh = float(roll.x[0]) - 0.5                               # 뒤 받침판 앞면(서보 몸체 뒤)
    for xw in (xh - pl, x1 - pl):
        ax.fill([xw, xw + pl, xw + pl, xw], [top, top, web_top, web_top], color=C_PRINT, lw=0, zorder=2)
    ax.axhline(0, color=INK, lw=1.0, zorder=1)
    ax.plot([0, 0], [-1.6, top + 14.5], color=SUB, lw=0.8, ls=(0, (6, 3, 1, 3)), zorder=1)
    ax.text(0, top + 15.0, "발목 축", ha="center", va="bottom", fontsize=8.5, color=SUB)

    def dim(xa_, xb_, y, text, up=True):
        ax.annotate("", (xa_, y), (xb_, y), arrowprops=dict(arrowstyle="<->", color=C_ACC, lw=0.9, shrinkA=0, shrinkB=0))
        ax.text((xa_ + xb_) / 2, y + (0.5 if up else -0.5), text, ha="center", va="bottom" if up else "top", fontsize=8.5, color=C_ACC)
    dim(xa, xb, -2.2, f"평평한 구간 {F['flat_len']:g} mm ({xa:g} ~ +{xb:g})", up=False)
    dim(xm, xa, -5.6, f"뒤꿈치 호 R{float(R.heel_r):g} — 끝에서 {F['heel_deg']:.0f}°", up=False)
    dim(xb, te, -5.6, f"앞꿈치 호 R{float(R.toe_r):g} — 끝에서 {F['toe_deg']:.0f}°", up=False)
    ax.text(x1 + 1.5, leg.sole_height(P, x1) + pad, f"앞 끝(맨 출력물)\n바닥에서 {leg.sole_height(P, x1):g} mm, 판 살 {F['t_tip']:g} mm\n발끝을 {F['tip_touch_deg']:.1f}° 내리면 닿음", fontsize=8, color=INK, va="center", ha="left")
    ax.text(x0 - 1.5, leg.sole_height(P, x0) + 0.5, f"바깥 띠(맨 출력물)\n바닥에서 {leg.sole_height(P, xm - 1e-6):g}~{leg.sole_height(P, x0):g} mm, 판 살 {F['t_strip_front']:g}~{F['t_strip_end']:g} mm\n발끝을 {F['strip_touch_deg']:.1f}° 들면 닿음", fontsize=8,
            color=INK, va="center", ha="right")
    ax.text(float(rib.x0) - 1.0, top + float(rib.h) + 0.6, "덧살 · 앞 턱", fontsize=8, color=SUB, ha="right", va="bottom")
    ax.text((xm + te) / 2, 0.9, "고무 패드 2 mm", fontsize=8, color="white", ha="center", va="center", zorder=5)
    ax.text(xh - pl / 2, web_top + 0.6, "뒤 받침판 ↑", fontsize=8, color=SUB, ha="center", va="bottom")
    ax.text(x1 - pl / 2, web_top + 0.6, "앞 받침판 ↑", fontsize=8, color=SUB, ha="center", va="bottom")
    ax.set_aspect("equal")
    ax.set_xlim(x0 - 38, x1 + 36)
    ax.set_ylim(-9.0, top + 17.5)
    ax.set_xticks([x0, xm, xa, 0, xb, te, x1])
    ax.set_xticklabels([f"{v:g}" for v in (x0, xm, xa, 0, xb, te, x1)], fontsize=8, color=SUB)
    ax.set_yticks([])
    for s in ("left", "right", "top"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(LINE)
    ax.tick_params(axis="x", colors=SUB, length=3)
    ax.set_xlabel("발목 축에서 앞으로 (mm)", fontsize=8.5, color=SUB)
    if title:
        ax.set_title(title, fontsize=10.5, color=INK, loc="left", pad=6)
    return F


def compare(ax, shapes: list):
    """접촉면만 겹쳐 그린다: [(이름, P 또는 (xs, hs))]."""
    cols = [SUB, C_ACC, "#d1622b", "#1a9c6b"]
    for (name, src), col in zip(shapes, cols):
        if isinstance(src, tuple):
            xs, hs = src
        else:
            x0, xm, x1 = leg.sole_x(src)
            xs = np.linspace(x0, x1, 800)
            hs = np.array([leg.sole_height(src, float(x)) for x in xs])
        ax.plot(xs, hs, color=col, lw=1.6, label=name)
    ax.axhline(0, color=INK, lw=0.8)
    ax.set_aspect("equal")
    ax.set_yticks([0, 4, 8, 12])
    ax.tick_params(colors=SUB, labelsize=8, length=3)
    for s in ("right", "top"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(LINE)
    ax.set_xlabel("발목 축에서 앞으로 (mm)", fontsize=8.5, color=SUB)
    ax.set_ylabel("바닥 위 (mm)", fontsize=8.5, color=SUB)
    ax.legend(fontsize=8.5, frameon=False, loc="upper center", ncol=len(shapes))
    ax.set_title("바닥에 닿는 면 — 평가한 이상 모양과 만들 수 있는 모양", fontsize=10.5, color=INK, loc="left", pad=6)


def ideal_profile(P, r: float = 52.0, flat=(-20.0, 29.0)):
    """W2·W3 단계가 평가한 굴림 발바닥(가운데 평평 + 반지름 r인 호가 발판 끝까지 — params/walk.yaml rl.rocker)."""
    x0, _xm, x1 = leg.sole_x(P)
    xs = np.linspace(x0, x1, 800)
    hs = np.array([0.0 if flat[0] <= x <= flat[1] else r - math.sqrt(r * r - (x - (flat[0] if x < flat[0] else flat[1])) ** 2) for x in xs])
    return xs, hs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--params", default=None)
    ap.add_argument("--out", default=str(OUT))
    ap.add_argument("--compare", nargs="*", default=[])       # 이름=yaml
    a = ap.parse_args()
    _font()
    P = load(a.params) if a.params else load()
    from sim import walk
    rk = walk.cfg()["rl"]["rocker"]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10.5, 6.4), dpi=170, gridspec_kw={"height_ratios": [1.5, 1.0]})
    F = draw(P, a1, "굴림 발판 옆모습(바깥쪽에서 봄)")
    shapes = [("평가한 이상 모양", ideal_profile(P, 1000.0 * rk["r"], (1000.0 * rk["x_heel"], 1000.0 * rk["x_toe"])))]
    for item in a.compare:
        name, path = item.split("=")
        shapes.append((name, load(path)))
    shapes.append(("설계 발판", P))
    compare(a2, shapes)
    fig.tight_layout()
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out)
    print(f"[foot_figure] {out}", {k: (round(v, 2) if isinstance(v, float) else v) for k, v in F.items()})


if __name__ == "__main__":
    main()
