"""단계 2.1 H: 배터리 팩 주문 그림(한 장). 몸통 배터리 칸 치수(cad/parts/torso.py)에서 뽑는다.

    python -m cad.battery_drawing      # docs/reports/stage21/battery_pack.png, .pdf

셀 Molicel INR18650-P28A 3개를 1열 3단(셀 축 좌우)으로 쌓은 3S1P, BMS는 맨 위 셀 위(팩 윗면), 출력선은 BMS에서
로봇 안쪽(뒤, −x)으로, 끝에 XT30 암. 그림의 외형은 몸통 칸에서 둘레 여유(battery_wrap)를 둔 최대값이다.
"""
from __future__ import annotations

import numpy as np

from cad import ROOT, figures  # noqa: F401 — 한글 글꼴
from cad.params import load

OUT = ROOT / "docs" / "reports" / "stage21"


def pack_geometry(P=None) -> dict:
    """칸에서 팩 최대 외형·BMS 자리·출력선 길이(mm)."""
    from cad.assemblies import robot as rb
    from cad.parts import torso
    P = P or load()
    A = rb.assembly(P, regions=("torso",))
    bat = next(p for p in A["parts"] if p.name == "battery")
    lo = np.min([pr.bounds()[0] for pr in bat.add], axis=0)
    hi = np.max([pr.bounds()[1] for pr in bat.add], axis=0)
    F = rb.frames(P)
    T = torso.layout(P, F)
    pb = P.battery_pack
    bms_top = hi[2] + pb.bms_h_max
    # BMS 자리(셀 위)가 비어 있는지: 다른 부품 형상과 겹치지 않아야 한다
    clash = []
    for p in A["parts"]:
        if p.name == "battery":
            continue
        for pr in p.add:
            a, b = pr.bounds()
            if np.all(np.minimum(b, [hi[0], hi[1], bms_top]) > np.maximum(a, [lo[0], lo[1], hi[2]])):
                clash.append(p.name)
                break
    # v0.16(SPEC v1.17): XT30은 배터리 칸 위쪽(BMS 위, 칸막이 배선 창 앞)에서 허브의 배터리 선과 맞물린다 — 윗덮개만 열면 뽑을 수 있다.
    # (v0.15까지는 칸막이 가운데 구멍을 지나 허브까지 가는 길이로 잡았는데, 그 구멍은 팩 뒷면에 가려 선이 지날 수 없었다)
    bw = P.torso_parts.bulkhead_window
    start = np.array([lo[0], 0.0, bms_top])                       # BMS 뒤 가장자리 위
    end = np.array([T["rib1"] + 8.0, (bw.y[0] + bw.y[1]) / 2, (bw.z[0] + bw.z[1]) / 2])   # 배선 창 앞 8 mm
    path = float(np.linalg.norm(end - start))
    lead = max(int(np.ceil((path * pb.lead_slack) / 10.0) * 10), int(pb.get("lead_min", 0)))
    return {"lo": lo, "hi": hi, "size": hi - lo, "bms_top": bms_top, "bms_clash": sorted(set(clash)),
            "lead_mm": lead, "lead_path_mm": round(path, 1), "cell_d": P.battery.cell_d_max, "cell_l": P.battery.cell_l_max,
            "wrap": P.torso_parts.battery_wrap}


def draw(P=None):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, FancyArrowPatch, Rectangle
    P = P or load()
    G = pack_geometry(P)
    pb = P.battery_pack
    sx, sy, sz = G["size"]
    bh = pb.bms_h_max
    d, L = G["cell_d"], G["cell_l"]
    n = 3
    ink, mute, cellc, bmsc = "#0b0b0b", "#52514e", "#cde2fb", "#fde4c8"
    fig = plt.figure(figsize=(11.7, 8.3))
    fig.suptitle("배터리 팩 주문 그림 — Molicel INR18650-P28A 3S1P (1열 3단, 셀 축 좌우)", fontsize=14, x=0.02, ha="left")

    def dim(ax, p0, p1, text, off, vertical=False):
        a = FancyArrowPatch(p0, p1, arrowstyle="<->", mutation_scale=8, lw=0.8, color=ink)
        ax.add_patch(a)
        mx, my = (p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2
        ax.text(mx + (off if vertical else 0), my + (0 if vertical else off), text, fontsize=8.5, ha="center",
                va="center", rotation=90 if vertical else 0, color=ink)

    # 정면(로봇 앞에서 본 것): 가로 = 좌우(y), 세로 = 위(z)
    ax = fig.add_axes([0.04, 0.30, 0.42, 0.58])
    ax.set_title("정면 (로봇 앞에서)", fontsize=10, loc="left")
    ax.add_patch(Rectangle((0, 0), sy, sz, fill=False, lw=1.4, ls="--", ec=ink))
    for k in range(n):
        y0 = (sy - L) / 2
        ax.add_patch(Rectangle((y0, G["wrap"] + k * (sz / n)), L, d, fc=cellc, ec=ink, lw=0.8))
        ax.text(sy / 2, G["wrap"] + k * (sz / n) + d / 2, f"셀 {k + 1}  ({'+' if k % 2 == 0 else '−'} 왼쪽 끝)", fontsize=8,
                ha="center", va="center")
    ax.add_patch(Rectangle((0, sz), sy, bh, fc=bmsc, ec=ink, lw=0.8, hatch="//"))
    ax.text(sy / 2, sz + bh / 2, f"BMS 자리 (3S, 두께 ≤ {bh:g})", fontsize=8, ha="center", va="center",
            bbox=dict(boxstyle="square,pad=0.15", fc="#ffffff", ec="none"))
    dim(ax, (0, -6), (sy, -6), f"{sy:.1f} 최대", -3)
    dim(ax, (sy + 6, 0), (sy + 6, sz), f"{sz:.1f} 최대(셀 칸)", 3, vertical=True)
    dim(ax, (sy + 14, 0), (sy + 14, sz + bh), f"{sz + bh:.1f} 최대(BMS 포함)", 3, vertical=True)
    ax.set_xlim(-8, sy + 26)
    ax.set_ylim(-14, sz + bh + 10)
    ax.set_aspect("equal")
    ax.axis("off")

    # 옆(왼쪽에서): 가로 = 앞뒤(x, 오른쪽이 로봇 앞), 세로 = 위
    ax = fig.add_axes([0.48, 0.30, 0.20, 0.58])
    ax.set_title("옆 (왼쪽에서, 오른쪽 = 로봇 앞)", fontsize=10, loc="left")
    ax.add_patch(Rectangle((0, 0), sx, sz, fill=False, lw=1.4, ls="--", ec=ink))
    for k in range(n):
        ax.add_patch(Circle((sx / 2, G["wrap"] + k * (sz / n) + d / 2), d / 2, fc=cellc, ec=ink, lw=0.8))
    ax.add_patch(Rectangle((0, sz), sx, bh, fc=bmsc, ec=ink, lw=0.8, hatch="//"))
    ax.annotate("", xy=(-22, sz + bh / 2), xytext=(0, sz + bh / 2), arrowprops=dict(arrowstyle="-|>", color=ink, lw=1.2))
    ax.text(-24, sz + bh / 2 + 4, f"출력선 {G['lead_mm']} mm\n→ XT30 암", fontsize=8.5, ha="right", va="bottom")
    dim(ax, (0, -6), (sx, -6), f"{sx:.1f}", -3)
    ax.set_xlim(-40, sx + 8)
    ax.set_ylim(-14, sz + bh + 10)
    ax.set_aspect("equal")
    ax.axis("off")

    # 위: 가로 = 좌우, 세로 = 앞뒤
    ax = fig.add_axes([0.70, 0.52, 0.28, 0.36])
    ax.set_title("위 (BMS 쪽)", fontsize=10, loc="left")
    ax.add_patch(Rectangle((0, 0), sy, sx, fc=bmsc, ec=ink, lw=1.0, hatch="//"))
    ax.annotate("", xy=(sy / 2, -16), xytext=(sy / 2, 0), arrowprops=dict(arrowstyle="-|>", color=ink, lw=1.2))
    ax.text(sy / 2 + 2, -12, "출력선(뒤 = 로봇 안쪽)", fontsize=8, ha="left", va="center")
    ax.text(sy / 2, sx + 4, "로봇 앞", fontsize=8, ha="center", color=mute)
    ax.set_xlim(-4, sy + 4)
    ax.set_ylim(-22, sx + 10)
    ax.set_aspect("equal")
    ax.axis("off")

    rows = [
        ("셀", f"Molicel INR18650-P28A × 3 (2.8 Ah, 연속 35 A), 3S1P 직렬 — 공칭 약 10.8 V, 약 30 Wh"),
        ("배열", "1열 3단, 셀 축 좌우(정면 그림). 끝판은 니켈 스트립 직렬, 셀 끝 절연지"),
        ("최대 외형", f"폭(좌우) {sy:.1f} × 깊이(앞뒤) {sx:.1f} × 높이 {sz:.1f} (셀 칸), BMS 포함 높이 {sz + bh:.1f}"),
        ("BMS", f"3S, 밸런싱 포함, 연속 {P.battery.bms_continuous_min_a} A 이상, 과충전·과방전·과전류·단락 보호. 맨 위 셀 위, 두께 ≤ {bh:g}"),
        ("출력", f"BMS 뒤쪽 가장자리에서 실리콘 {pb.lead_awg} AWG 빨강·검정 {G['lead_mm']} mm, 끝에 XT30 암(팩 쪽)"),
        ("퓨즈", f"+ 출력선 중간에 미니 블레이드 퓨즈 {P.battery.power_path.fuse_a} A 인라인 홀더(팩 업체에 맡기거나, 받은 뒤 + 선을 잘라 이어 붙인다)"),
        ("충전", "출력선으로 충전(몸통 뒤 USB-C PD 충전 IC, 12.6 V). 밸런스선 없음 — 밸런싱은 BMS"),
        ("포장", f"수축 튜브. 둘레 여유 {G['wrap']:g} mm 안 — 외형을 넘지 않을 것"),
        ("질량", f"{P.battery.mass} g 이하 목표(셀 약 47 g × 3 + BMS·포장)"),
    ]
    ax = fig.add_axes([0.04, 0.02, 0.94, 0.25])
    ax.axis("off")
    for i, (k, v) in enumerate(rows):
        ax.text(0.0, 1 - (i + 0.5) / len(rows), k, fontsize=9.5, fontweight="bold", va="center", transform=ax.transAxes)
        ax.text(0.10, 1 - (i + 0.5) / len(rows), v, fontsize=9.5, va="center", transform=ax.transAxes)
    note = "치수 mm. 몸통 배터리 칸(단계 2.1 CAD)에서 뽑음. 칸 위 BMS 자리에 다른 부품 없음" if not G["bms_clash"] else \
        f"주의: BMS 자리와 겹치는 부품 {G['bms_clash']}"
    fig.text(0.98, 0.005, note, fontsize=8, ha="right", color=mute)
    OUT.mkdir(parents=True, exist_ok=True)
    png, pdf = OUT / "battery_pack.png", OUT / "battery_pack.pdf"
    fig.savefig(png, dpi=130)
    fig.savefig(pdf)
    plt.close(fig)
    return png, pdf, G


if __name__ == "__main__":
    png, pdf, G = draw()
    print(png, pdf, {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in G.items()})
