"""단계 3.3 그림: 기구 정지턱 위치(docs/reports/stage33/stops.png).

    python -m cad.stage33
"""
from __future__ import annotations

from cad.parts.stops import stop_prims


def figure(P=None):
    """정지턱 위치 그림(docs/reports/stage33/stops.png): 왼쪽 다리·왼팔·목, 출력 부품(회색) 위에 정지턱 상자(주황)."""
    from cad import ROOT, figures, render
    from cad.assemblies import robot as rb
    from cad.params import load
    from cad.stage2 import COLOR
    P = P or load()
    A = rb.assembly(P)
    stop_rgba = (0.93, 0.47, 0.13, 1.0)
    groups = {
        "왼쪽 다리(요 링크 ~ 발)": lambda p: p.link.startswith("l_") and any(k in p.link for k in rb.LEG_LINKS),
        "왼팔(어깨 ~ 손)": lambda p: p.link.startswith("l_") and any(k in p.link for k in rb.ARM_LINKS),
        "목·머리 아래(몸통 윗덮개 포함)": lambda p: p.link in ("neck", "head") or p.name == "torso_top",
    }
    panels = []
    for title, sel in groups.items():
        its = []
        for p in A["parts"]:
            if not sel(p) or p.solid is None:
                continue
            its.append(render.Item(p.name, p.solid, COLOR.get(p.kind, COLOR["bracket"])))
            for i, pr in enumerate(stop_prims(P, p.name)):
                its.append(render.Item(f"{p.name}_stop{i}", pr.solid(), stop_rgba))
        for v in ("side", "iso"):
            d, up = render.VIEWS_ROBOT[v]
            img, info = render.render_view(its, d, up, px=900)
            panels.append((img, f"{title} — {'옆' if v == 'side' else '등각'}", None))
    out = ROOT / "docs" / "reports" / "stage33" / "stops.png"
    out.parent.mkdir(parents=True, exist_ok=True)
    figures.panel_sheet(panels, out, "기구 정지턱(주황): 범위 + 5°에서 출력물끼리 닿는 상자 — 어깨 피치는 결정 대기", ncols=2)
    return out


if __name__ == "__main__":
    print(figure())
