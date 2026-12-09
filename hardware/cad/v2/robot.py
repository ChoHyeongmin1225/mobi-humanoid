"""v2 전체 초안: 몸통 + 두 다리 + 두 팔 + 목 · 머리(폰). 오른쪽은 왼쪽의 거울상이다.

    python -m cad.v2.robot           # 부품 표(부피 · 무게 어림) + 영점 자세 겹침 + 그림(out/v2/cad/robot_draft.png)
"""
from __future__ import annotations

from pathlib import Path

from build123d import Plane, mirror

from cad.v2 import leg, torso, upper
from cad.v2.params import ROOT, load

OUT = ROOT / "out" / "v2" / "cad"
PLA = 1.24e-3          # g/mm³
FILL = 0.6             # 출력물의 실제 무게 ÷ 꽉 채운 무게(벽 + 채움 15% 어림 — 슬라이서로 다시 잰다)


def solids(P) -> list:
    """[(이름, 솔리드, 종류)] — 영점 자세의 모든 것. 종류: print · servo · part(배터리 · 보드) · phone."""
    out = []
    tp = torso.parts(P)
    out += [(n, s, "print") for n, s in tp.items()]
    out += [(n, s, "part" if n in ("battery", "controller") else "servo") for n, s in torso.contents(P).items()]
    left = [x for lst in leg.link_solids(P).values() for x in lst]
    arm = upper.link_solids(P)
    left += [x for k in ("shoulder", "upper_arm", "forearm") for x in arm[k]]
    for n, s, k in left:
        out.append((f"l_{n}", s, k))
        out.append((f"r_{n}", mirror(s, Plane.XZ), k))
    out += [x for k in ("neck", "head") for x in arm[k]]
    return out


def table(P) -> dict:
    S = P.servo
    rows, tot = [], {"print": 0.0, "servo": 0.0, "part": 0.0, "phone": 0.0}
    for n, s, k in solids(P):
        if k == "print":
            m = s.volume * PLA * FILL
        elif k == "servo":
            m = S.mass
        elif k == "phone":
            m = P.head.phone_mass
        else:
            m = P.battery.mass if n == "battery" else P.controller.mass
        tot[k] += m
        rows.append((n, k, s.volume / 1000.0, m))
    return {"rows": rows, "total": tot, "sum": sum(tot.values())}


def height(P) -> float:
    zs = [s.bounding_box() for _, s, _ in solids(P)]
    return max(b.max.Z for b in zs) - min(b.min.Z for b in zs)


def figure(P, path: Path):
    from PIL import Image, ImageDraw
    from cad import render
    from cad.scene import font
    col = {"print": (0.82, 0.84, 0.88, 1.0), "servo": (0.20, 0.32, 0.62, 1.0), "part": (0.95, 0.60, 0.20, 1.0), "phone": (0.10, 0.12, 0.16, 1.0)}
    items = [render.Item(n, s, col[k]) for n, s, k in solids(P) if not (k in ("servo", "part") and n in torso.contents(P))]
    ims = []
    for cap, d in (("앞", (1.0, 0.0, 0.0)), ("앞 왼쪽", (1.0, 0.8, 0.3)), ("옆", (0.0, 1.0, 0.0)), ("뒤 왼쪽", (-1.0, 0.8, 0.3))):
        arr, _ = render.render_view(items, d, (0, 0, 1), px=900)
        im = Image.fromarray(arr)
        ImageDraw.Draw(im).text((14, 10), cap, fill=(30, 30, 30), font=font(26))
        ims.append(im)
    W, H = sum(i.size[0] for i in ims), max(i.size[1] for i in ims) + 64
    out = Image.new("RGB", (W, H), "white")
    x = 0
    for im in ims:
        out.paste(im, (x, 64))
        x += im.size[0]
    t = table(P)
    ImageDraw.Draw(out).text((14, 12), f"Mobi v2 전체 초안 — 키 {height(P):.0f} mm, 약 {t['sum']:.0f} g(폰 {P.head.phone_mass:.0f} g 포함). 파랑 = 서보",
                             fill=(20, 20, 20), font=font(30))
    path.parent.mkdir(parents=True, exist_ok=True)
    out.save(path)
    return path


def main():
    P = load()
    t = table(P)
    seen = set()
    print(f"{'부품':22s} {'종류':6s} {'부피 cm³':>9s} {'무게 g':>7s}")
    for n, k, v, m in t["rows"]:
        base = n[2:] if n[:2] in ("l_", "r_") else n
        if k != "print" or base in seen:
            continue
        seen.add(base)
        print(f"{base:22s} {k:6s} {v:9.1f} {m:7.1f}" + ("  × 2" if n[:2] in ("l_", "r_") else ""))
    print(f"출력물 {t['total']['print']:.0f} g + 서보 {t['total']['servo']:.0f} g + 배터리 · 보드 {t['total']['part']:.0f} g + 폰 {t['total']['phone']:.0f} g = {t['sum']:.0f} g, 키 {height(P):.0f} mm")
    print(figure(P, OUT / "robot_draft.png"))


if __name__ == "__main__":
    main()
