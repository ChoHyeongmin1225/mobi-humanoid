"""v2 전체 초안: 몸통 + 두 다리 + 두 팔 + 목 · 머리(폰). 오른쪽은 왼쪽의 거울상이다.

    python -m cad.v2.robot           # 부품 표(부피 · 무게 어림) + 영점 자세 겹침 + 그림(out/v2/cad/robot_draft.png)
"""
from __future__ import annotations

from pathlib import Path

from build123d import Plane, mirror

from cad.v2 import leg, style, torso, upper
from cad.v2.params import ROOT, load

OUT = ROOT / "out" / "v2" / "cad"
MASS_JSON = Path(__file__).resolve().parent / "print_mass.json"
PLA = 1.24e-3          # g/mm³
SKIN = 1.25            # 겉에서 꽉 차는 깊이(mm): 외벽 3줄(0.45 × 3 — 겹침을 빼면 1.25쯤), 윗면 · 밑면 4층(0.8)
INFILL = 0.18          # 그 안쪽 채움 비(채움 15% + 벽과 만나는 곳) — 슬라이서 값과 대조한다(python -m cad.v2.slice)


# 그림의 색 묶음. black = 처음 참고 그림(hardware/refs/front.png)의 색: 검정 몸 + 빛나는 민트(2026-12-09 밤 사용자). white = 밝은 껍데기 + 어두운 관절
THEMES = {
    "black": {"shell": (0.175, 0.178, 0.183, 1.0), "panel": (0.27, 0.275, 0.285, 1.0), "joint": (0.115, 0.117, 0.121, 1.0), "servo": (0.075, 0.077, 0.08, 1.0),
              "part": (0.95, 0.60, 0.20, 1.0), "phone": (0.07, 0.072, 0.076, 1.0), "accent": (0.50, 1.0, 0.78, 1.0), "face": (0.50, 1.0, 0.78, 1.0),
              "bg": (0.914, 0.906, 0.859)},
    "white": {"shell": (0.94, 0.94, 0.92, 1.0), "panel": (0.94, 0.94, 0.92, 1.0), "joint": (0.30, 0.32, 0.36, 1.0), "servo": (0.13, 0.14, 0.16, 1.0),
              "part": (0.95, 0.60, 0.20, 1.0), "phone": (0.07, 0.08, 0.10, 1.0), "accent": (0.10, 0.70, 0.74, 1.0), "face": (0.75, 0.97, 1.0, 1.0),
              "bg": (0.955, 0.958, 0.962)},
}
THEME = "black"
COLOR = THEMES[THEME]
JOINT_PARTS = ("hip_yoke", "hip_block", "ankle_block", "neck_yoke", "tray", "deck")       # 가장 어두운 색으로 뽑는 출력물(관절 쪽)
PANEL_PARTS = ("femur",)                                                                  # 조금 밝은 회색으로 뽑는 출력물(참고 그림의 허벅지 판)
ACCENT_PARTS = ("emblem",)


def color_of(name: str, kind: str, theme: str | None = None) -> tuple:
    C = THEMES[theme or THEME]
    base = name[2:] if name[:2] in ("l_", "r_") else name
    if kind == "print":
        return C["accent"] if base in ACCENT_PARTS else C["joint"] if base in JOINT_PARTS else C["panel"] if base in PANEL_PARTS else C["shell"]
    return C[kind]


def solids(P) -> list:
    """[(이름, 솔리드, 종류)] — 영점 자세의 모든 것. 종류: print · servo · part(배터리 · 보드) · phone."""
    out = []
    tp = {**torso.parts(P), **torso.trim(P)}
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


MIRRORED = ("hip_yaw", "hip_roll", "ankle_roll", "shoulder_roll", "neck_pan")       # x · z축 관절: 오른쪽은 왼쪽 형상을 반대 각으로 놓고 거울에 비춘다


def posed_solids(P, q: dict) -> list:
    """관절 각 q(°, 이름은 l_knee · r_elbow · neck_pan처럼)로 놓은 온몸 [(이름, 솔리드, 종류)]. 각도의 부호는 로봇 규칙(오른쪽 바깥 = −)."""
    out = []
    tp = {**torso.parts(P), **torso.trim(P)}
    out += [(n, s, "print") for n, s in tp.items()]
    out += [(n, s, "part" if n in ("battery", "controller") else "servo") for n, s in torso.contents(P).items()]
    lb, ub = leg.link_solids(P), upper.link_solids(P)
    for side in ("l", "r"):
        sub = {k[2:]: v for k, v in q.items() if k.startswith(side + "_")}
        if side == "r":
            sub = {k: (-v if k in MIRRORED else v) for k, v in sub.items()}
        both = {**leg.posed(P, sub, lb), **{k: v for k, v in upper.posed(P, sub, ub).items() if k in ("shoulder", "upper_arm", "forearm")}}
        for lst in both.values():
            for n, s, k in lst:
                out.append((f"{side}_{n}", s if side == "l" else mirror(s, Plane.XZ), k))
    head = upper.posed(P, {k: v for k, v in q.items() if k.startswith("neck_")}, ub)
    out += [x for k in ("neck", "head") for x in head[k]]
    return out


def estimate_mass(solid) -> float:
    """출력물 무게 어림(g): 겉에서 SKIN mm는 꽉 차고(외벽 · 윗면 · 밑면), 그 안쪽은 INFILL만큼만 찬다. 얇은 벽(2.5 mm 아래)은 통째로 찬 것으로 나온다."""
    m = style.mesh_props(solid)
    v, a = m["volume"], m["area"]
    shell = min(v, a * SKIN)
    return PLA * (shell + INFILL * (v - shell))


_SLICED = {}


def sliced() -> dict:
    """슬라이서로 잰 부품 무게 표(hardware/cad/v2/print_mass.json — python -m cad.v2.slice가 쓴다). 없으면 빈 표."""
    if not _SLICED and MASS_JSON.exists():
        import json
        _SLICED.update(json.loads(MASS_JSON.read_text(encoding="utf-8"))["parts"])
    return _SLICED


def print_mass(name: str, solid) -> float:
    """출력물 무게(g): 슬라이서로 잰 값(부피가 그때와 2% 안으로 같을 때), 아니면 어림 식."""
    base = name[2:] if name[:2] in ("l_", "r_") else name
    row = sliced().get(base)
    if row and abs(style.vol(solid) / 1000.0 - row["volume_cm3"]) <= 0.02 * row["volume_cm3"]:
        return float(row["g"])
    return estimate_mass(solid)


def table(P, sol=None) -> dict:
    S = P.servo
    rows, tot = [], {"print": 0.0, "servo": 0.0, "part": 0.0, "phone": 0.0}
    for n, s, k in (sol or solids(P)):
        if k == "print":
            m = print_mass(n, s)
        elif k == "servo":
            m = S.mass
        elif k == "phone":
            m = P.head.phone_mass
        else:
            m = P.battery.mass if n == "battery" else P.controller.mass
        tot[k] += m
        rows.append((n, k, style.vol(s) / 1000.0, m))
    return {"rows": rows, "total": tot, "sum": sum(tot.values())}


def height(P, sol=None) -> float:
    zs = [s.bounding_box() for _, s, _ in (sol or solids(P))]
    return max(b.max.Z for b in zs) - min(b.min.Z for b in zs)


def _sheet(ims, title: str, path: Path):
    from PIL import Image, ImageDraw
    from cad.scene import font
    W, H = sum(i.size[0] for i in ims), max(i.size[1] for i in ims) + 64
    out = Image.new("RGB", (W, H), "white")
    x = 0
    for im in ims:
        out.paste(im, (x, 64 + (H - 64 - im.size[1]) // 2))
        x += im.size[0]
    ImageDraw.Draw(out).text((14, 12), title, fill=(20, 20, 20), font=font(30))
    path.parent.mkdir(parents=True, exist_ok=True)
    out.save(path)
    return path


def look_items(P, sol=None, theme: str | None = None) -> list:
    """겉모양 그림에 쓰는 것들: 몸통 안에 든 것은 빼고, 화면의 얼굴을 더한다."""
    from cad import render
    inside = set(torso.contents(P)) | {"tray", "deck"}
    items = [render.Item(n, s, color_of(n, k, theme)) for n, s, k in (sol or solids(P)) if n not in inside]
    items.append(render.Item("face", upper.face(P), THEMES[theme or THEME]["face"]))
    return items


def figure(P, path: Path, sol=None):
    """겉모양 그림: 앞 · 앞 왼쪽 · 옆 · 뒤 왼쪽(바닥 그림자)."""
    from PIL import Image, ImageDraw
    from cad import render
    from cad.scene import font
    sol = sol or solids(P)
    items = look_items(P, sol)
    floor = min(s.bounding_box().min.Z for _, s, _ in sol)
    ims = []
    for cap, d in (("앞", (1.0, 0.0, 0.0)), ("앞 왼쪽", (1.0, 0.8, 0.3)), ("옆", (0.0, 1.0, 0.0)), ("뒤 왼쪽", (-1.0, 0.8, 0.3))):
        arr, _ = render.render_view(items, d, (0, 0, 1), px=1000, shadow=True, floor_z=floor)
        im = Image.fromarray(arr)
        ImageDraw.Draw(im).text((14, 10), cap, fill=(30, 30, 30), font=font(26))
        ims.append(im)
    t = table(P, sol)
    return _sheet(ims, f"Mobi v2 — 키 {height(P, sol):.0f} mm, 약 {t['sum']:.0f} g(폰 {P.head.phone_mass:.0f} g 포함). 밝은 색 = 껍데기, 어두운 색 = 서보와 관절", path)


def main():
    P = load()
    sol = solids(P)
    t = table(P, sol)
    seen = set()
    print(f"{'부품':22s} {'종류':6s} {'부피 cm³':>9s} {'무게 g':>7s}")
    for n, k, v, m in t["rows"]:
        base = n[2:] if n[:2] in ("l_", "r_") else n
        if k != "print" or base in seen:
            continue
        seen.add(base)
        print(f"{base:22s} {k:6s} {v:9.1f} {m:7.1f}" + ("  × 2" if n[:2] in ("l_", "r_") else ""))
    print(f"출력물 {t['total']['print']:.0f} g + 서보 {t['total']['servo']:.0f} g + 배터리 · 보드 {t['total']['part']:.0f} g + 폰 {t['total']['phone']:.0f} g = {t['sum']:.0f} g, 키 {height(P, sol):.0f} mm")
    print(figure(P, OUT / "robot_draft.png", sol))


if __name__ == "__main__":
    main()
