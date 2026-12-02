"""상자 모델 MJCF 생성(단계 1). params → cad/assemblies/skeleton → sim/mjcf/box_<placement>.xml

    python -m sim.scripts.gen_mjcf            # 두 배치(backpack, inside) 모두

- 단위: MJCF는 m·kg, 각도는 deg(compiler angle="degree").
- 관절: SPEC 3장 이름 그대로, 범위는 params joint_ranges.
- 질량: 상자마다 params 질량 예산을 나눈 값(mass_split_g). 관성은 MuJoCo가 상자에서 계산.
- 충돌: 구조 상자만. 부모-자식은 MuJoCo가 뺀다. 영점 자세에서 이미 겹치는 쌍(고관절처럼 축이 한 점에
  모인 곳)은 '처음부터 겹침'으로 보고 exclude에 적는다 — 그 쌍의 간섭은 단계 2 CAD에서 본다.
- 액추에이터는 단계 3에서 넣는다.
"""
from __future__ import annotations

import mujoco

from cad import ROOT
from cad.assemblies import skeleton as sk
from cad.params import load

MM = 0.001
G = 0.001
OUT = ROOT / "software" / "sim" / "mjcf"
COLORS = {  # 보이는 색만(그림용). 치수·질량과 무관
    "shell": (0.66, 0.68, 0.72, 1.0),
    "servo": (0.36, 0.37, 0.40, 1.0),
    "head": (0.50, 0.52, 0.56, 1.0),
    "phone": (0.06, 0.07, 0.09, 1.0),
    "battery": (0.92, 0.55, 0.15, 1.0),
    "opencr": (0.20, 0.62, 0.36, 1.0),
}
FLOOR_RGBA = (0.85, 0.85, 0.82, 1.0)


def _f(v):
    return " ".join(f"{x:.6g}" for x in v)


def _rgba(box, alpha):
    c = list(COLORS.get(box.kind, COLORS["shell"]))
    if box.name in alpha:
        c[-1] = alpha[box.name]
    return c


def to_xml(links, model_name, exclude=(), alpha=None, floor=True) -> str:
    alpha = alpha or {}
    children = {}
    for L in links.values():
        children.setdefault(L.parent, []).append(L)
    root = next(L for L in links.values() if L.parent is None)
    sole = min(b.center[2] - b.size[2] / 2 for L in links.values() for b in L.boxes)

    def body(L, depth):
        ind = "  " * depth
        parent_origin = links[L.parent].origin if L.parent else (0.0, 0.0, -sole)
        pos = [(L.origin[k] - (parent_origin[k] if L.parent else 0.0)) * MM for k in range(len(sk.XYZ))]
        if not L.parent:
            pos = [0.0, 0.0, -sole * MM]
        out = [f'{ind}<body name="{L.name}" pos="{_f(pos)}">']
        if L.parent is None:
            out.append(f'{ind}  <freejoint name="root"/>')
        else:
            out.append(f'{ind}  <joint name="{L.joint}" type="hinge" axis="{_f(L.axis)}" range="{_f(L.range)}"/>')
        for b in L.boxes:
            half = [s / 2 * MM for s in b.size]
            rel = [(b.center[k] - L.origin[k]) * MM for k in range(len(sk.XYZ))]
            col = 'contype="1" conaffinity="1"' if b.collide else 'contype="0" conaffinity="0" group="1"'
            out.append(f'{ind}  <geom name="{b.name}" type="box" size="{_f(half)}" pos="{_f(rel)}" '
                       f'mass="{b.mass * G:.6g}" rgba="{_f(_rgba(b, alpha))}" {col}/>')
        for c in children.get(L.name, []):
            out += body(c, depth + 1)
        out.append(f"{ind}</body>")
        return out

    lines = [
        "<!-- 자동 생성 파일 — 손으로 고치지 않는다. python -m sim.scripts.gen_mjcf (params/robot.yaml) -->",
        f'<mujoco model="{model_name}">',
        '  <compiler angle="degree" autolimits="true" inertiafromgeom="true"/>',
        '  <option timestep="0.002" gravity="0 0 -9.81"/>',
        '  <visual><global offwidth="3200" offheight="3200"/><quality shadowsize="0"/>'
        '<headlight ambient="0.45 0.45 0.45" diffuse="0.45 0.45 0.45" specular="0.05 0.05 0.05"/></visual>',
        "  <worldbody>",
        '    <light directional="true" pos="0 0 2" dir="-0.3 0.3 -1" diffuse="0.5 0.5 0.5"/>',
    ]
    if floor:
        lines.append(f'    <geom name="floor" type="plane" size="0.5 0.5 0.01" rgba="{_f(FLOOR_RGBA)}" '
                     'contype="1" conaffinity="1"/>')
    lines += body(root, 2)
    lines.append("  </worldbody>")
    if exclude:
        lines.append("  <contact>")
        lines += [f'    <exclude body1="{a}" body2="{b}"/>' for a, b in exclude]
        lines.append("  </contact>")
    lines.append("</mujoco>")
    return "\n".join(lines) + "\n"


def contact_pairs(model, data, ignore=("floor",)) -> set:
    """지금 자세에서 닿는 몸체 쌍(이름 정렬)."""
    pairs = set()
    for i in range(data.ncon):
        c = data.contact[i]
        g1, g2 = model.geom(c.geom1).name, model.geom(c.geom2).name
        if g1 in ignore or g2 in ignore:
            continue
        b1 = model.body(model.geom_bodyid[c.geom1]).name
        b2 = model.body(model.geom_bodyid[c.geom2]).name
        pairs.add(tuple(sorted((b1, b2))))
    return pairs


def build_xml(P=None, placement="backpack", alpha=None):
    """(xml, 영점 겹침 쌍)."""
    P = P or load()
    links = sk.build(P, placement)
    name = f"phone_humanoid_box_{placement}"
    xml0 = to_xml(links, name, alpha=alpha)
    m = mujoco.MjModel.from_xml_string(xml0)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    base = sorted(contact_pairs(m, d))
    return to_xml(links, name, exclude=base, alpha=alpha), base


def write_all(P=None) -> dict:
    P = P or load()
    OUT.mkdir(parents=True, exist_ok=True)
    out = {}
    for pl in sk.PLACEMENTS:
        xml, base = build_xml(P, pl)
        path = OUT / f"box_{pl}.xml"
        path.write_text(xml, encoding="utf-8")
        out[pl] = {"path": path, "baseline": base}
    return out


if __name__ == "__main__":
    for pl, r in write_all().items():
        print(pl, r["path"].relative_to(ROOT), "영점 겹침 제외:", r["baseline"])
