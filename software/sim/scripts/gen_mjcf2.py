"""단계 2 MJCF: 부품 CAD의 기본 형상(상자·원기둥)을 충돌 형상으로, 질량은 부품 질량을 형상 부피 비로 나눠 넣는다.

    python -m sim.scripts.gen_mjcf2          # sim/mjcf/robot_stage2.xml

- 부모-자식 링크 사이 접촉도 본다(filterparent 끔). 같은 링크 안 형상끼리는 MuJoCo가 보지 않는다.
- 충돌 형상은 params frame.gap의 일부만큼 줄이지 않는다 — 부품 사이 틈은 CAD에서 이미 잡았다. 맞닿는 면(혼 판 등)은
  같은 링크에 있어 접촉으로 세지 않는다.
- 액추에이터·정밀 관성은 단계 3에서 넣는다.
"""
from __future__ import annotations

import mujoco

from cad import ROOT
from cad.assemblies import robot as rb
from cad.params import load

MM = 0.001
G = 0.001
OUT = ROOT / "software" / "sim" / "mjcf"
COLORS = {
    "bracket": (0.82, 0.83, 0.86, 1.0), "shell": (0.30, 0.31, 0.34, 1.0), "foot": (0.25, 0.26, 0.29, 1.0),
    "hand": (0.30, 0.31, 0.34, 1.0), "head": (0.30, 0.31, 0.34, 1.0), "servo": (0.10, 0.10, 0.11, 1.0),
    "horn": (0.55, 0.56, 0.58, 1.0), "phone": (0.03, 0.03, 0.04, 1.0), "battery": (0.92, 0.55, 0.15, 1.0),
    "pcb": (0.15, 0.50, 0.30, 1.0), "pad": (0.12, 0.12, 0.12, 1.0), "magnet": (0.6, 0.6, 0.65, 1.0),
}
QUAT = {"x": "0.7071068 0 0.7071068 0", "y": "0.7071068 -0.7071068 0 0", "z": "1 0 0 0"}


def _f(v):
    return " ".join(f"{x:.6g}" for x in v)


def to_xml(P, links, parts, masses, name="phone_humanoid_stage2") -> str:
    children = {}
    for L in links.values():
        children.setdefault(L.parent, []).append(L)
    by_link = {}
    for p in parts:
        by_link.setdefault(p.link, []).append(p)
    lo_z = min(pr.bounds()[0][2] for p in parts for pr in p.add)

    def body(L, depth):
        ind = "  " * depth
        if L.parent is None:
            pos = (0.0, 0.0, -lo_z * MM)
        else:
            po = links[L.parent].origin
            pos = tuple((L.origin[k] - po[k]) * MM for k in range(len(L.origin)))
        out = [f'{ind}<body name="{L.name}" pos="{_f(pos)}">']
        if L.parent is None:
            out.append(f'{ind}  <freejoint name="root"/>')
        else:
            out.append(f'{ind}  <joint name="{L.joint}" type="hinge" axis="{_f(L.axis)}" range="{_f(L.range)}"/>')
        for p in by_link.get(L.name, []):
            vol = sum(pr.volume() for pr in p.add) or 1.0
            m = masses.get(p.name, 0.0)
            for i, pr in enumerate(p.add):
                rel = tuple((pr.center[k] - L.origin[k]) * MM for k in range(len(pr.center)))
                rgba = COLORS.get(p.kind, COLORS["bracket"])
                col = 'contype="1" conaffinity="1"' if p.collide else 'contype="0" conaffinity="0" group="1"'
                gm = max(m * pr.volume() / vol, 0.0) * G
                if pr.kind == "box":
                    shape = f'type="box" size="{_f([s / 2 * MM for s in pr.size])}"'
                else:
                    r, ln = pr.size
                    shape = f'type="cylinder" size="{_f([r * MM, ln / 2 * MM])}" quat="{QUAT[pr.axis]}"'
                out.append(f'{ind}  <geom name="{p.name}__{i}" {shape} pos="{_f(rel)}" mass="{gm:.6g}" '
                           f'rgba="{_f(rgba)}" {col}/>')
        for c in children.get(L.name, []):
            out += body(c, depth + 1)
        out.append(f"{ind}</body>")
        return out

    root = next(L for L in links.values() if L.parent is None)
    lines = [
        "<!-- 자동 생성 파일 — 손으로 고치지 않는다. python -m sim.scripts.gen_mjcf2 (params/robot.yaml + cad) -->",
        f'<mujoco model="{name}">',
        '  <compiler angle="degree" autolimits="true" inertiafromgeom="true" boundmass="1e-6" boundinertia="1e-12"/>',
        '  <option timestep="0.002" gravity="0 0 -9.81"><flag filterparent="disable"/></option>',
        '  <visual><global offwidth="3200" offheight="3200"/><quality shadowsize="0"/>'
        '<headlight ambient="0.45 0.45 0.45" diffuse="0.45 0.45 0.45" specular="0.05 0.05 0.05"/></visual>',
        "  <worldbody>",
        '    <light directional="true" pos="0 0 2" dir="-0.3 0.3 -1" diffuse="0.5 0.5 0.5"/>',
    ]
    lines += body(root, 2)
    lines += ["  </worldbody>", "</mujoco>"]
    return "\n".join(lines) + "\n"


def build_xml(P=None):
    P = P or load()
    A = rb.assembly(P, cad_mass=True)
    return to_xml(P, A["links"], A["parts"], A["masses"])


def contact_pairs(model, data) -> set:
    """지금 자세에서 닿는 (링크, 링크, 부품, 부품) 묶음."""
    out = set()
    for i in range(data.ncon):
        c = data.contact[i]
        if c.dist > 0:
            continue
        b1 = model.body(model.geom_bodyid[c.geom1]).name
        b2 = model.body(model.geom_bodyid[c.geom2]).name
        g1 = model.geom(c.geom1).name.split("__")[0]
        g2 = model.geom(c.geom2).name.split("__")[0]
        (b1, g1), (b2, g2) = sorted(((b1, g1), (b2, g2)))
        out.add((b1, b2, g1, g2))
    return out


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    xml = build_xml()
    path = OUT / "robot_stage2.xml"
    path.write_text(xml, encoding="utf-8")
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    print(path.relative_to(ROOT), "영점 접촉:", sorted(contact_pairs(m, d)))
