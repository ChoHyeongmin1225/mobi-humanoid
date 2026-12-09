"""v2 CAD → 시뮬 모델의 숫자: 링크마다 질량 · 무게중심 · 관성과 관절 자리 · 충돌 상자를 적어 낸다.

    python -m cad.v2.sim_export        # → software/sim/v2/model_cad.json (학습 환경이 읽는다 — sim.v2.skeleton의 몸 'D')

출력 부품은 슬라이서로 잰 무게(print_mass.json — python -m cad.v2.slice), 서보 · 배터리 팩 · 보드 묶음 · 폰은 params의 질량, 나사 · 전선은 몸통에 한 덩어리로 더한다.
관절 범위는 겹침 검사(ranges.json — python -m cad.v2.ranges)로 잰 범위에서 여유 2°를 뺀 값이다(다리 · 팔 · 머리 모두). 형상은 솔리드마다 그 겉 상자(영점 자세, 세계 축) 하나다.
형상을 바꾼 뒤의 순서: cad.v2.slice → cad.v2.ranges → cad.v2.sim_export.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
from build123d import Plane, mirror

from cad.v2 import leg, ranges, robot, style, torso, upper
from cad.v2.params import ROOT, load

OUT = ROOT / "software" / "sim" / "v2" / "model_cad.json"
MISC_G = 40.0                      # 나사 · 전선(어림) — 몸통에 더한다
MARGIN = 2.0                       # 겹침 없는 범위에서 빼는 여유(°)
MIRRORED = ("hip_yaw", "hip_roll", "ankle_roll", "shoulder_roll")


def _range(lim, j: str, right: bool) -> list:
    """겹침 없는 범위(°)에서 여유를 뺀 관절 범위(rad). 오른쪽의 x · z축 관절은 부호를 뒤집는다."""
    lo, hi = (lim[j][0] + MARGIN if lim[j][0] < 0 else 0.0), (lim[j][1] - MARGIN if lim[j][1] > 0 else 0.0)
    lo, hi = (-hi, -lo) if (right and j in MIRRORED) else (lo, hi)
    return [math.radians(lo), math.radians(hi)]


def _mass(P, name: str, solid, kind: str) -> float:
    if kind == "print":
        return robot.print_mass(name, solid) / 1000.0
    if kind == "servo":
        return P.servo.mass / 1000.0
    if kind == "phone":
        return P.head.phone_mass / 1000.0
    return (P.battery.mass if name == "battery" else P.controller.mass) / 1000.0


def _inertial(P, items: list, extra_kg: float = 0.0) -> dict:
    """[(이름, 솔리드, 종류)] → 질량(kg), 무게중심(m), 무게중심 둘레 관성(kg·m², 세계 축)."""
    ms, cs, Is = [], [], []
    for n, s, k in items:
        m = _mass(P, n, s, k)
        mp = style.mesh_props(s)                                                      # 삼각망으로(곡면 솔리드는 OCCT 적분 값이 어긋난다)
        c = mp["com"] * 1e-3
        I = mp["inertia"] * (m / max(mp["volume"], 1e-9)) * 1e-6                      # 밀도 1 기준(mm⁵) → kg·m²
        ms.append(m), cs.append(c), Is.append(I)
    M = sum(ms) + extra_kg
    com = sum(m * c for m, c in zip(ms, cs)) / sum(ms)
    I = np.zeros((3, 3))
    for m, c, Ii in zip(ms, cs, Is):
        d = c - com
        I += Ii + m * (float(d @ d) * np.eye(3) - np.outer(d, d))
    I *= M / sum(ms)                                                                  # 나사 · 전선 몫은 같은 분포로
    return {"mass": M, "com": com.tolist(), "inertia": I.tolist()}


def _boxes(items: list) -> list:
    out = []
    for n, s, k in items:
        b = s.bounding_box()
        out.append({"name": n, "lo": [b.min.X * 1e-3, b.min.Y * 1e-3, b.min.Z * 1e-3], "hi": [b.max.X * 1e-3, b.max.Y * 1e-3, b.max.Z * 1e-3], "kind": k})
    return out


def _mir(items: list) -> list:
    return [(n, mirror(s, Plane.XZ), k) for n, s, k in items]


def _merge_box(solids: list) -> dict:
    bs = [x.bounding_box() for x in solids]
    lo = [min(getattr(b.min, a) for b in bs) * 1e-3 for a in "XYZ"]
    hi = [max(getattr(b.max, a) for b in bs) * 1e-3 for a in "XYZ"]
    return {"name": "shell", "lo": lo, "hi": hi, "kind": "shell"}


def build(P, R: dict | None = None) -> dict:
    """R = 관절 범위 표(ranges.json). 없으면 파일에서 읽는다."""
    lg, ug = leg.geom(P), upper.geom(P)
    R = R or ranges.load_ranges()
    lim = {**R["leg"], **R["arm"]}
    links = []
    tp, tc = torso.parts(P), torso.contents(P)
    trunk = [(n, s, "print") for n, s in tp.items()] + [(n, s, "part" if n in ("battery", "controller") else "servo") for n, s in tc.items()]
    c = torso.stack_box(P)
    imu = [(c["x0"] + c["x1"]) / 2e3, (c["y0"] + c["y1"]) / 2e3, (c["z0"] + P.controller.shield_top) / 1e3]
    links.append({"name": "trunk", "parent": None, "inertial": _inertial(P, trunk, MISC_G / 1000.0), "boxes": [_merge_box([tp["tub"], tp["lid"]])], "sites": {"imu": imu}})
    L = leg.link_solids(P)
    A = upper.link_solids(P)
    jf = leg.joint_frames(P)
    chain = [("hip_yaw", "hip_yaw_link", "trunk"), ("hip_roll", "hip_roll_link", "hip_yaw_link"), ("hip_pitch", "thigh", "hip_roll_link"),
             ("knee", "shin", "thigh"), ("ankle_pitch", "ankle_link", "shin"), ("ankle_roll", "foot", "ankle_link")]
    achain = [("shoulder_pitch", "shoulder", "trunk", 1, ug.sh), ("shoulder_roll", "upper_arm", "shoulder", 0, ug.R), ("elbow", "forearm", "upper_arm", 1, ug.E)]
    for s, sd in ((1, "l"), (-1, "r")):
        flip = (lambda items: items) if s > 0 else _mir
        for j, link, parent in chain:
            ax, p = jf[j]
            items = flip(L[link])
            row = {"name": f"{sd}_{link}", "parent": parent if parent == "trunk" else f"{sd}_{parent}", "joint": f"{sd}_{j}", "axis": ax,
                   "anchor": [p[0] * 1e-3, s * p[1] * 1e-3, p[2] * 1e-3], "range": _range(lim, j, s < 0),
                   "inertial": _inertial(P, items), "boxes": _boxes(items)}
            if link == "foot":
                F = P.foot
                row["sites"] = {f"{sd}_foot_site": [(lg.A[0] - F.heel + F.len / 2) * 1e-3, s * lg.A[1] * 1e-3, lg.sole * 1e-3]}
            links.append(row)
        for j, link, parent, ax, p in achain:
            items = flip(A[link])
            links.append({"name": f"{sd}_{link}", "parent": parent if parent == "trunk" else f"{sd}_{parent}", "joint": f"{sd}_{j}", "axis": ax,
                          "anchor": [p[0] * 1e-3, s * p[1] * 1e-3, p[2] * 1e-3], "range": _range(lim, j, s < 0),
                          "inertial": _inertial(P, items), "boxes": _boxes(items)})
    for j, link, parent, ax, p in (("neck_pan", "neck", "trunk", 2, ug.pan), ("neck_tilt", "head", "neck", 1, ug.T)):
        links.append({"name": link, "parent": parent, "joint": j, "axis": ax, "anchor": [p[0] * 1e-3, p[1] * 1e-3, p[2] * 1e-3],
                      "range": _range(lim, j, False), "inertial": _inertial(P, A[link]), "boxes": _boxes(A[link])})
    total = sum(l["inertial"]["mass"] for l in links)
    return {"source": f"params/v2.yaml {P.version} — python -m cad.v2.sim_export", "servo": "HD1910_fit", "total_mass": total, "ranges_fingerprint": R["fingerprint"],
            "leg_limits_deg": {j: list(v) for j, v in R["leg"].items()}, "arm_limits_deg": {j: list(v) for j, v in R["arm"].items()}, "links": links}


def main():
    P = load()
    D = build(P)
    OUT.write_text(json.dumps(D, indent=1), encoding="utf-8")
    print(f"{OUT.relative_to(ROOT)}: 링크 {len(D['links'])}개, {D['total_mass'] * 1000:.0f} g")
    for l in D["links"]:
        print(f"  {l['name']:16s} {l['inertial']['mass'] * 1000:7.1f} g")


if __name__ == "__main__":
    main()
