"""v2 CAD → 시뮬 모델의 숫자: 링크마다 질량 · 무게중심 · 관성과 관절 자리 · 충돌 상자를 적어 낸다.

    python -m cad.v2.sim_export        # → software/sim/v2/model_cad.json (학습 환경이 읽는다 — sim.v2.skeleton의 몸 'D')

출력 부품은 슬라이서로 잰 무게(print_mass.json — python -m cad.v2.slice), 서보 · 배터리 팩 · 보드 묶음 · 폰은 params의 질량, 나사 · 전선은 몸통에 한 덩어리로 더한다.
관절 범위는 겹침 검사(ranges.json — python -m cad.v2.ranges)로 잰 범위에서 여유 2°를 뺀 값이다(다리 · 팔 · 머리 모두).
형상(2026-12-10 사용자: "왜 실제 CAD를 쓰지 않고…")은 CAD에서 가져온다 — 솔리드마다
- 충돌: 그 솔리드의 볼록 껍질(hull — 꼭짓점 몇십 개로 줄인 것. 물리 엔진은 삼각망을 줘도 볼록 껍질로 계산한다). 서보는 원래 상자라 겉 상자 그대로.
  발바닥처럼 평평한 끝 면은 그 윤곽(앞 타원 · 둥근 뒤꿈치)을 살려 넣는다 — 예전에는 겉 상자라 실제보다 귀퉁이만큼 넓게 디뎠다.
- 보이는 모양: 삼각망 STL(out/v2/sim_mesh/ — 저장소에 넣지 않는다. 영상을 그릴 때만 쓴다).
겉 상자(lo · hi)도 같이 적어 둔다(그림 · 어림용).
형상을 바꾼 뒤의 순서: cad.v2.slice → cad.v2.ranges → cad.v2.sim_export.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
from build123d import Plane, mirror

from cad import render
from cad.v2 import leg, ranges, robot, style, torso, upper
from cad.v2.params import ROOT, load

OUT = ROOT / "software" / "sim" / "v2" / "model_cad.json"
MESH = ROOT / "out" / "v2" / "sim_mesh"          # 보이는 모양(영상용 STL, 링크 좌표 mm) — 저장소 밖
HULL_DIRS = 120                    # 볼록 껍질을 줄일 때 보는 방향 수(방향마다 가장 먼 꼭짓점을 남긴다)
FACE_PTS = 28                      # 평평한 끝 면(축에 나란한 여섯 쪽)의 윤곽에서 남기는 점 수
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
    return torso.part_mass(P, name) / 1000.0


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


def _sphere_dirs(n: int) -> np.ndarray:
    """공 위에 고르게 놓인 방향 n개(피보나치 격자)."""
    i = np.arange(n) + 0.5
    z = 1.0 - 2.0 * i / n
    r = np.sqrt(1.0 - z * z)
    a = np.pi * (1.0 + 5.0 ** 0.5) * i
    return np.c_[r * np.cos(a), r * np.sin(a), z]


def hull_points(V: np.ndarray) -> np.ndarray:
    """꼭짓점 구름 V(mm) → 볼록 껍질을 대표하는 점들(mm). 방향 HULL_DIRS개마다 가장 먼 점 + 축에 나란한 여섯 끝 면의 윤곽(FACE_PTS개씩).

    끝 면의 윤곽을 따로 남기는 까닭: 평평한 면(발바닥)은 모든 꼭짓점이 같은 높이라 '가장 먼 점' 하나로는 윤곽이 남지 않는다.
    """
    from scipy.spatial import ConvexHull
    keep = set(np.argmax(V @ _sphere_dirs(HULL_DIRS).T, axis=0).tolist())
    for ax in range(3):
        uv_axes = [a for a in range(3) if a != ax]
        for sgn in (1.0, -1.0):
            face = np.flatnonzero(V[:, ax] * sgn > (V[:, ax] * sgn).max() - 0.05)
            uv = V[face][:, uv_axes]
            if len(face) < 3 or np.ptp(uv, axis=0).min() < 1.0:
                keep.update(face[:4].tolist())
                continue
            ring = face[ConvexHull(uv).vertices]
            c = V[ring][:, uv_axes].mean(0)
            d = V[ring][:, uv_axes] - c
            sector = np.floor((np.arctan2(d[:, 1], d[:, 0]) + np.pi) / (2 * np.pi) * FACE_PTS).astype(int) % FACE_PTS
            for k in np.unique(sector):                       # 각 구간에서 가운데에서 가장 먼 점
                m = np.flatnonzero(sector == k)
                keep.add(int(ring[m[np.argmax((d[m] ** 2).sum(1))]]))
    P = V[sorted(keep)]
    return P[ConvexHull(P).vertices]


def _hull_text(solids: list) -> str:
    """솔리드(들)의 볼록 껍질 꼭짓점을 'x y z x y z …'(m, 세계 좌표 · 영점 자세)로 — MJCF의 mesh vertex에 그대로 들어간다."""
    V = np.vstack([render.tessellate(s, 0.05, 0.15)[0] for s in solids])
    return " ".join(f"{x:.5f}" for x in (hull_points(V) * 1e-3).ravel())


def _boxes(items: list, link: str = "", anchor=(0.0, 0.0, 0.0), meshes: bool = False) -> list:
    out = []
    for n, s, k in items:
        lo, hi = style.bbox(s)                                # 삼각망으로(굽은 면의 OCCT 겉 상자는 크게 나온다)
        row = {"name": n, "lo": (lo * 1e-3).tolist(), "hi": (hi * 1e-3).tolist(), "kind": k}
        if k != "servo":                                      # 서보는 원래 상자(겉 상자가 곧 모양)
            row["hull"] = _hull_text([s])
        if meshes:
            row["mesh"] = _write_mesh(link, n, s, anchor)
        out.append(row)
    return out


def _accent(link: str, name: str, solid, anchor, meshes: bool) -> dict:
    """보이기만 하는 것(빛나는 민트: 가슴 삼각형 조각 · 화면의 눈) — 충돌도 질량도 없다. 영상을 그릴 때만 쓴다."""
    lo, hi = style.bbox(solid)
    row = {"name": name, "lo": (lo * 1e-3).tolist(), "hi": (hi * 1e-3).tolist(), "kind": "accent"}
    if meshes:
        row["mesh"] = _write_mesh(link, name, solid, anchor)
    return row


def _write_mesh(link: str, name: str, solid, anchor) -> str:
    """보이는 모양: 솔리드의 삼각망을 링크 좌표(mm — 링크의 관절 자리가 원점, 영점 자세의 세계 축)로 out/v2/sim_mesh/에 쓴다. 파일 이름을 돌려준다."""
    MESH.mkdir(parents=True, exist_ok=True)
    V, F = render.tessellate(solid, 0.1, 0.3)
    fn = f"{link}__{name}.stl"
    render.write_stl(MESH / fn, V - np.asarray(anchor, float) * 1e3, F)
    return fn


def _mir(items: list) -> list:
    return [(n, mirror(s, Plane.XZ), k) for n, s, k in items]


def _merge_box(solids: list, meshes: bool = False) -> dict:
    bs = [style.bbox(x) for x in solids]
    lo = np.min([b[0] for b in bs], axis=0) * 1e-3
    hi = np.max([b[1] for b in bs], axis=0) * 1e-3
    row = {"name": "shell", "lo": lo.tolist(), "hi": hi.tolist(), "kind": "shell", "hull": _hull_text(solids)}
    if meshes:                                                # 통 · 덮개를 한 파일로
        MESH.mkdir(parents=True, exist_ok=True)
        VF = [render.tessellate(x, 0.1, 0.3) for x in solids]
        off = np.cumsum([0] + [len(v) for v, _ in VF])
        render.write_stl(MESH / "trunk__shell.stl", np.vstack([v for v, _ in VF]), np.vstack([f + o for (_, f), o in zip(VF, off)]))
        row["mesh"] = "trunk__shell.stl"
    return row


def build(P, R: dict | None = None, meshes: bool = False) -> dict:
    """R = 관절 범위 표(ranges.json). 없으면 파일에서 읽는다. meshes = 보이는 모양(STL)도 out/v2/sim_mesh/에 쓴다."""
    lg, ug = leg.geom(P), upper.geom(P)
    R = R or ranges.load_ranges()
    lim = {**R["leg"], **R["arm"]}
    links = []
    tp, tc = torso.parts(P), torso.contents(P)
    trunk = [(n, s, "print") for n, s in tp.items()] + [(n, s, "part" if n in torso.PARTS else "servo") for n, s in tc.items()]
    c = torso.stack_box(P)
    imu = [(c["x0"] + c["x1"]) / 2e3, (c["y0"] + c["y1"]) / 2e3, (c["z0"] + P.controller.shield_top) / 1e3]
    links.append({"name": "trunk", "parent": None, "inertial": _inertial(P, trunk, MISC_G / 1000.0),
                  "boxes": [_merge_box([tp["tub"], tp["lid"]], meshes), _accent("trunk", "emblem", torso.emblem(P), (0.0, 0.0, 0.0), meshes)], "sites": {"imu": imu}})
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
            anchor = [p[0] * 1e-3, s * p[1] * 1e-3, p[2] * 1e-3]
            row = {"name": f"{sd}_{link}", "parent": parent if parent == "trunk" else f"{sd}_{parent}", "joint": f"{sd}_{j}", "axis": ax,
                   "anchor": anchor, "range": _range(lim, j, s < 0),
                   "inertial": _inertial(P, items), "boxes": _boxes(items, f"{sd}_{link}", anchor, meshes)}
            if link == "foot":
                F = P.foot
                row["sites"] = {f"{sd}_foot_site": [(lg.A[0] - F.heel + F.len / 2) * 1e-3, s * lg.A[1] * 1e-3, lg.sole * 1e-3]}
            links.append(row)
        for j, link, parent, ax, p in achain:
            items = flip(A[link])
            anchor = [p[0] * 1e-3, s * p[1] * 1e-3, p[2] * 1e-3]
            links.append({"name": f"{sd}_{link}", "parent": parent if parent == "trunk" else f"{sd}_{parent}", "joint": f"{sd}_{j}", "axis": ax,
                          "anchor": anchor, "range": _range(lim, j, s < 0),
                          "inertial": _inertial(P, items), "boxes": _boxes(items, f"{sd}_{link}", anchor, meshes)})
    for j, link, parent, ax, p in (("neck_pan", "neck", "trunk", 2, ug.pan), ("neck_tilt", "head", "neck", 1, ug.T)):
        anchor = [p[0] * 1e-3, p[1] * 1e-3, p[2] * 1e-3]
        links.append({"name": link, "parent": parent, "joint": j, "axis": ax, "anchor": anchor,
                      "range": _range(lim, j, False), "inertial": _inertial(P, A[link]), "boxes": _boxes(A[link], link, anchor, meshes)})
    links[-1]["boxes"].append(_accent("head", "face", upper.face(P), links[-1]["anchor"], meshes))          # 화면의 눈(머리 링크에 붙는다)
    total = sum(l["inertial"]["mass"] for l in links)
    return {"source": f"params/v2.yaml {P.version} — python -m cad.v2.sim_export", "servo": "HD1910_fit", "total_mass": total, "ranges_fingerprint": R["fingerprint"],
            "leg_limits_deg": {j: list(v) for j, v in R["leg"].items()}, "arm_limits_deg": {j: list(v) for j, v in R["arm"].items()}, "links": links}


def main():
    P = load()
    D = build(P, meshes=True)
    tmp = OUT.with_suffix(".json.tmp")                         # 한 번에 바꿔치기(도는 학습 · 평가가 반쯤 쓴 파일을 읽지 않게)
    tmp.write_text(json.dumps(D, indent=1), encoding="utf-8")
    tmp.replace(OUT)
    n_hull = sum(1 for l in D["links"] for b in l["boxes"] if "hull" in b)
    size = sum(f.stat().st_size for f in MESH.glob("*.stl")) / 1e6
    print(f"{OUT.relative_to(ROOT)}: 링크 {len(D['links'])}개, {D['total_mass'] * 1000:.0f} g, 볼록 껍질 {n_hull}개 · 보이는 모양 {MESH.relative_to(ROOT)}({size:.1f} MB)")
    for l in D["links"]:
        print(f"  {l['name']:16s} {l['inertial']['mass'] * 1000:7.1f} g")


if __name__ == "__main__":
    main()
