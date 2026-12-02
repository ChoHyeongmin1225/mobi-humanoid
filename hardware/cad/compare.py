"""모델과 공식 STEP 대조(단계 0 완료 기준: XL430 외형 0.1 mm 이내).

세 가지를 잰다.
1. 바깥 범위(bbox) 6개 값의 차.
2. 윤곽: x·y·z 세 방향 정사영 실루엣의 경계끼리 하우스도르프 거리(양방향 최대).
3. 감쌈: 원본 겉면의 점이 모델 안에 있거나 모델 겉면에서 몇 mm 밖에 있는지(최대).
   모델은 오목한 곳(케이블 창, 라벨 홈 등)을 채워 그리므로 반대 방향은 재지 않는다.
4. 구멍·원판: params가 말하는 자리에 원본과 모델 모두 같은 원통 면이 있는지(중심·지름·깊이).
"""
from __future__ import annotations

import math

import numpy as np
import shapely
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.gp import gp_Pnt
from OCP.TopAbs import TopAbs_IN, TopAbs_ON, TopAbs_OUT
from shapely.geometry import Polygon

from cad.render import tessellate

AXES = {"x": 0, "y": 1, "z": 2}
MAX_ENTRY = 1.0  # mm. 구멍 원통 면이 겉면보다 이만큼 안에서 시작해도 같은 구멍으로 본다(입구 모따기)


def bbox_diff(a, b) -> dict:
    """bbox 최소·최대 6개 값의 차(mm)."""
    ba, bb = a.bounding_box(), b.bounding_box()
    out = {}
    for name, i in AXES.items():
        out[f"{name}min"] = tuple(ba.min)[i] - tuple(bb.min)[i]
        out[f"{name}max"] = tuple(ba.max)[i] - tuple(bb.max)[i]
    return out


def silhouette(shape, axis: str, tol: float = 0.01):
    """axis 방향 정사영 실루엣(shapely 다각형). 삼각망을 투영해 합친다."""
    V, F = tessellate(shape, tol, 0.05)
    keep = [i for i in range(3) if i != AXES[axis]]
    tri = V[F][:, :, keep]
    e1, e2 = tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    a = 0.5 * np.abs(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0])
    tri = tri[a > 1e-10]
    polys = shapely.polygons(tri)
    u = shapely.union_all(polys, grid_size=1e-5)
    eps = 1e-4
    return u.buffer(eps, join_style="mitre").buffer(-eps, join_style="mitre")


def outer(poly):
    """실루엣의 바깥 윤곽만(속 구멍 = 들여다보이는 통로는 메움)."""
    parts = list(getattr(poly, "geoms", [poly]))
    return shapely.union_all([shapely.Polygon(p.exterior) for p in parts])


def holes(poly) -> list:
    """실루엣 속 구멍(옆에서 들여다보이는 통로) 목록."""
    parts = list(getattr(poly, "geoms", [poly]))
    return [shapely.Polygon(r) for p in parts for r in p.interiors]


def outline_distance(a, b, seg: float = 0.02) -> float:
    """두 실루엣 바깥 윤곽의 하우스도르프 거리(mm). 경계를 seg 간격으로 촘촘히 해서 잰다."""
    ba = shapely.segmentize(outer(a).boundary, seg)
    bb = shapely.segmentize(outer(b).boundary, seg)
    return float(shapely.hausdorff_distance(ba, bb))


def compare_silhouettes(model, vendor, tol: float = 0.01) -> dict:
    out = {}
    for ax in AXES:
        sm, sv = silhouette(model, ax, tol), silhouette(vendor, ax, tol)
        out[ax] = {
            "hausdorff": outline_distance(sm, sv),
            "area_model": sm.area,
            "area_vendor": sv.area,
            "holes_vendor": [h for h in holes(sv) if h.area > 0.01],
            "holes_model": [h for h in holes(sm) if h.area > 0.01],
            "model": sm,
            "vendor": sv,
        }
    return out


def _sample_points(shape, tol: float):
    V, F = tessellate(shape, tol, 0.1)
    return np.vstack([V, V[F].mean(axis=1)])


def containment(vendor, model_solid, tol_sample: float = 0.05, on_tol: float = 1e-4) -> dict:
    """원본 겉면 점이 모델 밖으로 나간 최대 거리(mm). 안이거나 겉면 위면 0."""
    pts = _sample_points(vendor, tol_sample)
    clf = BRepClass3d_SolidClassifier(model_solid.wrapped)
    outside = []
    states = {"in": 0, "on": 0, "out": 0}
    for p in pts:
        clf.Perform(gp_Pnt(*map(float, p)), on_tol)
        s = clf.State()
        if s == TopAbs_IN:
            states["in"] += 1
        elif s == TopAbs_ON:
            states["on"] += 1
        else:
            states["out"] += 1
            outside.append(p)
    worst, worst_p = 0.0, None
    for p in outside:
        v = BRepBuilderAPI_MakeVertex(gp_Pnt(*map(float, p))).Vertex()
        d = BRepExtrema_DistShapeShape(v, model_solid.wrapped)
        if d.IsDone() and d.Value() > worst:
            worst, worst_p = d.Value(), p
    return {"points": len(pts), **states, "max_out": worst, "worst_point": worst_p}


def cylinders(shape) -> list[dict]:
    """원통 면 목록: 반지름, 축 위 한 점, 축 방향, 축 방향 범위(꼭짓점 투영)."""
    out = []
    for f in shape.faces():
        ad = BRepAdaptor_Surface(f.wrapped)
        if ad.GetType() != GeomAbs_Cylinder:
            continue
        cyl = ad.Cylinder()
        ax = cyl.Axis()
        p = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
        d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
        V, _ = tessellate(f, 0.01, 0.1)
        t = (V - p) @ d
        out.append({"r": cyl.Radius(), "p": p, "d": d, "t0": float(t.min()), "t1": float(t.max())})
    return out


def find_hole(cyls, center, direction, diameter, tol: float) -> dict | None:
    """center(면 위 구멍 중심)를 지나고 direction(구멍 속 방향)과 나란한 지름 diameter 원통 면.

    여러 조각이면 축 방향 범위를 합친다. 돌려주는 값: 중심 오차, 지름 오차, 깊이(면에서 가장 깊은 곳까지).
    """
    c = np.asarray(center, float)
    n = np.asarray(direction, float)
    n = n / np.linalg.norm(n)
    hits = []
    for cy in cyls:
        if abs(abs(cy["d"] @ n) - 1) > 1e-6:
            continue
        if abs(2 * cy["r"] - diameter) > tol:
            continue
        v = c - cy["p"]
        off = np.linalg.norm(v - (v @ cy["d"]) * cy["d"])
        if off > tol:
            continue
        # 구멍 속 방향 깊이: 축 위 범위를 면 기준(c)으로 바꾼다
        s = float(cy["d"] @ n)
        t0, t1 = sorted((s * (cy["t0"] - (c - cy["p"]) @ cy["d"]), s * (cy["t1"] - (c - cy["p"]) @ cy["d"])))
        hits.append((off, 2 * cy["r"] - diameter, t0, t1))
    # 면에서 시작해(입구 모따기 MAX_ENTRY까지 허용) 끊기지 않고 이어지는 조각만 합친다.
    # 같은 축 위 반대편 면의 구멍이나 다른 원통은 빠진다.
    hits = sorted((h for h in hits if -tol <= h[2]), key=lambda h: h[2])
    if not hits or hits[0][2] > MAX_ENTRY:
        return None
    group, end = [hits[0]], hits[0][3]
    for h in hits[1:]:
        if h[2] <= end + tol:
            group.append(h)
            end = max(end, h[3])
    return {
        "center_err": max(h[0] for h in group),
        "d_err": max(abs(h[1]) for h in group),
        "depth": end,
        "start": group[0][2],
    }


def xl430_features(P) -> list[dict]:
    """params가 말하는 원통 자리 목록: 이름, 면 위 중심, 속 방향, 지름, 깊이(없으면 None)."""
    from cad.parts.xl430 import extent

    g = P.servo.geometry
    W, H, D, y_bot, y_top = extent(P)
    feats = []
    mh = g.mount_holes
    for sx in (-1, 1):
        for y, z in mh.side_yz:
            feats.append(dict(name=f"옆면{'+' if sx > 0 else '-'}x 구멍 y{y:g} z{z:g}", c=(sx * W / 2, y, z),
                              n=(-sx, 0, 0), d=mh.d, depth=mh.depth))
    for x, z in mh.bottom_xz:
        feats.append(dict(name=f"아래끝면 구멍 x{x:g} z{z:g}", c=(x, y_bot, z), n=(0, 1, 0), d=mh.d, depth=mh.depth))
    for x, z in mh.top_xz:
        feats.append(dict(name=f"윗끝면 구멍 x{x:g} z{z:g}", c=(x, y_top, z), n=(0, -1, 0), d=mh.d, depth=mh.depth))
    for x, y in mh.front_xy:
        feats.append(dict(name=f"혼쪽면 구멍 x{x:g} y{y:g}", c=(x, y, D / 2), n=(0, 0, -1), d=mh.d, depth=mh.depth))
    h = g.disc_holes
    for label, face_z, inward in (("혼", g.horn.face_z, -1), ("아이들러", g.idler.face_z, 1)):
        for kind, d, start in (("M2", h.tap_d, h.tap_start_deg), ("Ø1.7", h.plain_d, h.plain_start_deg)):
            for k in range(h.count):
                a = math.radians(start + k * 360 / h.count)
                feats.append(dict(name=f"{label} {kind} {start + k * 360 / h.count:g}°",
                                  c=(h.pcd / 2 * math.cos(a), h.pcd / 2 * math.sin(a), face_z), n=(0, 0, inward),
                                  d=d, depth=h.depth))
    feats.append(dict(name="혼 판", c=(0, 0, g.horn.face_z), n=(0, 0, -1), d=g.horn.d, depth=None))
    feats.append(dict(name="혼 가운데 볼록", c=(0, 0, g.horn.hub_top_z), n=(0, 0, -1), d=g.horn.hub_d, depth=None))
    feats.append(dict(name="아이들러 판", c=(0, 0, g.idler.face_z), n=(0, 0, 1), d=g.idler.d, depth=None))
    feats.append(dict(name="아이들러 마개", c=(0, 0, g.idler.cap_top_z), n=(0, 0, 1), d=g.idler.cap_d, depth=None))
    # 속 빈 축·모서리 구멍은 바닥에 다른 부품(나사 머리)이 있어 원통 면 길이로 깊이를 잴 수 없다 → 위치·지름만
    feats.append(dict(name="아이들러 속 빈 축", c=(0, 0, g.idler.cap_top_z), n=(0, 0, 1), d=g.idler.bore_d, depth=None))
    ch = g.corner_holes
    for sz in (-1, 1):
        for x, y in ch.xy:
            feats.append(dict(name=f"모서리 구멍 {'혼' if sz > 0 else '아이들러'}쪽 x{x:g} y{y:g}",
                              c=(x, y, sz * D / 2), n=(0, 0, -sz), d=ch.d, depth=None))
    return feats


def compare_features(P, vendor, model, tol: float) -> list[dict]:
    """각 자리마다 원본·모델에서 찾은 원통의 오차. depth가 있으면 깊이 차도 본다."""
    cv, cm = cylinders(vendor), cylinders(model)
    rows = []
    for f in xl430_features(P):
        hv = find_hole(cv, f["c"], f["n"], f["d"], tol)
        hm = find_hole(cm, f["c"], f["n"], f["d"], tol)
        row = dict(name=f["name"], d=f["d"], found_vendor=hv is not None, found_model=hm is not None)
        if hv and hm:
            row["center_err"] = max(hv["center_err"], hm["center_err"])
            row["d_err"] = max(hv["d_err"], hm["d_err"])
            if f["depth"] is not None:
                row["depth_vendor"] = hv["depth"]
                row["depth_model"] = hm["depth"]
                row["depth_err"] = abs(hv["depth"] - hm["depth"])
        rows.append(row)
    return rows
