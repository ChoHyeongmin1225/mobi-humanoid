"""단계 2 검사: CAD 정밀 간섭(영점·범위 끝), 출력(베드 크기·벽 두께·오버행), 질량.

- 간섭: 관절 하나를 범위 끝까지 돌린 자세(나머지 0°)와 영점 자세에서, 움직인 부분트리의 부품과 나머지 부품의
  겹친 부피(BRepAlgoAPI_Common)를 잰다. 같은 링크 부품끼리는 볼트로 붙은 것이라 보지 않는다.
- 벽 두께: 출력 부품 겉면에서 안쪽으로 광선을 쏴 반대 면까지 거리(삼각망, numpy). 하위 1% 값과 최솟값.
- 오버행: 출력 방향(Part.print_up이 위)에서 아래를 보는 평면(수평에서 overhang_deg 이상 누운 면) 중 베드에 닿지 않는
  면. 지름이 작은 가로 구멍 윗면은 다리 놓기로 본다.
"""
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np
from build123d import GeomType, Location, Pos, Rot

from cad.assemblies import robot as rb

UP_ROT = {"+z": (0, 0, 0), "-z": (180, 0, 0), "+x": (0, -90, 0), "-x": (0, 90, 0), "+y": (90, 0, 0), "-y": (-90, 0, 0)}


def print_location(up: str) -> Location:
    return Rot(*UP_ROT[up])


def on_bed(solid, up: str):
    """출력 방향으로 돌려 베드(z = 0) 가운데에 놓은 형상."""
    s = print_location(up) * solid
    bb = s.bounding_box()
    return Pos(-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * s


# ---------------------------------------------------------------- 자세
def subtree(links, root: str) -> set:
    out = {root}
    changed = True
    while changed:
        changed = False
        for L in links.values():
            if L.parent in out and L.name not in out:
                out.add(L.name)
                changed = True
    return out


def joint_location(L, deg: float) -> Location:
    o = L.origin
    ang = [0.0, 0.0, 0.0]
    ang[int(np.argmax(np.abs(L.axis)))] = deg * float(np.sign(max(L.axis, key=abs)))
    return Pos(*o) * Rot(*ang) * Pos(-o[0], -o[1], -o[2])


def configs(links, ranges=True):
    """[(이름, 관절 링크, 각도)]: 영점 + 관절마다 범위 양 끝."""
    out = [("zero", None, 0.0)]
    if ranges:
        for L in links.values():
            if L.joint:
                lo, hi = L.range
                for a in (lo, hi):
                    if a != 0:
                        out.append((f"{L.joint} {a:+.0f}", L.name, a))
    return out


def _bbox_overlap(a, b, tol):
    return not (a.max.X < b.min.X - tol or b.max.X < a.min.X - tol or a.max.Y < b.min.Y - tol or
                b.max.Y < a.min.Y - tol or a.max.Z < b.min.Z - tol or b.max.Z < a.min.Z - tol)


def common_volume(a, b) -> float:
    try:
        c = a & b
        return float(c.volume) if c is not None else 0.0
    except Exception:  # noqa: BLE001 — OCC 불리언 실패는 결과에 그대로 적는다
        return float("nan")


def interference(P, parts, links, cfgs, threshold: float, log=None) -> list:
    """[(자세, 부품 a, 부품 b, 겹친 부피 mm³)] — 부피가 threshold보다 큰 것만."""
    solids = {p.name: p.solid for p in parts if p.solid is not None}
    plist = [p for p in parts if p.name in solids]
    out = []
    for name, link, deg in cfgs:
        if link is None:
            moving = {p.name for p in plist}
            moved = {k: s for k, s in solids.items()}
        else:
            sub = subtree(links, link)
            loc = joint_location(links[link], deg)
            moving = {p.name for p in plist if p.link in sub}
            moved = {k: (loc * s if k in moving else s) for k, s in solids.items()}
        bbs = {k: s.bounding_box() for k, s in moved.items()}
        for i, a in enumerate(plist):
            for b in plist[i + 1:]:
                if a.link == b.link:
                    continue
                if link is not None and (a.name in moving) == (b.name in moving):
                    continue
                if not _bbox_overlap(bbs[a.name], bbs[b.name], 0.0):
                    continue
                v = common_volume(moved[a.name], moved[b.name])
                if not (v <= threshold):
                    out.append((name, a.name, b.name, v))
        if log:
            log(name)
    return out


# ---------------------------------------------------------------- 출력 검사
def mesh(solid, tol):
    verts, tris = solid.tessellate(tol)
    V = np.array([tuple(v) for v in verts], float)
    F = np.array(tris, int).reshape(-1, len(("a", "b", "c")))
    return V, F


def thickness(solid, tol: float, n_rays: int, seed: int) -> np.ndarray:
    """겉면 표본점에서 안쪽(−법선)으로 반대 면까지 거리(mm)."""
    V, F = mesh(solid, tol)
    T = V[F]
    e1, e2 = T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]
    n = np.cross(e1, e2)
    area = np.linalg.norm(n, axis=1)
    keep = area > 0
    T, e1, e2, n, area = T[keep], e1[keep], e2[keep], n[keep], area[keep]
    nu = n / area[:, None]
    rng = np.random.default_rng(seed)
    idx = rng.choice(len(T), size=min(n_rays, len(T)), replace=False, p=area / area.sum())
    o = T[idx].mean(axis=1)
    d = -nu[idx]
    o = o + d * 1e-4
    out = np.full(len(idx), np.inf)
    chunk = max(1, int(2e6 // len(T)))
    for s in range(0, len(idx), chunk):
        oo, dd = o[s:s + chunk, None, :], d[s:s + chunk, None, :]
        pvec = np.cross(dd, e2[None])
        det = np.einsum("ijk,jk->ij", pvec, e1)
        with np.errstate(divide="ignore", invalid="ignore"):
            inv = 1.0 / det
            tvec = oo - T[None, :, 0]
            u = np.einsum("ijk,ijk->ij", tvec, pvec) * inv
            qvec = np.cross(tvec, e1[None])
            v = np.einsum("ijk,ijk->ij", np.broadcast_to(dd, qvec.shape), qvec) * inv
            t = np.einsum("jk,ijk->ij", e2, qvec) * inv
        ok = (np.abs(det) > 1e-12) & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-3)
        t = np.where(ok, t, np.inf)
        out[s:s + chunk] = t.min(axis=1)
    return out[np.isfinite(out)]


def overhangs(solid_on_bed, deg: float, small_r: float, bed_tol: float):
    """아래를 보는 평면·큰 곡면 중 베드 위에 뜬 것: [(면적, 가장 짧은 폭, 높이)]."""
    lim = -math.cos(math.radians(deg))
    out = []
    for f in solid_on_bed.faces():
        bb = f.bounding_box()
        if bb.max.Z <= bed_tol:
            continue
        gt = f.geom_type
        if gt == GeomType.PLANE:
            nz = f.normal_at().Z
            if nz < lim:
                out.append((f.area, min(bb.size.X, bb.size.Y), bb.min.Z))
        elif gt == GeomType.CYLINDER:
            if f.radius is not None and f.radius <= small_r:
                continue
            nz = min(f.normal_at(f.center()).Z, 0.0)
            if nz < lim:
                out.append((f.area, min(bb.size.X, bb.size.Y), bb.min.Z))
    return out
