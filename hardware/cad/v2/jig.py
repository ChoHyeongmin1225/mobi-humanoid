"""v2 다리 영점 지그: 다 조립한 로봇을 등으로 눕혀 얹으면 다리 관절 열둘이 0°에 놓이는 받침(뽑는 것 하나).

    python -m cad.v2.jig              # 치수 재기 → 지그 → 검사(겹침 · 틈 · ±2° · 오차 쌓임) → hardware/cad/v2/jig.json + 그림(out/v2/jig/)

생각(무엇이 무엇을 잡는가):
- 로봇을 등으로 눕혀(서보 힘은 끈 채) 지그에 곧게 내려놓고, 발바닥이 끝 벽에 닿게 몸통을 발 쪽으로 살짝 민다.
- 무게가 아래로 누른다(받침, seat): 몸통 등과 둥근 뒷모서리 → 몸통 홈(옆 자리도 잡는다), 발뒤꿈치의 둥근 아랫부분 → 발 주머니 바닥(옆 자리도),
  다리마다 기둥 넷 — 고관절 덩어리 뒤 · 허벅지 옆판 뒤 끝 · 정강이 껍데기 뒤 · 발목 덩어리 뒤. 손으로 미는 받침: 끝 벽 ← 발바닥(발 앞뒤 · 옆 기울기).
  틈을 둔 옆 안내(guide): 발판의 곧은 옆면(발이 돌아간 각 = 고관절 요) · 몸통의 곧은 옆면.
- 다리가 곧게 펴진 0° 자세는 특이 자세라 몸통과 발만 잡으면 무릎 굽힘(고관절 피치 · 무릎 · 발목 피치를 같이)이 보이지 않는다 — 허벅지 · 정강이 기둥이 그것을 잡고,
  고관절 · 발목 덩어리 기둥이 몸통이 앞뒤로 기우는 것(받침판 길이가 베드 때문에 53 mm뿐)을 잡는다.
치수는 모두 영점 자세의 CAD 형상(삼각망의 단면 · 끝)에서 잰다. 손으로 정한 것은 틈과 두께뿐(params/v2.yaml `jig`).
지그는 상자 · 2D 윤곽을 민 기둥으로만 짓고(곡면끼리의 불 연산 없음), 아래를 보는 면은 바닥뿐이다(받침 없이 뽑히고, 로봇을 곧게 넣고 뺀다).
검사는 삼각망으로 한다: 로봇 겉면을 0.8 mm 간격 점으로, 지그 겉면을 0.5 mm 조각으로 나눠 점마다 지그까지의 부호 거리(음수 = 지그 안)를 잰다.
 ① 영점에서 겹침이 없고 받침 · 안내가 제 틈 안에 있다. ② 관절 하나씩 ±2°와 서로 가릴 수 있는 짝들: 겹치거나 받침이 0.5 mm 넘게 뜬다(몸통은 제자리).
 ③ 선형 계획: 관절 하나를 ±2° 어긋나게 두고 나머지 열하나와 로봇 전체 자리를 마음대로 바꿔 가장 잘 앉혀도(지그에 파고들지 않게) 받침 하나는 σ ≥ 0.5 mm 뜨거나
   놓을 자리가 없다 — 그 자리를 삼각망으로 다시 잰다. ④ 오차 쌓임: 받침면 ±0.2 mm · 안내 틈 안에서 관절이 0°에서 가장 멀리 갈 수 있는 각(선형 계획).
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np

from cad.v2.params import ROOT, load

OUT = Path(__file__).resolve().parent / "jig.json"
FIG = ROOT / "out" / "v2" / "jig"
# 조립 설명서에 넣을 글(6-2의 3번 · 7장 7번을 대신한다 — 메인 세션이 manual.py에 잇는다)
MANUAL_TEXT = """\
**다리 영점 지그**(6-2의 3번, 다리 두 묶음) — 팔 · 목은 6-3 표대로 손으로 붙든다.
1. 뽑기: `zero_jig.stl`(`python -m cad.v2.export`) 하나. 바닥을 베드에 놓고 받침(서포트) 없이, PLA · 채움 15%.
2. 지그를 평평한 탁자에 놓는다. 스위치는 끈다(서보 힘 없음). 폰(또는 추)은 떼어 둔다 — 머리는 지그 밖으로 나온다. 덮개를 연 채 다리 서보 줄 하나를 USB 어댑터에 꽂아 둔다 — 줄은 몸통 위쪽(머리 쪽)으로 빼고, 지그는 그쪽을 막지 않는다.
3. 로봇을 등으로 눕혀 곧게 위에서 내려놓는다: 두 발판이 끝 벽 앞의 발 모양 홈에, 몸통이 머리 쪽의 둥근 홈(옆벽 둘 사이)에 들어간다. 힘은 들지 않는다 — 걸리면 그 다리 관절을 손으로 조금 돌려 맞춘다.
4. 몸통을 발 쪽으로 살짝 밀어 두 발바닥을 끝 벽에 붙이고, 무릎과 발을 손가락으로 가볍게 누른다. 팔은 힘을 뺀 채 옆으로 늘어뜨려 둔다(탁자나 지그 옆벽 위에 얹혀도 된다).
5. 확인: 발바닥이 끝 벽에, 뒤꿈치가 홈 바닥에, 다리 뒤쪽이 다리마다 기둥 넷(고관절 덩어리 · 허벅지 옆판 끝 · 정강이 뒤 · 발목 덩어리)에, 몸통 등이 홈 바닥에 모두 닿는다 — 0.5 mm 종이(명함 두 장쯤)가 들어가는 틈이 한 곳도 없어야 한다. 뜬 곳이 있으면 그 둘레 관절을 손으로 맞춘다.
6. 그대로 붙든 채 `python -m bench.hd1910.centre --port <포트> --ids 15,16,17,18,19,20`(왼다리 줄) — 모두 '2° 안' 예.
7. 줄을 바꿔 꽂고(로봇은 지그에 둔 채) `--ids 9,10,11,12,13,14`(오른다리 줄).
8. 꺼낼 때도 곧게 위로 든다. 지그가 맞추는 것은 다리 관절 열둘뿐이다.
"""
SIDES = ("l", "r")
MIRRORED = ("hip_yaw", "hip_roll", "ankle_roll")          # robot.MIRRORED의 다리 관절: 오른쪽은 왼쪽 형상을 반대 각으로 놓고 거울에 비춘다
TOUCH = 0.3            # 받침면과 닿는 로봇 면을 고를 때: 가장 낮은 점에서 이만큼 안
TES = (0.05, 0.2)      # 로봇 삼각망 허용 오차(mm) · 각(rad)


# ---------------------------------------------------------------- 로봇 삼각망(영점 자세)

def _tess(shape, tol: float = TES[0], ang: float = TES[1]):
    from cad import render
    return render.tessellate(shape, tol, ang)


def _mirror(V, F):
    return V * np.array([1.0, -1.0, 1.0]), F[:, ::-1].copy()


def _join(meshes):
    Vs, Fs, n = [], [], 0
    for V, F in meshes:
        Vs.append(V)
        Fs.append(F + n)
        n += len(V)
    return (np.vstack(Vs), np.vstack(Fs)) if Vs else (np.zeros((0, 3)), np.zeros((0, 3), int))


def _com(V, F) -> np.ndarray:
    """닫힌 삼각망의 부피 중심."""
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    det = np.einsum("ij,ij->i", a, np.cross(b, c))
    return (det[:, None] * (a + b + c)).sum(axis=0) / (4.0 * det.sum())


def robot_meshes(P) -> dict:
    """몸(body) → (V, F). 'trunk' = 몸통 · 팔 · 머리(다리 말고 모두 — 서보 힘을 끈 팔과 목도 영점 자세 그대로 둔다), 'tub' · 'arms' = 몸통 통 · 팔(치수 재기용),
    '{l|r}_{링크}' = 다리 링크(leg.LINKS[1:]). 오른 다리는 왼 다리의 거울상. '_com' = 로봇 무게중심(부품 무게는 robot.table)."""
    from cad.v2 import leg, robot
    sol = robot.solids(P)
    link = {f"{s}_{n}": f"{s}_{lk}" for lk, lst in leg.link_solids(P).items() for n, _, _ in lst for s in SIDES}
    arm_names = {f"{s}_{n}" for k in ("shoulder", "upper_arm", "forearm") for n, _, _ in __import__("cad.v2.upper", fromlist=["x"]).link_solids(P)[k] for s in SIDES}
    rows = robot.table(P, sol)["rows"]
    groups, arms, tub, msum, mc = {}, [], None, 0.0, np.zeros(3)
    for (n, s, _), row in zip(sol, rows):
        m = _tess(s)
        groups.setdefault(link.get(n, "trunk"), []).append(m)
        if n in arm_names:
            arms.append(m)
        if n == "tub":
            tub = m
        msum += row[3]
        mc += row[3] * _com(*m)
    out = {b: _join(ms) for b, ms in groups.items()}
    out.update({"tub": tub, "arms": _join(arms), "_com": mc / msum})
    return out


def dense(V, F, size: float, lo=None, hi=None):
    """삼각망을 변 길이 size 아래로 잘게 나눈 (V, F) — lo · hi(겉 상자)를 주면 그 안에 걸친 삼각형만."""
    from trimesh import remesh
    if lo is not None:
        T = V[F]
        keep = np.all((T.max(axis=1) >= np.asarray(lo)) & (T.min(axis=1) <= np.asarray(hi)), axis=1)
        F = F[keep]
        used = np.unique(F)
        idx = np.full(len(V), -1)
        idx[used] = np.arange(len(used))
        V, F = V[used], idx[F]
    if not len(F):
        return np.zeros((0, 3)), np.zeros((0, 3), int)
    return remesh.subdivide_to_size(V, F, size, max_iter=30)


def section_hull(V, F, z_list) -> np.ndarray:
    """높이 z_list마다의 수평 단면을 모아 만든 볼록 윤곽(xy 꼭짓점, 반시계) — 삼각망의 단면(trimesh)에서."""
    import trimesh
    from scipy.spatial import ConvexHull
    m = trimesh.Trimesh(V, F, process=False)
    pts = []
    for z in z_list:
        seg = trimesh.intersections.mesh_plane(m, (0, 0, 1), (0, 0, z))
        pts.append(seg.reshape(-1, 3)[:, :2])
    pts = np.vstack(pts)
    h = ConvexHull(pts)
    return pts[h.vertices]


def free_spans(V, F, lo, hi, z0: float, z1: float) -> list:
    """겉 상자 lo~hi(x · y만 본다)를 지나는 삼각형이 차지한 z를 [z0, z1]에서 뺀 빈 구간들 [(a, b)] — 받침 기둥이 설 자리 찾기."""
    T = V[F]
    a, b = T.min(axis=1), T.max(axis=1)
    hit = (b[:, 0] >= lo[0]) & (a[:, 0] <= hi[0]) & (b[:, 1] >= lo[1]) & (a[:, 1] <= hi[1]) & (b[:, 2] >= z0) & (a[:, 2] <= z1)
    spans = sorted(zip(a[hit, 2], b[hit, 2]))
    out, cur = [], z0
    for s0, s1 in spans:
        if s0 > cur:
            out.append((cur, min(s0, z1)))
        cur = max(cur, s1)
        if cur >= z1:
            break
    if cur < z1:
        out.append((cur, z1))
    return [(float(p), float(q)) for p, q in out if q - p > 1e-6]


def _clusters(y: np.ndarray, gap: float = 1.0) -> list:
    """정렬한 값들을 gap보다 벌어진 곳에서 나눈 구간들 [(a, b)]."""
    y = np.sort(y)
    cut = np.where(np.diff(y) > gap)[0]
    starts, ends = np.r_[0, cut + 1], np.r_[cut, len(y) - 1]
    return [(float(y[a]), float(y[b])) for a, b in zip(starts, ends)]


def _post(M, bodies, link: str, seat_gap: float, post_gap: float, rail_margin: float, min_len: float = 6.0) -> dict:
    """링크의 낮은(−x) 면 밑에 세울 받침 기둥: 닿는 면(그 높이에서 TOUCH 안)의 y 묶음 · z 범위와, 그 밑 기둥 자리(x < 받침면)를 다른 몸(같은 링크의 다른 부분 포함)이
    지나지 않는 가장 긴 z 구간. 가장 낮은 면 밑이 막혀 있으면(고관절 롤 서보의 혼은 요크 귀 위에 있다) 그다음 낮은 면으로."""
    V, F = M[link]
    Vd, _ = dense(V, F, 0.4)
    rest = Vd
    while len(rest):
        m = float(rest[:, 0].min())
        pts = rest[rest[:, 0] < m + TOUCH]
        rest = rest[rest[:, 0] >= m + TOUCH]
        z0, z1 = float(pts[:, 2].min()), float(pts[:, 2].max())
        top = m - seat_gap
        y0, y1 = float(pts[:, 1].min()) - rail_margin, float(pts[:, 1].max()) + rail_margin
        spans = [(z0, z1)]
        for b in bodies:
            Vb, Fb = M[b]
            new = []
            for a, c in spans:
                new += free_spans(Vb, Fb, (-1e3, y0 - post_gap), (top, y1 + post_gap), a, c)
            spans = new
        spans = [(a, c) for a, c in spans if c - a >= min_len]
        if not spans:
            continue
        a, c = max(spans, key=lambda s: s[1] - s[0])
        lo_gap = post_gap if a > z0 + 1e-6 else 0.0              # 다른 몸에 막힌 끝만 틈을 둔다
        hi_gap = post_gap if c < z1 - 1e-6 else 0.0
        a, c = a + lo_gap, c - hi_gap
        cl = _clusters(pts[(pts[:, 2] >= a) & (pts[:, 2] <= c)][:, 1])
        col = Vd[(Vd[:, 2] >= a) & (Vd[:, 2] <= c) & (Vd[:, 1] >= cl[0][0]) & (Vd[:, 1] <= cl[-1][1])]
        m = float(col[:, 0].min())                               # 고른 구간 안에서 실제로 가장 낮은 면(띠 TOUCH 안의 다른 높이가 섞였을 수 있다)
        top = m - seat_gap
        return {"seat_x": m, "top": top, "y": [round(cl[0][0] - rail_margin, 3), round(cl[-1][1] + rail_margin, 3)],
                "rails": [[round(p - rail_margin, 3), round(q + rail_margin, 3)] for p, q in cl], "z": [round(a, 3), round(c, 3)], "touch_z": [round(z0, 3), round(z1, 3)]}
    raise ValueError(f"{link}: 받침 기둥을 세울 자리가 없다")


def _flat_start(outline: np.ndarray) -> float:
    """볼록 윤곽에서 옆면(가장 바깥 y)이 시작하는 x — 그 밑은 둥근 아랫부분(무게로 앉는 곳), 위는 곧은 옆면(틈을 두는 곳)."""
    c = (outline[:, 1].min() + outline[:, 1].max()) / 2
    ext = outline[np.abs(np.abs(outline[:, 1] - c) - np.ptp(outline[:, 1]) / 2) < 0.05]
    return float(ext[:, 0].min()), float(ext[:, 0].max())


def measure(P, M) -> dict:
    """지그 치수를 영점 자세의 로봇 삼각망에서 잰다(→ jig.json의 dims — 지그는 이 값만으로 다시 지어진다)."""
    J, bed = P.jig, P.print.bed
    bodies = [k for k in M if k not in ("tub", "arms", "_com")]
    D = {"sides": {}}
    for s in SIDES:
        V, F = M[f"{s}_foot"]
        sole = float(V[:, 2].min())
        outline = section_hull(V, F, np.linspace(sole + 0.2, sole + J.guide_h, 4))       # 발판 둘레(발 주머니의 깊이 안의 단면들)
        f0, f1 = _flat_start(outline)
        post = lambda link: _post(M, bodies, f"{s}_{link}", J.seat_gap, J.post_gap, J.rail_margin)
        D["sides"][s] = {"sole_z": sole, "outline": np.round(outline, 4).tolist(), "flat_x": [f0, f1],
                         "thigh": post("thigh"), "shin": post("shin"), "hip": post("hip_roll_link"), "ankle": post("ankle_link")}
    sole = max(d["sole_z"] for d in D["sides"].values())
    z_wall = sole - J.seat_gap
    z_end = z_wall - J.wall + bed[0] - 2 * J.bed_margin                    # 지그 길이 = 베드 길이 − 여유(로봇 z가 베드 x로 눕는다)
    V, F = M["tub"]
    Vd, _ = dense(V, F, 0.4, (-1e3, -1e3, -1e3), (1e3, 1e3, z_end + 1.0))
    back = float(Vd[:, 0].min())
    zt0 = float(Vd[Vd[:, 0] < back + TOUCH][:, 2].min())                    # 등이 평평해지는 높이(밑 둘레 굴림 위)
    Va, Fa = M["arms"]
    near = (Va[:, 2] >= z_wall) & (Va[:, 2] <= z_end)
    x_top = float(Va[near, 0].min()) - J.arm_gap if near.any() else back + 30.0      # 몸통 받침 옆벽의 윗끝: 팔 밑
    slices = []
    z = zt0
    while z < z_end - 1e-6:
        z1 = min(z + J.slice, z_end)
        hull = section_hull(V, F, np.linspace(z, z1, 3))
        slices.append({"z": [round(z, 3), round(z1, 3)], "outline": np.round(hull, 4).tolist(), "flat_x": list(_flat_start(hull))})
        z = z1
    beyond = np.vstack([M[b][0][M[b][0][:, 2] > z_end] for b in bodies])
    seats = [back] + [float(np.min(np.array(d["outline"])[:, 0])) for d in D["sides"].values()]
    x_bot = min(float(beyond[:, 0].min()) - J.head_clear, min(seats) - J.seat_gap - J.base_t) if len(beyond) else min(seats) - J.seat_gap - J.base_t
    D.update({"z_wall": z_wall, "z_end": z_end, "x_bot": x_bot, "torso": {"back_x": back, "z": [zt0, z_end], "guide_top": x_top, "slices": slices}})
    return D


# ---------------------------------------------------------------- 지그 형상

def _prism(axis: str, pts, lo: float, hi: float):
    """2D 다각형 pts를 axis 방향으로 lo~hi만큼 민 기둥. 다각형 좌표: z축 (x, y) · x축 (y, z) · y축 (z, x)."""
    from build123d import Plane, Polygon, extrude
    o, xd, zd = {"z": ((0, 0, lo), (1, 0, 0), (0, 0, 1)), "x": ((lo, 0, 0), (0, 1, 0), (1, 0, 0)), "y": ((0, lo, 0), (0, 0, 1), (0, 1, 0))}[axis]
    pts = [(float(a), float(b)) for a, b in pts]
    if sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1])) < 0:
        pts = pts[::-1]
    return Plane(origin=o, x_dir=xd, z_dir=zd) * extrude(Polygon(*pts, align=None), amount=hi - lo)


def _box(lo, hi):
    return _prism("z", [(lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])], lo[2], hi[2])


def _cradle(P, outlines, x_bot: float, x_top: float, y_ext: float) -> list:
    """받침 판의 단면(xy 다각형들): 겉 상자에서 로봇 단면(볼록 윤곽 + 틈)을 위로(+x) 쓸어낸 자리를 뺀다 — 로봇을 위에서 곧게 내려놓는다.
    outlines = [(윤곽, 옆면이 시작하는 x)]. 옆면 밑의 둥근 아랫부분은 seat_gap(무게로 앉는다 — 옆 자리도 잡는다), 곧은 옆면은 fit, 입구는 lead만큼 45°로 벌린다."""
    from shapely.geometry import Polygon as SPoly, box as sbox
    from shapely.ops import unary_union
    J = P.jig
    up = lambda g: unary_union([g, SPoly([(x + 500.0, y) for x, y in g.exterior.coords])]).convex_hull     # 볼록 다각형을 위로 쓸어낸 자리
    cuts = []
    for o, xs in outlines:
        o = SPoly(o)
        low, wide = up(o.buffer(J.seat_gap, quad_segs=32)), up(o.buffer(J.fit, quad_segs=32))
        side = wide.intersection(sbox(xs, -1e3, 1e3, 1e3))
        mouth = unary_union([wide.intersection(sbox(x_top - J.lead, -1e3, x_top, 1e3)), wide.buffer(J.lead, join_style=2).intersection(sbox(x_top, -1e3, x_top + J.lead, 1e3))]).convex_hull
        cuts += [low, side, mouth]
    shape = sbox(x_bot, -y_ext, x_top, y_ext).difference(unary_union(cuts)).simplify(0.005)
    geoms = list(shape.geoms) if hasattr(shape, "geoms") else [shape]
    return [list(g.exterior.coords)[:-1] for g in geoms if g.area > 1.0]


def pieces(P, D) -> list:
    """[(이름, 솔리드)] — 지그를 이루는 기본 형상(상자 · 2D 윤곽을 민 기둥). 서로 겹쳐 붙어 한 덩어리가 된다."""
    from shapely.geometry import Polygon as SPoly, box as sbox
    from shapely.ops import unary_union
    J = P.jig
    xb, zw, ze = D["x_bot"], D["z_wall"], D["z_end"]
    sides = D["sides"]
    out = []
    # 끝 벽 + 발 주머니(발판 둘레): 발바닥이 벽에, 뒤꿈치의 둥근 아랫부분이 주머니 바닥에 앉고, 곧은 옆면이 발의 옆 자리와 돌아간 각을 잡는다
    x_top = min(d["flat_x"][1] for d in sides.values())
    y_ext = max(max(abs(np.array(d["outline"])[:, 1])) for d in sides.values()) + J.fit + J.guide_w
    sole_top = max(d["sole_z"] for d in sides.values()) + J.guide_h
    wall_top = max(max(np.array(d["outline"])[:, 0]) for d in sides.values())
    wall = unary_union([sbox(xb, -y_ext, x_top, y_ext)] + [SPoly(d["outline"]).buffer(J.fit + J.guide_w, quad_segs=16).intersection(sbox(xb, -y_ext, wall_top, y_ext))
                                                         for d in sides.values()]).simplify(0.005)       # 끝 벽: 발바닥 윤곽 둘레 + 주머니 판 높이까지만(가볍게)
    out.append(("end_wall", _prism("z", list(wall.exterior.coords)[:-1], zw - J.wall, zw)))
    for i, pts in enumerate(_cradle(P, [(d["outline"], d["flat_x"][0]) for d in sides.values()], xb, x_top, y_ext)):
        out.append((f"foot_pockets_{i}", _prism("z", pts, zw - 0.5, sole_top)))
    # 몸통 받침: 높이 slice마다 그 구간의 단면(가장 넓은 것)에 맞춘 홈 — 등과 둥근 뒷모서리가 앉고, 곧은 옆벽이 몸통의 옆 자리를 잡는다
    tz = D["torso"]
    sl = tz["slices"]
    y_t = max(max(abs(np.array(c["outline"])[:, 1])) for c in sl) + J.fit + J.guide_w
    for k, c in enumerate(sl):
        for i, pts in enumerate(_cradle(P, [(c["outline"], c["flat_x"][0])], xb, tz["guide_top"], y_t)):
            out.append((f"torso_cradle_{k}_{i}", _prism("z", pts, c["z"][0], c["z"][1])))
    for k, (z0, z1) in enumerate(((tz["z"][0], tz["z"][0] + J.rail_w), (ze - J.rail_w, ze))):   # 몸통 받침의 두 옆을 잇는 밑판(가운데는 비운다 — 등이 앉는 홈 바닥이 이미 있다)
        out.append((f"torso_tie_{k}", _box((xb, -y_t, z0), (xb + J.base_t, y_t, z1))))
    # 다리 밑 레일과 받침 기둥: 링크의 가장 낮은 면 밑(허벅지 옆판 뒤 끝 · 정강이 껍데기 뒤 · 고관절 롤 서보 뒤 · 발목 롤 서보 뒤)
    for s, d in sides.items():
        o = np.array(d["outline"])
        yc = float((o[:, 1].min() + o[:, 1].max()) / 2)
        out.append((f"rail_{s}", _box((xb, yc - J.rail_w / 2, zw - J.wall), (xb + J.base_t, yc + J.rail_w / 2, tz["z"][0] + J.rail_w))))
        for key in ("hip", "thigh", "shin", "ankle"):                    # 기둥: 닿는 면의 양 끝 아래 레일 둘(또는 옆판 뒤 끝마다 하나) + 밑판 + 버팀벽 하나(가볍게). 레일 사이는 케이블 자리
            c = d[key]
            rails = c["rails"]
            if len(rails) == 1 and rails[0][1] - rails[0][0] > 3 * J.post_w:
                rails = [[rails[0][0], rails[0][0] + J.post_w], [rails[0][1] - J.post_w, rails[0][1]]]
            out.append((f"{key}_web_{s}", _box((xb, c["y"][0], c["z"][0]), (xb + J.base_t, c["y"][1], c["z"][1]))))
            if len(rails) > 1:
                out.append((f"{key}_brace_{s}", _box((xb, c["y"][0], c["z"][0]), (c["top"] - J.cable, c["y"][1], c["z"][0] + J.guide_w))))
            for k, (a, b) in enumerate(rails):
                out.append((f"{key}_rail_{s}{k}", _box((xb, a, c["z"][0]), (c["top"], b, c["z"][1]))))
    return out


def solid(P, D=None):
    """지그 솔리드(로봇 좌표, 영점 자세의 로봇 밑). D가 없으면 jig.json의 치수로."""
    from build123d import Compound
    D = D or json.loads(OUT.read_text(encoding="utf-8"))["dims"]
    ps = [s for _, s in pieces(P, D)]
    out = ps[0]
    for s in ps[1:]:
        out = out + s
    return out.clean()


# ---------------------------------------------------------------- 검사: 삼각망 거리

def _closest_on_triangles(p, a, b, c):
    """점 p(N×3)에서 삼각형 abc(N×3씩)의 가장 가까운 점(Ericson, Real-Time Collision Detection 5.1.5)."""
    ab, ac, ap = b - a, c - a, p - a
    d1, d2 = np.einsum("ij,ij->i", ab, ap), np.einsum("ij,ij->i", ac, ap)
    bp = p - b
    d3, d4 = np.einsum("ij,ij->i", ab, bp), np.einsum("ij,ij->i", ac, bp)
    cp = p - c
    d5, d6 = np.einsum("ij,ij->i", ab, cp), np.einsum("ij,ij->i", ac, cp)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    den = np.where(np.abs(va + vb + vc) < 1e-30, 1e-30, va + vb + vc)
    v, w = vb / den, vc / den
    q = a + ab * v[:, None] + ac * w[:, None]                              # 면 안쪽
    sel = lambda m, val: np.where(m[:, None], val, q)
    with np.errstate(divide="ignore", invalid="ignore"):
        m = (va <= 0) & (d4 - d3 >= 0) & (d5 - d6 >= 0)                     # 변 bc
        q = sel(m, b + (c - b) * np.nan_to_num((d4 - d3) / ((d4 - d3) + (d5 - d6)))[:, None])
        m = (vb <= 0) & (d2 >= 0) & (d6 <= 0)                                # 변 ac
        q = sel(m, a + ac * np.nan_to_num(d2 / (d2 - d6))[:, None])
        m = (vc <= 0) & (d1 >= 0) & (d3 <= 0)                                # 변 ab
        q = sel(m, a + ab * np.nan_to_num(d1 / (d1 - d3))[:, None])
    q = sel((d6 >= 0) & (d5 <= d6), c)
    q = sel((d3 >= 0) & (d4 <= d3), b)
    q = sel((d1 <= 0) & (d2 <= 0), a)
    return q


class Field:
    """지그 겉면까지의 부호 거리(음수 = 지그 안). 지그 겉면을 변 0.5 mm 아래의 삼각형 조각으로 나눠 조각 가운데로 가까운 후보를 찾고,
    가까운 것(1 mm 안)은 후보 조각들까지의 정확한 거리(점–삼각형)로 다시 잰다. 부호는 가장 가까운 조각들의 법선 평균 쪽으로."""

    def __init__(self, P, S, names=None, size: float = 0.5):
        from scipy.spatial import cKDTree
        V, F = _tess(S, 0.01, 0.1)
        Vd, Fd = dense(V, F, size)
        T = Vd[Fd]
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
        n /= np.linalg.norm(n, axis=1)[:, None]
        self.T, self.c, self.n = T, T.mean(axis=1), n
        self.tree = cKDTree(self.c)
        self.V, self.F = V, F
        self.tag = np.full(len(self.c), -1)
        self.names = []
        for i, (nm, s) in enumerate(names or []):                 # 조각마다 어느 기본 형상의 겉면인지(겉 상자로) — 겹침이 어디서 났는지 적을 때
            b = s.bounding_box()
            inside = np.all((self.c >= np.array([b.min.X, b.min.Y, b.min.Z]) - 0.01) & (self.c <= np.array([b.max.X, b.max.Y, b.max.Z]) + 0.01), axis=1)
            self.tag[(self.tag < 0) & inside] = i
            self.names.append(nm)

    def __call__(self, p, k: int = 8):
        """(부호 거리, 가장 가까운 조각 번호)."""
        dist, i = self.tree.query(p, workers=-1)
        d = np.einsum("ij,ij->i", p - self.c[i], self.n[i])
        d = np.where(np.abs(d) < dist - 0.75, dist, d)                     # 조각의 면 위로 비치지 않는 먼 점: 바깥으로(아래에서 가까운 것만 다시 잰다)
        near = np.where(dist < 1.5)[0]
        if len(near):
            pp = p[near]
            _, cand = self.tree.query(pp, k=k, workers=-1)
            best = np.full(len(near), np.inf)
            dd = np.zeros((len(near), k))
            for j in range(k):
                t = self.T[cand[:, j]]
                q = _closest_on_triangles(pp, t[:, 0], t[:, 1], t[:, 2])
                dd[:, j] = np.linalg.norm(pp - q, axis=1)
            best = dd.min(axis=1)
            tie = dd <= best[:, None] + 1e-6
            nrm = np.einsum("ij,ijk->ik", tie.astype(float), self.n[cand])
            jbest = np.argmin(dd, axis=1)
            tb = self.T[cand[np.arange(len(near)), jbest]]
            q = _closest_on_triangles(pp, tb[:, 0], tb[:, 1], tb[:, 2])
            sg = np.sign(np.einsum("ij,ij->i", pp - q, nrm))
            sg[sg == 0] = 1.0
            d[near] = sg * best
            i[near] = cand[np.arange(len(near)), jbest]
        neg = np.where(d < 0)[0]
        if len(neg):                                                    # 안이라고 나온 점은 반직선이 겉면을 몇 번 지나는지로 다시 본다(홀수 = 안)
            d[neg[~self.inside(p[neg])]] *= -1.0
        return d, i

    def inside(self, p) -> np.ndarray:
        """점이 지그 안인지: 비스듬한 반직선이 지그 삼각망(쪼개기 전)을 지나는 횟수가 홀수."""
        T = self.V[self.F]
        e1, e2 = T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]
        dvec = np.array([0.8, 0.36, 0.48])
        h = np.cross(dvec, e2)
        a = np.einsum("ij,ij->i", e1, h)
        ok = np.abs(a) > 1e-12
        T0, e1, e2, h, a = T[ok, 0], e1[ok], e2[ok], h[ok], a[ok]
        out = np.zeros(len(p), bool)
        for c0 in range(0, len(p), 256):
            pp = p[c0:c0 + 256]
            s_ = pp[:, None, :] - T0[None]
            u = np.einsum("nmj,mj->nm", s_, h) / a
            qv = np.cross(s_, e1[None])
            v = np.einsum("j,nmj->nm", dvec, qv) / a
            t = np.einsum("nmj,mj->nm", qv, e2) / a
            hit = (u >= 0) & (u <= 1) & (v >= 0) & (u + v <= 1) & (t > 0)
            out[c0:c0 + 256] = hit.sum(axis=1) % 2 == 1
        return out


def frames(P) -> dict:
    """다리 관절 → (축 단위 벡터, 축 위의 점) — 왼다리. leg.joint_frames와 같다."""
    from cad.v2 import leg
    out = {}
    for j, (ax, p) in leg.joint_frames(P).items():
        a = np.zeros(3)
        a[ax] = 1.0
        out[j] = (a, np.asarray(p, float))
    return out


def _rot(a, ang: float) -> np.ndarray:
    from scipy.spatial.transform import Rotation
    return Rotation.from_rotvec(np.asarray(a) * ang).as_matrix()


def leg_transforms(P, q: dict, fr=None) -> list:
    """왼다리의 링크별 변환 [(R, t)] — 관절 각 q(°, 왼다리 기준 이름). leg.posed와 같은 순서로 곱한다(몸통에서 차례로)."""
    from cad.v2 import leg
    fr = fr or frames(P)
    R, t = np.eye(3), np.zeros(3)
    out = []
    for j in leg.JOINTS:
        a, p = fr[j]
        Rj = _rot(a, math.radians(float(q.get(j, 0.0))))
        tj = p - Rj @ p
        R, t = R @ Rj, R @ tj + t
        out.append((R.copy(), t.copy()))
    return out


def link_of(body: str):
    """몸 이름 → (쪽, 링크 번호) — 몸통이면 (None, -1)."""
    from cad.v2 import leg
    if body[:2] in ("l_", "r_") and body[2:] in leg.LINKS:
        return body[0], leg.LINKS.index(body[2:]) - 1
    return None, -1


def pose_points(P, pts: dict, q: dict, twist=None, fr=None) -> dict:
    """몸별 점 pts를 자세 q(°, 이름 l_knee처럼 — 로봇 부호)로 옮긴다. twist = (평행 이동 3, 회전 벡터 3, rad) — 로봇 전체(몸통 포함)를 그만큼 움직인다."""
    fr = fr or frames(P)
    T = {}
    for s in SIDES:
        sub = {k[2:]: v for k, v in q.items() if k.startswith(s + "_")}
        if s == "r":
            sub = {k: (-v if k in MIRRORED else v) for k, v in sub.items()}
        T[s] = leg_transforms(P, sub, fr)
    out = {}
    m = np.array([1.0, -1.0, 1.0])
    for b, p in pts.items():
        s, i = link_of(b)
        if s is None:
            x = p
        else:
            R, t = T[s][i]
            x = (p @ R.T + t) if s == "l" else ((p * m) @ R.T + t) * m
        if twist is not None:
            x = x @ _rot(twist[3:], 1.0).T + np.asarray(twist[:3])
        out[b] = x
    return out


def sample_robot(M, field: Field, keep: float = 8.0, size: float = 0.8) -> dict:
    """몸별 겉면 점(변 size 아래로 나눈 삼각망의 꼭짓점) — 영점 자세에서 지그 겉면까지 keep mm 안인 것만(±2°로는 그보다 많이 움직이지 않는다).
    나누기 전에 지그에서 먼 삼각형(꼭짓점의 거리 − 가장 긴 변 > keep)은 버린다."""
    lo, hi = field.V.min(axis=0) - keep, field.V.max(axis=0) + keep
    out = {}
    for b, m in M.items():
        if b in ("tub", "arms", "_com"):
            continue
        V, F = m
        T = V[F]
        inbox = np.all((T.max(axis=1) >= lo) & (T.min(axis=1) <= hi), axis=1)
        F = F[inbox]
        if not len(F):
            continue
        used = np.unique(F)
        d = np.full(len(V), np.inf)
        d[used] = np.abs(field(V[used])[0])
        T = V[F]
        edge = np.max(np.linalg.norm(T - np.roll(T, 1, axis=1), axis=2), axis=1)
        F = F[d[F].min(axis=1) - edge <= keep]
        Vd, _ = dense(V, F, size)
        if not len(Vd):
            continue
        dd, _ = field(Vd)
        Vd = Vd[np.abs(dd) < keep]
        if len(Vd):
            out[b] = Vd
    return out


def surfaces(P, D) -> list:
    """자리를 잡는 면들: 받침(seat — 무게나 손으로 눌러 닿는다: 틈이 열리거나 겹치면 알아챈다)과 안내(guide — 틈만큼 떠 있다: 겹쳐야 알아챈다).
    [(이름, 종류, 몸, 지그 면 법선의 조건, 고르는 상자 (lo, hi), 영점의 틈)] — 법선은 지그 면에서 로봇 쪽."""
    J = P.jig
    big = 1e3
    tz = D["torso"]
    up = lambda n: n[:, 0] > 0.3                                                  # 위를 보는 면(무게로 앉는다)
    side = lambda sg: (lambda n: (np.abs(n[:, 0]) <= 0.3) & (sg * n[:, 1] > 0.9))
    flat_up = lambda n: n[:, 0] > 0.97
    zt = ((-big, -big, tz["z"][0] - 1), (big, big, tz["z"][1] + 1))
    out = [("torso_back", "seat", "trunk", up, zt, J.seat_gap),
           ("torso_side_l", "guide", "trunk", side(-1), zt, J.fit),
           ("torso_side_r", "guide", "trunk", side(1), zt, J.fit)]
    for s, d in D["sides"].items():
        zf = ((-big, -big, d["sole_z"] + 0.05), (big, big, d["sole_z"] + J.guide_h + 0.5))
        out += [(f"sole_{s}", "seat", f"{s}_foot", lambda n: n[:, 2] > 0.97, ((-big, -big, -big), (big, big, d["sole_z"] + 0.5)), J.seat_gap),
                (f"heel_{s}", "seat", f"{s}_foot", up, zf, J.seat_gap),
                (f"pocket_{s}", "guide", f"{s}_foot", lambda n: (np.abs(n[:, 0]) <= 0.3) & (np.abs(n[:, 2]) < 0.2), zf, J.fit)]
        for key, link in (("hip", "hip_roll_link"), ("thigh", "thigh"), ("shin", "shin"), ("ankle", "ankle_link")):
            out.append((f"{key}_{s}", "seat", f"{s}_{link}", flat_up, ((-big, -big, -big), (d[key]["seat_x"] + 1, big, big)), J.seat_gap))
    return out


def zero_field(field: Field, pts: dict) -> dict:
    """영점 자세의 몸별 (부호 거리, 가장 가까운 조각 번호) — 움직이지 않은 몸은 자세마다 다시 재지 않는다."""
    return {b: field(p) for b, p in pts.items()}


def contacts(P, D, field: Field, pts: dict, z0: dict) -> dict:
    """영점 자세에서 각 면에 닿는(영점의 틈에서 0.08 mm 안) 로봇 점들: 이름 → {종류, 몸, 점 번호, 점, 법선, 영점 거리}."""
    out = {}
    for name, kind, body, pred, (lo, hi), nominal in surfaces(P, D):
        p = pts[body]
        d, i = z0[body]
        nn = field.n[i]
        ok = (d < nominal + 0.08) & (d > -0.02) & np.all((p >= lo) & (p <= hi), axis=1) & pred(nn)
        idx = np.where(ok)[0]
        out[name] = {"kind": kind, "body": body, "idx": idx, "p": p[idx], "n": nn[ok], "d0": d[idx], "nominal": nominal}
    return out


def _moved(body: str, q: dict, twist) -> bool:
    if twist is not None and np.any(np.abs(twist) > 0):
        return True
    from cad.v2 import leg
    s, i = link_of(body)
    if s is None:
        return False
    return any(abs(q.get(f"{s}_{j}", 0.0)) > 1e-12 for j in leg.JOINTS[:i + 1])


def evaluate(P, field: Field, pts: dict, con: dict, q: dict, twist=None, fr=None, z0=None) -> dict:
    """자세 q(+ 몸 전체 이동 twist)에서: 지그에 가장 깊이 들어간 로봇 점(겹침 mm, 어느 몸 × 어느 지그 형상), 받침면마다 영점보다 더 벌어진 틈(mm)."""
    moved = {b: p for b, p in pts.items() if z0 is None or _moved(b, q, twist)}
    X = pose_points(P, moved, q, twist, fr)
    pen, where = 0.0, ""
    sd = {}
    for b in pts:
        d, i = field(X[b]) if b in X else z0[b]
        sd[b] = d
        k = int(np.argmin(d))
        if -d[k] > pen:
            pen = float(-d[k])
            t = field.tag[i[k]]
            where = f"{b} × {field.names[t] if t >= 0 else '?'}"
    opening = {}
    for name, c in con.items():
        if c["kind"] != "seat" or not len(c["idx"]):
            continue
        opening[name] = float((sd[c["body"]][c["idx"]] - c["d0"]).max())
    gap = max(opening.values()) if opening else 0.0
    J = P.jig
    return {"penetration": round(pen, 3), "where": where, "opening": round(gap, 3), "open_at": max(opening, key=opening.get) if opening else "",
            "detected": bool(pen >= J.detect or gap >= J.detect)}


# ---------------------------------------------------------------- 오차 쌓임(선형 계획)

JOINT_KEYS = [f"{s}_{j}" for s in SIDES for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")]


def _fps(p: np.ndarray, k: int) -> np.ndarray:
    """가장 먼 점 고르기: p에서 서로 멀리 떨어진 k개의 번호(첫 점 = 가운데에서 가장 먼 점)."""
    if len(p) <= k:
        return np.arange(len(p))
    sel = [int(np.argmax(np.linalg.norm(p - p.mean(axis=0), axis=1)))]
    d = np.linalg.norm(p - p[sel[0]], axis=1)
    for _ in range(k - 1):
        sel.append(int(np.argmax(d)))
        d = np.minimum(d, np.linalg.norm(p - p[sel[-1]], axis=1))
    return np.array(sel)


def jacobian(P, body: str, p: np.ndarray, n: np.ndarray, fr=None) -> np.ndarray:
    """점 p(몸 body, 영점 자세)가 법선 n 방향으로 움직이는 양의 미분: [몸 전체 평행 3 · 회전 3(rad) · 관절 열둘(rad)] — 행마다 하나."""
    from cad.v2 import leg
    fr = fr or frames(P)
    J = np.zeros((len(p), 6 + len(JOINT_KEYS)))
    J[:, :3] = n
    J[:, 3:6] = np.cross(p, n)
    s, i = link_of(body)
    if s is None:
        return J
    m = np.array([1.0, -1.0, 1.0])
    for k, j in enumerate(leg.JOINTS[:i + 1]):
        a, o = fr[j]
        if s == "l":
            v = np.cross(a, p - o)
        else:                                                       # 오른다리: 왼다리 거울상에서 돌린 뒤 다시 비춘다(x · z축 관절은 각도 부호도 뒤집힌다)
            v = np.cross(a, p * m - o) * m * (-1.0 if j in MIRRORED else 1.0)
        J[:, 6 + JOINT_KEYS.index(f"{s}_{j}")] = np.einsum("ij,ij->i", v, n)
    return J


def rows(P, con: dict, pts: dict, z0: dict, field: Field, k_seat: int = 60, k_near: int = 150, near: float = 2.0, fr=None) -> dict:
    """선형 계획의 행: 받침면에 닿는 점(면마다 k_seat개 — 자리와 법선이 고루)과, 지그에 near mm 안으로 가까운 그 밖의 로봇 점(몸마다 k_near개 — 움직이면 파고들 수 있는 곳).
    A(행 = 점, 열 = 몸 이동 6 + 관절 12) · 영점의 틈 · 면 이름 · 종류(seat · guide · near)."""
    fr = fr or frames(P)
    A, gap, names, kinds = [], [], [], []
    used = {}
    for name, c in con.items():
        if not len(c["idx"]):
            continue
        sel = _fps(np.c_[c["p"], 30.0 * c["n"]], k_seat)
        A.append(jacobian(P, c["body"], c["p"][sel], c["n"][sel], fr))
        gap += list(c["d0"][sel])
        names += [name] * len(sel)
        kinds += [c["kind"]] * len(sel)
        used.setdefault(c["body"], set()).update(c["idx"].tolist())
    for b, p in pts.items():
        d, i = z0[b]
        idx = np.setdiff1d(np.where((d < near) & (d > -0.02))[0], np.fromiter(used.get(b, ()), int))
        if not len(idx):
            continue
        sel = idx[_fps(np.c_[p[idx], 10.0 * field.n[i[idx]]], k_near)]
        A.append(jacobian(P, b, p[sel], field.n[i[sel]], fr))
        gap += list(d[sel])
        names += [f"near_{b}"] * len(sel)
        kinds += ["near"] * len(sel)
    return {"A": np.vstack(A), "gap": np.array(gap), "names": names, "kinds": kinds}


def stack(P, R: dict, robot_tol: bool = False) -> dict:
    """관절마다 남는 오차의 가장 나쁜 값(°) — 선형 계획: 모든 받침면이 ±tol 안에서 어긋나 있고(로봇은 그 면에 앉는다), 다른 로봇 점은 지그에 파고들지 못할 때(틈 + tol),
    그 관절이 0°에서 가장 멀리 갈 수 있는 각. robot_tol이면 로봇 쪽 출력면의 ±tol도 더한다. 묶인 면 = 그 끝에서 한계에 닿은 받침면들."""
    from scipy.optimize import linprog
    Jp = P.jig
    A, g, kinds, nm = R["A"], R["gap"], np.array(R["kinds"]), np.array(R["names"])
    t = Jp.tol * (2.0 if robot_tol else 1.0)
    seat = kinds == "seat"
    A_ub = np.vstack([A[seat], -A[seat], -A[~seat]])
    b_ub = np.r_[np.full(seat.sum(), t), np.full(seat.sum(), t), g[~seat] + t]
    names = np.r_[nm[seat], nm[seat], nm[~seat]]
    out = {}
    for k, key in enumerate(JOINT_KEYS):
        c = np.zeros(A.shape[1])
        c[6 + k] = -1.0
        r = linprog(c, A_ub=A_ub, b_ub=b_ub, bounds=[(None, None)] * A.shape[1], method="highs")
        if r.status != 0:
            out[key] = {"deg": None, "binding": [], "status": r.message}
            continue
        act = (np.abs(A_ub @ r.x - b_ub) < 1e-7) & ~np.char.startswith(names.astype(str), "near_")
        out[key] = {"deg": round(math.degrees(r.x[6 + k]), 3), "binding": sorted(set(names[act].tolist()))}
    return out


def worst_detect(P, R: dict, key: str, deg: float):
    """관절 key를 deg만큼 어긋나게 둔 채, 나머지(다른 관절 열하나 · 로봇 전체의 자리)를 마음대로 바꿔 지그에 가장 잘 앉힌 자리 — 선형 계획.
    지그는 단단하니 로봇은 어디에도 파고들지 못한다(모든 행의 틈 ≥ 0). 그 조건에서 받침면의 가장 큰 틈 σ를 가장 작게 한다.
    σ ≥ detect면: 그 관절이 그만큼 어긋난 로봇은 어떻게 놓아도 어느 받침면이 σ 넘게 뜬다(알아챈다). → (σ mm, 자세 q(°), 몸 이동 twist)."""
    from scipy.optimize import linprog
    A, g, kinds = R["A"], R["gap"], np.array(R["kinds"])
    seat = kinds == "seat"
    n = A.shape[1]
    A_ub = np.vstack([np.c_[A[seat], -np.ones(seat.sum())], np.c_[-A, np.zeros(len(A))]])   # 받침의 틈 ≤ σ, 모든 틈 ≥ 0
    b_ub = np.r_[-g[seat], g]
    k = 6 + JOINT_KEYS.index(key)
    A_eq = np.zeros((1, n + 1))
    A_eq[0, k] = 1.0
    c = np.zeros(n + 1)
    c[-1] = 1.0
    lim = [(-5.0, 5.0)] * 3 + [(-math.radians(3), math.radians(3))] * 3 + [(-math.radians(6), math.radians(6))] * len(JOINT_KEYS) + [(0, None)]
    r = linprog(c, A_ub=A_ub, b_ub=b_ub, A_eq=A_eq, b_eq=[math.radians(deg)], bounds=lim, method="highs")      # 선형으로 볼 수 있는 범위 안에서만(5 mm · 3° · 다른 관절 6°)
    if r.status == 2:                                                  # 놓을 자리가 없다: 그 범위 안 어디에 놓아도 어딘가 겹친다(옆 안내 · 주머니 · 끝 벽에 걸린다)
        return None, {key: deg}, None
    x = r.x
    q = {kk: math.degrees(x[6 + i]) for i, kk in enumerate(JOINT_KEYS)}
    return float(x[-1]), q, np.r_[x[:3], x[3:6]]


# ---------------------------------------------------------------- 검사 묶음

def cases(P) -> list:
    """[(이름, 자세 q)] — 쪽마다: 관절 하나씩 ±d, 그리고 서로 가릴 수 있는 짝(다리 전체가 기울었는데 발은 평평한 것 등)."""
    d = P.jig.test_deg
    out = []
    for s in SIDES:
        ko = "왼" if s == "l" else "오른"
        for j, nm in (("hip_yaw", "고관절 요"), ("hip_roll", "고관절 롤"), ("hip_pitch", "고관절 피치"), ("knee", "무릎"), ("ankle_pitch", "발목 피치"), ("ankle_roll", "발목 롤")):
            for sg in (1, -1):
                out.append((f"{ko} {nm} {sg * d:+g}°", {f"{s}_{j}": sg * d}))
        for sg in (1, -1):
            out += [(f"{ko} 다리 전체 앞뒤로 기움(발은 평평) {sg * d:+g}°", {f"{s}_hip_pitch": sg * d, f"{s}_ankle_pitch": -sg * d}),
                    (f"{ko} 다리 전체 옆으로 기움(발은 평평) {sg * d:+g}°", {f"{s}_hip_roll": sg * d, f"{s}_ankle_roll": -sg * d}),
                    (f"{ko} 무릎 굽힘(발 자리 그대로) {sg * d:+g}°", {f"{s}_hip_pitch": -sg * d / 2, f"{s}_knee": sg * d, f"{s}_ankle_pitch": -sg * d / 2}),
                    (f"{ko} 허벅지만 기움(정강이는 곧게) {sg * d:+g}°", {f"{s}_hip_pitch": sg * d, f"{s}_knee": -sg * d}),
                    (f"{ko} 정강이만 기움(발은 평평) {sg * d:+g}°", {f"{s}_knee": sg * d, f"{s}_ankle_pitch": -sg * d}),
                    (f"{ko} 요와 발목 롤 {sg * d:+g}°", {f"{s}_hip_yaw": sg * d, f"{s}_ankle_roll": -sg * d})]
    return out


def fingerprint(P) -> str:
    """지문: 다리 · 팔 · 머리 형상과 몸통 params(ranges.fingerprint) + 지그 params."""
    from cad.v2 import ranges
    return hashlib.sha1(json.dumps([ranges.fingerprint(P), vars(P.jig), P.print.bed], sort_keys=True).encode()).hexdigest()[:16]


def insertion(P, field: Field, pts: dict, D) -> dict:
    """곧게 위에서 넣고 빼기: 지그의 아래를 보는 면이 모두 바닥(베드에 닿는 면)에 있으면 지그는 바닥에서 위로 솟은 기둥들뿐이다(받침 없이 뽑힌다).
    그러면 영점 자세에서 겹치지 않고 바닥보다 낮은 로봇 점이 없는 한, 로봇을 +x(탁자에서 위)로 들어 올리는 길 어디에서도 지그에 닿지 않는다.
    확인 삼아 몇 높이에서 직접 잰다."""
    T = field.V[field.F]
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    a = np.linalg.norm(n, axis=1)
    down = n[:, 0] / np.maximum(a, 1e-12) < -1e-3
    off = down & (np.abs(T[:, :, 0] - D["x_bot"]).max(axis=1) > 1e-3)
    low = min(float(p[:, 0].min()) for p in pts.values())
    worst, at = 0.0, None
    for d in (0.1, 0.5, 2.0, 10.0, 40.0):
        pen = max(float(-field(x + np.array([d, 0.0, 0.0]))[0].min()) for x in pts.values())
        if pen > worst:
            worst, at = pen, d
    return {"overhang_area_mm2": round(float(a[off].sum() / 2), 3), "robot_min_x": round(low, 3), "x_bot": D["x_bot"], "lift_penetration": round(worst, 3), "at_mm": at}


def mass(P, S) -> dict:
    """무게: 슬라이서(있으면 — slice.slice_one, 놓는 방향은 slice.ORIENT)와 어림 식(robot.estimate_mass)."""
    import tempfile
    from cad.v2 import robot, slice as slicer, style
    out = {"volume_cm3": round(style.vol(S) / 1000.0, 2), "estimate_g": round(robot.estimate_mass(S), 1)}
    if slicer.SLICER.exists():
        with tempfile.TemporaryDirectory(prefix="v2_jig_") as tmp:
            r = slicer.slice_one(P, "zero_jig", S, Path(tmp))
            sup = slicer.slice_one(P, "zero_jig", S, Path(tmp), support=True)
        out.update({"g": r["g"], "time": r["time"], "support_g": round(sup["g"] - r["g"], 2), "size": r["size"], "orient": slicer.ORIENT["zero_jig"][1]})
    return out


# ---------------------------------------------------------------- 그림

ROBOT_RGBA, JIG_RGBA, LINK_RGBA = (0.36, 0.37, 0.40, 1.0), (0.50, 0.86, 0.72, 1.0), (0.24, 0.25, 0.28, 1.0)


def figures(P, M, S, out: Path = FIG) -> list:
    """그림 둘: 지그에 누운 로봇(네 방향) · 지그만(네 방향). 화면 위쪽 = 탁자에서 위(로봇 +x)."""
    from PIL import Image, ImageDraw
    from cad import render
    from cad.scene import font
    out.mkdir(parents=True, exist_ok=True)
    robot = [render.Item(b, M[b], LINK_RGBA if b[:2] in ("l_", "r_") else ROBOT_RGBA) for b in M if b not in ("tub", "arms", "_com")]
    jig = [render.Item("jig", _tess(S, 0.02, 0.15), JIG_RGBA)]
    lo, hi = _tess(S, 0.05, 0.3)[0].min(axis=0), _tess(S, 0.05, 0.3)[0].max(axis=0)
    paths = []
    views = (("비스듬히 위에서(발 쪽)", (1.0, 0.9, -1.1), (1, 0, 0)), ("옆에서", (0.0, 1.0, 0.0), (1, 0, 0)),
             ("발 쪽 끝에서", (0.15, 0.1, -1.0), (1, 0, 0)), ("위에서", (1.0, 0.0, 0.0), (0, 0, 1)))
    for fname, items, title, bounds in (
            ("robot_in_jig.png", robot + jig, "Mobi v2 다리 영점 지그 — 로봇을 등으로 눕혀 얹은 모습(민트 = 지그, 탁자는 그림 아래쪽)", None),
            ("jig.png", jig, "Mobi v2 다리 영점 지그 — 한 덩어리, 바닥을 베드에 놓고 받침 없이 뽑는다", (lo, hi))):
        ims = []
        for cap, d, up in views:
            arr, _ = render.render_view(items, d, up, px=900, bounds=bounds)
            im = Image.fromarray(arr)
            ImageDraw.Draw(im).text((12, 10), cap, fill=(30, 30, 30), font=font(24))
            ims.append(im)
        W, H = sum(i.size[0] for i in ims[:2]), sum(max(a.size[1], b.size[1]) for a, b in (ims[:2], ims[2:])) + 60
        sheet = Image.new("RGB", (max(W, sum(i.size[0] for i in ims[2:])), H), "white")
        y = 60
        for row in (ims[:2], ims[2:]):
            x = 0
            for im in row:
                sheet.paste(im, (x, y))
                x += im.size[0]
            y += max(i.size[1] for i in row)
        ImageDraw.Draw(sheet).text((14, 14), title, fill=(20, 20, 20), font=font(28))
        sheet.save(out / fname)
        paths.append(out / fname)
    return paths


# ---------------------------------------------------------------- 실행

def _log(msg: str, t0=[None]):
    import time
    t0[0] = t0[0] or time.time()
    print(f"[{time.time() - t0[0]:5.0f} s] {msg}", flush=True)


def run(P, M=None, slicer: bool = True, figs: bool = True) -> dict:
    M = M or robot_meshes(P)
    _log("로봇 삼각망")
    D = measure(P, M)
    pcs = pieces(P, D)
    S = solid(P, D)
    _log("치수 · 지그 솔리드")
    field = Field(P, S, pcs)
    pts = sample_robot(M, field)
    z0 = zero_field(field, pts)
    con = contacts(P, D, field, pts, z0)
    fr = frames(P)
    _log(f"거리 마당 · 로봇 점 {sum(len(v) for v in pts.values())}개")
    zero_gaps = {}
    for name, c in con.items():
        zero_gaps[name] = {"kind": c["kind"], "nominal": c["nominal"], "points": int(len(c["idx"])), "gap_mm": [round(float(c["d0"].min()), 3), round(float(c["d0"].max()), 3)] if len(c["idx"]) else None}
    zero = evaluate(P, field, pts, con, {}, fr=fr, z0=z0)
    detect = []
    for name, q in cases(P):
        detect.append({"case": name, "q": q, **evaluate(P, field, pts, con, q, fr=fr, z0=z0)})
    _log("±각 검사")
    R = rows(P, con, pts, z0, field, fr=fr)
    st, st2 = stack(P, R), stack(P, R, robot_tol=True)
    worst = []
    for key in JOINT_KEYS:
        for sg in (1, -1):
            sigma, q, tw = worst_detect(P, R, key, sg * P.jig.test_deg)
            ev = evaluate(P, field, pts, con, {k: v for k, v in q.items() if abs(v) > 1e-9}, twist=tw, fr=fr, z0=z0)
            worst.append({"joint": key, "deg": sg * P.jig.test_deg, "lp_sigma_mm": None if sigma is None else round(sigma, 3),
                          "q": {k: round(v, 3) for k, v in q.items() if abs(v) > 1e-4}, "twist": None if tw is None else [round(float(v), 5) for v in tw], **ev})
    _log("선형 계획 · 가장 숨기 쉬운 짝")
    b = S.bounding_box()
    bed = P.print.bed
    from build123d import Rot
    from cad.v2 import slice as slicer_mod
    placed = slicer_mod.ORIENT["zero_jig"][0] * S
    pb = placed.bounding_box()
    out = {"version": P.version, "fingerprint": fingerprint(P), "params": vars(P.jig), "dims": D,
           "solid": {"valid": bool(S.is_valid), "solids": len(S.solids()), "size_robot_xyz": [round(v, 1) for v in (b.size.X, b.size.Y, b.size.Z)],
                     "print_size": [round(v, 1) for v in (pb.size.X, pb.size.Y, pb.size.Z)], "fits_bed": bool(all(a < c for a, c in zip((pb.size.X, pb.size.Y, pb.size.Z), bed)))},
           "zero": {**zero, "surfaces": zero_gaps}, "insertion": insertion(P, field, pts, D), "com_z": round(float(M["_com"][2]), 1),
           "support_z": [round(D["z_wall"], 1), round(D["z_end"], 1)],
           "stack": {k: {"jig_deg": st[k]["deg"], "jig_robot_deg": st2[k]["deg"], "binding": [str(x) for x in st[k]["binding"]]} for k in JOINT_KEYS},
           "detect": detect, "worst": worst}
    if slicer:
        out["mass"] = mass(P, S)
    else:
        from cad.v2 import robot as rb, style
        out["mass"] = {"volume_cm3": round(style.vol(S) / 1000.0, 2), "estimate_g": round(rb.estimate_mass(S), 1)}
    out["_paths"] = [str(p.relative_to(ROOT)) for p in figures(P, M, S)] if figs else []
    _log("무게 · 그림")
    return out


def main():
    import sys
    P = load()
    D = run(P, slicer="--no-slice" not in sys.argv)
    paths = D.pop("_paths")
    OUT.write_text(json.dumps(D, indent=1, ensure_ascii=False), encoding="utf-8")
    z = D["zero"]
    print(f"지그 {' × '.join(f'{v:g}' for v in D['solid']['print_size'])} mm(베드에 놓은 방향), 솔리드 {D['solid']['solids']}개, 올바름 {D['solid']['valid']}, "
          f"무게 {D['mass'].get('g', D['mass']['estimate_g'])} g · {D['mass'].get('time', '—')}")
    ins = D["insertion"]
    print(f"영점: 겹침 {z['penetration']} mm({z['where']}), 아래를 보는 면(바닥 말고) {ins['overhang_area_mm2']} mm², 들어 올리며 겹침 {ins['lift_penetration']} mm, 무게중심 z {D['com_z']} (받침 {D['support_z']})")
    for name, g in z["surfaces"].items():
        print(f"  {name:14s} {g['kind']:5s} 점 {g['points']:6d}  영점 틈 {g['gap_mm']}")
    print(f"{'관절':18s} {'오차(지그)':>9s} {'+로봇':>7s}  묶인 면")
    for k, r in D["stack"].items():
        print(f"  {k:16s} {r['jig_deg']!s:>9s} {r['jig_robot_deg']!s:>7s}  {', '.join(r['binding'])}")
    bad = [r for r in D["detect"] + D["worst"] if not r["detected"]]
    print(f"±{P.jig.test_deg:g}° 검사 {len(D['detect'])}가지 + 가장 숨기 쉬운 짝 {len(D['worst'])}가지 — 못 알아챈 것 {len(bad)}")
    for r in D["worst"]:
        sig = "놓을 자리 없음" if r["lp_sigma_mm"] is None else f"σ {r['lp_sigma_mm']:.2f} mm"
        print(f"  {r['joint']:16s} {r['deg']:+g}°  {sig} → 겹침 {r['penetration']:.2f}({r['where']}) · 틈 {r['opening']:.2f}({r['open_at']})")
    for r in bad:
        print("  못 알아챔:", r.get("case") or r.get("joint"), r["penetration"], r["opening"])
    print(OUT.relative_to(ROOT), *paths)


if __name__ == "__main__":
    main()
