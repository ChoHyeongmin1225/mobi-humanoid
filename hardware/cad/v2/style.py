"""v2 겉모양을 만드는 기본 형상: 단면을 이어 만든 곡면(몸통), 둥근 기둥 · 둘레 굴림, 옆모습 판, 캡슐 · 타원체.

네모 상자가 아닌 모양(2026-12-09 밤 사용자 결정)을 위해 모든 부품이 이 형상들로 지어진다. 참고한 생각(파일은 가져오지 않았다):
- NAO: 둥근 가슴과 가슴 한가운데의 둥근 장식, 원통 같은 어깨.
- ROBOTIS OP3 · Unitree G1: 밝은 껍데기 + 어두운 관절(서보)의 두 색.
- Robi · RoBoHoN · Alpha Mini: 큰 머리, 캡슐 같은 팔다리, 둥근 장화 같은 발.
- microban: 다리 서보 덩어리의 배치(구조).
- 화면이 얼굴인 로봇(LOOI · EMO): 화면 뒤의 둥근 받침.
3D 프린터(FDM)에서 깨끗하게 나오게: 세로에 가까운 면은 마음대로 굽히고, 거의 누운 굽은 면(층 계단이 보인다)은 피한다. 베드에 닿는 쪽 둘레는 45° 안쪽 경사로.
둥글리기는 단순한 기둥에 먼저 하고 그 뒤에 구멍을 판다(복잡한 형상에 하면 실패하기 쉽다).
"""
from __future__ import annotations

import math

import numpy as np
from build123d import Axis, Box, Circle, Cylinder, Face, Plane, Polygon, Pos, RectangleRounded, Rot, Sphere, Spline, Wire, extrude, fillet, loft, scale


def smooth(t: float) -> float:
    """0~1 사이를 부드럽게 잇는 값(양 끝 기울기 0)."""
    t = min(max(float(t), 0.0), 1.0)
    return t * t * (3.0 - 2.0 * t)


def ring(xb: float, xf: float, b: float, rb: float, rf: float, nb: float, nf: float, z: float, n: int = 72) -> list:
    """위에서 본 닫힌 단면의 점 n개(앞 끝에서 왼쪽으로 한 바퀴, 곡선 길이로 고르게): 옆은 y = ±b로 평평하고(x = xb + rb ~ xf − rf), 앞뒤는 지수 nf · nb의 둥근 곡선.

    rb + rf가 앞뒤 길이와 같으면 평평한 구간이 없는 달걀꼴(지수 2면 타원)이다.
    """
    xs_f, xs_b = xf - rf, xb + rb
    m = 240
    t = np.linspace(0.0, math.pi / 2, m)
    front = np.c_[xs_f + rf * np.cos(t) ** (2 / nf), b * np.sin(t) ** (2 / nf)]
    back = np.c_[xs_b - rb * np.sin(t) ** (2 / nb), b * np.cos(t) ** (2 / nb)]
    half = np.vstack([front, back]) if abs(xs_f - xs_b) < 1e-9 else np.vstack([front, np.c_[np.linspace(xs_f, xs_b, 40)[1:-1], np.full(38, b)], back])
    seg = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(half, axis=0), axis=1))]
    k = n // 2
    u = np.linspace(0.0, seg[-1], k + 1)
    left = np.c_[np.interp(u, seg, half[:, 0]), np.interp(u, seg, half[:, 1])]
    left[0, 1] = left[-1, 1] = 0.0
    pts = [(float(x), float(y)) for x, y in left] + [(float(x), -float(y)) for x, y in left[-2:0:-1]]
    return [(x, y, z) for x, y in pts]


def skin(rows: list, n: int = 96):
    """단면들을 이은 솔리드 — 평평한 세모 면으로만 된 다면체. rows = [(z, xb, xf, b, rb, rf, nb, nf)], 단면마다 점 n개.

    처음에는 단면을 매끈한 곡면(스플라인 loft)으로 이었다. 그 솔리드는 불 연산(구멍 · 덧살)이 여러 번 겹치면 오류 없이 틀린 결과를 냈다 —
    부피가 5 cm³ 줄거나, 껍질이 둘이 되거나, 같은 모양의 왼쪽은 되고 오른쪽은 빈 결과가 나왔다(2026-12-10). 평평한 면끼리의 불 연산은 그런 일이 없다.
    점 사이 3 mm · 단면 사이 3 mm라 모서리(반지름 13)에서 곡선과의 차이는 0.1 mm — 출력물에서 보이지 않는다.
    """
    from build123d import Shell, Solid
    rings = [np.array(ring(xb, xf, b, rb, rf, nb, nf, z, n)) for z, xb, xf, b, rb, rf, nb, nf in rows]
    m = len(rings[0])
    faces = [Face(Wire.make_polygon([tuple(p) for p in rings[0][::-1]], close=True)), Face(Wire.make_polygon([tuple(p) for p in rings[-1]], close=True))]
    for lo, hi in zip(rings, rings[1:]):
        for j in range(m):
            k = (j + 1) % m
            a, b_, c, d = tuple(lo[j]), tuple(lo[k]), tuple(hi[k]), tuple(hi[j])
            faces.append(Face(Wire.make_polygon([a, b_, c], close=True)))
            faces.append(Face(Wire.make_polygon([a, c, d], close=True)))
    return Solid(Shell(faces))


def rrect(cx: float, cy: float, a: float, b: float, r: float, m: int = 8) -> list:
    """둥근 사각형의 꼭짓점(위에서 보아 반시계): 가운데 (cx, cy), 반 크기 a(x) · b(y), 모서리 반지름 r, 모서리마다 m 마디. 점 수는 4(m + 1)로 늘 같다(단면끼리 잇기 좋게)."""
    r = max(min(r, a - 1e-3, b - 1e-3), 1e-3)
    pts = []
    for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        for t in np.linspace(0.0, math.pi / 2, m + 1):
            ang = k * math.pi / 2 + t
            pts.append((cx + sx * (a - r) + r * math.cos(ang), cy + sy * (b - r) + r * math.sin(ang)))
    return pts


def hull(rings: list):
    """닫힌 단면 고리들(z가 커지는 순서, 고리마다 점 수가 같고 위에서 보아 반시계 — 점은 (x, y, z))을 이은 다면체 솔리드. skin과 같은 방식이다(평평한 세모 면).

    고리는 평면이기만 하면 기울어도 된다(양 끝 고리가 뚜껑 면이 된다).
    """
    from build123d import Shell, Solid
    rings = [np.asarray(r, float) for r in rings]
    m = len(rings[0])
    faces = [Face(Wire.make_polygon([tuple(p) for p in rings[0][::-1]], close=True)), Face(Wire.make_polygon([tuple(p) for p in rings[-1]], close=True))]
    for lo, hi in zip(rings, rings[1:]):
        for j in range(m):
            k = (j + 1) % m
            a, b_, c, d = tuple(lo[j]), tuple(lo[k]), tuple(hi[k]), tuple(hi[j])
            faces.append(Face(Wire.make_polygon([a, b_, c], close=True)))
            faces.append(Face(Wire.make_polygon([a, c, d], close=True)))
    return Solid(Shell(faces))


def rprism(cx: float, cy: float, z0: float, z1: float, dx: float, dy: float, r: float):
    """둥근 사각 기둥: xy 단면 dx × dy(모서리 반지름 r), 높이 z0~z1."""
    r = max(min(r, min(dx, dy) / 2 - 0.05), 0.3)
    return Pos(cx, cy, z0) * extrude(RectangleRounded(dx, dy, r), amount=z1 - z0)


def soften(solid, r: float, top: bool = True, bottom: bool = True):
    """z로 선 기둥의 윗면 · 밑면 둘레를 반지름 r로 둥글린다."""
    grp = solid.edges().group_by(Axis.Z)
    edges = (list(grp[0]) if bottom else []) + (list(grp[-1]) if top else [])
    return fillet(edges, r)


def rbox(lo, hi, r: float, top: float = 0.0, bottom: float = 0.0):
    """세로(z) 모서리가 둥근 상자. top · bottom > 0이면 윗면 · 밑면 둘레도 그 반지름으로 둥글린다."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    c = (lo + hi) / 2
    s = rprism(c[0], c[1], lo[2], hi[2], hi[0] - lo[0], hi[1] - lo[1], r)
    if top > 0 and bottom > 0 and abs(top - bottom) < 1e-9:
        return soften(s, top)
    if top > 0:
        s = soften(s, top, bottom=False)
    if bottom > 0:
        s = soften(s, bottom, top=False)
    return s


def plate_y(sketch, y0: float, y1: float):
    """옆모습(x–z 평면) 밑그림을 y0~y1 두께의 판으로. 밑그림 좌표 (u, v) = (x, z)."""
    return Plane(origin=(0, max(y0, y1), 0), x_dir=(1, 0, 0), z_dir=(0, -1, 0)) * extrude(sketch, amount=abs(y1 - y0))


def plate_x(sketch, x0: float, x1: float):
    """앞모습(y–z 평면) 밑그림을 x0~x1 두께의 판으로. 밑그림 좌표 (u, v) = (y, z)."""
    return Plane(origin=(min(x0, x1), 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * extrude(sketch, amount=abs(x1 - x0))


def slot(a, b, r: float):
    """두 점 a · b(2D)를 잇는 긴 둥근 밑그림(양 끝 반지름 r)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a
    n = float(np.linalg.norm(d))
    out = Pos(*a) * Circle(r) + Pos(*b) * Circle(r)
    if n > 1e-9:
        ang = math.degrees(math.atan2(d[1], d[0]))
        out = out + Pos(*((a + b) / 2)) * Rot(Z=ang) * RectangleRounded(n, 2 * r, 0.01)
    return out


def poly(pts, r: float = 0.0):
    """꼭짓점을 반지름 r로 둥글린 다각형 밑그림. 점 순서는 반시계로 맞춘다(시계 방향이면 면이 뒤집혀 반대쪽으로 밀려 나온다)."""
    pts = [(float(p[0]), float(p[1])) for p in pts]
    if sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1])) < 0:
        pts = pts[::-1]
    s = Polygon(*pts, align=None)
    return fillet(s.vertices(), r) if r > 0 else s


def capsule(p0, p1, r0: float, r1: float | None = None):
    """z 방향 캡슐(끝 반지름이 다르면 원뿔대): p0(아래) ~ p1(위), 양 끝에 반구."""
    from build123d import Cone
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    r1 = r0 if r1 is None else r1
    h = float(p1[2] - p0[2])
    body = Pos(p0[0], p0[1], p0[2] + h / 2) * (Cylinder(r0, h) if abs(r0 - r1) < 1e-9 else Cone(r0, r1, h))
    return body + Pos(*p0) * Sphere(r0) + Pos(*p1) * Sphere(r1)


def ellipsoid(c, rx: float, ry: float, rz: float):
    """타원체: 가운데 c, 반지름 rx · ry · rz."""
    c = np.asarray(c, float)
    return Pos(*c) * scale(Sphere(1.0), (rx, ry, rz))


def barrel_x(c, r: float, x0: float, x1: float):
    """x축 원통(관절 통): 축 위의 점 c, 반지름 r, x0~x1."""
    return Pos((x0 + x1) / 2, c[1], c[2]) * (Rot(Y=90) * Cylinder(r, abs(x1 - x0)))


def barrel_y(c, r: float, y0: float, y1: float):
    """y축 원통(관절 통): 축 위의 점 c, 반지름 r, y0~y1."""
    return Pos(c[0], (y0 + y1) / 2, c[2]) * (Rot(X=90) * Cylinder(r, abs(y1 - y0)))


def mesh_props(solid, tol: float = 0.02, ang: float = 0.15) -> dict:
    """솔리드의 부피(mm³) · 겉넓이(mm²) · 무게중심(mm) · 무게중심 둘레 관성(mm⁵, 밀도 1)을 삼각망으로 구한다.

    단면을 이어 만든 곡면(몸통 · 아래팔)은 OCCT의 적분 값(solid.volume · center · matrix_of_inertia)이 1~2%씩 어긋난다(몸통 겉 솔리드: 670 대 658 cm³).
    삼각망(허용 오차 0.02 mm)으로 구한 값은 슬라이서가 보는 형상과 같다 — 무게 · 겹침 부피 · 시뮬 모델의 관성은 모두 이 함수로 구한다.
    """
    import copy
    verts, tris = copy.copy(solid).tessellate(tol, ang)
    V = np.array([tuple(v) for v in verts], dtype=float)
    F = np.array(tris, dtype=int).reshape(-1, 3)
    if not len(F):
        return {"volume": 0.0, "area": 0.0, "com": np.zeros(3), "inertia": np.zeros((3, 3))}
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    det = np.einsum("ij,ij->i", a, np.cross(b, c))                      # 원점과 삼각형이 만드는 사면체 부피 × 6
    vol = float(det.sum() / 6.0)
    area = float(np.linalg.norm(np.cross(b - a, c - a), axis=1).sum() / 2.0)
    if abs(vol) < 1e-9:
        return {"volume": 0.0, "area": area, "com": np.zeros(3), "inertia": np.zeros((3, 3))}
    com = (det[:, None] * (a + b + c)).sum(axis=0) / (24.0 * vol)
    s1 = a + b + c                                                       # 사면체의 2차 모멘트(원점 기준 공분산): det/120 × (Σ p pᵀ + s sᵀ)
    cov = (np.einsum("n,ni,nj->ij", det, a, a) + np.einsum("n,ni,nj->ij", det, b, b) + np.einsum("n,ni,nj->ij", det, c, c) + np.einsum("n,ni,nj->ij", det, s1, s1)) / 120.0
    inertia0 = np.trace(cov) * np.eye(3) - cov
    inertia = inertia0 - vol * (float(com @ com) * np.eye(3) - np.outer(com, com))
    sign = 1.0 if vol > 0 else -1.0
    return {"volume": abs(vol), "area": area, "com": com, "inertia": sign * inertia}


def vol(solid) -> float:
    """솔리드의 부피(mm³) — 삼각망으로(mesh_props 참고). 비었으면 0."""
    if solid is None:
        return 0.0
    try:
        if not solid.solids():
            return 0.0
    except Exception:
        return 0.0
    return mesh_props(solid)["volume"]


def tidy(solid, tol: float = 0.5):
    """불 연산이 남긴 부피 0짜리 찌꺼기 솔리드를 버린다(비스듬한 곡면에 구멍을 팔 때 생긴다). 큰 덩어리가 둘 이상이면 그대로 돌려준다."""
    parts = solid.solids()
    if len(parts) <= 1:
        return solid
    big = [q for q in parts if mesh_props(q)["volume"] > tol]
    return big[0] if len(big) == 1 else solid


def bbox(solid, tol: float = 0.02, ang: float = 0.15) -> tuple:
    """솔리드의 겉 상자 (최솟값 xyz, 최댓값 xyz) — 삼각망의 꼭짓점으로 구한다. 굽은 면이 있으면 solid.bounding_box()는 몇 mm 크게 나온다(아래팔: 뒤가 평평한데 3 mm 뒤로)."""
    import copy
    verts, _ = copy.copy(solid).tessellate(tol, ang)
    V = np.array([tuple(v) for v in verts], dtype=float)
    return V.min(axis=0), V.max(axis=0)
