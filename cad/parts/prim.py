"""단계 2 부품을 이루는 기본 형상(상자·원기둥)과 부품 묶음.

좌표는 모두 base_link 영점 자세(mm, x 앞, y 왼쪽, z 위). 부품 = 붙이는 형상(add)의 합 − 빼는 형상(cut).
add 형상은 그대로 충돌 형상(MJCF box·cylinder)이 된다. 구멍·홈을 무시하므로 간섭 검사는 보수적이다.
왼쪽(+y) 부품을 만들고 오른쪽은 xz 평면 거울상으로 만든다(서보 구멍 배치가 좌우 대칭이라 그대로 맞는다).
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from functools import cached_property

from build123d import Box, Cone, Cylinder, Location, Plane, Pos, Rot, mirror

XYZ = ("x", "y", "z")
_AX = {a: i for i, a in enumerate(XYZ)}


def axis_index(a: str) -> int:
    return _AX[a]


def _cross(a, b) -> tuple:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


@dataclass(frozen=True)
class Prim:
    """상자(size = 세 변) 또는 원기둥(size = (반지름, 길이), axis 방향)."""

    kind: str
    center: tuple
    size: tuple
    axis: str = "z"
    u: tuple = ()                 # obox(기울인 상자)만: 길이 방향 단위 벡터(axis와 수직)

    @staticmethod
    def box(a, b) -> "Prim":
        lo = tuple(min(p, q) for p, q in zip(a, b))
        hi = tuple(max(p, q) for p, q in zip(a, b))
        return Prim("box", tuple((p + q) / 2 for p, q in zip(lo, hi)), tuple(q - p for p, q in zip(lo, hi)))

    @staticmethod
    def cyl(center, r, axis, lo, hi) -> "Prim":
        """axis 방향 원기둥. center는 나머지 두 축 좌표를 주는 점, lo·hi는 그 축 위 양 끝."""
        c = list(center)
        k = _AX[axis]
        c[k] = (lo + hi) / 2
        return Prim("cyl", tuple(c), (r, abs(hi - lo)), axis)

    @staticmethod
    def cone(center, axis, z0, r0, z1, r1) -> "Prim":
        """axis 방향 원뿔대(접시머리 자리 따기용, 빼는 형상에만). 축 좌표 z0에서 반지름 r0, z1에서 r1."""
        if z1 < z0:
            z0, r0, z1, r1 = z1, r1, z0, r0
        c = list(center)
        c[_AX[axis]] = (z0 + z1) / 2
        return Prim("cone", tuple(c), (r0, r1, z1 - z0), axis)

    @staticmethod
    def obox(center, u, axis, length, width, depth) -> "Prim":
        """기울인 상자(빼는 형상에만 — 끼움 홈): 가운데 center, 길이 방향 u(axis와 수직인 벡터), 폭은 그 둘에 수직, 깊이는 axis 방향."""
        n = sum(v * v for v in u) ** 0.5
        return Prim("obox", tuple(float(v) for v in center), (float(length), float(width), float(depth)), axis,
                    tuple(float(v) / n for v in u))

    def bounds(self):
        if self.kind == "obox":
            ln, w, d = self.size
            k = _AX[self.axis]
            wv = _cross(tuple(1.0 if i == k else 0.0 for i in range(len(XYZ))), self.u)
            h = [abs(self.u[i]) * ln / 2 + abs(wv[i]) * w / 2 for i in range(len(XYZ))]
            h[k] = d / 2
            return (tuple(c - x for c, x in zip(self.center, h)), tuple(c + x for c, x in zip(self.center, h)))
        if self.kind == "box":
            h = [s / 2 for s in self.size]
        else:
            r, ln = (max(self.size[0], self.size[1]), self.size[2]) if self.kind == "cone" else self.size
            h = [r, r, r]
            h[_AX[self.axis]] = ln / 2
        return (tuple(c - d for c, d in zip(self.center, h)), tuple(c + d for c, d in zip(self.center, h)))

    def mirror_y(self) -> "Prim":
        x, y, z = self.center
        size = self.size
        if self.kind == "obox":
            return replace(self, center=(x, -y, z), u=(self.u[0], -self.u[1], self.u[2]))
        if self.kind == "cone" and self.axis == "y":
            size = (size[1], size[0], size[2])
        return replace(self, center=(x, -y, z), size=size)

    def grow(self, d: float) -> "Prim":
        """모든 방향으로 d만큼 키운다(음수면 줄인다)."""
        if self.kind == "box":
            return replace(self, size=tuple(max(s + 2 * d, 0.0) for s in self.size))
        r, ln = self.size
        return replace(self, size=(max(r + d, 0.0), max(ln + 2 * d, 0.0)))

    def volume(self) -> float:
        if self.kind in ("box", "obox"):
            a, b, c = self.size
            return a * b * c
        import math
        r, ln = self.size
        return math.pi * r * r * ln

    def solid(self):
        # 원기둥·원뿔의 국소 +z를 축의 + 방향으로 돌리는 회전(원뿔은 아래쪽 반지름이 축 좌표가 작은 쪽)
        rot = {"x": Rot(0, 90, 0), "y": Rot(-90, 0, 0), "z": Rot(0, 0, 0)}[self.axis]
        if self.kind == "box":
            return Pos(*self.center) * Box(*self.size)
        if self.kind == "obox":
            w = tuple(1.0 if i == _AX[self.axis] else 0.0 for i in range(len(XYZ)))
            return Location(Plane(origin=self.center, x_dir=self.u, z_dir=w)) * Box(*self.size)
        if self.kind == "cone":
            r0, r1, ln = self.size
            return Pos(*self.center) * rot * Cone(r0, r1, ln)
        r, ln = self.size
        return Pos(*self.center) * rot * Cylinder(r, ln)


def carve(prims: list, hole: "Prim") -> list:
    """붙이는 상자들에서 상자 hole을 덜어 낸다(국소 홈·턱 — 단계 3.4). 겹치는 상자는 hole 바깥 조각 상자(최대 6개)로 바꾸므로
    STL과 MJCF 충돌 형상에 같이 들어간다. 원기둥이 hole과 겹치면 안 된다(상자로만 판다)."""
    hlo, hhi = hole.bounds()
    out = []
    for p in prims:
        lo, hi = p.bounds()
        if any(hi[k] <= hlo[k] or lo[k] >= hhi[k] for k in range(len(XYZ))):
            out.append(p)
            continue
        if p.kind != "box":
            raise ValueError(f"carve: {p.kind}가 홈과 겹침 {lo}~{hi}")
        a, b = list(lo), list(hi)
        for k in range(len(XYZ)):                      # 축마다 홈 바깥 두 조각을 떼어 내고 남은 가운데로 다음 축
            if a[k] < hlo[k]:
                q = list(b)
                q[k] = hlo[k]
                out.append(Prim.box(tuple(a), tuple(q)))
                a[k] = hlo[k]
            if b[k] > hhi[k]:
                q = list(a)
                q[k] = hhi[k]
                out.append(Prim.box(tuple(q), tuple(b)))
                b[k] = hhi[k]
    return out


def union(solids):
    out = None
    for s in solids:
        out = s if out is None else out + s
    return out


@dataclass
class Part:
    """부품 하나. kind는 색·채움·질량 분류(bracket, shell, head, hand, foot, servo, horn, phone, battery, pcb, magnet)."""

    name: str
    link: str
    add: list
    cut: list = field(default_factory=list)
    kind: str = "bracket"
    printed: bool = True
    print_up: str = "+z"          # 출력할 때 베드에서 위를 보는 로봇 방향(STL을 이 방향으로 돌려 내보낸다)
    collide: bool = True
    mass: float | None = None     # 출력하지 않는 부품의 질량(g)
    solid_fn: object = None       # 정밀 형상 함수(없으면 add − cut)
    note: str = ""
    support_under: float = 0.0    # 출력 방향에서 베드 위 이 높이(mm) 아래에서 시작하는 오버행 면은 폭과 상관없이 서포트로 센다 — 베드에서 비스듬히 떠오르는 면은
                                  #   한쪽만 붙어 있어 다리 놓기가 안 된다(굴림 발판의 굽은 아랫면). 0이면 폭(다리 놓기 한도)으로만 가른다

    @cached_property
    def solid(self):
        if self.solid_fn is not None:
            return self.solid_fn()
        s = union(p.solid() for p in self.add)
        for c in self.cut:
            s = s - c.solid()
        return s

    def mirror(self, name: str, link: str) -> "Part":
        """xz 평면 거울상(오른쪽 부품). 형상은 왼쪽 형상을 뒤집어 만든다."""
        src = self
        return Part(name=name, link=link, add=[p.mirror_y() for p in self.add], cut=[p.mirror_y() for p in self.cut],
                    kind=self.kind, printed=self.printed, print_up=_mirror_dir(self.print_up), collide=self.collide,
                    mass=self.mass, solid_fn=lambda: mirror(src.solid, about=Plane.XZ), note=self.note, support_under=self.support_under)


def _mirror_dir(d: str) -> str:
    if d[1] == "y":
        return ("-" if d[0] == "+" else "+") + "y"
    return d
