"""v2 다리 출력물의 강도 · 휨 첫 점검 — 단면으로 하는 어림(유한 요소 해석도 시험도 아니다).

    python -m sim.v2.loads             # 먼저: 시뮬에서 하중(out/v2/strength/loads/, CPU만, 약 1분)
    python -m cad.v2.strength          # (20초) 단면 · 응력 · 나사 · 휨 → hardware/cad/v2/strength.json, 그림과 보고서 글 → out/v2/strength/

방법:
1. 하중: `sim.v2.loads`가 시뮬(보드에 올릴 정책 + 서보 모델)에서 다리 링크마다 관절의 힘 · 모멘트와 링크에 닿은 접촉을 적는다(서기 · 걷기 · 밀림 · 토크 끔 넘어짐).
   서보 스톨은 손으로 만든 하중이다: 관절 하나가 가장 큰 토크(제조사 1.47 N·m — 더 큰 쪽을 한계로)로 막힌 링크를 미는 것.
2. 단면: 부품마다 하중이 지나는 길을 따라 축에 나란한 평면으로 실제 CAD 솔리드의 삼각망을 자른다(trimesh). 단면의 넓이 · 2차 모멘트는 잘린 다각형에서
   바로 구한다. 출력 설정(외벽 3줄 · 채움 15%)을 넣으려고 겉에서 SKIN mm 안쪽은 채움 비만큼만 센다(얇은 판은 통째로 찬다).
3. 응력: 그 단면을 지나는 하중(바깥쪽 관절의 힘 · 모멘트 + 단면 바깥쪽의 접촉)으로 누름 · 굽힘(σ = N/A + 굽힘 — 축이 기운 단면 식), 전단(1.5 V/A), 비틂.
   σ_eq = √(σ² + 3τ²)를 출력 방향에 맞춘 강도와 견준다(단면의 법선이 층을 가로지를수록 층 사이 강도에 가깝게).
4. 나사: 혼 나사(판이 나사를 누르는 넓이 · 가장자리까지 찢김 · 머리가 판을 뚫고 빠짐 · 혼의 나사산이 뽑힘)와 서보 몸체 나사(같은 것 + 서보 몸체의 나사산).
5. 휨: 단면의 굽힘 · 비틂 단단함을 길이로 적분해 부품마다 도는 각 → 엉덩이부터 발까지 더해 발의 각 오차(°)로.

부품이 놓이는 방향(층 방향)은 `cad.v2.slice.ORIENT`에서 온다. 형상은 고치지 않는다 — 결과와 고칠 거리의 제안만 낸다.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

from cad.v2 import hd1910 as sv
from cad.v2 import leg, style
from cad.v2.params import ROOT, load

OUT = ROOT / "out" / "v2" / "strength"
DOC = ROOT / "docs" / "reports" / "v2_strength.md"          # 저장소에 넣는 보고서(생성물 — 손으로 고치지 않는다)
DOC_FIG = ROOT / "docs" / "reports" / "v2_strength" / "sections.png"
JSON = Path(__file__).resolve().parent / "strength.json"
PARTS = ("hip_yoke", "hip_block", "femur", "tibia", "ankle_block", "foot")
LINK = {"hip_yoke": 0, "hip_block": 1, "femur": 2, "tibia": 3, "ankle_block": 4, "foot": 5}     # sim.v2.loads.LINKS의 자리
NAME_KO = {"hip_yoke": "고관절 요크", "hip_block": "고관절 덩어리", "femur": "허벅지", "tibia": "정강이", "ankle_block": "발목 덩어리", "foot": "발"}
EPS = 0.013              # 자르는 평면을 면과 겹치지 않게 조금 옮긴다(mm)

# ---- 재료(출력한 PLA) — 값은 흩어진다(프린터 · 온도 · 필라멘트). 공개된 시험 값의 낮은 쪽보다 더 낮게 잡았다
MAT = {
    "S_inlayer_mpa": 30.0,      # 층 안(벽 줄을 따라) 인장 강도 — 출력 PLA 시험 값은 흔히 40~60 MPa
    "S_interlayer_mpa": 12.0,   # 층 사이(층을 떼는 쪽) 인장 강도 — 흔히 15~35 MPa(층이 잘 붙지 않으면 더 낮다)
    "S_compress_mpa": 45.0,     # 누름 강도(층 방향과 상관없이 — 누르면 층이 떨어지지 않는다). 출력 PLA의 압축 항복은 흔히 60~90 MPa
    "bearing_mpa": 40.0,        # 나사가 구멍 벽을 누르는 힘(짧은 시간) — PLA 압축 항복 60 MPa 안팎의 낮은 쪽
    "E_mpa": [1800.0, 2500.0, 3000.0],   # 탄성 계수(낮음 · 기준 · 높음) — 기준은 v1 params stop_check.pla_e_mpa
    "poisson": 0.35,            # v1 params stop_check.pla_poisson
    "skin_mm": 1.25,            # 겉에서 꽉 차는 깊이 — cad.v2.robot.SKIN(외벽 3줄)
    "infill": 0.15,             # 그 안쪽 채움 비(슬라이서 15 %)
    "servo_thread_tau_mpa": [20.0, 40.0],   # 서보(혼 · 몸체) 플라스틱의 나사산 전단 강도 — 수지를 모른다(어림, 낮음 · 높음)
    "thread_factor": 0.5,       # 셀프태핑 나사산이 실제로 무는 비(어림)
    "note": "출력 PLA의 시험 값(층 안 40~60, 층 사이 15~35 MPa)의 낮은 끝보다 더 낮게 잡은 보수적인 값. v1(단계 3.4 · 3.7)은 허용 응력 20 · 10 MPa(이미 여유를 넣은 값)과 E 2.5 GPa를 썼다.",
}
STALL = {"vendor": 1.47, "bench": 0.91}     # 서보 스톨 토크(N·m, 7.4 V) — 제조사 표 · 공개 벤치 맞춤(docs/reports/v2_plan.md)
STALL_LEVER_M = 0.062                       # 막힌 링크가 받는 힘의 팔(링크 길이) — 스톨 하중에 더하는 전단 T/L
NEED = {"walk": 2.0, "push": 2.0, "stall": 1.0, "fall": 1.0}
GROUP_KO = {"walk": "서기·걷기", "push": "밀림 0.5 m/s", "stall": "서보 스톨", "fall": "토크 끔 넘어짐"}
SERVO_KP = 1.03            # 서보 위치 제어 세기(N·m/rad) — policy.json plant의 다리 kp


# ======================================================================== 단면
def mesh_of(solid):
    import trimesh
    V, F = solid.tessellate(0.02, 0.15)
    return trimesh.Trimesh(np.array([tuple(v) for v in V], float), np.array(F, int).reshape(-1, 3), process=True)


def basis(axis: int, sign: int):
    """단면 평면의 바탕: (n, e_u, e_v) — e_u × e_v = n, n = sign · (축 방향)."""
    e = np.eye(3)
    n = sign * e[axis]
    u, v = e[(axis + 1) % 3], e[(axis + 2) % 3]
    return (n, u, v) if sign > 0 else (n, v, u)


def section(mesh, axis: int, sign: int, c: float, clip=None) -> list:
    """section_at을 부르고, 비면(삼각망이 그 평면에서 닫히지 않을 때 — 발의 삼각망은 물샐틈없지 않다) 0.1 mm씩 옮겨 다시 자른다."""
    for dc in (0.0, 0.1, -0.1, 0.2, -0.2):
        out = section_at(mesh, axis, sign, c + dc, clip)
        if out:
            return out
    return []


def section_at(mesh, axis: int, sign: int, c: float, clip=None) -> list:
    """축 axis에 수직인 평면(좌표 c)으로 자른 단면 — shapely 다각형들(평면 좌표 (u, v) = ((p − o)·e_u, (p − o)·e_v), o = 축 위 c인 원점).

    삼각망의 자른 선분을 모아 면으로 나누고, 면마다 한 점에서 반직선이 선분을 몇 번 건너는지(홀짝)로 재료인지 구멍인지 가른다 — 고리끼리의 짝을 몰라도 된다.
    clip = (lo, hi)(로봇 좌표 상자)면 그 안만 남긴다.
    """
    import shapely
    from shapely.geometry import MultiLineString, box
    from shapely.ops import polygonize, unary_union
    from trimesh.intersections import mesh_plane
    n, eu, ev = basis(axis, sign)
    o = np.zeros(3)
    o[axis] = c
    seg = mesh_plane(mesh, np.eye(3)[axis], o)
    if not len(seg):
        return []
    S = np.stack([seg @ eu, seg @ ev], axis=-1)                 # (k, 2, 2)
    lines = shapely.set_precision(MultiLineString([s.tolist() for s in S]), 1e-4)
    faces = list(polygonize(unary_union(lines)))
    x1, y1, x2, y2 = S[:, 0, 0], S[:, 0, 1], S[:, 1, 0], S[:, 1, 1]
    keep = []
    for f in faces:
        if f.area < 1e-4:
            continue
        p = f.representative_point()
        px, py = p.x, p.y
        cross = (y1 > py) != (y2 > py)
        with np.errstate(divide="ignore", invalid="ignore"):
            xi = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
        if int(np.count_nonzero(cross & (px < xi))) % 2 == 1:
            keep.append(f)
    if not keep:
        return []
    mat = unary_union(keep)
    if clip is not None:
        lo, hi = (np.asarray(x, float) for x in clip)
        mat = mat & box(min(lo @ eu, hi @ eu), min(lo @ ev, hi @ ev), max(lo @ eu, hi @ eu), max(lo @ ev, hi @ ev))
    polys = [g for g in getattr(mat, "geoms", [mat]) if g.geom_type == "Polygon" and g.area > 0.05]
    return polys


def _ring(xy) -> np.ndarray:
    """닫힌 고리 하나의 [A, ∫u, ∫v, ∫u², ∫v², ∫uv] (반시계면 +)."""
    p = np.asarray(xy, float)
    x0, y0, x1, y1 = p[:-1, 0], p[:-1, 1], p[1:, 0], p[1:, 1]
    cr = x0 * y1 - x1 * y0
    return np.array([cr.sum() / 2, ((x0 + x1) * cr).sum() / 6, ((y0 + y1) * cr).sum() / 6, ((x0 * x0 + x0 * x1 + x1 * x1) * cr).sum() / 12,
                     ((y0 * y0 + y0 * y1 + y1 * y1) * cr).sum() / 12, ((x0 * y1 + 2 * x0 * y0 + 2 * x1 * y1 + x1 * y0) * cr).sum() / 24])


def moments(poly) -> np.ndarray:
    """다각형(구멍 포함)의 [A, ∫u, ∫v, ∫u², ∫v², ∫uv] — 원점 기준."""
    from shapely.geometry.polygon import orient
    if poly.is_empty:
        return np.zeros(6)
    out = np.zeros(6)
    for g in getattr(poly, "geoms", [poly]):
        g = orient(g, 1.0)
        out += _ring(g.exterior.coords)
        for h in g.interiors:
            out += _ring(h.coords)
    return out


def props(polys: list, skin: float | None = None, infill: float | None = None) -> dict:
    """단면 성질(mm, mm², mm⁴). 'eff' = 출력 설정을 넣은 값(겉 skin mm는 꽉, 안쪽은 infill만큼). 휨 · 응력은 eff로, 비틂 상수는 꽉 찬 모양으로(얇은 판은 같다)."""
    skin = MAT["skin_mm"] if skin is None else skin
    infill = MAT["infill"] if infill is None else infill
    full = sum((moments(p) for p in polys), np.zeros(6))
    eff = full.copy()
    for p in polys:
        inner = p.buffer(-skin)
        eff -= (1.0 - infill) * moments(inner)
    A = eff[0]
    cu, cv = eff[1] / A, eff[2] / A
    Iuu = eff[4] - A * cv * cv          # u축에 대한(∫v²)
    Ivv = eff[3] - A * cu * cu          # v축에 대한(∫u²)
    Iuv = eff[5] - A * cu * cv
    pieces = []
    for p in polys:
        m = moments(p)
        a = m[0]
        pu, pv = m[1] / a, m[2] / a
        ip = (m[3] - a * pu * pu) + (m[4] - a * pv * pv)
        t = 2.0 * a / p.length
        J = min(a ** 4 / (40.0 * ip), a * t * t / 3.0)            # 비틂 상수(St-Venant): 꽉 찬 단면의 근사와 얇은 판의 식 가운데 작은 값(보수적)
        pieces.append({"A": a, "t": t, "J": J})
    pts = []
    for p in polys:
        hull = p.convex_hull
        pts += list(getattr(hull, "exterior", hull).coords)
    pts = np.array(pts, float) - [cu, cv]
    return {"A_full": full[0], "A": A, "c": (cu, cv), "Iuu": Iuu, "Ivv": Ivv, "Iuv": Iuv, "J": sum(q["J"] for q in pieces),
            "tau_arm": max(q["t"] for q in pieces), "pts": pts, "n_pieces": len(pieces), "t_min": min(q["t"] for q in pieces), **halves(polys, cu, cv, Iuu, Ivv)}


def halves(polys, cu, cv, Iuu, Ivv) -> dict:
    """비틂의 골조 작용: 단면을 도심을 지나는 선으로 반씩 나눈다(재료가 더 멀리 퍼진 방향으로). 끝이 서보에 굳게 잡히면 비틂의 일부를
    두 반쪽이 반대로 미는 짝힘(제 평면 안의 굽힘)으로 받는다 — 귀 둘 · 옆판 둘 · ㄷ자 단면이 그렇다. 돌려주는 값: frame = Σ I⊥ d²(mm⁶), 반쪽마다 (d, I⊥, 가장 먼 거리, 넓이)."""
    from shapely.geometry import box
    from shapely.ops import unary_union
    mat = unary_union(polys)
    big = 1e4
    split_u = Ivv >= Iuu                                           # ∫u²가 크면 u 방향으로 퍼졌다 → u = cu 선으로 나눈다
    sides = ((box(-big, -big, cu, big), box(cu, -big, big, big)) if split_u else (box(-big, -big, big, cv), box(-big, cv, big, big)))
    out = []
    for bx in sides:
        h = mat & bx
        if h.is_empty or h.area < 1e-3:
            return {"frame": 0.0, "halves": []}
        m = sum((moments(g) for g in getattr(h, "geoms", [h]) if g.geom_type == "Polygon"), np.zeros(6))
        a = m[0]
        hu, hv = m[1] / a, m[2] / a
        if split_u:                                                # 짝힘은 v 방향 → 반쪽은 ∫(v − hv)²로 굽는다
            I_perp, d = m[4] - a * hv * hv, abs(hu - cu)
            far = max(abs(y - hv) for g in getattr(h, "geoms", [h]) if g.geom_type == "Polygon" for _, y in g.exterior.coords)
        else:
            I_perp, d = m[3] - a * hu * hu, abs(hv - cv)
            far = max(abs(x - hu) for g in getattr(h, "geoms", [h]) if g.geom_type == "Polygon" for x, _ in g.exterior.coords)
        out.append({"d": d, "I": I_perp, "far": far, "A": a})
    return {"frame": sum(q["I"] * q["d"] ** 2 for q in out), "halves": out}


FRAME_C = {"strength": 12.0, "lo": 12.0, "hi": 3.0}     # 골조 작용의 끝 조건: 12 = 두 끝이 굳게 잡힘, 3 = 한 끝만(휨의 높은 쪽 어림)


def torsion_split(Pp: dict, L: float, c: float, nu: float | None = None) -> float:
    """비틂 T 가운데 St-Venant(단면이 그대로 비틀림)가 받는 몫 — 나머지는 골조 작용. L = 그 부품에서 하중 길의 길이(mm), c = 끝 조건."""
    nu = MAT["poisson"] if nu is None else nu
    k_sv = Pp["J"] / (2 * (1 + nu))                                # G J / E
    k_fr = c * Pp["frame"] / max(L, 1.0) ** 2                     # c E Σ I⊥ d² / L² / E
    return k_sv / (k_sv + k_fr) if (k_sv + k_fr) > 0 else 1.0


# ======================================================================== 부품 · 단면 자리
def up_vectors() -> dict:
    """부품 좌표에서 본 출력 위 방향(층의 법선) — slice.ORIENT의 돌림에서."""
    from build123d import Pos
    from cad.v2.slice import ORIENT
    return {n: np.array([(ORIENT[n][0] * Pos(*e)).position.Z for e in np.eye(3)]) for n in PARTS}


HOLE_NOTE = " · 혼 나사 줄을 지난다(아직 넘어가지 않은 나사 몫만 — screw_fraction)"


def stations(P) -> list:
    """부품마다 하중 길을 따라 자를 자리: dict(part, label, axis, sign, c, clip, s(길 위의 자리 mm), flex(휨에 넣나), src(하중을 어디서), walls_only, note).

    sign = 단면의 바깥쪽 방향. 단면을 지나는 하중 = src가 고른 관절 하중(전부, 또는 혼 둘로 나눈 한쪽) + 그 링크의 접촉 가운데 바깥쪽에 있는 것.
    walls_only = 서보 자리를 지나는 단면 — 서보 몸체도 하중을 나누는데 벽만 센다. 참고로만 적고 판정 순위에서는 뺀다.
    """
    g = leg.geom(P)
    L, F = P.leg, P.foot
    C, K, A = g.C, g.K, g.A
    big = 200.0
    out = []

    def add(part, label, axis, sign, c, clip=None, s=0.0, flex=True, note="", src=None, walls_only=False, ds=2.5, seg=None, hole=None):
        out.append({"part": part, "label": label, "axis": axis, "sign": sign, "c": float(c) + EPS, "clip": clip, "s": float(s), "flex": flex, "note": note,
                    "src": src or {"w": "out"}, "walls_only": walls_only, "ds": ds, "seg": seg, "hole": hole})

    # 요크: 귀 둘(수평 단면, 아래가 바깥쪽 — 롤 관절의 하중 전부) — 축 높이(가운데 구멍 · 옆 나사 구멍)부터 판 밑까지(옆벽이 있는 높이에서는 옆벽도 단면에 든다)
    zt = float(g.yaw[2])
    clip_ear = ((-big, C[1] - big, -big), (big, C[1] + big, zt - P.leg.yoke_plate - 0.2))
    for z in np.arange(C[2], zt - L.yoke_plate - 0.5, 2.0):
        add("hip_yoke", f"귀 z{z - C[2]:+.0f}", 2, -1, z, clip_ear, s=z - C[2], ds=2.0, hole=("hip_roll", "distal") if abs(z - C[2]) < 7.2 else None, note="귀 둘(앞 · 뒤)을 한 단면으로" + (HOLE_NOTE if abs(z - C[2]) < 7.2 else ""))
    # 요크 판(x에 수직): 요 혼의 앞뒤. 롤 서보를 두 혼 사이의 굳은 막대로 보고 롤 관절의 하중을 두 혼으로 나눈다 — 뒤(구동 혼)쪽 판은 뒤 귀의 몫, 앞쪽 판은 앞 귀의 몫
    xd = C[0] + g.off_d
    for x in np.arange(xd + 2.0, g.yaw[0] + 4.0, 3.0):
        back = x < g.yaw[0]
        clamp = abs(x - g.yaw[0]) < P.servo.horn_d / 2 - 1.0                 # 요 혼(지름 16)에 나사로 눌린 곳 — 혼이 받쳐 판만의 단면이 아니다(참고). 휨도 그 밖만
        add("hip_yoke", f"판 x{x:+.0f}", 0, -1 if back else 1, x, ((-big, -big, C[2] + L.yoke_wall[1] - 0.5), (big, big, big)), s=30.0 + (x - xd), flex=not clamp, ds=3.0,
            seg=("yoke_back" if back else "yoke_front"), walls_only=clamp,
            src={"w": "out", "horn": ("hip_roll", "drive" if back else "idler")},
            note=f"판 — {'뒤' if back else '앞'} 귀가 가져오는 몫(롤 서보 = 두 혼 사이의 굳은 막대)" + (" · 요 혼에 눌린 곳(참고)" if clamp else ""))
    # 고관절 · 발목 덩어리: 두 서보 사이의 다리(x에 수직). 고관절은 피치 서보 쪽(+x)이, 발목은 롤 서보 쪽(−x)이 바깥쪽
    for part, P0, sgn in (("hip_block", C, 1), ("ankle_block", A, -1)):
        x_roll = P0[0] + g.off_r + g.t / 2 + P.print.clearance           # 롤 서보 자리의 앞 끝
        x_pitch = P0[0] - g.w / 2 - P.print.clearance                     # 피치 서보 자리의 뒤 끝
        for x in (x_roll - 6.0, x_roll - 2.0, *np.linspace(x_roll + 0.6, x_pitch - 0.6, 4), x_pitch + 2.5, x_pitch + 6.0):
            inside = not (x_roll <= x <= x_pitch)
            where = "롤 서보 자리 벽" if x < x_roll else ("피치 서보 자리 벽" if x > x_pitch else "두 서보 사이의 다리")
            add(part, f"{where} x{x - P0[0]:+.0f}", 0, sgn, x, None, s=x - P0[0], flex=not inside, walls_only=inside, ds=(x_pitch - x_roll) / 4,
                note=where + (" — 서보 몸체도 하중을 나누는데 벽만 센다(참고)" if inside else ""))
    # 허벅지: 수평 단면(아래가 바깥쪽) — 고관절 혼의 아래 나사에서 무릎 혼의 위 나사까지
    r6 = P.servo.horn_bolt_circle / 2
    for z in np.arange(C[2] - r6, K[2] + r6 - 0.1, -2.5):
        near = "hip_pitch" if abs(z - C[2]) < 7.2 else ("knee" if abs(z - K[2]) < 7.2 else None)
        add("femur", f"z{z - C[2]:+.0f}", 2, -1, z, None, s=C[2] - z, hole=(near, "proximal" if near == "hip_pitch" else "distal") if near else None,
            note=("옆판 둘" if z > C[2] - L.panel[2] else "옆판 둘 + 앞 덮개") + (HOLE_NOTE if min(abs(z - C[2]), abs(z - K[2])) < 7.2 else ""))
    # 정강이: 수평 단면 — 무릎 서보를 감싼 껍데기(참고) · 그 밑부터 발목 혼의 위 나사까지
    z_floor = K[2] - g.far - L.wall
    for z in np.arange(K[2] - L.block_top - 1.0, A[2] + r6 - 0.1, -2.5):
        inside = z > z_floor
        add("tibia", f"z{z - K[2]:+.0f}", 2, -1, z, None, s=K[2] - z, flex=not inside, walls_only=inside, hole=("ankle_pitch", "distal") if abs(z - A[2]) < 7.2 else None,
            note="무릎 서보 자리 벽 — 서보 몸체도 나누는데 벽만 센다(참고)" if inside else "옆판 둘 + 앞 가리개" + (HOLE_NOTE if abs(z - A[2]) < 7.2 else ""))
    # 발: 귀 둘(수평 단면, 아래가 바깥쪽 — 접촉 전부) + 발판(x에 수직)
    zs = g.sole
    base = zs + F.plate
    clip_ears = ((A[0] + g.off_d - L.ear_t - 1.0, -big, -big), (A[0] + g.off_i + L.ear_t + 1.0, big, big))
    for z in np.arange(A[2], base + 0.5, -2.5):
        add("foot", f"귀 z{z - A[2]:+.0f}", 2, -1, z, clip_ears, s=A[2] - z, src={"w": "none"}, hole=("ankle_roll", "proximal") if abs(z - A[2]) < 7.2 else None,
            note="귀 둘(앞 · 뒤)을 한 단면으로" + (HOLE_NOTE if abs(z - A[2]) < 7.2 else ""))
    x_front = A[0] + g.off_i + L.ear_t
    x_back = A[0] + g.off_d - L.ear_t
    clip_sole = ((-big, -big, zs - 1.0), (big, big, base + F.cap[1] + 1.0))
    for x in np.arange(x_front + 3.0, A[0] - F.heel + F.len - 8.0, 5.0):
        add("foot", f"발판 x{x - A[0]:+.0f}", 0, 1, x, clip_sole, s=x - A[0], flex=False, src={"w": "none"}, note="발판(+ 발등 덮개) — 그 앞의 접촉")
    for x in (x_back - 1.5, x_back - 4.0):
        add("foot", f"발판 x{x - A[0]:+.0f}", 0, -1, x, clip_sole, s=x - A[0], flex=False, src={"w": "none"}, note="발판 — 그 뒤(뒤꿈치)의 접촉")
    for x in np.linspace(x_back + 3.0, A[0] + g.off_i - 3.0, 4):
        add("foot", f"발판 x{x - A[0]:+.0f}", 0, 1, x, clip_sole, s=x - A[0], flex=False, src={"w": "in", "horn": ("ankle_roll", "idler")},
            note="두 귀 사이의 발판 — 그 앞의 접촉 + 앞 귀가 가져오는 몫")
    return out


def interfaces(P) -> list:
    """나사 자리: 부품마다 혼(판 두께 · 나사 자리 · 구동 혼인가)과 서보 몸체 나사.

    joint = 하중을 주는 관절, w = 'in'(그 관절의 링크가 받는 것)이나 'out'(바깥쪽 관절에서 오는 것), link = 그 기록의 링크 자리.
    """
    from cad.v2 import torso
    S, Fs, L = P.servo, P.fastener, P.leg
    fr = leg.servo_frames(P)
    g = leg.geom(P)
    yaw_fr = torso.servo_frames(P)["l_hip_yaw"]
    horn_pts = lambda f, face, phase=0.0: [sv.to_world(f, p) for p in sv._horn_pts(S, Fs, face, phase)]
    mount_pts = lambda f, face: [sv.to_world(f, p) for p in sv.mount_points(S, face) if p[1] < 0]
    ax = lambda f: np.array(sv.vec(f.z_dir))
    out = []

    def horn(part, joint, w, link, f, t, drive_face, single=False, phase=0.0, n_face=(1, -1)):
        faces = n_face if not single else (n_face[0],)
        for face in faces:
            out.append({"part": part, "kind": "horn", "joint": joint, "w": w, "link": link, "axis": ax(f), "center": sv.to_world(f, (0, 0, face * (g.t / 2 + S.horn_t))),
                        "pts": horn_pts(f, face, phase), "faces": [face] * len(horn_pts(f, face, phase)), "t": min(t, Fs.grip), "wall": t, "horn_r": S.horn_d / 2, "drive": face == drive_face or single, "single": single,
                        "label": f"{joint} 혼({'구동' if face == drive_face or single else '따라 도는'} 쪽)"})

    horn("hip_yoke", "hip_yaw", "in", 0, yaw_fr, L.yoke_plate, 1, single=True, phase=leg.YAW_HORN_ANGLES)
    horn("hip_yoke", "hip_roll", "in", 1, fr["hip_roll"], L.ear_t, 1)
    horn("femur", "hip_pitch", "in", 2, fr["hip_pitch"], L.arm_t, 1)
    horn("femur", "knee", "out", 2, fr["knee"], L.arm_t, 1)
    horn("tibia", "ankle_pitch", "out", 3, fr["ankle_pitch"], L.shin_t, 1)
    horn("foot", "ankle_roll", "in", 5, fr["ankle_roll"], L.ear_t, 1)
    thick = g.H + L.arm_t - g.t / 2
    for part, joint, w, link, name, faces, wall in (("hip_block", "hip_roll", "in", 1, "hip_roll", (1,), L.wall), ("hip_block", "hip_pitch", "out", 1, "hip_pitch", (1, -1), L.wall),
                                                    ("tibia", "knee", "in", 3, "knee", (1, -1), thick),
                                                    ("ankle_block", "ankle_pitch", "in", 4, "ankle_pitch", (1, -1), L.wall), ("ankle_block", "ankle_roll", "out", 4, "ankle_roll", (1,), L.wall)):
        f = fr[name]
        pts = [p for face in faces for p in mount_pts(f, face)]
        fc = [face for face in faces for _ in mount_pts(f, face)]
        out.append({"part": part, "kind": "body", "joint": joint, "w": w, "link": link, "axis": ax(f), "center": np.array(sv.vec(f.origin)), "pts": pts, "faces": fc,
                    "t": min(wall, Fs.grip), "wall": wall, "drive": True, "single": True, "label": f"{name} 서보 몸체 나사 {len(pts)}개"})
    return out


# ======================================================================== 하중 → 단면
def load_runs() -> dict:
    """out/v2/strength/loads/*.npz → {경우: [(꼬리, 배열)]}."""
    from sim.v2 import loads
    runs = {}
    for case, C in loads.CASES.items():
        for tail, over in C["runs"]:
            p = loads.OUT / f"{case}_{tail}.npz"
            if not p.exists():
                raise SystemExit(f"하중 파일이 없다: {p} — 먼저 python -m sim.v2.loads")
            runs.setdefault(case, []).append((tail, loads.load_npz(p)))
    return runs


def group_of(case: str) -> str:
    return {"stand": "walk", "walk020": "walk", "walk035": "walk", "push050": "push", "fall": "fall"}[case]


def key_of(case: str, tail: str, A: dict | None = None) -> str:
    """결과를 모으는 열쇠: walk · push(학습한 접촉 20 ms) · walk_stiff · push_stiff(단단한 접촉 5 ms) · fall_tc2 · fall_tc5 · fall_tc20.
    버티다 못 버티고 넘어진 밀림(A의 meta.fell)은 넘어짐으로 센다 — 학습한 접촉이면 fall_tc20, 단단한 바닥이면 fall_tc5(스스로 정한 것 205)."""
    if case == "fall":
        return f"fall_tc{tail.split('_tc')[1]}"
    stiff = "stiff" in tail
    if A is not None and group_of(case) == "push" and A["meta"].get("fell"):
        return "fall_tc5" if stiff else "fall_tc20"
    return group_of(case) + ("_stiff" if stiff else "")


def smooth(W: np.ndarray, A: dict, case: str, tail: str) -> np.ndarray:
    """두 다리를 이어 붙인 (2T, k) 시간 열을 다리마다 sim.v2.loads.SMOOTH_S 이동 평균으로(단단한 접촉의 걷기 · 밀림만 — 넘어짐은 그대로)."""
    from sim.v2 import loads
    T = len(W) // 2
    return np.concatenate([loads.smoothed(W[:T], A, case, tail), loads.smoothed(W[T:], A, case, tail)], axis=0)


def _merge(sf: dict) -> dict:
    """묶음의 안전율 = 그 안의 가장 작은 값(walk = walk · walk_stiff, fall = 접촉 셋)."""
    for g in ("walk", "push"):
        vals = [sf[k] for k in (g, g + "_stiff") if k in sf]
        if vals:
            sf[g + "_soft"] = sf.get(g, min(vals))
            sf[g] = min(vals)
    sf["fall"] = min((v for k, v in sf.items() if k.startswith("fall_tc")), default=float("inf"))
    return sf


JOINT_OF_LINK = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")


def horn_points(P) -> dict:
    """관절 → (구동 혼 면의 가운데, 따라 도는 혼 면의 가운데, 축) — 혼 둘로 하중을 나눌 때."""
    S = P.servo
    g = leg.geom(P)
    out = {}
    for j, f in leg.servo_frames(P).items():
        h = g.t / 2 + S.horn_t
        out[j] = (sv.to_world(f, (0, 0, h)), sv.to_world(f, (0, 0, -h)), np.array(sv.vec(f.z_dir)))
    return out


def split_horns(W: np.ndarray, p_ref, p_d, p_i, a) -> tuple:
    """점 p_ref에서의 힘 · 모멘트 W (T, 6)를 축 위의 두 혼(구동 p_d · 따라 도는 p_i)으로 나눈다 — 서보를 두 혼 사이의 굳은 막대로, 따라 도는 혼은 축 토크를 받지 않는다,
    축 방향 힘은 반씩. 돌려주는 값: (구동 혼 몫 — p_d에서, 따라 도는 혼 몫 — p_i에서)."""
    F, M = W[:, :3], W[:, 3:]
    Md = M + np.cross((np.asarray(p_ref) - p_d) / 1000.0, F)
    D = (np.asarray(p_i) - np.asarray(p_d)) / 1000.0
    Tax = Md @ a
    Mperp = Md - np.outer(Tax, a)
    Fi = np.cross(Mperp, D) / (D @ D) + 0.5 * np.outer(F @ a, a)
    Fd = F - Fi
    return np.c_[Fd, np.outer(Tax, a)], np.c_[Fi, np.zeros_like(Fi)]


def station_wrench(st: dict, A: dict, hp: dict | None = None) -> np.ndarray:
    """단면 하나를 지나는 힘 · 모멘트의 시간 열 (2T, 6) — 두 다리를 이어 붙임. 단면의 점에서(로봇 좌표 = 링크 좌표, N · N·m), '바깥쪽이 안쪽에 주는 것'."""
    k = LINK[st["part"]]
    x0 = A["x0"]                                                   # 링크 원점(관절 점)의 자리, mm
    s = np.array(_point(st))
    T = len(A["t"])
    n = np.eye(3)[st["axis"]] * st["sign"]
    src = st["src"]
    out = []
    for i in range(2):
        W = np.zeros((T, 6))
        w, p_ref = None, None
        if src["w"] == "out" and k < 5:
            w, p_ref = A["w_out"][:, i, k], x0[k + 1]              # 바깥쪽 관절 점(= 자식 원점)에서
        elif src["w"] == "in":
            w, p_ref = A["w_in"][:, i, k], x0[k]
        if w is not None:
            if "horn" in src:
                j, which = src["horn"]
                p_d, p_i, a = hp[j]
                wd, wi = split_horns(w, p_ref, p_d, p_i, a)
                w, p_ref = (wd, p_d) if which == "drive" else (wi, p_i)
            F = w[:, :3]
            W[:, :3] = F
            W[:, 3:] = w[:, 3:] + np.cross((np.asarray(p_ref) - s) / 1000.0, F)
        c = A["contacts"]
        if len(c):
            m = (c[:, 1] == i) & (c[:, 2] == k)
            if m.any():
                cc = c[m]
                p = x0[k] + cc[:, 3:6] * 1000.0                       # mm, 로봇 좌표
                side = (p - s) @ n > 0
                cc, p = cc[side], p[side]
                if len(cc):
                    f = cc[:, 6:9]
                    idx = cc[:, 0].astype(int)
                    np.add.at(W, (idx, slice(0, 3)), f)
                    np.add.at(W, (idx, slice(3, 6)), np.cross((p - s) / 1000.0, f))
        out.append(W)
    return np.concatenate(out, axis=0)


def _point(st) -> tuple:
    """단면의 기준점(로봇 좌표): 축 좌표는 c, 나머지는 부품의 하중 길 위(관절 축이 지나는 y = 36, x · z는 그 부품 관절의 자리)."""
    return st["point"]


def stress(Pp: dict, W: np.ndarray, n, eu, ev) -> tuple:
    """단면 성질 Pp와 그 점(단면 원점 o)에서의 힘 · 모멘트 W (T, 6) → (σ 최대 절댓값, τ, σ_eq) 각 (T,), MPa.

    σ = 누름 + 굽힘(축이 기운 단면 식, 단면 둘레의 볼록 껍질 꼭짓점에서) + 골조 작용의 굽힘, τ = 1.5 V/A + St-Venant 비틂 + 골조 작용의 전단. 최댓값끼리 더한다(보수적).
    """
    F, M = W[:, :3], W[:, 3:]
    cu, cv = Pp["c"]
    rc = (cu * eu + cv * ev) / 1000.0                              # 모멘트를 도심으로: M_c = M_o − (c − o) × F
    Mc = M - np.cross(np.broadcast_to(rc, F.shape), F)
    N = F @ n
    V = np.linalg.norm(F - np.outer(N, n), axis=1)
    Tq = np.abs(Mc @ n) * 1000.0                                   # N·mm
    Mu, Mv = Mc @ eu, Mc @ ev
    Iuu, Ivv, Iuv = Pp["Iuu"], Pp["Ivv"], Pp["Iuv"]
    # σ = N/A + a u + b v:  M_u = ∫σ v = a Iuv + b Iuu,  M_v = −∫σ u = −(a Ivv + b Iuv)
    det = Iuv * Iuv - Iuu * Ivv
    a = ((Mu * Iuv) - (-Mv) * Iuu) * 1000.0 / det
    b = (Iuv * (-Mv) - Ivv * Mu) * 1000.0 / det
    pts = Pp["pts"]
    sig = np.abs(N[:, None] / Pp["A"] + a[:, None] * pts[None, :, 0] + b[:, None] * pts[None, :, 1]).max(axis=1)
    share = torsion_split(Pp, Pp["L"], FRAME_C["strength"])
    tau = 1.5 * V / Pp["A"] + share * Tq * Pp["tau_arm"] / Pp["J"]
    if Pp["halves"] and share < 1.0:
        hs = Pp["halves"]
        Fh = (1.0 - share) * Tq / max(sum(h["d"] for h in hs), 1e-6)            # 두 반쪽의 짝힘(N)
        sig = sig + Fh * Pp["L"] / 2.0 * max(h["far"] / h["I"] for h in hs)       # 두 끝이 굳은 반쪽의 끝 굽힘 F L / 2
        tau = tau + 1.5 * Fh / min(h["A"] for h in hs)
    return sig, tau, np.sqrt(sig * sig + 3.0 * tau * tau)


def stress_tc(Pp: dict, W: np.ndarray, n, eu, ev) -> tuple:
    """stress와 같은 계산을 당김 · 누름으로 갈라서: (가장 큰 당김 σ_t ≥ 0, 가장 큰 누름 σ_c ≥ 0, τ) 각 (T,). 골조 작용의 굽힘은 양쪽에 더한다."""
    F, M = W[:, :3], W[:, 3:]
    cu, cv = Pp["c"]
    rc = (cu * eu + cv * ev) / 1000.0
    Mc = M - np.cross(np.broadcast_to(rc, F.shape), F)
    N = F @ n
    V = np.linalg.norm(F - np.outer(N, n), axis=1)
    Tq = np.abs(Mc @ n) * 1000.0
    Mu, Mv = Mc @ eu, Mc @ ev
    Iuu, Ivv, Iuv = Pp["Iuu"], Pp["Ivv"], Pp["Iuv"]
    det = Iuv * Iuv - Iuu * Ivv
    a = ((Mu * Iuv) - (-Mv) * Iuu) * 1000.0 / det
    b = (Iuv * (-Mv) - Ivv * Mu) * 1000.0 / det
    pts = Pp["pts"]
    s = N[:, None] / Pp["A"] + a[:, None] * pts[None, :, 0] + b[:, None] * pts[None, :, 1]
    st, sc = np.maximum(s.max(axis=1), 0.0), np.maximum(-s.min(axis=1), 0.0)
    share = torsion_split(Pp, Pp["L"], FRAME_C["strength"])
    tau = 1.5 * V / Pp["A"] + share * Tq * Pp["tau_arm"] / Pp["J"]
    if Pp["halves"] and share < 1.0:
        hs = Pp["halves"]
        Fh = (1.0 - share) * Tq / max(sum(h["d"] for h in hs), 1e-6)
        extra = Fh * Pp["L"] / 2.0 * max(h["far"] / h["I"] for h in hs)
        st, sc = st + extra, sc + extra
        tau = tau + 1.5 * Fh / min(h["A"] for h in hs)
    return st, sc, tau


def utilization(Pp: dict, W: np.ndarray, n, eu, ev, S: float) -> np.ndarray:
    """이용률 = max(√(σ_t² + 3τ²) / 당김 강도(층 방향), √(σ_c² + 3τ²) / 누름 강도) — 안전율은 그 역수."""
    st, sc, tau = stress_tc(Pp, W, n, eu, ev)
    return np.maximum(np.sqrt(st * st + 3 * tau * tau) / S, np.sqrt(sc * sc + 3 * tau * tau) / MAT["S_compress_mpa"])


def allow(n, up) -> float:
    """단면 법선 n(응력 방향)과 층 법선 up에서 강도(MPa): 층 안과 층 사이 사이를 cos²로 잇는다."""
    c2 = float(n @ up) ** 2
    return MAT["S_inlayer_mpa"] + (MAT["S_interlayer_mpa"] - MAT["S_inlayer_mpa"]) * c2


def screw_fraction(st: dict, hpts: dict) -> float:
    """혼 나사 줄을 가로지르는 단면이 실제로 나르는 몫: 하중은 나사 넷(또는 다섯)으로 나뉘어 들고 난다 — 단면을 지나야 하는 것은
    하중이 들어오는 쪽에서 아직 넘어가지 않은 나사의 몫뿐이다(구멍에 걸친 나사는 반). st['hole'] = (관절, 'distal' — 나사가 단면 바깥쪽에서 하중을 넣는다 |
    'proximal' — 나사가 단면 안쪽에서 하중을 받아 간다). 힘 · 모멘트 모두 이 비로 줄인다(나사 하나하나의 몫이 같다고 본 어림)."""
    if not st.get("hole"):
        return 1.0
    joint, mode = st["hole"]
    n = np.eye(3)[st["axis"]] * st["sign"]
    s = np.array(st["point"])
    r = HOLE_R
    w = []
    for p in hpts[joint]:
        d = float((p - s) @ n)                                     # + = 단면 바깥쪽
        if mode == "proximal":
            d = -d
        w.append(1.0 if d > r else (0.5 if d > -r else 0.0))
    return float(np.mean(w))


HOLE_R = 1.1             # 나사 구멍 반지름(fastener.hole_d / 2) — 단면이 이만큼 안에서 구멍에 걸치면 그 나사는 반


def stall_wrenches(st: dict, P, hp: dict) -> np.ndarray:
    """서보 스톨(제조사 1.47 N·m): 관절 여섯 가운데 하나가 막힌 링크를 민다 — 그 관절 축의 모멘트 T + 막힌 곳의 힘 T/L(축에 수직 두 방향 ±)을
    단면 바깥쪽 관절 점에 건다(링크를 지나는 하중). 혼 둘로 나누는 단면은 그 몫만. 발판(귀 앞뒤)은 발끝 · 뒤꿈치 끝이 막힌 것: 끝에 T / (발목 축에서 끝까지)의 힘."""
    T = STALL["vendor"]
    jf = leg.joint_frames(P)
    s = np.array(_point(st))
    k = LINK[st["part"]]
    src = st["src"]
    out = []
    if src["w"] == "none" and st["axis"] == 0:                     # 발판: 막힌 끝의 힘
        g = leg.geom(P)
        tip_x = g.A[0] - P.foot.heel + (P.foot.len if st["sign"] > 0 else 0.0)
        tip = np.array([tip_x, g.A[1], g.sole])
        for sg in (1, -1):
            F = np.array([0.0, 0.0, sg * T / (abs(tip_x - g.A[0]) / 1000.0)])
            out.append(np.r_[F, np.cross((tip - s) / 1000.0, F)])
        return np.array(out)
    p_far = np.array(jf[JOINT_OF_LINK[k + 1]][1]) if (k < 5 and src["w"] == "out") else np.array(jf[JOINT_OF_LINK[k]][1])
    for j, (ai, _) in jf.items():
        a = np.eye(3)[ai]
        for e in np.eye(3):
            if abs(e @ a) > 0.5:
                continue
            for sg in (1, -1):
                F = sg * e * T / STALL_LEVER_M
                for sm in (1, -1):
                    out.append(np.r_[F, sm * T * a])
    W = np.array(out)
    if "horn" in src:
        p_d, p_i, ax = hp[src["horn"][0]]
        wd, wi = split_horns(W, p_far, p_d, p_i, ax)
        W, p_far = (wd, p_d) if src["horn"][1] == "drive" else (wi, p_i)
    W = W.copy()
    W[:, 3:] = W[:, 3:] + np.cross((p_far - s) / 1000.0, W[:, :3])
    return W


def run_sections(P, solids, runs) -> list:
    meshes = {n: mesh_of(solids[n]) for n in PARTS}
    ups = up_vectors()
    hp = horn_points(P)
    hpts = {}
    for it in interfaces(P):
        if it["kind"] == "horn":
            hpts.setdefault(it["joint"], []).extend(np.asarray(p, float) for p in it["pts"])
    sts = stations(P)
    span = {}
    for st in sts:
        if st["flex"]:
            span.setdefault((st["part"], st["seg"]), []).append(st["s"])
    Lpart = {k: max(v) - min(v) + 2.0 for k, v in span.items()}      # 골조 작용의 길이: 휨을 보는 구간(양 끝의 혼 · 서보 자리 사이), 부품 · 구간마다
    rows = []
    for st in sts:
        part = st["part"]
        k = LINK[part]
        polys = section(meshes[part], st["axis"], st["sign"], st["c"], st["clip"])
        if not polys:
            continue
        n, eu, ev = basis(st["axis"], st["sign"])
        # 단면 원점 o: 축 좌표 c, 나머지는 0 — 평면 좌표 (u, v)가 그 원점에서 잰 값
        o = np.zeros(3)
        o[st["axis"]] = st["c"]
        st["point"] = tuple(o)
        Pp = props(polys)
        Pp["L"] = Lpart.get((part, st["seg"]), Lpart.get((part, None), 20.0))
        S = allow(n, ups[part])
        frac = screw_fraction(st, hpts)
        st["frac"] = frac
        res = {}
        hist = {}
        for case, lst in runs.items():
            for tail, A in lst:
                W = smooth(station_wrench(st, A, hp), A, case, tail) * frac
                eq = S * utilization(Pp, W, n, eu, ev, S)                       # 당김 강도로 잰 등가 응력(MPa)
                key = key_of(case, tail, A)
                if eq.max() > res.get(key, (0,))[0]:
                    i = int(np.argmax(eq))
                    res[key] = (float(eq[i]), f"{case}_{tail}")
                if st["flex"] and key.startswith(("walk", "push")):
                    hist.setdefault(case, []).append((tail, W.astype(np.float32)))
        eq = S * utilization(Pp, stall_wrenches(st, P, hp) * frac, n, eu, ev, S)
        res["stall"] = (float(eq.max()), "stall_vendor")
        sf = _merge({k_: S / v[0] for k_, v in res.items() if v[0] > 0})
        rows.append({**{k_: v for k_, v in st.items() if k_ not in ("clip",)}, "polys": polys, "n": n, "eu": eu, "ev": ev, "props": Pp, "S": S,
                     "layer_cos2": float((n @ ups[part]) ** 2), "res": res, "sf": sf, "hist": hist})
    return rows


# ======================================================================== 나사
def hole_edges(P, solids=None, meshes=None) -> list:
    """다리 출력 부품의 나사 구멍마다 구멍 벽에서 가장 가까운 바깥 경계(다른 구멍 포함)까지의 살(mm): 나사 몸통 층 · 접시머리 위쪽 층 · (벽이 두꺼우면) 머리 자리 층.
    돌려주는 값: [{part, label, i, shank, head, bore}] — 접시머리 층은 그 깊이의 원뿔 반지름을 뺀 값."""
    from shapely.geometry import Point, Polygon
    Fs = P.fastener
    solids = solids or leg.parts(P)
    meshes = meshes or {n: mesh_of(solids[n]) for n in PARTS}
    out = []
    for it in interfaces(P):
        a = it["axis"]
        ai = int(np.argmax(np.abs(a)))
        n_, eu, ev = basis(ai, 1)
        gap = 0.0 if it["kind"] == "horn" else P.print.clearance
        grip = min(it["wall"], Fs.grip)
        for i, (p, face) in enumerate(zip(it["pts"], it["faces"])):
            q = Point(float(np.asarray(p) @ eu), float(np.asarray(p) @ ev))
            levels = {"shank": ((gap + grip - Fs.head_h) / 2, Fs.hole_d / 2),
                      "head": (grip - 0.15, Fs.hole_d / 2 + (Fs.head_d - Fs.hole_d) / 2 * (Fs.head_h - 0.15) / Fs.head_h)}
            if it["wall"] > grip + 0.6:
                levels["bore"] = (grip + 0.3, Fs.bore_d / 2)
            row = {"part": it["part"], "label": it["label"], "i": i, "xyz": [round(float(v), 2) for v in p]}
            for name, (depth, rad) in levels.items():
                plane = np.asarray(p, float) + face * a * depth
                edge, web = 0.0, 0.0
                for poly in section(meshes[it["part"]], ai, 1, float(plane[ai]) + EPS):
                    if poly.distance(q) > rad + 0.3:
                        continue
                    own = [h for h in poly.interiors if h.convex_hull.buffer(0.05).contains(q)]
                    if not own:                                    # 제 구멍이 바깥 둘레와 이어졌다(가장자리를 뚫고 나감)
                        continue
                    others = [h for h in poly.interiors if not h.equals(own[0])]
                    small = [h for h in others if Polygon(h).area < SMALL_HOLE_MM2]        # 나사 · 혼 가운데 구멍(가장자리가 아니라 이웃 구멍)
                    big = [poly.exterior] + [h for h in others if Polygon(h).area >= SMALL_HOLE_MM2]
                    edge = min(rg.distance(q) for rg in big) - rad
                    web = min((rg.distance(q) for rg in small), default=99.0) - rad
                row[name] = round(float(edge), 2)
                row[name + "_web"] = round(float(web), 2)
            out.append(row)
    return out


SMALL_HOLE_MM2 = 26.0    # 이보다 작은 둥근 구멍은 나사 구멍 · 혼 가운데 나사 구멍(Ø5.6)으로 본다 — 그 사이의 살은 '가장자리'가 아니라 '구멍 사이'로 따로 적는다


def _ray(rings, q, d, reach=40.0) -> float:
    """점 q에서 방향 ±d로 가장 가까운 경계까지(mm)."""
    from shapely.geometry import LineString, Point
    best = reach
    for sg in (1.0, -1.0):
        ln = LineString([(q.x, q.y), (q.x + sg * reach * d[0], q.y + sg * reach * d[1])])
        for rg in rings:
            hit = ln.intersection(rg)
            if not hit.is_empty:
                best = min(best, q.distance(hit))
    return best


def screw_checks(P, solids, runs) -> list:
    """혼 · 몸체 나사마다: 판 누름 · 가장자리 찢김 · 머리 빠짐 · 서보 나사산 뽑힘의 안전율.

    나사 하나의 힘 = 서보 축 토크의 몫(접선 방향, 구동 혼만) + 나머지(축에 수직인 힘 · 굽힘의 짝힘 — 방향을 모르니 가장 가까운 가장자리로) + 당김(축 방향 힘 · 혼 하나면 굽힘).
    찢김은 나사마다: 토크 몫은 접선 방향의 가장자리까지, 나머지는 가장 가까운 가장자리까지. 찢기는 면(나사 축과 힘 방향을 품은 면)이 층 면이면 층 사이 전단으로.
    죔 힘의 마찰은 세지 않는다(보수적).
    """
    from shapely.geometry import Point
    from sim.v2 import loads
    Fs = P.fastener
    ups = up_vectors()
    g = leg.geom(P)
    meshes = {n: mesh_of(solids[n]) for n in PARTS}
    tau_of = lambda inter: 0.6 * (MAT["S_interlayer_mpa"] if inter else MAT["S_inlayer_mpa"])
    rows = []
    for it in interfaces(P):
        part, a = it["part"], it["axis"]
        up = ups[part]
        n_s = len(it["pts"])
        center = np.asarray(it["center"], float)
        r_pts = [np.asarray(p, float) - center for p in it["pts"]]
        r_pts = [r - (r @ a) * a for r in r_pts]
        r_mean = float(np.mean([np.linalg.norm(r) for r in r_pts]))
        t = it["t"]                                                # 나사가 지나는 판 두께(접시머리 밑에 남는 살 포함)
        ai = int(np.argmax(np.abs(a)))
        n_, eu, ev = basis(ai, 1)
        gap = 0.0 if it["kind"] == "horn" else P.print.clearance
        grip = min(it["wall"], Fs.grip)
        e_min, e_tan, cap_t, cap_r, breakout = [], [], [], [], []
        axis_flat = abs(float(a @ up)) < 0.5                       # 나사 축이 층 면에 누웠다(판을 세워 뽑음)
        for p, face, r in zip(it["pts"], it["faces"], r_pts):
            q = Point(float(np.asarray(p) @ eu), float(np.asarray(p) @ ev))
            mid = np.asarray(p, float) + face * a * (gap + grip - Fs.head_h) / 2        # 접시머리 밑, 나사 몸통이 구멍 벽을 누르는 층
            rings = []
            for poly in section(meshes[part], ai, 1, float(mid[ai]) + EPS):
                rings += [poly.exterior] + [h for h in poly.interiors if not h.convex_hull.buffer(0.05).contains(q)]
            tan = np.cross(a, r / max(np.linalg.norm(r), 1e-9))
            em = min(rg.distance(q) for rg in rings) - Fs.hole_d / 2
            et = _ray(rings, q, (float(tan @ eu), float(tan @ ev))) - Fs.hole_d / 2
            e_min.append(em)
            e_tan.append(et)
            inter_t = axis_flat and abs(float(tan @ up)) < 0.5      # 찢기는 면(축 · 접선을 품음)의 법선이 층 법선과 나란하다
            cap_t.append(2.0 * max(et, 0.0) * t * tau_of(inter_t))
            cap_r.append(2.0 * max(em, 0.0) * t * tau_of(axis_flat))
            head = np.asarray(p, float) + face * a * (grip - Fs.head_h / 2)            # 접시머리 자리가 가장자리를 뚫고 나가는가
            hs = section(meshes[part], ai, 1, float(head[ai]) + EPS)
            breakout.append(not any(any(h.convex_hull.buffer(0.05).contains(q) for h in poly.interiors) for poly in hs))
        cap_t, cap_r = np.array(cap_t), np.array(cap_r)
        cap = {"bearing": MAT["bearing_mpa"] * Fs.d * t,
               "pull_through": math.pi * (Fs.head_d + Fs.hole_d) / 2 * t * tau_of(axis_flat),
               "thread": MAT["thread_factor"] * math.pi * Fs.d * min(Fs.len - Fs.grip, P.servo.horn_plate_t if it["kind"] == "horn" else Fs.len - Fs.grip)
                         * MAT["servo_thread_tau_mpa"][0],
               "tearout_min": float(min(min(cap_t), min(cap_r)))}

        def demand(Vt, Vr, N):
            """나사 하나의 (누름 힘, 찢김 이용률 = Σ 힘/용량, 당김)의 최댓값."""
            tear = (np.outer(Vt, 1.0 / np.maximum(cap_t, 1e-9)) + np.outer(Vr, 1.0 / np.maximum(cap_r, 1e-9))).max(axis=1)
            return {"V": float((Vt + Vr).max()), "tear": float(tear.max()), "N": float(N.max())}

        res = {}
        for case, lst in runs.items():
            for tail, A in lst:
                k = it["link"]
                w = A["w_in"][:, :, k] if it["w"] == "in" else A["w_out"][:, :, k]
                w = smooth(np.concatenate([w[:, 0], w[:, 1]], axis=0), A, case, tail)
                jk = k if it["w"] == "in" else k + 1
                lim = np.concatenate([A["lim"][:, 0, jk], A["lim"][:, 1, jk]])
                F, M = w[:, :3], w[:, 3:]
                Tax = M @ a
                e_ax = np.eye(3)[loads.AXES[JOINT_OF_LINK[jk]]]
                # 범위 끝의 구속 토크는 부품끼리 닿아 받는다 — 혼(서보 기어)에서 뺀다. w_out은 −(자식의 w_in)이라 부호가 바뀐다
                Thorn = Tax - (1.0 if it["w"] == "in" else -1.0) * lim * float(e_ax @ a)
                Fa = F @ a
                Fp = np.linalg.norm(F - np.outer(Fa, a), axis=1)
                Mp = np.linalg.norm(M - np.outer(Tax, a), axis=1)
                d = demand(*_per_screw(it, Thorn, Fa, Fp, Mp, r_pts, r_mean, a, g))
                cur = res.setdefault(key_of(case, tail, A), {"V": 0.0, "tear": 0.0, "N": 0.0})
                for m_ in cur:
                    cur[m_] = max(cur[m_], d[m_])
        T = STALL["vendor"]
        Fst = T / STALL_LEVER_M
        res["stall"] = demand(*_per_screw(it, np.array([T]), np.array([0.0]), np.array([Fst]), np.array([0.0]), r_pts, r_mean, a, g))
        sf = {}
        for key, v in res.items():
            sf[key] = {"bearing": cap["bearing"] / max(v["V"], 1e-9), "tearout": 1.0 / max(v["tear"], 1e-9),
                       "pull_through": cap["pull_through"] / max(v["N"], 1e-9), "thread": cap["thread"] / max(v["N"], 1e-9)}
        sf = {m: _merge({k_: v[m] for k_, v in sf.items()}) for m in sf["stall"]}          # 방식마다 묶음을 합친 뒤
        sf = {k_: {m: sf[m][k_] for m in sf} for k_ in sf["bearing"]}                       # 다시 묶음 → 방식
        rows.append({"part": part, "label": it["label"], "kind": it["kind"], "joint": it["joint"], "n_screws": n_s, "plate_mm": t,
                     "edge_mm": round(float(min(e_min)), 2), "edge_tangent_mm": [round(float(x), 2) for x in e_tan], "across_layers": bool(axis_flat),
                     "r_mm": round(r_mean, 2), "head_breakout": int(sum(breakout)), "loads": res, "cap_n": cap, "sf": sf, "pts": [list(map(float, p)) for p in it["pts"]]})
    return rows


def _per_screw(it, Thorn, Fa, Fp, Mp, r_pts, r_mean, a, g):
    """관절 하중 → 나사 하나의 (토크 몫 Vt, 나머지 전단 Vr, 당김 N). 혼 둘이면 굽힘 모멘트는 두 혼의 짝힘(간격 2H), 축에 수직인 힘은 반씩, 축 방향 힘은 한 혼이 다(보수적)."""
    n = len(r_pts)
    Vt = np.abs(Thorn) / (n * r_mean / 1000.0) if it["drive"] else np.zeros_like(Fp)
    if it["kind"] == "horn" and not it["single"]:
        return Vt, (Fp / 2.0 + Mp / (2 * g.H / 1000.0)) / n, np.abs(Fa) / n
    if it["kind"] == "horn":                                       # 혼 하나(고관절 요): 굽힘 모멘트를 나사 당김으로
        return Vt, Fp / n, np.abs(Fa) / n + Mp * prying(r_pts, a, it["horn_r"])
    # 서보 몸체 나사: 서보 토크의 반작용과 관절의 힘을 모두 나사가 받는다고 본다(자리 벽이 받는 몫은 빼지 않는다 — 보수적)
    return Vt, np.sqrt(Fp ** 2 + Fa ** 2) / n, np.abs(Fa) / n


def prying(r_pts, a, R: float) -> float:
    """혼 하나에 판을 건 나사들이 굽힘 모멘트 1 N·m에서 받는 가장 큰 당김(N) — 판이 혼 원판(반지름 R mm)의 누르는 쪽 테두리를 지렛목으로 돈다고 보고
    (판과 혼이 맞닿아 누르는 쪽은 나사가 받지 않는다), 나사는 지렛목에서의 거리에 비례해 당긴다. 모멘트의 방향은 가장 나쁜 것."""
    P2 = np.array([[r @ e for e in _perp_basis(a)] for r in r_pts]) / 1000.0
    worst = 0.0
    for ang in np.linspace(0, 2 * math.pi, 72, endpoint=False):
        d = P2 @ np.array([math.cos(ang), math.sin(ang)]) + R / 1000.0   # 지렛목(−R 쪽 테두리)에서의 거리
        worst = max(worst, float(d.max() / (d @ d)))
    return worst



def _perp_basis(a):
    a = np.asarray(a, float)
    e1 = np.cross(a, [1.0, 0, 0]) if abs(a[0]) < 0.9 else np.cross(a, [0, 1.0, 0])
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(a, e1)


# ======================================================================== 휨
def _rates(q, W, E, c_frame):
    """단면 하나의 휨 비율(rad/mm, 링크 좌표 벡터) — 시간 열 W (T, 6)에서."""
    nu = MAT["poisson"]
    Pp, n, eu, ev = q["props"], q["n"], q["eu"], q["ev"]
    rc = (Pp["c"][0] * eu + Pp["c"][1] * ev) / 1000.0
    Mc = (W[:, 3:] - np.cross(np.broadcast_to(rc, W[:, :3].shape), W[:, :3])) * 1000.0          # N·mm
    Kb = np.array([[Pp["Iuu"], -Pp["Iuv"]], [-Pp["Iuv"], Pp["Ivv"]]])
    ku, kv = np.linalg.solve(Kb, np.vstack([Mc @ eu, Mc @ ev]))
    G = E / (2 * (1 + nu))
    k_t = G * Pp["J"] + c_frame * E * Pp["frame"] / max(Pp["L"], 1.0) ** 2
    return (np.outer(ku, eu) + np.outer(kv, ev)) / E + np.outer((Mc @ n) / k_t, n)


def flex(rows, runs, P) -> dict:
    """단면의 단단함을 길이로 적분해 부품마다 도는 각(rad, 링크 좌표) → 발 좌표로 모아 발의 각 오차(°).

    굽힘 dθ/ds = (E I)⁻¹ M, 비틂 dφ/ds = T / (G J + c E Σ I⊥ d² / L²)(St-Venant + 골조 작용). 범위 — 낮음: E 3.0 GPa, c = 12(끝이 굳게 잡힘);
    높음: E 1.8 GPa, c = 3(한 끝만 잡힘). 요크 판은 요 혼에서 뒤 귀까지의 외팔: 귀 뿌리의 회전 + 뒤 귀가 내려앉아 롤 서보가 기우는 각(앞 귀는 혼 바로 옆이라 굳다고 본다).
    서보 자리 · 혼에 눌린 곳은 굳다고 본다(그 안의 휨 · 나사 자리의 헐거움은 들어 있지 않다).
    """
    E_lo, E_mid, E_hi = MAT["E_mpa"]
    levels = (("lo", E_hi, FRAME_C["lo"]), ("hi", E_lo, FRAME_C["hi"]))
    g = leg.geom(P)
    hp = horn_points(P)
    D_roll = (hp["hip_roll"][1] - hp["hip_roll"][0])                    # 구동 혼 → 따라 도는 혼(mm)
    by_part = {}
    for r in rows:
        if r["flex"]:
            by_part.setdefault(r["part"], []).append(r)
    out = {"cases": {}, "E_mpa": MAT["E_mpa"], "frame_c": FRAME_C}

    def part_theta(rs, case, tail, E, c_frame, T2):
        th = np.zeros((T2, 3))
        back_th, back_dl = np.zeros((T2, 3)), np.zeros((T2, 3))
        r_end = np.array([hp["hip_roll"][0][0] - P.leg.ear_t / 2, g.C[1], float(g.yaw[2]) - P.leg.yoke_plate / 2])      # 뒤 귀 뿌리
        for q in rs:
            W = dict(q["hist"][case])[tail].astype(float)
            d_th = _rates(q, W, E, c_frame) * q["ds"]
            if q.get("seg") == "yoke_back":
                back_th += d_th
                ri = np.array(q["point"]) + q["props"]["c"][0] * q["eu"] + q["props"]["c"][1] * q["ev"]
                back_dl += np.cross(d_th, r_end - ri)                     # 뒤 귀 뿌리의 처짐(mm)
            elif q.get("seg") is None:
                th += d_th
        if np.any(back_th):
            th += back_th + np.cross(D_roll, -back_dl) / float(D_roll @ D_roll)     # 뒤 혼이 δ만큼 움직이면 서보는 D × (0 − δ)/|D|²만큼 돈다
        return th

    for case_group in ("walk", "walk_stiff", "push", "push_stiff"):
        pk = {}
        for case, lst in runs.items():
            for tail, A in lst:
                if case == "fall" or key_of(case, tail, A) != case_group:
                    continue
                T2 = 2 * len(A["t"])
                tot = {lvl: np.zeros((T2, 3)) for lvl, _, _ in levels}
                for part, rs in by_part.items():
                    rel = A["rel"][:, :, LINK[part]]
                    rel = np.concatenate([rel[:, 0], rel[:, 1]], axis=0)          # 링크 좌표 → 발 좌표
                    for lvl, E, c_frame in levels:
                        th = part_theta(rs, case, tail, E, c_frame, T2)
                        tot[lvl] += np.einsum("tij,tj->ti", rel, th)
                        key = ("part", part, lvl)
                        pk[key] = np.maximum(pk.get(key, np.zeros(3)), np.degrees(np.abs(th)).max(axis=0))
                for lvl in tot:
                    deg = np.degrees(np.abs(tot[lvl]))
                    pk[("foot", lvl)] = np.maximum(pk.get(("foot", lvl), np.zeros(3)), deg.max(axis=0))
                    pk[("p50", lvl)] = np.maximum(pk.get(("p50", lvl), np.zeros(3)), np.median(deg, axis=0))
                    pk[("mag", lvl)] = max(pk.get(("mag", lvl), 0.0), float(np.degrees(np.linalg.norm(tot[lvl], axis=1)).max()))
        if not pk:
            continue
        out["cases"][case_group] = {
            "foot_peak_deg": {lvl: [_r(float(v), 2) for v in pk[("foot", lvl)]] for lvl, _, _ in levels},
            "foot_p50_deg": {lvl: [_r(float(v), 2) for v in pk[("p50", lvl)]] for lvl, _, _ in levels},
            "foot_mag_peak_deg": {lvl: _r(pk[("mag", lvl)], 2) for lvl, _, _ in levels},
            "parts_peak_deg": {part: {lvl: [_r(float(v), 2) for v in pk[("part", part, lvl)]] for lvl, _, _ in levels} for part in by_part},
        }
    # 단위 모멘트(1 N·m)에서 부품마다 도는 각 — 관절 축 방향은 서보 위치 제어(kp ≈ 1 N·m/rad)와 직렬이라 그것과 견준다
    comp = {}
    for part, rs in by_part.items():
        row = {}
        for ai, name in enumerate("xyz"):
            W = np.zeros((1, 6))
            W[0, 3 + ai] = 1.0
            th = np.zeros(3)
            for q in rs:                                             # 요크 판(뒤 귀까지)은 귀 뿌리의 회전만(처짐으로 서보가 기우는 몫은 빼고)
                th += _rates(q, W, E_mid, FRAME_C["lo"])[0] * q["ds"]
            row[name] = {"deg_per_nm": _r(float(np.degrees(th[ai])), 2), "k_nm_per_rad": _r(1.0 / th[ai], 2) if th[ai] > 0 else None,
                         "vs_servo": _r(float(th[ai] * SERVO_KP), 2)}
        comp[part] = row
    out["unit_moment"] = comp
    return out


# ======================================================================== 묶음
def fingerprint(P, solids=None) -> dict:
    solids = solids or leg.parts(P)
    fp = {}
    for n in PARTS:
        m = style.mesh_props(solids[n])
        lo, hi = style.bbox(solids[n])
        fp[n] = {"volume_mm3": round(float(m["volume"]), 1), "bbox": [round(float(v), 2) for v in [*lo, *hi]]}
    return fp


def _r(x, k=2):
    """유효 숫자 두 자리(입력이 그 이상을 받쳐 주지 않는다)."""
    if x is None or not np.isfinite(x):
        return None
    if x == 0:
        return 0.0
    return float(f"{x:.{k}g}")


def run(P=None) -> tuple:
    from sim.v2 import loads
    P = P or load()
    solids = leg.parts(P)
    runs = load_runs()
    rows = run_sections(P, solids, runs)
    screws = screw_checks(P, solids, runs)
    fl = flex(rows, runs, P)
    lj = json.loads(loads.SUMMARY.read_text(encoding="utf-8")) if loads.SUMMARY.exists() else loads.summarize()
    sec = []
    for r in rows:
        Pp = r["props"]
        sec.append({"part": r["part"], "label": r["label"], "note": r["note"], "axis": "xyz"[r["axis"]], "c_mm": round(r["c"], 1), "walls_only": bool(r["walls_only"]),
                    "area_mm2": _r(Pp["A_full"], 3), "area_eff_mm2": _r(Pp["A"], 3), "I_mm4": [_r(Pp["Iuu"], 3), _r(Pp["Ivv"], 3), _r(Pp["Iuv"], 2)],
                    "J_mm4": _r(Pp["J"], 2), "frame_mm6": _r(Pp["frame"], 2), "pieces": Pp["n_pieces"], "t_min_mm": _r(Pp["t_min"], 2),
                    "layer": layer_ko(r["layer_cos2"]), "strength_mpa": _r(r["S"], 2),
                    "stress_mpa": {k: _r(v[0], 2) for k, v in r["res"].items()}, "worst_run": {k: v[1] for k, v in r["res"].items()},
                    "sf": {k: _r(v, 2) for k, v in r["sf"].items()}})
    checks = []
    for r in sec:
        if r["walls_only"]:
            continue
        place = f"{NAME_KO[r['part']]} {r['label'].rsplit(' ', 1)[0] if ' ' in r['label'] else '단면'}"
        for grp in ("walk", "push", "stall", "fall"):
            if r["sf"].get(grp) is not None:
                checks.append({"place": place, "what": f"{NAME_KO[r['part']]} 단면 {r['label']}", "part": r["part"], "kind": "section", "group": grp, "sf": r["sf"][grp],
                               "sf_soft": r["sf"].get(grp + "_soft"), "sf_tc": [r["sf"].get(f"fall_tc{t}") for t in (2, 5, 20)] if grp == "fall" else None,
                               "need": NEED[grp], "layer": r["layer"], "note": r["note"], "label": r["label"]})
    scr = []
    for s_ in screws:
        row = {k: v for k, v in s_.items() if k not in ("loads", "sf", "cap_n")}
        row["cap_n"] = {k: _r(v, 2) for k, v in s_["cap_n"].items()}
        row["load_n"] = {k: {m: _r(x, 2) for m, x in v.items()} for k, v in s_["loads"].items()}
        row["sf"] = {k: {m: _r(x, 2) for m, x in v.items()} for k, v in s_["sf"].items()}
        scr.append(row)
        for grp in ("walk", "push", "stall", "fall"):
            for m, v in s_["sf"][grp].items():
                soft = s_["sf"].get(grp + "_soft", {}).get(m)
                checks.append({"place": f"{NAME_KO[s_['part']]} {s_['label']} — {MODE_KO[m]}", "what": f"{NAME_KO[s_['part']]} {s_['label']} — {MODE_KO[m]}", "part": s_["part"],
                               "kind": "screw", "group": grp, "sf": _r(v, 2), "sf_soft": _r(soft, 2) if soft is not None else None, "need": NEED[grp],
                               "sf_tc": [_r(s_["sf"].get(f"fall_tc{t}", {}).get(m), 2) for t in (2, 5, 20)] if grp == "fall" else None,
                               "layer": "층 사이" if s_["across_layers"] else "층 안", "note": f"가장자리까지 {s_['edge_mm']} mm, 판 {s_['plate_mm']} mm", "label": s_["label"]})
    checks.sort(key=lambda c: c["sf"] / c["need"])
    places = {}
    for c in checks:                                                # 곳마다 가장 나쁜 것 하나(같은 판의 이웃 단면은 한 곳)
        if c["place"] not in places:
            places[c["place"]] = c
    D = {"version": P.version, "fingerprint": fingerprint(P, solids), "material": MAT, "stall_nm": STALL, "need": NEED, "policy": lj.get("policy") or [],
         "loads": {k: {"label": v["label"], "runs": v["runs"],
                       **{t: (None if v.get(t) is None else {j: {m: {q: _r(x, 2) for q, x in vv.items()} for m, vv in jj.items()} for j, jj in v[t].items()})
                          for t in ("joints", "joints_stiff")}} for k, v in lj["cases"].items()},
         "sections": sec, "screws": scr, "flex": fl, "places": list(places.values()),
         "findings": [c for c in places.values() if c["sf"] < c["need"]],
         "suggest": SUGGEST,
         "method": (f"단면 어림(유한 요소 해석 아님). 하중 = sim.v2.loads(CPU MuJoCo, 정책 {' · '.join(lj.get('policy') or ['?'])}). 단면 = CAD 솔리드 삼각망을 축에 나란한 평면으로 자름, "
                    "겉 1.25 mm 꽉 + 안쪽 채움 15 %. 응력 σ_eq = √(σ² + 3τ²) vs 층 방향에 맞춘 강도. 안전율은 두 자리까지만 — 입력이 그 이상을 받치지 않는다.")}
    return D, rows, screws


def layer_ko(c2: float) -> str:
    return "층 사이" if c2 > 0.75 else ("층 안" if c2 < 0.25 else "비스듬")


MODE_KO = {"bearing": "구멍 벽 누름", "tearout": "가장자리 찢김", "pull_through": "머리가 판을 뚫음", "thread": "서보 나사산 뽑힘"}

# 약한 곳마다 고칠 거리(제안만 — 형상은 고치지 않았다). 열쇠는 places의 'place' 앞부분
SUGGEST = {
    "덩어리 hip_pitch 서보 몸체 나사": "고관절 · 발목 덩어리의 피치 서보 자리: 열린 앞 끝 쪽 몸체 나사 둘(서보 앞면 · 뒷면)이 덩어리 앞 모서리의 둥글림(반지름 4)에 걸려 구멍 둘레의 살이 0.2 mm쯤뿐이다. "
                                     "앞 끝을 3 mm 더 내밀거나(서보를 넣는 길은 그대로 — 앞이 열린 채 벽만 길게) 그 모서리만 둥글림을 1 mm로. 아니면 그 두 나사를 빼고 뒤쪽 둘 + 자리 벽으로만 잡는다.",
    "요크 판": "고관절 요크 판(3 mm 평판)의 요 혼 뒤쪽: 롤 서보의 구동 혼이 뒤 귀에 있어 롤 토크가 판을 비틀고, 롤 서보가 요 혼 앞으로 내민 꼴이라 뒤 귀는 판을 끌어내린다. "
             "판 양옆에 세운 벽(ㄷ자, 높이 5~6 mm)을 요 혼 옆에서 뒤 귀까지 붙이면 비틂 · 굽힘 단단함이 열 배 넘게 는다. 또는 판을 4~5 mm로, 또는 롤 서보를 돌려 구동 혼을 앞 귀(요 혼 바로 옆)로.",
    "발 발판": "발판(3 mm): 발끝 · 뒤꿈치의 접촉 힘이 귀 앞뒤에서 판을 굽힌다. 귀 앞뒤로 발판 윗면에 세로 갈비(높이 4~5 mm, 폭 2 mm) 둘, 또는 발판을 4 mm로.",
    "발 귀": "발 귀(층을 세워 뽑음 — 층 사이로 굽는다): 귀 뿌리에 덧살(필렛 반지름 3~4)을 넣고 귀를 3 mm로. 혼 나사 줄이 지나는 높이에서 귀 폭을 넓힌다(지금 18).",
    "요크 귀": "요크 귀(층을 세워 뽑음): 발 귀와 같이 — 귀를 3 mm로, 판과 만나는 뿌리에 덧살, 혼 둘레 폭을 넓힌다.",
    "혼(구동 쪽) — 가장자리 찢김": "혼에 붙는 판(2.4 mm)의 나사 구멍에서 귀 가장자리까지 1.9 mm뿐이다(혼 볼트 원 12 mm, 귀 폭 18 mm). 혼 둘레만 지름 22~24 mm로 넓히거나(가장자리 3~4 mm), "
                                  "층을 세워 뽑은 판(정강이 · 발 · 요크 귀)은 외벽을 4줄로 · 노즐 온도를 올려 층을 더 붙인다. 혼 나사는 하나 건너 넷 → 여덟 모두 쓰면 나사 하나의 힘이 반.",
    "정강이": "정강이 옆판(층을 세워 뽑음 — 정강이를 거꾸로 세워 뽑아 굽힘이 층을 뗀다): 발목 혼 위쪽이 가장 약하다. 옆판을 3 mm로 하거나, 정강이를 옆으로 눕혀(옆판이 베드에) 뽑으면 층 안 강도가 된다(받침이 더 든다).",
    "서보 나사산 뽑힘": "요 혼에 판을 거는 나사 다섯은 다리 전체의 굽힘 모멘트를 당김으로 받는다(혼 하나 — 다른 관절은 혼 둘이 짝힘으로 나눈다). 앞 귀 밑의 세 구멍(지금은 드라이버가 닿지 않아 뺐다)을 쓰도록 "
                     "앞 귀에 드라이버 구멍(Ø5)을 내면 여덟 나사가 되어 당김이 반쯤으로 준다. 혼이 금속인지 플라스틱인지 실물로 확인할 것(나사산 강도를 어림했다).",
}


# ======================================================================== 그림 · 보고서 글
STATUS = {"bad": ("#dc3c3d", "목표의 절반 아래"), "short": ("#f18a59", "목표보다 작음"), "ok": ("#0aac23", "목표 이상"), "ref": ("#b8b8b8", "참고(서보가 같이 받는 곳 — 판정에서 뺌)")}


def _sf_of(sf: dict, g: str):
    v = sf.get(g)
    return sf.get(g[:-5]) if v is None and g.endswith("_soft") else v


def target_ratio(sf: dict) -> tuple:
    """(가장 작은 안전율 ÷ 목표, 그 묶음) — TARGETS로."""
    rows = [(_sf_of(sf, g) / need, g) for g, need in TARGETS.items() if _sf_of(sf, g) is not None]
    return min(rows) if rows else (float("inf"), "walk_soft")


def _status(ratio) -> str:
    return "bad" if ratio < 0.5 else ("short" if ratio < 1.0 else "ok")


def figure(P, D, rows, path: Path) -> Path:
    """부품 여섯에 자른 단면을 그린다 — 색 = 그 단면의 (안전율 ÷ 필요)가 가장 나쁜 묶음. 부품마다 가장 약한 단면에 숫자."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.patches import Patch
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    kr = [f.name for f in font_manager.fontManager.ttflist if "CJK KR" in f.name or "Nanum" in f.name]
    if kr:
        plt.rcParams["font.family"] = sorted(kr, key=lambda n: ("Sans" not in n, n))[0]
    plt.rcParams.update({"axes.unicode_minus": False, "font.size": 9})
    solids = leg.parts(P)
    fig = plt.figure(figsize=(15, 10.5), facecolor="white")
    worst_by = {}
    for r in rows:
        if r["walls_only"]:
            continue
        ratio, g = target_ratio(r["sf"])
        if ratio < worst_by.get(r["part"], (9e9,))[0]:
            worst_by[r["part"]] = (ratio, r, g)
    for i, part in enumerate(PARTS):
        ax = fig.add_subplot(2, 3, i + 1, projection="3d")
        V, F = solids[part].tessellate(0.1, 0.3)
        V = np.array([tuple(v) for v in V])
        F = np.array(F).reshape(-1, 3)
        ax.add_collection3d(Poly3DCollection(V[F], facecolor=(0.82, 0.82, 0.82, 0.10), edgecolor=(0.55, 0.55, 0.55, 0.05), linewidth=0.1))
        for r in rows:
            if r["part"] != part:
                continue
            if r["walls_only"]:
                st = "ref"
            else:
                st = _status(target_ratio(r["sf"])[0])
            o = np.array(r["point"])
            for poly in r["polys"]:
                xy = np.array(poly.exterior.coords)
                pts3 = o + xy[:, :1] * r["eu"] + xy[:, 1:2] * r["ev"]
                ax.add_collection3d(Poly3DCollection([pts3], facecolor=STATUS[st][0], edgecolor="white", linewidth=0.3, alpha=0.9))
        for sc in D["screws"]:                                     # 나사: 점(색 = 그 나사 묶음의 가장 나쁜 방식)
            if sc["part"] != part:
                continue
            ratio = min(target_ratio({g: v[m] for g, v in sc["sf"].items() if isinstance(v, dict) and m in v})[0] for m in sc["sf"]["walk"])
            pts = np.array(sc["pts"])
            ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], s=34, c=STATUS[_status(ratio)][0], edgecolors="black", linewidths=0.6, depthshade=False)
        lo, hi = V.min(0), V.max(0)
        c, h = (lo + hi) / 2, (hi - lo).max() / 2
        ax.set_xlim(c[0] - h, c[0] + h)
        ax.set_ylim(c[1] - h, c[1] + h)
        ax.set_zlim(c[2] - h, c[2] + h)
        ax.view_init(elev=18, azim=-60)
        ax.set_axis_off()
        w = worst_by.get(part)
        sub = f"가장 약한 단면: {w[1]['label']} — {TARGET_KO[w[2]]} 안전율 {_sf_of(w[1]['sf'], w[2]):.2g}(목표 {TARGETS[w[2]]:g})" if w else ""
        ax.set_title(f"{NAME_KO[part]}\n{sub}", fontsize=9, loc="left")
    fig.legend(handles=[Patch(color=STATUS[k][0], label=STATUS[k][1]) for k in ("bad", "short", "ok", "ref")], loc="lower center", ncol=4, frameon=False)
    fig.suptitle("v2 다리 출력물(보강 뒤) — 자른 단면(판)과 나사(점)의 안전율 ÷ 목표(걷기 2 · 2, 밀림 1.5 · 1, 스톨 1.5, 넘어짐 20 ms 1). 단면 어림 — 구멍 · 모서리의 응력 집중은 없다",
                 x=0.01, ha="left", fontsize=11)
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def _fmt(x) -> str:
    return "—" if x is None else f"{x:.2g}"


JOINT_KO = {"hip_yaw": "고관절 요", "hip_roll": "고관절 롤", "hip_pitch": "고관절 피치", "knee": "무릎", "ankle_pitch": "발목 피치", "ankle_roll": "발목 롤"}

# 목표(2026-12-10 메인 세션): 걷기 0.35 m/s — 학습한 접촉 · 단단한 바닥 모두 2, 밀림 0.5 m/s — 학습한 접촉 1.5 · 단단한 바닥 1, 스톨 1.5, 토크 끔 넘어짐 — 접촉 20 ms에서 1
# (5 · 2 ms는 남은 위험으로 적기만), 휨 — 걷기에서 가운데 값 0.3° · 가장 큰 값 1° 안(E 낮은 끝)
TARGETS = {"walk_soft": 2.0, "walk_stiff": 2.0, "push_soft": 1.5, "push_stiff": 1.0, "stall": 1.5, "fall_tc20": 1.0}
TARGET_KO = {"walk_soft": "걷기(학습한 접촉)", "walk_stiff": "걷기(단단한 바닥)", "push_soft": "밀림(학습한 접촉)", "push_stiff": "밀림(단단한 바닥)", "stall": "스톨", "fall_tc20": "넘어짐 20 ms"}
FLEX_TARGET = {"typical": 0.3, "peak": 1.0}
# 목표에 못 미친 채 남긴 것(까닭은 보고서에) — 테스트가 이 밖의 것은 모두 목표를 넘는지 본다
KNOWN_SHORT = {("hip_yoke", "hip_yaw 혼(구동 쪽)", "thread"): "요 혼 하나에 나사 다섯 — 다리 전체의 굽힘을 당김으로 받는다. 앞 구멍 셋은 앞 귀 바로 밑이라 드라이버 길을 낼 수 없다. 혼의 나사산 강도는 어림(20 MPa)",
               ("tibia", "ankle_pitch 혼(구동 쪽)", "bearing"): "가장 빠른 명령(0.35 m/s)을 단단한 바닥(접촉 5 ms)에서 걸을 때만 목표 2 아래다 — 단계 E의 정책도 반올림 전 약 1.98이었다. "
                                                               "판을 두껍게 하면 형상 · 시뮬 모델 · 정책 시험을 모두 다시 돈다. 실물 걷기 뒤 혼 나사 구멍 둘레를 본다(스스로 정한 것 205)"}
# 보강 전(커밋 be525ac의 형상, 같은 방법 — 2026-12-10)의 부품별 가장 작은 안전율과 휨 · 무게(슬라이서 g)
BEFORE = {
    "sf": {"hip_yoke": {"walk_soft": 1.1, "walk_stiff": 0.68, "push_soft": 0.59, "push_stiff": 0.35, "stall": 0.57, "fall_tc20": 0.71, "fall_tc5": 0.29, "fall_tc2": 0.11},
           "hip_block": {"walk_soft": 0.71, "walk_stiff": 0.48, "push_soft": 0.33, "push_stiff": 0.18, "stall": 0.38, "fall_tc20": 0.76, "fall_tc5": 0.16, "fall_tc2": 0.078},
           "femur": {"walk_soft": 3.5, "walk_stiff": 2.0, "push_soft": 1.9, "push_stiff": 0.94, "stall": 2.0, "fall_tc20": 3.9, "fall_tc5": 1.0, "fall_tc2": 0.45},
           "tibia": {"walk_soft": 2.4, "walk_stiff": 1.4, "push_soft": 1.5, "push_stiff": 0.78, "stall": 1.4, "fall_tc20": 5.3, "fall_tc5": 1.9, "fall_tc2": 0.58},
           "ankle_block": {"walk_soft": 0.41, "walk_stiff": 0.24, "push_soft": 0.24, "push_stiff": 0.14, "stall": 0.38, "fall_tc20": 0.8, "fall_tc5": 0.28, "fall_tc2": 0.12},
           "foot": {"walk_soft": 3.5, "walk_stiff": 1.6, "push_soft": 0.69, "push_stiff": 0.36, "stall": 0.74, "fall_tc20": 2.3, "fall_tc5": 0.71, "fall_tc2": 0.61}},
    "flex": {"walk": {"p50_hi": [0.76, 1.0, 0.02], "peak_hi": [4.5, 3.3, 1.2]}, "walk_stiff": {"peak_hi": [7.5, 4.2, 1.9]}, "push": {"peak_hi": [11.0, 5.8, 3.7]}},
    "mass_g": {"hip_yoke": 5.13, "hip_block": 9.12, "femur": 12.15, "tibia": 12.43, "ankle_block": 8.94, "foot": 15.46},
}
CHANGES = {
    "hip_yoke": "판 밑 양옆에 벽(두께 2, 롤 축 위 11 mm까지 — ㄷ자)을 두 귀 사이에, 뒤 귀 안쪽 뿌리 덧살 R3(앞 귀는 요 혼 나사 드라이버 길 때문에 R1), 귀의 혼 둘레 반지름 9 → 10.5",
    "hip_block": "피치 서보 자리의 벽을 앞으로 2.5 mm 더 내밀고(서보는 그 사이로 그대로 앞에서 들어간다), 세로 모서리 R4 → 1.5 · 먼 쪽 둘레 R1.5 → 0.8, 벽 끝을 축에서 10 → 11.5",
    "femur": "혼 둘레(고관절 · 무릎)를 반지름 10.5로",
    "tibia": "옆판 폭 18 → 22, 발목 혼 둘레 반지름 10.5, 껍데기 윗면을 무릎 축에서 10 → 11.5(허벅지 혼 둘레가 그 위로 돈다)",
    "ankle_block": "고관절 덩어리와 같다(뒤집은 꼴)",
    "foot": "귀 뿌리 앞뒤 덧살 R3, 귀의 혼 둘레 반지름 10.5, 발판 윗면 양옆 가장자리에 세로 턱 둘(폭 2.8 · 높이 8) — 발바닥 밑면 · 윤곽은 그대로",
}


def part_min(D) -> dict:
    """부품 → 묶음 → (가장 작은 안전율, 어디). 서보 자리 안 · 요 혼에 눌린 곳의 단면(참고)은 뺀다."""
    G = list(TARGETS) + ["fall_tc5", "fall_tc2"]
    out = {}
    for part in PARTS:
        row = {}
        for g in G:
            best = (float("inf"), "")
            for s in D["sections"]:
                if s["part"] != part or s["walls_only"]:
                    continue
                v = s["sf"].get(g)
                if v is None and g.endswith("_soft"):
                    v = s["sf"].get(g[:-5])
                if v is not None and v < best[0]:
                    best = (v, f"단면 {s['label']}")
            for sc in D["screws"]:
                if sc["part"] != part:
                    continue
                for m, v in sc["sf"].get(g, {}).items():
                    if v is not None and v < best[0]:
                        best = (v, f"{sc['label']} — {MODE_KO[m]}")
            row[g] = best
        out[part] = row
    return out


def shortfalls(D) -> list:
    """목표에 못 미친 것: [(부품, 무엇, 묶음, 안전율, 목표, 알려진 것인가)]."""
    out = []
    for s in D["sections"]:
        if s["walls_only"]:
            continue
        for g, need in TARGETS.items():
            v = s["sf"].get(g)
            if v is None and g.endswith("_soft"):
                v = s["sf"].get(g[:-5])
            if v is not None and v < need:
                out.append((s["part"], f"단면 {s['label']}", g, v, need, False))
    for sc in D["screws"]:
        for g, need in TARGETS.items():
            for m, v in sc["sf"].get(g, {}).items():
                if v is not None and v < need:
                    out.append((sc["part"], f"{sc['label']} {m}", g, v, need, (sc["part"], sc["label"], m) in KNOWN_SHORT))
    return out


def flex_status(D) -> dict:
    f = D["flex"]["cases"]["walk"]
    return {"typical": max(f["foot_p50_deg"]["hi"]), "peak": max(f["foot_peak_deg"]["hi"])}


def report(D) -> str:
    """붙여 넣을 보고서 절(한국어, 60줄 안 — 표 먼저)."""
    L = D["loads"]
    mass = D.get("mass_g", {})
    cols = [("stand", "joints", "서기"), ("walk035", "joints", "걷기 0.35"), ("walk035", "joints_stiff", "걷기 0.35 단단"), ("push050", "joints", "밀림 0.5"),
            ("push050", "joints_stiff", "밀림 0.5 단단"), ("fall", "joints", "넘어짐")]
    out = ["## 다리 출력물의 강도 · 휨 — 점검과 보강(단면 어림)", "",
           "**하중**(시뮬, 관절마다 가장 큰 값: 힘 N / 서보 축 토크 N·m / 축에 수직인 굽힘 N·m. '단단' = 바닥 접촉 5 ms(5 ms 평균), 넘어짐 = 토크 끔, 접촉 2 · 5 · 20 ms 가운데 가장 큰 값):", "",
           "| 관절 | " + " | ".join(n for _, _, n in cols) + " |", "|---|" + "---|" * len(cols)]
    for j in JOINT_OF_LINK:
        cells = []
        for c, t, _ in cols:
            r = (L.get(c, {}).get(t) or {}).get(j)
            cells.append("—" if r is None else f"{r['F']['max']:.0f} / {r['M_axis']['max']:.1f} / {r['M_bend']['max']:.1f}")
        out.append(f"| {JOINT_KO[j]} | " + " | ".join(cells) + " |")
    pm = part_min(D)
    out += ["", "**보강 전 → 뒤**(부품마다 가장 작은 안전율. 목표: 걷기 2 · 2, 밀림 1.5 · 1, 스톨 1.5, 넘어짐 20 ms 1 — 넘어짐 5 · 2 ms는 남은 위험으로만):", "",
            "| 부품 | " + " | ".join(TARGET_KO[g] for g in TARGETS) + " | 넘어짐 5 / 2 ms | 무게 g |", "|---|" + "---|" * (len(TARGETS) + 2)]
    for p in PARTS:
        b = BEFORE["sf"][p]
        cells = [f"{_fmt(b[g])} → **{_fmt(pm[p][g][0])}**" for g in TARGETS]
        cells.append(f"{_fmt(b['fall_tc5'])} / {_fmt(b['fall_tc2'])} → {_fmt(pm[p]['fall_tc5'][0])} / {_fmt(pm[p]['fall_tc2'][0])}")
        cells.append(f"{BEFORE['mass_g'][p]:.1f} → {mass.get(p, float('nan')):.1f}")
        out.append(f"| {NAME_KO[p]} | " + " | ".join(cells) + " |")
    F = D["flex"]["cases"]
    fb = BEFORE["flex"]
    deg = lambda v: "/".join(f"{x:.2g}" for x in v)
    out += ["", "**휨**(엉덩이부터 발까지 더한 발의 각 오차 °, 롤/피치/요, E 1.8 GPa · 끝이 덜 잡힌 높은 쪽): 걷기 가운데 값 "
            f"{deg(fb['walk']['p50_hi'])} → **{deg(F['walk']['foot_p50_deg']['hi'])}**, 가장 큰 값 {deg(fb['walk']['peak_hi'])} → **{deg(F['walk']['foot_peak_deg']['hi'])}**"
            f"(단단한 바닥 {deg(fb['walk_stiff']['peak_hi'])} → {deg(F['walk_stiff']['foot_peak_deg']['hi'])}, 밀림 {deg(fb['push']['peak_hi'])} → {deg(F['push']['foot_peak_deg']['hi'])}). "
            "거의 다 요크 판이 롤 토크에 비틀리던 몫이었다 — 옆벽으로 ㄷ자가 되어 1/10 아래로. 휨은 하중에 비례해 되돌아오는 용수철이라 놀이(헛도는 틈)와 성질이 다르다.", "",
            "**바꾼 것**(관절 축 · 링크 길이 · 서보 · 나사 한 가지 · 발바닥 밑면과 윤곽은 그대로):"]
    out += [f"- {NAME_KO[p]}: {CHANGES[p]}" for p in PARTS]
    out += ["- 모든 나사 구멍(접시머리 포함)에서 바깥 가장자리까지 1.5 mm 넘게(가장 작은 곳 1.8 mm) — 전에는 피치 서보 앞 나사 둘이 0.2 mm, 머리 자리가 모서리 밖으로 뚫렸다. "
            "혼 나사 구멍의 가장자리 1.9 → 3.4 mm. 혼 판끼리(가운데 구멍 · 이웃 나사 머리 사이) 살은 혼 무늬 그대로 1.4 mm(요 혼 0.9).",
            "- 귀 · 정강이 옆판을 두껍게(3.2)도 해 보았으나 혼 나사 머리 자리(Ø5)가 생겨 서서 · 거꾸로 뽑을 때 받침이 1.4 · 2 g 늘어 그만두고, 폭과 혼 둘레로 넓혔다.",
            "- 관절 범위: 무릎 0 ~ 82.5° → 0 ~ 80°(접힐 때 두 덩어리의 뒤 모서리가 덜 둥글어 2.5° 일찍 닿는다 — 걷기는 50° 안, 밀림 회복은 범위 끝까지 쓴다). 나머지는 그대로.",
            "", "**방법**(첫 점검에서 고친 셋 — 보강 전 값도 같은 방법으로 다시 셌다): 누름은 누름 강도(45 MPa — 층이 떨어지지 않는다)와, 혼 나사 줄을 가로지르는 단면은 아직 넘어가지 않은 "
            "나사 몫만, 요 혼 하나의 나사 당김은 판이 혼 원판 테두리를 지렛목으로 도는 꼴로. 그 밖은 첫 점검 그대로(층 안 30 · 층 사이 12 MPa, E 1.8~3.0 GPa, 외벽 3줄 · 채움 15 %).",
            "", "**남은 것** — " + remaining(D, pm),
            "", "**못 보는 것** — 구멍 · 모서리의 응력 집중(2~3배일 수 있다), 층이 실제로 얼마나 붙었는지, 크리프 · 피로, 서보 옆의 열(PLA는 55 °C 안팎에서 무르다), 혼 · 나사 자리의 헐거움과 "
            f"죔 마찰(세지 않음), 혼의 재질. 하중은 지금 형상의 시뮬에서 보드에 올린 정책({', '.join(D.get('policy') or ['?'])})으로 잰 것이다. 유한 요소 해석도 시험도 아니다 — 시험 출력으로 귀 · 나사 자리를 한 번 눌러 볼 것.", ""]
    return "\n".join(out) + "\n"


def remaining(D, pm) -> str:
    """'남은 것' 문단: 알려진 목표 아래(KNOWN_SHORT) · 넘어진 밀림(205) · 딱딱한 바닥의 넘어짐 — 숫자는 모두 D에서."""
    short = shortfalls(D)
    parts = []
    for (part, label, mode), why in KNOWN_SHORT.items():
        vals = [(g, v) for (p_, w, g, v, _need, known) in short if known and p_ == part and w == f"{label} {mode}"]
        if vals:
            parts.append(f"{'①②③④⑤'[len(parts)]} {NAME_KO[part]} {label}의 {MODE_KO[mode]}: " + " · ".join(f"{TARGET_KO[g]} {_fmt(v)}" for g, v in vals) + f". {why}.")
    text = "목표 아래(알려진 것) — " + " ".join(parts) if parts else "목표 아래는 없다."
    runs = (D["loads"].get("push050") or {}).get("runs") or []
    fell = [r["run"] for r in runs if r.get("fell")]
    if fell:
        worst = min(((s_["sf"].get("fall_tc5"), f"{NAME_KO[s_['part']]} 단면 {s_['label']}") for s_ in D["sections"]
                     if not s_["walls_only"] and str(s_["worst_run"].get("fall_tc5", "")).startswith("push050_") and s_["sf"].get("fall_tc5") is not None), default=None)
        text += (f" 밀림 {len(runs)}번 가운데 버티다 넘어진 {len(fell)}번({', '.join(fell)})은 넘어짐으로 셌다(스스로 정한 것 205) — 학습한 접촉이면 20 ms, 단단한 바닥이면 5 ms 넘어짐과 같은 묶음."
                 + (f" 단단한 바닥에서 넘어진 밀림이 가장 센 곳은 {worst[1]} {_fmt(worst[0])}(엇걸어 디딘 발이 다른 발에 부딪히는 때 — 넘어지기 전, 서보에 힘이 들어가 있을 때의 일이다. 접촉의 단단함은 바닥과 발 – 발에 같은 값을 쓰므로 학습한 접촉(20 ms)의 값은 발끼리의 부딪힘까지 무르게 본 것이고, 실제로는 매트 위에서도 발끼리는 단단하다 — 세게 옆으로 미는 시험은 고관절 요크 여분을 두고 한다, 스스로 정한 것 207)." if worst else ""))
    low = [f"{NAME_KO[p_]} {_fmt(pm[p_]['fall_tc5'][0])} · {_fmt(pm[p_]['fall_tc2'][0])}" for p_ in PARTS if min(pm[p_]["fall_tc5"][0], pm[p_]["fall_tc2"][0]) < 1.0]
    if low:
        text += f" 넘어짐 5 · 2 ms(딱딱한 바닥에 그대로 부딪힘)에서 1 아래인 부품 — {', '.join(low)}. 남은 위험이다(처음 시험은 매트 위에서, 붙들고)."
    return text


def doc_page(D) -> str:
    """docs/reports/v2_strength.md: 머리말 + report(D) + 그림 + 다시 만드는 법."""
    head = ("# v2 다리 출력물의 강도 · 휨(2026-12-10)\n\n"
            "> `python -m sim.v2.loads` → `python -m cad.v2.strength`가 쓴다(손으로 고치지 않는다). 숫자는 `hardware/cad/v2/strength.json`. "
            "**단면으로 하는 어림이다 — 유한 요소 해석도 실물 시험도 아니다.** 결정: `docs/DECISIONS.md` 스스로 정한 것 200 · 202.\n\n")
    tail = ("\n\n![단면마다의 안전율](v2_strength/sections.png)\n\n"
            "## 다시 만드는 법\n\n| 할 일 | 명령 |\n| --- | --- |\n"
            "| 하중(시뮬, CPU 1분 — 보드의 정책 `software/sim/v2/policy`와 시뮬 모델 `model_cad.json`을 쓴다) | `python -m sim.v2.loads` |\n"
            "| 단면 · 응력 · 나사 · 휨 → strength.json · 이 문서 | `python -m cad.v2.strength` |\n"
            "| 시험(목표 · 나사 구멍 가장자리 1.5 mm · 손 계산과 대조) | `python -m pytest -q tests/test_v2_strength.py` |\n")
    body = report(D)
    body = body.split("\n", 1)[1] if body.startswith("## ") else body      # 첫 머리(## …)는 문서 제목이 대신한다
    return head + body.lstrip("\n") + tail


def _json_default(o):
    if hasattr(o, "item"):
        return o.item()
    if hasattr(o, "tolist"):
        return o.tolist()
    return str(o)


def main(argv=None):
    P = load()
    D, rows, screws = run(P)
    from cad.v2 import robot
    D["mass_g"] = {n: robot.sliced().get(n, {}).get("g") for n in PARTS}               # 슬라이서 무게(print_mass.json — python -m cad.v2.slice)
    D["targets"] = {"sf": TARGETS, "flex_deg": FLEX_TARGET, "short": [list(x) for x in shortfalls(D)], "flex": flex_status(D),
                    "known_short": {" / ".join(k): v for k, v in KNOWN_SHORT.items()}}
    D["hole_edges"] = hole_edges(P)
    JSON.write_text(json.dumps(D, indent=1, ensure_ascii=False, default=_json_default), encoding="utf-8")
    print(JSON)
    print(figure(P, D, rows, OUT / "sections.png"))
    (OUT / "report.md").write_text(report(D), encoding="utf-8")
    print(OUT / "report.md")
    import shutil
    DOC_FIG.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(OUT / "sections.png", DOC_FIG)
    DOC.write_text(doc_page(D), encoding="utf-8")
    print(DOC)
    print("\n가장 약한 곳(안전율 / 필요, 괄호 = 무른 접촉만):")
    for c in D["places"][:15]:
        print(f"  {c['sf']:5.2g} / {c['need']:g} ({_fmt(c.get('sf_soft'))})  [{GROUP_KO[c['group']]}] {c['what']} ({c['layer']})")


if __name__ == "__main__":
    main()
