"""W2 학습용 모델: 5-1 최종 MJCF(sim/mjcf/robot_stage3_xmc.xml)에서 몸마다 질량·관성만 뽑고 접촉을 단순하게 바꾼 MJCF를 만든다.

    python -m sim.walk.rl_model          # → sim/mjcf/robot_walk_flat.xml, robot_walk_rocker.xml (생성 파일 — 손으로 고치지 않는다)

문서 'MuJoCo RL 설계': 학습용은 접촉을 단순화(발은 뒤꿈치·가운데·앞꿈치 3조각, 다리 자기충돌만). 판정 모델은 평가에만 쓴다.
- 질량·관성: 설계 MJCF의 형상 900여 개를 컴파일한 값(몸마다 질량, 무게중심, 주축 관성)을 <inertial>로 그대로 옮긴다 → 같은 동역학, 형상은 수십 개.
- 발(flat): 발판(100 × 60 mm)을 길이 방향 3조각 상자로. 뒤꿈치 안쪽 홈(4.5 mm)은 뒤꿈치 조각을 둘로 나눠 그대로 둔다.
- 발(rocker): 굴림 발바닥 후보 — 가운데 평평한 상자(발목 기준 x_heel ~ x_toe) + 뒤·앞에 반지름 r인 호를 얇은 상자 조각으로 이어 발판 끝까지.
  값은 params/walk.yaml rl.rocker(문서 '굴러 넘는 점 29 mm'·'반지름 0.3 L').
- 다리 자기충돌: 판정 모델(설계 형상 전부)의 다리 형상 가운데 걷는 범위 자세에서 반대쪽 다리에 닿을 수 있는 것만 골라 그대로 옮긴다
  (`python -m sim.walk.rl_model legcol` → sim/walk/rl/leg_col.json). 반대쪽 다리의 것과만 닿는다(contype·conaffinity 비트).
  처음에는 허벅지·정강이 캡슐 + 발판 상자였는데, 고관절 롤 링크 뒤쪽·발목 서보를 빠뜨려 정책이 발끝을 벌리고 걸었고 판정 모델에서는 두 다리가
  걸음의 44% 동안 닿았다(2026-11-15).
- 바닥·조명은 넣지 않는다(학습 환경이 지형을 놓는다). 구동기도 넣지 않는다(학습 환경의 서보 법칙이 모터를 단다).
"""
from __future__ import annotations

import json
import math
import re

import mujoco
import numpy as np

from cad import ROOT
from sim import walk

SRC = ROOT / "software" / "sim" / "mjcf"
SIDES = ("l", "r")
# 접촉 비트: 바닥 1, 왼다리 2, 오른다리 4. 발·다리 형상은 바닥(1)과 반대쪽 다리와만 닿는다.
LEG_BITS = {"l": (2, 1 | 4), "r": (4, 1 | 2)}


LEG_COL = ROOT / "software" / "sim" / "walk" / "rl" / "leg_col.json"      # 반대쪽 다리에 닿을 수 있는 형상 이름(생성 파일)
LEG_PARTS = ("hip", "thigh", "shin", "ankle", "foot")
GEOM_KIND = {int(mujoco.mjtGeom.mjGEOM_BOX): ("box", 3), int(mujoco.mjtGeom.mjGEOM_CYLINDER): ("cylinder", 2), int(mujoco.mjtGeom.mjGEOM_CAPSULE): ("capsule", 2),
             int(mujoco.mjtGeom.mjGEOM_SPHERE): ("sphere", 1)}
FEET = ("flat", "rocker", "toe")          # 발 종류: 평발(지금), 굴림 발(뒤꿈치·앞꿈치 호), 앞꿈치만 굴림
# 실제 발판에 맞춘 굴림 발바닥(params/walk.yaml rl.soles — 관문 G1 뒤 발판 CAD, 2026-11-17): 발판 윤곽(뒤꿈치 홈·안쪽 둥근 모서리·앞 받침판)을 따르는 모양. 발 간격은 83 mm뿐
SOLES = tuple((walk.cfg()["rl"].get("soles") or {}))
PLATE = "plate"                           # 설계 발판 그대로(params/robot.yaml foot_parts.rocker — v0.18 굴림 발판). 굴림 값이 없는 설계(평발)에서는 이 종류가 없다


def own_kind() -> str:
    """설계 그대로의 발 종류: 굴림 발판이면 'plate', 평발이면 'flat'. 그 밖의 종류는 설계 모델에서 바닥 접촉 형상만 바꾼 후보다."""
    from cad.parts.leg import rocker
    return PLATE if rocker(walk.robot_params()) is not None else "flat"


VARIANTS = tuple(f"{k}{s}" for s in ("", "66") for k in FEET) + SOLES + ((PLATE,) if own_kind() == PLATE else ())   # 뒤에 66이 붙으면 발 간격 66 mm 후보(문서 '발 간격')


def _f(v) -> str:
    return " ".join(f"{float(x):.7g}" for x in np.atleast_1d(v))


def split_variant(variant: str) -> tuple:
    """'rocker66' → ('rocker', 66.0), 'flat' → ('flat', None). 설계 발판도 발판을 옮긴 판이 있다('plate66' — 발 간격 후보의 판정 모델이 그 위에 만들어진다)."""
    if variant in SOLES:
        return variant, None
    mo = re.fullmatch(rf"(flat|rocker|toe|{PLATE})(\d+)?", variant)
    if not mo:
        raise ValueError(variant)
    return mo.group(1), (float(mo.group(2)) if mo.group(2) else None)


def shift_foot_y(txt: str, dy_left: float, z_max: float = -0.030, pads_only: bool = False) -> str:
    """MJCF 글자에서 발판 높이(z < z_max)의 발 형상·자리표('{l|r}_foot__…', '…_foot_pad__…')를 옆으로 옮긴다 — 왼발 dy_left, 오른발은 반대.
    pads_only: 판정 모델이 나중에 더하는 발바닥 패드 형상('…_foot_pad__…')만."""
    def rep(mo):
        x, y, z = (float(v) for v in mo.group(3, 4, 5))
        if z >= z_max:
            return mo.group(0)
        y += dy_left if mo.group(2) == "l" else -dy_left
        return f"{mo.group(1)}{x:.9g} {y:.9g} {z:.9g}{mo.group(6)}"
    name = "_foot_pad__" if pads_only else "_foot(?:_pad)?__"
    return re.sub(rf'(<(?:geom|site) name="([lr]){name}[^"]*"[^>]*?pos=")([-\d.e]+) ([-\d.e]+) ([-\d.e]+)(")', rep, txt)


def foot_shift(spacing: float) -> float:
    """발 간격 spacing(mm)이 되게 왼발 발판을 옆으로 옮길 거리(m, 발 좌표 y — 음수면 안쪽)."""
    from sim.walk.record import sole_rect
    m = mujoco.MjModel.from_xml_path(str(design_xml(None)))
    _x0, _x1, y0, y1, _z = sole_rect(m, "l")
    hip = float(m.body_pos[m.body("l_hip_yaw_link").id][1])               # 고관절 간격의 절반
    return (spacing / 2000.0 - hip) - (y0 + y1) / 2


def design_xml(spacing: float | None = None):
    """설계 MJCF(5-1 최종, 서보 구성 R3)의 경로. spacing(mm)을 주면 발판을 옆으로 옮겨 두 발 중심 거리를 그 값으로 한 판을 out/sim에 만든다
    (문서 하드웨어 후보 '발 간격 83 → 66 mm' — 발판만 옮긴다, 고관절 간격은 그대로)."""
    C = walk.cfg()
    P = walk.robot_params()
    src = SRC / f"robot_stage3_{P.stage3.options[C['robot']['option']].variant}.xml"
    if spacing is None:
        return src
    txt = shift_foot_y(src.read_text(encoding="utf-8"), foot_shift(spacing))
    dst = ROOT / "out" / "sim" / f"{src.stem}_s{spacing:.0f}.xml"
    dst.parent.mkdir(parents=True, exist_ok=True)
    if not dst.exists() or dst.read_text(encoding="utf-8") != txt:
        dst.write_text(txt, encoding="utf-8")
    return dst


def plate_marks(side: str, yc: float) -> tuple:
    """발판 윤곽에서 접촉 조각을 놓는 데 쓰는 값(발 좌표 m): (뒤꿈치 홈의 앞 끝 x, 홈 밖 바깥 띠의 y 범위 두 값) — params에서 읽는다
    (설계 모델의 접촉 형상 이름에 기대지 않는다 — 굴림 발판 설계에서는 그 형상이 호 조각이다).
    yc: 지금 모델에서 발판의 y 가운데. 발판을 옮긴 판(발 간격 후보)이면 params와 다르므로 그만큼 옮겨 준다."""
    from cad.parts.leg import sole_x
    P = walk.robot_params()
    _x0, xm, _x1 = sole_x(P)
    sy = 1.0 if side == "l" else -1.0
    edge = float(P.foot.offset_out) + float(P.foot.size[1]) / 2          # 바깥 가장자리(발목 롤 축 기준 mm)
    lo, hi = sorted((sy * float(P.foot_parts.heel_notch.y_out) / 1000.0, sy * edge / 1000.0))
    dy = yc - sy * float(P.foot.offset_out) / 1000.0
    return xm / 1000.0, lo + dy, hi + dy


def sole_shape(variant: str) -> dict:
    """굴림 발바닥 값(params/robot.yaml foot_parts.rocker와 같은 열쇠, mm): 'plate' = 설계 발판, 그 밖 = params/walk.yaml rl.soles의 후보(파일에는 m로 적혀 있다)."""
    C = walk.cfg()["rl"]
    if variant == PLATE:
        from cad.parts.leg import rocker
        R = rocker(walk.robot_params())
        return {"flat": [float(v) for v in R.flat], **{k: (None if R.get(k) is None else float(R[k])) for k in ("heel_r", "toe_r", "toe_end", "tip_h", "strip_h", "strip_h_end", "seg_deg", "tail_deg")}}
    S = C["soles"][variant]
    mm = lambda v: None if v is None else 1000.0 * float(v)
    return {"flat": [mm(S["x_heel"]), mm(S["x_toe"])], "heel_r": mm(S["heel_r"]), "toe_r": mm(S["toe_r"]), "toe_end": mm(S["toe_end"]), "tip_h": mm(S.get("tip_h")),
            "strip_h": mm(S.get("strip_h")), "strip_h_end": mm(S.get("strip_h_end")), "seg_deg": float(C["rocker"]["seg_deg"]), "tail_deg": float(C["sole_tail_deg"])}


def foot_geoms(m, side: str, variant: str, shape: str = "ball") -> list:
    """발 접촉 형상(발 좌표). [(이름, 종류, 속성 사전)].
    shape="ball"(학습용): 발바닥 면 위의 작은 공 격자(옆 3줄) — 높이장 바닥(요철)과는 공이라야 접촉이 제대로 잡힌다(상자–높이장은 조각마다 접촉점이
    하나뿐이라 서 있기도 불안정했다). 이름은 뒤꿈치(heel)·가운데(mid)·앞꿈치(toe) 조각으로 묶인다. 두 발끼리·반대쪽 다리와는 발판 상자(col) 하나가 닿는다.
    shape="box": 얇은 상자 조각(평지에서만 — 판정 모델에 굴림 발을 붙일 때)."""
    C = walk.cfg()["rl"]
    from sim.walk.record import sole_rect
    x0, x1, y0, y1, z = sole_rect(m, side)
    t = C["sole_t"]
    yc, hy = (y0 + y1) / 2, (y1 - y0) / 2
    ct, ca = LEG_BITS[side]
    out = []
    rb = C["ball_r"]
    cols = [y0 + rb, yc, y1 - rb]

    def box(name, xa, xb, ya=None, yb=None):
        ya, yb = (y0, y1) if ya is None else (ya, yb)
        out.append((f"{side}_foot_{name}", "box", {"pos": _f([(xa + xb) / 2, (ya + yb) / 2, z + t / 2]), "size": _f([(xb - xa) / 2, (yb - ya) / 2, t / 2])}))

    def ball_row(name, x, zc, xs=None):
        for c, y in enumerate(cols):
            out.append((f"{side}_foot_{name}{'abc'[c]}", "sphere", {"pos": _f([x if xs is None else xs[c], y, zc]), "size": _f([rb])}))
    if variant == "flat":
        xm, sy0, sy1 = plate_marks(side, yc)                      # 뒤꿈치 홈의 앞 끝(앞 큰 판의 뒤 끝), 홈 밖 바깥 띠
        third = (x1 - x0) / 3
        if shape == "box":
            box("heel", xm, x0 + third)
            box("heel_strip", x0, xm, sy0, sy1)
            box("mid", x0 + third, x0 + 2 * third)
            box("toe", x0 + 2 * third, x1)
        else:
            xs = np.linspace(x0 + rb, x1 - rb, 5)                  # 길이 방향 5줄: 뒤꿈치 2 · 가운데 1 · 앞꿈치 2
            for k, (name, x) in enumerate(zip(("heel1", "heel2", "mid1", "toe1", "toe2"), xs)):
                first = [x if sy0 <= y <= sy1 else xm + rb for y in cols] if k == 0 else None   # 맨 뒷줄: 뒤꿈치 홈이 있는 쪽은 홈 앞에서
                ball_row(name, x, z + rb, first)
    elif variant in ("rocker", "toe"):
        # 굴림 호: 상자 판은 얇은 상자 조각(각 seg_deg)으로 잇는다 — 눕힌 캡슐은 옆 끝이 둥글게 불룩해 두 발이 서로 겹친다. 공 판은 호 위에 공 줄을 놓는다.
        # 'toe' = 앞꿈치만 굴림: 뒤꿈치 끝부터 굴림 점(x_toe)까지 평평하고 앞꿈치만 호.
        r = C["rocker"]
        R, dphi = r["r"], math.radians(r["seg_deg"])
        arcs = (("heel", r["x_heel"], -1.0, x0), ("toe", r["x_toe"], 1.0, x1)) if variant == "rocker" else (("toe", r["x_toe"], 1.0, x1),)
        if variant == "rocker":
            if shape == "box":
                box("mid", r["x_heel"], r["x_toe"])
            else:
                for k, x in enumerate((r["x_heel"], (r["x_heel"] + r["x_toe"]) / 2, r["x_toe"])):
                    ball_row(f"mid{k + 1}", x, z + rb)
        else:
            xm, sy0, sy1 = plate_marks(side, yc)
            if shape == "box":
                box("mid", xm, r["x_toe"])
                box("heel_strip", x0, xm, sy0, sy1)
            else:
                xs = np.linspace(x0 + rb, r["x_toe"], 4)           # 평평한 부분 4줄: 뒤꿈치 2 · 가운데 2
                for k, (name, x) in enumerate(zip(("heel1", "heel2", "mid1", "mid2"), xs)):
                    first = [x if sy0 <= y <= sy1 else xm + rb for y in cols] if k == 0 else None
                    ball_row(name, x, z + rb, first)
        # 상자 조각의 끝: 발판 끝에서 자른다(box_overrun 거짓 — 기본). 참이면 조각을 seg_deg 단위로 올림해 마지막 조각이 발판 끝을 넘는다 —
        # W2·W3 평가(2026-11-17 전)가 그랬다: 뒤꿈치 호 20.3°가 30°까지 가서 발판 끝(−38 mm)보다 8 mm 뒤(−46 mm)까지 접촉 형상이 있었다(오류. 학습용 공 줄은 발판 끝에서 멈춘다)
        overrun = bool(r.get("box_overrun", False))
        for name, xp, sg, end in arcs:
            phi_max = math.asin(min(abs(end - xp) / R, 0.95))
            n = max(1, int(math.ceil(phi_max / dphi - 1e-9))) if shape == "box" else max(1, int(round(phi_max / dphi)))
            edges = [min(k * dphi, phi_max) if not overrun else k * dphi for k in range(n + 1)]
            if shape == "box" and not overrun and n > 1 and edges[-1] - edges[-2] < math.radians(2.0):     # 끝에 남는 2° 못 되는 조각은 앞 조각에 붙인다
                edges = edges[:-2] + [edges[-1]]
                n -= 1
            for k in range(n):
                arc = lambda a_: np.array([xp + sg * R * math.sin(a_), 0.0, z + R * (1 - math.cos(a_))])   # 호 위의 점
                if shape == "box":
                    a0, a1 = edges[k], edges[k + 1]
                    phi = 0.5 * (a0 + a1)
                    pt = 0.5 * (arc(a0) + arc(a1))                                                     # 현의 가운데(조각 두 끝이 호 위 — 평평한 면보다 내려오지 않는다)
                    nrm = np.array([sg * math.sin(phi), 0.0, -math.cos(phi)])                          # 바깥(아래) 법선
                    ctr = pt - nrm * t / 2
                    ang = -sg * phi                                                                     # y축 회전: 앞꿈치 조각은 앞이 들리고 뒤꿈치 조각은 뒤가 들린다
                    out.append((f"{side}_foot_{name}{k + 1}", "box", {"pos": _f([ctr[0], yc, ctr[2]]), "quat": _f([math.cos(ang / 2), 0, math.sin(ang / 2), 0]),
                                                                      "size": _f([R * math.sin((a1 - a0) / 2), hy, t / 2])}))
                else:
                    phi = phi_max * (k + 1) / n                                                         # 호 위 약 10°마다 한 줄, 마지막 줄은 발판 끝
                    nrm = np.array([sg * math.sin(phi), 0.0, -math.cos(phi)])
                    ctr = arc(phi) - nrm * rb                                                           # 공의 아랫면이 호에 닿게
                    ball_row(f"{name}{k + 1}", ctr[0], ctr[2])
    elif variant in SOLES or variant == PLATE:
        # 실제 발판에 맞춘 굴림 발바닥(rl.soles의 후보, 또는 설계 발판 'plate'): 접촉면이 발판 윤곽을 따른다.
        # - 뒤꿈치: 접촉 호(반지름 heel_r)는 뒤꿈치 홈의 앞 끝(안쪽 발판의 뒤 끝)에서 폭 전체에 고르게 끝난다. 홈 밖 바깥 띠는 높이 strip_h의 맨 출력물이라 평소에는 닿지 않는다.
        # - 앞꿈치: 접촉 호(반지름 toe_r)는 toe_end까지(발판 살이 남는 자리). 그 앞 발판 끝까지는 높이 tip_h의 맨 출력물 끝(앞 받침판 아래 — 깎을 수 없다).
        # - 안쪽 앞뒤 모서리는 둥글다(params foot.inner_corner_r) — 그 자리의 조각은 안쪽 끝을 들인다.
        # 상자 판(판정 모델)은 CAD와 같은 함수(cad.parts.leg.sole_pieces — 설계 모델의 접촉 조각과 같다), 공 판(학습용)은 같은 호 위에 공 줄을 놓는다.
        Pm = walk.robot_params()
        Rmm = sole_shape(variant)
        sgn = 1.0 if side == "l" else -1.0
        dy = yc - sgn * float(Pm.foot.offset_out) / 1000.0                              # 발판을 옮긴 판이면 그만큼
        if shape == "box":
            from cad.parts.leg import piece_box, sole_pieces
            for pc in sole_pieces(Pm, Rmm):
                (cx, cy, cz), half, ang = piece_box(pc, t * 1000.0)
                a = {"pos": _f([cx / 1000.0, sgn * cy / 1000.0 + dy, z + cz / 1000.0]), "size": _f([h / 1000.0 for h in half])}
                if ang:
                    a["quat"] = _f([math.cos(ang / 2), 0, math.sin(ang / 2), 0])
                nm = {"mid": "mid", "tip": "toetip", "strip": "heelstrip"}.get(pc["part"]) or f"{pc['part']}{pc['k']}"   # 이름: 앞 끝은 toe…, 바깥 띠는 heel… 묶음에 든다
                out.append((f"{side}_foot_{nm}", "box", a))
        else:
            S = {"x_heel": Rmm["flat"][0] / 1000.0, "x_toe": Rmm["flat"][1] / 1000.0, **{k: (None if Rmm[k] is None else Rmm[k] / 1000.0) for k in ("heel_r", "toe_r", "toe_end", "tip_h", "strip_h")}}
            xm, sy0, sy1 = plate_marks(side, yc)                                        # 뒤꿈치 홈의 앞 끝, 홈 밖 바깥 띠
            inner_lo = 0.5 * (sy0 + sy1) > yc                                              # 바깥 띠가 y가 큰 쪽이면 안쪽 가장자리는 y0
            rc, wid = float(Pm.foot.inner_corner_r) / 1000.0, y1 - y0
            dphi = math.radians(Rmm["seg_deg"])

            def u_min(x):                                                                   # 그 x에서 안쪽 가장자리가 들어간 거리(둥근 모서리)
                dx = max((xm + rc) - x, x - (x1 - rc), 0.0)
                return rc - math.sqrt(max(rc * rc - dx * dx, 0.0)) if dx < rc else rc
            yof = (lambda u: y0 + u) if inner_lo else (lambda u: y1 - u)                    # 안쪽 가장자리에서 u만큼 들어간 자리의 y

            def balls(name, x, zc, u_lo=None, u_hi=None):                                   # 공 한 줄(안쪽·가운데·바깥) — 안쪽 공은 둥근 모서리 안으로
                lo = (u_min(x) if u_lo is None else u_lo) + rb
                hi = (wid if u_hi is None else u_hi) - rb
                for c_, u in enumerate((lo, 0.5 * (lo + hi), hi)):
                    out.append((f"{side}_foot_{name}{'abc'[c_]}", "sphere", {"pos": _f([x, yof(u), zc]), "size": _f([rb])}))
            xa, xb = float(S["x_heel"]), float(S["x_toe"])
            for k, x in enumerate((xa, (xa + xb) / 2, xb)):
                balls(f"mid{k + 1}", x, z + rb)
            for name, xp, sg, R, end in (("heel", xa, -1.0, float(S["heel_r"]), xm), ("toe", xb, 1.0, float(S["toe_r"]), float(S["toe_end"]))):
                phi_max = math.asin(min(abs(end - xp) / R, 0.95))
                arc = lambda a_, xp=xp, sg=sg, R=R: np.array([xp + sg * R * math.sin(a_), z + R * (1 - math.cos(a_))])
                n = max(1, int(round(phi_max / dphi)))
                for k in range(n):
                    phi = phi_max * (k + 1) / n
                    nrm = np.array([sg * math.sin(phi), -math.cos(phi)])
                    ctr = arc(phi) - nrm * rb
                    balls(f"{name}{k + 1}", float(ctr[0]), float(ctr[1]))
            tip_h, strip_h = S.get("tip_h"), S.get("strip_h")
            if tip_h is not None and float(S["toe_end"]) < x1 - 1e-6:                       # 앞 끝의 맨 출력물(이름은 toe로 시작 — 앞꿈치 접촉 묶음에 든다)
                balls("toetip", x1 - rb, z + float(tip_h) + rb)
            if strip_h is not None and xm > x0 + 1e-6:                                      # 뒤꿈치 홈 밖 바깥 띠의 맨 출력물(이름은 heel로 시작)
                u0, u1 = sorted((abs(sy0 - (y0 if inner_lo else y1)), abs(sy1 - (y0 if inner_lo else y1))))
                from cad.parts.leg import strip_height
                hb = strip_height(Pm, 1000.0 * (x0 + rb), Rmm) / 1000.0                    # 공 자리의 띠 높이(뒤 끝을 더 띄운 모양이면 기울어 있다 — 기울기가 작아 공 아랫면을 그 높이에 둔다)
                balls("heelstrip", x0 + rb, z + hb + rb, u_lo=u0, u_hi=u1)
    else:
        raise ValueError(variant)
    attr = {"contype": str(ct), "conaffinity": str(ca), "condim": "3", "friction": _f([C["friction"], 0.02, 0.002]), "priority": "1", "group": "3"}
    if shape == "ball":                                           # 공은 바닥과만. 반대쪽 발·다리와는 leg_geoms의 형상(판정 모델에서 옮긴 것)이 닿는다
        attr.update({"contype": "0", "conaffinity": "1"})
    return [(n, k, {**a, **attr}) for n, k, a in out]


def leg_col() -> list:
    """반대쪽 다리에 닿을 수 있는 형상의 이름(왼·오른 접두어 없이) — 생성 파일 sim/walk/rl/leg_col.json."""
    return list(json.loads(LEG_COL.read_text(encoding="utf-8"))["geoms"]) if LEG_COL.exists() else []


def judge_model(spacing: float | None = None):
    """판정 모델(설계 그대로의 발, 그 발 간격) — 다리끼리 닿는 형상을 여기서 옮긴다."""
    from sim.walk import w2
    return mujoco.MjModel.from_xml_path(w2.judge_xml(w2.base_name(spacing)))


def leg_geoms(mj, body: str) -> list:
    """다리 자기충돌 형상(몸 좌표): 판정 모델 mj의 형상 가운데 leg_col()에 있는 것을 그대로(종류·자리·크기) 옮긴다. 반대쪽 다리의 것과만 닿는다."""
    if body[:2] not in ("l_", "r_") or not any(k in body for k in LEG_PARTS):
        return []
    C = walk.cfg()["rl"]
    side = body[0]
    ct, ca = LEG_BITS[side]
    b = mj.body(body).id
    out = []
    for nm in leg_col():
        g = mujoco.mj_name2id(mj, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_{nm}")
        if g < 0 or mj.geom_bodyid[g] != b:
            continue
        kind, n = GEOM_KIND[int(mj.geom_type[g])]
        out.append((f"{side}_col_{nm}", kind, {"pos": _f(mj.geom_pos[g]), "quat": _f(mj.geom_quat[g]), "size": _f(mj.geom_size[g][:n]),
                                               "contype": str(ct), "conaffinity": str(ca & ~1), "condim": "3", "friction": _f([C["self_friction"], 0.02, 0.002]),
                                               "group": "3"}))
    return out


def leg_side(m) -> np.ndarray:
    """geom마다 1 = 왼다리, 2 = 오른다리, 0 = 그 밖."""
    out = np.zeros(m.ngeom, dtype=int)
    for g in range(m.ngeom):
        b = m.body(m.geom_bodyid[g]).name or "  "
        if any(k in b for k in LEG_PARTS):
            out[g] = {"l_": 1, "r_": 2}.get(b[:2], 0)
    return out


def leg_poses(m, n: int, seed: int) -> np.ndarray:
    """걷는 범위의 무작위 다리 자세 n개(qpos 배열). 범위는 params/walk.yaml rl.leg_col.ranges_deg(왼다리 기준 — 오른다리는 롤·요 부호가 반대)."""
    R = walk.cfg()["rl"]["leg_col"]["ranges_deg"]
    rng = np.random.default_rng(seed)
    Q = np.tile(m.qpos0, (n, 1))
    Q[:, 2] = 0.5                                          # 바닥에서 띄운다(다리끼리만 본다)
    for j, (lo, hi) in R.items():
        a, b = np.radians(rng.uniform(lo, hi, (2, n)))
        Q[:, m.jnt_qposadr[m.joint(f"l_{j}").id]] = a
        Q[:, m.jnt_qposadr[m.joint(f"r_{j}").id]] = -b if j in ("hip_yaw", "hip_roll", "ankle_roll") else b
    return Q


def leg_overlaps(m, Q, legs_only: bool = True) -> list:
    """자세마다 왼다리와 오른다리가 겹친 형상 쌍 [(깊이 m, 이름 a, 이름 b), ...](이름은 왼·오른 접두어 없이, '_col_' 표시도 뺀다)."""
    m = m if not legs_only else _legs_only(m)
    d = mujoco.MjData(m)
    side = leg_side(m)
    base = lambda g: re.sub(r"^[lr]_(col_)?", "", m.geom(g).name)
    out = []
    for q in Q:
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_collision(m, d)
        pp = []
        for i in range(d.ncon):
            c = d.contact[i]
            if side[c.geom1] * side[c.geom2] == 2 and c.dist < 0:
                pp.append((-float(c.dist), base(c.geom1), base(c.geom2)))
        out.append(pp)
    return out


def _legs_only(m):
    """다리 말고는 충돌을 끈 사본(자세 훑기를 빠르게)."""
    import copy
    m = copy.copy(m)
    side = leg_side(m)
    m.geom_contype[side == 0] = 0
    m.geom_conaffinity[side == 0] = 0
    return m


def leg_col_select() -> dict:
    """반대쪽 다리에 닿을 수 있는 형상 고르기 → sim/walk/rl/leg_col.json.
    판정 모델(발 간격 둘)에서 걷는 범위의 무작위 자세를 훑어 두 다리가 겹치는 형상 쌍을 모으고, 가장 많은 자세를 덮는 쌍부터 차례로 넣는다(탐욕).
    깊이 depth_mm 넘게 겹치는데 고른 형상끼리는 안 겹치는 자세가 miss_ratio 아래로 줄면 멈춘다. 학습용 모델은 고른 형상을 그대로 옮기므로
    '학습용에서 닿으면 판정 모델에서도 닿는다'는 저절로 성립한다."""
    C = walk.cfg()["rl"]["leg_col"]
    depth = C["depth_mm"] / 1000.0
    poses, stat = [], {}
    for sp in sorted({split_variant(v)[1] for v in VARIANTS}, key=lambda x: x or 0.0):      # 지금 발 간격(None)과 후보(66 mm)
        mj = judge_model(sp)
        pp = [p for p in leg_overlaps(mj, leg_poses(mj, int(C["poses"]), int(C["seed"]))) if p]
        stat["83" if sp is None else f"{sp:.0f}"] = len(pp)
        poses += pp
    S: set = set()
    covered = lambda pp: any(a in S and b in S for _d, a, b in pp)
    deep = [pp for pp in poses if max(x[0] for x in pp) > depth]
    while True:
        unc = [pp for pp in deep if not covered(pp)]
        if len(unc) <= C["miss_ratio"] * len(deep):
            break
        gain: dict = {}
        for pp in unc:
            for key in {tuple(sorted({a, b})) for _d, a, b in pp}:
                gain[key] = gain.get(key, 0) + 1
        key = max(sorted(gain), key=lambda k: gain[k] / max(len(set(k) - S), 0.5))      # 새로 넣을 형상 하나에 덮는 자세가 많은 쌍부터(같으면 이름순)
        S |= set(key)
    unc = [pp for pp in deep if not covered(pp)]
    out = {"geoms": sorted(S), "poses_per_spacing": int(C["poses"]), "seed": int(C["seed"]), "ranges_deg": {k: list(v) for k, v in C["ranges_deg"].items()},
           "overlap_poses": stat, "deeper_than_mm": C["depth_mm"], "deep_overlap_poses": len(deep), "uncovered": len(unc),
           "deepest_uncovered_mm": round(1000 * max((max(x[0] for x in pp) for pp in unc), default=0.0), 2)}
    LEG_COL.write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    return out


BUMPS_HALF = 4.0              # 요철 바닥 높이장의 반 변(m). 평가는 뒤쪽 끝 가까이(BUMPS_START)에서 출발해 앞으로 걷는다
BUMPS_START = -(BUMPS_HALF - 0.5)
BUMPS_EDGE = 0.3              # 가장자리에서 이만큼 안쪽을 넘으면 '바닥 밖으로 나감'(넘어짐으로 세지 않는다)


def bumps_hfield(seed: int) -> tuple:
    """요철 바닥(학습 환경과 같은 꼴 — params/walk.yaml rl.terrain·randomize.floor_mm): (자산 줄, 바닥 줄). 격자점마다 0~2×floor_mm 높이를 0.5 mm 눈금으로
    고르게 뽑고 가운데 높이가 z = 0이 되게 놓는다."""
    C = walk.cfg()
    cell, amp = float(C["rl"]["terrain"]["cell"]), float(C["randomize"]["floor_mm"]) / 1000.0
    half = BUMPS_HALF
    n = int(round(2 * half / cell)) + 1
    rng = np.random.default_rng(seed)
    h = rng.integers(0, int(round(2 * amp / 0.0005)) + 1, size=(n, n)) * 0.0005 / (2 * amp)
    asset = (f'    <hfield name="bumps" nrow="{n}" ncol="{n}" size="{half} {half} {2 * amp} 0.05" elevation="' + " ".join(f"{v:.4g}" for v in h.ravel()) + '"/>')
    floor = (f'    <geom name="floor" type="hfield" hfield="bumps" pos="0 0 {-amp}" friction="{C["rl"]["friction"]} 0.02 0.002" contype="1" conaffinity="1" '
             'rgba="0.85 0.85 0.85 1"/>')
    return asset, floor


def build(variant: str, cpu: bool = False, bumps: int | None = None) -> str:
    """variant = 발 종류(flat·rocker·toe) + 발 간격(없으면 지금 83 mm, '66'이면 66 mm). 예: 'rocker66'.
    cpu=True: 설계 환경의 CPU 시뮬(sim.walk.policy — WalkSim)이 쓰는 판. 같은 몸에 바닥·조명·관절마다 모터를 더한다.
    bumps(씨앗): cpu 판의 바닥을 평지 대신 요철 높이장으로(평가용 — 생성 파일로 두지 않고 out/sim에 쓴다)."""
    C = walk.cfg()
    P = walk.robot_params()
    name_ = variant
    variant, spacing = split_variant(variant)
    m = mujoco.MjModel.from_xml_path(str(design_xml(spacing)))
    mj = judge_model(spacing)                              # 다리끼리 닿는 형상의 원본
    kids = {b: [c for c in range(1, m.nbody) if m.body_parentid[c] == b] for b in range(m.nbody)}
    root = m.body("base_link").id
    phone = m.geom("phone__0")
    src = design_xml(None)
    lines = [f"<!-- 자동 생성 파일 — 손으로 고치지 않는다. python -m sim.walk.rl_model ({name_}) — 원본 {src.name}"
             + (f", 발판을 옮겨 발 간격 {spacing:.0f} mm" if spacing else "") + " -->",
             f'<mujoco model="phone_humanoid_walk_{name_}">',
             '  <compiler angle="radian" autolimits="true"/>',
             f'  <option timestep="{C["rl"]["dt"]}" gravity="0 0 -9.81" integrator="implicitfast"/>']
    if cpu and bumps is not None:
        asset, floor = bumps_hfield(int(bumps))
        lines += ["  <asset>", asset, "  </asset>", "  <worldbody>", floor, '    <light directional="true" pos="0 0 2" dir="-0.3 0.3 -1"/>']
    elif cpu:
        lines += ["  <worldbody>", f'    <geom name="floor" type="plane" size="5 5 0.1" friction="{C["rl"]["friction"]} 0.02 0.002" contype="1" conaffinity="1" '
                  'rgba="0.85 0.85 0.85 1"/>', '    <light directional="true" pos="0 0 2" dir="-0.3 0.3 -1"/>']
    else:
        lines += ["  <worldbody>"]

    def emit(b, ind):
        pad = "  " * ind
        name = m.body(b).name
        lines.append(f'{pad}<body name="{name}" pos="{_f(m.body_pos[b])}" quat="{_f(m.body_quat[b])}">')
        if b == root:
            lines.append(f'{pad}  <freejoint name="root"/>')
        for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]):
            if m.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE:
                continue
            lines.append(f'{pad}  <joint name="{m.joint(j).name}" type="hinge" axis="{_f(m.jnt_axis[j])}" pos="{_f(m.jnt_pos[j])}" '
                         f'range="{_f(m.jnt_range[j])}"/>')
        lines.append(f'{pad}  <inertial pos="{_f(m.body_ipos[b])}" quat="{_f(m.body_iquat[b])}" mass="{m.body_mass[b]:.9g}" '
                     f'diaginertia="{_f(m.body_inertia[b])}"/>')
        for s in range(m.nsite):
            if m.site_bodyid[s] == b:
                lines.append(f'{pad}  <site name="{m.site(s).name}" pos="{_f(m.site_pos[s])}" quat="{_f(m.site_quat[s])}" size="0.004"/>')
        if b == phone.bodyid:
            lines.append(f'{pad}  <site name="phone" pos="{_f(m.geom_pos[phone.id])}" quat="{_f(m.geom_quat[phone.id])}" size="0.004"/>')
            lines.append(f'{pad}  <geom name="phone__0" type="box" pos="{_f(m.geom_pos[phone.id])}" quat="{_f(m.geom_quat[phone.id])}" '
                         f'size="{_f(m.geom_size[phone.id])}" contype="0" conaffinity="0" group="2" mass="0" rgba="0.15 0.15 0.18 1"/>')
        geoms = []
        if name.endswith("_foot"):
            from sim.walk.record import sole_rect
            x0, x1, y0, y1, z = sole_rect(m, name[0])                    # 발판 바깥 범위: 지지 영역의 앞·뒤 끝(낙하 판정 — 포획점이 앞 끝을 넘었는가)
            for sn, xs in (("toe", x1), ("heel", x0)):
                lines.append(f'{pad}  <site name="{name[0]}_{sn}" pos="{_f([xs, (y0 + y1) / 2, z])}" size="0.003"/>')
            geoms += foot_geoms(m, name[0], variant)
        geoms += leg_geoms(mj, name)
        for gname, kind, attr in geoms:
            a = " ".join(f'{k}="{v}"' for k, v in attr.items())
            lines.append(f'{pad}  <geom name="{gname}" type="{kind}" {a} mass="0" rgba="0.55 0.6 0.7 1"/>')
        for c in kids[b]:
            emit(c, ind + 1)
        lines.append(f"{pad}</body>")
    emit(root, 2)
    lines += ["  </worldbody>"]
    if cpu:
        lines += ["  <actuator>"] + [f'    <motor name="{m.actuator(i).name}" joint="{m.actuator(i).name}" ctrlrange="-20 20"/>' for i in range(m.nu)] + ["  </actuator>"]
    lines += ["  <sensor>",
              '    <gyro name="imu_ang_vel" site="imu"/>', '    <velocimeter name="imu_lin_vel" site="imu"/>',
              '    <accelerometer name="imu_acc" site="imu"/>', '    <framequat name="imu_quat" objtype="site" objname="imu"/>',
              '    <gyro name="phone_ang_vel" site="phone"/>', '    <accelerometer name="phone_acc" site="phone"/>',
              '    <subtreecom name="com_pos" body="base_link"/>', '    <subtreelinvel name="com_vel" body="base_link"/>',
              '    <subtreeangmom name="root_angmom" body="base_link"/>']
    if cpu:                                              # 설계 환경 Sim이 읽는 이름(sim/stage3/servo.py imu())
        lines += ['    <gyro name="imu_gyro" site="imu"/>']
    lines += ["  </sensor>", "</mujoco>", ""]
    return "\n".join(lines)


def bumps_xml(variant: str, seed: int = 0) -> str:
    """요철 바닥 CPU 모델 경로(out/sim/robot_walk_<발>_bumps<씨앗>.xml) — 없으면 만든다."""
    p = ROOT / "out" / "sim" / f"robot_walk_{variant}_bumps{seed}.xml"
    txt = build(variant, cpu=True, bumps=seed)
    p.parent.mkdir(parents=True, exist_ok=True)
    if not p.exists() or p.read_text(encoding="utf-8") != txt:
        p.write_text(txt, encoding="utf-8")
    return str(p)


def check(variant: str) -> dict:
    """학습용 모델이 설계 모델과 같은 질량·무게중심·관절을 갖는지."""
    C = walk.cfg()
    P = walk.robot_params()
    a = mujoco.MjModel.from_xml_path(str(design_xml(split_variant(variant)[1])))
    b = mujoco.MjModel.from_xml_path(str(SRC / f"robot_walk_{variant}.xml"))
    da, db = mujoco.MjData(a), mujoco.MjData(b)
    mujoco.mj_forward(a, da)
    mujoco.mj_forward(b, db)
    ra, rb = a.body("base_link").id, b.body("base_link").id
    def full_m(m_, d_):                                  # 관성 행렬(M·e_i를 모아서 — 버전마다 이름이 다른 mj_fullM을 쓰지 않는다)
        out, res = np.zeros((m_.nv, m_.nv)), np.zeros(m_.nv)
        for i in range(m_.nv):
            e = np.zeros(m_.nv)
            e[i] = 1.0
            mujoco.mj_mulM(m_, d_, res, e)
            out[:, i] = res
        return out
    Ma, Mb = full_m(a, da), full_m(b, db)
    arm_a, arm_b = np.diag(a.dof_armature), np.diag(b.dof_armature)
    return {"mass": (float(a.body_subtreemass[ra]), float(b.body_subtreemass[rb])),
            "com_diff_mm": float(np.abs(da.subtree_com[ra] - db.subtree_com[rb]).max() * 1000),
            "inertia_diff": float(np.abs((Ma - arm_a) - (Mb - arm_b)).max()),
            "nq": (a.nq, b.nq), "ngeom": (a.ngeom, b.ngeom),
            "joints": [a.joint(j).name for j in range(a.njnt)] == [b.joint(j).name for j in range(b.njnt)]}


def table() -> dict:
    """학습 환경(.venv-rl — 설계 코드를 들이지 않는다)이 읽는 값 표: 관절 순서, 서보 구성마다 묶음마다 법칙 값(판정 전압), 기본 자세, 명령 범위.
    서보 값은 sim.walk.servo.kind_values에서만 나온다(한 곳). 전압이 달라지면 토크 값(kp·cap·tau_wmax·brake)과 속도 값(w_cap·w_max)을 전압 비로 곱한다."""
    from sim.stage3.scenarios import stand_pose
    from sim.stage3.servo import current_limit_nm, option_kinds
    from sim.walk import servo as S
    from sim.walk.record import sole_rect
    C = walk.cfg()
    P = walk.robot_params()
    V = float(C["robot"]["volts"])
    m = mujoco.MjModel.from_xml_path(str(SRC / f"robot_walk_{own_kind()}.xml"))
    joints = [m.joint(j).name for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
    st = stand_pose(P)
    out = {"volts": V, "joints": joints, "leg_m": C["robot"]["leg_m"], "mass": float(m.body_subtreemass[m.body("base_link").id]),
           "default_pose": {j: math.radians(st.get(j, 0.0)) for j in joints},
           "stand_height": float(-_stand_sole_z(P, st)),
           "joint_range": {j: [math.radians(P.joint_ranges[j][0]), math.radians(P.joint_ranges[j][1])] for j in joints},
           "sole": {s_: list(sole_rect(m, s_)) for s_ in SIDES}, "human": C["human"]["alexander"], "options": {}}
    for opt in [C["robot"]["option"]] + list(C.get("options") or {}):
        kinds = option_kinds(P, opt, joints)
        sets = {}
        for sn in ["spec"] + list(C["servo_model"]["sets"]):
            rows = {}
            for j in joints:
                v = S.kind_values(P, kinds[j], V, sn)
                cl = current_limit_nm(P, j, kinds[j])
                rows[j] = {k: (None if isinstance(v[k], float) and math.isnan(v[k]) else float(v[k]))
                           for k in ("kp", "kd", "cap", "w_cap", "w_max", "tau_wmax", "brake", "kc", "kv", "armature", "kt", "R", "idle_a")}
                rows[j]["cur_lim"] = None if math.isinf(cl) else float(cl)
            sets[sn] = rows
        out["options"][opt] = {"kinds": kinds, "sets": sets}
    return out


def _stand_sole_z(P, st) -> float:
    from sim import ik
    G = ik.geometry(P, "l")
    f = ik.fk(G, [0, 0, st["l_hip_pitch"], st["l_knee"], st["l_ankle_pitch"], 0])
    return float(f["sole"][2]) / 1000.0


def main():
    import sys
    if sys.argv[1:] == ["legcol"]:                         # 다리끼리 닿는 형상을 다시 고른다(설계 형상이 바뀌었을 때) — 그 뒤에 인자 없이 한 번 더 돌려 MJCF를 다시 만든다
        out = leg_col_select()
        print(LEG_COL.name, {k: v for k, v in out.items() if k != "ranges_deg"})
        return
    for v in VARIANTS:
        p = SRC / f"robot_walk_{v}.xml"
        p.write_text(build(v), encoding="utf-8")
        (SRC / f"robot_walk_{v}_cpu.xml").write_text(build(v, cpu=True), encoding="utf-8")
        print(p.name, check(v))
    dst = ROOT / "software" / "sim" / "walk" / "rl" / "table.json"
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(json.dumps(table(), ensure_ascii=False, indent=1), encoding="utf-8")
    print(dst.name, "서보 구성", list(table()["options"]))


if __name__ == "__main__":
    main()
