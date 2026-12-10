"""v2 조립 검사: 실제로 뽑은 부품에 서보를 넣고, 나사를 조이고, 케이블을 꽂을 수 있는지 형상으로 확인한다(왼쪽 · 몸통 · 머리 — 오른쪽은 거울상).

    python -m cad.v2.assembly         # 표 + hardware/cad/v2/assembly.json

보는 것 넷:
1. 넣는 길 — 서보(혼을 단 채)나 부품을 한 방향으로 밀어 제자리에 넣을 때, 그때 이미 붙어 있는 것들과 겹치지 않는다(조금씩 옮기며 겹침 부피를 잰다).
   LED 기판만은 기울여 끼운다(아래 변을 축으로 돌린다 — tilt). 그때 걸쇠의 코는 휘어서 비켜나므로 통에서 코를 뺀 것(tub_led)과 견준다.
2. 나사 — 서보 몸체 나사(모서리 구멍)와 혼 나사 자리에 구멍이 뚫려 있고(나사 기둥이 부품과 겹치지 않는다), 머리 쪽으로 드라이버(굵기 5, 길이 40)가 지나갈 길이 있다.
3. 커넥터 — 서보마다 플러그 둘과 전선이 들어갈 자리(뒷면 뒤 3 mm 층)를 어떤 출력 부품도 덮지 않는다(영점 자세, 온몸). LED 기판의 Qwiic 플러그 자리도 같이 본다.
4. 순서 — 위의 검사는 STEPS의 순서대로, 그 단계에 이미 있는 것만 장애물로 본다. 순서가 곧 조립 순서의 초안이다.
5. 맞춤 틈 — 제자리에 놓인 부품을 넣는 방향에 수직으로 ±0.15 mm 흔들어도 그때 있는 것들과 겹치지 않는다(2026-12-10 사용자: 실제 출력물이 결합 · 조립되어야 한다).
   '넣는 길'은 치수가 꼭 맞을 때 지나가는지만 본다 — 틈이 0인 끼움은 통과하지만 실제 출력물(치수 오차 ±0.1~0.2)은 들어가지 않는다. 이 검사가 그런 자리를 잡는다.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from build123d import Cylinder, Plane, Pos, Rot

from cad.v2 import hd1910 as sv
from cad.v2 import leg, style, torso, upper
from cad.v2.params import load

OUT = Path(__file__).resolve().parent / "assembly.json"
TOL = 0.5            # 겹침으로 보는 부피(mm³) — 면끼리 맞닿은 곳의 찌꺼기는 무시
SHAKE = 0.15         # 맞춤 틈 검사에서 옆으로 흔드는 양(mm) — FDM 출력물의 치수 오차를 받아 줄 틈
FIT_LEVELS = (0.25, 0.35, 0.5)    # 더 크게 흔들어 보는 단계(mm) — 처음 닿는 단계로 가장 빠듯한 자리를 가린다


def _vol(a, b) -> float:
    ba, bb = a.bounding_box(), b.bounding_box()
    if (ba.min.X > bb.max.X or bb.min.X > ba.max.X or ba.min.Y > bb.max.Y or bb.min.Y > ba.max.Y or ba.min.Z > bb.max.Z or bb.min.Z > ba.max.Z):
        return 0.0
    return style.vol(a & b)


def _dirw(fr, d) -> np.ndarray:
    x, y, z = (np.array(sv.vec(v)) for v in (fr.x_dir, fr.y_dir, fr.z_dir))
    return d[0] * x + d[1] * y + d[2] * z


class World:
    """부품 · 서보 솔리드와 서보 틀(왼쪽 + 몸통 + 머리, 영점 자세)."""

    def __init__(self, P):
        self.P = P
        S = P.servo
        self.frames = {**{k: v for k, v in torso.servo_frames(P).items() if not k.startswith("r_")}, **{f"l_{k}": v for k, v in leg.servo_frames(P).items()}}
        uf = upper.servo_frames(P)
        self.frames.update({"l_shoulder_roll": uf["shoulder_roll"], "l_elbow": uf["elbow"], "neck_tilt": uf["neck_tilt"]})
        self.servo = {k: sv.place(sv.envelope(S), f) for k, f in self.frames.items()}
        self.body = {k: sv.place(sv.body(S), f) for k, f in self.frames.items()}        # 혼을 뺀 몸체(맞춤 틈 검사)
        self.part = dict(torso.parts(P))
        self.part.update({f"l_{k}": v for k, v in leg.parts(P).items()})
        up = upper.parts(P)
        self.part.update({f"l_{k}": v for k, v in up.items() if k not in ("neck_yoke", "head_pad", "head_bracket")})
        self.part.update({k: up[k] for k in ("neck_yoke", "head_pad", "head_bracket")})
        self.part.update({k: v for k, v in torso.contents(P).items() if k in torso.PARTS})
        self.alt = {"tub_led": self.part["tub"] - torso.led_nose_box(P)}        # 걸쇠의 코를 뺀 통 — LED 기판을 끼우는 길을 볼 때만 쓴다

    def get(self, name: str):
        if name in self.alt:
            return self.alt[name]
        return self.servo[name[1:]] if name.startswith("@") else self.part[name]


# 조립 순서(왼쪽). move = 옮기는 것들('@' = 서보), dir = 넣는 방향의 반대(빼는 방향), dist = 그 길이, against = 그때 이미 있는 것
STEPS = [
    {"id": "T1", "text": "고관절 요 서보를 통에(가운데 쪽으로 8 mm 붙여 내린 뒤 제자리로 밀고 혼을 바닥 구멍에)", "move": ["@l_hip_yaw"], "path": [((0, 0, 1), 6), ((0, -1, 0), 8), ((0, 0, 1), 100)], "against": ["tub"],
     "screws": [("mount", "l_hip_yaw", 1, "all", "floor")]},
    {"id": "T2", "text": "고관절 요크를 요 혼에(밑에서 나사 다섯 — 앞 귀 밑의 구멍 셋은 쓰지 않는다)", "move": ["l_hip_yoke"], "dir": (0, 0, -1), "dist": 40, "against": ["tub", "@l_hip_yaw"],
     "screws": [("horn", "l_hip_yaw", 1, "yoke_plate", leg.YAW_HORN_ANGLES)]},
    {"id": "T3", "text": "배터리 받침판을 통 바닥의 기둥 넷에 얹고(뒤 기둥의 못 둘에 구멍을 맞춘다) 배터리 팩을 턱 안에 놓는다 — 팩 위에 폼 패드", "move": ["tray", "battery"], "dir": (0, 0, 1), "dist": 100,
     "against": ["tub", "@l_hip_yaw"]},
    {"id": "T3a", "text": "LED 기판을 가슴 창 뒤에(Qwiic 케이블을 먼저 꽂는다): 기울여서 아래 변을 턱 뒤에 넣고, 위를 앞으로 밀어 못 둘에 끼운다 — 왼쪽 걸쇠가 기판 뒤로 걸린다", "move": ["led"], "tilt": "led", "fit_dir": (1, 0, 0),
     "path": [((0, 0, 1), 2.0), ((-1, 0, 0), 4.0), ((0, 0, 1), 100)], "against": ["tub_led", "tray", "battery"]},      # 눕힌 채 턱 위로 2 mm 들고, 뒤로 4 mm 빼고, 위로(더 들면 단자가 못에 닿는다)
    {"id": "D1", "text": "책상에서: UNO Q를 보드 받침판의 받침 기둥 넷에 나사로 묶고(위에서), 그 위에 구동 보드를 꽂는다", "move": ["controller"], "dir": (0, 0, 1), "dist": 40, "against": ["deck"],
     "bolts": ["uno"], "bolt_against": ["deck"]},
    {"id": "T3b", "text": "보드 묶음(받침판 + UNO Q + 구동 보드)을 통에 곧게 내려 받침 턱 넷에 얹고, 벽 밖에서 나사 넷(왼쪽 · 오른쪽 벽에 둘씩)으로 묶는다", "move": ["deck", "controller"], "dir": (0, 0, 1), "dist": 100,
     "against": ["tub", "@l_hip_yaw", "tray", "battery", "led"], "bolts": ["deck"]},
    {"id": "T4", "text": "어깨 서보를 통에(위에서 내린 뒤 바깥으로 5 mm 밀어 혼을 벽 구멍으로)", "move": ["@l_shoulder"], "path": [((0, -1, 0), 5.5), ((0, 0, 1), 30)],
     "against": ["tub", "tray", "deck", "battery", "controller"], "screws": [("mount", "l_shoulder", 1, "all", "pad")]},
    {"id": "T5", "text": "어깨 요크를 어깨 혼에(바깥에서 나사 넷 — 위팔을 끼우기 전에)", "move": ["l_shoulder_yoke"], "dir": (0, 1, 0), "dist": 40, "against": ["tub", "@l_shoulder"],
     "screws": [("horn", "l_shoulder", 1, "arm_t", 0.0)]},
    {"id": "L1", "text": "고관절 롤 서보를 덩어리에(위에서) — 먼저 케이블 둘을 꽂는다", "move": ["@l_hip_roll"], "dir": (0, 0, 1), "dist": 45, "against": ["l_hip_block"],
     "screws": [("mount", "l_hip_roll", 1, "far", "wall")]},
    {"id": "L2", "text": "덩어리(+ 롤 서보)를 요크 밑에서 끼운다 — 뒤 귀(구동 혼)는 뒤에서, 앞 귀(따라 도는 혼)는 앞에서 빈 피치 서보 자리를 지나 조인다",
     "move": ["l_hip_block", "@l_hip_roll"], "dir": (0, 0, -1), "dist": 45, "against": ["l_hip_yoke", "tub"],
     "screws": [("horn", "l_hip_roll", 1, "ear_t", 0.0), ("horn", "l_hip_roll", -1, "ear_t", 0.0)]},
    {"id": "L3", "text": "고관절 피치 서보를 앞에서 밀어 넣는다(케이블 먼저)", "move": ["@l_hip_pitch"], "dir": (1, 0, 0), "dist": 45, "against": ["l_hip_block", "@l_hip_roll", "l_hip_yoke", "tub"],
     "screws": [("mount", "l_hip_pitch", 1, "far", "wall"), ("mount", "l_hip_pitch", -1, "far", "wall")]},
    {"id": "L4", "text": "허벅지를 앞에서 끼워 피치 혼 둘에", "move": ["l_femur"], "dir": (1, 0, 0), "dist": 45, "against": ["l_hip_block", "@l_hip_roll", "@l_hip_pitch", "l_hip_yoke", "tub"],
     "screws": [("horn", "l_hip_pitch", 1, "arm_t", 0.0), ("horn", "l_hip_pitch", -1, "arm_t", 0.0)]},
    {"id": "L5", "text": "무릎 서보를 정강이 껍데기에(위에서, 케이블 먼저)", "move": ["@l_knee"], "dir": (0, 0, 1), "dist": 45, "against": ["l_tibia"],
     "screws": [("mount", "l_knee", 1, "far", "thick"), ("mount", "l_knee", -1, "far", "thick")]},
    {"id": "L6", "text": "정강이(+ 무릎 서보)를 허벅지 밑에서 끼워 무릎 혼 둘에", "move": ["l_tibia", "@l_knee"], "dir": (0, 0, -1), "dist": 45, "against": ["l_femur", "l_hip_block", "@l_hip_pitch"],
     "screws": [("horn", "l_knee", 1, "arm_t", 0.0), ("horn", "l_knee", -1, "arm_t", 0.0)]},
    {"id": "L7", "text": "발목 롤 서보를 발목 덩어리에(밑에서, 케이블 먼저)", "move": ["@l_ankle_roll"], "dir": (0, 0, -1), "dist": 45, "against": ["l_ankle_block"],
     "screws": [("mount", "l_ankle_roll", 1, "far", "wall")]},
    {"id": "L8", "text": "발을 밑에서 끼워 롤 혼 둘에 — 뒤 귀는 뒤에서, 앞 귀는 앞에서 빈 피치 서보 자리를 지나 조인다", "move": ["l_foot"], "dir": (0, 0, -1), "dist": 40, "against": ["l_ankle_block", "@l_ankle_roll"],
     "screws": [("horn", "l_ankle_roll", 1, "ear_t", 0.0), ("horn", "l_ankle_roll", -1, "ear_t", 0.0)]},
    {"id": "L9", "text": "발목 피치 서보를 앞에서 밀어 넣는다(케이블 먼저)", "move": ["@l_ankle_pitch"], "dir": (1, 0, 0), "dist": 70, "against": ["l_ankle_block", "@l_ankle_roll", "l_foot"],
     "screws": [("mount", "l_ankle_pitch", 1, "far", "wall"), ("mount", "l_ankle_pitch", -1, "far", "wall")]},
    {"id": "L10", "text": "발목 묶음을 정강이 옆판 밑에서 끼워 발목 피치 혼 둘에", "move": ["l_ankle_block", "@l_ankle_roll", "@l_ankle_pitch", "l_foot"], "dir": (0, 0, -1), "dist": 40, "against": ["l_tibia", "@l_knee"],
     "screws": [("horn", "l_ankle_pitch", 1, "shin_t", 0.0), ("horn", "l_ankle_pitch", -1, "shin_t", 0.0)]},
    {"id": "A1", "text": "어깨 롤 서보와 팔꿈치 서보를 위팔 뒤쪽에 앉힌다(앞에서, 케이블 먼저)", "move": ["@l_shoulder_roll", "@l_elbow"], "dir": (1, 0, 0), "dist": 40, "against": ["l_upper_arm_back"]},
    {"id": "A2", "text": "위팔 앞쪽을 덮고 서보 몸체 나사로 두 쪽을 묶는다", "move": ["l_upper_arm_front"], "dir": (1, 0, 0), "dist": 40, "against": ["l_upper_arm_back", "@l_shoulder_roll", "@l_elbow"],
     "screws": [("mount", "l_shoulder_roll", 1, "far", "wall"), ("mount", "l_shoulder_roll", -1, "far", "wall"), ("mount", "l_shoulder_roll", 1, "near", "drum"), ("mount", "l_shoulder_roll", -1, "near", "drum"),
                ("mount", "l_elbow", 1, "far", "wall"), ("mount", "l_elbow", -1, "far", "wall"), ("mount", "l_elbow", 1, "near", "drum"), ("mount", "l_elbow", -1, "near", "drum")]},
    {"id": "D3", "text": "책상에서: 손을 아래팔(소매) 끝 면에 맞대고 손끝 쪽에서 나사 둘로 묶는다(드라이버가 손 옆을 지나 들어간다)", "move": ["l_hand"], "dir": (0, 0, -1), "dist": 30, "against": ["l_forearm"],
     "bolts": ["hand"]},
    {"id": "A3", "text": "아래팔(+ 손)을 밑에서 끼워 팔꿈치 혼 둘에(팔을 몸에 달기 전에 — 안쪽 나사는 몸통 옆이라 달고 나면 손이 안 닿는다)", "move": ["l_forearm", "l_hand"], "dir": (0, 0, -1), "dist": 45,
     "against": ["l_upper_arm_back", "l_upper_arm_front", "@l_elbow"], "screws": [("horn", "l_elbow", 1, "sleeve_out", 45.0), ("horn", "l_elbow", -1, "arm_t", 45.0)]},
    {"id": "A4", "text": "팔을 바깥에서 요크 원판 사이로 밀어 넣어 롤 혼 둘에(앞뒤에서 나사)", "move": ["l_upper_arm_back", "l_upper_arm_front", "@l_shoulder_roll", "@l_elbow", "l_forearm", "l_hand"], "dir": (0, 1, 0), "dist": 45,
     "against": ["l_shoulder_yoke", "tub"], "screws": [("horn", "l_shoulder_roll", 1, "arm_t", 0.0), ("horn", "l_shoulder_roll", -1, "arm_t", 0.0)]},
    {"id": "H1", "text": "목 팬 서보를 덮개 밑에(위에서 나사 넷)", "move": ["@neck_pan"], "dir": (0, 0, -1), "dist": 40, "against": ["lid"], "screws": [("mount", "neck_pan", 1, "all", "lid")]},
    {"id": "H2", "text": "목 요크를 팬 혼에(위에서 받침 판을 지나 나사 넷 — 틸트 서보를 넣기 전에)", "move": ["neck_yoke"], "dir": (0, 0, 1), "dist": 40, "against": ["lid", "@neck_pan"],
     "screws": [("horn", "neck_pan", 1, "neck", 45.0)]},
    {"id": "H3", "text": "목 틸트 서보를 앞에서 받침에 밀어 넣는다(케이블 먼저)", "move": ["@neck_tilt"], "dir": (1, 0, 0), "dist": 45, "against": ["neck_yoke", "lid"],
     "screws": [("mount", "neck_tilt", 1, "far", "wall"), ("mount", "neck_tilt", -1, "far", "wall")]},
    {"id": "D2", "text": "책상에서: 폰 받침을 머리 받침대에 나사 넷으로 묶고(폰 쪽에서), 자석 링을 받침 앞면의 홈에 붙인다", "move": ["head_pad"], "dir": (1, 0, 0), "dist": 20, "against": ["head_bracket"],
     "bolts": ["head"]},
    {"id": "H4", "text": "머리(받침대 + 폰 받침)를 앞에서 끼워 틸트 혼 둘에", "move": ["head_bracket", "head_pad"], "dir": (1, 0, 0), "dist": 45, "against": ["neck_yoke", "@neck_tilt", "lid"],
     "screws": [("horn", "neck_tilt", 1, "arm_t", 0.0), ("horn", "neck_tilt", -1, "arm_t", 0.0)]},
    {"id": "T6", "text": "덮개(+ 목)를 통에 덮는다(등 둘 · 가슴 위 둘, 벽 밖에서 수평 나사)", "move": ["lid", "@neck_pan"], "dir": (0, 0, 1), "dist": 40,
     "against": ["tub", "@l_shoulder", "tray", "deck", "battery", "controller", "led"]},
]


def _wall(P, key: str) -> float:
    L, R, S, T = P.leg, P.print, P.servo, P.trunk
    H = S.body[2] / 2 + S.horn_t
    return {"floor": R.floor, "pad": R.wall, "lid": R.lid, "wall": L.wall, "arm_t": L.arm_t, "sleeve_out": L.arm_t + P.arm.cheek[0], "yoke_plate": L.yoke_plate, "thick": H + L.arm_t - S.body[2] / 2,
            "ear_t": L.ear_t, "shin_t": L.shin_t,
            "drum": H - 0.6 - S.body[2] / 2, "neck": float(upper.geom(P).T[2] - S.body[0] / 2 - R.clearance - L.wall - upper.geom(P).pan[2])}[key]


def _steps(dist: float) -> list:
    return [d for d in (1.0, 2.0, 4.0, 7.0, 11.0, 16.0, 22.0, 30.0, 40.0, 55.0, 70.0, 100.0) if d < dist] + [float(dist)]


TILT_DEG = 11.0      # 기울여 끼우는 부품을 눕히는 각


def _tilt(P, name: str) -> tuple:
    """기울여 끼우는 부품의 회전축: 축 위의 점 (x, z) — y에 나란한 축. 위가 뒤로 눕는다."""
    lf = torso.led_frame(P)
    return {"led": (lf["x0"], lf["z0"])}[name]                  # LED 기판: 아래 변의 뒤 모서리


def check_path(W: World, st: dict) -> dict:
    """그 단계의 넣는 길: 옮기는 것들을 빼는 방향으로 조금씩 옮겨 가며 그때 있는 것들과의 겹침. tilt가 있으면 먼저 그 축으로 눕힌 뒤(조금씩) 옮긴다."""
    moving = [(n, W.get(n)) for n in st["move"]]
    fixed = [(n, W.get(n)) for n in st["against"]]
    path = st.get("path") or [(st["dir"], st["dist"])]
    worst, where = 0.0, None
    if st.get("tilt"):
        px, pz = _tilt(W.P, st["tilt"])
        turn = lambda a: Pos(px, 0, pz) * Rot(Y=-a) * Pos(-px, 0, -pz)
        for a in (1.5, 3.0, 5.0, 8.0, TILT_DEG):
            for mn, ms in moving:
                shifted = turn(a) * ms
                for fn, fs in fixed:
                    v = _vol(shifted, fs)
                    if v > worst:
                        worst, where = v, f"{mn} × {fn} ({a:g}°)"
        moving = [(mn, turn(TILT_DEG) * ms) for mn, ms in moving]
    base = np.zeros(3)
    for d, dist in path:
        d = np.asarray(d, float)
        for s in _steps(dist):
            off = base + d * s
            for mn, ms in moving:
                shifted = Pos(*off) * ms
                for fn, fs in fixed:
                    v = _vol(shifted, fs)
                    if v > worst:
                        worst, where = v, f"{mn} × {fn} ({s:.0f} mm)"
        base = base + d * dist
    return {"ok": worst <= TOL, "worst_mm3": round(worst, 1), "where": where}


def check_screws(W: World, st: dict) -> list:
    """그 단계의 나사: 구멍이 뚫려 있는지(나사 기둥이 부품과 겹치지 않는지)와 드라이버 길."""
    P = W.P
    S, F = P.servo, P.fastener
    present = [(n, W.get(n)) for n in dict.fromkeys(st["against"] + st["move"])]
    rows = []
    for kind, servo, face, a, b in st.get("screws", []):
        wall = _wall(P, b if kind == "mount" else a)
        axes = sv.screw_axes(S, F, face, kind, wall, a if kind == "mount" else "all", b if kind == "horn" else 0.0)
        fr = W.frames[servo]
        hole_bad, tool_bad, why = 0, 0, None
        for p, d in axes:
            pw, dw = sv.to_world(fr, p), _dirw(fr, d)
            zax = tuple(dw)
            xax = tuple(np.cross(dw, (0.0, 0.0, 1.0)) if abs(dw[2]) < 0.9 else np.cross(dw, (1.0, 0.0, 0.0)))
            shank = Plane(origin=tuple(pw - dw * (wall / 2 + 0.05)), x_dir=xax, z_dir=zax).location * Cylinder(F.d / 2 - 0.05, wall - 0.3)       # 벽을 지나는 나사 기둥
            tool = Plane(origin=tuple(pw + dw * (0.3 + F.tool_len / 2)), x_dir=xax, z_dir=zax).location * Cylinder(F.bore_d / 2 - 0.3, F.tool_len)
            for n, s in present:
                if not n.startswith("@") and _vol(shank, s) > 0.05:
                    hole_bad += 1
                    why = why or f"구멍 없음: {n}"
                if _vol(tool, s) > TOL:
                    tool_bad += 1
                    why = why or f"드라이버 길 막힘: {n}"
        rows.append({"kind": "몸체" if kind == "mount" else "혼", "servo": servo, "face": "출력 쪽" if face > 0 else "뒷면", "n": len(axes), "hole_ok": hole_bad == 0, "tool_ok": tool_bad == 0, "why": why})
    return rows


BOLT_KO = {"deck": ("받침판", "보드 받침판의 귀", "벽 밖에서"), "uno": ("UNO Q", "UNO Q 고정 구멍", "위에서"), "head": ("머리", "폰 받침 → 머리 받침대", "폰 쪽에서"),
           "hand": ("손", "손 밑판 → 아래팔 끝", "손끝 쪽에서")}


def bolts(P) -> dict:
    """서보 나사가 아닌 나사 묶음: 몸통 안(받침판 귀 · UNO Q) + 머리(폰 받침) + 손(왼쪽)."""
    return {**torso.inner_bolts(P), "head": upper.head_bolts(P), "hand": upper.hand_bolts(P)}


def check_bolts(W: World, st: dict) -> list:
    """그 단계의 안쪽 나사(torso.inner_bolts): 벽에 구멍이 뚫려 있는지, 물리는 쪽에 밑구멍과 그 둘레 살이 있는지, 드라이버 길."""
    import math
    P = W.P
    F = P.fastener
    rows = []
    for group in st.get("bolts", []):
        near = [(n, W.get(n)) for n in st.get("bolt_against", list(dict.fromkeys(st["against"] + st["move"])))]
        hole_bad, tool_bad, why = 0, 0, None
        group_bolts = bolts(P)[group]
        for b in group_bolts:
            p, n, wall = np.asarray(b["p"], float), np.asarray(b["n"], float), float(b["wall"])
            xax = tuple(np.cross(n, (0.0, 0.0, 1.0)) if abs(n[2]) < 0.9 else np.cross(n, (1.0, 0.0, 0.0)))
            at = lambda q, r, L: Plane(origin=tuple(q), x_dir=xax, z_dir=tuple(n)).location * Cylinder(r, L)
            grip = min(wall, F.grip)
            depth = F.len - grip - torso.EAR_GAP                                           # 물리는 길이
            if b["through"] and _vol(at(p + n * (grip / 2), F.d / 2 - 0.05, grip - 0.3), W.get(b["through"])) > 0.05:
                hole_bad += 1
                why = why or f"구멍 없음: {b['through']}"
            into = W.get(b["into"])
            mid = p - n * (torso.EAR_GAP + depth / 2)
            if _vol(at(mid, 0.55, depth - 0.2), into) > 0.05:
                hole_bad += 1
                why = why or f"밑구멍 없음: {b['into']}"
            full = math.pi * ((F.d / 2 + 0.6) ** 2 - (F.d / 2 - 0.15) ** 2) * (depth - 0.2)
            if _vol(at(mid, F.d / 2 + 0.6, depth - 0.2), into) < 0.6 * full:
                hole_bad += 1
                why = why or f"나사가 물릴 살이 모자람: {b['into']}"
            tool = at(p + n * (wall + 0.5 + F.tool_len / 2), F.bore_d / 2 - 0.3, F.tool_len)
            for nm, s in near:
                if _vol(tool, s) > TOL:
                    tool_bad += 1
                    why = why or f"드라이버 길 막힘: {nm}"
        kind, what, face = BOLT_KO[group]
        rows.append({"kind": kind, "servo": what, "face": face, "n": len(group_bolts), "hole_ok": hole_bad == 0, "tool_ok": tool_bad == 0, "why": why})
    return rows


def check_fit(W: World, st: dict) -> dict:
    """맞춤 틈: 제자리에 놓인 것을 넣는 방향에 수직인 두 방향으로 ±SHAKE씩 흔들어도 그때 있는 것들과 겹치지 않는다 — 옆으로 그만큼 틈이 있다는 뜻이다.

    넣는 방향으로 맞닿는 면(나사로 눌러 붙이는 자리)은 흔들어도 겹치지 않으므로 걸리지 않는다. 서보는 혼을 뺀 몸체로 견준다(혼 면은 판이 나사로 붙는 자리).
    넣는 방향 = 빼는 길의 첫 구간(fit_dir이 있으면 그 방향 — 기울여 끼우는 LED 기판). touch = 일부러 옆으로 맞닿게 한 짝(있으면 뺀다).
    tight_mm = 더 크게 흔들어(FIT_LEVELS) 처음 닿는 단계 — 그 단계의 옆 틈이 그 값보다 작다는 뜻이다(가장 빠듯한 자리를 알려 준다. 없으면 0.5 mm보다 넓다).
    """
    d = np.asarray(st.get("fit_dir") or (st.get("path") or [(st["dir"], st["dist"])])[0][0], float)
    u = np.cross(d, (0.0, 0.0, 1.0)) if abs(d[2]) < 0.9 else np.cross(d, (1.0, 0.0, 0.0))
    u = u / np.linalg.norm(u)
    v = np.cross(d, u)
    get = lambda n: W.body[n[1:]] if n.startswith("@") else W.get(n)
    skip = {frozenset(pair) for pair in st.get("touch", [])}

    def worst_at(delta: float) -> tuple:
        worst, where = 0.0, None
        for off in (u, -u, v, -v):
            for mn in st["move"]:
                shifted = Pos(*(off * delta)) * get(mn)
                for fn in st["against"]:
                    if frozenset((mn, fn)) in skip:
                        continue
                    vol = _vol(shifted, get(fn))
                    if vol > worst:
                        worst, where = vol, f"{mn} × {fn}"
        return worst, where

    w0, where0 = worst_at(SHAKE)
    tight, tight_where = (SHAKE, where0) if w0 > TOL else (None, None)
    if tight is None:
        for lv in FIT_LEVELS:
            w, wh = worst_at(lv)
            if w > TOL:
                tight, tight_where = lv, wh
                break
    return {"ok": w0 <= TOL, "worst_mm3": round(w0, 2), "where": where0, "shake_mm": SHAKE, "tight_mm": tight, "tight_where": tight_where}


def check_connectors(W: World) -> dict:
    """서보마다 커넥터 자리(플러그 + 전선)를 덮는 출력 부품이 없는지 — 영점 자세, 왼쪽 + 몸통 + 머리."""
    S = W.P.servo
    out = {}
    for name, fr in W.frames.items():
        zone = sv.place(sv.connector_zones(S), fr)
        hit = {n: round(_vol(zone, s), 1) for n, s in W.part.items() if n not in torso.PARTS}
        hit = {n: v for n, v in hit.items() if v > 0.05}
        out[name] = hit
    zone = torso.led_plug_zone(W.P)                              # LED 기판의 Qwiic 플러그와 전선이 꺾일 자리(케이블 쪽)
    hit = {n: round(_vol(zone, s), 1) for n, s in W.part.items() if n != "led"}
    if torso.LED_SIDE < 0:                                       # 오른쪽 어깨 서보는 왼쪽의 거울상 — 자리를 왼쪽으로 비춰 견준다
        from build123d import mirror
        hit["@r_shoulder"] = round(_vol(mirror(zone, Plane.XZ), W.servo["l_shoulder"]), 1)
    else:
        hit["@l_shoulder"] = round(_vol(zone, W.servo["l_shoulder"]), 1)
    out["led(Qwiic)"] = {n: v for n, v in hit.items() if v > 0.05}
    return out


QWIIC_MM = (50, 100, 200)                                       # 흔히 파는 Qwiic 케이블 길이


def led_cable(P) -> dict:
    """LED 기판에서 UNO Q의 Qwiic 단자까지 케이블 길이 어림: 앞벽을 따라 옆으로 간 뒤 옆벽을 따라 뒤로.

    UNO Q의 Qwiic 단자는 USB-C의 반대쪽 짧은 변에 있다(제조사 핀 그림) — 우리 배치에서는 몸통 오른쪽. 변을 따른 자리(뒤에서 14 mm쯤)는 그림에서 읽은 어림이다.
    """
    lf, c, D = torso.led_frame(P), torso.stack_box(P), P.led
    s = torso.LED_SIDE
    p0 = np.array([lf["x1"] + D.connector[2] / 2, s * (lf["y"] + D.plug[0]), lf["zc"]])            # 플러그 끝
    side = c["y0"] if s < 0 else c["y1"]
    p1 = np.array([c["x0"] + 14.0, side + s * 4.0, c["z0"] + 6.0])                                  # UNO Q 단자에 꽂힌 플러그 끝
    via = np.array([lf["x0"] - 2.0, side + s * 6.0, (p0[2] + p1[2]) / 2])                           # 앞 모서리 안쪽
    path = float(np.linalg.norm(via - p0) + np.linalg.norm(p1 - via))
    need = path + 25.0                                                                             # 꽂고 빼는 여유
    return {"path_mm": round(path), "buy_mm": next((q for q in QWIIC_MM if q >= need), QWIIC_MM[-1]), "side": "오른쪽" if s < 0 else "왼쪽"}


def inner_fingerprint(P) -> str:
    """몸통 안쪽 배치의 지문: LED 기판 자리 · 가슴 창 · 보드 묶음 · 배터리의 params(관절 범위의 지문에는 들지 않는 것들)."""
    import hashlib
    rows = {"led": vars(P.led), "emblem": P.trunk.emblem, "head": [P.head.pad, P.head.ring, P.head.bracket], "boss": torso.BOSS_T, "side": torso.LED_SIDE, "controller": vars(P.controller), "battery": vars(P.battery), "tilt": TILT_DEG, "ear_gap": torso.EAR_GAP}
    return hashlib.sha1(json.dumps(rows, sort_keys=True, default=str).encode()).hexdigest()[:16]


def run(P) -> dict:
    W = World(P)
    steps = []
    for st in STEPS:
        steps.append({"id": st["id"], "text": st["text"], "path": check_path(W, st), "fit": check_fit(W, st), "screws": check_screws(W, st) + check_bolts(W, st)})
    from cad.v2 import ranges
    return {"version": P.version, "fingerprint": ranges.fingerprint(P), "inner": inner_fingerprint(P), "steps": steps, "connectors": check_connectors(W), "screws": screw_count(P), "led_cable": led_cable(P)}


def screw_count(P) -> dict:
    """로봇 한 대의 나사 수(M2 × 5 접시머리 셀프태핑): 서보 몸체 · 혼 · 덮개 · 머리 · 몸통 안 · 손. 왼쪽 단계의 수를 오른쪽 몫까지 센다."""
    S, F = P.servo, P.fastener
    body = horn = 0
    for st in STEPS:
        both = st["id"][0] in ("L", "A") or st["id"] in ("T1", "T2", "T4", "T5")           # 왼쪽 · 오른쪽에 하나씩 있는 단계
        for kind, servo, face, a, b in st.get("screws", []):
            wall = _wall(P, b if kind == "mount" else a)
            n = len(sv.screw_axes(S, F, face, kind, wall, a if kind == "mount" else "all", b if kind == "horn" else 0.0)) * (2 if both else 1)
            if kind == "mount":
                body += n
            else:
                horn += n
    lid, head = len(torso.lid_screws(P)), len(upper.head_bolts(P))
    inner = sum(len(v) for v in torso.inner_bolts(P).values())                              # 보드 받침판의 귀 넷 + UNO Q 넷
    hand = 2 * len(upper.hand_bolts(P))                                                     # 손 하나에 둘(왼쪽 · 오른쪽)
    return {"servo_body": body, "horn": horn, "lid": lid, "head": head, "inner": inner, "hand": hand, "total": body + horn + lid + head + inner + hand}


STANDARD_MM = (50, 100, 150, 200, 250, 300)             # 케이블을 맞춰 살 길이(어림)


def cables(P) -> list:
    """케이블 길이 어림: [(줄, 어디서, 어디로, 곧은 거리 mm, 권하는 길이 mm)]. 세 줄(스스로 정한 것 150): 왼다리 · 오른다리 · 상체.

    커넥터에서 커넥터까지(몸통 벽을 지날 때는 케이블 구멍을 거쳐) 곧게 잰 거리 × 1.3 + 20 mm를 다음 표준 길이로 올린 값이다 — 길을 따라 재지 않았고 관절이 도는 여유도 어림이다.
    """
    S = P.servo
    W = World.__new__(World)
    W.P = P
    fr = {**{k: v for k, v in torso.servo_frames(P).items()}, **{f"l_{k}": v for k, v in leg.servo_frames(P).items()}}
    uf = upper.servo_frames(P)
    fr.update({"l_shoulder_roll": uf["shoulder_roll"], "l_elbow": uf["elbow"], "neck_tilt": uf["neck_tilt"]})
    cx, cy = (S.connector.x[0] + S.connector.x[1]) / 2, (S.connector.y[0] + S.connector.y[1]) / 2

    def conn(name):                                          # 그 서보의 커넥터 둘(세계 좌표). 오른쪽(r_)은 왼쪽의 거울상
        mirror = name.startswith("r_") and name not in fr
        f = fr["l_" + name[2:]] if mirror else fr[name]
        pts = [sv.to_world(f, (sx * cx, cy, -S.body[2] / 2 - 1.5)) for sx in (1, -1)]
        return [p * np.array([1.0, -1.0, 1.0]) for p in pts] if mirror else pts

    c = torso.stack_box(P)
    board = [np.array([(c["x0"] + c["x1"]) / 2, c["y1"], c["z0"] + P.controller.shield_top])]
    holes = {k: np.array(v[0], float) for k, v in torso.cable_holes(P).items()}
    lines = {
        "왼다리": [("보드", board, None), ("l_hip_yaw", None, None), ("l_hip_roll", None, "l_leg"), ("l_hip_pitch", None, None), ("l_knee", None, None), ("l_ankle_pitch", None, None), ("l_ankle_roll", None, None)],
        "오른다리": [("보드", board, None), ("r_hip_yaw", None, None), ("r_hip_roll", None, "r_leg"), ("r_hip_pitch", None, None), ("r_knee", None, None), ("r_ankle_pitch", None, None), ("r_ankle_roll", None, None)],
        "상체": [("보드", board, None), ("neck_pan", None, None), ("neck_tilt", None, "l_neck"), ("l_shoulder", None, "l_neck"), ("l_shoulder_roll", None, "l_arm"), ("l_elbow", None, None),
                 ("r_shoulder", None, "l_arm"), ("r_shoulder_roll", None, "r_arm"), ("r_elbow", None, None)],
    }
    rows = []
    for line, chain in lines.items():
        for (a, pa, _), (b, pb, via) in zip(chain, chain[1:]):
            A, B = pa or conn(a), pb or conn(b)
            mid = [holes[via]] if via else []
            if a == "l_elbow" and b == "r_shoulder":         # 왼팔에서 몸통으로 들어와 오른어깨로: 왼팔 구멍을 지난다
                mid = [holes["l_arm"]]
            best = min(sum(float(np.linalg.norm(q - p)) for p, q in zip([p0] + mid, mid + [p1])) for p0 in A for p1 in B)
            need = best * 1.3 + 20.0
            rows.append((line, a, b, round(best), next((s for s in STANDARD_MM if s >= need), int(np.ceil(need / 50.0) * 50))))
    return rows


def screw_markers(W: World, only=None) -> list:
    """나사마다 작은 기둥(그림용): [(이름, 솔리드)]. only = 서보 이름 머리글자 묶음(예: ("l_hip", "l_knee"))."""
    P = W.P
    S, F = P.servo, P.fastener
    out = []
    for st in STEPS:
        for kind, servo, face, a, b in st.get("screws", []):
            if only and not servo.startswith(tuple(only)):
                continue
            wall = _wall(P, b if kind == "mount" else a)
            fr = W.frames[servo]
            for p, d in sv.screw_axes(S, F, face, kind, wall, a if kind == "mount" else "all", b if kind == "horn" else 0.0):
                pw, dw = sv.to_world(fr, p), _dirw(fr, d)
                xax = tuple(np.cross(dw, (0.0, 0.0, 1.0)) if abs(dw[2]) < 0.9 else np.cross(dw, (1.0, 0.0, 0.0)))
                out.append((f"{kind}_{servo}", Plane(origin=tuple(pw + dw * 1.5), x_dir=xax, z_dir=tuple(dw)).location * Cylinder(F.head_d / 2, 5.0)))
    return out


def figure(P, path: Path):
    """조립 그림: 다리 · 팔 · 몸통과 머리에서 서보(어두운 색), 커넥터 자리(초록), 나사(빨강 = 서보 몸체, 주황 = 혼)를 부품을 비쳐 보이게 그린다."""
    from PIL import Image, ImageDraw
    from cad import render
    from cad.scene import font
    W = World(P)
    S = P.servo
    shell, dark, green, red, orange = (0.80, 0.83, 0.88, 0.38), (0.16, 0.17, 0.20, 1.0), (0.15, 0.80, 0.45, 1.0), (0.90, 0.15, 0.15, 1.0), (0.98, 0.60, 0.10, 1.0)

    def items(parts, servos, shift=None):
        shift = shift or {}
        out = [render.Item(n, Pos(*shift.get(n, (0, 0, 0))) * W.part[n], shell) for n in parts]
        out += [render.Item("@" + n, W.servo[n], dark) for n in servos]
        out += [render.Item("z" + n, sv.place(sv.connector_zones(S), W.frames[n]), green) for n in servos]
        out += [render.Item(n, s, red if n.startswith("mount") else orange) for n, s in screw_markers(W, servos)]
        return out

    leg_parts = ["l_hip_yoke", "l_hip_block", "l_femur", "l_tibia", "l_ankle_block", "l_foot"]
    leg_servos = ["l_hip_roll", "l_hip_pitch", "l_knee", "l_ankle_pitch", "l_ankle_roll"]
    arm_parts = ["l_shoulder_yoke", "l_upper_arm_front", "l_upper_arm_back", "l_forearm", "l_hand"]
    arm_servos = ["l_shoulder_roll", "l_elbow"]
    body_parts = ["tub", "lid", "neck_yoke", "head_bracket", "head_pad"]
    body_servos = ["l_hip_yaw", "l_shoulder", "neck_pan", "neck_tilt"]
    views = [("다리 — 앞 바깥에서", items(leg_parts, leg_servos), (1.0, 1.0, 0.25)), ("다리 — 뒤 안쪽에서", items(leg_parts, leg_servos), (-1.0, -1.0, 0.25)),
             ("팔 — 위팔 두 쪽을 벌린 모습", items(arm_parts, arm_servos, {"l_upper_arm_front": (14, 0, 0), "l_upper_arm_back": (-14, 0, 0)}), (-0.9, 1.0, 0.2)),
             ("몸통 · 목 — 덮개를 든 모습", items(body_parts, body_servos, {"lid": (0, 0, 22), "neck_yoke": (0, 0, 22), "head_bracket": (0, 0, 22), "head_pad": (0, 0, 22)}), (-1.0, 0.9, 0.35))]
    ims = []
    for cap, its, d in views:
        arr, _ = render.render_view(its, d, (0, 0, 1), px=900)
        im = Image.fromarray(arr)
        ImageDraw.Draw(im).text((14, 10), cap, fill=(30, 30, 30), font=font(24))
        ims.append(im)
    Wd, Hd = sum(i.size[0] for i in ims), max(i.size[1] for i in ims) + 64
    out = Image.new("RGB", (Wd, Hd), "white")
    x = 0
    for im in ims:
        out.paste(im, (x, 64))
        x += im.size[0]
    ImageDraw.Draw(out).text((14, 12), "Mobi v2 조립 — 어두운 색 = 서보, 초록 = 커넥터에 플러그 · 전선이 들어갈 자리, 빨강 = 서보 몸체 나사, 주황 = 혼 나사(모두 M2 × 5 접시머리)", fill=(20, 20, 20), font=font(28))
    path.parent.mkdir(parents=True, exist_ok=True)
    out.save(path)
    return path


def main():
    P = load()
    D = run(P)
    OUT.write_text(json.dumps(D, indent=1, ensure_ascii=False), encoding="utf-8")
    bad = 0
    for st in D["steps"]:
        p = st["path"]
        mark = "○" if p["ok"] else "✕"
        bad += not p["ok"]
        print(f"{st['id']:4s} {mark} {st['text']}" + ("" if p["ok"] else f"  ← 걸림 {p['worst_mm3']} mm³: {p['where']}"))
        f = st["fit"]
        bad += not f["ok"]
        if not f["ok"]:
            print(f"       ✕ 맞춤 틈: 옆으로 {f['shake_mm']} mm 흔들면 겹친다 {f['worst_mm3']} mm³ — {f['where']}")
        for r in st["screws"]:
            ok = r["hole_ok"] and r["tool_ok"]
            bad += not ok
            print(f"       {'○' if ok else '✕'} {r['kind']} 나사 {r['n']}개 — {r['servo']} {r['face']}" + ("" if ok else f"  ← {r['why']}"))
    print("커넥터 자리:")
    for name, hit in D["connectors"].items():
        bad += bool(hit)
        print(f"  {'○' if not hit else '✕'} {name}" + ("" if not hit else f"  ← 덮임: {hit}"))
    print("케이블 길이 어림(곧은 거리 → 권하는 길이):")
    for line, a_, b_, d, L in cables(P):
        print(f"  {line:4s} {a_:16s} → {b_:16s} {d:4d} mm → {L} mm")
    lc = D["led_cable"]
    print(f"  LED  기판({lc['side']} 단자) → UNO Q의 Qwiic 단자: 길 따라 {lc['path_mm']} mm → {lc['buy_mm']} mm Qwiic 케이블")
    c = D["screws"]
    print(f"나사(M2 × {P.fastener.len:g} 접시머리 셀프태핑): 서보 몸체 {c['servo_body']} + 혼 {c['horn']} + 덮개 {c['lid']} + 머리 {c['head']} + 몸통 안 {c['inner']} + 손 {c['hand']} = {c['total']}개")
    print(f"걸리는 곳 {bad}")


if __name__ == "__main__":
    import sys
    if "figure" in sys.argv:
        from cad.v2.params import ROOT
        print(figure(load(), ROOT / "out" / "v2" / "cad" / "assembly.png"))
    else:
        main()
