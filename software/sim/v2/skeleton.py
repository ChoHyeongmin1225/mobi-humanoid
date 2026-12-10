"""v2 뼈대 모델(단계 B 크기 정하기): 후보 치수 → 상자로 된 MuJoCo 모델.

    python -m sim.v2.skeleton                 # 후보마다 질량·키·무게중심·한 발 서기 부담 표 + 그림(out/v2/)
    python -m sim.v2.skeleton --xml S         # 후보 S의 MJCF를 out/v2/S.xml로

- 모든 형상은 영점 자세(똑바로 선 자세, 팔 내림)의 세계 좌표로 적는다. x 앞, y 왼쪽, z 위, 원점 = 몸통 밑면(두 고관절 요 서보의 출력면) 가운데.
- 링크의 틀은 세계 축과 나란하고 원점은 그 링크를 매단 관절 축 위의 점이다. 관절 축은 좌우가 같은 세계 축(x · y · z)이다.
- 몸통에는 서보 다섯(고관절 요 2 · 어깨 피치 2 · 목 팬 1)과 배터리 · 보드가 **안에** 들어간다(2026-12-09 사용자 결정 5).
- 잣대 'ref'는 microban에서 잰 질량 분포(out/v2/ref_microban.json — python -m sim.v2.ref_microban)로 만든 상자 모델이다.
- 설계 환경(.venv)과 학습 환경(.venv-rl) 어느 쪽에서도 돈다(MuJoCo XML 글자만 만든다).
"""
from __future__ import annotations

import argparse
import copy
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUT = ROOT / "out" / "v2"
REF_JSON = OUT / "ref_microban.json"
CAD_JSON = HERE / "model_cad.json"          # CAD에서 뽑은 설계 모델(몸 'D') — python -m cad.v2.sim_export
MM, G = 0.001, 9.81
LEG = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
ARM = ("shoulder_pitch", "shoulder_roll", "elbow")
AXIS = {"hip_yaw": 2, "hip_roll": 0, "hip_pitch": 1, "knee": 1, "ankle_pitch": 1, "ankle_roll": 0,
        "shoulder_pitch": 1, "shoulder_roll": 0, "elbow": 1, "neck_pan": 2, "neck_tilt": 1}
MIRRORED = ("hip_yaw", "hip_roll", "ankle_roll", "shoulder_roll")     # 오른쪽은 범위의 부호가 뒤집히는 관절(x · z축)
COLOR = {"servo": "0.15 0.15 0.17 1", "print": "0.80 0.82 0.86 1", "part": "0.95 0.60 0.20 1", "phone": "0.10 0.12 0.16 1",
         "shell": "0.55 0.70 0.90 0.28", "foot": "0.80 0.82 0.86 1"}
LOOK = {"servo": "0.09 0.09 0.10 1", "print": "0.19 0.19 0.20 1", "part": "0.19 0.19 0.20 1", "phone": "0.07 0.07 0.08 1", "shell": "0.19 0.19 0.20 1",
        "foot": "0.19 0.19 0.20 1"}       # 보이는 모양의 색(로봇의 색 묶음 — 짙은 회색 몸 · 검정 서보)


def _merge(a: dict, b: dict) -> dict:
    out = copy.deepcopy(a)
    for k, v in b.items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else copy.deepcopy(v)
    return out


def sizing(profile: str | None = None) -> dict:
    """sizing.yaml(단계 B의 조건). profile = "e"면 그 위에 stage_e.yaml(본 학습의 조건)을, "f1" · "r0" · "r1"이면 발 모양 비교용 발바닥(stage_<이름>.yaml)을 덮어쓴다."""
    Y = yaml.safe_load((HERE / "sizing.yaml").read_text(encoding="utf-8"))
    if profile:                                                # "e+r0"처럼 여럿이면 차례로 덮어쓴다
        for name in profile.split("+"):
            Y = _merge(Y, yaml.safe_load((HERE / f"stage_{name}.yaml").read_text(encoding="utf-8")))
        Y["profile"] = profile
    return Y


def run_config(run) -> dict:
    """학습한 실행의 조건: 그때 run.json에 적어 둔 값 그대로(행동 관절 · 보상 · 서보 값이 그 정책과 맞아야 한다). 평가 설정(evaluate)만 지금 파일의 값을 쓴다."""
    import os
    meta = json.loads((Path(run) / "run.json").read_text(encoding="utf-8"))
    Y = meta["sizing"]
    Y["evaluate"] = sizing()["evaluate"]
    if os.environ.get("V2_PHYSICS") == "e":                    # 견줄 때만: 정책은 그대로 두고 서보의 물리만 본 학습의 것으로(부하 비례 마찰 · 명령 지연 · 전압 범위)
        E = sizing("e")
        Y["servo_model"], Y["servos"], Y["battery"] = E["servo_model"], E["servos"], E["battery"]
        Y["control"] = {**Y["control"], "lag_steps": E["control"]["lag_steps"]}
    other = os.environ.get("V2_FOOT")                          # 견줄 때만: 다른 발바닥에서 돌려 본다(예: V2_FOOT=f1 — 배운 발과 다른 발에서도 버티는지)
    if other:
        Y["foot_shape"] = None if other == "cad" else yaml.safe_load((HERE / f"stage_{other}.yaml").read_text(encoding="utf-8"))["foot_shape"]
    return Y


def body_params(name: str, Y: dict | None = None) -> dict:
    Y = Y or sizing()
    return _merge(Y["common"], Y["bodies"][name])


def body_names(Y: dict | None = None) -> tuple:
    return ("ref",) + tuple((Y or sizing())["bodies"]) + (("D",) if CAD_JSON.exists() else ())


@dataclass
class Box:
    name: str
    c: np.ndarray                 # 가운데(세계 좌표, 영점 자세, m)
    h: np.ndarray                 # 반 길이(m)
    mass: float = 0.0             # kg
    kind: str = "print"           # servo · print · part · phone · shell · foot
    collide: str = ""             # "" 없음 · "ground" 바닥만 · "leg" 바닥 + 반대쪽 다리 · "foot" 발판(바닥 + 반대쪽 다리)
    hull: np.ndarray | None = None    # 충돌 모양: 볼록 껍질의 꼭짓점(세계 좌표, 영점 자세, m) — 있으면 상자 대신 이것으로(설계 모델 'D': CAD에서 뽑은 것)
    mesh: str | None = None       # 보이는 모양: out/v2/sim_mesh/의 STL 파일 이름(영상을 그릴 때만 — 링크 좌표 mm)


@dataclass
class Link:
    name: str
    parent: str | None
    joint: str | None = None
    axis: int = 0
    anchor: np.ndarray = field(default_factory=lambda: np.zeros(3))
    range: tuple = (0.0, 0.0)
    boxes: list = field(default_factory=list)
    inertial: dict | None = None  # 잰 값이 있으면(잣대) 상자 질량 대신 쓴다: mass, com(세계), inertia(3 × 3, 세계 축)
    sites: dict = field(default_factory=dict)


def v(*a) -> np.ndarray:
    return np.array(a, dtype=float) * MM


def _servo_box(name, S, point, axis: int, long_dir, mass=None, collide="") -> Box:
    """서보 몸체 상자: 축 위의 점 point(몸체 두께 가운데), 축 방향 axis, 축에서 먼 끝 쪽 방향 long_dir(단위 벡터)."""
    L, W, T = (x * MM for x in S["size"])
    T = S["horn_to_horn"] * MM
    long_dir = np.asarray(long_dir, dtype=float)
    k = int(np.argmax(np.abs(long_dir)))
    third = 3 - axis - k
    h = np.zeros(3)
    h[axis], h[k], h[third] = T / 2, L / 2, W / 2
    c = np.asarray(point, dtype=float) + long_dir * (L / 2 - S["axis_from_end"] * MM)
    return Box(name, c, h, (S["mass"] if mass is None else mass) * MM, "servo", collide)


def _rng(Y, joint, side) -> tuple:
    lo, hi = (math.radians(x) for x in Y["ranges"][joint])
    return (-hi, -lo) if side < 0 and joint in MIRRORED else (lo, hi)


def links_v2(P: dict, Y: dict) -> list:
    """후보 치수 P → 링크 목록. 서보 질량은 서보 상자에, 출력물·부속 질량은 그 링크의 상자에 싣는다."""
    S = Y["servos"][P["servo"]]
    Mg = {k: x * MM for k, x in P["mass"].items()}          # g → kg
    sv = S["mass"] * MM
    t, leg, foot, arm, neck, head = (P[k] for k in ("trunk", "leg", "foot", "arm", "neck", "head"))
    hth = S["horn_to_horn"]
    out = []
    # ---- 몸통: 껍데기 안에 고관절 요 서보(아래층), 배터리(가운데), 어깨 피치·목 팬 서보와 보드(위층)
    trunk = Link("trunk", None)
    trunk.boxes.append(Box("shell", v(0, 0, t["h"] / 2), v(t["d"] / 2, t["w"] / 2, t["h"] / 2), Mg["shell"] + Mg["screws"], "shell", "ground"))
    for s, sd in ((1, "l"), (-1, "r")):
        trunk.boxes.append(_servo_box(f"{sd}_hip_yaw_servo", S, v(0, s * leg["hip_y"], hth / 2), 2, (-1, 0, 0)))
        trunk.boxes.append(_servo_box(f"{sd}_shoulder_servo", S, v(0, s * (t["w"] / 2 - hth / 2), t["shoulder_z"]), 1, (-1, 0, 0)))
    trunk.boxes.append(_servo_box("neck_pan_servo", S, v(0, 0, t["h"] - hth / 2), 2, (-1, 0, 0)))
    trunk.boxes.append(Box("battery", v(0, 0, hth + 2 + 10.5), v(20, 38.5, 10.5), Mg["battery"] + Mg["battery_misc"], "part"))
    trunk.boxes.append(Box("board", v(t["d"] / 2 - t["wall"] - 8, 0, t["shoulder_z"]), v(6, 22, 13), Mg["board"], "part"))
    trunk.sites["imu"] = v(0, 0, hth + 26)
    out.append(trunk)
    # ---- 다리
    for s, sd in ((1, "l"), (-1, "r")):
        y0 = s * leg["hip_y"]
        C = v(leg["hip_fwd"], y0, -leg["hip_drop"])                       # 고관절 롤 · 피치 축이 만나는 점
        K = C + v(0, 0, -leg["thigh"])
        A = K + v(0, 0, -leg["shank"])
        lk = Link(f"{sd}_hip_yaw_link", "trunk", f"{sd}_hip_yaw", 2, v(0, y0, 0), _rng(Y, "hip_yaw", s))
        lk.boxes.append(Box("yoke", v(leg["hip_fwd"] / 2, y0, -4), v(20 + leg["hip_fwd"] / 2, 16, 4), Mg["hip_yoke"], "print", "leg"))
        out.append(lk)
        lk = Link(f"{sd}_hip_roll_link", f"{sd}_hip_yaw_link", f"{sd}_hip_roll", 0, C, _rng(Y, "hip_roll", s))
        lk.boxes.append(Box("block", C + v(-6, 0, 0), v(23, 15.5, 15), 2 * sv + Mg["hip_block"], "servo", "leg"))
        out.append(lk)
        lk = Link(f"{sd}_thigh", f"{sd}_hip_roll_link", f"{sd}_hip_pitch", 1, C, _rng(Y, "hip_pitch", s))
        lk.boxes.append(Box("link", (C + K) / 2, v(7, 16.5, leg["thigh"] / 2 - 2), Mg["thigh"] * leg["thigh"] / 62.0, "print", "leg"))
        out.append(lk)
        lk = Link(f"{sd}_shin", f"{sd}_thigh", f"{sd}_knee", 1, K, _rng(Y, "knee", s))
        lk.boxes.append(_servo_box("knee_servo", S, K, 1, (0, 0, -1), collide="leg"))
        lk.boxes.append(Box("link", (K + A) / 2 + v(0, 0, -8), v(8, 15.5, leg["shank"] / 2 - 12), Mg["shin"] * leg["shank"] / 62.0, "print", "leg"))
        out.append(lk)
        lk = Link(f"{sd}_ankle_link", f"{sd}_shin", f"{sd}_ankle_pitch", 1, A, _rng(Y, "ankle_pitch", s))
        lk.boxes.append(Box("block", A + v(-6, 0, 1), v(23, 15.5, 14), 2 * sv + Mg["ankle_block"], "servo", "leg"))
        out.append(lk)
        lk = Link(f"{sd}_foot", f"{sd}_ankle_link", f"{sd}_ankle_roll", 0, A, _rng(Y, "ankle_roll", s))
        pc = A + v(foot["fwd"], 0, -leg["ankle_h"] + foot["thick"] / 2)
        lk.boxes.append(Box("plate", pc, v(foot["len"] / 2, foot["wid"] / 2, foot["thick"] / 2), Mg["foot"] * foot["len"] * foot["wid"] / (90.0 * 46.0), "foot", "foot"))
        lk.sites[f"{sd}_foot_site"] = pc + v(0, 0, -foot["thick"] / 2)
        out.append(lk)
    # ---- 팔
    for s, sd in ((1, "l"), (-1, "r")):
        Sh = v(0, s * t["w"] / 2, t["shoulder_z"])
        R = Sh + v(0, s * arm["roll_out"], -arm["roll_down"])
        E = R + v(0, 0, -arm["upper"])
        lk = Link(f"{sd}_shoulder", "trunk", f"{sd}_shoulder_pitch", 1, Sh, _rng(Y, "shoulder_pitch", s))
        lk.boxes.append(Box("yoke", Sh + v(0, s * arm["roll_out"] / 2, -arm["roll_down"] / 2), v(10, arm["roll_out"] / 2, arm["roll_down"] / 2 + 4), Mg["shoulder_yoke"], "print", "ground"))
        out.append(lk)
        lk = Link(f"{sd}_upper_arm", f"{sd}_shoulder", f"{sd}_shoulder_roll", 0, R, _rng(Y, "shoulder_roll", s))
        lk.boxes.append(Box("block", (R + E) / 2, v(11, 12, arm["upper"] / 2 + 9), 2 * sv + Mg["upper_arm"], "servo", "ground"))
        out.append(lk)
        lk = Link(f"{sd}_forearm", f"{sd}_upper_arm", f"{sd}_elbow", 1, E, _rng(Y, "elbow", s))
        lk.boxes.append(Box("link", E + v(0, 0, -arm["fore"] / 2 - 4), v(8, 9, arm["fore"] / 2 - 6), Mg["forearm"], "print", "ground"))
        out.append(lk)
    # ---- 목과 머리(폰)
    N = v(0, 0, t["h"])
    T = N + v(0, 0, neck["tilt_up"])
    lk = Link("neck", "trunk", "neck_pan", 2, N, _rng(Y, "neck_pan", 1))
    lk.boxes.append(_servo_box("tilt_servo", S, T, 1, (-1, 0, 0), mass=S["mass"] + P["mass"]["neck_yoke"], collide="ground"))
    out.append(lk)
    lk = Link("head", "neck", "neck_tilt", 1, T, _rng(Y, "neck_tilt", 1))
    ph = head["phone"]
    pc = T + v(head["fwd"], 0, head["up"])
    lk.boxes.append(Box("phone", pc, v(ph[0] / 2, ph[1] / 2, ph[2] / 2), max(head["phone_g"], 1e-3) * MM, "phone", "ground"))
    lk.boxes.append(Box("mount", pc + v(-ph[0] / 2 - 4, 0, -12), v(4, 30, 26), head["mount_g"] * MM, "print", "ground"))
    out.append(lk)
    return out


def links_ref(Y: dict, path: Path = REF_JSON) -> list:
    """잣대: microban에서 잰 질량·무게중심·관성 그대로. 형상은 그쪽 시뮬 모델의 충돌 형상을 감싼 볼록 껍질(V2_SHAPES=box면 겉 상자 — 없으면 무게중심 둘레 작은 상자)."""
    import os
    if not path.exists():
        raise FileNotFoundError(f"{path} 없음 — python -m sim.v2.ref_microban 을 먼저 돌린다(vendor/reference/microban 필요)")
    D = json.loads(path.read_text(encoding="utf-8"))
    cad_shapes = os.environ.get("V2_SHAPES", "cad") == "cad"
    out = []
    for l in D["links"]:
        nm = l["name"]
        lk = Link(nm, l["parent"], l.get("joint"), l.get("axis", 0), np.array(l.get("anchor", [0, 0, 0]), dtype=float), tuple(l.get("range", (0, 0))))
        lk.inertial = {"mass": l["mass"], "com": np.array(l["com"]), "inertia": np.array(l["inertia"])}
        com = np.array(l["com"])
        if l["col_lo"] is not None:
            lo, hi = np.array(l["col_lo"]), np.array(l["col_hi"])
            c, h = (lo + hi) / 2, np.maximum((hi - lo) / 2, 0.002)
        else:
            c, h = com, v(9, 9, 12)
        is_leg = nm[:2] in ("l_", "r_") and nm[2:] in ("hip_yaw_link", "hip_roll_link", "thigh", "shin", "ankle_link", "foot")
        if nm == "trunk":
            kind, col = "shell", "ground"
        elif nm.endswith("_foot"):
            kind, col = "foot", "foot"
        else:
            kind, col = "servo" if l["mass"] > 0.03 else "print", "leg" if is_leg else "ground"
        hull = np.array(l["hull"], dtype=float) if (cad_shapes and l.get("hull")) else None
        lk.boxes.append(Box("plate" if kind == "foot" else "box", c, h, 0.0, kind, col, hull))
        if nm.endswith("_foot"):
            lk.sites[f"{nm[0]}_foot_site"] = np.array([c[0], c[1], c[2] - h[2]])
        if nm == "trunk":
            lk.sites["imu"] = np.array(D["imu"])
        out.append(lk)
    # 그쪽 고관절 요 범위(−60 ~ 240°)는 학습에 쓰기엔 너무 넓다 — 후보와 같은 범위로 줄인다
    for lk in out:
        if lk.joint and lk.joint.endswith("hip_yaw"):
            lk.range = _rng(Y, "hip_yaw", 1 if lk.joint.startswith("l_") else -1)
        if lk.joint and lk.joint.endswith("shoulder_pitch"):
            lk.range = _rng(Y, "shoulder_pitch", 1)
    return out


def foot_hull(hull: np.ndarray, lo: np.ndarray, hi: np.ndarray, ankle_x: float, shape) -> np.ndarray:
    """발 모양 비교(2026-12-10 사용자: "굴림발이 더 좋다면 굴림발로") — CAD 발의 볼록 껍질에서 발바닥만 바꾼 것. 단위 m, 세계 좌표(영점 자세).

    shape: {"outline": "cad" | "box" | "squircle", "n": 8, "rocker": {"flat": [뒤, 앞], "heel_r", "toe_r", "heel_deg"}} — 값은 발목 축 기준 mm.
    - outline box: 발바닥 윤곽을 겉 상자의 네모로(네모에 가까운 평발 — 디딜 수 있는 넓이의 위쪽 끝). 꼭짓점이 넷뿐이라 기울면 모서리 선으로만 닿는다(딱딱한 바닥).
    - outline squircle: 같은 겉 상자에 내접하는 둥근 네모(|x/a|^n + |y/b|^n = 1 — 변이 살짝 볼록해 꼭짓점이 촘촘히 남는다). 지금 발처럼 기울어도 여러 점으로 닿는다
      (물리 엔진은 가장 깊은 꼭짓점에서 1 mm 안의 꼭짓점들을 접촉점으로 쓴다 — 얇은 고무 밑창처럼 군다). 윤곽만의 차이를 볼 때 쓴다.
    - rocker: 가운데(flat)만 평평하고 앞뒤는 호(굴림발). 뒤꿈치 호는 heel_deg에서 끝나고 그 뒤는 그 기울기로 곧게 올라간다(v1의 굴림 발판과 같은 꼴).
      sole이 없으면 발판이 그 호를 따라 위로 굽은 것으로 친다(이상적인 모양 — 뒤꿈치 쪽은 발목 롤 서보 밑이라 실제로는 그렇게 굽힐 수 없다).
    - sole(mm): 만들 수 있는 굴림발 — 지금 발판은 그대로 두고 그 밑에 두께 sole의 밑창을 덧댄다(옆으로 눕혀 뽑는 부품). 밑창은 가운데에서 가장 두껍고, 호가 발판 밑면에
      닿는 곳에서 끝난다. 로봇은 그만큼 키가 커진다(발 자리 site도 같이 내린다 — links_cad). outline oct(chamfer mm)는 그 밑창의 윤곽(모서리를 딴 네모 — 눕혀 뽑을 수 있는 꼴).
    """
    from scipy.spatial import ConvexHull
    z0 = float(hull[:, 2].min())
    sole = hull[hull[:, 2] < z0 + 1e-4][:, :2]
    upper = hull[hull[:, 2] >= z0 + 1e-4]
    if shape.get("outline") == "box":
        ring = np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]])
    elif shape.get("outline") == "oct":                        # 모서리를 딴 네모
        c = float(shape.get("chamfer", 8.0)) * 1e-3
        ring = np.array([[lo[0] + c, lo[1]], [hi[0] - c, lo[1]], [hi[0], lo[1] + c], [hi[0], hi[1] - c], [hi[0] - c, hi[1]], [lo[0] + c, hi[1]], [lo[0], hi[1] - c], [lo[0], lo[1] + c]])
    elif shape.get("outline") == "squircle":
        n = float(shape.get("n", 8))
        c, h = (lo[:2] + hi[:2]) / 2, (hi[:2] - lo[:2]) / 2
        t = np.linspace(0.0, 2 * math.pi, 96, endpoint=False)
        ring = np.c_[c[0] + h[0] * np.sign(np.cos(t)) * np.abs(np.cos(t)) ** (2 / n), c[1] + h[1] * np.sign(np.sin(t)) * np.abs(np.sin(t)) ** (2 / n)]
    else:
        ring = sole[ConvexHull(sole).vertices]
    R = shape.get("rocker")

    def lift(x: np.ndarray) -> np.ndarray:                     # 발바닥이 바닥에서 뜨는 높이(m)
        if not R:
            return np.zeros_like(x)
        u = (x - ankle_x) * 1e3
        b, f = R["flat"]
        rt, rh, a = float(R["toe_r"]), float(R["heel_r"]), math.radians(R.get("heel_deg", 90.0))
        d = np.clip(u - f, 0.0, rt * 0.999)
        toe = rt - np.sqrt(rt * rt - d * d)
        e = np.clip(b - u, 0.0, None)
        knee = rh * math.sin(a)                                # 호가 끝나는 자리(그 뒤는 곧게)
        heel = np.where(e <= knee, rh - np.sqrt(np.clip(rh * rh - np.minimum(e, knee) ** 2, 0.0, None)), rh * (1 - math.cos(a)) + (e - knee) * math.tan(a))
        return (toe + heel) * 1e-3

    # 윤곽을 앞뒤로 2 mm마다 잘라, 그 자리의 좌우 끝을 발바닥 높이에 놓는다
    xs = np.unique(np.r_[np.arange(ring[:, 0].min(), ring[:, 0].max(), 0.002), ring[:, 0].max(), ring[:, 0]])
    closed = np.vstack([ring, ring[:1]])
    pts = []
    for x in xs:
        ys = []
        for (x0, y0), (x1, y1) in zip(closed[:-1], closed[1:]):
            if min(x0, x1) - 1e-12 <= x <= max(x0, x1) + 1e-12:
                ys.append(y0 if abs(x1 - x0) < 1e-12 else y0 + (y1 - y0) * (x - x0) / (x1 - x0))
                if abs(x1 - x0) < 1e-12:
                    ys.append(y1)
        if ys:
            pts += [(x, min(ys)), (x, max(ys))]
    pts = np.vstack([np.array(pts), ring])
    t0 = float(shape.get("sole", 0.0)) * 1e-3
    if t0 > 0:                                                 # 덧댄 밑창: 발판(원래 껍질)은 그대로, 그 밑에 밑창의 아랫면
        bottom = np.c_[pts, z0 - t0 + np.minimum(lift(pts[:, 0]), t0)]
        P = np.vstack([bottom, hull])
        return P[ConvexHull(P).vertices]
    bottom = np.c_[pts, z0 + lift(pts[:, 0])]
    upper = upper.copy()
    upper[:, 2] = np.maximum(upper[:, 2], z0 + lift(upper[:, 0]) + 1e-4)       # 굽은 발바닥보다 낮은 윗부분은 그 위로 올린다
    P = np.vstack([bottom, upper])
    return P[ConvexHull(P).vertices]


def links_cad(path: Path = CAD_JSON, shapes: str | None = None, foot: dict | None = None) -> list:
    """설계 모델 'D': CAD(hardware/cad/v2)에서 뽑은 질량 · 무게중심 · 관성 · 관절 자리 · 모양.

    shapes = "cad"(기본): 충돌 모양이 CAD 부품의 볼록 껍질(서보는 상자). "box": 예전처럼 부품마다 겉 상자 하나(환경 변수 V2_SHAPES=box — 견줄 때만).
    foot: 발 모양 비교용으로 발바닥만 바꾼다(foot_hull — 조건 파일의 foot_shape). 없으면 CAD 그대로.
    """
    import os
    shapes = shapes or os.environ.get("V2_SHAPES", "cad")
    D = json.loads(path.read_text(encoding="utf-8"))
    leg = ("hip_yaw_link", "hip_roll_link", "thigh", "shin", "ankle_link", "foot")
    out = []
    for l in D["links"]:
        nm = l["name"]
        lk = Link(nm, l["parent"], l.get("joint"), l.get("axis", 0), np.array(l.get("anchor", [0, 0, 0]), dtype=float), tuple(l.get("range", (0, 0))))
        I = l["inertial"]
        lk.inertial = {"mass": I["mass"], "com": np.array(I["com"]), "inertia": np.array(I["inertia"])}
        is_leg = nm[:2] in ("l_", "r_") and nm[2:] in leg
        for b in l["boxes"]:
            lo, hi = np.array(b["lo"]), np.array(b["hi"])
            kind, col, bn = b["kind"], "leg" if is_leg else "ground", b["name"]
            if kind == "accent":                               # 보이기만 하는 것(가슴 삼각형 · 화면의 눈) — 충돌 없음
                col = ""
            if nm.endswith("_foot") and kind == "print":
                kind, col, bn = "foot", "foot", "plate"
            hull = np.array(b["hull"].split(), dtype=float).reshape(-1, 3) if (b.get("hull") and shapes == "cad") else None
            if foot and hull is not None and bn == "plate":
                hull = foot_hull(hull, lo, hi, float(lk.anchor[0]), foot)
                if foot.get("sole"):                           # 덧댄 밑창: 겉 상자도 그만큼 아래로, 밑창의 무게를 발에 더한다(밑창 가운데의 점 질량으로)
                    t0, ms = float(foot["sole"]) * 1e-3, float(foot.get("sole_mass", 0.0))
                    lo = lo - np.array([0.0, 0.0, t0])
                    if ms > 0:
                        pt = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2] + t0 / 2])
                        M, c0, I0 = lk.inertial["mass"], lk.inertial["com"], lk.inertial["inertia"]
                        c1 = (M * c0 + ms * pt) / (M + ms)
                        shift = lambda mass, dv: mass * (float(dv @ dv) * np.eye(3) - np.outer(dv, dv))
                        lk.inertial = {"mass": M + ms, "com": c1, "inertia": I0 + shift(M, c0 - c1) + shift(ms, pt - c1)}
            lk.boxes.append(Box(bn, (lo + hi) / 2, (hi - lo) / 2, 0.0, kind, col, hull, b.get("mesh")))
        lk.sites = {k: np.array(x) for k, x in l.get("sites", {}).items()}
        if foot and foot.get("sole") and nm.endswith("_foot"):
            lk.sites = {k: (x - np.array([0.0, 0.0, float(foot["sole"]) * 1e-3]) if k.endswith("_foot_site") else x) for k, x in lk.sites.items()}
        out.append(lk)
    return out


def links(name: str, Y: dict | None = None) -> list:
    Y = Y or sizing()
    if name == "ref":
        return links_ref(Y)
    if name == "D":
        return links_cad(foot=Y.get("foot_shape"))
    return links_v2(body_params(name, Y), Y)


def servo_of(name: str, Y: dict | None = None) -> dict:
    """그 몸이 쓰는 서보 값. 환경 변수 V2_SERVO_AS="HD1910:HD1910_fit"이 있으면 그 서보를 다른 값 묶음으로 바꿔 읽는다(평가에서 모터 값을 바꿔 볼 때)."""
    import os
    Y = Y or sizing()
    key = "XL330" if name == "ref" else json.loads(CAD_JSON.read_text(encoding="utf-8"))["servo"] if name == "D" else body_params(name, Y)["servo"]
    if name != "ref" and Y.get("servo_model", {}).get("servo"):       # 본 학습: 마찰을 따로 넣는 서보 값 묶음(토크 상한에서 마찰을 빼지 않은 것)
        key = Y["servo_model"]["servo"]
    swap = dict(x.split(":") for x in os.environ.get("V2_SERVO_AS", "").split(",") if x)
    return Y["servos"][swap.get(key, key)]


# ---------------------------------------------------------------- MJCF
def _f(a) -> str:
    return " ".join(f"{float(x):.6g}" for x in a)


def _bits(col: str, link: str) -> tuple:
    if not col:
        return 0, 0
    if col in ("leg", "foot"):
        return (3, 0) if link.startswith("l_") else (1, 2)      # 왼다리 × 오른다리만 서로 닿는다(같은 다리 안은 닿지 않는다)
    return 1, 0


MESH_DIR = OUT / "sim_mesh"         # 보이는 모양(STL) — python -m cad.v2.sim_export가 쓴다


def mjcf(lks: list, model: str = "mobi_v2", base_z: float = 0.3, joint_pos: dict | None = None, visual: bool = False, foot_priority: int = 0) -> str:
    """링크 목록 → MJCF 글자. 구동기는 넣지 않는다(학습 환경이 붙인다). joint_pos를 주면 그 자세를 keyframe 'stand'로 적는다.

    충돌 모양: 볼록 껍질이 있는 것은 그 꼭짓점으로 만든 mesh(MuJoCo가 볼록 껍질로 쓴다), 없으면 상자.
    visual: 보이는 모양(CAD 삼각망)을 더하고 충돌 모양은 감춘다 — 영상을 그릴 때(학습에는 쓰지 않는다. STL이 없는 부품은 충돌 모양이 그대로 보인다).
    foot_priority: 발판 geom의 접촉 우선순위. 1이면 발 – 바닥 접촉에 발판의 마찰 계수가 쓰인다(0이면 MuJoCo가 두 면 가운데 큰 값을 쓴다 — 바닥이 1.0이라
    발 마찰을 낮게 흔들어도 1.0 아래로 내려가지 않는다). 조건 파일의 contact.foot_priority.
    """
    by = {l.name: l for l in lks}
    kids: dict = {}
    for l in lks:
        kids.setdefault(l.parent, []).append(l)
    assets = []
    L = [f'<mujoco model="{model}">', '  <compiler angle="radian" autolimits="true"/>', '  <option timestep="0.005"/>',
         '  <default><geom type="box" group="2" condim="3" friction="1.0 0.005 0.0001"/><joint damping="0"/></default>', "@assets@", "  <worldbody>"]

    def emit(l: Link, ind: int):
        sp = "  " * ind
        pa = by[l.parent].anchor if l.parent else np.zeros(3)
        pos = l.anchor - pa + (np.array([0, 0, base_z]) if l.parent is None else 0)
        L.append(f'{sp}<body name="{l.name}" pos="{_f(pos)}">')
        if l.parent is None:
            L.append(f'{sp}  <freejoint name="root"/>')
        else:
            ax = np.eye(3)[l.axis]
            L.append(f'{sp}  <joint name="{l.joint}" type="hinge" axis="{_f(ax)}" range="{_f(l.range)}"/>')
        if l.inertial:
            I = l.inertial["inertia"]
            L.append(f'{sp}  <inertial pos="{_f(l.inertial["com"] - l.anchor)}" mass="{l.inertial["mass"]:.6g}" '
                     f'fullinertia="{_f([I[0][0], I[1][1], I[2][2], I[0][1], I[0][2], I[1][2]])}"/>')
        for b in l.boxes:
            ct, ca = _bits(b.collide, l.name)
            mass = "" if l.inertial else f' mass="{b.mass:.6g}"'
            gname = f"{l.name}_{b.name}"
            if b.kind == "accent":                             # 영상을 그릴 때만 넣는다(빛나는 민트)
                if visual and b.mesh and (MESH_DIR / b.mesh).exists():
                    assets.append(f'    <mesh name="{gname}_look" file="{MESH_DIR / b.mesh}" scale="0.001 0.001 0.001"/>')
                    L.append(f'{sp}  <geom name="{gname}_look" type="mesh" mesh="{gname}_look" group="1" material="glow" contype="0" conaffinity="0" mass="0"/>')
                continue
            seen = visual and b.mesh and (MESH_DIR / b.mesh).exists()                # 보이는 모양이 따로 있으면 충돌 모양은 감춘다(무리 3)
            hide = ' group="3"' if seen else ""
            if foot_priority and b.kind == "foot":
                hide += f' priority="{int(foot_priority)}"'
            if b.hull is not None:
                assets.append(f'    <mesh name="{gname}" vertex="{" ".join(f"{x:.5f}" for x in (b.hull - l.anchor).ravel())}"/>')
                L.append(f'{sp}  <geom name="{gname}" type="mesh" mesh="{gname}"{mass}{hide} rgba="{COLOR[b.kind]}" contype="{ct}" conaffinity="{ca}"/>')
            else:
                L.append(f'{sp}  <geom name="{gname}" pos="{_f(b.c - l.anchor)}" size="{_f(b.h)}"{mass}{hide} rgba="{COLOR[b.kind]}" contype="{ct}" conaffinity="{ca}"/>')
            if seen:
                assets.append(f'    <mesh name="{gname}_look" file="{MESH_DIR / b.mesh}" scale="0.001 0.001 0.001"/>')
                L.append(f'{sp}  <geom name="{gname}_look" type="mesh" mesh="{gname}_look" group="1" rgba="{LOOK.get(b.kind, COLOR[b.kind])}" contype="0" conaffinity="0" mass="0"/>')
        for sn, p in l.sites.items():
            L.append(f'{sp}  <site name="{sn}" pos="{_f(p - l.anchor)}" size="0.004"/>')
        for k in kids.get(l.name, []):
            emit(k, ind + 1)
        L.append(f"{sp}</body>")

    emit(kids[None][0], 2)
    L += ["  </worldbody>", "  <sensor>", '    <gyro name="imu_ang_vel" site="imu"/>', '    <velocimeter name="imu_lin_vel" site="imu"/>',
          '    <subtreeangmom name="root_angmom" body="trunk"/>', "  </sensor>"]
    if joint_pos is not None:
        js = [l.joint for l in _dfs(lks)]
        L += ["  <keyframe>", f'    <key name="stand" qpos="0 0 {base_z:.6g} 1 0 0 0 {_f([joint_pos.get(j, 0.0) for j in js])}"/>', "  </keyframe>"]
    L.append("</mujoco>")
    if visual:
        assets.insert(0, '    <material name="glow" rgba="0.30 0.95 0.68 1" emission="0.45" specular="0"/>')
    L[L.index("@assets@")] = ("  <asset>\n" + "\n".join(assets) + "\n  </asset>") if assets else ""
    return "\n".join(L) + "\n"


def _dfs(lks: list) -> list:
    """모델의 관절 순서(몸통 다음 링크부터 깊이 우선 — MuJoCo가 읽는 순서와 같다)."""
    kids: dict = {}
    for l in lks:
        kids.setdefault(l.parent, []).append(l)
    out = []

    def go(n):
        for k in kids.get(n, []):
            out.append(k)
            go(k.name)
    go("trunk")
    return out


def joints(lks: list) -> tuple:
    return tuple(l.joint for l in _dfs(lks))


# ---------------------------------------------------------------- 서기 자세 · 요약
def stand(lks: list, Y: dict) -> dict:
    """서기 자세: 무릎을 조금 굽히고(stance.knee), 발바닥은 평평하게, 무게중심(x)이 두 발판 가운데 위에 오게 고관절 피치를 푼다."""
    import mujoco
    st = Y["stance"]
    m = mujoco.MjModel.from_xml_string(mjcf(lks))
    d = mujoco.MjData(m)
    names = joints(lks)
    adr = {j: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in names}
    kn, rl = math.radians(st["knee"]), math.radians(st["hip_roll"])
    sites = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"{sd}_foot_site") for sd in "lr"]

    def pose(hp):
        q = {}
        for s, sd in ((1, "l"), (-1, "r")):
            q.update({f"{sd}_hip_pitch": hp, f"{sd}_knee": kn, f"{sd}_ankle_pitch": -(hp + kn), f"{sd}_hip_roll": s * rl, f"{sd}_ankle_roll": -s * rl,
                      f"{sd}_shoulder_roll": s * math.radians(st["shoulder_roll"]), f"{sd}_elbow": math.radians(st["elbow"])})
        return {k: x for k, x in q.items() if k in adr}

    def err(hp):
        d.qpos[:] = m.qpos0
        for j, x in pose(hp).items():
            d.qpos[adr[j]] = x
        mujoco.mj_forward(m, d)
        return float(d.subtree_com[1][0] - np.mean([d.site_xpos[s][0] for s in sites]))

    lo, hi = -kn - 0.6, 0.6
    flo, fhi = err(lo), err(hi)
    assert flo * fhi < 0, (flo, fhi)
    for _ in range(60):
        mid = (lo + hi) / 2
        fm = err(mid)
        lo, flo, hi, fhi = (mid, fm, hi, fhi) if flo * fm > 0 else (lo, flo, mid, fm)
    hp = (lo + hi) / 2
    err(hp)
    sole = float(np.mean([d.site_xpos[s][2] for s in sites]))
    base_z = float(d.xpos[1][2] - sole)
    top = max(float((d.geom_xpos[g] + np.abs(d.geom_xmat[g].reshape(3, 3)) @ m.geom_size[g])[2]) for g in range(m.ngeom))
    return {"joint_pos": {j: float(x) for j, x in pose(hp).items()}, "base_z": base_z, "com_h": float(d.subtree_com[1][2] - sole),
            "height": float(top - sole), "mass": float(m.body_subtreemass[1])}


def model_xml(name: str, Y: dict | None = None, visual: bool = False) -> tuple:
    """(MJCF 글자, 서기 자세 요약) — 몸통을 서기 높이에 두고 keyframe 'stand'를 적는다. visual: 보이는 모양(CAD 삼각망)을 더한다(영상용)."""
    Y = Y or sizing()
    lks = links(name, Y)
    st = stand(lks, Y)
    return mjcf(lks, f"mobi_v2_{name}", st["base_z"] + 0.002, st["joint_pos"], visual=visual, foot_priority=int((Y.get("contact") or {}).get("foot_priority", 0))), st


def one_leg(name: str, Y: dict | None = None, knee_deg: float = 30.0) -> dict:
    """한 발 서기(무게중심이 디딘 발목 위, 몸통 똑바로, 디딘 무릎 knee_deg)에서 디딘 다리 관절이 버티는 토크와 서보 상한 대비 비율."""
    import mujoco
    from scipy.optimize import least_squares
    Y = Y or sizing()
    lks = links(name, Y)
    lim = servo_of(name, Y)["torque_limit"]
    m = mujoco.MjModel.from_xml_string(mjcf(lks))
    d = mujoco.MjData(m)
    jid = {j: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in joints(lks)}
    foot = m.jnt_bodyid[jid["r_ankle_roll"]]
    k = math.radians(knee_deg)

    def put(x):
        d.qpos[:] = m.qpos0
        for j, val in (("r_hip_pitch", x[0]), ("r_knee", k), ("r_ankle_pitch", x[1]), ("r_hip_roll", x[2]), ("r_ankle_roll", x[3])):
            d.qpos[m.jnt_qposadr[jid[j]]] = val
        mujoco.mj_forward(m, d)

    def res(x):
        put(x)
        R = d.xmat[foot].reshape(3, 3)
        c = d.subtree_com[1]
        return [R[0, 2], R[1, 2], (c[0] - d.xanchor[jid["r_ankle_pitch"]][0]) * 20.0, (c[1] - d.xanchor[jid["r_ankle_roll"]][1]) * 20.0]

    best = min((least_squares(res, [-k / 2, -k / 2, a, -a], xtol=1e-12, ftol=1e-12) for a in (-0.2, 0.2)), key=lambda r: r.cost)
    put(best.x)
    out = {}
    for j in ("r_hip_roll", "r_hip_pitch", "r_knee", "r_ankle_pitch"):
        distal, b = set(), int(m.jnt_bodyid[jid[j]])
        for q in range(m.nbody):
            p = q
            while p != 0 and p != b:
                p = m.body_parentid[p]
            if p == b:
                distal.add(q)
        tau = sum(np.dot(d.xaxis[jid[j]], np.cross(d.xipos[q] - d.xanchor[jid[j]], [0, 0, -m.body_mass[q] * G])) for q in range(1, m.nbody) if q not in distal)
        out[j[2:]] = {"hold": abs(float(tau)), "use": abs(float(tau)) / lim}
    return out


def summary(name: str, Y: dict | None = None) -> dict:
    Y = Y or sizing()
    lks = links(name, Y)
    st = stand(lks, Y)
    by = {l.name: l for l in lks}
    sole = min(float(b.c[2] - b.h[2]) for l in lks for b in l.boxes)
    leg_len = float(by["l_thigh"].anchor[2] - sole)
    one = one_leg(name, Y)
    plate = next(b for b in by["l_foot"].boxes if b.kind == "foot")
    return {"name": name, "mass_g": st["mass"] * 1000, "height_mm": st["height"] * 1000, "com_h_mm": st["com_h"] * 1000, "leg_mm": leg_len * 1000,
            "thigh_mm": float(np.linalg.norm(by["l_shin"].anchor - by["l_thigh"].anchor)) * 1000,
            "shank_mm": float(np.linalg.norm(by["l_ankle_link"].anchor - by["l_shin"].anchor)) * 1000,
            "foot_mm": [float(plate.h[0] * 2000), float(plate.h[1] * 2000)], "stand_z_mm": st["base_z"] * 1000,
            "servo": {"ref": "XL330", "D": "HD1910_fit"}.get(name) or body_params(name, Y)["servo"], "torque_limit": servo_of(name, Y)["torque_limit"],
            "one_leg_knee30": one, "stand_pose_deg": {j: math.degrees(x) for j, x in st["joint_pos"].items() if abs(x) > 1e-9}}


# ---------------------------------------------------------------- 그림
def figure(names, path: Path, Y: dict | None = None):
    """후보들을 같은 축척으로 정면 · 옆에서. 몸통 껍데기는 반투명이라 안에 든 서보 · 배터리 · 보드가 보인다."""
    import os
    os.environ.setdefault("MUJOCO_GL", "egl")
    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    Y = Y or sizing()
    font = lambda n: ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", n)
    H, ph, pw = 0.50, 1300, 560
    cols = []
    for nm in names:
        xml, st = model_xml(nm, Y)
        xml = xml.replace("<worldbody>", '<asset><texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="64" height="384"/></asset>\n  '
                          '<visual><global offwidth="1400" offheight="1400"/><headlight ambient="0.45 0.45 0.45" diffuse="0.5 0.5 0.5" specular="0 0 0"/></visual>\n  <worldbody>')
        m = mujoco.MjModel.from_xml_string(xml)
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        d.qpos[2] = st["base_z"]
        mujoco.mj_forward(m, d)
        row = []
        for az in (180, 90):
            r = mujoco.Renderer(m, height=ph, width=pw)
            cam = mujoco.MjvCamera()
            cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            cam.lookat[:] = [0, 0, 0.235]
            cam.azimuth, cam.elevation, cam.distance, cam.orthographic = az, 0, 3.0, 1
            m.vis.global_.orthographic, m.vis.global_.fovy = 1, H
            r.update_scene(d, camera=cam)
            r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
            row.append(Image.fromarray(r.render().copy()))
            r.close()
        im = Image.new("RGB", (2 * pw, ph), "white")
        im.paste(row[0], (0, 0))
        im.paste(row[1], (pw, 0))
        dr = ImageDraw.Draw(im)
        dr.text((14, 10), nm, fill=(15, 15, 15), font=font(40))
        dr.text((14, 58), f"{st['height'] * 1000:.0f} mm, {st['mass'] * 1000:.0f} g", fill=(15, 15, 15), font=font(26))
        dr.text((14, 92), "front | side", fill=(90, 90, 90), font=font(22))
        px = ph * 0.1 / H
        dr.rectangle([14, ph - 30, 14 + px, ph - 24], fill=(15, 15, 15))
        dr.text((14, ph - 62), "100 mm", fill=(15, 15, 15), font=font(22))
        cols.append(im)
    out = Image.new("RGB", (sum(c.size[0] for c in cols), ph), "white")
    x = 0
    for c in cols:
        out.paste(c, (x, 0))
        x += c.size[0]
    path.parent.mkdir(parents=True, exist_ok=True)
    out.save(path)
    return path


def torso_figure(name: str, path: Path, Y: dict | None = None):
    """몸통 안 배치: 껍데기를 반투명하게 두고 앞 · 뒤 3/4에서. 서보 다섯(고관절 요 2 · 어깨 피치 2 · 목 팬 1), 배터리, 보드가 안에 있다."""
    import os
    os.environ.setdefault("MUJOCO_GL", "egl")
    import mujoco
    from PIL import Image, ImageDraw, ImageFont
    Y = Y or sizing()
    font = lambda n: ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", n)
    xml = mjcf(links(name, Y), f"mobi_v2_{name}", 0.3)
    xml = xml.replace("<worldbody>", '<asset><texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="64" height="384"/></asset>\n  '
                      '<visual><global offwidth="1400" offheight="1400"/><headlight ambient="0.45 0.45 0.45" diffuse="0.5 0.5 0.5" specular="0 0 0"/></visual>\n  <worldbody>')
    m = mujoco.MjModel.from_xml_string(xml)
    for g in range(m.ngeom):
        gn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)
        if gn.startswith("trunk_") and gn.endswith("_servo"):
            m.geom_rgba[g] = [0.20, 0.32, 0.62, 1.0]
        elif gn == "trunk_battery":
            m.geom_rgba[g] = [0.95, 0.60, 0.20, 1.0]
        elif gn == "trunk_board":
            m.geom_rgba[g] = [0.25, 0.65, 0.35, 1.0]
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    t = body_params(name, Y)["trunk"]
    ims = []
    for az, el in ((150, -18), (30, -18), (180, 0)):
        r = mujoco.Renderer(m, height=900, width=900)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [0, 0, 0.3 + t["h"] * MM / 2 + 0.01]
        cam.azimuth, cam.elevation, cam.distance, cam.orthographic = az, el, 2.0, 1
        m.vis.global_.orthographic, m.vis.global_.fovy = 1, 0.21
        r.update_scene(d, camera=cam)
        r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
        ims.append(Image.fromarray(r.render().copy()))
        r.close()
    out = Image.new("RGB", (2700, 1060), "white")
    dr = ImageDraw.Draw(out)
    for i, (im, cap) in enumerate(zip(ims, ("front-left", "back-left", "front"))):
        out.paste(im, (900 * i, 160))
        dr.text((900 * i + 20, 122), cap, fill=(90, 90, 90), font=font(26))
    dr.text((20, 14), f"Mobi v2 torso layout ({name}): {t['w']:.0f} x {t['d']:.0f} x {t['h']:.0f} mm, five servos inside the shell", fill=(15, 15, 15), font=font(34))
    x = 20
    for col, cap in (((51, 82, 158), "servos: hip yaw x2, shoulder pitch x2, neck pan"), ((242, 153, 51), "battery 2 x 18650"), ((64, 166, 89), "board + IMU")):
        dr.rectangle([x, 70, x + 26, 96], fill=col)
        dr.text((x + 36, 68), cap, fill=(15, 15, 15), font=font(24))
        x += 76 + int(dr.textlength(cap, font=font(24)))
    path.parent.mkdir(parents=True, exist_ok=True)
    out.save(path)
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--xml", default=None, help="이 후보의 MJCF를 out/v2/<이름>.xml로 쓴다")
    ap.add_argument("--no-figure", action="store_true")
    a = ap.parse_args()
    Y = sizing()
    OUT.mkdir(parents=True, exist_ok=True)
    if a.xml:
        xml, _ = model_xml(a.xml, Y)
        (OUT / f"{a.xml}.xml").write_text(xml, encoding="utf-8")
        print(OUT / f"{a.xml}.xml")
        return
    names = [n for n in body_names(Y) if n != "ref" or REF_JSON.exists()]
    rows = [summary(n, Y) for n in names]
    (OUT / "skeleton_summary.json").write_text(json.dumps(rows, indent=1, ensure_ascii=False), encoding="utf-8")
    print(f"{'몸':5s} {'서보':7s} {'질량 g':>8s} {'키 mm':>7s} {'다리 mm':>8s} {'무게중심 mm':>11s} {'중심/다리':>9s}  한 발 서기(무릎 30°) 부담: 고관절 롤 · 피치 · 무릎 · 발목")
    for r in rows:
        o = r["one_leg_knee30"]
        print(f"{r['name']:5s} {r['servo']:7s} {r['mass_g']:8.0f} {r['height_mm']:7.0f} {r['leg_mm']:8.0f} {r['com_h_mm']:11.0f} {r['com_h_mm'] / r['leg_mm']:9.2f}  "
              + " · ".join(f"{100 * o[k]['use']:.0f}%" for k in ("hip_roll", "hip_pitch", "knee", "ankle_pitch")))
    if not a.no_figure:
        print(figure(names, OUT / "skeleton.png", Y))
        print(torso_figure("S", OUT / "torso_layout.png", Y))


if __name__ == "__main__":
    main()
