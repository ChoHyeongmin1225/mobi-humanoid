"""W2 학습용 모델: 5-1 최종 MJCF(sim/mjcf/robot_stage3_xmc.xml)에서 몸마다 질량·관성만 뽑고 접촉을 단순하게 바꾼 MJCF를 만든다.

    python -m sim.walk.rl_model          # → sim/mjcf/robot_walk_flat.xml, robot_walk_rocker.xml (생성 파일 — 손으로 고치지 않는다)

문서 'MuJoCo RL 설계': 학습용은 접촉을 단순화(발은 뒤꿈치·가운데·앞꿈치 3조각, 다리 자기충돌만). 판정 모델은 평가에만 쓴다.
- 질량·관성: 설계 MJCF의 형상 900여 개를 컴파일한 값(몸마다 질량, 무게중심, 주축 관성)을 <inertial>로 그대로 옮긴다 → 같은 동역학, 형상은 수십 개.
- 발(flat): 발판(100 × 60 mm)을 길이 방향 3조각 상자로. 뒤꿈치 안쪽 홈(4.5 mm)은 뒤꿈치 조각을 둘로 나눠 그대로 둔다.
- 발(rocker): 굴림 발바닥 후보 — 가운데 평평한 상자(발목 기준 x_heel ~ x_toe) + 뒤·앞에 반지름 r인 호를 얇은 상자 조각으로 이어 발판 끝까지.
  값은 params/walk.yaml rl.rocker(문서 '굴러 넘는 점 29 mm'·'반지름 0.3 L').
- 다리 자기충돌: 허벅지·정강이 캡슐과 발 조각이 반대쪽 다리의 것과만 닿는다(contype·conaffinity 비트).
- 바닥·조명은 넣지 않는다(학습 환경이 지형을 놓는다). 구동기도 넣지 않는다(학습 환경의 서보 법칙이 모터를 단다).
"""
from __future__ import annotations

import math
import re

import mujoco
import numpy as np

from cad import ROOT
from sim import walk

SRC = ROOT / "sim" / "mjcf"
SIDES = ("l", "r")
# 접촉 비트: 바닥 1, 왼다리 2, 오른다리 4. 발·다리 형상은 바닥(1)과 반대쪽 다리와만 닿는다.
LEG_BITS = {"l": (2, 1 | 4), "r": (4, 1 | 2)}


FEET = ("flat", "rocker", "toe")          # 발 종류: 평발(지금), 굴림 발(뒤꿈치·앞꿈치 호), 앞꿈치만 굴림
VARIANTS = tuple(f"{k}{s}" for s in ("", "66") for k in FEET)   # 뒤에 66이 붙으면 발 간격 66 mm 후보(문서 '발 간격')


def _f(v) -> str:
    return " ".join(f"{float(x):.7g}" for x in np.atleast_1d(v))


def split_variant(variant: str) -> tuple:
    """'rocker66' → ('rocker', 66.0), 'flat' → ('flat', None)."""
    mo = re.fullmatch(r"(flat|rocker|toe)(\d+)?", variant)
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
        main = m.geom(f"{side}_foot__sole")                       # 앞 큰 판(뒤꿈치 홈 앞까지)
        xm = float(m.geom_pos[main.id][0] - m.geom_size[main.id][0])
        third = (x1 - x0) / 3
        strip = m.geom(f"{side}_foot__sole_heel")                  # 뒤꿈치 홈 바깥 띠
        sy0 = float(m.geom_pos[strip.id][1] - m.geom_size[strip.id][1])
        sy1 = float(m.geom_pos[strip.id][1] + m.geom_size[strip.id][1])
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
            main = m.geom(f"{side}_foot__sole")
            xm = float(m.geom_pos[main.id][0] - m.geom_size[main.id][0])
            strip = m.geom(f"{side}_foot__sole_heel")
            sy0 = float(m.geom_pos[strip.id][1] - m.geom_size[strip.id][1])
            sy1 = float(m.geom_pos[strip.id][1] + m.geom_size[strip.id][1])
            if shape == "box":
                box("mid", xm, r["x_toe"])
                box("heel_strip", x0, xm, sy0, sy1)
            else:
                xs = np.linspace(x0 + rb, r["x_toe"], 4)           # 평평한 부분 4줄: 뒤꿈치 2 · 가운데 2
                for k, (name, x) in enumerate(zip(("heel1", "heel2", "mid1", "mid2"), xs)):
                    first = [x if sy0 <= y <= sy1 else xm + rb for y in cols] if k == 0 else None
                    ball_row(name, x, z + rb, first)
        for name, xp, sg, end in arcs:
            phi_max = math.asin(min(abs(end - xp) / R, 0.95))
            n = max(1, int(math.ceil(phi_max / dphi - 1e-9))) if shape == "box" else max(1, int(round(phi_max / dphi)))
            for k in range(n):
                arc = lambda a_: np.array([xp + sg * R * math.sin(a_), 0.0, z + R * (1 - math.cos(a_))])   # 호 위의 점
                if shape == "box":
                    phi = (k + 0.5) * dphi
                    pt = 0.5 * (arc(k * dphi) + arc((k + 1) * dphi))                                   # 현의 가운데(조각 두 끝이 호 위 — 평평한 면보다 내려오지 않는다)
                    nrm = np.array([sg * math.sin(phi), 0.0, -math.cos(phi)])                          # 바깥(아래) 법선
                    ctr = pt - nrm * t / 2
                    ang = -sg * phi                                                                     # y축 회전: 앞꿈치 조각은 앞이 들리고 뒤꿈치 조각은 뒤가 들린다
                    out.append((f"{side}_foot_{name}{k + 1}", "box", {"pos": _f([ctr[0], yc, ctr[2]]), "quat": _f([math.cos(ang / 2), 0, math.sin(ang / 2), 0]),
                                                                      "size": _f([R * math.sin(dphi / 2), hy, t / 2])}))
                else:
                    phi = phi_max * (k + 1) / n                                                         # 호 위 약 10°마다 한 줄, 마지막 줄은 발판 끝
                    nrm = np.array([sg * math.sin(phi), 0.0, -math.cos(phi)])
                    ctr = arc(phi) - nrm * rb                                                           # 공의 아랫면이 호에 닿게
                    ball_row(f"{name}{k + 1}", ctr[0], ctr[2])
    else:
        raise ValueError(variant)
    attr = {"contype": str(ct), "conaffinity": str(ca), "condim": "3", "friction": _f([C["friction"], 0.02, 0.002]), "priority": "1", "group": "3"}
    if shape == "ball":                                           # 공은 바닥과만, 발판 상자가 반대쪽 발·다리와
        attr.update({"contype": "0", "conaffinity": "1"})
        geoms = [(n, k, {**a, **attr}) for n, k, a in out]
        top = z + C["foot_col_h"]
        geoms.append((f"{side}_foot_col", "box", {"pos": _f([(x0 + x1) / 2, yc, (z + top) / 2]), "size": _f([(x1 - x0) / 2, hy, (top - z) / 2]),
                                                  "contype": str(ct), "conaffinity": str(ca & ~1), "condim": "3", "friction": _f([C["self_friction"], 0.02, 0.002]),
                                                  "group": "3"}))
        return geoms
    return [(n, k, {**a, **attr}) for n, k, a in out]


def leg_geoms(m, body: str) -> list:
    """다리 마디의 자기충돌 캡슐(몸 좌표): 허벅지·정강이."""
    C = walk.cfg()["rl"]
    P = walk.robot_params()
    side, part = body[0], body[2:]
    ln = {"thigh": P.leg.thigh, "shin": P.leg.shin}.get(part) if body[:2] in ("l_", "r_") else None
    if ln is None:
        return []
    ct, ca = LEG_BITS[side]
    return [(f"{body}_col", "capsule", {"fromto": _f([0, 0, -0.012, 0, 0, -ln / 1000.0 + 0.012]), "size": _f([C["leg_capsule_r"]]),
                                        "contype": str(ct), "conaffinity": str(ca & ~1), "condim": "3", "friction": _f([C["self_friction"], 0.02, 0.002]),
                                        "group": "3"})]


def bumps_hfield(seed: int) -> tuple:
    """요철 바닥(학습 환경과 같은 꼴 — params/walk.yaml rl.terrain·randomize.floor_mm): (자산 줄, 바닥 줄). 격자점마다 0~2×floor_mm 높이를 0.5 mm 눈금으로
    고르게 뽑고 가운데 높이가 z = 0이 되게 놓는다."""
    C = walk.cfg()
    cell, amp = float(C["rl"]["terrain"]["cell"]), float(C["randomize"]["floor_mm"]) / 1000.0
    half = 4.0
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
        geoms += leg_geoms(m, name)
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
    m = mujoco.MjModel.from_xml_path(str(SRC / "robot_walk_flat.xml"))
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
    import json
    for v in VARIANTS:
        p = SRC / f"robot_walk_{v}.xml"
        p.write_text(build(v), encoding="utf-8")
        (SRC / f"robot_walk_{v}_cpu.xml").write_text(build(v, cpu=True), encoding="utf-8")
        print(p.name, check(v))
    dst = ROOT / "sim" / "walk" / "rl" / "table.json"
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_text(json.dumps(table(), ensure_ascii=False, indent=1), encoding="utf-8")
    print(dst.name, "서보 구성", list(table()["options"]))


if __name__ == "__main__":
    main()
