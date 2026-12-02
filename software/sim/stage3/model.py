"""단계 3 모델(SPEC 10장): 단계 2 부품 기본 형상 + 슬라이서 질량 + 나사·부속(관절 근처) + 서보 종류 → MJCF·URDF.

    python -m sim.stage3.model            # sim/mjcf/robot_stage3_{xl,xm,xc,xlg,st,xmr,xmc,xmca}.xml, sim/urdf/…

- 출력 부품 질량 = params print_mass_g(슬라이서, 오른쪽은 거울). 관성은 그 부품의 기본 형상(상자·원기둥)에 부피 비로 나눈
  질량에서 MuJoCo가 잡는다(= CAD 형상을 슬라이서 질량에 맞춤).
- 나사·인서트·패드·자석·케이블 부속 = 링크마다 CAD 구멍 수 × 개당 질량 등(cad.slicer_mass와 같은 규칙), 그 링크의 관절 축
  자리에 작은 구로 둔다.
- 서보: variant 'xl'은 20개 모두 XL430, 'xm'은 고관절 롤·무릎 4개를 XM430(질량·반사 관성), 'xc'는 그 4개를 같은 외형의
  XC430-W240(SPEC 10장 대안 서보, 나사 자리는 XL430과 같음), 'xmr'(단계 3.2 1호기 R0)은 고관절 롤 2개만 XM430,
  'xmc'(단계 3.3 R3)는 R0에 무릎 2개를 XC430-W240으로, 'xmca'(단계 3.6 R4)는 R3에 발목 롤 2개도 XC430-W240으로.
  외장 덮개 자리값은 없다(v1.11 finish.sim_exterior_placeholder_g = 0 — 3.4의 50 g 자리값 코드는 git 기록 159ab5a에).
  액추에이터는 토크 모터이고 위치 제어·속도-토크 한계는 sim.stage3.servo가 매 물리 단계 계산한다.
- 바닥에 닿는 것은 발바닥 상자(발 크기, 패드 아랫면 — v0.14 뒤꿈치 홈을 넣어 앞 큰 판 + 뒤 바깥 띠 두 상자)뿐이다. 자기 충돌은 감시(obb.yaml)가 막는다고 보고 끈다.
- MJCF 관절 한계는 기구 정지턱 자리(명령 범위 ± 5°)다. 명령 범위는 펌웨어처럼 sim.stage3.servo가 목표를 자른다 — 범위 끝에서
  짐이 걸려 처진 관절의 토크를 한계 구속이 대신 받지 않게(그러면 게이트가 토크를 작게 본다).
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from cad import ROOT
from cad.assemblies import robot as rb
from cad.params import load
from cad.parts.leg import piece_box, rocker, sole_boxes, sole_pieces

MM = 0.001
G = 0.001
OUT = ROOT / "software" / "sim" / "mjcf"
URDF = ROOT / "software" / "sim" / "urdf"
XM_JOINTS = ("hip_roll", "knee")


SOLE_PIECE = {"mid": "sole", "strip": "sole_heel", "heel": "sole_h", "toe": "sole_t", "tip": "sole_tip"}   # 굴림 발판(v0.18) 접촉 조각의 이름 — 호 조각은 뒤에 a·b·c…


def sole_ids(m, side) -> list:
    """발바닥 접촉 상자 geom 번호: 앞 큰 판 '{side}_foot__sole' + 뒤꿈치 홈 바깥 띠 '__sole_heel'(있으면, v0.14).
    굴림 발판(v0.18)이면 평평한 가운데 '__sole' + 바깥 띠 '__sole_heel' + 호 조각 '__sole_ha…'·'__sole_ta…' + 앞 끝 '__sole_tip'."""
    out = []
    for nm in ("sole", "sole_heel"):
        g = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, f"{side}_foot__{nm}")
        if g >= 0:
            out.append(int(g))
    pre = f"{side}_foot__sole_"
    out += [g for g in range(m.ngeom) if g not in out and (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith(pre)]
    return out


def _f(v):
    return " ".join(f"{x:.6g}" for x in v)


VARIANTS = {"xl": "XL430", "xm": "XM430", "xc": "XC430",      # 단계 3: 고관절 롤·무릎 4개의 서보
            "xlg": "XL430", "st": "ST3215",                      # 단계 3.1: XL430 + 고관절 롤 2:1 감속(질량만), 서보 20개 ST3215(70 g)
            "xmr": "XM430",                                      # 단계 3.2: 1호기 R0 — 고관절 롤 2개만 XM430-W350
            "xmc": "XC430",                                      # 단계 3.3: R3 — R0 + 무릎 2개 XC430-W240
            "xmca": "XC430"}                                     # 단계 3.6: R4 — R3 + 발목 롤 2개 XC430-W240(SPEC v1.9 비교, 구매 판단은 단계 5)
VARIANT_KINDS = {"xmr": {"hip_roll": "XM430"},                  # 관절 끝 이름 → 서보(나머지 XL430)
                 "xmc": {"hip_roll": "XM430", "knee": "XC430"},
                 "xmca": {"hip_roll": "XM430", "knee": "XC430", "ankle_roll": "XC430"}}


def xm_joints(variant: str) -> tuple:
    """XM430 혼(탭 8개)을 쓰는 관절."""
    if variant in VARIANT_KINDS:
        return tuple(j for j, k in VARIANT_KINDS[variant].items() if k == "XM430")
    return XM_JOINTS


def servo_kind(P, joint: str, variant: str) -> str:
    """MJCF 질량용 서보 종류. 단계 3.1의 관절별 종류(ST3215-HS 등, 같은 70 g)는 sim.stage3.servo가 실행 때 정한다."""
    if variant == "st":
        return "ST3215"
    if variant == "xlg":
        return "XL430"
    if variant in VARIANT_KINDS:
        for tail, kind in VARIANT_KINDS[variant].items():
            if joint.endswith(tail):
                return kind
        return "XL430"
    if any(joint.endswith(j) for j in XM_JOINTS):
        return VARIANTS[variant]
    return "XL430"


def gear_mass_g(P, link_joint: str, variant: str) -> float:
    """단계 3.1 (B): 고관절 롤 2:1 감속(벨트·풀리) 질량을 요 링크·롤 링크에 반씩(롤 축 자리)."""
    if variant != "xlg":
        return 0.0
    g = P.stage3.options.B.gear
    if any(link_joint.endswith(j) for j in g.joints) or any(link_joint.endswith(j) for j in ("hip_yaw",)):
        return g.mass_g / 2
    return 0.0


def part_masses(P, A, variant: str) -> dict:
    """부품 질량(g): 출력 = 슬라이서, 서보 = 종류별, 나머지 = 단계 2 값."""
    pm = dict(P.print_mass_g)
    out = {}
    for p in A["parts"]:
        if p.printed:
            key = p.name if p.name in pm else "l_" + p.name[2:]
            out[p.name] = float(pm[key])
        elif p.kind == "servo":
            joint = p.name.replace("_servo", "")
            out[p.name] = float(P.actuators[servo_kind(P, joint, variant)].mass)
        else:
            out[p.name] = float(A["masses"].get(p.name, 0.0))
    return out


def fastener_by_link(P, A, variant: str) -> dict:
    """링크마다 나사·부속·케이블 질량(g). v0.16(단계 5-1): 구멍 수 어림 대신 나사 목록(cad/fasteners.py — 규격·수량)에서 세고,
    아이들러 세트·평행 핀·너트·손나사를 더하고, 팔다리 케이블은 경로 길이(cad/cables.py)로 센다."""
    from cad import fasteners as fz
    from cad.cables import branch_mass
    from cad.slicer_mass import pad_mass
    fm = P.fastener_mass_g
    out = fz.mass_by_link(P, lambda j: servo_kind(P, j, variant), A["parts"], A["mounts"])
    for name, g in pad_mass(P, A).items():
        link = next(p.link for p in A["parts"] if p.name == name)
        out[link] = out.get(link, 0.0) + g
    for L in A["links"].values():                                   # 단계 3.1 (B) 감속 질량
        if L.joint and gear_mass_g(P, L.joint, variant):
            out[L.name] = out.get(L.name, 0.0) + gear_mass_g(P, L.joint, variant)
    # v0.9(SPEC v1.9): 머리 자석 6×3은 없앴다 — MagSafe 링 모듈은 부품 목록(magsafe_ring, 질량 head_parts.ring.mass)에 있다
    out["base_link"] = out.get("base_link", 0.0) + fm.cable_misc
    # 팔다리 서보 케이블: 가지별 길이 × 1 m 질량 + 커넥터(cad.cables.branch_mass) — 그 팔·다리 링크에 고르게. 목 가지는 몸통에
    from sim.scripts.sweep2 import limb
    bm = branch_mass(P)
    groups = {}
    for L in A["links"].values():
        groups.setdefault(limb(L.name), []).append(L.name)
    for g, names in groups.items():
        w = bm["l_hip"] + bm["l_shin"] if g.endswith("_leg") else bm["l_arm"] if g.endswith("_arm") else 0.0
        for n in names:
            out[n] = out.get(n, 0.0) + w / len(names)
    out["base_link"] += bm["neck"]
    return out


def exterior_placeholder_g(P) -> float:
    """시뮬 외장 자리값(v1.11 finish: 0). 덮개를 다시 넣는 판(공개판 선택 부품)은 3.4 자리값 코드(git 159ab5a)를 되살려 쓴다."""
    g = float(P.finish.sim_exterior_placeholder_g)
    if g:
        raise ValueError(f"finish.sim_exterior_placeholder_g = {g}: 덮개 자리값을 나눌 코드가 없다(v1.11은 0)")
    return g


def to_xml(P, A, masses, fasteners, variant, name) -> str:
    links, parts = A["links"], A["parts"]
    st = P.stage3
    children, by_link = {}, {}
    for L in links.values():
        children.setdefault(L.parent, []).append(L)
    for p in parts:
        by_link.setdefault(p.link, []).append(p)
    lo_z = min(pr.bounds()[0][2] for p in parts for pr in p.add)
    off = P.leg.axis_offsets.ankle_roll_sole

    def body(L, depth):
        ind = "  " * depth
        if L.parent is None:
            pos = (0.0, 0.0, -lo_z * MM)
        else:
            po = links[L.parent].origin
            pos = tuple((L.origin[k] - po[k]) * MM for k in range(len(L.origin)))
        out = [f'{ind}<body name="{L.name}" pos="{_f(pos)}">']
        if L.parent is None:
            out.append(f'{ind}  <freejoint name="root"/>')
            out.append(f'{ind}  <site name="imu" pos="0 0 0"/>')
        else:
            kind = servo_kind(P, L.joint, variant)
            a = P.actuators[kind]
            stop = float(P.stage2_checks.stop_margin)          # 기구 정지턱 = 명령 범위 + 5°(SPEC 8장). 범위는 펌웨어가 자른다
            rng = (L.range[0] - stop, L.range[1] + stop)
            out.append(f'{ind}  <joint name="{L.joint}" type="hinge" axis="{_f(L.axis)}" range="{_f(rng)}" '
                       f'armature="{a.armature:.6g}" frictionloss="{P.actuators.frictionloss:.6g}" damping="{P.actuators.damping:.6g}"/>')
        for p in by_link.get(L.name, []):
            vol = sum(pr.volume() for pr in p.add) or 1.0
            m = masses.get(p.name, 0.0)
            if m <= 0:
                continue
            for i, pr in enumerate(p.add):
                rel = tuple((pr.center[k] - L.origin[k]) * MM for k in range(len(pr.center)))
                gm = m * pr.volume() / vol * G
                if pr.kind == "box":
                    shape = f'type="box" size="{_f([s / 2 * MM for s in pr.size])}"'
                else:
                    r, ln = pr.size
                    q = {"x": "0.7071068 0 0.7071068 0", "y": "0.7071068 -0.7071068 0 0", "z": "1 0 0 0"}[pr.axis]
                    shape = f'type="cylinder" size="{_f([r * MM, ln / 2 * MM])}" quat="{q}"'
                out.append(f'{ind}  <geom name="{p.name}__{i}" {shape} pos="{_f(rel)}" mass="{gm:.6g}" '
                           f'contype="0" conaffinity="0" group="1" rgba="0.6 0.6 0.62 1"/>')
        fm = fasteners.get(L.name, 0.0)
        if fm > 0:
            out.append(f'{ind}  <geom name="{L.name}__fasteners" type="sphere" size="0.003" pos="0 0 0" mass="{fm * G:.6g}" '
                       f'contype="0" conaffinity="0" group="2"/>')
        if L.name.endswith("_foot"):
            sy = 1 if L.name.startswith("l_") else -1
            for nm, (x0, x1, y0, y1) in ([] if rocker(P) is not None else sole_boxes(P)):   # v0.14: 뒤꿈치 홈을 넣은 발 지지 다각형(앞 큰 판 + 뒤 바깥 띠, SPEC v1.14 8장 발)
                c = ((x0 + x1) / 2 * MM, sy * (y0 + y1) / 2 * MM, (off[2] + P.foot.sole_pad / 2) * MM)
                out.append(f'{ind}  <geom name="{L.name}__{nm}" type="box" size="{_f([(x1 - x0) / 2 * MM, (y1 - y0) / 2 * MM, P.foot.sole_pad / 2 * MM])}" '
                           f'pos="{_f(c)}" mass="0" contype="1" conaffinity="1" condim="4" friction="1 0.02 0.002" rgba="0.2 0.2 0.2 1"/>')
            for pc in (sole_pieces(P) if rocker(P) is not None else []):                      # v0.18 굴림 발판: 접촉면(평평한 가운데 + 두 호 + 앞 끝·바깥 띠)을 얇은 상자 조각으로
                (cx, cy, cz), half, ang = piece_box(pc, float(P.foot.sole_pad))
                nm = SOLE_PIECE[pc["part"]] + ("abcdefgh"[pc["k"] - 1] if pc["k"] else "")
                q = f' quat="{_f([math.cos(ang / 2), 0, math.sin(ang / 2), 0])}"' if ang else ""   # y축 회전 — 좌우 대칭(y 부호만 바뀜)에서도 같은 각
                out.append(f'{ind}  <geom name="{L.name}__{nm}" type="box" size="{_f([h * MM for h in half])}" pos="{_f((cx * MM, sy * cy * MM, (off[2] + cz) * MM))}"{q} '
                           f'mass="0" contype="1" conaffinity="1" condim="4" friction="1 0.02 0.002" rgba="0.2 0.2 0.2 1"/>')
            out.append(f'{ind}  <site name="{L.name}__sole" pos="{_f((off[0] * MM, sy * off[1] * MM, off[2] * MM))}"/>')
        for c in children.get(L.name, []):
            out += body(c, depth + 1)
        out.append(f"{ind}</body>")
        return out

    root = next(L for L in links.values() if L.parent is None)
    joints = [L.joint for L in links.values() if L.joint]
    lines = [
        f"<!-- 자동 생성 파일 — 손으로 고치지 않는다. python -m sim.stage3.model ({variant}) -->",
        f'<mujoco model="{name}">',
        '  <compiler angle="degree" autolimits="true" inertiafromgeom="true" boundmass="1e-6" boundinertia="1e-12"/>',
        f'  <option timestep="{st.dt}" gravity="0 0 -9.81" integrator="implicitfast"/>',
        '  <visual><global offwidth="1600" offheight="1600"/></visual>',
        "  <worldbody>",
        '    <geom name="floor" type="plane" size="5 5 0.1" friction="1 0.02 0.002" contype="1" conaffinity="1" rgba="0.85 0.85 0.85 1"/>',
        '    <light directional="true" pos="0 0 2" dir="-0.3 0.3 -1"/>',
    ]
    lines += body(root, 2)
    lines += ["  </worldbody>", "  <actuator>"]
    for j in joints:
        a = P.actuators[servo_kind(P, j, variant)]
        lines.append(f'    <motor name="{j}" joint="{j}" ctrllimited="true" ctrlrange="{-a.stall:.6g} {a.stall:.6g}" gear="1"/>')
    lines += ["  </actuator>", "  <sensor>",
              '    <framequat name="imu_quat" objtype="site" objname="imu"/>', '    <gyro name="imu_gyro" site="imu"/>',
              "  </sensor>", "</mujoco>"]
    return "\n".join(lines) + "\n"


def build(P=None, variant="xl", phone="max"):
    """phone: 설계(감시·게이트)는 가장 큰 대상 폰(max). 'case'(1호기 어림 phone.render_outline)·'min'은 단계 3.6 영상·키 확인용 —
    폰 외곽과 아래 받침 자리만 바뀌고 폰 질량은 params(mass_max) 그대로."""
    P = P or load()
    A = rb.assembly(P, cad_mass=True)
    if phone != "max":
        from cad import scene
        A = dict(A, parts=[p for p in scene.scene_parts(P, A, A["parts"], phone) if p.name != "screen"])
    masses = part_masses(P, A, variant)
    fast = fastener_by_link(P, A, variant)
    xml = to_xml(P, A, masses, fast, variant, f"phone_humanoid_stage3_{variant}")
    cov = exterior_placeholder_g(P)
    return xml, {"masses": masses, "fasteners": fast, "cover_placeholder_g": cov,
                 "total_g": sum(masses.values()) + sum(fast.values()) + cov}


def to_urdf(m, name, P) -> str:
    """컴파일된 MJCF에서 URDF(관성은 MuJoCo가 잡은 몸체 질량·관성). 관절 한계는 명령 범위(params joint_ranges)."""
    root = ET.Element("robot", name=name)
    for b in range(1, m.nbody):
        L = ET.SubElement(root, "link", name=m.body(b).name)
        inr = ET.SubElement(L, "inertial")
        q = m.body_iquat[b]
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, q)
        R = R.reshape(3, 3)
        I = R @ np.diag(m.body_inertia[b]) @ R.T
        ET.SubElement(inr, "origin", xyz=_f(m.body_ipos[b]), rpy="0 0 0")
        ET.SubElement(inr, "mass", value=f"{m.body_mass[b]:.6g}")
        ET.SubElement(inr, "inertia", ixx=f"{I[0, 0]:.6g}", ixy=f"{I[0, 1]:.6g}", ixz=f"{I[0, 2]:.6g}",
                      iyy=f"{I[1, 1]:.6g}", iyz=f"{I[1, 2]:.6g}", izz=f"{I[2, 2]:.6g}")
    for j in range(m.njnt):
        if m.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE:
            continue
        b = m.jnt_bodyid[j]
        J = ET.SubElement(root, "joint", name=m.joint(j).name, type="revolute")
        ET.SubElement(J, "parent", link=m.body(m.body_parentid[b]).name)
        ET.SubElement(J, "child", link=m.body(b).name)
        ET.SubElement(J, "origin", xyz=_f(m.body_pos[b]), rpy="0 0 0")
        ET.SubElement(J, "axis", xyz=_f(m.jnt_axis[j]))
        lo, hi = (math.radians(x) for x in P.joint_ranges[m.joint(j).name])
        ET.SubElement(J, "limit", lower=f"{lo:.6g}", upper=f"{hi:.6g}", effort=f"{m.actuator_ctrlrange[j - 1][1]:.6g}",
                      velocity="6")
    ET.indent(root)
    return "<!-- 자동 생성 파일 — python -m sim.stage3.model -->\n" + ET.tostring(root, encoding="unicode") + "\n"


def write_all(P=None):
    P = P or load()
    OUT.mkdir(parents=True, exist_ok=True)
    URDF.mkdir(parents=True, exist_ok=True)
    info = {}
    for v in VARIANTS:
        xml, inf = build(P, v)
        (OUT / f"robot_stage3_{v}.xml").write_text(xml, encoding="utf-8")
        m = mujoco.MjModel.from_xml_string(xml)
        (URDF / f"robot_stage3_{v}.urdf").write_text(to_urdf(m, f"phone_humanoid_stage3_{v}", P), encoding="utf-8")
        info[v] = {"model_kg": float(m.body_subtreemass[1]), "parts_fasteners_g": inf["total_g"]}
    return info


if __name__ == "__main__":
    print(write_all())
