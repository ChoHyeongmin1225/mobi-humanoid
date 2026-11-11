"""단계 2 조립: 관절 좌표(영점 자세), 서보 자리, 링크 트리, 부품 목록.

좌표: base_link(x 앞, y 왼쪽, z 위), 원점 = 좌우 고관절 피치 축 가운데(SPEC 3장). 단위 mm.

다리(왼쪽 기준, 오른쪽은 거울상)
- 고관절 요 서보: 골반 안, 혼이 아래(골반 아랫면 = 요 혼 면, 피치 축 위 leg.pelvis_to_hip_pitch).
- 고관절 롤 서보: 피치 서보 뒤에 매달고(가까운 끝이 위) 혼을 앞으로. 몸체는 롤 링크, 혼·아이들러는 요 링크가
  위에서 내려와 잡는다(양쪽 지지). 롤 축은 피치 축과 같은 높이(교차, leg.hip_roll_pitch_dz).
- 고관절 피치 서보: 롤 링크에 매달고 혼을 바깥으로. 허벅지가 혼·아이들러를 잡는다.
- 무릎 서보: 정강이에 눕혀(먼 끝이 앞, '무릎 덮개') 혼을 바깥으로. 허벅지가 혼·아이들러를 잡는다.
- 발목 피치 서보: 발목 묶음에 세우고(먼 끝이 위) 혼을 바깥으로. 정강이가 혼·아이들러를 잡는다.
- 발목 롤 서보: 발목 묶음 앞쪽에 납작하게(먼 끝이 바깥), 혼을 뒤로. 발이 아래에서 혼·아이들러를 잡는다.
팔: 어깨 피치(몸통 옆, 혼 바깥) → 어깨 브래킷 → 롤 서보(매달림, 혼 앞) → 위팔(혼·아이들러) → 팔꿈치 서보(아래팔에
매달림) → 손. 목: 팬 서보(몸통 안, 혼 위) → 목 판 → 틸트 서보(눕힘, 먼 끝 앞) → 머리(혼·아이들러).
"""
from __future__ import annotations

from dataclasses import dataclass

from cad.params import load
from cad.parts.servo_mount import ServoMount

SIDES = {"l": 1, "r": -1}
LEG_LINKS = ("hip_yaw_link", "hip_roll_link", "thigh", "shin", "ankle_link", "foot")
ARM_LINKS = ("shoulder", "upper_arm", "forearm")


@dataclass
class Link:
    name: str
    parent: str | None
    joint: str | None
    origin: tuple
    axis: tuple | None = None
    range: tuple | None = None


def frames(P=None) -> dict:
    """영점 자세 주요 위치(mm)."""
    P = P or load()
    sk, fr = P.skeleton, P.frame
    sw, sl, sd = P.servo.body
    g = P.servo.geometry
    S = P.leg.pelvis_to_hip_pitch
    T, Sh, A = P.leg.thigh, P.leg.shin, P.leg.ankle_pitch_height
    z_top = S + P.torso.size[2]
    z_sh = z_top - sk.shoulder_drop
    y_face = P.arm.shoulder_outer_width / 2
    z_tilt = z_top + sk.neck_tilt_dz
    near = (g.axis_to_top ** 2 + (sw / 2) ** 2) ** 0.5           # 가까운 끝 모서리 회전 반경
    head_bottom = max(z_top + P.neck.height, z_tilt + near + fr.sweep_gap)
    z_a = -T - Sh
    return {
        "S": S, "hy": P.leg.hip_spacing / 2, "z_roll": P.leg.hip_roll_pitch_dz, "knee": -T, "ankle": z_a,
        "sole": z_a - A, "z_top": z_top, "z_sh": z_sh, "y_face": y_face, "y_roll": y_face + P.arm_parts.shoulder_plate + sw / 2,
        "z_el": z_sh - sk.upper_arm, "fingertip": z_sh - P.arm.length, "z_tilt": z_tilt, "head_bottom": head_bottom,
        "head_top": head_bottom + _phone_w(P),                # 어림(1호기 폰 폭) — 머리 자리는 cad/parts/head.layout
        # 서보 몸체 면 ~ 앞뒤 판·틈을 지나 맞은편 서보 혼 면까지(고관절 롤·발목 롤 서보를 피치 서보 앞뒤에 둘 때)
        "x_stack": sw / 2 + fr.plate + fr.gap + fr.plate_xm,          # 롤 혼 판은 XM 호환 두께
        "x_stack_ankle": sw / 2 + fr.plate + fr.gap + fr.plate,
        "near_r": near,
        "far_r": ((sl - g.axis_to_top) ** 2 + (sw / 2) ** 2) ** 0.5,
    }


def _phone_w(P) -> float:
    from cad.parts import phone
    return phone.size(P, "case")[1]


def mounts(P=None) -> dict:
    """서보 자리. 왼쪽과 가운데만 만들고 오른쪽은 mirrored()로."""
    P = P or load()
    F = frames(P)
    h = P.servo.geometry.horn.face_z
    hy, S = F["hy"], F["S"]
    xs = F["x_stack"]
    M = {
        "l_hip_yaw": ServoMount("l_hip_yaw", "base_link", "l_hip_yaw_link", (0.0, hy, S + h), ("-x", "+y", "-z")),
        "l_hip_roll": ServoMount("l_hip_roll", "l_hip_roll_link", "l_hip_yaw_link", (-(xs + h), hy, F["z_roll"]),
                                 ("+y", "+z", "+x")),
        "l_hip_pitch": ServoMount("l_hip_pitch", "l_hip_roll_link", "l_thigh", (0.0, hy, 0.0), ("-x", "+z", "+y")),
        "l_knee": ServoMount("l_knee", "l_shin", "l_thigh", (0.0, hy, F["knee"]), ("-z", "-x", "+y")),
        "l_ankle_pitch": ServoMount("l_ankle_pitch", "l_ankle_link", "l_shin", (0.0, hy, F["ankle"]), ("+x", "-z", "+y")),
        "l_ankle_roll": ServoMount("l_ankle_roll", "l_ankle_link", "l_foot", (F["x_stack_ankle"] + h, hy, F["ankle"]),
                                   ("-z", "-y", "-x")),
        "l_shoulder_pitch": ServoMount("l_shoulder_pitch", "base_link", "l_shoulder", (0.0, F["y_face"] - h, F["z_sh"]),
                                       ("-x", "+z", "+y"), idler_free=True),
        "l_shoulder_roll": ServoMount("l_shoulder_roll", "l_shoulder", "l_upper_arm", (0.0, F["y_roll"], F["z_sh"]),
                                      ("+y", "+z", "+x")),
        "l_elbow": ServoMount("l_elbow", "l_forearm", "l_upper_arm", (0.0, F["y_roll"], F["z_el"]), ("+y", "+z", "+x")),
        # 팬 서보 몸체는 −y 쪽으로(OpenCR 전원·TTL 플러그 금지 공간이 +y 위쪽에 있다)
        "neck_pan": ServoMount("neck_pan", "base_link", "neck", (0.0, 0.0, F["z_top"] - h), ("+x", "+y", "+z"),
                               idler_free=True),
        "neck_tilt": ServoMount("neck_tilt", "neck", "head", (0.0, 0.0, F["z_tilt"]), ("-z", "-x", "+y")),
    }
    return M


def all_mounts(P=None) -> dict:
    """왼쪽 + 가운데 + 오른쪽(거울상)."""
    P = P or load()
    M = mounts(P)
    out = dict(M)
    for k, sv in M.items():
        if k.startswith("l_"):
            rk = "r_" + k[2:]
            out[rk] = sv.mirrored(rk, _rlink(sv.link), _rlink(sv.horn_link))
    return out


def _rlink(name):
    if name and name.startswith("l_"):
        return "r_" + name[2:]
    return name


def links(P=None) -> dict:
    """링크 트리(부모가 먼저)."""
    P = P or load()
    F = frames(P)
    jt, rng = P.joints, P.joint_ranges
    out = {}

    def add(name, parent, joint, origin):
        axis = rr = None
        if joint:
            a = jt[joint].axis
            axis = tuple(1.0 if a == k else 0.0 for k in ("x", "y", "z"))
            rr = tuple(rng[joint])
        out[name] = Link(name, parent, joint, tuple(float(v) for v in origin), axis, rr)

    add("base_link", None, None, (0.0, 0.0, 0.0))
    add("neck", "base_link", "neck_pan", (0.0, 0.0, F["z_top"]))
    add("head", "neck", "neck_tilt", (0.0, 0.0, F["z_tilt"]))
    for side, s in SIDES.items():
        add(f"{side}_shoulder", "base_link", f"{side}_shoulder_pitch", (0.0, s * F["y_face"], F["z_sh"]))
        add(f"{side}_upper_arm", f"{side}_shoulder", f"{side}_shoulder_roll", (0.0, s * F["y_roll"], F["z_sh"]))
        add(f"{side}_forearm", f"{side}_upper_arm", f"{side}_elbow", (0.0, s * F["y_roll"], F["z_el"]))
    for side, s in SIDES.items():
        hy = s * F["hy"]
        add(f"{side}_hip_yaw_link", "base_link", f"{side}_hip_yaw", (0.0, hy, F["S"]))
        add(f"{side}_hip_roll_link", f"{side}_hip_yaw_link", f"{side}_hip_roll", (0.0, hy, F["z_roll"]))
        add(f"{side}_thigh", f"{side}_hip_roll_link", f"{side}_hip_pitch", (0.0, hy, 0.0))
        add(f"{side}_shin", f"{side}_thigh", f"{side}_knee", (0.0, hy, F["knee"]))
        add(f"{side}_ankle_link", f"{side}_shin", f"{side}_ankle_pitch", (0.0, hy, F["ankle"]))
        add(f"{side}_foot", f"{side}_ankle_link", f"{side}_ankle_roll", (0.0, hy, F["ankle"]))
    return out


def _mirror_name(name: str) -> str:
    return "r_" + name[2:] if name.startswith("l_") else name


def part_list(P=None, regions=None) -> list:
    """모든 부품(왼쪽 + 가운데 + 오른쪽 거울상 + 서보). regions로 일부만(leg, arm, neck, torso)."""
    from cad.parts import brackets, leg

    P = P or load()
    F = frames(P)
    M = mounts(P)
    builders = {"leg": leg.parts}
    try:
        from cad.parts import arm
        builders["arm"] = arm.parts
    except ImportError:
        pass
    try:
        from cad.parts import head
        builders["neck"] = head.parts
    except ImportError:
        pass
    try:
        from cad.parts import torso
        builders["torso"] = torso.parts
    except ImportError:
        pass
    regions = regions or tuple(builders)
    from cad.parts.stops import with_stops
    out = []
    for r in regions:
        for p in builders[r](P, F, M):
            p = with_stops(P, p)                         # 기구 정지턱(params stops) — 거울상 전에
            out.append(p)
            if p.link.startswith("l_"):
                out.append(p.mirror(_mirror_name(p.name), _mirror_name(p.link)))
    AM = all_mounts(P)
    want = {"leg": ("hip", "knee", "ankle"), "arm": ("shoulder", "elbow"), "neck": ("neck",), "torso": ()}
    for k, sv in AM.items():
        if any(any(t in k for t in want[r]) for r in regions):
            out += brackets.servo_parts(P, sv)
    return out


def part_mass(P, p) -> float:
    """부품 질량(g): 출력 부품 = 형상 부피 × PLA 밀도 × 채움 비율, 나머지는 params 값."""
    from cad.units import MM3_PER_CM3

    if not p.printed:
        return float(p.mass or 0.0)
    fill = P.print.fill.get(p.kind, P.print.fill.bracket)
    return p.solid.volume * P.print.density / MM3_PER_CM3 * fill


def assembly(P=None, regions=None, cad_mass: bool = False) -> dict:
    """링크·부품·질량. cad_mass=False면 출력 부품 질량을 기본 형상 부피로 빠르게 어림한다."""
    from cad.units import MM3_PER_CM3

    P = P or load()
    parts = part_list(P, regions)
    masses = {}
    for p in parts:
        if cad_mass or not p.printed:
            masses[p.name] = part_mass(P, p)
        else:
            fill = P.print.fill.get(p.kind, P.print.fill.bracket)
            masses[p.name] = sum(pr.volume() for pr in p.add) * P.print.density / MM3_PER_CM3 * fill
    return {"links": links(P), "parts": parts, "masses": masses, "frames": frames(P), "mounts": all_mounts(P)}
