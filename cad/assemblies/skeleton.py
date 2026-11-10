"""골격·상자 모델(단계 1): params → 링크 트리(관절 위치·축·범위, 상자, 질량).

좌표: base_link(x 앞, y 왼쪽, z 위). 원점 = 좌우 고관절 피치 축 가운데(SPEC 3장).
영점 자세에서 모든 링크 좌표계는 base와 같은 방향이고, 원점은 그 링크를 움직이는 관절 위치다.

상자 종류
- 구조 상자(collide=True): 링크 바깥 모양. 링크끼리 간섭 검사에 쓴다.
- 속 상자(collide=False): 서보·배터리·OpenCR·폰처럼 안에 든 것. 질량과 그림에만 쓴다.

서보 상자는 XL430 크기(servo.body)에 혼·아이들러가 나온 만큼과 브래킷 벽(print.min_wall_servo_mount)을
더한 '서보 모듈'이다. 서보 몸체는 축에서 (길이/2 − axis_to_top)만큼 한쪽으로 치우친다(STEP 기준).
고관절 롤과 발목 롤 모듈은 축 가운데에 둔 근사다(교차형 브래킷은 단계 2에서 정한다).
머리는 뒤 테두리(카메라 돌출 + 여유) + 폰 + 폰 둘레 앞 테 4조각으로, 두께는 head_depth(P)에서 계산한다.

전장 배치(placement)
- "backpack": 몸통 = torso.size 그대로. 배터리는 요 서보 위에 눕혀 넣고, OpenCR은 등 뒤 상자.
- "inside": OpenCR을 몸통 뒤쪽에 세우고(105 = 좌우), 배터리는 앞쪽에 3단으로 세운다. 몸통이 커진다.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from cad.params import load

SIDES = {"r": -1, "l": 1}
PLACEMENTS = ("backpack", "inside")
XYZ = ("x", "y", "z")


@dataclass
class Box:
    name: str
    size: tuple  # 전체 크기 mm (x, y, z)
    center: tuple  # base 좌표(영점 자세) mm
    mass: float  # g
    collide: bool
    kind: str


@dataclass
class Link:
    name: str
    parent: str | None
    joint: str | None
    origin: tuple  # 영점 자세에서 링크 원점(= 관절 위치)의 base 좌표 mm
    axis: tuple | None = None
    range: tuple | None = None
    boxes: list = field(default_factory=list)


def _servo_dims(P):
    """(폭, 길이, 깊이, 혼 나옴, 아이들러 나옴, 몸체 가운데 치우침, 벽)."""
    sw, sl, sd = P.servo.body
    g = P.servo.geometry
    hp = g.horn.hub_top_z - sd / 2
    ip = -g.idler.cap_top_z - sd / 2
    off = sl / 2 - g.axis_to_top
    return sw, sl, sd, hp, ip, off, P.print.min_wall_servo_mount


_AX = {"x": 0, "y": 1, "z": 2}


def hip_roll_servo_mass(P) -> float:
    """SPEC v1.4 actuation: 1호기 고관절 롤이 XM430이면 그 질량(나머지 서보는 XL430)."""
    return float(P.servo_xm430.mass) if "XM430" in str(P.actuation.hip_roll) else float(P.servo.mass)


def _servo_box(P, name, axis, length_axis, center, module=True, mass=None, collide=False, kind="servo"):
    """서보(또는 서보 모듈) 상자. axis = 출력축, length_axis = 몸체 길이 방향."""
    sw, sl, sd, hp, ip, _, w = _servo_dims(P)
    size = [0.0, 0.0, 0.0]
    other = (set(XYZ) - {axis, length_axis}).pop()
    if module:
        size[_AX[axis]] = sd + hp + ip + 2 * w
        size[_AX[length_axis]] = sl + 2 * w
        size[_AX[other]] = sw + 2 * w
    else:
        size[_AX[axis]] = sd
        size[_AX[length_axis]] = sl
        size[_AX[other]] = sw
    return Box(name, tuple(size), tuple(center), P.servo.mass if mass is None else mass, collide, kind)


def battery_cells(P) -> int:
    """battery.config('3S1P' 꼴) → 셀 수(직렬 × 병렬)."""
    import re

    m = re.fullmatch(r"(\d+)S(\d+)P", str(P.battery.config).strip().upper())
    if not m:
        raise ValueError(f"battery.config '{P.battery.config}'를 읽지 못함('3S1P' 꼴)")
    return int(m.group(1)) * int(m.group(2))


def head_depth(P) -> float:
    """머리 두께 = 테가 유리보다 앞으로 나온 만큼 + 폰 두께 + 카메라 돌출 + 뒤 테두리 여유(SPEC 5장)."""
    return (P.head.bezel_above_glass + P.phone.size[2] + P.phone.camera.bump + P.head.back_rim_beyond_camera)


def frames(P=None) -> dict:
    """영점 자세의 주요 높이·위치(mm)."""
    P = P or load()
    sk = P.skeleton
    sw, sl, sd, hp, ip, off, w = _servo_dims(P)
    tb = P.leg.pelvis_to_hip_pitch
    tt = tb + P.torso.size[2]
    knee = -P.leg.thigh
    ankle = knee - P.leg.shin
    sole = ankle - P.leg.ankle_pitch_height
    head_bottom = tt + P.neck.height
    shoulder_z = tt - sk.shoulder_drop
    sp_face = P.arm.shoulder_outer_width / 2
    roll_y = sp_face + sk.bracket + (sw + 2 * w) / 2
    return {
        "torso_bottom": tb, "torso_top": tt, "knee": knee, "ankle": ankle, "sole": sole,
        "neck_pan": tt, "neck_tilt": tt + sk.neck_tilt_dz, "head_bottom": head_bottom,
        "head_top": head_bottom + P.head.height, "shoulder_z": shoulder_z, "shoulder_face_y": sp_face,
        "shoulder_roll_y": roll_y, "elbow_z": shoulder_z - sk.upper_arm, "fingertip_z": shoulder_z - P.arm.length,
        "hip_y": P.leg.hip_spacing / 2,
    }


def electronics_layout(P, placement):
    """몸통 상자 크기·가운데와 속 상자(배터리, OpenCR), 백팩 상자."""
    if placement not in PLACEMENTS:
        raise ValueError(f"placement는 {PLACEMENTS} 중 하나")
    F = frames(P)
    sw, sl, sd, hp, ip, off, w = _servo_dims(P)
    e = P.electronics
    shell = P.print.min_wall_shell
    gap = e.gap
    W, D, H = P.torso.size
    tb = F["torso_bottom"]
    oc_l, oc_w = P.torso.controller.size
    c = P.torso.controller
    oc_h = c.board_t + c.above_board + c.below_board
    cd, cl, n = P.battery.cell_d_max, P.battery.cell_l_max, battery_cells(P)
    boxes, backpack = [], None
    if placement == "backpack":
        torso_size = (D, W, H)
        torso_c = (P.skeleton.torso_x, 0.0, tb + H / 2)
        # 배터리: 셀을 앞뒤로 나란히 눕혀(셀 길이 = 좌우) 요 서보 바로 위(요 혼 판 + 서보 몸체 위)
        plate = P.servo.geometry.horn.face_z - sd / 2
        bz = tb + plate + sd + gap + cd / 2
        boxes.append(Box("battery", (n * cd, cl, cd), (torso_c[0], 0.0, bz), P.mass_budget_g.battery, False, "battery"))
        bp = (oc_h + 2 * (gap + shell), oc_l + 2 * (gap + shell), oc_w + 2 * (gap + shell))
        bp_c = (torso_c[0] - D / 2 - bp[0] / 2, 0.0, torso_c[2])
        backpack = Box("backpack", bp, bp_c, 0.0, True, "shell")
        boxes.append(Box("opencr", (oc_h, oc_l, oc_w), bp_c, P.torso.controller.mass, False, "opencr"))
    else:
        # 가운데 띠(요·팬 서보, 폭 sw) 뒤에 OpenCR을 세우고 앞에 배터리를 3단으로 세운다
        x_back = -(sw / 2 + gap + oc_h + shell)
        x_front = sw / 2 + gap + cd + shell
        Wi = max(W, oc_l + 2 * (gap + shell))
        torso_size = (x_front - x_back, Wi, H)
        torso_c = ((x_front + x_back) / 2, 0.0, tb + H / 2)
        floor = tb + shell + gap
        boxes.append(Box("battery", (cd, cl, n * cd), (sw / 2 + gap + cd / 2, 0.0, floor + n * cd / 2),
                         P.mass_budget_g.battery, False, "battery"))
        boxes.append(Box("opencr", (oc_h, oc_l, oc_w), (-(sw / 2 + gap + oc_h / 2), 0.0, floor + oc_w / 2),
                         P.torso.controller.mass, False, "opencr"))
    return torso_size, torso_c, boxes, backpack


def build(P=None, placement="backpack") -> dict:
    """링크 트리(이름 → Link). 순서 = 부모가 먼저."""
    P = P or load()
    F = frames(P)
    sk, ms = P.skeleton, P.mass_split_g
    sw, sl, sd, hp, ip, off, w = _servo_dims(P)
    rng = P.joint_ranges
    jt = P.joints
    links: dict = {}

    def add(name, parent, joint, origin, boxes):
        axis = None
        r = None
        if joint:
            a = jt[joint].axis
            axis = tuple(1.0 if a == k else 0.0 for k in XYZ)
            r = tuple(rng[joint])
        links[name] = Link(name, parent, joint, tuple(origin), axis, r, boxes)

    # ---- 몸통(base_link) ----
    torso_size, torso_c, ebox, backpack = electronics_layout(P, placement)
    tb, tt = F["torso_bottom"], F["torso_top"]
    e = ms.electronics
    torso_mass = ms.prints.torso + e.torso_misc + e.cables_torso
    boxes = [Box("torso", torso_size, torso_c, torso_mass, True, "shell")]
    boxes += ebox
    if backpack:
        boxes.append(backpack)
    # 목 팬 서보: 혼이 몸통 윗면, 몸체는 안쪽 아래, 길이는 +y
    pan_z = tt - (P.servo.geometry.horn.face_z - sd / 2) - sd / 2
    boxes.append(_servo_box(P, "neck_pan_servo", "z", "y", (0.0, off, pan_z), module=False))
    for side, s in SIDES.items():
        hy = s * F["hip_y"]
        yaw_z = tb + (P.servo.geometry.horn.face_z - sd / 2) + sd / 2
        boxes.append(_servo_box(P, f"{side}_hip_yaw_servo", "z", "y", (0.0, hy - s * off, yaw_z), module=False))
        # 어깨 피치 서보 + 몸통 브래킷: 몸통 옆면 ~ 피치 출력면(혼 면)
        y0 = torso_size[1] / 2
        y1 = F["shoulder_face_y"] - (P.servo.geometry.horn.face_z - sd / 2)
        zc = F["shoulder_z"] - off
        blk = Box(f"{side}_shoulder_block", (sw + 2 * w, y1 - y0, sl + 2 * w), (0.0, s * (y0 + y1) / 2, zc),
                  P.servo.mass, True, "servo")
        boxes.append(blk)
    add("base_link", None, None, (0.0, 0.0, 0.0), boxes)

    # ---- 목·머리 ----
    tilt_z = F["neck_tilt"]
    add("neck", "base_link", "neck_pan", (0.0, 0.0, F["neck_pan"]), [
        _servo_box(P, "neck_tilt_module", "y", "x", (-off, 0.0, tilt_z), mass=P.servo.mass + ms.prints.neck,
                   collide=True),
    ])
    # 머리 = 뒤 트레이 + 폰 + 폰 둘레 테(위·아래·좌·우 4조각). 테 앞면은 유리면보다 bezel_above_glass 앞
    ph_len, ph_w, ph_t = P.phone.size
    HW, HH = P.head.width, P.head.height
    front_d = ph_t + P.head.bezel_above_glass  # 폰 + 테 앞으로 나온 만큼
    tray_d = P.phone.camera.bump + P.head.back_rim_beyond_camera  # 뒤 테두리 = 카메라 돌출 + 2 mm(SPEC 5장)
    m_phone = P.phone.mass
    m_rest = P.mass_budget_g.head - m_phone
    head_cz = F["head_bottom"] + HH / 2
    # 머리 상자 안의 x 위치(머리 뒷면 = 0 기준)
    parts = [  # (이름, 크기, 가운데(x 뒷면 기준, y, z 머리 가운데 기준), 종류)
        ("head_tray", (tray_d, HW, HH), (tray_d / 2, 0.0, 0.0), "head"),
        ("head_bezel_top", (front_d, HW, (HH - ph_w) / 2), (tray_d + front_d / 2, 0.0, (HH / 2 + ph_w / 2) / 2), "head"),
        ("head_bezel_bottom", (front_d, HW, (HH - ph_w) / 2), (tray_d + front_d / 2, 0.0, -(HH / 2 + ph_w / 2) / 2), "head"),
        ("head_bezel_right", (front_d, (HW - ph_len) / 2, ph_w), (tray_d + front_d / 2, -(HW / 2 + ph_len / 2) / 2, 0.0), "head"),
        ("head_bezel_left", (front_d, (HW - ph_len) / 2, ph_w), (tray_d + front_d / 2, (HW / 2 + ph_len / 2) / 2, 0.0), "head"),
    ]
    vols = [sz[0] * sz[1] * sz[2] for _, sz, _, _ in parts]
    masses = [m_rest * v / sum(vols) for v in vols]
    phone_x = tray_d + ph_t / 2
    # 머리 무게중심이 틸트 축(x = 0) 바로 위에 오게 머리 뒷면 위치를 정한다(SPEC 8장)
    mx = sum(m * c[0] for m, (_, _, c, _) in zip(masses, parts)) + m_phone * phone_x
    x_back = -mx / (m_rest + m_phone)
    hb = [Box(n, sz, (x_back + c[0], c[1], head_cz + c[2]), m, True, k) for (n, sz, c, k), m in zip(parts, masses)]
    hb.append(Box("phone", (ph_t, ph_len, ph_w), (x_back + phone_x, 0.0, head_cz), m_phone, True, "phone"))
    add("head", "neck", "neck_tilt", (0.0, 0.0, tilt_z), hb)

    # ---- 팔 ----
    for side, s in SIDES.items():
        sz = F["shoulder_z"]
        ry = s * F["shoulder_roll_y"]
        y_face = s * F["shoulder_face_y"]
        mod_y = sw + 2 * w
        # 어깨 링크(피치 출력): 브래킷 + 롤 서보 모듈(축 x, 몸체는 아래로)
        sh = _servo_box(P, f"{side}_shoulder_roll_module", "x", "z", (0.0, ry, sz - off),
                        mass=P.servo.mass + ms.prints.shoulder, collide=True)
        y_in, y_out = abs(y_face), abs(ry) + mod_y / 2
        sh.size = (sh.size[0], y_out - y_in, sh.size[2])
        sh.center = (0.0, s * (y_in + y_out) / 2, sh.center[2])
        add(f"{side}_shoulder", "base_link", f"{side}_shoulder_pitch", (0.0, y_face, sz), [sh])
        ez = F["elbow_z"]
        add(f"{side}_upper_arm", f"{side}_shoulder", f"{side}_shoulder_roll", (0.0, ry, sz), [
            _servo_box(P, f"{side}_elbow_module", "x", "z", (0.0, ry, ez + off),
                       mass=P.servo.mass + ms.prints.upper_arm + ms.electronics.cables_arm, collide=True),
        ])
        hx, hz = sk.hand_xz
        hy_ = P.arm.hand_width
        ft = F["fingertip_z"]
        hand_top = ft + hz
        add(f"{side}_forearm", f"{side}_upper_arm", f"{side}_elbow", (0.0, ry, ez), [
            Box(f"{side}_forearm", (mod_y, mod_y, ez - hand_top), (0.0, ry, (ez + hand_top) / 2), 0.0, True,
                "shell"),
            Box(f"{side}_hand", (hx, hy_, hz), (0.0, ry, ft + hz / 2), ms.prints.forearm_hand, True, "shell"),
        ])

    # ---- 다리 ----
    for side, s in SIDES.items():
        hy = s * F["hip_y"]
        half_hip = ms.prints.hip / 2
        roll = _servo_box(P, f"{side}_hip_roll_module", "x", "y", (0.0, hy, 0.0), mass=hip_roll_servo_mass(P) + half_hip,
                          collide=True)
        add(f"{side}_hip_yaw_link", "base_link", f"{side}_hip_yaw", (0.0, hy, tb), [roll])
        pitch = _servo_box(P, f"{side}_hip_pitch_module", "y", "z", (0.0, hy, -off), mass=P.servo.mass + half_hip,
                           collide=True)
        add(f"{side}_hip_roll_link", f"{side}_hip_yaw_link", f"{side}_hip_roll", (0.0, hy, 0.0), [pitch])
        knee, ankle, sole = F["knee"], F["ankle"], F["sole"]
        leg_x, leg_y = sw + 2 * w, sd + hp + ip + 2 * w
        cable = ms.electronics.cables_leg / 2
        thigh_bot = knee - (P.servo.geometry.axis_to_top + w)
        add(f"{side}_thigh", f"{side}_hip_roll_link", f"{side}_hip_pitch", (0.0, hy, 0.0), [
            Box(f"{side}_thigh", (leg_x, leg_y, -thigh_bot), (0.0, hy, thigh_bot / 2), ms.prints.thigh + cable, True,
                "shell"),
            _servo_box(P, f"{side}_knee_servo", "y", "z", (0.0, hy, knee + off), module=False),
        ])
        shin_bot = ankle - (P.servo.geometry.axis_to_top + w)
        add(f"{side}_shin", f"{side}_thigh", f"{side}_knee", (0.0, hy, knee), [
            Box(f"{side}_shin", (leg_x, leg_y, knee - shin_bot), (0.0, hy, (knee + shin_bot) / 2),
                ms.prints.shin + cable, True, "shell"),
            _servo_box(P, f"{side}_ankle_pitch_servo", "y", "z", (0.0, hy, ankle + off), module=False),
        ])
        cross = P.servo.geometry.horn.d
        add(f"{side}_ankle_link", f"{side}_shin", f"{side}_ankle_pitch", (0.0, hy, ankle), [
            Box(f"{side}_ankle_cross", (cross, cross, cross), (0.0, hy, ankle), ms.prints.ankle, False, "shell"),
        ])
        plate_t = sk.foot_plate + P.foot.sole_pad
        fx, fy = P.foot.size
        roll_mod = _servo_box(P, f"{side}_ankle_roll_module", "x", "y", (0.0, hy, ankle), collide=False)
        br_top = ankle - roll_mod.size[2] / 2
        br_bot = sole + plate_t
        add(f"{side}_foot", f"{side}_ankle_link", f"{side}_ankle_roll", (0.0, hy, ankle), [
            Box(f"{side}_foot", (fx, fy, plate_t), (P.foot.offset_fwd, hy, sole + plate_t / 2), ms.prints.foot, True,
                "shell"),
            roll_mod,
            # 발목 롤 모듈을 발판에 잇는 브래킷(그림·질량용, 간섭 검사에서는 뺀다 — 발목 묶음은 단계 2)
            Box(f"{side}_foot_bracket", (roll_mod.size[0], roll_mod.size[1], br_top - br_bot),
                (0.0, hy, (br_top + br_bot) / 2), 0.0, False, "shell"),
        ])
    return links


def total_mass(links) -> float:
    return sum(b.mass for L in links.values() for b in L.boxes)


def com(links):
    m = total_mass(links)
    return tuple(sum(b.mass * b.center[k] for L in links.values() for b in L.boxes) / m for k in range(len(XYZ)))


def bounds(links, kinds=None):
    """영점 자세 상자 전체의 (최소, 최대) mm."""
    lo = [float("inf")] * len(XYZ)
    hi = [-float("inf")] * len(XYZ)
    for L in links.values():
        for b in L.boxes:
            if kinds and b.kind not in kinds:
                continue
            for k in range(len(XYZ)):
                lo[k] = min(lo[k], b.center[k] - b.size[k] / 2)
                hi[k] = max(hi[k], b.center[k] + b.size[k] / 2)
    return tuple(lo), tuple(hi)
