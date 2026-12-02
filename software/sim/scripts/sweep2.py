"""단계 2 관절 범위 간섭 훑기(부품 기본 형상 기준).

관절마다 0°에서 범위 끝 + margin까지 step 간격으로 돌리며(다른 관절은 0° 또는 base 자세) 처음 닿는 각도와
부품 쌍을 적는다. 몸통·같은 사슬 접촉은 범위 안에서 0이어야 하고(단계 2 완료 기준), 다른 팔·다리와 닿는 것은
자기 충돌 표로 따로 적는다.

    python -m sim.scripts.sweep2
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

HINGE = mujoco.mjtJoint.mjJNT_HINGE


def set_pose(m, d, angles: dict):
    d.qpos[:] = m.qpos0
    for name, deg in angles.items():
        d.qpos[m.jnt_qposadr[m.joint(name).id]] = math.radians(deg)
    mujoco.mj_kinematics(m, d)
    mujoco.mj_collision(m, d)


def contacts(m, d) -> set:
    from sim.scripts.gen_mjcf2 import contact_pairs
    return contact_pairs(m, d)


def limb(link: str) -> str:
    if link in ("base_link",):
        return "torso"
    if link in ("neck", "head"):
        return "head"
    side = link.split("_")[0]
    arm = any(k in link for k in ("shoulder", "upper_arm", "forearm"))
    return f"{side}_{'arm' if arm else 'leg'}"


def classify(pair) -> str:
    """same(같은 팔·다리 사슬), arm(팔이 다른 곳에 닿음 — 사용자 결정 1-1: 범위로 막지 않고 자기 충돌 표로),
    torso(몸통·머리와 다리), other(다리끼리)."""
    a, b = limb(pair[0]), limb(pair[1])
    if a == b:
        return "same"
    # v0.15: 어깨 선반(몸통에 붙인 평판, 부품 이름 '<쪽>_shoulder_shelf')은 그쪽 위팔의 어깨 롤 안쪽 정지턱이다 — 위팔과 닿는 것만 같은 사슬로 본다
    # (아래팔·손이 선반에 닿는 것은 몸통에 닿는 것과 같이 'arm' — 자기 충돌 감시가 막는다)
    if len(pair) >= 4:
        for part, other in ((pair[2], pair[3]), (pair[3], pair[2])):
            if part.endswith("_shoulder_shelf") and other == f"{part[0]}_upper_arm":
                return "same"
    if a.endswith("_arm") or b.endswith("_arm"):
        return "arm"
    if "torso" in (a, b) or "head" in (a, b):
        return "torso"
    return "other"


def sweep(m, joints=None, base=None, step=1.0, margin=5.0, only=None):
    """[{joint, dir, end, hit, pairs}] — hit은 처음 닿는 각도(범위 끝 + margin 안에서), 없으면 None.

    only: 이 분류(classify)의 접촉만 센다. 예: ("same", "torso")면 다른 팔·다리와 닿는 것은 지나치고 계속 돌려
    몸통·같은 사슬 접촉을 찾는다(단계 2.1: 처음 닿음에서 멈추면 그 뒤 같은 사슬 접촉을 못 본다).
    """
    d = mujoco.MjData(m)
    base = dict(base or {})
    names = joints or [m.joint(i).name for i in range(m.njnt) if m.jnt_type[i] == HINGE]
    set_pose(m, d, base)
    start = contacts(m, d)
    out = []
    for name in names:
        jid = m.joint(name).id
        lo, hi = np.degrees(m.jnt_range[jid])
        b0 = base.get(name, 0.0)
        for sign, end in ((1, hi), (-1, lo)):
            if sign * (end - b0) <= 0:
                continue
            stop = end + sign * margin
            hit, pairs = None, []
            k = 1
            while True:
                a = b0 + sign * min(k * step, abs(stop - b0))
                set_pose(m, d, {**base, name: a})
                new = contacts(m, d) - start
                if only is not None:
                    new = {p for p in new if classify(p) in only}
                if new:
                    hit, pairs = a, sorted(new)
                    break
                if abs(a - stop) < 1e-9:
                    break
                k += 1
            out.append({"joint": name, "dir": "+" if sign > 0 else "-", "end": float(end), "hit": hit,
                        "pairs": pairs, "base": base, "in_range": hit is not None and sign * (end - hit) >= 0})
    return out
