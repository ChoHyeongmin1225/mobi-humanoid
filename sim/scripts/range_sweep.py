"""관절 범위 간섭 훑기(단계 1 완료 기준: 관절표 범위를 돌려도 링크끼리 겹치지 않음).

관절마다 0°에서 범위 끝까지(+쪽, −쪽) params sweep.step_deg 간격으로 돌리며 다른 관절은 0°로 둔다.
구조 상자끼리 처음 닿는 각도와 그 쌍을 적는다. 바닥은 보지 않는다. 영점에서 이미 겹친 쌍(고관절 묶음)은
MJCF exclude로 빠져 있다. sweep.contexts의 관절은 다른 관절을 그 값에 둔 채 한 번 더 훑는다.

    python -m sim.scripts.range_sweep --placement backpack
"""
from __future__ import annotations

import argparse
import math

import mujoco
import numpy as np

from cad.params import load
from sim.scripts.gen_mjcf import build_xml, contact_pairs

HINGE = mujoco.mjtJoint.mjJNT_HINGE


def _set(m, d, angles: dict):
    d.qpos[:] = m.qpos0
    for name, deg in angles.items():
        d.qpos[m.jnt_qposadr[m.joint(name).id]] = math.radians(deg)
    mujoco.mj_kinematics(m, d)
    mujoco.mj_collision(m, d)


def _limb(name: str) -> str:
    """링크 이름 → 묶음(몸통, 머리, 오른팔, 왼팔, 오른다리, 왼다리)."""
    if name in ("base_link",):
        return "torso"
    if name in ("neck", "head"):
        return "head"
    side = name.split("_")[0]
    arm = any(k in name for k in ("shoulder", "upper_arm", "forearm"))
    return f"{side}_{'arm' if arm else 'leg'}"


def sweep(m, base_angles=None, joints=None, step=1.0):
    """[(관절, 방향, 범위 끝, 처음 닿는 각도 또는 None, 쌍들)]."""
    d = mujoco.MjData(m)
    base_angles = dict(base_angles or {})
    out = []
    names = joints or [m.joint(i).name for i in range(m.njnt) if m.jnt_type[i] == HINGE]
    _set(m, d, base_angles)
    start_pairs = contact_pairs(m, d)
    for name in names:
        jid = m.joint(name).id
        lo, hi = np.degrees(m.jnt_range[jid])
        for sign, end in ((1, hi), (-1, lo)):
            if sign * end <= 0:
                continue
            hit, pairs = None, set()
            k = 1
            while True:
                a = sign * min(k * step, abs(end))
                angles = {**base_angles, name: a}
                _set(m, d, angles)
                new = contact_pairs(m, d) - start_pairs
                if new:
                    hit, pairs = a, new
                    break
                if abs(a - end) < 1e-9:
                    break
                k += 1
            out.append({"joint": name, "dir": "+" if sign > 0 else "-", "end": float(end), "hit": hit,
                        "pairs": sorted(pairs), "base": base_angles})
    return out


def run(P=None, placement="backpack"):
    P = P or load()
    xml, _ = build_xml(P, placement)
    m = mujoco.MjModel.from_xml_string(xml)
    step = P.sweep.step_deg
    rows = sweep(m, step=step)
    ctx = []
    for joint, base in P.sweep.contexts.items():
        ctx += sweep(m, base_angles=dict(base), joints=[joint], step=step)
    return rows, ctx


def classify(pairs) -> str:
    """'같은 팔·다리 안' / '몸통·머리와' / '다른 팔·다리와'."""
    kinds = set()
    for a, b in pairs:
        la, lb = _limb(a), _limb(b)
        if la == lb:
            kinds.add("같은 사슬")
        elif "torso" in (la, lb) or "head" in (la, lb):
            kinds.add("몸통·머리")
        else:
            kinds.add("다른 팔·다리")
    return "·".join(sorted(kinds))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--placement", default="backpack")
    args = ap.parse_args()
    rows, ctx = run(placement=args.placement)
    for r in rows + ctx:
        tag = f" (맥락 {r['base']})" if r["base"] else ""
        if r["hit"] is None:
            print(f"{r['joint']:18s} {r['dir']} 끝 {r['end']:7.1f}: 닿지 않음{tag}")
        else:
            print(f"{r['joint']:18s} {r['dir']} 끝 {r['end']:7.1f}: {r['hit']:7.1f}°에서 {r['pairs']} [{classify(r['pairs'])}]{tag}")
