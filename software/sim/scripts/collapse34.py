"""단계 3.4 A(SPEC v1.7 참고 1): 앉은 자세(고관절 굽힘 30° 이상)에서 토크를 끈 채(관절 마찰만) 뒤·옆으로 무너질 때 서보끼리 닿는지.

    python -m sim.scripts.collapse34        # → out/reports/stage34_collapse.json (약 1분)

모델: 단계 3 R0 모델(robot_stage3_xmr — 질량, 관절 한계 = 기구 정지턱)에 부품 기본 형상(단계 2와 같은 상자·원기둥, 정지턱 포함)의
충돌을 켠다. 부품끼리·부품과 바닥이 닿고, 부모–자식 링크는 MuJoCo 기본대로 보지 않는다(정지턱은 관절 한계). 영점 자세에서 이미
겹치는 몸체 쌍(단계 2와 같은 '영점 겹침')은 뺀다. 토크를 켠 채 앉은 자세로 1초 선 뒤 토크를 끈다(kp = kd = 0, 관절 마찰
actuators.frictionloss만 남음). 그대로·뒤로·왼쪽·오른쪽으로 0.3 m/s 밀어 3초. 서보(몸체·혼)끼리 닿은 곳과 서보에 다른 부품이
닿은 곳을 몸체가 다른 쌍만 센다.
"""
from __future__ import annotations

import json
import math

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load
from sim.stage3.servo import Sim

OUT = ROOT / "out" / "reports" / "stage34_collapse.json"
POSES = {
    "sit30": {"hip_pitch": -30.0, "knee": 60.0, "ankle_pitch": -30.0},     # 고관절 굽힘 30°(끄기 전 자세의 최소, SPEC v1.7)
    "sit45": {"hip_pitch": -45.0, "knee": 90.0, "ankle_pitch": -45.0},
    "squat": {"hip_pitch": -70.0, "knee": 110.0, "ankle_pitch": -40.0},    # 쪼그려 앉기(stage2_poses.squat)
}
PUSHES = {"none": (0.0, 0.0), "back": (-0.3, 0.0), "left": (0.0, 0.3), "right": (0.0, -0.3)}
PRIM, FLOOR = 2, 1                         # 접촉 비트: 부품 형상 contype 2·conaffinity 3(부품·바닥), 바닥·발바닥은 1


def _xml(P, variant, exclude=()):
    xml = (ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{variant}.xml").read_text(encoding="utf-8")
    xml = xml.replace('contype="0" conaffinity="0" group="1"', f'contype="{PRIM}" conaffinity="{PRIM | FLOOR}" group="1"')
    if exclude:
        ex = "\n".join(f'    <exclude body1="{a}" body2="{b}"/>' for a, b in exclude)
        xml = xml.replace("</mujoco>", f"  <contact>\n{ex}\n  </contact>\n</mujoco>")
    return xml


def model(P=None, variant="xmr"):
    """(MjModel, 영점 겹침 쌍)."""
    P = P or load()
    m = mujoco.MjModel.from_xml_string(_xml(P, variant))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    pairs = set()
    for c in d.contact[:d.ncon]:
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        if b1 != b2 and m.geom_group[c.geom1] == 1 and m.geom_group[c.geom2] == 1:
            pairs.add(tuple(sorted((m.body(b1).name, m.body(b2).name))))
    pairs = sorted(pairs)
    return mujoco.MjModel.from_xml_string(_xml(P, variant, pairs)), pairs


def _kind(name: str) -> str:
    part = name.rsplit("__", 1)[0]
    if part.endswith(("_servo", "_horn", "_idler")):
        return "servo"
    return "print"


def run(P, m, pose_name, push, seconds=3.0, variant="xmr"):
    sim = Sim(variant, P)
    arm = sim.m.dof_armature.copy()
    sim.m, sim.d = m, mujoco.MjData(m)
    sim.m.dof_armature[:] = arm
    pose = {f"{s}_{j}": v for s in ("l", "r") for j, v in POSES[pose_name].items()}
    sim.set_pose(pose)
    for _ in range(int(P.stage3.policy_hz)):                          # 토크 켜고 1초
        sim.command(pose)
        sim.step_policy(record=False)
    if sim.fallen():
        return {"pose": pose_name, "push": push, "stood": False}
    sim.kp[:] = 0.0                                                    # 토크 끔
    sim.kd[:] = 0.0
    d = sim.d
    d.ctrl[:] = 0.0          # v0.11 고침: 아래는 mj_step을 바로 부르므로 마지막 토크 명령이 남아 있었다(3.4 결과는 그 상태)
    d.qvel[0] += PUSHES[push][0]
    d.qvel[1] += PUSHES[push][1]
    hits = {}
    knee_max = 0.0
    n = int(round(seconds / m.opt.timestep))
    for _ in range(n):
        mujoco.mj_step(m, d)
        for c in d.contact[:d.ncon]:
            g1, g2 = c.geom1, c.geom2
            if m.geom_group[g1] != 1 or m.geom_group[g2] != 1:
                continue
            k1, k2 = _kind(m.geom(g1).name), _kind(m.geom(g2).name)
            if "servo" not in (k1, k2):
                continue
            key = tuple(sorted((m.geom(g1).name, m.geom(g2).name)))
            pen = max(0.0, -c.dist) * 1000.0
            h = hits.setdefault(key, {"servo_servo": k1 == k2 == "servo", "first_s": round(float(d.time), 3), "max_pen_mm": 0.0})
            h["max_pen_mm"] = round(max(h["max_pen_mm"], pen), 2)
        for s in ("l", "r"):
            knee_max = max(knee_max, math.degrees(d.qpos[m.jnt_qposadr[m.joint(f"{s}_knee").id]]))
    q = {j: round(math.degrees(d.qpos[m.jnt_qposadr[m.joint(j).id]]), 1) for j in sim.joints if "hip_pitch" in j or "knee" in j}
    base_z = float(d.qpos[2])
    return {"pose": pose_name, "push": push, "stood": True, "knee_max_deg": round(knee_max, 1), "final": q,
            "base_z_mm": round(base_z * 1000, 1),
            "servo_servo": [{"pair": k, **v} for k, v in sorted(hits.items()) if v["servo_servo"]],
            "servo_other": [{"pair": k, **v} for k, v in sorted(hits.items()) if not v["servo_servo"]]}


def main():
    P = load()
    m, excl = model(P)
    out = {"variant": "xmr", "exclude": excl, "frictionloss_nm": float(P.actuators.frictionloss), "rows": []}
    for pose in POSES:
        for push in PUSHES:
            r = run(P, m, pose, push)
            out["rows"].append(r)
            ss = ", ".join(f"{h['pair'][0]}–{h['pair'][1]} {h['max_pen_mm']} mm" for h in r.get("servo_servo", [])) or "없음"
            so = len(r.get("servo_other", []))
            print(f"{pose:6s} {push:5s} 섰음 {r['stood']} 무릎 최대 {r.get('knee_max_deg')}° 서보끼리: {ss} | 서보–출력물 {so}쌍")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    return out


if __name__ == "__main__":
    main()
