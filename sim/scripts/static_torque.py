"""정적 관절 토크(대략치, 사용자 요청 5b) — 상자 모델 + 질량 예산.

자세(params poses)마다 발바닥을 바닥에 평평히 두고, 무게중심이 지지 발 위에 오게 몸통 기울기(쪼그려 앉기)나
옆 기울기(한 발 서기)를 맞춘 뒤, 정지 상태의 관절 토크를 MuJoCo로 계산한다.

    τ = qfrc_bias(중력) − Σ Jᵀ F    (F = 바닥 반력: 두 발이면 W/2씩, 한 발이면 W, 작용점 = 무게중심 바로 아래)

몸통 6자유도 쪽 나머지(힘·모멘트 균형)가 0에 가까운지로 계산을 확인한다. 기준은 params torque_gate:
연속 = 스톨 × continuous_ratio(0.28 N·m), 순간 최대 = 스톨 × peak_ratio(1.12 N·m).

    python -m sim.scripts.static_torque --placement backpack
"""
from __future__ import annotations

import argparse
import math

import mujoco
import numpy as np

from cad.params import load
from sim.scripts.gen_mjcf import build_xml

SIDES = ("r", "l")


def limits(P):
    tg = P.torque_gate
    stall = P.servo.stall_torque_nm[tg.voltage]
    return stall * tg.continuous_ratio, stall * tg.peak_ratio


def _leg(side, hip_pitch=0.0, knee=0.0, ankle_pitch=0.0, hip_roll=0.0, ankle_roll=0.0):
    return {f"{side}_hip_pitch": hip_pitch, f"{side}_knee": knee, f"{side}_ankle_pitch": ankle_pitch,
            f"{side}_hip_roll": hip_roll, f"{side}_ankle_roll": ankle_roll}


class Model:
    def __init__(self, xml):
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.base = self.m.body("base_link").id
        self.foot = {s: self.m.body(f"{s}_foot").id for s in SIDES}
        self.foot_geom = {s: self.m.geom(f"{s}_foot").id for s in SIDES}
        self.W = self.m.body_subtreemass[self.base] * -self.m.opt.gravity[2]

    def place(self, angles, base_pitch=0.0, support=SIDES):
        """관절각(deg)과 몸통 피치를 넣고, 지지 발 바닥이 z=0에 오게 몸통 높이를 맞춘다."""
        m, d = self.m, self.d
        d.qpos[:] = m.qpos0
        d.qvel[:] = 0
        half = math.radians(base_pitch) / 2
        d.qpos[3:7] = (math.cos(half), 0.0, math.sin(half), 0.0)
        for name, deg in angles.items():
            d.qpos[m.jnt_qposadr[m.joint(name).id]] = math.radians(deg)
        mujoco.mj_kinematics(m, d)
        low = min(self._sole_z(s) for s in support)
        d.qpos[2] -= low
        mujoco.mj_forward(m, d)

    def _sole_z(self, side):
        g = self.foot_geom[side]
        R = self.d.geom_xmat[g].reshape(3, 3)
        corners = [np.array([sx, sy, -1.0]) * self.m.geom_size[g] for sx in (-1, 1) for sy in (-1, 1)]
        return min((self.d.geom_xpos[g] + R @ c)[2] for c in corners)

    def com(self):
        return self.d.subtree_com[self.base].copy()

    def foot_rect(self, side):
        g = self.foot_geom[side]
        c, h = self.d.geom_xpos[g], self.m.geom_size[g]
        return c[0] - h[0], c[0] + h[0], c[1] - h[1], c[1] + h[1]

    def foot_tilt_deg(self, side):
        R = self.d.xmat[self.foot[side]].reshape(3, 3)
        return math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))

    def torques(self, support):
        """(관절별 토크 dict, 몸통 쪽 나머지 노름, 작용점들)."""
        m, d = self.m, self.d
        tau = d.qfrc_bias.copy()
        c = self.com()
        pts = []
        if len(support) == 1:
            loads = {support[0]: (np.array([c[0], c[1], 0.0]), self.W)}
        else:
            # 두 발: 작용점은 각 발 가운데 줄(y)과 무게중심 x. 하중은 x축 모멘트 균형으로 나눈다
            ys = {s: sum(self.foot_rect(s)[2:]) / 2 for s in support}
            a, b = support
            fa = self.W * (c[1] - ys[b]) / (ys[a] - ys[b])
            loads = {a: (np.array([c[0], ys[a], 0.0]), fa), b: (np.array([c[0], ys[b], 0.0]), self.W - fa)}
        for s, (p, fz) in loads.items():
            F = np.array([0.0, 0.0, fz])
            jac = np.zeros((3, m.nv))
            mujoco.mj_jac(m, d, jac, None, p, self.foot[s])
            tau -= jac.T @ F
            pts.append((s, p))
        out = {}
        for j in range(m.njnt):
            if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE:
                out[m.joint(j).name] = float(tau[m.jnt_dofadr[j]])
        return out, float(np.linalg.norm(tau[:6])), pts


def _bisect(f, a, b, it=60):
    fa, fb = f(a), f(b)
    if fa * fb > 0:
        return None
    for _ in range(it):
        mid = (a + b) / 2
        fm = f(mid)
        if fa * fm <= 0:
            b, fb = mid, fm
        else:
            a, fa = mid, fm
    return (a + b) / 2


def solve_pose(M: Model, P, name):
    """자세 이름 → (관절각, 몸통 피치, 지지 발, 설명)."""
    ps = P.poses[name]
    rng = P.joint_ranges
    knee = ps.knee
    angles = {}
    note = ""
    if name in ("stand", "arms_forward", "arms_side"):
        for s in SIDES:
            angles.update(_leg(s, -knee / 2, knee, -knee / 2))
        if name == "arms_forward":
            for s in SIDES:
                angles[f"{s}_shoulder_pitch"] = ps.shoulder_pitch
        if name == "arms_side":
            angles["r_shoulder_roll"] = -ps.shoulder_roll_out
            angles["l_shoulder_roll"] = ps.shoulder_roll_out
        return angles, 0.0, SIDES, note
    if name == "squat":
        ank = ps.ankle_pitch

        def setup(beta):
            a = {}
            for s in SIDES:
                a.update(_leg(s, -(knee + ank + beta), knee, ank))
            M.place(a, beta, SIDES)
            x0, x1, _, _ = M.foot_rect("r")
            return a, M.com()[0] - (x0 + x1) / 2

        hip_lo = rng.r_hip_pitch[0]
        beta = _bisect(lambda b: setup(b)[1], 0.0, -(knee + ank) - hip_lo)
        if beta is None:
            raise RuntimeError("쪼그려 앉기: 무게중심을 발 위에 둘 몸통 기울기를 찾지 못함")
        angles, _ = setup(beta)
        note = f"몸통 앞으로 {beta:.1f}°, 고관절 피치 {angles['r_hip_pitch']:.1f}°"
        return angles, beta, SIDES, note
    if name == "single_leg":
        sh, sk_ = ps.swing_hip_pitch, ps.swing_knee

        def setup(r):
            # 두 다리를 나란히 기울인다(든 다리도 고관절 롤 r, 발은 바닥과 나란히). 든 다리 롤이 범위(SPEC v1.2 안쪽 5°)를
            # 넘으면 그 끝에 둔다 — 든 다리는 무게를 받지 않아 디딤 다리 토크에는 영향이 작다
            rl = min(max(r, rng.l_hip_roll[0]), rng.l_hip_roll[1])
            a = _leg("r", -knee / 2, knee, -knee / 2, r, -r)
            a.update(_leg("l", sh, sk_, -(sh + sk_), rl, -rl))
            M.place(a, 0.0, ("r",))
            _, _, y0, y1 = M.foot_rect("r")
            return a, M.com()[1] - (y0 + y1) / 2

        lo = max(rng.r_hip_roll[0], -rng.r_ankle_roll[1])
        hi = min(rng.r_hip_roll[1], -rng.r_ankle_roll[0])
        r = _bisect(lambda v: setup(v)[1], lo, hi)
        if r is None:
            # SPEC v1.2 고관절 롤 안쪽 5°로는 무게중심을 발 가운데까지 못 옮긴다 → 범위 끝(발판 안이면 계산은 된다)
            r = min((lo, hi), key=lambda v: abs(setup(v)[1]))
            off = setup(r)[1]
            note = f"고관절 롤 범위 끝 {r:.1f}° — 무게중심이 오른발 가운데에서 {abs(off):.0f} mm 안쪽"
        else:
            note = f"두 고관절 롤 {r:.1f}°, 두 발목 롤 {-r:.1f}°(다리 나란히)"
        angles, _ = setup(r)
        return angles, 0.0, ("r",), note
    raise KeyError(name)


def self_contacts(M: Model):
    """지금 자세에서 닿는 링크 쌍(바닥 제외)."""
    from sim.scripts.gen_mjcf import contact_pairs

    mujoco.mj_collision(M.m, M.d)
    return sorted(contact_pairs(M.m, M.d))


def run(P=None, placement="backpack"):
    P = P or load()
    xml, _ = build_xml(P, placement)
    M = Model(xml)
    res = {}
    for name in P.poses:
        angles, beta, support, note = solve_pose(M, P, name)
        M.place(angles, beta, support)
        tau, resid, pts = M.torques(support)
        c = M.com()
        inside = []
        for s, p in pts:
            x0, x1, y0, y1 = M.foot_rect(s)
            inside.append(bool(x0 <= p[0] <= x1 and y0 <= p[1] <= y1))
        res[name] = {"angles": angles, "base_pitch": beta, "support": support, "note": note, "tau": tau,
                     "residual": resid, "com": c, "cop_inside": all(inside),
                     "foot_tilt": max(M.foot_tilt_deg(s) for s in support), "contacts": self_contacts(M)}
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--placement", default="backpack")
    args = ap.parse_args()
    P = load()
    cont, peak = limits(P)
    res = run(P, args.placement)
    names = list(next(iter(res.values()))["tau"])
    print(f"연속 {cont:.2f} N·m, 순간 {peak:.2f} N·m")
    print(" " * 18 + "".join(f"{n:>13s}" for n in res))
    for j in names:
        print(f"{j:18s}" + "".join(f"{abs(r['tau'][j]):13.3f}" for r in res.values()))
    for n, r in res.items():
        print(n, r["note"], "나머지 %.2e" % r["residual"], "작용점 발 안" if r["cop_inside"] else "작용점 발 밖!",
              "발 기울기 %.2f°" % r["foot_tilt"], "무게중심", np.round(r["com"] * 1000, 1), "닿음", r["contacts"])
