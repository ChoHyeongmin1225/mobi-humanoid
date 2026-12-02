"""정적 관절 토크(대략치, 사용자 요청 5b) — 상자 모델 + 질량 예산.

자세(params poses)마다 발바닥을 바닥에 평평히 두고, 무게중심이 지지 발 위에 오게 몸통 기울기(쪼그려 앉기)나
옆 기울기(한 발 서기)를 맞춘 뒤, 정지 상태의 관절 토크를 MuJoCo로 계산한다.

    τ = qfrc_bias(중력) − Σ Jᵀ F    (F = 바닥 반력: 두 발이면 W/2씩, 한 발이면 W, 작용점 = 무게중심 바로 아래)

몸통 6자유도 쪽 나머지(힘·모멘트 균형)가 0에 가까운지로 계산을 확인한다. 기준은 params torque_gate:
연속 = 스톨 × continuous_ratio(0.28 N·m), 순간 최대 = 스톨 × peak_ratio(1.12 N·m).

    python -m sim.scripts.static_torque                 # 단계 2 부품 모델(기본)
    python -m sim.scripts.static_torque --model stage1 --placement backpack

한 발 서기는 무게중심이 디딤 발 가운데(옆·앞뒤) 위에 오는 자세만 쓴다(v1.3 사용자 결정 2 — 범위 끝에서 멈추는 대안은
넘어지는 자세라 쓰지 않는다). 범위 안에서 그 자세를 못 찾으면 오류를 낸다.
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
    """xml: 단계 1 상자 모델(발 = 상자 형상 '{s}_foot') 또는 sole을 준 단계 2 부품 모델(발바닥 = params foot 사각형)."""

    def __init__(self, xml, sole=None, notch=None):
        self.notch = notch                  # v0.14 {side: (x0, x1, y0, y1) m, 발 몸체 좌표} — 뒤꿈치 홈(단계 2 모델만)
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.base = self.m.body("base_link").id
        self.foot = {s: self.m.body(f"{s}_foot").id for s in SIDES}
        self.sole = sole                    # {side: (가운데 오프셋 m, 반 크기 m)} — 발 몸체 좌표
        if sole is None:
            self.foot_geom = {s: self.m.geom(f"{s}_foot").id for s in SIDES}
        self.W = self.m.body_subtreemass[self.base] * -self.m.opt.gravity[2]

    def _frame(self, side):
        """발바닥 사각형: (가운데 월드, 회전, 반 크기 x·y)."""
        if self.sole is None:
            g = self.foot_geom[side]
            R = self.d.geom_xmat[g].reshape(3, 3)
            h = self.m.geom_size[g]
            return self.d.geom_xpos[g] + R @ np.array([0, 0, -h[2]]), R, h[:2]
        off, half = self.sole[side]
        b = self.foot[side]
        R = self.d.xmat[b].reshape(3, 3)
        return self.d.xpos[b] + R @ off, R, half

    def place(self, angles, base_pitch=0.0, support=SIDES, base_roll=0.0):
        """관절각(deg)과 몸통 피치·롤(롤 + = x축 오른손, 머리가 오른쪽(−y)으로)을 넣고, 지지 발 바닥이 z=0에 오게
        몸통 높이를 맞춘다."""
        m, d = self.m, self.d
        d.qpos[:] = m.qpos0
        d.qvel[:] = 0
        hp, hr = math.radians(base_pitch) / 2, math.radians(base_roll) / 2
        qp = np.array([math.cos(hp), 0.0, math.sin(hp), 0.0])
        qr = np.array([math.cos(hr), math.sin(hr), 0.0, 0.0])
        q = np.zeros(4)
        mujoco.mju_mulQuat(q, qp, qr)
        d.qpos[3:7] = q
        for name, deg in angles.items():
            d.qpos[m.jnt_qposadr[m.joint(name).id]] = math.radians(deg)
        mujoco.mj_kinematics(m, d)
        low = min(self._sole_z(s) for s in support)
        d.qpos[2] -= low
        mujoco.mj_forward(m, d)

    def _sole_z(self, side):
        c, R, h = self._frame(side)
        return min((c + R @ np.array([sx * h[0], sy * h[1], 0.0]))[2] for sx in (-1, 1) for sy in (-1, 1))

    def com(self):
        return self.d.subtree_com[self.base].copy()

    def foot_rect(self, side):
        c, R, h = self._frame(side)
        return c[0] - h[0], c[0] + h[0], c[1] - h[1], c[1] + h[1]

    def in_sole(self, side, p):
        """작용점 p(세계)가 발바닥 안인지 — 사각형에서 뒤꿈치 홈(v0.14 SPEC 8장 발, 발 지지 다각형)을 뺀다."""
        x0, x1, y0, y1 = self.foot_rect(side)
        if not (x0 <= p[0] <= x1 and y0 <= p[1] <= y1):
            return False
        n = (self.notch or {}).get(side)
        if n is None:
            return True
        b = self.foot[side]
        q = self.d.xmat[b].reshape(3, 3).T @ (np.asarray(p, float) - self.d.xpos[b])
        return not (n[0] <= q[0] <= n[1] and n[2] <= q[1] <= n[3])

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
        # v0.18: 균형 자리 = 평평하게 디디는 구간의 가운데 + stance.squat_balance_fwd_mm. 깊이 굽힌 무릎의 서보 처짐이 몸을 뒤로 젖혀
        # 무게중심이 물러나는 몫을 미리 앞에 둔다(굴림 발판은 평평한 구간 안에서만 버틴다 — 스스로 정한 것 115). 0이면 가운데 그대로.
        # 단계 2 부품 모델(발바닥 = 평평하게 디디는 구간)에만 쓴다 — 단계 1 상자 모델은 발 상자 가운데 그대로(그때의 정적 계산을 다시 내는 용도)
        fwd = float(P.stance.get("squat_balance_fwd_mm", 0.0)) / 1000.0 if M.sole is not None else 0.0

        def setup(beta):
            a = {}
            for s in SIDES:
                a.update(_leg(s, -(knee + ank + beta), knee, ank))
            M.place(a, beta, SIDES)
            x0, x1, _, _ = M.foot_rect("r")
            return a, M.com()[0] - (x0 + x1) / 2 - fwd

        hip_lo = rng.r_hip_pitch[0]
        beta = _bisect(lambda b: setup(b)[1], 0.0, -(knee + ank) - hip_lo)
        if beta is None:
            raise RuntimeError("쪼그려 앉기: 무게중심을 발 위에 둘 몸통 기울기를 찾지 못함")
        angles, _ = setup(beta)
        note = f"몸통 앞으로 {beta:.1f}°, 고관절 피치 {angles['r_hip_pitch']:.1f}°"
        return angles, beta, SIDES, note
    if name == "single_leg":
        sh, sk_ = ps.swing_hip_pitch, ps.swing_knee

        def setup(r, dp, lean=0.0):
            # 두 다리를 나란히: 두 고관절 롤 r(같은 각, 차 0 — 사용자 결정 v1.3-2), 몸통을 디딤 쪽으로 lean,
            # 두 발목 롤 −(r + lean)으로 발바닥 평평. 디딤 다리 발목·고관절 피치를 dp만큼 같이 돌려 앞뒤도 맞춘다.
            b = r + lean
            a = _leg("r", -knee / 2 + dp, knee, -knee / 2 - dp, r, -b)
            a.update(_leg("l", sh, sk_, -(sh + sk_), r, -b))
            M.place(a, 0.0, ("r",), base_roll=lean)
            x0, x1, y0, y1 = M.foot_rect("r")
            c = M.com()
            return a, c[1] - (y0 + y1) / 2, c[0] - (x0 + x1) / 2

        lo = max(rng.r_hip_roll[0], rng.l_hip_roll[0])
        hi = min(rng.r_hip_roll[1], rng.l_hip_roll[1])
        upright = _bisect(lambda v: setup(v, 0.0)[1], 0.0, 45.0)      # 몸통 똑바로일 때 필요한 롤(범위 무시, 보고용)
        dp, lean, r = 0.0, 0.0, None
        for _ in range(4):                  # 옆(롤·기울기)과 앞뒤(피치)를 번갈아 맞춘다
            r = _bisect(lambda v: setup(v, dp)[1], lo, hi)
            lean = 0.0
            if r is None:
                # 범위 안 롤로는 모자라면 롤을 범위 끝에 두고 몸통을 디딤 쪽으로 조금 기울인다(발목 롤 범위 안)
                r = hi
                lean = _bisect(lambda v: setup(r, dp, v)[1], 0.0, 10.0)
                if lean is None or r + lean > -rng.r_ankle_roll[0]:
                    raise RuntimeError("한 발 서기: 무게중심을 디딤 발 가운데 위에 둘 수 없다(롤·발목 롤 범위)")
            dp = _bisect(lambda v: setup(r, v, lean)[2], -20.0, 20.0)
            if dp is None:
                raise RuntimeError("한 발 서기: 무게중심을 디딤 발 앞뒤 가운데에 둘 수 없다")
        angles, ey, ex = setup(r, dp, lean)
        note = (f"두 고관절 롤 {r:.1f}°(디딤 다리 안쪽), 몸통 디딤 쪽 {lean:.2f}°, 두 발목 롤 {-(r + lean):.1f}°, "
                f"디딤 다리 피치 보정 {dp:+.1f}° — 무게중심이 디딤 발 가운데에서 옆 {ey * 1000:+.2f}·앞뒤 {ex * 1000:+.2f} mm. "
                f"몸통 똑바로면 롤 {upright:.1f}° 필요" if upright is not None else "")
        return angles, (0.0, lean), ("r",), note
    raise KeyError(name)


def self_contacts(M: Model):
    """지금 자세에서 닿는 링크 쌍(바닥 제외)."""
    from sim.scripts.gen_mjcf import contact_pairs

    mujoco.mj_collision(M.m, M.d)
    return sorted(contact_pairs(M.m, M.d))


def stage2_model(P):
    """단계 2 부품 MJCF(부품 질량) + params 발바닥 사각형."""
    from sim.scripts import gen_mjcf2
    xml = gen_mjcf2.build_xml(P)
    off = P.leg.axis_offsets.ankle_roll_sole
    from cad.parts.leg import rocker, sole_notch, support_x
    sx0, sx1 = support_x(P)                                  # 평평하게 디디는 구간(평발 = 발 길이 → 아래 값이 발판 가운데·발 크기 그대로, 굴림 발판 = 가운데 평평한 구간)
    half = np.array([sx1 - sx0, P.foot.size[1]], float) / 2 / 1000
    sole = {s: (np.array([(sx0 + sx1) / 2, off[1] * (1 if s == "l" else -1), off[2]], float) / 1000, half) for s in SIDES}
    n = None if rocker(P) is not None else sole_notch(P)    # 굴림 발판의 평평한 구간은 뒤꿈치 홈보다 앞이다
    notch = None if n is None else {"l": (n[0] / 1000, n[1] / 1000, n[2] / 1000, n[3] / 1000),
                                    "r": (n[0] / 1000, n[1] / 1000, -n[3] / 1000, -n[2] / 1000)}
    return Model(xml, sole, notch)


def run(P=None, placement="backpack", model="stage1"):
    P = P or load()
    if model == "stage2":
        M = stage2_model(P)
    else:
        xml, _ = build_xml(P, placement)
        M = Model(xml)
    res = {}
    for name in P.poses:
        angles, beta, support, note = solve_pose(M, P, name)
        pitch, roll = beta if isinstance(beta, tuple) else (beta, 0.0)
        M.place(angles, pitch, support, base_roll=roll)
        tau, resid, pts = M.torques(support)
        c = M.com()
        inside = []
        for s, p in pts:
            inside.append(bool(M.in_sole(s, p)))
        res[name] = {"angles": angles, "base_pitch": pitch, "base_roll": roll, "support": support, "note": note, "tau": tau,
                     "residual": resid, "com": c, "cop_inside": all(inside),
                     "foot_tilt": max(M.foot_tilt_deg(s) for s in support), "contacts": self_contacts(M)}
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--placement", default="backpack")
    ap.add_argument("--model", default="stage2", choices=("stage1", "stage2"))
    args = ap.parse_args()
    P = load()
    cont, peak = limits(P)
    res = run(P, args.placement, args.model)
    names = list(next(iter(res.values()))["tau"])
    print(f"연속 {cont:.2f} N·m, 순간 {peak:.2f} N·m")
    print(" " * 18 + "".join(f"{n:>13s}" for n in res))
    for j in names:
        print(f"{j:18s}" + "".join(f"{abs(r['tau'][j]):13.3f}" for r in res.values()))
    for n, r in res.items():
        print(n, r["note"], "나머지 %.2e" % r["residual"], "작용점 발 안" if r["cop_inside"] else "작용점 발 밖!",
              "발 기울기 %.2f°" % r["foot_tilt"], "무게중심", np.round(r["com"] * 1000, 1), "닿음", r["contacts"])
