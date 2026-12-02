"""단계 3 시나리오(SPEC 10장 토크 게이트): 서기, 한 발 서기, 쪼그려 앉기, 보행, 옆걸음, 제자리 회전, 팔 동작.

모든 시나리오는 서기 자세(고관절 −15, 무릎 30, 발목 −15, 어깨 롤 바깥 10°)에서 시작해 정책 50 Hz로 관절 목표를 낸다.
보행류는 gait(미리보기 제어 + 역운동학) + IMU 보정(몸통 기울기·각속도 → 두 발목).
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

from cad.params import load
from sim import ik
from sim.stage3 import gait
from sim.stage3.servo import Sim

LEG = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")


def stand_pose(P, knee=None) -> dict:
    """서기 자세: 무릎 k, 고관절은 −k/2, 발목은 −k/2에서 stance.stand_lean_deg(v0.18)만큼 더 숙인다 — 고관절·무릎은 그대로이고
    몸 전체가 발목에서 앞으로 기운다(1°에 무게중심 약 3.6 mm). 자세를 놓으면 서보 처짐(주로 무릎)이 몸을 뒤로 2°쯤 젖혀
    작용점이 발목 축 뒤까지 물러나는데, 굴림 발판은 평평한 구간(49 mm) 안에서만 서 있을 수 있어 그만큼을 발목에서 되돌린다.
    걸음새의 기본 자세(무릎 50° 등)도 같다 — 걷기 전에 이 자세를 놓고 가라앉는 동안 같은 일이 일어난다(걸음 명령 자체는
    역운동학이 몸통 수직으로 풀어 달라지지 않는다). 고관절 각은 바꾸지 않는다 — 고관절을 펴면 전원이 꺼져 무너질 때 발목 서보가
    고관절 롤 가드에 닿는다(스스로 정한 것 115)."""
    k = P.stance.stand_knee_deg if knee is None else knee
    lean = float(P.stance.get("stand_lean_deg", 0.0))
    out = {}
    for s in ("l", "r"):
        out.update({f"{s}_hip_pitch": -k / 2, f"{s}_knee": k, f"{s}_ankle_pitch": -k / 2 - lean})
    out["l_shoulder_roll"] = P.arm.walk_shoulder_roll_out
    out["r_shoulder_roll"] = -P.arm.walk_shoulder_roll_out
    return out


class ComX:
    """앞뒤 무게중심 쏠림 추정(단계 3.3, params stage3.com_x_est). 모델 무게중심이 실제와 e만큼 어긋나면 서 있을 때 두 발목 피치
    하중의 합이 계획(앞먹임)보다 m·g·e만큼 달라진다. 그 차이(실제 로봇도 아는 값: kp × (보낸 목표 − 엔코더))를 tau_f로 거르고
    ÷ (m·g)로 적분해 계획 무게중심 x를 옮긴다(b → −e). source='imu'면 몸통 피치(rad × 무게중심 높이)를 쓴다."""

    def __init__(self, P, sim, on=None):
        c = P.stage3.com_x_est
        self.on = bool(c.enabled if on is None else on)   # YAML 키 "on"은 참값이 되어 enabled로
        self.src, self.ki, self.tau = str(c.source), float(c.ki), float(c.tau_f)
        self.max = float(c.max_mm) / 1000
        self.target = float(c.get("target_mm", 0.0)) / 1000   # v0.9 추정이 맞추는 앞뒤 목표(앞 +, 단계 3.4 B)
        self.gated = bool(c.get("imu_gated", False))           # v0.9 IMU 발목 보정이 켜졌을 때만 돈다(꺼지면 값을 유지)
        self.imu = True                                         # 부르는 쪽이 IMU 발목 보정 상태를 넣는다

        self.event_s = float(c.get("limit_event_s", math.inf))
        self.at_limit_s, self.events = 0.0, 0                   # 한계에 붙은 시간·EVENT 수(펌웨어는 단계 4)
        self.hold = False                                       # v0.9(SPEC v1.9) 제자리 회전·한 발 서기 동안 부르는 쪽이 켠다
        self.mg = float(sim.m.body_subtreemass[1]) * 9.81
        J = sim.joints
        self.idx = [J.index("l_ankle_pitch"), J.index("r_ankle_pitch")]
        self.filt, self.b = 0.0, 0.0
        self.log = []

    def update(self, sim, kp, cmd_deg, ff_deg, dt, zc=0.25):
        """cmd_deg·ff_deg: 직전에 보낸 목표와 그 안의 앞먹임(deg, sim.joints 순서 배열). 반환: 계획 무게중심 x 이동(m).
        추정 오차는 e − target(목표만큼 앞에 서게). imu_gated면 IMU 발목 보정이 꺼진 동안 적분을 멈추고 값을 유지한다.
        한계(±max)에 limit_event_s 넘게 붙으면 EVENT를 한 번 센다. hold(제자리 회전·한 발 서기, SPEC v1.9 10장)면 적분을 멈추고
        값을 유지하며, 한계 시간도 세지 않는다('한계 3초' 알림은 걷기·서기에서만)."""
        if not self.on:
            return 0.0
        if self.hold or (self.gated and not self.imu):
            return self.b
        if self.src == "imu":
            _, pitch, _ = sim.imu()
            e = pitch * zc                                    # 몸통이 앞으로 기울면(+) 실제 무게중심이 앞
        else:
            q = sim.joint_angles()
            tau = sum(kp[i] * (math.radians(cmd_deg[i]) - q[i]) - kp[i] * math.radians(ff_deg[i]) for i in self.idx)
            e = tau / self.mg                                 # 실제 무게중심이 모델보다 뒤(e < 0)면 하중 차도 음수(서기 시험으로 확인)
        self.filt += dt / self.tau * ((e - self.target) - self.filt)
        self.b = float(np.clip(self.b - self.ki * self.filt * dt, -self.max, self.max))
        if abs(self.b) >= self.max - 1e-9:
            self.at_limit_s += dt
            if self.at_limit_s > self.event_s and self.at_limit_s - dt <= self.event_s:
                self.events += 1
        else:
            self.at_limit_s = 0.0
        self.log.append((self.filt, self.b))
        return self.b


class Walker:
    """미리보기 제어 궤적 → 관절 목표(골반 똑바로, 높이 고정) + 앞먹임 + IMU 보정.

    제어기는 이름값 모델(무작위화를 모르는 MJCF, 접촉·마찰 손실 끔)과 이름값 서보 kp·kd로 계산한다 — 실제 로봇의 OpenCR도
    이 모델만 안다. 목표 = 역운동학 각 + τ_ff/kp + (kd/kp)·속도(역기전력 지연 보상) + IMU 발목 보정.
    τ_ff는 계획 궤적의 역동역학(mj_inverse)에서 발 반력을 뺀 관절 토크다. 한 발 지지면 몸통 6자유도 나머지를 디딤 발 렌치로
    풀고, 두 발이면 계획 ZMP로 나눈 무게 비율로 가중 최소 노름 해를 쓴다.
    """

    def __init__(self, sim: Sim, P=None, knee=None):
        from cad import ROOT
        from sim.stage3.servo import servo_params
        self.sim, self.P = sim, P or sim.P
        P = self.P
        self.G = {s: ik.geometry(P, s) for s in ("l", "r")}
        self.knee = P.stage3.gait.knee if knee is None else knee
        from sim.stage3.servo import MODEL_OVERRIDE
        mc = mujoco.MjModel.from_xml_path(str(MODEL_OVERRIDE.get(sim.variant) or ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{sim.variant}.xml"))
        mc.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT) | int(mujoco.mjtDisableBit.mjDSBL_FRICTIONLOSS)
        self.mc, self.dc = mc, mujoco.MjData(mc)
        sp = [servo_params(P, sim.kinds[j], volts=sim.volts) for j in sim.joints]
        self.kp_n = np.array([v["kp"] for v in sp])
        self.kd_n = np.array([v["kd"] for v in sp])
        for i, (N, eff, *_r) in sim.gear.items():                  # 감속 관절: 관절 쪽 강성 = 서보 × 비² × 효율
            self.kp_n[i] *= N * N * eff
            self.kd_n[i] *= N * N * eff
        self.qadr_c = np.array([mc.jnt_qposadr[mc.joint(j).id] for j in sim.joints])
        self.vadr_c = np.array([mc.jnt_dofadr[mc.joint(j).id] for j in sim.joints])
        st = stand_pose(P, self.knee)
        # 골반(고관절 피치 축 가운데) 높이 — 발바닥 수평일 때의 값(서기 자세의 발목 숙임 stance.stand_lean_deg는 빼고 푼다: 걸음 명령이 그 값에 딸려 바뀌지 않게)
        f = ik.fk(self.G["l"], [0, 0, st["l_hip_pitch"], st["l_knee"], -(st["l_hip_pitch"] + st["l_knee"]), 0])
        self.z_pelvis = -f["sole"][2] / 1000.0
        sim.set_pose(st)
        m, d = sim.m, sim.d
        base = d.xpos[m.body("base_link").id]
        c = self._com_of(base.copy(), 0.0, 0.0, st)
        self.c_off = (c - base)[:2]                                 # 골반 → 무게중심(수평)
        self.zc = float(c[2] - min(d.site_xpos[m.site(f"{s}_foot__sole").id][2] for s in ("l", "r")))
        self.arms = {k: v for k, v in st.items() if "shoulder" in k or "elbow" in k}
        self.ff = bool(P.stage3.gait.gravity_ff)
        g = P.stage3.gait
        self.kp_imu, self.kd_imu = g.imu_kp, g.imu_kd
        self.kd_hip = float(g.get("imu_hip_kd", 0.0))     # 단계 3.1: 몸통 롤 각속도 → 디딤 고관절 롤(옆 흔들림 감쇠)
        b = g.get("bias", {}) or {}
        self.ki_y, self.ki_x = float(b.get("ki_y", 0.0)), float(b.get("ki_x", 0.0))   # 무게중심 쏠림 적분(단계 3.1 답 6)
        self.bias_src = str(b.get("source", "roll"))     # roll: IMU 롤, load: 발목 롤 서보 하중(kp × 위치 오차 − 계획 앞먹임)
        self.bias_tau, self.bias_max = float(b.get("tau_f", 1.0)), float(b.get("max_mm", 10)) / 1000
        self.load_gain = float(b.get("load_gain", 0.07))    # 하중(N·m) → 롤 각(rad)과 같은 크기로(이득을 같이 쓰려고)
        self.bias = np.zeros(2)                     # 추정한 쏠림을 되돌리는 계획 무게중심 이동(x, y, m)
        self.cx = ComX(P, sim)                      # 앞뒤 무게중심 쏠림 추정(단계 3.3)
        self.cx.imu = bool(self.kp_imu or self.kd_imu)   # v0.9 IMU 발목 보정이 켜졌을 때만 추정(imu_gated)
        sim._cx = self.cx                                 # 결과 정리(추정 값·EVENT)에서 읽는다
        self.origin = np.array([base[0], base[1]])
        self.feet0 = _feet_now(sim)                 # 계획 발 자리(설정 자세) — 추정의 자세 기준은 settle 뒤 처진 실제 자리가 아니라 계획 값
        self.ik_miss = 0
        self.last_cmd = None

    # ---------------------------------------------------------------- 이름값 모델 계산
    def _set_q(self, pelvis, yaw, roll, joints):
        d = self.dc
        d.qpos[:] = self.mc.qpos0
        d.qpos[:3] = pelvis
        q = np.zeros(4)
        mujoco.mju_mulQuat(q, np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]),
                           np.array([math.cos(roll / 2), math.sin(roll / 2), 0, 0]))
        d.qpos[3:7] = q
        for j, v in joints.items():
            d.qpos[self.mc.jnt_qposadr[self.mc.joint(j).id]] = math.radians(v)
        return d.qpos.copy()

    def _com_of(self, pelvis, yaw, roll, joints):
        """관절 목표와 골반 자세로 전신 무게중심(세계, m) — 질량이 큰 다리를 옮길 때 단일 질점 가정의 오차를 지운다."""
        self._set_q(pelvis, yaw, roll, joints)
        mujoco.mj_kinematics(self.mc, self.dc)
        mujoco.mj_comPos(self.mc, self.dc)
        return self.dc.subtree_com[1].copy()

    def _com_vel(self):
        m, d = self.sim.m, self.sim.d
        jac = np.zeros((3, m.nv))
        mujoco.mj_jacSubtreeCom(m, d, jac, 1)
        return (jac @ d.qvel)[:2]

    def _foot_jac(self, side, pt):
        m, d = self.mc, self.dc
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        mujoco.mj_jac(m, d, jp, jr, pt, m.body(f"{side}_foot").id)
        return jp, jr

    def _joint_ff(self, qfrc, feet, zmp_xy, stance):
        """qfrc(이름값 모델 일반화 힘, 계획 자세의 dc가 이미 계산돼 있음) − 발 렌치 → 관절 토크(sim.joints 순서)."""
        A, J = [], []
        if len(stance) == 1:
            pts = {stance[0]: np.array([zmp_xy[0], zmp_xy[1], 0.0])}      # 한 발: ZMP에서 렌치
            wt = {stance[0]: 1.0}
        else:
            pl, pr = np.asarray(feet["l"][:2]), np.asarray(feet["r"][:2])
            seg = pr - pl
            a = float(np.clip(np.dot(np.asarray(zmp_xy) - pl, seg) / max(np.dot(seg, seg), 1e-9), 0.0, 1.0))
            wt = {"l": max(1 - a, 0.02), "r": max(a, 0.02)}
            pts = {s: np.array([feet[s][0], feet[s][1], 0.0]) for s in ("l", "r")}   # 두 발: 발마다 계획 발목 점
        for s, pt in pts.items():
            jp, jr = self._foot_jac(s, pt)
            J.append((jp, jr))
            A.append(np.vstack([jp, jr]).T)                       # nv × 6: 렌치(F, M) → 일반화 힘
        b = qfrc[:6]
        if len(A) == 1:
            w = [np.linalg.lstsq(A[0][:6], b, rcond=None)[0]]
        else:
            Ab = np.hstack([A[0][:6], A[1][:6]])                  # 6 × 12
            Wi = np.diag([wt["l"]] * 6 + [wt["r"]] * 6)           # 무게 비율로 가중(가벼운 발이 덜 받게)
            x = Wi @ Ab.T @ np.linalg.solve(Ab @ Wi @ Ab.T + 1e-9 * np.eye(6), b)
            w = [x[:6], x[6:]]
        tau = qfrc.copy()
        for Ai, wi in zip(A, w):
            tau -= Ai @ wi
        return tau[self.vadr_c]

    def gravity_ff(self, out, pelvis, yaw, roll, zmp_xy, feet, stance):
        """중력 보상(정지 자세): 계획 자세에서 정적 관절 토크(중력 − 발 반력) → 목표에 τ/kp를 더한다."""
        self._set_q(pelvis, yaw, roll, out)
        d = self.dc
        d.qvel[:] = 0
        d.qacc[:] = 0
        mujoco.mj_inverse(self.mc, d)
        tau = self._joint_ff(d.qfrc_inverse.copy(), feet, zmp_xy, stance)
        for i, j in enumerate(self.sim.joints):
            out[j] = out.get(j, 0.0) + math.degrees(tau[i] / self.kp_n[i])
        return out

    def ik_pose(self, com_xy, feet, yaw=0.0, roll=0.0, extra=None, iters=3):
        """골반 위치를 고쳐 가며(전신 무게중심 = 계획 무게중심) 다리 역운동학 → (관절 deg, 골반 xyz)."""
        off = self.c_off.copy()
        out, pelvis = {}, None
        for _ in range(iters):
            pelvis = np.array([com_xy[0] - off[0], com_xy[1] - off[1], self.z_pelvis])
            out = {}
            for s in ("l", "r"):
                q = gait.leg_targets(self.P, self.G[s], pelvis, yaw, roll, feet[s][:3], feet[s][3])
                out.update({f"{s}_{j}": float(v) for j, v in zip(LEG, q)})
            out.update(self.arms)
            if extra:
                out.update(extra)
            c = self._com_of(pelvis, yaw, roll, out)
            off = off + (c[:2] - np.asarray(com_xy))
        return out, pelvis

    def targets(self, com_xy, feet, yaw=0.0, roll=0.0, extra=None, iters=3, zmp=None, stance=("l", "r")):
        """정지에 가까운 동작용: 역운동학 + 정적 중력 보상."""
        out, pelvis = self.ik_pose(com_xy, feet, yaw, roll, extra, iters)
        if self.ff:
            self.gravity_ff(out, pelvis, yaw, roll, com_xy if zmp is None else zmp, feet, stance)
        return out

    def feedback(self, tg, stance=("l", "r")):
        """IMU 발목 보정(디딤 발): 발이 바닥에 붙어 있으면 몸통 회전 = 발 회전 × R(−관절각)이라, 몸통이 피치 +(앞)·롤 +
        (오른쪽)으로 기울면 발목 피치·롤을 + 쪽으로 더해 되돌린다."""
        roll, pitch, w = self.sim.imu()
        dp = math.degrees(self.kp_imu * pitch + self.kd_imu * w[1])
        dr = math.degrees(self.kp_imu * roll + self.kd_imu * w[0])
        dh = math.degrees(self.kd_hip * w[0])
        for s in stance:
            tg[f"{s}_ankle_pitch"] = tg.get(f"{s}_ankle_pitch", 0.0) + dp
            tg[f"{s}_ankle_roll"] = tg.get(f"{s}_ankle_roll", 0.0) + dr
            if dh:
                tg[f"{s}_hip_roll"] = tg.get(f"{s}_hip_roll", 0.0) - dh
        return tg

    # ---------------------------------------------------------------- 궤적 → 목표(미리 계산)
    def precompute(self, tr, off, arm_fn=None, roll_fn=None, yaw_fn=None):
        """궤적 전체의 관절 목표(deg, sim.joints 순서)와 앞먹임을 미리 계산한다. 역운동학이 닿지 않는 표본은 직전 값을 쓴다."""
        J = self.sim.joints
        N = len(tr["t"])
        dt = float(tr["t"][1] - tr["t"][0])
        nq = self.mc.nq
        Q = np.zeros((N, len(J)))
        DQ = [np.zeros((N, len(J))), np.zeros((N, len(J)))]
        qpos = np.zeros((N, nq))
        info = []
        prev = None
        for k in range(N):
            ph = tr["phase"][k]
            com = tr["com"][k] + off
            feet = {s: tr["foot"][s][k].copy() for s in ("l", "r")}
            for s in feet:
                feet[s][:2] += off
            yaw = 0.5 * (feet["l"][3] + feet["r"][3]) if yaw_fn is None else yaw_fn(k)
            roll = 0.0 if roll_fn is None else roll_fn(k, ph)
            extra = arm_fn(tr["t"][k]) if arm_fn else None
            stance = ("l", "r") if ph == "ds" else (ph[-1],)
            try:
                out, pelvis = self.ik_pose(com, feet, yaw, roll, extra)
                prev = (out, pelvis, yaw, roll)
            except ValueError:
                self.ik_miss += 1
                if prev is None:
                    raise
                out, pelvis, yaw, roll = prev
                if extra:                                # v0.10: 다리는 직전 해, 팔·목 목표는 지금 값(멈췄다 튀지 않게)
                    out = dict(out, **extra)
            Q[k] = [out.get(j, 0.0) for j in J]
            for ax, ki in ((0, self.ki_x or self.cx.on), (1, self.ki_y)):
                if ki:                                   # 계획 무게중심을 1 mm 옮긴 목표 → 관절 목표의 기울기(deg/m)
                    c2 = com.copy()
                    c2[ax] += 0.001
                    try:
                        o2, _ = self.ik_pose(c2, feet, yaw, roll, extra)
                        DQ[ax][k] = (np.array([o2.get(j, 0.0) for j in J]) - Q[k]) / 0.001
                    except ValueError:
                        DQ[ax][k] = DQ[ax][k - 1] if k else 0.0
            qpos[k] = self._set_q(pelvis, yaw, roll, out)
            info.append((feet, tr["zmp"][k] + off, stance))
        FF = np.zeros_like(Q)
        LEAD = np.zeros_like(Q)
        if self.ff:
            m, d = self.mc, self.dc
            v_f = np.zeros((N, m.nv))
            for k in range(N - 1):
                mujoco.mj_differentiatePos(m, v_f[k], dt, qpos[k], qpos[k + 1])
            v_f[N - 1] = 0.0
            for k in range(N):
                vb = v_f[k - 1] if k > 0 else np.zeros(m.nv)
                vel = 0.5 * (vb + v_f[k]) if 0 < k < N - 1 else (v_f[k] if k == 0 else vb)
                acc = (v_f[k] - vb) / dt if 0 < k < N - 1 else np.zeros(m.nv)
                d.qpos[:] = qpos[k]
                d.qvel[:] = vel
                d.qacc[:] = acc
                mujoco.mj_inverse(m, d)
                feet, zmp, stance = info[k]
                tau = self._joint_ff(d.qfrc_inverse.copy(), feet, zmp, stance)
                FF[k] = np.degrees(tau / self.kp_n)
                LEAD[k] = np.degrees(self.kd_n / self.kp_n * vel[self.vadr_c])
        self.plan_DQ = DQ
        return Q, FF, LEAD

    def pre_stand(self, seconds=None):
        """앞뒤 무게중심 추정을 켰을 때: 동작 전에 서서(지금 발 자리, 이 걸음새 자세 + 중력 보상) 추정을 수렴시킨다(기록 안 함).
        실제 로봇도 서 있는 동안 추정이 돌고 있다."""
        if not self.cx.on:
            return
        sim, J = self.sim, self.sim.joints
        seconds = float(self.P.stage3.com_x_est.pre_s if seconds is None else seconds)
        feet = self.feet0                           # 걷기 계획과 같은 기준(무른 서보 벌에서 처진 실제 자리로 풀면 역운동학이 닿지 않는다)
        c0 = self.origin + self.c_off
        hz = self.P.stage3.policy_hz
        row = ff = None
        for k in range(int(round(seconds * hz))):
            b = self.cx.update(sim, self.kp_n, row, ff, 1.0 / hz) if row is not None else self.cx.b
            out, pelvis = self.ik_pose(c0 + np.array([b, 0.0]), feet)
            ik = dict(out)
            self.gravity_ff(out, pelvis, 0.0, 0.0, c0 + np.array([b, 0.0]), feet, ("l", "r"))
            ff = np.array([out.get(j, 0.0) - ik.get(j, 0.0) for j in J])
            self.feedback(out)
            row = np.array([out.get(j, 0.0) for j in J])
            sim.command(out)
            sim.step_policy(False)

    def run_traj(self, tr, arm_fn=None, roll_fn=None, yaw_fn=None, record=True, offset=None, blend_s=0.4):
        """trajectory()(정책 주기 dt) 결과를 따라 걷는다. 처음 blend_s 동안 직전 목표에서 이어 붙인다. 넘어지면 False."""
        self.cx.hold = bool(tr.get("turn_in_place", False))   # v0.9(SPEC v1.9): 제자리 회전 동안 앞뒤 추정 유지
        try:
            return self._run_traj(tr, arm_fn, roll_fn, yaw_fn, record, offset, blend_s)
        finally:
            self.cx.hold = False

    def _run_traj(self, tr, arm_fn, roll_fn, yaw_fn, record, offset, blend_s):
        sim = self.sim
        off = np.array(self.origin if offset is None else offset, float)
        Q, FF, LEAD = self.precompute(tr, off, arm_fn, roll_fn, yaw_fn)
        self.plan_Q, self.plan_FF, self.plan_LEAD = Q, FF, LEAD
        J = sim.joints
        start = np.degrees(sim.queue[-1][1] if sim.queue else sim.target)
        dtp = float(tr["t"][1] - tr["t"][0])
        nb = int(round(blend_s / dtp))
        filt = np.zeros(2)                          # 거른 몸통 피치·롤
        self.bias_log = []
        for k in range(len(tr["t"])):
            ph = tr["phase"][k]
            row = Q[k] + FF[k] + LEAD[k]
            if self.ki_x or self.ki_y:
                # 무게중심 쏠림 적분: 몸통이 옆(앞)으로 기운 만큼(천천히 거른 값) 계획 무게중심을 반대로 옮긴다.
                # 롤 −(머리가 +y로) = 무게중심이 왼쪽으로 쏠림 → 계획을 오른쪽(−y)으로. 피치 +(앞) → 계획을 뒤(−x)로
                if self.bias_src == "load" and self.last_cmd is not None and k:
                    # 발목 롤·피치 서보 하중 추정 = kp × (보낸 목표 − 엔코더) − 계획 앞먹임, 두 발 합(실제 로봇도 아는 값)
                    qe = sim.joint_angles()
                    sig = []
                    for jn, ax in (("ankle_pitch", 0), ("ankle_roll", 1)):
                        tot = 0.0
                        for sd in ("l", "r"):
                            i = J.index(f"{sd}_{jn}")
                            tot += self.kp_n[i] * (math.radians(self.last_cmd[J[i]]) - qe[i]) - self.kp_n[i] * math.radians(FF[k - 1][i])
                        sig.append(tot)
                    meas = np.array(sig) * self.load_gain
                else:
                    r_, p_, _ = sim.imu()
                    meas = np.array([p_, r_])
                filt += dtp / self.bias_tau * (meas - filt)
                self.bias[1] = float(np.clip(self.bias[1] + self.ki_y * filt[1] * dtp, -self.bias_max, self.bias_max))
                self.bias[0] = float(np.clip(self.bias[0] - self.ki_x * filt[0] * dtp, -self.bias_max, self.bias_max))
                psi = 0.5 * (tr["foot"]["l"][k][3] + tr["foot"]["r"][k][3])   # 계획 머리 방향 — 쏠림은 몸 좌표, 계획 미분은 세계 좌표
                c_, s_ = math.cos(psi), math.sin(psi)
                wx, wy = c_ * self.bias[0] - s_ * self.bias[1], s_ * self.bias[0] + c_ * self.bias[1]
                row = row + self.plan_DQ[0][k] * wx + self.plan_DQ[1][k] * wy
                self.bias_log.append(self.bias.copy())
            if self.cx.on and k:
                bx = self.cx.update(sim, self.kp_n, self.last_row, FF[k - 1], dtp)
                psi = 0.5 * (tr["foot"]["l"][k][3] + tr["foot"]["r"][k][3])   # 추정은 발(몸) 앞뒤 — 계획 머리 방향으로 돌려 넣는다(회전)
                row = row + (self.plan_DQ[0][k] * math.cos(psi) + self.plan_DQ[1][k] * math.sin(psi)) * bx
            if k < nb:
                a = _cos((k + 1) / nb)
                row = (1 - a) * start + a * row
            tg = dict(zip(J, row))
            stance = ("l", "r") if ph == "ds" else (ph[-1],)
            self.feedback(tg, stance)
            self.last_cmd = tg
            self.last_row = np.array([tg[j] for j in J])
            sim.command(tg)
            sim.step_policy(record)
            if sim.fallen():
                return False
        return True


def settle(sim: Sim, P, seconds=1.0, record=False, knee=None):
    st = stand_pose(P, knee)
    for _ in range(int(round(seconds * P.stage3.policy_hz))):
        sim.command(st)
        sim.step_policy(record)


def walk(P, variant="xl", vx=0.1, vy=0.0, wz=0.0, seconds=12.0, rand=None, arm_fn=None, step_s=None, knee=None):
    """보행: seconds 동안 걷는 걸음 수로 계획."""
    sim = Sim(variant, P, rand)
    w = Walker(sim, P, knee=knee)
    settle(sim, P, knee=w.knee)
    T = P.stage3.gait.step_s if step_s is None else step_s
    n = int(seconds / T)
    steps = gait.plan(P, n, vx=vx, vy=vy, wz_deg=wz, step_s=T)
    tr = gait.trajectory(P, steps, 1.0 / P.stage3.policy_hz, zc=w.zc, step_s=T)
    ok = w.run_traj(tr, arm_fn=arm_fn)
    return sim, ok, tr


# ---------------------------------------------------------------- 게이트 시나리오(정적에 가까운 것)
def _cos(a):
    a = min(1.0, max(0.0, a))
    return 0.5 - 0.5 * math.cos(math.pi * a)


def _blend(p0: dict, p1: dict, a: float) -> dict:
    keys = set(p0) | set(p1)
    return {k: (1 - a) * p0.get(k, 0.0) + a * p1.get(k, 0.0) for k in keys}


def stand(P, variant="xl", seconds=10.0, rand=None, sim_kw=None):
    """서기 자세(stance.stand_knee_deg) 버티기. 앞뒤 무게중심 추정(stage3.com_x_est)을 켜면 서기 자세를 계획 무게중심 x의
    이동만큼(역운동학 기울기로) 옮기고, IMU 발목 보정(걸음새 기본 이득)도 켠다 — 적분 추정은 흔들림을 잡는 감쇠 없이 돌리면
    발목이 무른 로봇에서 몸 앞뒤 흔들림과 맞물린다(실제 로봇도 균형 제어와 같이 돈다). com_x_est.stand_imu면 추정 없이 보정만
    켠다(켬/끔 비교의 '끔'). 둘 다 끄면 단계 3.2와 같다(게이트 판정)."""
    sim = Sim(variant, P, rand, **(sim_kw or {}))
    sim.set_pose(stand_pose(P))
    cx_on = ComX(P, sim).on
    fb = cx_on or bool(P.stage3.com_x_est.get("stand_imu", False))
    w = Walker(sim, P, knee=P.stance.stand_knee_deg) if fb else None   # Walker는 자세를 처음 값으로 놓으니 settle 전에
    settle(sim, P, 1.0)
    st = stand_pose(P)
    J = sim.joints
    cx = w.cx if cx_on else None
    if cx is not None:
        feet = w.feet0                              # 계획 자세(서기 자세를 놓은 그대로)에서의 역운동학 기울기
        c0 = w.origin + w.c_off                     # 모델 무게중심(제어기가 아는 값)
        o0, pel = w.ik_pose(c0, feet)
        o1, _ = w.ik_pose(c0 + np.array([0.001, 0.0]), feet)
        dqx = np.array([(o1.get(j, 0.0) - o0.get(j, 0.0)) / 0.001 for j in J])
        ff = _nominal_hold(P, variant, sim_kw, st, w.kp_n)              # 계획 하중 = 이름값 로봇이 같은 자세로 섰을 때(deg 환산)
    base = np.array([st.get(j, 0.0) for j in J])
    row = base.copy()                               # 실제로 보낸 명령(추정은 보정까지 더한 명령 − 엔코더로 하중을 본다)
    dt = 1.0 / P.stage3.policy_hz
    n_pre = int(round(float(P.stage3.com_x_est.pre_s) / dt)) if cx is not None else 0
    b = 0.0
    for k in range(n_pre + int(seconds * P.stage3.policy_hz)):
        if cx is not None and k:
            b = cx.update(sim, w.kp_n, row, ff, dt)
        out = dict(zip(J, base + dqx * b if cx is not None else base))
        if w is not None:
            w.feedback(out)
        row = np.array([out[j] for j in J])
        sim.command(out)
        sim.step_policy(k >= n_pre)                  # 추정이 수렴하는 동안은 기록하지 않는다
        if sim.fallen():
            return sim, False
    return sim, True


def _nominal_hold(P, variant, sim_kw, st, kp):
    """이름값 로봇(무작위화 없음)을 같은 서기 자세로 세웠을 때 관절 하중(kp × (목표 − 엔코더), deg 환산 = 목표 − 엔코더)."""
    kw = dict(sim_kw or {})
    nom = Sim(variant, P, None, **kw)
    nom.set_pose(st)
    settle(nom, P, 1.5)
    q = nom.joint_angles()
    return np.array([st.get(j, 0.0) - math.degrees(q[i]) for i, j in enumerate(nom.joints)])


def _feet_now(sim):
    m, d = sim.m, sim.d
    out = {}
    for s in ("l", "r"):
        a = d.xpos[m.body(f"{s}_ankle_link").id]
        out[s] = np.array([a[0], a[1], 0.0, 0.0])
    return out


def single_leg(P, variant="xl", stance="r", rand=None, lean_min=0.0, phases=None, sim_kw=None):
    """무게중심을 디딤 발 가운데 위로 옮기고(두 롤 같은 각, 범위를 넘으면 몸통을 디딤 쪽으로 기울임) 다른 발을 든 채 3초.
    lean_min: 몸통을 적어도 이만큼 디딤 쪽으로 기울인다(deg, 보고서의 자세 비교용 — 기본 0은 2.1 결정 1의 (가))."""
    sim = Sim(variant, P, rand, **(sim_kw or {}))
    w = Walker(sim, P, knee=P.stance.stand_knee_deg)
    settle(sim, P, 1.0, knee=w.knee)
    m, d = sim.m, sim.d
    feet = {}
    for s in ("l", "r"):
        a = d.xpos[m.body(f"{s}_ankle_link").id]
        feet[s] = np.array([a[0], a[1], 0.0, 0.0])
    sole = d.site_xpos[m.site(f"{stance}_foot__sole").id][:2].copy()
    mujoco.mj_comPos(m, d)
    c0 = d.subtree_com[1][:2].copy()
    if w.cx.on:
        # v0.18: 앞뒤 추정을 켰을 때는 제어기가 아는 기준에서 이어 간다 — 계획 발 자리(feet0)와 모델 무게중심(origin + c_off)에 추정 값을 더한 것이
        # pre_stand가 보내던 명령이다. 예전에는 가라앉은 뒤의 실제 발 자리·실제 무게중심(시뮬 값)으로 다시 잡아, 추정이 이미 옮겨 놓은 만큼
        # 명령이 한 번에 튀었다(무게중심 오차 4 mm면 10 mm 넘게). 평발 발판은 그 충격을 받아 냈지만 굴림 발판은 호 위로 구른다.
        drift = feet[stance][:2] - w.feet0[stance][:2]
        feet = {s: w.feet0[s].copy() for s in w.feet0}
        c0 = np.asarray(w.origin + w.c_off, float).copy()
        sole = sole - drift
    # 디딤 발에서 무게중심을 두는 앞뒤 자리 = 평평하게 디디는 구간의 가운데(평발 발판은 발판 가운데 = 발바닥 기준점 그대로, 굴림 발판은 발목 축 앞 4.5 mm)
    from cad.parts.leg import support_x
    sx0, sx1 = support_x(P)
    sole[0] += ((sx0 + sx1) / 2 - float(P.foot.offset_fwd)) / 1000.0
    swing = "l" if stance == "r" else "r"
    hz = P.stage3.policy_hz
    lift = P.stage3.gait.step_height / 1000
    rng_ok = lambda tg: all(math.radians(tg[j]) >= sim.lo[i] - 1e-9 and math.radians(tg[j]) <= sim.hi[i] + 1e-9
                            for i, j in enumerate(sim.joints) if j in tg)
    sgn = 1 if stance == "l" else -1                 # 몸통을 디딤 쪽으로(왼발이면 머리가 +y로 = 롤 −)

    z0 = w.z_pelvis

    def tg_at(com, ft, sup=("l", "r")):
        """골반을 조금씩 내리고(두 다리를 나란히 기울이면 골반이 원호로 내려간다) 필요하면 몸통을 디딤 쪽으로 기울여
        모든 관절(역운동학 각)이 범위 안인 가장 높은 자세 + 중력 보상. 범위는 앞먹임을 더하기 전 각으로 본다 — 더한 뒤로
        보면 처질 만큼 범위 밖으로 나간 자세를 받아들여 관절이 정지턱에 얹힌다."""
        for lean in np.arange(lean_min, max(lean_min, 12.0) + 0.01, 0.25):
            for drop in np.arange(0.0, 0.0201, 0.001):
                w.z_pelvis = z0 - drop
                try:
                    out, pelvis = w.ik_pose(com, ft, 0.0, -sgn * math.radians(lean))
                except ValueError:
                    continue
                if rng_ok(out):
                    w.z_pelvis = z0
                    ik = dict(out)
                    if w.ff:
                        w.gravity_ff(out, pelvis, 0.0, -sgn * math.radians(lean), com, ft, sup)
                    last["ff"] = np.array([out.get(j, 0.0) - ik.get(j, 0.0) for j in sim.joints])
                    return out, lean
        w.z_pelvis = z0
        raise ValueError("한 발 서기: 범위 안 자세 없음")
    last = {"ff": np.zeros(len(sim.joints)), "row": None}

    if phases is None:                 # 단계 3: 옮기기 2 → 기다림 1 → 들기 1 → 버티기 3 → 내리기 1 → 돌아오기 2 → 쉼 1
        phases = [(2.0, "shift"), (1.0, "wait"), (1.0, "lift"), (P.stage3.single_leg_hold_s, "hold"), (1.0, "lower"), (2.0, "back"),
                  (1.0, "rest")]
    lean_used = 0.0
    w.pre_stand()                                    # 앞뒤 무게중심 추정을 켰을 때만(서서 수렴, 기록 안 함)
    for dur, ph in phases:
        n = int(round(dur * hz))
        w.cx.hold = ph not in ("rest", "stand")          # v0.9(SPEC v1.9): 한 발 서기 동작(옮기기~돌아오기) 동안 앞뒤 추정 유지
        for k in range(n):
            a = _cos((k + 1) / n)
            ft = {s: feet[s].copy() for s in feet}
            if ph == "shift":
                com = (1 - a) * c0 + a * sole
            elif ph == "back":
                com = (1 - a) * sole + a * c0
            elif ph in ("rest", "stand"):
                com = c0
            else:
                com = sole                  # wait·lift·hold·lower
            if ph == "lift":
                ft[swing][2] = a * lift
            elif ph == "hold":
                ft[swing][2] = lift
            elif ph == "lower":
                ft[swing][2] = (1 - a) * lift
            sup = (stance,) if ph in ("lift", "hold", "lower") else ("l", "r")
            if w.cx.on:                                      # 앞뒤 무게중심 추정: 계획 무게중심 x를 옮긴다(단계 3.3). 첫 명령은 pre_stand가 남긴 값 그대로(v0.18 — 빼먹으면 한 주기 튄다)
                com = com + np.array([w.cx.update(sim, w.kp_n, last["row"], last["ff"], 1.0 / hz) if last["row"] is not None else w.cx.b, 0.0])
            tg, lean = tg_at(com, ft, sup)
            lean_used = max(lean_used, lean)
            w.feedback(tg, (stance,) if ph in ("lift", "hold", "lower") else ("l", "r"))
            last["row"] = np.array([tg.get(j, 0.0) for j in sim.joints])
            sim.command(tg)
            sim.step_policy(True)
            if sim.fallen():
                w.cx.hold = False
                return sim, False, lean_used
    w.cx.hold = False
    return sim, True, lean_used


def squat(P, variant="xl", rand=None, sim_kw=None):
    """정적 계산의 균형 자세(몸통이 앞으로 기울어 무게중심이 발 위)까지 내려가 버티고 올라온다."""
    from sim.scripts import static_torque as stq
    sq = P.stage3.squat
    M = stq.stage2_model(P)
    angles, beta, _, _ = stq.solve_pose(M, P, "squat")
    target = dict(stand_pose(P))
    target.update({k: v for k, v in angles.items()})
    sim = Sim(variant, P, rand, **(sim_kw or {}))
    sim.set_pose(stand_pose(P))
    settle(sim, P, 1.0)
    st = stand_pose(P)
    hz = P.stage3.policy_hz
    w = Walker(sim, P, knee=P.stance.stand_knee_deg)
    for dur, a0, a1 in ((sq.down_s, 0, 1), (sq.hold_s, 1, 1), (sq.down_s, 1, 0), (1.0, 0, 0)):
        n = int(round(dur * hz))
        for k in range(n):
            a = a0 + (a1 - a0) * _cos((k + 1) / n)
            tg = _blend(st, target, a)
            w.feedback(tg)
            sim.command(tg)
            sim.step_policy(True)
            if sim.fallen():
                return sim, False
    return sim, True


def arms(P, variant="xl", motion="wave", rand=None, seconds=10.0, sim_kw=None):
    """서기 자세에서 팔 동작: wave(오른팔 위로 들고 팔꿈치 흔들기), point(오른팔 앞으로), hug(두 팔 앞 + 팔꿈치 안쪽)."""
    a = P.stage3.arms
    sim = Sim(variant, P, rand, **(sim_kw or {}))
    sim.set_pose(stand_pose(P))
    settle(sim, P, 1.0)
    st = stand_pose(P)
    w = Walker(sim, P, knee=P.stance.stand_knee_deg)
    hz = P.stage3.policy_hz
    n = int(seconds * hz)
    for k in range(n):
        t = k / hz
        up = _cos(t / 1.5)
        tg = dict(st)
        if motion == "wave":
            tg["r_shoulder_roll"] = -a.wave.shoulder_roll * up
            tg["r_elbow"] = up * (a.wave.elbow + a.wave.swing_deg * math.sin(2 * math.pi * a.wave.hz * t))
        elif motion == "point":
            tg["r_shoulder_pitch"] = a.point.shoulder_pitch * up
        elif motion == "hug":
            tg["l_shoulder_pitch"] = tg["r_shoulder_pitch"] = a.hug.shoulder_pitch * up
            tg["l_elbow"] = -a.hug.elbow * up
            tg["r_elbow"] = a.hug.elbow * up
        w.feedback(tg)
        sim.command(tg)
        sim.step_policy(True)
        if sim.fallen():
            return sim, False
    return sim, True
