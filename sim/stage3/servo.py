"""단계 3 서보·시뮬 틀(SPEC 10장 액추에이터·주기).

서보(관절마다): τ = kp·(목표 − 현재) − kd·속도, |τ| ≤ 스톨 × max(0, 1 − |속도| ÷ 무부하 속도).
- kp = (P 게인 / 128) / PWM 전체 × 스톨 ÷ (한 펄스 rad): Dynamixel 위치 제어가 오차 펄스에 KpP를 곱해 PWM을 내고, PWM 전체가 스톨.
- kd = 스톨 ÷ 무부하 각속도: 모터 역기전력(속도-토크 직선의 기울기). PWM이 포화되지 않은 동안의 감쇠와 같다.
목표는 정책 주기(50 Hz)로 바뀌고 지연(latency) 뒤에 서보에 닿는다. 물리는 params stage3.dt.
"""
from __future__ import annotations

import math
from collections import deque

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load


def servo_params(P, kind: str, strength: float = 1.0, kp_scale: float = 1.0) -> dict:
    a = P.actuators
    s = a[kind]
    stall = s.stall * strength
    w0 = s.no_load_rpm * 2 * math.pi / 60
    kp = (a.p_gain / 128) / a.pwm_full * stall / math.radians(a.pulse_deg) * kp_scale
    return {"kind": kind, "stall": stall, "w0": w0, "kp": kp, "kd": stall / w0, "nominal_stall": s.stall}


class Sim:
    """MJCF 하나 + 서보 모델 + 지연 + 기록."""

    def __init__(self, variant="xl", P=None, rand=None):
        from sim.stage3.model import servo_kind
        self.P = P = P or load()
        self.variant = variant
        self.m = mujoco.MjModel.from_xml_path(str(ROOT / "sim" / "mjcf" / f"robot_stage3_{variant}.xml"))
        self.d = mujoco.MjData(self.m)
        r = rand or {}
        self.joints = [self.m.actuator(i).name for i in range(self.m.nu)]
        self.qadr = np.array([self.m.jnt_qposadr[self.m.joint(j).id] for j in self.joints])
        self.vadr = np.array([self.m.jnt_dofadr[self.m.joint(j).id] for j in self.joints])
        sp = [servo_params(P, servo_kind(P, j, variant), r.get("strength", {}).get(j, 1.0), r.get("kp", {}).get(j, 1.0))
              for j in self.joints]
        self.sp = sp
        self.kp = np.array([s["kp"] for s in sp])
        self.kd = np.array([s["kd"] for s in sp])
        self.stall = np.array([s["stall"] for s in sp])
        self.w0 = np.array([s["w0"] for s in sp])
        # 명령 범위(펌웨어가 자르는 범위) = params joint_ranges. MJCF 한계는 그 바깥 5°의 기구 정지턱
        self.lo = np.array([math.radians(P.joint_ranges[j][0]) for j in self.joints])
        self.hi = np.array([math.radians(P.joint_ranges[j][1]) for j in self.joints])
        self.jid = np.array([self.m.joint(j).id for j in self.joints])
        self.stop_steps = np.zeros(len(self.joints), dtype=int)    # 정지턱(한계 구속)에 힘이 걸린 물리 단계 수
        self.dt = self.m.opt.timestep
        self.policy_dt = 1.0 / P.stage3.policy_hz
        self.latency = r.get("latency_s", 0.0)
        self.imu_noise = math.radians(r.get("imu_noise_deg", 0.0))
        self.rng = np.random.default_rng(r.get("seed", 0))
        if "friction" in r:
            for g in range(self.m.ngeom):
                if self.m.geom_contype[g]:
                    self.m.geom_friction[g][0] = r["friction"]
        if "head_mass" in r:                      # 머리 질량 ±(더미 폰과 실제 폰 차이 포함)
            h = self.m.body("head").id
            self.m.body_mass[h] *= 1 + r["head_mass"]
            self.m.body_inertia[h] *= 1 + r["head_mass"]
        if "com_mm" in r:                         # 무게중심 치우침: 몸통 질량 중심을 옮긴다
            self.m.body_ipos[self.m.body("base_link").id] += np.asarray(r["com_mm"]) / 1000.0
        self.target = np.zeros(len(self.joints))
        self.prev_target = None
        self.interp_from = None
        self.queue = deque()
        self.log_tau, self.log_q, self.log_t = [], [], []
        self.log_pose = []                                  # 정책 주기마다 (시간, qpos 전체) — 그림용

    # ---------------------------------------------------------------- 자세
    def set_pose(self, angles_deg: dict, base_z=None):
        m, d = self.m, self.d
        d.qpos[:] = m.qpos0
        d.qvel[:] = 0
        for j, v in angles_deg.items():
            d.qpos[m.jnt_qposadr[m.joint(j).id]] = math.radians(v)
        mujoco.mj_kinematics(m, d)
        # 발바닥이 바닥(z = 0)에 오게
        z = min(d.site_xpos[m.site(f"{s}_foot__sole").id][2] for s in ("l", "r"))
        d.qpos[2] -= z - self.P.foot.sole_pad / 1000 * 0.0
        mujoco.mj_forward(m, d)
        self.target = np.array([math.radians(angles_deg.get(j, 0.0)) for j in self.joints])
        self.prev_target = None
        self.interp_from = None
        self.queue.clear()

    def imu(self):
        """몸통 roll·pitch(rad)과 각속도(몸통 좌표)."""
        q = self.d.sensor("imu_quat").data
        w = self.d.sensor("imu_gyro").data.copy()
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, q)
        R = R.reshape(3, 3)
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
        if self.imu_noise:
            roll += self.rng.normal(0, self.imu_noise)
            pitch += self.rng.normal(0, self.imu_noise)
            w = w + self.rng.normal(0, self.imu_noise, 3)
        return roll, pitch, w

    # ---------------------------------------------------------------- 진행
    def command(self, angles_deg: dict):
        """정책 출력(deg) — 범위로 자른 뒤 지연 큐에."""
        tgt = self.target.copy() if not self.queue else self.queue[-1][1].copy()
        for i, j in enumerate(self.joints):
            if j in angles_deg:
                tgt[i] = math.radians(angles_deg[j])
        tgt = np.clip(tgt, self.lo, self.hi)
        self.queue.append((self.d.time + self.latency, tgt))

    def step_policy(self, record=True):
        """정책 한 주기만큼 물리를 돌린다. 서보 목표는 직전 목표에서 새 목표까지 한 주기 동안 직선으로 옮긴다(보드가
        100 Hz 버스로 보간해 보내는 것 / 서보 프로파일에 해당)."""
        n = int(round(self.policy_dt / self.dt))
        m, d = self.m, self.d
        for i in range(n):
            while self.queue and self.queue[0][0] <= d.time + 1e-12:
                self.prev_target = self.target.copy() if self.interp_from is None else self.cur_target()
                self.target = self.queue.popleft()[1]
                self.interp_from = d.time
            q = d.qpos[self.qadr]
            v = d.qvel[self.vadr]
            goal = self.cur_target()
            lim = self.stall * np.maximum(0.0, 1 - np.abs(v) / self.w0)
            tau = np.clip(self.kp * (goal - q) - self.kd * v, -lim, lim)
            d.ctrl[:] = tau
            mujoco.mj_step(m, d)
            if d.nefc:
                lim = (d.efc_type[:d.nefc] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT) & (d.efc_force[:d.nefc] != 0)
                if lim.any():
                    for jid in d.efc_id[:d.nefc][lim]:
                        self.stop_steps[np.nonzero(self.jid == jid)[0]] += 1
            if record:
                self.log_tau.append(tau.copy())
                self.log_q.append(q.copy())
                self.log_t.append(d.time)
        if record:
            self.log_pose.append((d.time, d.qpos.copy()))

    def cur_target(self):
        if self.interp_from is None or self.prev_target is None:
            return self.target
        a = min(1.0, (self.d.time - self.interp_from) / self.policy_dt)
        return (1 - a) * self.prev_target + a * self.target

    def fallen(self) -> bool:
        """몸통이 40° 넘게 기울거나 몸통 높이가 크게 떨어지면 넘어진 것."""
        roll, pitch, _ = self.imu()
        return abs(roll) > math.radians(40) or abs(pitch) > math.radians(40) or self.d.qpos[2] < 0.08

    def torques(self):
        return np.array(self.log_t), np.array(self.log_tau), np.array(self.log_q)


def gate_stats(t, tau, window_s, joints, sp):
    """관절마다 순간 최대 |τ|와 10초 창 RMS 최대(시나리오가 창보다 짧으면 전체 RMS)."""
    out = {}
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.001
    w = max(1, int(round(window_s / dt)))
    for i, j in enumerate(joints):
        x = tau[:, i]
        peak = float(np.max(np.abs(x)))
        sq = np.concatenate([[0.0], np.cumsum(x * x)])
        if len(x) >= w:
            rms = float(np.sqrt(np.max(sq[w:] - sq[:-w]) / w))
        else:
            rms = float(np.sqrt(sq[-1] / len(x)))
        out[j] = {"peak": peak, "rms": rms, "kind": sp[i]["kind"], "stall": sp[i]["nominal_stall"]}
    return out
