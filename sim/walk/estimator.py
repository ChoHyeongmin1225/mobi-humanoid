"""포획점 입력 추정기(단계 4-1): 정책 입력 '포획점에서 두 발까지'(4칸)를 실물에서 얻을 수 있는 신호만으로 낸다.

시뮬(학습·평가)은 이 입력을 참값(무게중심 + 속도 ÷ ω에서 두 발까지)에 잡음을 얹어 주었다. 실물에는 몸의 속도를 재는 센서도, 발바닥 접촉 센서도 없다.
쓰는 신호: 서보가 알려 주는 관절 각(20개), IMU의 몸통 기울기(roll·pitch)·각속도·가속도계, 그리고 이름값 모델(기구학·질량 — 설계 모델 그대로).

방법(다리 기구학으로 몸의 속도를 잰다 — leg odometry):
1. 이름값 모델에 관절 각과 몸통 기울기를 넣어 무게중심과 두 발바닥의 자리를 몸이 보는 쪽 기준으로 구한다(자리는 기구학만으로 나온다).
2. 발마다 발바닥의 가장 낮은 점(굴림 발바닥은 발이 기울면 호 위의 점)을 접촉점으로 본다. 미끄러지지 않고 구르는 발의 접촉점은 멈춰 있으므로,
   그 점이 몸에 대해 움직이는 속도의 반대가 몸의 속도다. 관절 속도는 관절 각의 차분으로 얻는다(서보 속도 값은 쓰지 않는다).
3. 어느 발이 디딘 발인지는 두 가지로 가른다: 가장 낮은 점의 높이(낮은 쪽), 그리고 그 발로 구한 속도가 지금까지의 속도와 맞는가
   (휘두르는 발은 몸보다 훨씬 빨리 움직여 그 발로 구한 '몸의 속도'가 크게 어긋난다 — 발을 낮게 들고 걷는 걸음에서는 높이만으로는 새어 들어온다).
4. 속도는 IMU 칩이 있는 자리(OpenCR 기판 가운데 — 골반 원점에서 뒤 30 mm · 위 72 mm)의 것으로 들고 있는다. 가속도계가 잰 속도 변화로 미리 옮겨 놓고
   (밀리거나 발이 미끄러져도 바로 안다) 다리 기구학의 값 쪽으로 당긴다(tau). 가속도계 없이 다리 값만 고르면 속도가 빨리 바뀔 때(세게 밀린 뒤)
   늦어서, 정책이 발을 덜 내디뎌 넘어진다(무작위 1,000회의 넘어짐 1 → 10 — docs/reports/stage41.md).
5. 무게중심 속도 = IMU 자리의 속도 + 그 자리에 대한 무게중심의 속도(기구학). 포획점 = 무게중심 + 속도 ÷ ω에서 두 발바닥 자리를 뺀다.

값(sigma·tau)은 params/walk.yaml estimator에 있다. 펌웨어(firmware/)는 이 파일을 본보기로 같은 계산을 한다.
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

from sim import walk

GRAV = 9.81


def rot_rp(roll: float, pitch: float) -> np.ndarray:
    """몸이 보는 쪽 기준의 몸통 자세: Ry(pitch) · Rx(roll)."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return np.array([[cp, sp * sr, sp * cr], [0.0, cr, -sr], [-sp, cp * sr, cp * cr]])


def imu_pos(cfg: dict | None = None) -> np.ndarray:
    """IMU 칩의 자리(몸통 좌표 m) — params/walk.yaml estimator.imu_pos_mm."""
    C = dict(walk.cfg().get("estimator") or {})
    C.update(cfg or {})
    return np.asarray(C.get("imu_pos_mm", (0.0, 0.0, 0.0)), float) / 1000.0


class AccelSim:
    """시뮬에서 가속도계 흉내(추정기에 주는 dv_imu를 만든다): IMU 자리의 실제 속도 변화(한 주기)를 '가속도계가 잰 것'(몸통 좌표의 힘 ÷ 질량 × 시간)으로
    바꿨다가, 펌웨어가 아는 기울기(치우침이 든 roll·pitch)로 다시 세우고 중력을 뺀다. 기울기가 1° 틀리면 중력이 0.17 m/s²만큼 수평으로 샌다
    (실물에서는 기울기 필터가 가속도계의 평균 방향을 '아래'로 잡으므로 이보다 작다 — 여기서는 나쁜 쪽으로 둔다)."""

    def __init__(self, m, r_imu, dt: float):
        self.root = m.body("base_link").id
        self.r, self.dt = np.asarray(r_imu, float), float(dt)
        self.prev = None

    def reset(self):
        self.prev = None

    def step(self, d, roll: float, pitch: float):
        """d: 시뮬 상태. roll·pitch: 펌웨어가 아는 기울기(rad). → 몸이 보는 쪽 기준 수평 속도 변화 2칸(m/s). 첫 번째는 None."""
        Rb = d.xmat[self.root].reshape(3, 3)
        v = d.qvel[0:3] + np.cross(Rb @ d.qvel[3:6], Rb @ self.r)            # 자유 관절: 선속도는 세계 좌표, 각속도는 몸 좌표
        out = None
        if self.prev is not None:
            h = math.atan2(Rb[1, 0], Rb[0, 0])
            c, s = math.cos(h), math.sin(h)
            dw = v - self.prev
            dvh = np.array([c * dw[0] + s * dw[1], -s * dw[0] + c * dw[1], dw[2]])
            g = np.array([0.0, 0.0, -GRAV * self.dt])
            r0, p0 = math.atan2(Rb[2, 1], Rb[2, 2]), math.asin(max(-1.0, min(1.0, -Rb[2, 0])))
            f = rot_rp(r0, p0).T @ (dvh - g)
            out = (rot_rp(roll, pitch) @ f + g)[:2]
        self.prev = v.copy()
        return out


class CapEstimator:
    def __init__(self, foot: str, om: float, dt: float, joints: list, cfg: dict | None = None):
        """foot: 발 종류(판정 모델과 같은 이름 — 이름값 모델과 발바닥 옆모습을 고른다). om: 포획점의 ω(1/s). dt: 부르는 주기(s).
        joints: update에 주는 관절 각의 순서(관절 이름)."""
        from cad.parts.leg import sole_pieces
        from sim.walk import rl_model, w2
        C = dict(walk.cfg().get("estimator") or {})
        C.update(cfg or {})
        self.sigma = float(C.get("stance_sigma_mm", 1.5)) / 1000.0
        self.sigma_v = float(C.get("stance_sigma_v", 0.10))          # 속도가 맞는 정도의 폭(m/s). 0이면 높이만 본다
        self.tau = float(C.get("vel_tau_s", 0.04))
        self.r_imu = imu_pos(C)
        self.om, self.dt = float(om), float(dt)
        m = self.m = mujoco.MjModel.from_xml_path(str(w2.judge_xml(foot)))
        self.d = mujoco.MjData(m)
        P = walk.robot_params()
        kind, spacing = rl_model.split_variant(foot)
        self.root = m.body("base_link").id
        self.qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in joints])
        self.vadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in joints])
        self.body = {s: m.body(f"{s}_foot").id for s in ("l", "r")}
        self.site = {s: m.site(f"{s}_foot__sole").id for s in ("l", "r")}
        # 발바닥의 접촉 후보 점(발 좌표 m): 접촉 조각마다 네 귀퉁이 — 판정 모델의 접촉 상자와 같은 조각(cad.parts.leg.sole_pieces)
        own = rl_model.own_kind()
        if kind in ("rocker", "toe"):
            raise ValueError("이상 굴림 발(rocker·toe)은 발판 윤곽을 모르는 모양이라 추정기를 두지 않는다 — 설계 발판(plate)이나 rl.soles의 후보를 쓴다")
        R = None if kind in (own, "flat") else rl_model.sole_shape(kind)
        self.pts = {}
        for s, sgn in (("l", 1.0), ("r", -1.0)):
            z0 = float(m.site_pos[self.site[s]][2])                 # 평평한 접촉면의 높이(발 좌표)
            yc = float(m.site_pos[self.site[s]][1])
            dy = yc - sgn * float(P.foot.offset_out) / 1000.0        # 발판을 옮긴 판이면 그만큼
            pts = []
            if kind == "flat" and own == "flat":
                from sim.walk.record import sole_rect
                x0, x1, y0, y1, z = sole_rect(m, s)
                pts = [(x, y, z) for x in (x0, x1) for y in (y0, y1)]
            else:
                for pc in sole_pieces(P, R):
                    for (x, h) in (pc["a"], pc["b"]):
                        for y in pc["y"]:
                            pts.append((x / 1000.0, sgn * y / 1000.0 + dy, z0 + h / 1000.0))
            self.pts[s] = np.array(sorted(set(pts)))
        self.jac = np.zeros((3, m.nv))
        self.jacc = np.zeros((3, m.nv))
        self.jaci = np.zeros((3, m.nv))
        self.reset()

    def reset(self):
        self.q_prev = None
        self.v = np.zeros(2)                                         # 무게중심 속도(몸이 보는 쪽 기준)
        self.vi = np.zeros(2)                                        # IMU 자리의 속도
        self.last = {}

    def update(self, q, roll: float, pitch: float, gyro, dv_imu=None) -> np.ndarray:
        """q: 관절 각(rad, joints의 순서 — 서보가 읽은 값), roll·pitch: 몸통 기울기(rad), gyro: 몸통 각속도(rad/s, 몸통 좌표).
        dv_imu: 지난 주기 동안 가속도계가 잰 IMU 자리의 속도 변화(m/s, 몸이 보는 쪽 기준 수평 2칸 — 기울기로 돌려 중력을 뺀 것). 없으면 다리 값만 고른다.
        → 포획점에서 왼발·오른발까지(몸이 보는 쪽 기준 x·y, m) 4칸."""
        m, d = self.m, self.d
        q = np.asarray(q, float)
        first = self.q_prev is None
        qd = np.zeros_like(q) if first else (q - self.q_prev) / self.dt
        self.q_prev = q.copy()
        Rb = rot_rp(roll, pitch)                                     # Ry(pitch) · Rx(roll) — 몸이 보는 쪽이 x
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, Rb.reshape(-1))
        d.qpos[:3] = (0.0, 0.0, 0.3)
        d.qpos[3:7] = quat
        d.qpos[self.qadr] = q
        d.qvel[:] = 0.0
        d.qvel[3:6] = np.asarray(gyro, float)
        d.qvel[self.vadr] = qd
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        mujoco.mj_jac(m, d, self.jaci, None, d.xpos[self.root] + Rb @ self.r_imu, self.root)
        vi0 = (self.jaci @ d.qvel)[:2]                               # IMU 자리의 속도 가운데 몸이 도는 몫(몸통 원점이 멈춰 있다고 놓은 모델에서)
        vb, hs = {}, {}
        for s in ("l", "r"):
            b = self.body[s]
            pw = d.xpos[b] + self.pts[s] @ d.xmat[b].reshape(3, 3).T
            i = int(np.argmin(pw[:, 2]))
            hs[s] = float(pw[i, 2])
            mujoco.mj_jac(m, d, self.jac, None, pw[i], b)
            vb[s] = vi0 - (self.jac @ d.qvel)[:2]                   # 접촉점이 멈춰 있다면 IMU 자리의 속도
        mujoco.mj_jacSubtreeCom(m, d, self.jacc, self.root)
        rel = (self.jacc @ d.qvel)[:2] - vi0                         # IMU 자리에 대한 무게중심의 속도
        # 지난 속도를 지금 몸이 보는 쪽으로 돌리고(도는 중이면 기준이 돈다), 가속도계가 잰 변화만큼 미리 옮긴다
        dyaw = float((Rb @ np.asarray(gyro, float))[2]) * self.dt
        cy, sy = math.cos(dyaw), math.sin(dyaw)
        turn = np.array([[cy, sy], [-sy, cy]])
        pred = turn @ self.vi
        if dv_imu is not None:
            pred = pred + np.asarray(dv_imu, float)
        h0 = min(hs.values())
        w = {}
        for s in ("l", "r"):
            w[s] = math.exp(-min((hs[s] - h0) / max(self.sigma, 1e-6), 50.0))
            if self.sigma_v > 0 and not first:
                e = vb[s] - pred
                w[s] *= math.exp(-min(float(e @ e) / (2.0 * self.sigma_v ** 2), 50.0))
        tot = w["l"] + w["r"]
        if tot < 1e-6:                                               # 두 발 다 맞지 않는다(미끄러짐·튐) — 높이만으로
            w = {s: math.exp(-min((hs[s] - h0) / max(self.sigma, 1e-6), 50.0)) for s in ("l", "r")}
            tot = w["l"] + w["r"]
        wl = w["l"] / tot
        v_leg = wl * vb["l"] + (1.0 - wl) * vb["r"]
        a = self.dt / (self.tau + self.dt)
        self.vi = pred + a * (v_leg - pred)
        v_com = v_leg + rel
        self.v = self.vi + rel
        com = d.subtree_com[self.root][:2]
        xi = com + self.v / self.om
        self.last = {"w_left": wl, "v_com": v_com.copy(), "v": self.v.copy(), "com": com.copy(), "h": (hs["l"], hs["r"])}
        return np.concatenate([xi - d.site_xpos[self.site["l"]][:2], xi - d.site_xpos[self.site["r"]][:2]])
