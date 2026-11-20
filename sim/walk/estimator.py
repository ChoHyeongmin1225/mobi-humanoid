"""포획점 입력 추정기(단계 4-1): 정책 입력 '포획점에서 두 발까지'(4칸)를 실물에서 얻을 수 있는 신호만으로 낸다.

시뮬(학습·평가)은 이 입력을 참값(무게중심 + 속도 ÷ ω에서 두 발까지)에 잡음을 얹어 주었다. 실물에는 몸의 속도를 재는 센서도, 발바닥 접촉 센서도 없다.
쓰는 신호: 서보가 알려 주는 관절 각(20개), IMU의 몸통 기울기(roll·pitch)와 각속도, 그리고 이름값 모델(기구학·질량 — 설계 모델 그대로).

방법(다리 기구학으로 몸의 속도를 잰다 — leg odometry):
1. 이름값 모델에 관절 각과 몸통 기울기를 넣어 무게중심과 두 발바닥의 자리를 몸이 보는 쪽 기준으로 구한다(자리는 기구학만으로 나온다).
2. 발마다 발바닥의 가장 낮은 점(굴림 발바닥은 발이 기울면 호 위의 점)을 접촉점으로 본다. 미끄러지지 않고 구르는 발의 접촉점은 멈춰 있으므로,
   그 점이 몸에 대해 움직이는 속도의 반대가 몸의 속도다. 관절 속도는 관절 각의 차분으로 얻는다(서보 속도 값은 쓰지 않는다).
3. 어느 발이 디딘 발인지는 두 가지로 가른다: 가장 낮은 점의 높이(낮은 쪽), 그리고 그 발로 구한 속도가 지금까지의 속도와 맞는가
   (휘두르는 발은 몸보다 훨씬 빨리 움직여 그 발로 구한 '몸의 속도'가 크게 어긋난다 — 발을 낮게 들고 걷는 걸음에서는 높이만으로는 새어 들어온다).
4. 무게중심 속도를 짧게 고르고(tau), 포획점 = 무게중심 + 속도 ÷ ω에서 두 발바닥 자리를 뺀다.

값(sigma·tau)은 params/walk.yaml estimator에 있다. 펌웨어(firmware/)는 이 파일을 본보기로 같은 계산을 한다.
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

from sim import walk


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
        self.reset()

    def reset(self):
        self.q_prev = None
        self.v = np.zeros(2)
        self.last = {}

    def update(self, q, roll: float, pitch: float, gyro) -> np.ndarray:
        """q: 관절 각(rad, joints의 순서 — 서보가 읽은 값), roll·pitch: 몸통 기울기(rad), gyro: 몸통 각속도(rad/s, 몸통 좌표).
        → 포획점에서 왼발·오른발까지(몸이 보는 쪽 기준 x·y, m) 4칸."""
        m, d = self.m, self.d
        q = np.asarray(q, float)
        first = self.q_prev is None
        qd = np.zeros_like(q) if first else (q - self.q_prev) / self.dt
        self.q_prev = q.copy()
        cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
        Rb = np.array([[cp, sp * sr, sp * cr], [0.0, cr, -sr], [-sp, cp * sr, cp * cr]])     # Ry(pitch) · Rx(roll) — 몸이 보는 쪽이 x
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
        vb, hs = {}, {}
        for s in ("l", "r"):
            b = self.body[s]
            pw = d.xpos[b] + self.pts[s] @ d.xmat[b].reshape(3, 3).T
            i = int(np.argmin(pw[:, 2]))
            hs[s] = float(pw[i, 2])
            mujoco.mj_jac(m, d, self.jac, None, pw[i], b)
            vb[s] = -(self.jac @ d.qvel)[:2]                        # 접촉점이 멈춰 있다면 몸의 속도
        mujoco.mj_jacSubtreeCom(m, d, self.jacc, self.root)
        rel = (self.jacc @ d.qvel)[:2]                               # 몸에 대한 무게중심의 속도
        h0 = min(hs.values())
        w = {}
        for s in ("l", "r"):
            w[s] = math.exp(-min((hs[s] - h0) / max(self.sigma, 1e-6), 50.0))
            if self.sigma_v > 0 and not first:
                e = vb[s] + rel - self.v
                w[s] *= math.exp(-min(float(e @ e) / (2.0 * self.sigma_v ** 2), 50.0))
        tot = w["l"] + w["r"]
        if tot < 1e-6:                                               # 두 발 다 맞지 않는다(미끄러짐·튐) — 높이만으로
            w = {s: math.exp(-min((hs[s] - h0) / max(self.sigma, 1e-6), 50.0)) for s in ("l", "r")}
            tot = w["l"] + w["r"]
        wl = w["l"] / tot
        v_com = wl * vb["l"] + (1.0 - wl) * vb["r"] + rel
        a = self.dt / (self.tau + self.dt)
        self.v = self.v + a * (v_com - self.v)
        com = d.subtree_com[self.root][:2]
        xi = com + self.v / self.om
        self.last = {"w_left": wl, "v_com": v_com.copy(), "v": self.v.copy(), "com": com.copy(), "h": (hs["l"], hs["r"])}
        return np.concatenate([xi - d.site_xpos[self.site["l"]][:2], xi - d.site_xpos[self.site["r"]][:2]])
