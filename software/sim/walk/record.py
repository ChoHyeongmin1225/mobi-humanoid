"""MuJoCo 기록기(보행 연구 W0): sim.stage3.servo.Sim의 on_step에 걸어 지표 계산(sim.walk.metrics)에 필요한 값을 모은다.

mj_step 뒤에 불리므로 d의 위치에서 나온 값(xpos·subtree_com·접촉·ctrl)은 단계 처음 상태(t_k)의 것이고 qpos·qvel은 단계 끝(t_k+1)
이다. 기록기는 지난번에 본 qpos·qvel(= t_k)을 들고 있다가 이번 값과 짝지어 한 시각의 기록으로 만든다.
폰 하중(SPEC 5장 3배 규칙)은 sim.stage3.head36.PhoneProbe를 같이 돌려 얻는다(phone=True).
"""
from __future__ import annotations

import mujoco
import numpy as np

from sim.stage3.model import sole_ids
from sim.walk.metrics import SIDES, GaitLog

PHONE_GEOM = "phone__0"
PHONE_AVG_S = 0.005                # 폰 하중의 짧은 평균 창(s)


def foot_geoms(m, side: str) -> list:
    """발 몸에 붙은 바닥 접촉 형상 번호. 설계 모델은 발바닥 상자('{side}_foot__sole'·'__sole_heel'), 학습용 모델은 바닥과 닿는 발 조각(공·상자)들."""
    ids = sole_ids(m, side)
    if ids:
        return ids
    b = m.body(f"{side}_foot").id
    return [g for g in range(m.ngeom) if m.geom_bodyid[g] == b and (m.geom_conaffinity[g] & 1)]


def sole_rect(m, side: str) -> tuple:
    """발 좌표(발목 점)의 발바닥 직사각형 (x0, x1, y0, y1, z) — 바닥에 닿는 형상들의 바깥 범위와 아랫면(기울어 붙은 상자는 꼭짓점으로, 공은 반지름으로)."""
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    R = np.zeros(9)
    for g in foot_geoms(m, side):
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE:
            r = m.geom_size[g][0]
            lo, hi = np.minimum(lo, m.geom_pos[g] - r), np.maximum(hi, m.geom_pos[g] + r)
            continue
        mujoco.mju_quat2Mat(R, m.geom_quat[g])
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    p = m.geom_pos[g] + R.reshape(3, 3) @ (m.geom_size[g] * np.array([sx, sy, sz]))
                    lo, hi = np.minimum(lo, p), np.maximum(hi, p)
    return float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1]), float(lo[2])


class Recorder:
    def __init__(self, sim, every: int = 2, phone: bool = False, chain=None):
        """every: 물리 몇 단계마다 한 번 적을지. chain: 같이 부를 on_step(있으면 먼저 부른다)."""
        m = sim.m
        self.sim, self.every, self.chain = sim, int(every), chain
        self.k = 0
        self.root = m.body("base_link").id
        self.foot = {s: m.body(f"{s}_foot").id for s in SIDES}
        self.soles = {s: set(foot_geoms(m, s)) for s in SIDES}
        self.floor = m.geom("floor").id
        self.phone = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, PHONE_GEOM)
        self.jac = np.zeros((3, m.nv))
        self.f6 = np.zeros(6)
        self.v6 = np.zeros(6)
        self.prev_q, self.prev_v = sim.d.qpos.copy(), sim.d.qvel.copy()
        self.rows = {k: [] for k in ("t", "com", "com_vel", "q", "qd", "tau", "p_elec", "head_w", "head_v")}
        for s in SIDES:
            for k in ("pos", "R", "grf", "cop"):
                self.rows[f"{k}_{s}"] = []
        self.probe = None
        if phone:
            from sim.stage3.head36 import PhoneProbe
            self.probe = PhoneProbe(sim, sim.P)
        self.phone_load = []                                # 물리 단계마다 (당김, 기울임) N — 짧은 평균을 내는 데 쓴다
        self.on = True

    def __call__(self, sim):
        if self.chain is not None:
            self.chain(sim)
        if self.probe is not None and self.on:
            self.probe(sim)
            self.phone_load.append(self.probe.last)
        m, d = sim.m, sim.d
        q0, v0 = self.prev_q, self.prev_v
        self.prev_q, self.prev_v = d.qpos.copy(), d.qvel.copy()
        self.k += 1
        if not self.on or self.k % self.every:
            return
        r = self.rows
        r["t"].append(d.time - m.opt.timestep)
        r["com"].append(d.subtree_com[self.root].copy())
        mujoco.mj_jacSubtreeCom(m, d, self.jac, self.root)
        r["com_vel"].append(self.jac @ v0)
        qj, vj = q0[sim.qadr], v0[sim.vadr]
        tau = d.ctrl[:len(sim.joints)].copy()
        r["q"].append(qj)
        r["qd"].append(vj)
        r["tau"].append(tau)
        im = np.abs(tau) / sim.kt
        r["p_elec"].append(float(np.sum(np.maximum(0.0, im * im * sim.R + tau * vj) + sim.idle * sim.volts)))
        acc = {s: [np.zeros(3), np.zeros(3), 0.0] for s in SIDES}                 # 힘 합, 수직력 × 위치 합, 수직력 합
        for i in range(d.ncon):
            c = d.contact[i]
            if c.geom1 == self.floor:
                g, sg = c.geom2, 1.0
            elif c.geom2 == self.floor:
                g, sg = c.geom1, -1.0
            else:
                continue
            for s in SIDES:
                if g in self.soles[s]:
                    mujoco.mj_contactForce(m, d, i, self.f6)
                    f = sg * (c.frame.reshape(3, 3).T @ self.f6[:3])                  # 바닥이 발에 주는 힘(세계)
                    a = acc[s]
                    a[0] += f
                    a[1] += f[2] * c.pos
                    a[2] += f[2]
        for s in SIDES:
            b = self.foot[s]
            r[f"pos_{s}"].append(d.xpos[b].copy())
            r[f"R_{s}"].append(d.xmat[b].reshape(3, 3).copy())
            f, mp, fz = acc[s]
            r[f"grf_{s}"].append(f)
            r[f"cop_{s}"].append(mp[:2] / fz if fz > 1e-9 else np.array([np.nan, np.nan]))
        if self.phone >= 0:
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_GEOM, self.phone, self.v6, 0)
            r["head_w"].append(self.v6[:3].copy())
            r["head_v"].append(self.v6[3:].copy())

    def log(self, leg_m: float) -> GaitLog:
        sim, r = self.sim, self.rows
        A = lambda k: np.array(r[k])
        lg = GaitLog(
            t=A("t"), com=A("com"), com_vel=A("com_vel"),
            foot_pos={s: A(f"pos_{s}") for s in SIDES}, foot_R={s: A(f"R_{s}") for s in SIDES},
            grf={s: A(f"grf_{s}") for s in SIDES}, cop={s: A(f"cop_{s}") for s in SIDES},
            mass=float(sim.m.body_subtreemass[self.root]), leg=float(leg_m),
            sole={s: sole_rect(sim.m, s) for s in SIDES}, joints=tuple(sim.joints),
            q=A("q"), qd=A("qd"), tau=A("tau"), w0=sim.w0.copy(), stall=sim.stall.copy(), tau_cap=sim.cur_lim.copy(),
            p_elec=A("p_elec"), head_w=A("head_w") if r["head_w"] else None, head_v=A("head_v") if r["head_v"] else None,
            meta={"volts": sim.volts, "variant": sim.variant, "kinds": dict(sim.kinds), "idle_w": float(np.sum(sim.idle) * sim.volts)})
        if self.probe is not None:
            lg.meta["phone"] = self.probe.summary()
            # 순간 최대(위 worst_n — SPEC 5장 3배 규칙이 보는 값)와 따로, 5 ms 평균의 최대: 한두 단계짜리 뾰족한 값(백래시가 맞물리는 충격 등)이
            # 얼마나 오래 가는지 본다 — 자석이 떨어지려면 힘이 틈을 벌릴 만큼 이어져야 한다(0.3 kg 폰에 5 N이 5 ms면 0.2 mm)
            if len(self.phone_load) > 1:
                x = np.asarray(self.phone_load)
                n = max(1, int(round(PHONE_AVG_S / sim.m.opt.timestep)))
                k = np.ones(n) / n
                lg.meta["phone"]["avg_n"] = round(float(max(np.convolve(x[:, 0], k, mode="valid").max(), np.convolve(x[:, 1], k, mode="valid").max())), 3)
                lg.meta["phone"]["avg_s"] = PHONE_AVG_S
        law = getattr(sim, "law", None)                    # W1 서보 법칙(sim.walk.servo.WalkSim)이면 그 한계 모양으로 쓰임을 잰다
        if law is not None:
            lg.env = {k: getattr(law, k).copy() for k in ("cap", "w_cap", "w_max", "tau_wmax", "brake")}
            lg.meta["servo_set"] = sim.servo_set
        return lg
