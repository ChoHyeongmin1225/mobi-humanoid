"""v2 다리 관절이 받는 힘 · 모멘트 — CPU 시뮬(`sim.v2.cpu_walk.Plant` + 보드에 올릴 정책)에서 잰다. 출력물 강도 검사(`cad.v2.strength`)의 하중이다.

    python -m sim.v2.loads                 # 모든 경우(약 1분, CPU만) → out/v2/strength/loads/<실행>.npz + loads.json(관절 표)
    python -m sim.v2.loads stand walk020   # 몇 경우만

경우(CASES): 서기 · 0.2 · 0.35 m/s 걷기 · 걷다가 0.5 m/s 밀림(앞 · 뒤 · 옆 둘) · 토크를 끈 채 넘어짐(앞 · 뒤 · 옆 — 접촉의 단단함 셋).
걷기 · 밀림은 펌웨어처럼 몸통이 config.yaml의 fall.tilt_deg(50°)를 넘은 채 hold_s(0.06초) 이어지면 모든 서보의 힘을 빼고(넘어짐 반사 — 그 뒤로 정책은 쉰다),
70°에서 멈춘다(땅에 부딪히는 것은 넘어짐 경우가 본다).
서보가 낼 수 있는 가장 큰 토크(스톨)는 시뮬이 아니라 `cad.v2.strength`가 손으로 만든 하중으로 본다.

기록하는 것(다리 하나마다, 오른쪽은 왼쪽 틀로 거울에 비춰 왼쪽과 같은 자리에 둔다):
- `w_in[링크]`: 그 링크의 관절에서 부모가 링크에 주는 힘(N) · 모멘트(N·m) — 관절 점에서, 링크 좌표로(영점 자세에서 로봇 좌표와 같은 방향).
- `w_out[링크]`: 바깥쪽 링크(자식)가 이 링크에 주는 힘 · 모멘트 — 자식 관절 점에서, 이 링크 좌표로(= −자식의 w_in). 발은 0.
- `contacts`: 다리 링크에 닿은 접촉 하나하나(기록 번호, 다리, 링크, 링크 좌표의 자리 m, 링크가 받는 힘 N).
- `rel`: 링크 좌표 → 발 좌표 회전(휨을 발끝 각으로 모을 때), `q`: 다리 관절 각.
값은 MuJoCo의 `cfrc_int`(mj_rnePostConstraint — 부모가 자식 몸 전체에 주는 공간 힘: 무게 · 관성 · 접촉이 다 들어 있다)에서 온다.

한계: 시뮬의 링크는 굳은 몸이다(출력물의 휨이 하중을 바꾸지 않는다). 접촉은 MuJoCo의 무른 구속이라 부딪힘의 순간 최대는 접촉 모델에 따라 달라진다 —
넘어짐은 접촉의 시간 상수를 2 · 5 · 20 ms로 바꿔 그 폭을 보인다(학습한 정책의 조건은 20 ms). 걷기 · 밀림도 5 ms 접촉(1 ms 걸음)으로 한 번씩 돌려 본다(꼬리 stiff — 5 ms 이동 평균으로 본다).
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

from sim.v2.cpu_walk import Plant
from sim.v2.policy_net import Policy

ROOT = Path(__file__).resolve().parents[3]
POLICY = ROOT / "software" / "sim" / "v2" / "policy"
OUT = ROOT / "out" / "v2" / "strength" / "loads"
SUMMARY = OUT.parent / "loads.json"
LINKS = ("hip_yaw_link", "hip_roll_link", "thigh", "shin", "ankle_link", "foot")       # 다리 링크(몸 이름의 l_ · r_ 뒤)
JOINTS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")      # LINKS[i]의 관절
AXES = {"hip_yaw": 2, "hip_roll": 0, "hip_pitch": 1, "knee": 1, "ankle_pitch": 1, "ankle_roll": 0}
MIRROR = np.array([1.0, -1.0, 1.0])            # 오른쪽 → 왼쪽: 자리 · 힘은 y를 뒤집고
MIRROR_M = np.array([-1.0, 1.0, -1.0])         # 모멘트(축 벡터)는 x · z를 뒤집는다
FALL_DEG = 70.0                                 # 넘어짐 판정(cpu_walk.walk과 같다)

# 경우: kind = policy(정책이 걷는다) · fall(토크를 끄고 민다). runs = (꼬리, 덮어쓰는 값) — 경우마다 실행 여럿의 최댓값을 쓴다
BASE = {}                                       # 학습 범위의 가운데(지연 · 부하 비례 마찰), 접촉 20 ms(학습한 조건)
HARD = {"lag": 7, "load": 1.2}                  # 학습 범위의 나쁜 끝(지연 35 ms · 마찰 1.2배)
STIFF = {"tc": 0.005, "substeps": 5}            # 단단한 접촉(시간 상수 5 ms, 1 ms 걸음) — 딱딱한 바닥에 가깝다
CASES = {
    "stand": {"label": "서기", "kind": "policy", "command": (0.0, 0.0, 0.0), "seconds": 8.0, "settle": 2.0, "runs": [("base", BASE)]},
    "walk020": {"label": "걷기 0.2 m/s", "kind": "policy", "command": (0.2, 0.0, 0.0), "seconds": 12.0, "settle": 2.0,
                "runs": [("base", BASE), ("hard", HARD), ("stiff", STIFF)]},
    "walk035": {"label": "걷기 0.35 m/s", "kind": "policy", "command": (0.35, 0.0, 0.0), "seconds": 12.0, "settle": 2.0,
                "runs": [("base", BASE), ("hard", HARD), ("stiff", STIFF)]},
    "push050": {"label": "걷다가 0.5 m/s 밀림", "kind": "policy", "command": (0.2, 0.0, 0.0), "seconds": 9.0, "settle": 2.0,
                "runs": [(f"{n}_{c}_t{round(t * 100)}", {**o, "push": v, "push_t": t})
                         for n, v in (("left", (0.0, 0.5)), ("right", (0.0, -0.5)), ("fwd", (0.5, 0.0)), ("back", (-0.5, 0.0)))
                         for c, o in (("base", BASE), ("stiff", STIFF)) for t in (5.0, 5.24)]},       # 미는 때 둘(걸음 주기의 다른 자리)
    "fall": {"label": "토크 끔 넘어짐", "kind": "fall", "seconds": 1.6, "settle": 1.0,
             "runs": [(f"{n}_tc{round(tc * 1000)}", {"dir": v, "tc": tc}) for n, v in (("fwd", (1.0, 0.0)), ("back", (-1.0, 0.0)), ("side", (0.0, 1.0)))
                      for tc in (0.002, 0.005, 0.02)]},
}
SMOOTH_S = 0.005         # 단단한 접촉(1 ms 걸음)의 걷기 · 밀림은 5 ms 이동 평균으로 본다 — 학습한 시뮬의 걸음과 같은 시간 해상도(1 ms짜리 봉우리에는 접촉 모델의 울림이 섞여 있다).
                         # 넘어짐은 평균하지 않는다(부딪힘이 하중이다 — 접촉의 단단함을 바꿔 폭을 본다)
FALL_PUSH = 0.4          # 넘어짐: 토크를 끄는 순간 몸에 주는 속도(m/s) — 그 방향으로 넘어지게
FALL_SUBSTEPS = 10       # 넘어짐은 0.5 ms 걸음으로 푼다(2 ms 접촉이 안정하게 풀리고, 부딪힘의 봉우리를 놓치지 않게)


class Recorder:
    """매 물리 걸음 뒤에 다리 하중을 적는다."""

    def __init__(self, m: mujoco.MjModel):
        self.m = m
        name = lambda b: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
        self.ids = np.array([[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{s}_{l}") for l in LINKS] for s in "lr"])
        assert self.ids.min() > 0, "다리 링크 이름이 모델과 다르다"
        self.where = {int(b): (i, k) for i in range(2) for k, b in enumerate(self.ids[i])}
        self.floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        jid = [[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{s}_{j}") for j in JOINTS] for s in "lr"]
        self.qadr = np.array([[m.jnt_qposadr[j] for j in row] for row in jid])
        self.jslot = {int(j): (i, k) for i, row in enumerate(jid) for k, j in enumerate(row)}
        self.x0 = self.zero_pose()
        self.t, self.w_in, self.w_out, self.rel, self.q, self.grf, self.cts, self.lim = [], [], [], [], [], [], [], []
        self._f = np.zeros(6)
        self.names = [name(int(b)) for b in self.ids[0]]

    def zero_pose(self) -> np.ndarray:
        """왼쪽 다리 링크의 원점(= 관절 점)의 영점 자세 자리(mm, 몸통 좌표 — CAD 좌표와 같다)."""
        m, out = self.m, []
        for b in self.ids[0]:
            p, b = np.zeros(3), int(b)
            while m.body_parentid[b] != 0:                       # 몸통(자유 관절의 몸)까지 올라가며 더한다 — 다리 몸은 모두 돌지 않은 방향이다
                p += m.body_pos[b]
                b = int(m.body_parentid[b])
            out.append(p * 1000.0)
        return np.array(out)

    def wrench(self, d, b: int) -> np.ndarray:
        """부모가 몸 b(와 그 아래 전체)에 주는 힘 · 모멘트 — 몸 b의 원점(관절 점)에서, 몸 b 좌표로. [Fx Fy Fz Mx My Mz]."""
        m = self.m
        c = d.cfrc_int[b]                                        # [모멘트, 힘], 기준점 = 뿌리 몸의 subtree_com
        ref = d.subtree_com[m.body_rootid[b]]
        F = c[3:].copy()
        M = c[:3] + np.cross(ref - d.xpos[b], F)                 # 기준점을 관절 점으로 옮김
        R = d.xmat[b].reshape(3, 3)
        return np.r_[R.T @ F, R.T @ M]

    def record(self, t: float, d) -> None:
        m = self.m
        mujoco.mj_rnePostConstraint(m, d)
        w_in = np.zeros((2, 6, 6))
        w_out = np.zeros((2, 6, 6))
        rel = np.zeros((2, 6, 3, 3))
        for i in range(2):
            Rf = d.xmat[self.ids[i, 5]].reshape(3, 3)
            for k in range(6):
                b = int(self.ids[i, k])
                w_in[i, k] = self.wrench(d, b)
                rel[i, k] = Rf.T @ d.xmat[b].reshape(3, 3)
            for k in range(5):                                   # 자식이 이 링크에 주는 것 = −(이 링크가 자식에 주는 것), 이 링크 좌표로
                c = int(self.ids[i, k + 1])
                R = d.xmat[int(self.ids[i, k])].reshape(3, 3).T @ d.xmat[c].reshape(3, 3)
                w_out[i, k] = -np.r_[R @ w_in[i, k + 1, :3], R @ w_in[i, k + 1, 3:]]
        grf = np.zeros(3)
        n = len(self.t)
        for j in range(d.ncon):
            con = d.contact[j]
            b1, b2 = int(m.geom_bodyid[con.geom1]), int(m.geom_bodyid[con.geom2])
            if b1 not in self.where and b2 not in self.where:
                continue
            mujoco.mj_contactForce(m, d, j, self._f)
            fw = con.frame.reshape(3, 3).T @ self._f[:3]          # geom1이 geom2에 주는 힘(세계 좌표)
            for b, sgn in ((b2, 1.0), (b1, -1.0)):
                if b not in self.where:
                    continue
                i, k = self.where[b]
                R = d.xmat[b].reshape(3, 3)
                p = R.T @ (con.pos - d.xpos[b])
                f = R.T @ (sgn * fw)
                if con.geom1 == self.floor or con.geom2 == self.floor:
                    grf += sgn * fw
                if i == 1:                                       # 오른쪽 → 왼쪽 틀
                    p, f = p * MIRROR, f * MIRROR
                self.cts.append((n, i, k, *p, *f))
        for i in (1,):
            w_in[i, :, :3] *= MIRROR
            w_in[i, :, 3:] *= MIRROR_M
            w_out[i, :, :3] *= MIRROR
            w_out[i, :, 3:] *= MIRROR_M
            rel[i] = MIRROR[:, None] * rel[i] * MIRROR[None, :]
        lim = np.zeros((2, 6))                                   # 관절 범위 끝의 구속 토크(N·m, 관절 축) — 범위 끝에서는 부품끼리 닿아 받는다(혼이 아니다)
        for e in np.flatnonzero(d.efc_type == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT):
            j = int(d.efc_id[e])
            if j in self.jslot:
                i, k = self.jslot[j]
                upper = d.qpos[m.jnt_qposadr[j]] > m.jnt_range[j].mean()          # 위 끝이면 구속이 음의 방향으로 민다
                lim[i, k] += -float(d.efc_force[e]) if upper else float(d.efc_force[e])
        lim[1] *= np.array([-1.0 if AXES[j] != 1 else 1.0 for j in JOINTS])
        self.lim.append(lim)
        self.t.append(t)
        self.w_in.append(w_in)
        self.w_out.append(w_out)
        self.rel.append(rel)
        q = d.qpos[self.qadr].copy()
        q[1] *= np.array([-1.0 if AXES[j] != 1 else 1.0 for j in JOINTS])          # 오른쪽 x · z축 관절은 거울에서 부호가 바뀐다
        self.q.append(q)
        self.grf.append(grf)

    def arrays(self) -> dict:
        c = np.array(self.cts, float) if self.cts else np.zeros((0, 9))
        return {"t": np.array(self.t), "w_in": np.array(self.w_in), "w_out": np.array(self.w_out), "rel": np.array(self.rel), "q": np.array(self.q),
                "grf": np.array(self.grf), "contacts": c, "x0": self.x0, "lim": np.array(self.lim)}


class RecPlant(Plant):
    """`Plant`와 같은 물리 — 잘게 나눈 물리 걸음마다 기록하려고 step만 다시 쓴다(계산은 Plant.step과 같다: 서보 토크 · 마찰은 5 ms마다)."""

    def __init__(self, spec, tc: float | None = None, substeps: int = 1, lag: int | None = None, load: float | None = None):
        super().__init__(spec, lag=lag, load=load, substeps=substeps)
        if tc is not None:                                       # 접촉의 단단함(시간 상수 s, 임계 감쇠) — 모든 모양에
            self.m.geom_solref[:, 0] = tc
            self.m.geom_solref[:, 1] = 1.0
        self.rec = Recorder(self.m)
        self.recording = False
        self.torque_off = False

    def step(self) -> None:
        m, d = self.m, self.d
        q, qd = d.qpos[self.qadr], d.qvel[self.dof]
        if self.F:
            F = self.F
            e = np.exp(-(np.abs(qd) / F["w_stribeck"]) ** F["alpha"])
            still = (F["base"] + F["stribeck"] * e) / (F["base"] + F["stribeck"])
            m.dof_frictionloss[self.dof] = self.base_fl * still + self.load * (F["load"] + F["load_stribeck"] * e) * np.abs(self.tau)
        self.line.append(self.target.copy())
        tau = self.kp * (self.line[0] - q) - self.kd * qd
        edge = self.w0 * (1.0 + self.limit / self.stall)
        w = np.clip(qd, -edge, edge)
        tau = np.clip(tau, np.maximum(self.stall * (-1.0 - w / self.w0), -self.limit), np.minimum(self.stall * (1.0 - w / self.w0), self.limit))
        if self.torque_off:
            tau = np.zeros_like(tau)
        self.tau = tau
        d.qfrc_applied[self.dof] = tau
        for _ in range(self.substeps):
            mujoco.mj_step(m, d)
            if self.recording:
                self.rec.record(float(d.time), d)


def run(case: str, tail: str, over: dict) -> dict:
    """경우 하나의 실행 하나 → npz(OUT/<경우>_<꼬리>.npz)와 짧은 요약."""
    C = CASES[case]
    pol = Policy(POLICY)
    S = pol.spec
    fall = C["kind"] == "fall"
    plant = RecPlant(S, tc=over.get("tc"), substeps=FALL_SUBSTEPS if fall else int(over.get("substeps", 1)), lag=over.get("lag"), load=over.get("load"))
    hz, dec = S["policy_hz"], S["plant"]["decimation"]
    ges = S.get("gesture_joints", [])
    g_cur = pol.default[[S["joints"].index(j) for j in ges]].astype(float)
    command = (0.0, 0.0, 0.0) if fall else C["command"]
    n = int(round((C["settle"] + (C["seconds"] if fall else C["seconds"] - C["settle"])) * hz))
    k_on = int(round(C["settle"] * hz))
    push = over.get("push")
    k_push = int(round(over.get("push_t", 0.0) * hz)) if push else -1
    up_min = math.cos(math.radians(FALL_DEG))
    fell, t_fell = False, None
    rf = reflex()                                                # 펌웨어의 넘어짐 반사(config.yaml fall): 이만큼 기운 채 이어지면 모든 서보의 힘을 뺀다
    up_rf, n_rf, k_rf, t_off = math.cos(math.radians(rf["tilt_deg"])), 0, max(1, math.ceil(rf["hold_s"] * hz - 1e-9)), None
    for k in range(n):
        if k == k_on:
            plant.recording = True
            if fall:                                             # 토크를 끄고 민다
                plant.torque_off = True
                plant.push(FALL_PUSH * np.asarray(over["dir"], float))
        if not plant.torque_off:
            s = plant.read()
            t = pol.step(s["gyro"], s["gravity"], s["q"], s["qd"], command, g_cur if ges else None)
            plant.write(S["action_joints"], t)
            if ges:
                plant.write(ges, g_cur)
        if k == k_push:
            plant.push(push)
        for _ in range(dec):
            plant.step()
        up = plant.base()[2]
        if not fall and not plant.torque_off:                    # 걷기 · 밀림: 펌웨어처럼 주기마다 기울기를 보고 hold_s 이어지면 힘을 뺀다(그 뒤로 정책은 쉰다)
            n_rf = n_rf + 1 if up < up_rf else 0
            if n_rf >= k_rf:
                plant.torque_off, t_off = True, float(plant.d.time)
        if up < up_min and not fell:
            fell, t_fell = True, float(plant.d.time)
            if not fall:                                         # 걷기 · 밀림은 넘어지면 거기서 멈춘다(부딪힘은 넘어짐 경우가 본다)
                break
    A = plant.rec.arrays()
    OUT.mkdir(parents=True, exist_ok=True)
    meta = {"case": case, "tail": tail, "over": {k: (list(v) if isinstance(v, tuple) else v) for k, v in over.items()}, "fell": fell, "t_fell": t_fell, "t_torque_off": t_off,
            "dt": float(plant.m.opt.timestep), "mass_kg": float(plant.m.body_mass.sum()), "links": list(LINKS), "joints": list(JOINTS),
            "mujoco": mujoco.__version__, "policy": S.get("run")}
    np.savez_compressed(OUT / f"{case}_{tail}.npz", meta=json.dumps(meta, ensure_ascii=False), **A)
    return meta


def reflex() -> dict:
    """펌웨어의 넘어짐 반사(software/firmware/v2/config.yaml의 fall: tilt_deg · hold_s)."""
    from sim.v2.fw.harness import config
    return config()["fall"]


def is_stiff(case: str, tail: str) -> bool:
    return CASES[case]["kind"] == "policy" and "stiff" in tail


def smoothed(x: np.ndarray, A: dict, case: str, tail: str) -> np.ndarray:
    """시간이 첫 축인 배열을 SMOOTH_S 이동 평균으로(단단한 접촉의 걷기 · 밀림만)."""
    if not is_stiff(case, tail):
        return x
    k = max(int(round(SMOOTH_S / A["meta"]["dt"])), 1)
    if k <= 1:
        return x
    ker = np.ones(k) / k
    flat = x.reshape(len(x), -1)
    out = np.stack([np.convolve(flat[:, c], ker, mode="same") for c in range(flat.shape[1])], axis=1)
    return out.reshape(x.shape)


def joint_table(A: dict, case: str | None = None, tail: str | None = None) -> dict:
    """관절마다(왼쪽 틀, 두 다리 함께) 힘 · 모멘트의 크기 — 관절 좌표(축 성분 = 서보 토크, 나머지 = 혼 · 판이 받는 굽힘)."""
    w = A["w_in"] if case is None else smoothed(A["w_in"], A, case, tail)       # (T, 2, 6, 6)
    out = {}
    for k, j in enumerate(JOINTS):
        a = AXES[j]
        F, M = w[:, :, k, :3].reshape(-1, 3), w[:, :, k, 3:].reshape(-1, 3)
        perp = [i for i in range(3) if i != a]
        vals = {"F": np.linalg.norm(F, axis=1), "F_axial": np.abs(F[:, a]), "F_radial": np.linalg.norm(F[:, perp], axis=1),
                "M_axis": np.abs(M[:, a]), "M_bend": np.linalg.norm(M[:, perp], axis=1)}
        out[j] = {n: {"p50": float(np.median(v)), "p99": float(np.quantile(v, 0.99)), "max": float(v.max())} for n, v in vals.items()}
    return out


def load_npz(path) -> dict:
    z = np.load(path)
    A = {k: z[k] for k in z.files if k != "meta"}
    A["meta"] = json.loads(str(z["meta"]))
    return A


def standing_reaction(seconds: float = 3.0) -> dict:
    """서기에서 바닥이 발을 미는 힘(N, 평균)과 로봇 무게 — 하중 기록이 맞는지 보는 시험용(파일을 쓰지 않는다)."""
    pol = Policy(POLICY)
    S = pol.spec
    plant = RecPlant(S)
    ges = S.get("gesture_joints", [])
    g_cur = pol.default[[S["joints"].index(j) for j in ges]].astype(float)
    hz, dec = S["policy_hz"], S["plant"]["decimation"]
    for k in range(int(round(seconds * hz))):
        plant.recording = k >= hz                                 # 처음 1초는 자리 잡기
        s = plant.read()
        plant.write(S["action_joints"], pol.step(s["gyro"], s["gravity"], s["q"], s["qd"], (0.0, 0.0, 0.0), g_cur if ges else None))
        if ges:
            plant.write(ges, g_cur)
        for _ in range(dec):
            plant.step()
    A = plant.rec.arrays()
    foot = -A["w_in"][:, :, 5, :3]                                # 발이 발목에 주는 힘(발 좌표) — 서 있으면 거의 아래로
    return {"grf": A["grf"].mean(axis=0), "weight": float(plant.m.body_mass.sum() * 9.81),
            "foot_weight": float(plant.m.body_mass[plant.rec.ids[:, 5]].sum() * 9.81), "ankle_sum": foot.sum(axis=1).mean(axis=0), "n": len(A["t"])}


def summarize(cases=None) -> dict:
    """npz들 → loads.json: 경우마다 관절 표 — joints = 학습한 접촉(20 ms)의 실행들, joints_stiff = 단단한 접촉(5 ms, 5 ms 이동 평균)."""
    old = json.loads(SUMMARY.read_text(encoding="utf-8")) if SUMMARY.exists() else {"cases": {}}
    old["cases"] = {k: v for k, v in old["cases"].items() if k in CASES}
    for case in (cases or CASES):
        rows = {"soft": [], "stiff": []}
        metas = []
        for tail, _ in CASES[case]["runs"]:
            p = OUT / f"{case}_{tail}.npz"
            if not p.exists():
                continue
            A = load_npz(p)
            rows["stiff" if is_stiff(case, tail) else "soft"].append(joint_table(A, case, tail))
            metas.append({"run": tail, "fell": A["meta"]["fell"], "seconds": round(float(A["t"][-1] - A["t"][0]), 2) if len(A["t"]) else 0.0})
            if CASES[case]["kind"] == "policy" and A["meta"].get("policy"):
                metas[-1]["policy"] = A["meta"]["policy"]
            if case == "stand":
                metas[-1]["grf_z_mean"] = round(float(A["grf"][:, 2].mean()), 3)
                metas[-1]["weight_n"] = round(A["meta"]["mass_kg"] * 9.81, 3)
        if not metas:
            continue

        def merge(rs):
            if not rs:
                return None
            return {j: {n: {q: max(r[j][n][q] for r in rs) for q in ("p50", "p99", "max")} for n in rs[0][j]} for j in JOINTS}

        old["cases"][case] = {"label": CASES[case]["label"], "runs": metas, "joints": merge(rows["soft"]), "joints_stiff": merge(rows["stiff"])}
    old["policy"] = sorted({m["policy"] for c in old["cases"].values() for m in c["runs"] if m.get("policy")})   # 하중을 낸 정책(둘이면 낡은 것이 섞임)
    old["note"] = ("왼쪽 다리 틀(오른쪽은 거울에 비춰 같이 본다). 단위 N · N·m. M_axis = 관절 축 성분(서보가 내는 토크 — 부딪힐 때는 회전자 관성이 기어로 전하는 몫도), "
                   "M_bend = 축에 수직인 모멘트(혼 둘 · 판이 받는 굽힘), F_axial · F_radial = 축 방향 · 축에 수직인 힘. p50 = 가운데 값, p99 = 상위 1%, max = 가장 큰 값. "
                   "joints = 학습한 접촉(20 ms), joints_stiff = 단단한 접촉(5 ms, 5 ms 이동 평균). 넘어짐은 접촉 2 · 5 · 20 ms를 모두 joints에.")
    SUMMARY.parent.mkdir(parents=True, exist_ok=True)
    SUMMARY.write_text(json.dumps(old, indent=1, ensure_ascii=False), encoding="utf-8")
    return old


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    cases = argv or list(CASES)
    for c in cases:
        for tail, over in CASES[c]["runs"]:
            t0 = time.time()
            meta = run(c, tail, over)
            print(f"{c}_{tail}: {time.time() - t0:.0f} s" + (f" · 넘어짐 {meta['t_fell']:.2f} s" if meta["fell"] else ""), flush=True)
    S = summarize(cases)
    for c in cases:
        if c not in S["cases"]:
            continue
        print(f"\n[{S['cases'][c]['label']}]  관절: 힘 최대 N · 축 토크 최대 N·m · 굽힘 모멘트 최대 N·m")
        for j, r in (S["cases"][c]["joints"] or S["cases"][c]["joints_stiff"]).items():
            print(f"  {j:12s} {r['F']['max']:7.1f} {r['M_axis']['max']:7.3f} {r['M_bend']['max']:7.3f}")


if __name__ == "__main__":
    main()
