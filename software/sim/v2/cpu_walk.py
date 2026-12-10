"""v2: 내보낸 걷기 정책을 CPU MuJoCo에서 걷게 한다 — 보드가 할 계산(`policy_net`)만으로 닫힌 고리가 도는지, 학습 환경(GPU · MuJoCo Warp)과 다른 물리 구현에서도 걷는지 본다.

    python -m sim.v2.cpu_walk software/sim/v2/policy --vx 0.2 [--vy 0] [--wz 0] [--seconds 10] [--lag 4] [--load 0.9] [--volts 7.4] [--gesture] [--push 0.3]

학습 환경을 쓰지 않는다(torch · GPU 없이 돈다): 모델은 `skeleton.model_xml`, 물리 값은 policy.json의 `plant`(서보 묶음마다의 위치 제어 세기 · 모터 곡선 · 지연, 마찰 모델, 풀이 설정 —
`sim.v2.export`가 학습 환경에서 읽어 적은 것). 흔드는 값(지연 · 마찰 배율 · 전압)은 한 값으로 고정한다. 단계 F의 펌웨어 시험(SIL)이 이 `Plant`를 로봇 대신 쓴다.

`Plant`의 한 걸음(5 ms): 지연된 목표 각 → 위치 제어 토크(kp · kd) → 모터 곡선으로 자름(속도가 빠를수록 낼 수 있는 토크가 준다) → 부하에 비례하는 마찰을 다시 씀 → 물리 한 걸음.

관절 유격(`play_deg`, 없으면 끔 — 학습 환경에는 없다): 서보는 그대로 두고 그 뒤에 '헐거운 관절'을 하나 더 단다. 링크가 서보와 따로 play_deg만큼(±play_deg/2) 헛돈다 —
기어 백래시 · 출력 혼(horn)과 나사의 헐거움 · 출력물(요크)의 휨을 한데 뭉친 값. 엔코더가 어디서 재는지 둘로 본다: 유격 앞(기본 — 정책이 유격을 못 본다,
출력물 · 나사의 헐거움이 이렇다)과 유격 뒤(`play_seen` — HD-1910은 출력축에서 재므로 기어 백래시는 이렇다. 서보 안의 위치 제어도 이 값으로 돈다).
"""
from __future__ import annotations

import argparse
import json
import math
from collections import deque
from pathlib import Path

import mujoco
import numpy as np

from sim.v2 import skeleton as sk
from sim.v2.policy_net import Policy

FLOOR = '<geom name="floor" type="plane" size="0 0 0.05" contype="1" conaffinity="1" condim="3" friction="{f}"/>'


def _profile_config(spec: dict) -> dict:
    """그 정책을 학습한 조건(발 모양 등)을 다시 읽는다 — 모양은 지금의 `model_cad.json`에서 온다."""
    Y = sk.sizing(spec["plant"].get("sizing_profile"))
    if spec["plant"].get("foot_shape") is not None:
        Y["foot_shape"] = spec["plant"]["foot_shape"]
    return Y


SOLE_POINTS = 24        # 발바닥 둘레에 놓는 접촉점 수(발마다). 0이면 엔진이 고르는 네 점만


def _sole_points(xml: str, Y: dict, body: str, n: int) -> str:
    """발바닥 둘레에 작은 공 n개를 놓는다 — 평평한 발바닥이 바닥에 닿을 때 받치는 넓이가 발바닥 전체가 되게.

    MuJoCo(C)는 볼록 껍질 – 평면 접촉에 꼭짓점 넷만 쓰는데, 고르는 네 점이 발끝을 빼먹는다(앞쪽 끝이 발끝보다 11~19 mm 안쪽 — 2026-12-10에 접촉점을 찍어 봤다).
    학습 환경(MuJoCo Warp)은 발끝 · 뒤꿈치 끝 · 양옆을 고른다. 실제 발은 발바닥 전체로 받친다 — 둘레 점을 넣은 쪽이 실제에 가깝다.
    공(반지름 0.5 mm)은 바닥하고만 닿고(다른 다리와는 닿지 않는다) 발바닥 평면에 아래에서 접한다. 발 모양이 굴림발이면 평평한 구간의 둘레에만 놓인다.
    """
    from scipy.spatial import ConvexHull
    r = 0.0005
    for l in sk.links(body, Y):
        if not l.name.endswith("_foot"):
            continue
        b = next(x for x in l.boxes if x.name == "plate")
        if b.hull is None:
            continue
        z0 = float(b.hull[:, 2].min())
        low = b.hull[b.hull[:, 2] < z0 + 1e-4][:, :2]
        ring = low[ConvexHull(low).vertices]
        seg = np.linalg.norm(np.diff(np.vstack([ring, ring[:1]]), axis=0), axis=1)          # 둘레를 같은 길이로 나눈 자리
        cum = np.r_[0.0, np.cumsum(seg)]
        closed = np.vstack([ring, ring[:1]])
        geoms = []
        for i, t in enumerate(np.linspace(0.0, cum[-1], n, endpoint=False)):
            k = int(np.searchsorted(cum, t, side="right") - 1)
            pnt = closed[k] + (closed[k + 1] - closed[k]) * ((t - cum[k]) / max(seg[k], 1e-12))
            pos = np.array([pnt[0], pnt[1], z0 + r]) - l.anchor
            geoms.append(f'<geom name="{l.name}_sole{i}" type="sphere" size="{r}" pos="{pos[0]:.6f} {pos[1]:.6f} {pos[2]:.6f}" contype="1" conaffinity="0" mass="0" group="3"/>')
        key = f'<geom name="{l.name}_plate"'
        at = xml.index(key)
        end = xml.index("/>", at) + 2
        prio = ' priority="1"' if 'priority="1"' in xml[at:end] else ""
        xml = xml[:end] + "".join(g.replace(' group="3"/>', f' group="3"{prio}/>') for g in geoms) + xml[end:]
    return xml


PLAY_DAMPING = 1e-3     # 헐거운 관절의 점성 감쇠(N·m·s/rad) — 기어 기름 정도. 서보의 kd(0.079)의 1/80
PLAY_MASS = 1e-4        # 서보 출력축 몸(서보와 링크 사이)의 질량(kg) · 관성(kg·m², 세 축 같게) — 거의 0. 회전자 관성은 서보 관절의 armature에 이미 있다
PLAY_INERTIA = 1e-9
PLAY_SOLIMP = "0.99 0.999 0.0001"  # 멈춤에 닿으면 바로 단단해진다(기본 0.9 · 0.95 · 0.001 rad는 0.25° 유격보다 무르다)
PLAY_SUBSTEPS = 10      # 유격을 켜면 5 ms 물리 한 걸음을 이만큼 잘게(0.5 ms) 나눠 푼다 — 아래 `Plant`의 substeps
# 멈춤의 단단함(solref 시간 상수)은 잘게 나눈 걸음의 두 배(안정하게 풀리는 가장 짧은 값) · 임계 감쇠(튕기지 않음). MuJoCo의 멈춤은 '시간 상수만큼 늦게 되돌리는' 모양이라
# 링크가 v rad/s로 부딪히면 대략 v × 시간 상수 × 0.37만큼 더 들어간다: 5 ms 걸음(시간 상수 10 ms)으로는 걷는 중에 0.5° 유격이 1°씩 더 벌어졌다(2026-12-10).


def _add_play(xml: str, joints: list, play_deg: float) -> str:
    """관절마다 서보 뒤에 헐거운 관절을 단다 — 링크가 서보와 따로 ±play_deg/2만큼 헛돈다(용수철 없음, 감쇠 조금, 끝은 단단한 멈춤).

    몸 B(관절 X)를 둘로 나눈다: 바깥 몸 `X_out`(B의 자리 · 관절 X · 거의 0의 질량) 안에 B(관절 `X_play` — 같은 축, 같은 자리)를 넣고, B의 질량 · 모양 · 자식 몸은 그대로 B에 둔다.
    그래서 몸 이름(머리 · 발 …)으로 찾는 것은 모두 링크 쪽을 가리킨다. 서보의 제어 · 마찰 · 회전자 관성 · 엔코더는 관절 X에 그대로 있다.
    서 있는 자세(keyframe)에는 헐거운 관절마다 0(유격 가운데)을 끼운다 — 관절 순서는 XML의 문서 순서(몸의 깊이 우선)이므로 X 바로 뒤.
    """
    import xml.etree.ElementTree as ET
    root = ET.fromstring(xml)
    half = math.radians(play_deg) / 2.0
    want = set(joints)
    order = []                                                     # keyframe을 다시 쓰려고: 문서 순서의 관절과 그 qpos 길이
    for e in root.find("worldbody").iter():
        if e.tag == "freejoint":
            order.append((e.get("name"), 7))
        elif e.tag == "joint":
            order.append((e.get("name"), {"free": 7, "ball": 4}.get(e.get("type", "hinge"), 1)))
    parent = {c: p for p in root.iter() for c in p}
    done = []
    for body in list(root.find("worldbody").iter("body")):
        js = [c for c in body if c.tag == "joint" and c.get("name") in want]
        if not js:
            continue
        assert len(js) == 1 and sum(c.tag in ("joint", "freejoint") for c in body) == 1, f"{body.get('name')}: 관절이 하나인 몸만 나눈다"
        j = js[0]
        assert j.get("pos") in (None, "0 0 0"), "관절 자리가 몸의 원점이 아니다"
        name = j.get("name")
        out = ET.Element("body", {k: v for k, v in body.attrib.items() if k != "name"})
        out.set("name", f"{name}_out")
        for k in list(body.attrib):
            if k != "name":
                del body.attrib[k]
        body.remove(j)
        out.append(j)
        out.append(ET.Element("inertial", {"pos": "0 0 0", "mass": f"{PLAY_MASS}", "diaginertia": f"{PLAY_INERTIA} {PLAY_INERTIA} {PLAY_INERTIA}"}))
        body.insert(0, ET.Element("joint", {"name": f"{name}_play", "type": "hinge", "axis": j.get("axis", "0 0 1"), "range": f"{-half:.9g} {half:.9g}",
                                            "damping": f"{PLAY_DAMPING}", "armature": "0", "frictionloss": "0", "solimplimit": PLAY_SOLIMP}))
        p = parent[body]
        i = list(p).index(body)
        p.remove(body)
        out.append(body)
        p.insert(i, out)
        done.append(name)
    assert sorted(done) == sorted(want), f"나누지 못한 관절: {sorted(want - set(done))}"
    for key in root.iter("key"):
        if key.get("qpos") is None:
            continue
        q = key.get("qpos").split()
        assert len(q) == sum(n for _, n in order), "keyframe 길이가 관절과 맞지 않는다"
        new, at = [], 0
        for jn, n in order:
            new += q[at:at + n]
            at += n
            if jn in want:
                new.append("0")
        key.set("qpos", " ".join(new))
    return ET.tostring(root, encoding="unicode")


class Plant:
    """로봇 한 대의 물리(CPU). read() = 보드가 재는 값, write(목표 각) = 서보에 주는 명령, step() = 5 ms."""

    def __init__(self, spec: dict, lag: int | None = None, load: float | None = None, volts: float | None = None, floor: float | None = None,
                 mass_scale: dict | None = None, sole_points: int | None = None, servo_scale: dict | None = None,
                 play_deg: float | None = None, play_seen: bool = False, play_all: bool = False, substeps: int | None = None):
        """play_deg: 관절 유격(°, 링크가 서보와 따로 헛도는 전체 각 — 0이나 None이면 끔. 모듈 머리말). 다리 12관절에만(play_all이면 팔 · 목까지).
        play_seen: 엔코더가 유격 뒤(서보 출력축)에서 잰다 — read()와 서보 안의 위치 제어가 '서보 관절 + 헐거운 관절'을 본다. 아니면 서보 관절만(정책이 유격을 못 본다).
        substeps: step()(5 ms) 하나를 물리 몇 걸음으로 푸는가 — 없으면 유격을 켰을 때 PLAY_SUBSTEPS, 껐을 때 1(지금까지와 같다). 서보 토크 · 마찰은 5 ms마다 한 번 정한다(학습 환경과 같다).
        유격 없이 substeps만 늘려 돌리면 '걸음을 잘게 푼 효과'만 따로 본다."""
        P = spec["plant"]
        self.spec, self.P = spec, P
        Yp = _profile_config(spec)
        xml, self.stance = sk.model_xml(spec["body"], Yp)
        n_sole = SOLE_POINTS if sole_points is None else int(sole_points)
        if n_sole:
            xml = _sole_points(xml, Yp, spec["body"], n_sole)
        self.play_deg = float(play_deg or 0.0)
        self.play_seen = bool(play_seen) and self.play_deg > 0
        play_joints = (list(spec["joints"]) if play_all else list(spec["action_joints"])) if self.play_deg > 0 else []
        if play_joints:
            ref = mujoco.MjModel.from_xml_string(xml)              # 유격 없는 모델 — 아래에서 구속의 무름 배율을 그대로 옮긴다
            xml = _add_play(xml, play_joints, self.play_deg)
        fr = list(P["floor_friction"])
        if floor is not None:                                      # 바닥 마찰(미끄러운 바닥을 볼 때) — 닿는 두 면 가운데 큰 값이 쓰이므로 발 쪽도 같이 낮춘다
            fr[0] = float(floor)
        xml = xml.replace("<worldbody>", "<worldbody>\n    " + FLOOR.format(f=" ".join(str(x) for x in fr)), 1)
        self.m = m = mujoco.MjModel.from_xml_string(xml)
        o = P["opt"]
        self.substeps = (PLAY_SUBSTEPS if self.play_deg > 0 else 1) if substeps is None else int(substeps)
        m.opt.timestep = P["physics_dt"] / self.substeps
        m.opt.integrator, m.opt.cone, m.opt.solver = o["integrator"], o["cone"], o["solver"]
        m.opt.iterations, m.opt.ls_iterations, m.opt.ccd_iterations, m.opt.impratio = o["iterations"], o["ls_iterations"], o["ccd_iterations"], o["impratio"]
        if floor is not None:
            m.geom_friction[:, 0] = float(floor)
        for name, k in (mass_scale or {}).items():                 # 몸 하나의 질량 · 관성을 k배로(폰 무게가 다를 때 — {"head": 0.8})
            b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
            m.body_mass[b] *= k
            m.body_inertia[b] *= k
        self.d = mujoco.MjData(m)
        self.joints = list(spec["joints"])
        jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in self.joints]
        assert min(jid) >= 0, "정책의 관절이 모델에 없다"
        self.qadr = np.array([m.jnt_qposadr[j] for j in jid])
        self.dof = np.array([m.jnt_dofadr[j] for j in jid])
        pid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{j}_play") for j in play_joints]
        self.play_ids = np.array([self.joints.index(j) for j in play_joints], dtype=int)      # 헐거운 관절이 있는 관절(self.joints의 자리)
        self.play_qadr = np.array([m.jnt_qposadr[j] for j in pid], dtype=int)
        self.play_dof = np.array([m.jnt_dofadr[j] for j in pid], dtype=int)
        for j, pd in zip(play_joints, self.play_dof):
            # MuJoCo는 관절 구속(유격 끝 · 서보 마찰)의 무름을 관절 몸의 관성으로 잰다(dof_invweight0). 거의 0인 출력축 몸에 달린 서보 관절 · 헐거운 관절은 그 값이 1e9가 되어
            # 구속이 백만 배 물러진다(유격 끝을 지나 링크가 15°씩 꺾였다 — 2026-12-10). 두 관절 모두 유격 없는 모델의 그 관절 값을 쓴다 — 마찰은 유격이 없을 때와 같고, 유격 끝은 링크 쪽 관성으로 잰다.
            w = ref.dof_invweight0[ref.jnt_dofadr[mujoco.mj_name2id(ref, mujoco.mjtObj.mjOBJ_JOINT, j)]]
            m.dof_invweight0[m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)]] = w
            m.dof_invweight0[pd] = w
        if len(pid):
            m.jnt_solref[pid] = (2.0 * m.opt.timestep, 1.0)
        n = len(self.joints)
        self.kp, self.kd, self.limit, self.stall, self.w0 = (np.zeros(n) for _ in range(5))
        lags = []
        for g in P["groups"]:
            ids = [self.joints.index(j) for j in g["joints"]]
            self.kp[ids], self.kd[ids], self.limit[ids], self.stall[ids], self.w0[ids] = g["kp"], g["kd"], g["limit"], g["stall"], g["w0"]
            m.dof_armature[self.dof[ids]] = g["armature"]
            m.dof_frictionloss[self.dof[ids]] = g["frictionloss"]
            lags.append(g["lag_steps"])
        v = (volts / P["volts"]) if (volts and P.get("volts")) else 1.0          # 전압이 낮으면 위치 제어 세기 · 스톨 토크 · 무부하 속도가 같이 준다
        self.kp, self.stall, self.w0 = self.kp * v, self.stall * v, self.w0 * v
        sc = servo_scale or {}                                     # 서보 모델이 틀렸을 때: 위치 제어 세기 · 토크(스톨과 상한) · 무부하 속도의 배율
        self.kp, self.w0 = self.kp * sc.get("kp", 1.0), self.w0 * sc.get("speed", 1.0)
        self.stall, self.limit = self.stall * sc.get("torque", 1.0), self.limit * sc.get("torque", 1.0)
        self.vscale = v                                            # 전압 배율(펌웨어 시험이 서보 P 값 → 위치 제어 세기를 바꿀 때 같이 곱한다)
        self.lag = int(round(sum(lags[0]) / 2)) if lag is None else int(lag)
        F = P.get("friction_model")
        self.F = F
        self.load = (sum(F["load_scale"]) / 2 if load is None else float(load)) if F else 0.0
        self.base_fl = m.dof_frictionloss[self.dof].copy()
        self.imu = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, "imu_ang_vel")
        self.imu_site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "imu")
        self._acc6 = np.zeros(6)
        self.trunk = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "trunk")
        self.reset()

    def reset(self):
        m, d = self.m, self.d
        mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "stand"))
        mujoco.mj_forward(m, d)
        self.target = d.qpos[self.qadr].copy()
        self.line = deque([self.target.copy()] * (self.lag + 1), maxlen=self.lag + 1)
        self.tau = np.zeros(len(self.joints))

    # ---- 보드가 재는 값
    def read(self) -> dict:
        d = self.d
        R = d.xmat[self.trunk].reshape(3, 3)
        a = self.m.sensor_adr[self.imu]
        out = {"gyro": d.sensordata[a:a + 3].copy(), "gravity": R.T @ np.array([0.0, 0.0, -1.0]), "q": d.qpos[self.qadr].copy(), "qd": d.qvel[self.dof].copy()}
        if self.play_seen:                                         # 엔코더가 유격 뒤: 링크의 각을 잰다
            out["q"][self.play_ids] += d.qpos[self.play_qadr]
            out["qd"][self.play_ids] += d.qvel[self.play_dof]
        return out

    def play(self) -> tuple:
        """헐거운 관절의 각(rad) · 각속도(rad/s) — 유격이 없으면 빈 배열."""
        return self.d.qpos[self.play_qadr].copy(), self.d.qvel[self.play_dof].copy()

    def imu_raw(self, mount=None, gyro_bias=(0.0, 0.0, 0.0), accel_bias=(0.0, 0.0, 0.0)) -> tuple:
        """실제 IMU가 읽을 값(자이로 rad/s, 가속도계 m/s²) — 보드 좌표. 잡음은 없다(부르는 쪽이 더한다).

        가속도계 = 비력(가속도 − 중력): 가만히 있으면 위쪽으로 +9.81. `imu` 자리(몸통)에서 잰다 — read()의 각속도와 같은 때(직전 걸음 시작)의 값.
        mount = 보드 → 몸통 회전 행렬(없으면 단위 행렬): 보드 좌표 = mountᵀ · 몸통 좌표. 치우침(gyro_bias · accel_bias)은 보드 좌표로 더한다.
        모델에 가속도계 센서가 없어 그때만 계산한다(mj_rnePostConstraint — 물리에는 영향이 없다).
        """
        m, d = self.m, self.d
        mujoco.mj_rnePostConstraint(m, d)
        mujoco.mj_objectAcceleration(m, d, mujoco.mjtObj.mjOBJ_SITE, self.imu_site, self._acc6, 1)      # 자리 좌표(= 몸통 좌표) [각가속도, 선가속도]
        a = self.m.sensor_adr[self.imu]
        gyro, acc = d.sensordata[a:a + 3].copy(), self._acc6[3:].copy()
        if mount is not None:
            M = np.asarray(mount, float).reshape(3, 3)
            gyro, acc = M.T @ gyro, M.T @ acc
        return gyro + np.asarray(gyro_bias, float), acc + np.asarray(accel_bias, float)

    def write(self, joints: list, target) -> None:
        self.target[[self.joints.index(j) for j in joints]] = np.asarray(target, float)

    def step(self) -> None:
        m, d = self.m, self.d
        q, qd = d.qpos[self.qadr], d.qvel[self.dof]
        if self.F:                                                 # 부하에 비례하는 기어 마찰(직전 걸음의 모터 토크로)
            F = self.F
            e = np.exp(-(np.abs(qd) / F["w_stribeck"]) ** F["alpha"])
            still = (F["base"] + F["stribeck"] * e) / (F["base"] + F["stribeck"])
            m.dof_frictionloss[self.dof] = self.base_fl * still + self.load * (F["load"] + F["load_stribeck"] * e) * np.abs(self.tau)
        self.line.append(self.target.copy())                       # 명령 지연: lag 걸음 전의 목표를 쓴다
        qc, qdc = q, qd                                            # 서보 안의 위치 제어가 보는 각 — 엔코더가 유격 뒤면 링크의 각(모터 곡선 · 마찰은 모터 쪽 속도 qd 그대로)
        if self.play_seen:
            qc, qdc = q.copy(), qd.copy()
            qc[self.play_ids] += d.qpos[self.play_qadr]
            qdc[self.play_ids] += d.qvel[self.play_dof]
        tau = self.kp * (self.line[0] - qc) - self.kd * qdc
        edge = self.w0 * (1.0 + self.limit / self.stall)           # 모터 곡선: 멈춰 있을 때 스톨 토크, 무부하 속도에서 0
        w = np.clip(qd, -edge, edge)
        tau = np.clip(tau, np.maximum(self.stall * (-1.0 - w / self.w0), -self.limit), np.minimum(self.stall * (1.0 - w / self.w0), self.limit))
        self.tau = tau
        d.qfrc_applied[self.dof] = tau
        for _ in range(self.substeps):
            mujoco.mj_step(m, d)

    # ---- 기록
    def base(self) -> tuple:
        d = self.d
        R = d.xmat[self.trunk].reshape(3, 3)
        return d.qpos[:3].copy(), R.T @ d.qvel[:3], float(-(R.T @ np.array([0.0, 0.0, -1.0]))[2])     # 자리 · 몸통 좌표의 속도 · 곧게 선 정도(1 = 똑바로)

    def push(self, dv) -> None:
        """몸 전체의 속도를 dv(m/s, 세계 좌표 x · y)만큼 바꾼다."""
        self.d.qvel[:2] += np.asarray(dv, float)


def walk(folder, command=(0.2, 0.0, 0.0), seconds: float = 10.0, lag: int | None = None, load: float | None = None, volts: float | None = None,
         gesture: bool = False, push=0.0, settle: float = 2.0, record: bool = False, push_t: float | None = None, floor: float | None = None,
         imu_tilt_deg=(0.0, 0.0), enc_bias_deg: float = 0.0, seed: int = 1, gyro_bias=(0.0, 0.0, 0.0), obs_lag: int = 0, mass_scale: dict | None = None,
         fall_deg: float = 70.0, sole_points: int | None = None, imu: bool = True, servo_scale: dict | None = None,
         play_deg: float | None = None, play_seen: bool = False, play_all: bool = False, substeps: int | None = None, detail: bool = False) -> dict:
    """정책을 seconds 동안 걷게 한다. 돌려주는 값: 넘어졌는지, 평균 속도(몸통 좌표 — settle 초 뒤부터), 가장 크게 기운 각, 토크의 가장 센 1%.

    push: 미는 속도(m/s) — 숫자 하나면 옆으로(+y), (앞, 옆)이면 그 방향. push_t초에(없으면 가운데 시각). 실물 쪽 오차를 흉내 내는 값: imu_tilt_deg = IMU가 (앞뒤, 좌우)로
    기울어 달린 각(중력 방향 · 각속도 읽기를 그만큼 돌린다), enc_bias_deg = 서보 영점 오차(관절마다 ±그 값 안의 고정 값), floor = 바닥 마찰 계수,
    gyro_bias = 자이로의 치우침(rad/s), obs_lag = 센서 값이 늦게 오는 정도(물리 걸음 수 — 1 = 5 ms. IMU · 관절 값 모두).
    imu=False: IMU가 없는 것처럼(각속도 0 · 중력 방향은 늘 똑바로 선 값) — 'IMU 없이 걸을 수 있는가'를 볼 때.
    play_deg · play_seen · play_all · substeps: 관절 유격(`Plant`). detail=True면 settle 초 뒤의 떨림 값을 더 적는다(`detail`): 다리 링크의 각속도 RMS(rad/s — 서보 관절 + 헐거운 관절),
    정책 출력이 박자마다 바뀐 양의 RMS(rad), 몸통 각속도 RMS(rad/s), 헐거운 관절의 가장 큰 각(° — 유격의 반을 넘은 만큼이 멈춤이 무른 정도)과 각속도(rad/s).
    """
    pol = Policy(folder)
    S = pol.spec
    plant = Plant(S, lag, load, volts, floor, mass_scale, sole_points, servo_scale, play_deg, play_seen, play_all, substeps)
    up_min = math.cos(math.radians(fall_deg))                     # 넘어짐 = 몸통이 fall_deg보다 더 기움(학습 환경의 판정과 같다)
    rng0 = np.random.default_rng(100 + seed)
    bias = np.radians(rng0.uniform(-enc_bias_deg, enc_bias_deg, len(S["joints"]))) if enc_bias_deg else 0.0
    ap, ar = (math.radians(x) for x in imu_tilt_deg)
    Rimu = (np.array([[math.cos(ap), 0, math.sin(ap)], [0, 1, 0], [-math.sin(ap), 0, math.cos(ap)]])
            @ np.array([[1, 0, 0], [0, math.cos(ar), -math.sin(ar)], [0, math.sin(ar), math.cos(ar)]]))
    kick = (0.0, float(push)) if np.isscalar(push) else tuple(float(x) for x in push)
    hz, dec = S["policy_hz"], S["plant"]["decimation"]
    ges = S.get("gesture_joints", [])
    gid = [S["joints"].index(j) for j in ges]
    limit = float(np.max(plant.limit[[S["joints"].index(j) for j in S["action_joints"]]]))
    rng = np.random.default_rng(seed)
    g_goal = g_cur = pol.default[gid].astype(float)
    lo, hi = None, None
    if gesture and ges:
        jid = [mujoco.mj_name2id(plant.m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in ges]
        lo, hi = plant.m.jnt_range[jid, 0] + 0.1, plant.m.jnt_range[jid, 1] - 0.1
    vel, tilt, taus, frames, fell = [], 0.0, [], [], False
    n = int(round(seconds * hz))
    k_push = n // 2 if push_t is None else int(round(push_t * hz))
    gb = np.asarray(gyro_bias, float)
    old = deque(maxlen=obs_lag + 1)                               # 늦게 오는 센서 값(물리 걸음마다 한 칸)
    old.append(plant.read())
    if detail:
        aid = np.array([S["joints"].index(j) for j in S["action_joints"]])
        on = np.isin(aid, plant.play_ids)
        pmap = np.array([list(plant.play_ids).index(i) for i in aid[on]], dtype=int)
        D = {"qd2": 0.0, "n": 0, "da2": 0.0, "na": 0, "g2": 0.0, "pmax": 0.0, "pvmax": 0.0}
        a_prev = None
    for k in range(n):
        s = old[0]
        gy, gr = (Rimu @ s["gyro"] + gb, Rimu @ s["gravity"]) if imu else (np.zeros(3), np.array([0.0, 0.0, -1.0]))
        t = pol.step(gy, gr, s["q"] + bias, s["qd"], command, g_cur if ges else None)
        plant.write(S["action_joints"], t)
        if ges:
            plant.write(ges, g_cur)
        if any(kick) and k == k_push:
            plant.push(kick)
        if detail and k >= settle * hz:
            if a_prev is not None:
                D["da2"] += float(np.mean((np.asarray(t) - a_prev) ** 2))
                D["na"] += 1
        if detail:
            a_prev = np.asarray(t, float).copy()
        for _ in range(dec):
            plant.step()
            old.append(plant.read())
            taus.append(np.abs(plant.tau[[S["joints"].index(j) for j in S["action_joints"]]]).max())
            if detail and k >= settle * hz:                       # 링크 쪽 속도(유격이 있으면 서보 + 헐거운 관절)
                qd = plant.d.qvel[plant.dof[aid]].copy()
                pq, pv = plant.play()
                if len(pmap):
                    qd[on] += pv[pmap]
                D["qd2"] += float(np.mean(qd ** 2))
                D["g2"] += float(np.sum(plant.d.qvel[3:6] ** 2))
                D["n"] += 1
                if len(pq):
                    D["pmax"] = max(D["pmax"], float(np.abs(pq).max()))
                    D["pvmax"] = max(D["pvmax"], float(np.abs(pv).max()))
        if gesture and ges:                                        # 2초마다 새 몸짓 목표로 초당 2 rad씩 다가간다
            if k % (2 * hz) == 0:
                g_goal = rng.uniform(lo, hi)
            g_cur = g_cur + np.clip(g_goal - g_cur, -2.0 / hz, 2.0 / hz)
        pos, vb, up = plant.base()
        tilt = max(tilt, math.degrees(math.acos(max(-1.0, min(1.0, up)))))
        if k >= settle * hz:
            vel.append([vb[0], vb[1], plant.d.qvel[5]])
        if record:
            frames.append(plant.d.qpos.copy())
        if up < up_min:
            fell = True
            break
    v = np.mean(vel, axis=0) if vel else np.zeros(3)
    out = {"fell": fell, "seconds": (k + 1) / hz, "vx": float(v[0]), "vy": float(v[1]), "wz": float(v[2]), "tilt_max_deg": tilt, "tau_p99": float(np.quantile(taus, 0.99) / limit),
           "lag_ms": 1000 * plant.lag * S["plant"]["physics_dt"], "load": plant.load, "mujoco": mujoco.__version__}
    if detail:
        out["detail"] = {"qd_rms": math.sqrt(D["qd2"] / max(D["n"], 1)), "action_step_rms": math.sqrt(D["da2"] / max(D["na"], 1)),
                         "body_rate_rms": math.sqrt(D["g2"] / max(D["n"], 1)), "play_max_deg": math.degrees(D["pmax"]), "play_vel_max": D["pvmax"],
                         "play_half_deg": plant.play_deg / 2}
    if record:
        out["qpos"] = np.array(frames)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--vx", type=float, default=0.2)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--lag", type=int, default=None, help="명령 지연(물리 걸음 수 — 1 = 5 ms). 없으면 학습 범위의 가운데")
    ap.add_argument("--load", type=float, default=None, help="부하 비례 마찰의 배율. 없으면 학습 범위의 가운데")
    ap.add_argument("--volts", type=float, default=None)
    ap.add_argument("--gesture", action="store_true")
    ap.add_argument("--push", type=float, default=0.0, help="가운데 시각에 옆으로 미는 속도(m/s)")
    a = ap.parse_args()
    r = walk(a.folder, (a.vx, a.vy, a.wz), a.seconds, a.lag, a.load, a.volts, a.gesture, a.push)
    print(json.dumps(r, ensure_ascii=False))


if __name__ == "__main__":
    main()
