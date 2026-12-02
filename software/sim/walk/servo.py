"""W1 서보 모델(보행 연구): 사양서 10장 서보(위치 P + 역기전력, 속도-토크 직선, 지연)에 낮은 속도 토크 상한·끌려갈 때 한계·마찰(쿨롱 + 점성 +
하중 비례)·백래시를 더한 것. 값 묶음은 params/walk.yaml servo_model.sets.

- spec: 사양서 10장 그대로(sim.stage3.servo.Sim과 같은 값이 나온다 — 회귀 시험). 스톨·무부하 속도는 데이터시트 값 × 전압 비.
- sysid: 같은 서보를 다른 연구(ToddlerBot, 2XL430·XC430·XM430)가 실물로 맞춘 값. 낮은 속도에서 토크가 평평한 상한에 막히고(XL430은 데이터시트
  스톨의 62%), 회전자 관성·마찰이 더 크다. 끌려갈 때(토크와 속도가 반대 부호) 한계는 미는 쪽보다 크다.

법칙(관절마다, 배열 연산이라 여러 벌로 그대로 넓힐 수 있다 — W2의 학습 환경이 같은 식을 쓴다):
    raw  = kp·(목표 − 각) − kd·속도
    미는 쪽 한계 = max(0, min(cap·pwm, line(|속도|) − (1 − pwm)·cap)),  line = (w_cap, cap)와 (w_max, tau_wmax)를 잇는 직선
    끌려가는 쪽 한계 = brake(없으면 미는 쪽과 같은 식 — 사양서 규칙)
    τ = clip(raw, ±한계), 그 뒤 XM430 전류 제한
    마찰: 관절 frictionloss = kc + kl·|τ|(한 단계 앞 토크), damping = kv
백래시: 서보 출력축을 따로 적분하고 데드밴드를 지나 관절에 토크를 넘긴다(sim.stage3.servo의 감속 관절 틀, 비 1).
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

from sim import walk
from sim.stage3 import servo as base

BENCH_XML = """<mujoco model="servo_bench">
  <option timestep="{dt}" gravity="0 0 {g}" integrator="implicitfast"/>
  <worldbody>
    <body name="arm" pos="0 0 0.5">
      <joint name="j" type="hinge" axis="0 1 0" armature="{armature}" frictionloss="{frictionloss}" damping="{damping}"/>
      <geom type="capsule" fromto="0 0 0 {length} 0 0" size="0.004" mass="{arm_mass}"/>
      <geom type="sphere" pos="{length} 0 0" size="0.012" mass="{load_mass}"/>
    </body>
  </worldbody>
  <actuator><motor name="j" joint="j" ctrlrange="-20 20"/></actuator>
</mujoco>"""


FACTORS = {"envelope": ("cap", "w_cap", "w_max", "tau_wmax", "brake"), "armature": ("armature",), "friction": ("kc", "kv", "kl"), "kd": ("kd",)}


def kind_values(P, kind: str, volts: float, set_name: str, only=None) -> dict:
    """서보 종류 하나의 법칙 값(그 전압에서). spec이면 사양서 규칙, 아니면 walk.yaml 묶음(기준 전압 v_ref의 값을 전압 비로).
    only: 요인 이름들(FACTORS) — 사양서 값에서 그 요인만 묶음 값으로 바꾼다(어느 요인이 결과를 바꾸는지 가를 때)."""
    if only is not None and set_name != "spec":
        out, full = kind_values(P, kind, volts, "spec"), kind_values(P, kind, volts, set_name)
        for f in only:
            for k in FACTORS[f]:
                out[k] = full[k]
        return out
    sp = base.servo_params(P, kind, volts=volts)
    out = {"kp": sp["kp"], "kd": sp["kd"], "cap": sp["stall"], "w_cap": 0.0, "w_max": sp["w0"], "tau_wmax": 0.0, "brake": math.nan,
           "stall": sp["stall"], "w0": sp["w0"], "kc": float(P.actuators.frictionloss), "kv": float(P.actuators.damping), "kl": 0.0,
           "armature": sp["armature"], "kt": sp["kt"], "R": sp["R"], "idle_a": sp["idle_a"]}
    if set_name == "spec":
        return out
    S = walk.cfg()["servo_model"]["sets"][set_name]
    if kind not in S["kinds"]:
        raise KeyError(f"servo_model.sets.{set_name}에 {kind}가 없다")
    k = S["kinds"][kind]
    r = volts / float(S["v_ref"])
    out.update({"cap": k["tau_cap"] * r, "w_cap": k["w_cap"] * r, "w_max": k["w_max"] * r, "tau_wmax": k["tau_wmax"] * r,
                "brake": k["tau_brake"] * r if k.get("tau_brake") is not None else math.nan, "kd": float(k.get("kd", out["kd"])),
                "kc": float(k["frictionloss"]), "kv": float(k["damping"]), "kl": float(k.get("load_friction", S.get("load_friction", 0.0))),
                "armature": float(k["armature"])})
    return out


class ServoLaw:
    """관절 배열에 대한 서보 법칙. 모든 값은 (…, 관절 수)로 넓혀 쓸 수 있다."""

    KEYS = ("kp", "kd", "cap", "w_cap", "w_max", "tau_wmax", "brake", "kc", "kv", "kl")

    def __init__(self, values: list, cur_lim=None, spec_exact: bool = False):
        for k in self.KEYS:
            setattr(self, k, np.array([v[k] for v in values], float))
        n = len(values)
        self.cur_lim = np.full(n, np.inf) if cur_lim is None else np.asarray(cur_lim, float)
        self.spec_exact = spec_exact            # 사양서 묶음: sim.stage3.servo와 같은 식 그대로(회귀 시험이 비트까지 본다)

    def scale(self, strength=None, speed=None, kp=None):
        """무작위화: 토크(세기)·속도·P 게인 배율(관절 배열 또는 수)."""
        if strength is not None:
            for k in ("cap", "tau_wmax", "brake"):
                setattr(self, k, getattr(self, k) * strength)
            self.kp = self.kp * strength          # P 게인 → PWM → 토크라 세기와 같이 간다(sim.stage3.servo와 같다)
            self.kd = self.kd * strength
        if speed is not None:
            self.w_cap, self.w_max = self.w_cap * speed, self.w_max * speed
        if kp is not None:
            self.kp = self.kp * kp
        return self

    def drive_limit(self, w_abs, pwm=1.0):
        if self.spec_exact:
            return self.cap * np.maximum(0.0, pwm - w_abs / self.w_max)
        line = self.cap + (self.tau_wmax - self.cap) * (w_abs - self.w_cap) / (self.w_max - self.w_cap)
        lim = np.maximum(0.0, np.minimum(self.cap * pwm, line - (1.0 - pwm) * self.cap))
        return np.where(w_abs >= self.w_max, 0.0, lim)      # 무부하 속도 위로는 밀지 못한다(tau_wmax가 남아 있어도)

    def limits(self, raw, qd, pwm=1.0):
        """(한계, 미는 쪽 한계). 끌려가는 쪽(raw와 속도가 반대 부호)은 brake가 있으면 그 값 × pwm."""
        drive = self.drive_limit(np.abs(qd), pwm)
        brake = np.where(np.isfinite(self.brake), self.brake * pwm, drive)
        lim = np.where(raw * qd < 0, brake, drive)
        return np.minimum(lim, self.cur_lim), drive

    def torque(self, goal, q, qd, pwm=1.0):
        """→ (토크, 자르기 전 토크, 한계)."""
        raw = self.kp * (goal - q) - self.kd * qd
        lim, _d = self.limits(raw, qd, pwm)
        return np.clip(raw, -lim, lim), raw, lim

    def frictionloss(self, tau):
        return self.kc + self.kl * np.abs(tau)


class WalkSim(base.Sim):
    """sim.stage3.servo.Sim + W1 서보 법칙. servo_set: params/walk.yaml servo_model.sets의 이름(없으면 default_set).
    backlash_deg: 서보 안 기어 백래시(°, 0이면 없음) — 관절은 backlash_joints(없으면 다리 피치 사슬)."""

    def __init__(self, variant="xmc", P=None, rand=None, volts=None, kinds=None, gear=None, xml_path=None, servo_set=None,
                 backlash_deg: float = 0.0, backlash_joints=None, only=None):
        P = P or walk.robot_params()
        C = walk.cfg()["servo_model"]
        self.servo_set = servo_set or C["default_set"]
        bl = float(backlash_deg)
        if bl and not gear:
            m0 = mujoco.MjModel.from_xml_path(str(xml_path or base.ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{variant}.xml"))
            names = [m0.actuator(i).name for i in range(m0.nu)]
            tails = tuple(backlash_joints or C["backlash"]["joints"])
            gear = {"joints": [j for j in names if j.endswith(tails)], "ratio": 1.0, "eff": 1.0, "backlash_deg": bl,
                    "k_nm_rad": float(C["backlash"]["k_nm_rad"]), "c_nms_rad": float(C["backlash"]["c_nms_rad"])}
        super().__init__(variant, P, rand, volts=volts, kinds=kinds, gear=gear, xml_path=xml_path)
        if bl:
            self.bl_output = True                  # 엔코더는 출력축(백래시 바깥)
        r = rand or {}
        vals = [kind_values(P, self.kinds[j], self.volts, self.servo_set, only) for j in self.joints]
        self.law = ServoLaw(vals, self.cur_lim, spec_exact=self.servo_set == "spec" or (only is not None and "envelope" not in only))
        st = np.array([r.get("strength", {}).get(j, 1.0) for j in self.joints])
        kp = np.array([r.get("kp", {}).get(j, 1.0) for j in self.joints])
        spd = np.array([r.get("speed", {}).get(j, 1.0) for j in self.joints])
        self.law.scale(st, spd, kp)
        fr = float(r.get("servo_friction", 1.0))
        self.law.kc, self.law.kv = self.law.kc * fr, self.law.kv * fr
        for i in range(len(self.joints)):
            if i not in self.gear:
                self.m.dof_armature[self.vadr[i]] = vals[i]["armature"] * float(r.get("armature", 1.0))
            self.m.dof_damping[self.vadr[i]] = self.law.kv[i]
            self.m.dof_frictionloss[self.vadr[i]] = self.law.kc[i]
        self.kp, self.kd = self.law.kp.copy(), self.law.kd.copy()
        self.last_tau = np.zeros(len(self.joints))
        self.brake_steps = np.zeros(len(self.joints), dtype=int)      # 끌려가는 쪽 한계에 잘린 단계 수
        self.hold_target = False      # True면 새 목표를 한 주기 동안 잇지 않고 바로 건다(학습 환경과 같게 — sim.walk.policy)

    def cur_target(self):
        return self.target if self.hold_target else super().cur_target()

    def step_policy(self, record=True):
        n = int(round(self.policy_dt / self.dt))
        m, d = self.m, self.d
        gi = self.gi
        law = self.law
        for _ in range(n):
            while self.queue and self.queue[0][0] <= d.time + 1e-12:
                self.prev_target = self.target.copy() if self.interp_from is None else self.cur_target()
                self.target = self.queue.popleft()[1]
                self.interp_from = d.time
            q = d.qpos[self.qadr].copy()
            v = d.qvel[self.vadr].copy()
            goal = self.cur_target()
            qs, vs, gs = q.copy(), v.copy(), goal.copy()
            if len(gi):
                qs[gi], vs[gi], gs[gi] = self.th_s, self.om_s, self.gN * goal[gi]
                if self.bl_output:
                    qs[gi] = q[gi]
            if self.enc_q:
                qs = np.round(qs / self.enc_q) * self.enc_q
            tau, raw, lim = law.torque(gs, qs, vs, self.pwm_frac)
            if record:
                cl = np.abs(raw) > lim + 1e-12
                self.clip_steps += cl
                self.vsat_steps += cl & (lim < 0.5 * self.stall)
                self.brake_steps += cl & (raw * vs < 0)
            if (law.kl != 0).any():
                m.dof_frictionloss[self.vadr] = law.frictionloss(self.last_tau)
            self.last_tau = tau
            ctrl = tau.copy()
            if len(gi):
                dl = self.th_s / self.gN - q[gi]
                b = self.gb / 2
                eng = np.abs(dl) > b
                de = dl - np.clip(dl, -b, b)
                tj = self.gk * de + self.gc * (self.om_s / self.gN - v[gi]) * eng
                ctrl[gi] = tj
                react = tj / (self.gN * self.geff)
                self.om_s += self.dt * (tau[gi] - react) / self.gJ
                self.th_s += self.dt * self.om_s
            d.ctrl[:] = ctrl
            mujoco.mj_step(m, d)
            if self.on_step is not None:
                self.on_step(self)
            if d.nefc:
                limc = (d.efc_type[:d.nefc] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT) & (d.efc_force[:d.nefc] != 0)
                if limc.any():
                    for jid in d.efc_id[:d.nefc][limc]:
                        self.stop_steps[np.nonzero(self.jid == jid)[0]] += 1
            if record:
                im = np.abs(tau) / self.kt
                isup = np.maximum(0.0, im * im * self.R + tau * vs) / self.volts + self.idle
                self.log_tau.append(tau)
                self.log_q.append(q)
                self.log_t.append(d.time)
                self.log_i.append(isup)
        if record:
            self.log_pose.append((d.time, d.qpos.copy()))
        if record and self.cop_log is not None:
            self._log_cop()


class Bench:
    """관절 하나짜리 시험대: 서보 축에 길이 length(m) 팔과 끝 질량 load_mass(kg). 각 0 = 팔 수평(중력이 +각 쪽으로 당긴다).
    법칙은 ServoLaw 그대로. 서보 설정·단위 시험과 5단계 실물 SysID(같은 시험대를 출력해 맞춘다)에 쓴다."""

    def __init__(self, kind="XL430", set_name="spec", volts=None, length=0.10, load_mass=0.2, arm_mass=0.01, dt=0.001, gravity=True,
                 latency_s=0.0, backlash_deg=0.0, policy_hz=50, P=None):
        P = P or walk.robot_params()
        C = walk.cfg()
        self.volts = float(C["robot"]["volts"] if volts is None else volts)
        self.v = kind_values(P, kind, self.volts, set_name)
        self.law = ServoLaw([self.v], spec_exact=set_name == "spec")
        bl = math.radians(backlash_deg)
        xml = BENCH_XML.format(dt=dt, g=-9.81 if gravity else 0.0, armature=1e-6 if bl else self.v["armature"], frictionloss=self.v["kc"],
                               damping=self.v["kv"], length=length, arm_mass=arm_mass, load_mass=load_mass)
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.dt, self.policy_dt, self.latency = dt, 1.0 / policy_hz, latency_s
        self.bl, self.th_s, self.om_s = bl, 0.0, 0.0
        bc = C["servo_model"]["backlash"]
        self.gk, self.gc, self.J = float(bc["k_nm_rad"]), float(bc["c_nms_rad"]), self.v["armature"]
        self.target, self.queue = 0.0, []
        self.pwm = 1.0
        self.log = []                                # (시각, 각, 속도, 토크, 한계)

    def set(self, q=0.0, qd=0.0):
        self.d.qpos[0], self.d.qvel[0] = q, qd
        self.th_s, self.om_s, self.target = q, qd, q
        mujoco.mj_forward(self.m, self.d)

    def command(self, target):
        self.queue.append((self.d.time + self.latency, float(target)))

    def step(self, seconds, ext_torque=0.0):
        d = self.d
        for _ in range(int(round(seconds / self.dt))):
            while self.queue and self.queue[0][0] <= d.time + 1e-12:
                self.target = self.queue.pop(0)[1]
            q, v = float(d.qpos[0]), float(d.qvel[0])
            vs = self.om_s if self.bl else v
            tau, raw, lim = self.law.torque(np.array([self.target]), np.array([q]), np.array([vs]), self.pwm)
            tau = float(tau[0])
            if self.law.kl[0]:
                self.m.dof_frictionloss[0] = float(self.law.frictionloss(np.array([tau]))[0])
            ctrl = tau
            if self.bl:
                dl = self.th_s - q
                b = self.bl / 2
                de = dl - min(max(dl, -b), b)
                ctrl = self.gk * de + (self.gc * (self.om_s - v) if abs(dl) > b else 0.0)
                self.om_s += self.dt * (tau - ctrl) / self.J
                self.th_s += self.dt * self.om_s
            d.ctrl[0] = ctrl
            d.qfrc_applied[0] = ext_torque
            mujoco.mj_step(self.m, d)
            self.log.append((d.time, q, v, tau, float(lim[0])))
        return np.array(self.log)
