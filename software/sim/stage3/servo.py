"""단계 3 서보·시뮬 틀(SPEC 10장 액추에이터·주기, 단계 3.1 전압·서보 종류·감속).

서보(관절마다): τ = kp·(목표 − 현재) − kd·속도, |τ| ≤ min(스톨(V) × max(0, 1 − |속도| ÷ 무부하 속도(V)), 전류 제한 토크).
- 전류 제한 토크(SPEC v1.8): XM430을 전류 기반 위치 제어(모드 5)로 돌려 EEPROM 전류 제한으로 묶은 값 — 고관절 롤 1.6, 무릎 XM430 2.0 N·m.
- 스톨·무부하 속도는 기준 전압 v_ref 값을 전압에 비례해 줄인다(단계 3.1 사용자 답 1: 판정은 10.2 V).
- kp = (P 게인 / 128) / PWM 전체 × 스톨(V) ÷ (한 펄스 rad): 위치 오차 → PWM 비율 → 그 전압의 스톨. 서보 종류가 달라도
  같은 비율 게인(Feetech도 같은 0.088° 엔코더라 같은 꼴로 둠 — 실제 게인은 벤치에서 맞춘다).
- kd = 스톨 ÷ 무부하 각속도: 모터 역기전력(전압에 상관없음).
- 감속(단계 3.1 (B)): 서보 출력축을 따로 적분한다. 관절 쪽 = 서보각 ÷ 비, 백래시(데드밴드)와 벨트 강성으로 관절에 토크를
  넘긴다(관절 토크 = 서보 토크 × 비 × 효율). 서보 판정(발열·순간)은 서보 축 토크로 한다.
- 전류: 모터 전류 I = |τ| / kt, 공급 전류 = max(0, I²R + τω) / V + 대기 전류(H 브리지를 손실 없는 변환기로 봄).
목표는 정책 주기(50 Hz)로 바뀌고 지연(latency) 뒤에 서보에 닿는다. 물리는 params stage3.dt.
단계 3.6: Goal PWM 비(pwm_frac — 넘어짐 반사·토크 끔, 쓸 수 있는 토크 = 스톨 × (PWM 비 − |속도| ÷ 무부하 속도)), 물리 단계마다 부르는
on_step(폰 하중·영상), 모델 파일 바꾸기(xml_path 또는 MODEL_OVERRIDE — 1호기 어림 폰·바닥 접촉 모델).
"""
from __future__ import annotations

import math
from collections import deque

import mujoco
import numpy as np

from cad import ROOT
from cad.params import load


MODEL_OVERRIDE: dict = {}      # variant → MJCF 경로(단계 3.6). 비어 있으면 sim/mjcf/robot_stage3_{variant}.xml


def cont_limit(P, kind: str) -> float:
    """연속(10초 RMS) 한도 N·m = 기준 전압 스톨 × actuation.continuous_frac. cont_ref_v가 있으면 그 전압으로 비례 환산한
    스톨을 쓴다(XC430-W240: 12 V 1.9 → 11.1 V 1.76 × 0.2 = 0.35, 사용자 결정)."""
    s = P.actuators[kind]
    ref = float(s.get("cont_ref_v", s.v_ref))
    return float(P.actuation.continuous_frac) * s.stall * ref / s.v_ref


def servo_params(P, kind: str, strength: float = 1.0, kp_scale: float = 1.0, volts: float | None = None) -> dict:
    a = P.actuators
    s = a[kind]
    v = float(P.actuation.judge_voltage if volts is None else volts)
    scale = v / s.v_ref
    stall_v = s.stall * scale                          # 그 전압의 이름값 스톨
    stall = stall_v * strength
    w0 = s.no_load_rpm * 2 * math.pi / 60 * scale
    kp = (a.p_gain / 128) / a.pwm_full * stall / math.radians(a.pulse_deg) * kp_scale
    return {"kind": kind, "stall": stall, "w0": w0, "kp": kp, "kd": s.stall * strength / (s.no_load_rpm * 2 * math.pi / 60),
            "nominal_stall": s.stall, "stall_v": stall_v, "volts": v,
            "peak_lim": P.stage3.peak_frac * stall_v, "rms_lim": cont_limit(P, kind),
            "kt": s.stall / s.stall_a, "R": s.v_ref / s.stall_a, "idle_a": s.idle_a, "armature": s.armature}


XM_MODEL = {"XM430": "XM430-W350-T", "XM430W210": "XM430-W210-T"}   # actuators 이름 → e-manual 모델(actuation.kt_nm_per_a 키)
LOG_COP = False      # 단계 3.4 B: 정책 주기마다 발마다 압력 중심(발끝 쪽 ZMP 여유) 기록 — sim.stage3.gate34가 일꾼 프로세스에서 켠다
ENCODER_DEG = 0.0    # 단계 3.4 D: 출력축 엔코더 양자화(°, X 계열 0.088). 0이면 끔
BACKLASH_DEG = 0.0   # 단계 3.4 D: 서보 안 기어 백래시(°, BACKLASH_JOINTS 관절 — 감속 비 1의 데드밴드). 0이면 끔
BACKLASH_JOINTS = ("ankle_pitch", "knee", "hip_pitch")   # 백래시를 넣을 관절(앞뒤 추정이 기대는 다리 앞뒤 사슬). 발목 롤·팔처럼 가벼운
                                                        # 끝 링크까지 넣으면 명시적 결합(서보 축 따로 적분)이 불안정해 넘어진다 — 3.4 D
BACKLASH_K = 200.0   # 백래시 바깥 기어 강성(N·m/rad) — 위치 제어 강성(kp 약 6)보다 훨씬 굳게 둬 데드밴드만 본다
BACKLASH_C = 0.01


def current_limit_nm(P, joint: str, kind: str) -> float:
    """XM430 전류 제한(EEPROM 38, 전류 기반 위치 제어 모드 5)이 묶는 토크 N·m(SPEC v1.8). 고관절 롤 = actuation.hip_roll_current_limit,
    무릎이 XM430이면 actuation.knee_xm430_current_limit(2.0 N·m 아래). 토크 = 등록값 × 단위 × kt 최댓값. 그 밖은 제한 없음(inf)."""
    a = P.actuation
    model = XM_MODEL.get(kind)
    if model is None:
        return math.inf
    if joint.endswith("hip_roll"):
        reg = a.hip_roll_current_limit.register
    elif joint.endswith("knee"):
        reg = a.knee_xm430_current_limit[model]
    else:
        return math.inf
    return float(reg) * float(a.current_unit_ma) / 1000.0 * max(a.kt_nm_per_a[model])


def option_kinds(P, option: str, joints, override: dict | None = None) -> dict:
    """단계 3.1 안 → 관절마다 서보 종류. override = {관절 끝 이름: 종류}(비교에서 관절별로 고를 때)."""
    o = P.stage3.options[option]
    spec = dict(o.get("servos", {}) or {})
    spec.update(override or {})
    out = {}
    for j in joints:
        k = o.default
        for tail, kind in spec.items():
            if j.endswith(tail):
                k = kind
        out[j] = k
    return out


class Sim:
    """MJCF 하나 + 서보 모델(+감속) + 지연 + 기록."""

    def __init__(self, variant="xl", P=None, rand=None, volts=None, kinds: dict | None = None, gear=None, xml_path=None):
        from sim.stage3.model import servo_kind
        self.P = P = P or load()
        self.variant = variant
        path = xml_path or MODEL_OVERRIDE.get(variant) or ROOT / "software" / "sim" / "mjcf" / f"robot_stage3_{variant}.xml"
        self.m = mujoco.MjModel.from_xml_path(str(path))
        self.d = mujoco.MjData(self.m)
        r = rand or {}
        self.volts = float(P.actuation.judge_voltage if volts is None else volts)
        self.joints = [self.m.actuator(i).name for i in range(self.m.nu)]
        self.qadr = np.array([self.m.jnt_qposadr[self.m.joint(j).id] for j in self.joints])
        self.vadr = np.array([self.m.jnt_dofadr[self.m.joint(j).id] for j in self.joints])
        self.kinds = {j: (kinds or {}).get(j, servo_kind(P, j, variant)) for j in self.joints}
        sp = [servo_params(P, self.kinds[j], r.get("strength", {}).get(j, 1.0), r.get("kp", {}).get(j, 1.0), self.volts)
              for j in self.joints]
        # XM430 전류 제한(SPEC v1.8, 모드 5): 토크 상한 = 전류 제한 토크. 순간 최대 한도도 그 값을 넘지 않는다(제한 = 순간 최대 × 1.25가 여유)
        self.cur_lim = np.array([current_limit_nm(P, j, self.kinds[j]) for j in self.joints])
        for i, s_ in enumerate(sp):
            s_["cur_lim"] = float(self.cur_lim[i])
            s_["peak_lim"] = min(s_["peak_lim"], float(self.cur_lim[i]))
        self.sp = sp
        self.kp = np.array([s["kp"] for s in sp])
        self.kd = np.array([s["kd"] for s in sp])
        self.stall = np.array([s["stall"] for s in sp])
        self.w0 = np.array([s["w0"] for s in sp])
        self.kt = np.array([s["kt"] for s in sp])
        self.R = np.array([s["R"] for s in sp])
        self.idle = np.array([s["idle_a"] for s in sp])
        # 실행 때 서보 종류의 회전자 관성(같은 MJCF 질량에 다른 서보를 끼울 때)
        for i in range(len(self.joints)):
            self.m.dof_armature[self.vadr[i]] = sp[i]["armature"]
        self.bl_output = False
        if BACKLASH_DEG and not gear:             # 단계 3.4 D: 서보 안 기어 백래시(엔코더는 출력축 — P항은 출력각)
            gear = {"joints": [j for j in self.joints if j.endswith(tuple(BACKLASH_JOINTS))], "ratio": 1.0, "eff": 1.0, "backlash_deg": float(BACKLASH_DEG),
                    "k_nm_rad": BACKLASH_K, "c_nms_rad": BACKLASH_C}
            self.bl_output = True
        self.enc_q = math.radians(ENCODER_DEG) if ENCODER_DEG else 0.0
        # 감속: {관절 번호: (비, 효율, 백래시 rad, 강성, 감쇠)}
        self.gear = {}
        if gear:
            for i, j in enumerate(self.joints):
                if any(j.endswith(t) for t in gear["joints"]):
                    self.gear[i] = (float(gear["ratio"]), float(gear["eff"]), math.radians(gear["backlash_deg"]),
                                    float(gear["k_nm_rad"]), float(gear["c_nms_rad"]))
                    self.m.dof_armature[self.vadr[i]] = 1e-5                 # 서보 회전자는 서보 축에서 따로 적분
                    self.m.actuator_ctrlrange[i] = [-10.0, 10.0]
        self.gi = np.array(sorted(self.gear), dtype=int)
        self.gN = np.array([self.gear[i][0] for i in self.gi])
        self.geff = np.array([self.gear[i][1] for i in self.gi])
        self.gb = np.array([self.gear[i][2] for i in self.gi])
        self.gk = np.array([self.gear[i][3] for i in self.gi])
        self.gc = np.array([self.gear[i][4] for i in self.gi])
        self.gJ = np.array([sp[i]["armature"] for i in self.gi])
        self.th_s = np.zeros(len(self.gi))                   # 서보 출력축 각(rad, 서보 쪽)
        self.om_s = np.zeros(len(self.gi))
        # 명령 범위(펌웨어가 자르는 범위) = params joint_ranges. MJCF 한계는 그 바깥 5°의 기구 정지턱
        self.lo = np.array([math.radians(P.joint_ranges[j][0]) for j in self.joints])
        self.hi = np.array([math.radians(P.joint_ranges[j][1]) for j in self.joints])
        self.jid = np.array([self.m.joint(j).id for j in self.joints])
        self.stop_steps = np.zeros(len(self.joints), dtype=int)    # 정지턱(한계 구속)에 힘이 걸린 물리 단계 수
        self.clip_steps = np.zeros(len(self.joints), dtype=int)    # 토크가 한계에 잘린 단계 수
        self.vsat_steps = np.zeros(len(self.joints), dtype=int)    # 그중 속도 때문에 쓸 수 있는 토크가 스톨의 절반 아래인 단계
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
        if "com_mm" in r:                         # 전신 무게중심 치우침(SPEC 10장 ±5 mm): 몸통 질량 중심을 전체/몸통 질량 비만큼 옮긴다
            b = self.m.body("base_link").id
            self.m.body_ipos[b] += np.asarray(r["com_mm"]) / 1000.0 * self.m.body_subtreemass[b] / self.m.body_mass[b]
        self.pwm_frac = np.ones(len(self.joints))           # Goal PWM ÷ PWM 한도(1 = 보통, 100/885 = 넘어짐 반사, 0 = 토크 끔)
        self.on_step = None                                 # 물리 단계마다 on_step(sim)
        self.target = np.zeros(len(self.joints))
        self.prev_target = None
        self.interp_from = None
        self.queue = deque()
        self.log_tau, self.log_q, self.log_t, self.log_i = [], [], [], []
        self.log_pose = []                                  # 정책 주기마다 (시간, qpos 전체) — 그림용
        self.cop_log = [] if LOG_COP else None
        if self.cop_log is not None:
            m = self.m
            from sim.stage3.model import sole_ids
            self.sole = {s: m.geom(f"{s}_foot__sole").id for s in ("l", "r")}           # 앞 큰 판(발끝 x)
            self.sole_all = {s: sole_ids(m, s) for s in ("l", "r")}                      # v0.14 + 뒤꿈치 홈 바깥 띠
            self.sole_body = {s: int(m.geom_bodyid[g]) for s, g in self.sole.items()}
            self.toe_x = {s: float(m.geom_pos[g][0] + m.geom_size[g][0]) for s, g in self.sole.items()}
            self.floor_id = m.geom("floor").id
            self.mg = float(m.body_subtreemass[1]) * 9.81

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
        d.qpos[2] -= z
        mujoco.mj_forward(m, d)
        self.target = np.array([math.radians(angles_deg.get(j, 0.0)) for j in self.joints])
        if len(self.gi):
            self.th_s = self.gN * d.qpos[self.qadr[self.gi]]
            self.om_s[:] = 0.0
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

    def joint_angles(self):
        """제어기가 읽는 관절각(rad) — 감속 관절은 서보 엔코더 ÷ 비(백래시를 모른다)."""
        q = self.d.qpos[self.qadr].copy()
        if len(self.gi) and not self.bl_output:
            q[self.gi] = self.th_s / self.gN
        if self.enc_q:
            q = np.round(q / self.enc_q) * self.enc_q
        return q

    # ---------------------------------------------------------------- 진행
    def command(self, angles_deg: dict):
        """정책 출력(관절 deg) — 범위로 자른 뒤 지연 큐에."""
        tgt = self.target.copy() if not self.queue else self.queue[-1][1].copy()
        for i, j in enumerate(self.joints):
            if j in angles_deg:
                tgt[i] = math.radians(angles_deg[j])
        tgt = np.clip(tgt, self.lo, self.hi)
        self.queue.append((self.d.time + self.latency, tgt))

    def step_policy(self, record=True):
        """정책 한 주기만큼 물리를 돌린다. 서보 목표는 직전 목표에서 새 목표까지 한 주기 동안 직선으로 옮긴다."""
        n = int(round(self.policy_dt / self.dt))
        m, d = self.m, self.d
        gi = self.gi
        for _ in range(n):
            while self.queue and self.queue[0][0] <= d.time + 1e-12:
                self.prev_target = self.target.copy() if self.interp_from is None else self.cur_target()
                self.target = self.queue.popleft()[1]
                self.interp_from = d.time
            q = d.qpos[self.qadr].copy()
            v = d.qvel[self.vadr].copy()
            goal = self.cur_target()
            qs, vs, gs = q.copy(), v.copy(), goal.copy()        # 서보 쪽 각·속도·목표
            if len(gi):
                qs[gi], vs[gi], gs[gi] = self.th_s, self.om_s, self.gN * goal[gi]
                if self.bl_output:
                    qs[gi] = q[gi]                     # 엔코더는 출력축(백래시 바깥). 역기전력·속도 한계는 모터 쪽 속도
            if self.enc_q:
                qs = np.round(qs / self.enc_q) * self.enc_q
            lim = np.minimum(self.stall * np.maximum(0.0, self.pwm_frac - np.abs(vs) / self.w0), self.cur_lim)
            raw = self.kp * (gs - qs) - self.kd * vs
            tau = np.clip(raw, -lim, lim)
            if record:
                cl = np.abs(raw) > lim + 1e-12
                self.clip_steps += cl
                self.vsat_steps += cl & (lim < 0.5 * self.stall)
            ctrl = tau.copy()
            if len(gi):
                # 벨트: 관절 쪽 처짐 = 서보각/비 − 관절각, 백래시 안에서는 힘이 없다
                dl = self.th_s / self.gN - q[gi]
                b = self.gb / 2
                eng = np.abs(dl) > b
                de = dl - np.clip(dl, -b, b)
                tj = self.gk * de + self.gc * (self.om_s / self.gN - v[gi]) * eng
                ctrl[gi] = tj
                react = tj / (self.gN * self.geff)                     # 서보 축이 느끼는 반작용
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

    def _log_cop(self):
        """발마다 바닥 접촉 수직력과 압력 중심(발 좌표 x) → (시각, 왼발 하중/mg, 왼발 발끝 여유 mm, 오른발 …)."""
        m, d = self.m, self.d
        f6 = np.zeros(6)
        acc = {s: [0.0, 0.0] for s in ("l", "r")}
        for i in range(d.ncon):
            c = d.contact[i]
            if self.floor_id not in (c.geom1, c.geom2):
                continue
            for s, gs in self.sole_all.items():
                if c.geom1 in gs or c.geom2 in gs:
                    mujoco.mj_contactForce(m, d, i, f6)
                    b = self.sole_body[s]
                    x = float((d.xmat[b].reshape(3, 3).T @ (c.pos - d.xpos[b]))[0])
                    acc[s][0] += f6[0]
                    acc[s][1] += f6[0] * x
        row = [float(d.time)]
        for s in ("l", "r"):
            fz, mx = acc[s]
            row += [fz / self.mg, (self.toe_x[s] - mx / fz) * 1000.0 if fz > 1e-6 else math.nan]
        self.cop_log.append(row)

    def toe_margin(self, load_frac=0.3):
        """발끝 쪽 ZMP 여유 mm: 발마다 무게의 load_frac 넘게 실린 순간의 압력 중심 → 발바닥 앞 끝. {min, p5} 또는 None."""
        if not self.cop_log:
            return None
        a = np.array(self.cop_log)
        vals = np.concatenate([a[a[:, k] > load_frac, k + 1] for k in (1, 3)])
        vals = vals[~np.isnan(vals)]
        if not len(vals):
            return None
        return {"min": round(float(vals.min()), 1), "p5": round(float(np.percentile(vals, 5)), 1)}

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

    def currents(self):
        return np.array(self.log_i)


def gate_stats(t, tau, window_s, joints, sp):
    """관절마다 순간 최대 |τ|와 10초 창 RMS 최대(시나리오가 창보다 짧으면 전체 RMS)."""
    out = {}
    if np.ndim(tau) < 2 or len(tau) == 0:                 # 기록이 시작되기 전에 넘어진 실행(기록 0줄) — 값을 낼 수 없으니 한도를 넘은 것으로 적는다
        return {j: {"peak": math.inf, "rms": math.inf, "kind": sp[i]["kind"], "stall": sp[i]["nominal_stall"],
                    "peak_lim": sp[i]["peak_lim"], "rms_lim": sp[i]["rms_lim"]} for i, j in enumerate(joints)}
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
        out[j] = {"peak": peak, "rms": rms, "kind": sp[i]["kind"], "stall": sp[i]["nominal_stall"],
                  "peak_lim": sp[i]["peak_lim"], "rms_lim": sp[i]["rms_lim"]}
    return out


def window_rms(x, dt, window_s):
    """1차원 신호의 window_s 창 RMS 최대(짧으면 전체)."""
    w = max(1, int(round(window_s / dt)))
    sq = np.concatenate([[0.0], np.cumsum(np.asarray(x, float) ** 2)])
    if len(x) >= w:
        return float(np.sqrt(np.max(sq[w:] - sq[:-w]) / w))
    return float(np.sqrt(sq[-1] / max(len(x), 1)))
