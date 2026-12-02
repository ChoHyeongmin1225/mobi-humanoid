"""학습 환경(.venv-rl, mjlab)의 로봇: 학습용 MJCF + W1 서보 법칙을 옮긴 구동기.

설계 코드(cad·sim.stage3)는 들이지 않는다. 값은 table.json(설계 환경에서 python -m sim.walk.rl_model이 만든다)에서만 읽는다.
서보 법칙은 sim/walk/servo.py의 ServoLaw와 같은 식이다(같은 입력에 같은 토크 — sim/walk/rl/check_law.py가 대조한다).
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import mujoco
import torch
from mjlab.actuator.actuator import ActuatorCmd
from mjlab.actuator.pd_actuator import IdealPdActuator, IdealPdActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
MJCF = ROOT / "software" / "sim" / "mjcf"
TABLE = json.loads((HERE / "table.json").read_text(encoding="utf-8"))
JOINTS = tuple(TABLE["joints"])
LEG = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
_POLICY = {f"{s}_{j}" for s in ("l", "r") for j in LEG} | {"l_shoulder_pitch", "r_shoulder_pitch"}
# 정책이 다루는 관절(다리 12 + 어깨 피치 2) — **모델의 관절 순서 그대로** 둔다. mjlab의 관절 행동 항은 이름을 준 순서가 아니라 모델 순서로
# 행동을 건다(find_joints_by_actuator_names — preserve_order가 듣지 않는다). 첫 학습(try1)은 관측은 준 순서, 행동은 모델 순서라 CPU 시뮬에서 걷지 못했다.
POLICY_JOINTS = tuple(j for j in JOINTS if j in _POLICY)
HIP_ROLL = ("l_hip_roll", "r_hip_roll")
BIG = 1.0e6


def zmp_ref() -> dict:
    """조건 B1의 참조 동작 표(sim/walk/rl_ref.py가 만든다): speeds (V,), q (V, N, 관절) rad, stance (V, N, 2), T, phase0, stand (관절)."""
    import numpy as np
    z = np.load(HERE / "zmp_ref.npz")
    assert list(z["joints"]) == list(JOINTS)
    return {k: z[k] for k in z.files}


def servo_torque(params: dict, pos_target, pos, vel):
    """W1 서보 법칙(torch, 모양 (벌, 관절)). params: stiffness, damping, force_limit, cap, w_cap, w_max, tau_wmax, brake, has_brake."""
    raw = params["stiffness"] * (pos_target - pos) - params["damping"] * vel
    w = vel.abs()
    cap = params["cap"]
    line = cap + (params["tau_wmax"] - cap) * (w - params["w_cap"]) / (params["w_max"] - params["w_cap"])
    drive = torch.clamp(torch.minimum(cap, line), min=0.0)
    drive = torch.where(w >= params["w_max"], torch.zeros_like(drive), drive)
    braking = (raw * vel < 0) & (params["has_brake"] > 0.5)
    lim = torch.minimum(torch.where(braking, params["brake"], drive), params["force_limit"])
    return torch.clamp(raw, -lim, lim), lim


@dataclass(kw_only=True)
class ServoActuatorCfg(IdealPdActuatorCfg):
    cap: float                     # 낮은 속도 토크 상한(N·m, 판정 전압)
    w_cap: float                   # 여기까지 상한이 평평(rad/s)
    w_max: float                   # 무부하 속도
    tau_wmax: float                # 무부하 속도에서 남는 토크
    brake: float | None = None     # 끌려갈 때 상한(없으면 밀 때와 같은 식 — 사양서)

    def build(self, entity, target_ids, target_names):
        return ServoActuator(self, entity, target_ids, target_names)


class ServoActuator(IdealPdActuator):
    param_names = ("stiffness", "damping", "force_limit", "cap", "w_cap", "w_max", "tau_wmax", "brake", "has_brake")

    @staticmethod
    def control_law(params: dict, cmd: ActuatorCmd) -> torch.Tensor:
        return servo_torque(params, cmd.position_target, cmd.pos, cmd.vel)[0]

    def initialize(self, mj_model, model, data, device) -> None:
        super().initialize(mj_model, model, data, device)
        shape = (data.nworld, len(self._target_names))
        c = self.cfg
        full = lambda v: torch.full(shape, float(v), dtype=torch.float, device=device)
        self.cap, self.w_cap, self.w_max, self.tau_wmax = full(c.cap), full(c.w_cap), full(c.w_max), full(c.tau_wmax)
        self.brake = full(c.cap if c.brake is None else c.brake)
        self.has_brake = full(0.0 if c.brake is None else 1.0)
        self.nominal = {k: getattr(self, k).clone() for k in ("stiffness", "damping", "cap", "w_cap", "w_max", "tau_wmax", "brake")}

    def randomize(self, env_ids, torque, speed, kd):
        """벌마다 배율(모양 (n, 1) 또는 (n, 관절)): torque = 세기 × 전압 비(토크 값과 P 게인), speed = 속도 × 전압 비, kd = 역기전력 감쇠."""
        n = self.nominal
        for k in ("cap", "tau_wmax", "brake", "stiffness"):
            getattr(self, k)[env_ids] = n[k][env_ids] * torque
        for k in ("w_cap", "w_max"):
            getattr(self, k)[env_ids] = n[k][env_ids] * speed
        self.damping[env_ids] = n["damping"][env_ids] * kd


def actuator_cfgs(option="R3", servo_set="sysid", speed_limit=True, delay=(0, 0), hip_roll_scale=1.0) -> tuple:
    """서보 구성(option)·값 묶음(servo_set)의 구동기 묶음. 같은 값인 관절끼리 한 묶음.
    speed_limit=False(조건 B2): 속도와 상관없이 낮은 속도 상한까지 낸다. delay: 명령 지연(물리 단계 수, 최소·최대).
    hip_roll_scale(가설 H5): 고관절 롤의 토크 한계(낮은 속도 상한·무부하 속도 토크·끌려갈 때 상한·전류 한계)에 곱하는 값."""
    rows = TABLE["options"][option]["sets"][servo_set]
    groups: dict = {}
    for j in JOINTS:
        r = rows[j]
        key = tuple(r[k] for k in ("kp", "kd", "cap", "w_cap", "w_max", "tau_wmax", "brake", "kc", "kv", "armature", "cur_lim")) + (j in HIP_ROLL,)
        groups.setdefault(key, []).append(j)
    out = []
    for (kp, kd, cap, w_cap, w_max, tau_wmax, brake, kc, kv, arm, cur, is_roll), names in groups.items():
        if is_roll and hip_roll_scale != 1.0:
            k = float(hip_roll_scale)
            cap, tau_wmax = cap * k, tau_wmax * k
            brake = None if brake is None else brake * k
            cur = None if cur is None else cur * k
        if not speed_limit:
            w_cap, w_max, tau_wmax, brake = BIG, 2 * BIG, cap, cap
        out.append(ServoActuatorCfg(target_names_expr=tuple(names), stiffness=kp, damping=kd, effort_limit=BIG if cur is None else cur,
                                    cap=cap, w_cap=w_cap, w_max=w_max, tau_wmax=tau_wmax, brake=brake, armature=arm, frictionloss=kc,
                                    viscous_damping=kv, delay_min_lag=delay[0], delay_max_lag=delay[1], delay_hold_prob=1.0))
    return tuple(out)


def robot_cfg(foot="flat", option="R3", servo_set="sysid", speed_limit=True, delay=(0, 0), hip_roll_scale=1.0, leg_margin=0.0) -> EntityCfg:
    """leg_margin(m) > 0: 학습용 모델의 다리 자기충돌 형상(l_col_…·r_col_…)을 면마다 그 절반씩 부풀린다 — 실제 부품이 그 거리만큼 떨어져 있을 때
    부풀린 형상끼리 닿는다(닿으면 self_contact 벌점). 자기 충돌 감시의 여유(목표 자세에서 부품 상자끼리 5 mm)를 지키는 걸음을 배우게 한다(단계 4-1).
    접촉 여유(geom margin)는 학습 엔진(MuJoCo Warp)이 MULTICCD와 같이 쓰지 못해 형상을 키우는 쪽으로 했다. 평가(판정 모델)는 실제 형상 그대로다."""
    path = MJCF / f"robot_walk_{foot}.xml"
    init = EntityCfg.InitialStateCfg(pos=(0.0, 0.0, TABLE["stand_height"] + 0.003), joint_pos=dict(TABLE["default_pose"]), joint_vel={".*": 0.0})

    def spec():
        s = mujoco.MjSpec.from_file(str(path))
        if leg_margin > 0:
            for g in s.geoms:
                if g.name.startswith(("l_col_", "r_col_")):
                    n = {mujoco.mjtGeom.mjGEOM_BOX: 3, mujoco.mjtGeom.mjGEOM_SPHERE: 1}.get(g.type, 2)      # 상자는 반 길이 셋, 원기둥·캡슐은 반지름·반 길이
                    sz = list(g.size)
                    for i in range(n):
                        sz[i] += 0.5 * float(leg_margin)
                    g.size = sz
        return s
    return EntityCfg(init_state=init, spec_fn=spec,
                     articulation=EntityArticulationInfoCfg(actuators=actuator_cfgs(option, servo_set, speed_limit, delay, hip_roll_scale),
                                                            soft_joint_pos_limit_factor=0.95))


def servo_consts(option="R3", servo_set="sysid") -> dict:
    """관절 이름 → 토크 상수 kt, 권선 저항 R, 대기 전류(전기 일률 계산용)."""
    rows = TABLE["options"][option]["sets"][servo_set]
    return {j: (rows[j]["kt"], rows[j]["R"], rows[j]["idle_a"]) for j in JOINTS}
