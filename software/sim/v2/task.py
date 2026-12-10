"""v2 크기 정하기의 걷기 학습 환경(mjlab — .venv-rl). 모든 후보 몸에 같은 조건을 건다.

mjlab의 속도 추종 작업(make_velocity_env_cfg, 평지)에서 시작해 이 크기의 로봇에 맞춘다.
- 물리 5 ms, 정책 50 Hz. 관측(행위자): 자이로, 중력 방향, 관절 각·속도, 지난 행동, 명령 — microban이 공개한 정책과 같은 구성이다.
- 행동: 다리 12 + 팔 6 관절의 위치 목표(서기 자세 + 행동 × action_scale). 목은 서기 자세를 지킨다.
- 서보: 무른 위치 제어 + 전압 한계(토크–속도 직선) + 토크 상한 + 명령 지연. 벌마다 배터리 전압·관절 마찰·회전자 관성·질량·무게중심·발 마찰을 흔든다.
- 밀기: 몇 초마다 몸 전체 속도에 ±v m/s(수평)를 더한다.
- 보상·명령·교육 과정의 값은 같은 급의 작은 이족 로봇(Pollen Robotics Microduck, 800 g · XL330 — microduck_rl, Apache-2.0)이 mjlab 속도 추종 작업에
  맞춰 둔 값을 따랐다: 발 떼기(air_time 0.125~0.3 s), 발 드는 높이 20 mm, 몸 세우기 2.0, 행동 변화율 벌점을 1,500번에 걸쳐 키우기, 서 있으라는 명령의
  비율을 2,000번에 걸쳐 2% → 25%로. 시험 학습(2026-12-09)에서 mjlab 기본값으로는 600번 안에 발을 떼지 못하고 서 있기만 했다.
값은 sizing.yaml의 control · train에 있다.

본 학습(단계 E — skeleton.sizing("e"), stage_e.yaml)에서 달라지는 것:
- 정책은 다리 12관절만 다룬다. 팔 · 목은 '몸짓'(GestureCommand)이 움직인다 — 학습 중에는 무작위 몸짓을 겪게 하고, 정책은 그 목표를 관측으로 받는다.
  소셜 로봇은 서서 · 걸으면서 팔과 머리로 몸짓을 한다. 팔까지 정책이 붙들면 몸짓과 같이 쓸 수 없다.
- 서보: 부하에 비례하는 기어 마찰(ServoPositionAction) — 관절의 마른 마찰(frictionloss)을 물리 단계마다 '기본 + 계수 × |모터 토크|'로 다시 쓴다
  (공개된 HD-1910 측정 맞춤값: 짐을 들어 올릴 때 모터 토크가 짐보다 24~53% 더 든다). 위치 제어의 세기는 실물 펌웨어의 P 값으로 낼 수 있는 값으로(다리 5, 팔 · 목 16).
- 속도 추종 보상의 폭을 학습이 진행되면서 좁힌다(느린 명령도 따라가게), 발 드는 높이 벌점을 키운다, 머리(폰) 질량을 넓게 흔든다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import torch
from mjlab.actuator.dc_actuator import DcMotorActuator, DcMotorActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.envs import mdp as envs_mdp
from mjlab.envs.mdp import dr
from mjlab.envs.mdp.actions import JointPositionAction, JointPositionActionCfg
from mjlab.managers.command_manager import CommandTerm, CommandTermCfg
from mjlab.managers.curriculum_manager import CurriculumTermCfg
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.sensor import ContactMatch, ContactSensorCfg, ObjRef, RingPatternCfg, TerrainHeightSensorCfg
from mjlab.tasks.velocity import mdp
from mjlab.tasks.velocity.mdp import UniformVelocityCommandCfg
from mjlab.tasks.velocity.velocity_env_cfg import make_velocity_env_cfg
from mjlab.utils.noise import UniformNoiseCfg as Unoise

from sim.v2 import skeleton as sk

FOOT_SITES = ("l_foot_site", "r_foot_site")
FOOT_GEOMS = (r"^[lr]_foot_plate$",)


LEG_JOINTS = r"^[lr]_(" + "|".join(sk.LEG) + r")$"


def policy_joints(name: str, Y: dict | None = None) -> tuple:
    """정책이 다루는 관절 — 모델의 관절 순서 그대로(mjlab의 행동 항이 모델 순서로 건다). 단계 B: 다리 + 팔. 본 학습(task.arms = gesture): 다리만."""
    Y = Y or sk.sizing()
    js = sk.joints(sk.links(name, Y))
    if Y.get("task", {}).get("arms") == "gesture":
        return tuple(j for j in js if j.split("_", 1)[-1] in sk.LEG)
    return tuple(j for j in js if not j.startswith("neck"))


def gesture_joints(name: str, Y: dict | None = None) -> tuple:
    """몸짓이 움직이는 관절(정책이 다루지 않는 팔 · 목)."""
    Y = Y or sk.sizing()
    pj = set(policy_joints(name, Y))
    return tuple(j for j in sk.joints(sk.links(name, Y)) if j not in pj)


# ---------------------------------------------------------------- 서보: 부하에 비례하는 기어 마찰
@dataclass(kw_only=True)
class ServoPositionActionCfg(JointPositionActionCfg):
    friction: dict | None = None      # {base, stribeck, load, load_stribeck, w_stribeck, alpha} — stage_e.yaml servo_model.friction
    load_scale: tuple = (1.0, 1.0)    # 벌마다 부하 비례 몫에 곱하는 배율의 범위

    def build(self, env):
        return ServoPositionAction(self, env)


class ServoPositionAction(JointPositionAction):
    """관절 위치 목표(다리) + 로봇 모든 관절의 마른 마찰을 물리 단계마다 다시 쓴다: 마찰 = 기본 × s(ω) + 배율 × c(ω) × |모터 토크|.

    서보 기어의 마찰은 걸린 힘에 비례한다(Rhoban BAM m6 맞춤). 짐 τ를 일정한 속도로 들어 올릴 때 모터 토크는 τ ÷ (1 − c), 내릴 때는 τ ÷ (1 + c)이고,
    멈춰 있을 때는 ±c × τ만큼의 힘 차이를 마찰이 버틴다(c = 0.23, 느릴 때 0.43까지). MuJoCo의 frictionloss(구속으로 푸는 마른 마찰)에 그 크기를 넣으면
    세 경우가 모두 그렇게 나온다. 모터 토크는 바로 앞 물리 단계의 값(5 ms 전)이다. 기본 몫은 벌마다 흔든 값(dr.joint_friction)을 그대로 쓴다.
    """

    def __init__(self, cfg: ServoPositionActionCfg, env):
        super().__init__(cfg=cfg, env=env)
        F = cfg.friction
        self._dof = self._entity.indexing.joint_v_adr.to(self.device)             # 로봇 관절의 자유도 자리
        self._f = {k: float(F[k]) for k in ("base", "stribeck", "load", "load_stribeck", "w_stribeck", "alpha")}
        self._base = None                                                         # 벌마다 흔든 기본 마찰(처음 부를 때 읽는다 — 시작 사건이 끝난 뒤)
        self._unit = torch.rand(self.num_envs, 1, device=self.device)             # 벌마다의 자리(0~1) — 배율 = 범위의 아래 + 자리 × 폭
        self.load_range = tuple(float(x) for x in cfg.load_scale)                 # 교육 과정(load_friction)이 바꾼다

    def apply_actions(self) -> None:
        super().apply_actions()
        fl = self._env.sim.model.dof_frictionloss
        if self._base is None:
            self._base = fl[:, self._dof].clone()
        d, f = self._entity.data, self._f
        e = torch.exp(-(d.joint_vel.abs() / f["w_stribeck"]) ** f["alpha"])          # 느릴 때 1, 빠를 때 0
        still = (f["base"] + f["stribeck"] * e) / (f["base"] + f["stribeck"])        # 기본 몫: 멈춰 있을 때의 값(= 벌마다 흔든 기본값)에 대한 비
        scale = self.load_range[0] + self._unit * (self.load_range[1] - self.load_range[0])
        fl[:, self._dof] = self._base * still + scale * (f["load"] + f["load_stribeck"] * e) * d.qfrc_actuator.abs()


def servo_values(name: str, Y: dict) -> dict:
    S = sk.servo_of(name, Y)
    V = Y["battery"]["volts"]
    lim = S["torque_limit"]
    return {"kp": lim / Y["control"]["err_at_limit"], "kd": S["kt"] * S["ke"] / S["R"], "limit": lim, "stall": S["kt"] * V / S["R"], "w0": V / S["ke"],
            "armature": S["armature"], "friction": S["friction"], "volts": V}


def robot_cfg(name: str, Y: dict | None = None, delay: bool = True) -> EntityCfg:
    Y = Y or sk.sizing()
    xml, st = sk.model_xml(name, Y)
    s = servo_values(name, Y)
    lag = Y["control"]["lag_steps"] if delay else (0, 0)
    common = dict(target_names_expr=(".*",), stiffness=s["kp"], damping=s["kd"], effort_limit=s["limit"], saturation_effort=s["stall"], velocity_limit=s["w0"],
                  armature=s["armature"], frictionloss=s["friction"], delay_min_lag=int(lag[0]), delay_max_lag=int(lag[1]), delay_hold_prob=1.0)
    soft = Y["control"].get("gesture_err_at_limit")
    if soft:                                                   # 본 학습: 팔 · 목(몸짓)은 더 세게 잡는다(실물 펌웨어에서 그 서보들의 P 값을 높인다)
        legs = DcMotorActuatorCfg(**{**common, "target_names_expr": (LEG_JOINTS,)})
        rest = DcMotorActuatorCfg(**{**common, "target_names_expr": (r"^(?![lr]_(" + "|".join(sk.LEG) + r")$).*",), "stiffness": s["limit"] / soft})
        acts = (legs, rest)
    else:
        acts = (DcMotorActuatorCfg(**common),)
    pose = {j: float(st["joint_pos"].get(j, 0.0)) for j in sk.joints(sk.links(name, Y))}
    init = EntityCfg.InitialStateCfg(pos=(0.0, 0.0, st["base_z"] + 0.002), joint_pos=pose, joint_vel={".*": 0.0})
    return EntityCfg(init_state=init, spec_fn=lambda: mujoco.MjSpec.from_string(xml),
                     articulation=EntityArticulationInfoCfg(actuators=acts, soft_joint_pos_limit_factor=0.95))


# ---------------------------------------------------------------- 사건
def hold_default_targets(env, env_ids) -> None:
    """다시 시작할 때 모든 관절의 위치 목표를 서기 자세로 둔다 — 정책이 다루지 않는 목 관절이 그 목표를 지킨다."""
    a = env.scene["robot"]
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    a.set_joint_position_target(a.data.default_joint_pos[env_ids], env_ids=env_ids)


def randomize_servo(env, env_ids, volts: tuple, nominal: float, lag: tuple, gain: bool = False, spread: dict | None = None) -> None:
    """벌마다 배터리 전압(스톨 토크와 무부하 속도가 전압에 비례)과 명령 지연(물리 단계 수)을 새로 뽑는다.

    gain: 위치 제어의 세기도 전압에 비례하게(실물 서보는 오차에 비례하는 듀티를 낸다 — 같은 듀티라도 전압이 높으면 토크가 크다. 본 학습).
    spread: 서보 모델이 틀렸을 때의 대비 — {"kp": [아래, 위], "torque": [..], "speed": [..]}의 배율을 벌마다 뽑아 위치 제어 세기 · 토크(스톨과 상한) · 무부하 속도에 곱한다
    (전압과 따로. 한 로봇의 모든 서보에 같은 배율 — 모델의 치우친 오차를 흉내 낸다).
    """
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    n = len(env_ids)
    k = (torch.rand(n, device=env.device) * (volts[1] - volts[0]) + volts[0]) / nominal
    lags = torch.randint(int(lag[0]), int(lag[1]) + 1, (n,), device=env.device)
    draw = lambda key: (torch.rand(n, device=env.device) * (spread[key][1] - spread[key][0]) + spread[key][0]) if (spread and spread.get(key)) else torch.ones(n, device=env.device)
    kk, kt, kw = draw("kp"), draw("torque"), draw("speed")
    for a in env.scene["robot"].actuators:
        if not isinstance(a, DcMotorActuator):
            continue
        if not hasattr(a, "_nominal_dc"):
            a._nominal_dc = (a.saturation_effort.clone(), a.velocity_limit_motor.clone())
        a.saturation_effort[env_ids] = a._nominal_dc[0][env_ids] * (k * kt)[:, None]
        a.velocity_limit_motor[env_ids] = a._nominal_dc[1][env_ids] * (k * kw)[:, None]
        if spread:
            a.force_limit[env_ids] = a.default_force_limit[env_ids] * kt[:, None]
        if a.has_delay:
            a.set_lags(lags, env_ids)
        if gain:
            if not hasattr(a, "_nominal_kp"):
                a._nominal_kp = a.stiffness.clone()
            a.stiffness[env_ids] = a._nominal_kp[env_ids] * (k * kk)[:, None]


def kick(env, env_ids, v: float, w: float = 0.0) -> None:
    """평가용 밀기: 몸 전체 속도에 크기 v m/s(수평, 방향은 벌마다 무작위)를 더한다. 학습의 밀기는 mjlab의 push_by_setting_velocity다."""
    a = env.scene["robot"]
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    vel = a.data.root_link_vel_w[env_ids].clone()
    th = torch.rand(len(env_ids), device=env.device) * 2 * math.pi
    vel[:, 0] += v * torch.cos(th)
    vel[:, 1] += v * torch.sin(th)
    if w:
        vel[:, 3:5] += (torch.rand(len(env_ids), 2, device=env.device) * 2 - 1) * w
    a.write_root_link_velocity_to_sim(vel, env_ids=env_ids)


def track_std(env, env_ids, stages: list) -> dict:
    """교육 과정: 속도 추종 보상의 폭을 학습 걸음 수에 따라 좁힌다. 처음부터 좁으면 걸음을 떼기 전에는 보상이 0에 가까워 배우지 못하고,
    끝까지 넓으면 느린 명령(0.1 m/s)에 서 있기만 해도 보상의 90%를 받는다."""
    lin, ang = (env.reward_manager.get_term_cfg(k) for k in ("track_linear_velocity", "track_angular_velocity"))
    for st in stages:
        if env.common_step_counter >= st["step"]:
            lin.params["std"], ang.params["std"] = st["lin"], st["ang"]
    return {"lin_std": torch.tensor(lin.params["std"]), "ang_std": torch.tensor(ang.params["std"])}


# ---------------------------------------------------------------- 몸짓(팔 · 목)
@dataclass(kw_only=True)
class GestureCommandCfg(CommandTermCfg):
    entity_name: str = "robot"
    joint_names: tuple = ()
    still: float = 1.0            # 서기 자세 그대로 두는 비율
    small: float = 0.0            # 작은 몸짓의 비율(나머지는 범위 전체)
    small_span: float = 0.3       # 작은 몸짓: 서기 자세에서 범위의 이 비율 안
    rate: tuple = (1.0, 4.0)      # 몸짓 속도(rad/s)
    margin: float = 0.087         # 관절 범위 끝에서 남기는 여유(rad)

    def build(self, env):
        return GestureCommand(self, env)


class GestureCommand(CommandTerm):
    """팔 · 목의 몸짓: 벌마다 목표 자세를 뽑고(resampling_time_range마다) 정해진 속도로 따라가며, 그 관절들의 위치 목표를 직접 쓴다.

    정책이 다루지 않는 관절이라 행동 항은 건드리지 않는다. command = 지금 내는 목표(서기 자세 기준, rad) — 정책이 관측으로 받는다(실물에서는 폰 앱이 낸 몸짓 목표).
    """

    def __init__(self, cfg: GestureCommandCfg, env):
        super().__init__(cfg, env)
        self.robot = env.scene[cfg.entity_name]
        names = list(self.robot.joint_names)
        self.ids = torch.tensor([names.index(j) for j in cfg.joint_names], device=self.device, dtype=torch.long)
        self.default = self.robot.data.default_joint_pos[:, self.ids].clone()
        lim = self.robot.data.soft_joint_pos_limits[:, self.ids]
        self.lo = torch.minimum(lim[..., 0] + cfg.margin, self.default)          # 서기 자세는 늘 범위 안에 둔다
        self.hi = torch.maximum(lim[..., 1] - cfg.margin, self.default)
        self.goal = self.default.clone()
        self.cur = self.default.clone()
        self.rate = torch.full((self.num_envs, 1), float(cfg.rate[0]), device=self.device)
        self.metrics["gesture_offset"] = torch.zeros(self.num_envs, device=self.device)

    @property
    def command(self) -> torch.Tensor:
        return self.cur - self.default

    def reset(self, env_ids):
        self.cur[env_ids] = self.default[env_ids]                                # 다시 시작하면 서기 자세에서
        return super().reset(env_ids)

    def _update_metrics(self) -> None:
        self.metrics["gesture_offset"] = (self.cur - self.default).abs().mean(dim=1)

    def _resample_command(self, env_ids: torch.Tensor) -> None:
        c, n = self.cfg, len(env_ids)
        lo, hi, d = self.lo[env_ids], self.hi[env_ids], self.default[env_ids]
        full = lo + torch.rand_like(lo) * (hi - lo)
        small = torch.clamp(d + (torch.rand_like(lo) * 2 - 1) * c.small_span * (hi - lo) / 2, lo, hi)
        u = torch.rand(n, 1, device=self.device)
        self.goal[env_ids] = torch.where(u < c.still, d, torch.where(u < c.still + c.small, small, full))
        self.rate[env_ids, 0] = torch.rand(n, device=self.device) * (c.rate[1] - c.rate[0]) + c.rate[0]

    def _update_command(self, env_ids: torch.Tensor | None) -> None:
        if env_ids is None:                                                      # 걸음마다: 목표 쪽으로 정해진 속도만큼
            step = self.rate * self._env.step_dt
            self.cur += torch.clamp(self.goal - self.cur, -step, step)
        self.robot.set_joint_position_target(self.cur, joint_ids=self.ids)


def load_friction(env, env_ids, action_name: str, stages: list) -> dict:
    """교육 과정: 부하에 비례하는 서보 마찰의 배율 범위를 학습 걸음 수에 따라 키운다. 처음부터 다 넣으면 탐색 잡음이 관절을 움직이지 못해(마찰이 버틴다)
    발을 떼는 것을 좀처럼 찾지 못했다(시험 학습 e0 · e1 · e2)."""
    term = env.action_manager.get_term(action_name)
    for st in stages:
        if env.common_step_counter >= st["step"]:
            term.load_range = (st["lo"], st["hi"])
    return {"load_scale_hi": torch.tensor(term.load_range[1])}


def _imu_err(env) -> tuple:
    """벌마다의 IMU 오차(달린 각의 회전 행렬 · 자이로 치우침) — 아직 없으면 오차 0으로 만든다."""
    if not hasattr(env, "_imu_R"):
        env._imu_R = torch.eye(3, device=env.device).repeat(env.num_envs, 1, 1)
        env._imu_b = torch.zeros(env.num_envs, 3, device=env.device)
    return env._imu_R, env._imu_b


def imu_error(env, env_ids, tilt: float, gyro_bias: float) -> None:
    """IMU가 몸통에 기울어 달린 각(앞뒤 · 좌우 · 돌림 — 각각 ±tilt rad)과 자이로의 치우침(±gyro_bias rad/s)을 다시 시작하는 벌마다 새로 뽑는다.

    실물의 IMU는 보드 · 받침의 공차와 가속도계 영점 오차만큼 기울어 읽는다(보정한 뒤에도 1~2°). 학습에서 흔들지 않은 시험 정책은 4° 기울면 0.3 m/s 밀림에 9~22% 넘어졌다(sim.v2.sensitivity).
    읽는 값 = R · 참값(+ 치우침), R = Ry(앞뒤) · Rx(좌우) · Rz(돌림) — sim.v2.cpu_walk의 imu_tilt_deg와 같은 식.
    """
    R, b = _imu_err(env)
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    n = len(env_ids)
    a = (torch.rand(n, 3, device=env.device) * 2 - 1) * tilt
    c, sn = torch.cos(a), torch.sin(a)
    one, zero = torch.ones(n, device=env.device), torch.zeros(n, device=env.device)
    Ry = torch.stack([c[:, 0], zero, sn[:, 0], zero, one, zero, -sn[:, 0], zero, c[:, 0]], dim=1).reshape(n, 3, 3)
    Rx = torch.stack([one, zero, zero, zero, c[:, 1], -sn[:, 1], zero, sn[:, 1], c[:, 1]], dim=1).reshape(n, 3, 3)
    Rz = torch.stack([c[:, 2], -sn[:, 2], zero, sn[:, 2], c[:, 2], zero, zero, zero, one], dim=1).reshape(n, 3, 3)
    R[env_ids] = Ry @ Rx @ Rz
    b[env_ids] = (torch.rand(n, 3, device=env.device) * 2 - 1) * gyro_bias


def imu_gyro(env, sensor_name: str) -> torch.Tensor:
    """보드가 읽는 각속도: 기울어 달린 IMU의 축으로 + 치우침."""
    R, b = _imu_err(env)
    return torch.einsum("nij,nj->ni", R, mdp.builtin_sensor(env, sensor_name)) + b


def imu_gravity(env) -> torch.Tensor:
    """보드가 읽는 중력 방향: 기울어 달린 IMU의 축으로."""
    R, _b = _imu_err(env)
    return torch.einsum("nij,nj->ni", R, mdp.projected_gravity(env))


def gesture_mix(env, env_ids, command_name: str, stages: list) -> dict:
    """교육 과정: 몸짓의 섞임(가만히 · 작은 몸짓의 비율)을 학습 걸음 수에 따라 바꾼다. 처음에는 팔 · 목을 가만히 두고 걸음을 먼저 배우게 한다 —
    처음부터 몸짓을 겪게 하니 2,000번이 지나도 발을 떼지 않았다(시험 학습 e0: 탐색 잡음이 일찍 줄어 서 있기만 배웠다)."""
    cfg = env.command_manager.get_term(command_name).cfg
    for st in stages:
        if env.common_step_counter >= st["step"]:
            cfg.still, cfg.small = st["still"], st["small"]
    return {"still": torch.tensor(cfg.still)}


def standing_envs(env, env_ids, command_name: str, stages: list) -> dict:
    """교육 과정: 서 있으라는 명령(속도 0)을 받는 벌의 비율을 학습 걸음 수에 따라 올린다. 처음부터 높으면 서 있기만 배운다."""
    cfg = env.command_manager.get_term(command_name).cfg
    for st in stages:
        if env.common_step_counter >= st["step"]:
            cfg.rel_standing_envs = st["value"]
    return {"rel_standing_envs": torch.tensor(cfg.rel_standing_envs)}


# ---------------------------------------------------------------- 환경
def make_env_cfg(name: str, num_envs: int = 4096, play: bool = False, command=None, push: bool = True, Y: dict | None = None, gesture: bool | None = None):
    """play: 관측 잡음·밀기 없이(평가 — 벌마다 흔드는 값은 그대로 둔다). command = (vx, vy, wz)를 주면 그 명령만 낸다.

    gesture(본 학습의 몸짓): None이면 학습 때는 켜고 평가(play) 때는 끈다(팔 · 목이 서기 자세). True · False로 정해 줄 수 있다.
    """
    Y = Y or sk.sizing()
    T = Y["train"]
    K = Y.get("task", {})
    legs_only = K.get("arms") == "gesture"
    cfg = make_velocity_env_cfg()
    # ---- 물리(평지)
    cfg.sim.mujoco.timestep = 0.005
    cfg.decimation = int(round(1.0 / Y["control"]["policy_hz"] / 0.005))
    cfg.sim.njmax, cfg.sim.nconmax = 300, None
    cfg.sim.mujoco.ccd_iterations = 50
    cfg.sim.contact_sensor_maxmatch = 64
    cfg.episode_length_s = T["episode_s"]
    cfg.scene.num_envs = num_envs
    cfg.scene.terrain.terrain_type = "plane"
    cfg.scene.terrain.terrain_generator = None
    cfg.scene.entities = {"robot": robot_cfg(name, Y)}
    # ---- 감지기: 발 높이(발 들기 보상), 발–바닥 접촉, 두 다리끼리 접촉
    foot_h = TerrainHeightSensorCfg(name="foot_height_scan", frame=tuple(ObjRef(type="site", name=s, entity="robot") for s in FOOT_SITES),
                                    ray_alignment="yaw", max_distance=1.0, exclude_parent_body=True, include_geom_groups=(0,),
                                    pattern=RingPatternCfg.single_ring(radius=0.015, num_samples=6), debug_vis=False)
    feet = ContactSensorCfg(name="feet_ground_contact", primary=ContactMatch(mode="subtree", pattern=r"^(l_foot|r_foot)$", entity="robot"),
                            secondary=ContactMatch(mode="body", pattern="terrain"), fields=("found", "force"), reduce="netforce", num_slots=1, track_air_time=True)
    legs = ContactSensorCfg(name="self_collision", primary=ContactMatch(mode="subtree", pattern="l_hip_yaw_link", entity="robot"),
                            secondary=ContactMatch(mode="subtree", pattern="r_hip_yaw_link", entity="robot"), fields=("found", "force"), reduce="none",
                            num_slots=1, history_length=4)
    cfg.scene.sensors = (foot_h, feet, legs)
    cfg.viewer.body_name = "trunk"
    cfg.viewer.distance = 1.2
    # ---- 행동
    pj = policy_joints(name, Y)
    M = Y.get("servo_model")
    if M:                                                      # 본 학습: 부하에 비례하는 기어 마찰을 같이 다룬다
        first = M["load_stages"][0][1:3] if (M.get("load_stages") and not play) else M["load_scale"]      # 학습은 교육 과정의 첫 단계에서 시작한다
        cfg.actions = {"joint_pos": ServoPositionActionCfg(entity_name="robot", actuator_names=pj, scale=Y["control"]["action_scale"], use_default_offset=True,
                                                           friction=M["friction"], load_scale=tuple(first))}
    else:
        cfg.actions = {"joint_pos": JointPositionActionCfg(entity_name="robot", actuator_names=pj, scale=Y["control"]["action_scale"], use_default_offset=True)}
    # ---- 명령
    c = T["command"]
    cfg.commands = {"twist": UniformVelocityCommandCfg(
        entity_name="robot", resampling_time_range=(3.0, 8.0), rel_standing_envs=c["standing"][-1][1] if play else c["standing"][0][1], rel_heading_envs=0.0,
        heading_command=False, debug_vis=False,
        ranges=UniformVelocityCommandCfg.Ranges(lin_vel_x=tuple(c["vx"]), lin_vel_y=tuple(c["vy"]), ang_vel_z=tuple(c["wz"])))}
    if legs_only:                                              # 팔 · 목의 몸짓(정책이 다루지 않는 관절의 목표를 쓴다)
        G = K["gesture"]
        moving = (not play) if gesture is None else bool(gesture)
        first = G["stages"][0] if (G.get("stages") and not play) else [0, G["still"], G["small"]]      # 학습은 교육 과정의 첫 단계에서 시작한다
        cfg.commands["gesture"] = GestureCommandCfg(
            resampling_time_range=tuple(G["hold_s"]), joint_names=gesture_joints(name, Y), still=float(first[1]) if moving else 1.0, small=float(first[2]) if moving else 0.0,
            small_span=float(G["small_span"]), rate=tuple(G["rate"]), margin=math.radians(G["margin"]))
    # ---- 관측: 행위자는 실물 보드가 재는 것만(자이로 · 중력 방향 · 엔코더 · 지난 행동 · 명령)
    actor = {
        "base_ang_vel": ObservationTermCfg(func=mdp.builtin_sensor, params={"sensor_name": "robot/imu_ang_vel"}, noise=Unoise(n_min=-0.2, n_max=0.2)),
        "projected_gravity": ObservationTermCfg(func=mdp.projected_gravity, noise=Unoise(n_min=-0.05, n_max=0.05)),
        "joint_pos": ObservationTermCfg(func=mdp.joint_pos_rel, params={"biased": True}, noise=Unoise(n_min=-0.01, n_max=0.01)),
        "joint_vel": ObservationTermCfg(func=mdp.joint_vel_rel, noise=Unoise(n_min=-1.5, n_max=1.5)),
        "actions": ObservationTermCfg(func=mdp.last_action),
        "command": ObservationTermCfg(func=mdp.generated_commands, params={"command_name": "twist"}),
    }
    if legs_only:                                              # 지금 내는 몸짓 목표(서기 자세 기준) — 실물에서는 폰 앱이 낸 팔 · 목 목표
        actor["gesture"] = ObservationTermCfg(func=mdp.generated_commands, params={"command_name": "gesture"})
    IM = K.get("imu")                                          # 본 학습: IMU가 기울어 달린 각 · 자이로 치우침(행위자만 — 평가자는 참값을 본다)
    true_imu = {"base_ang_vel": actor["base_ang_vel"], "projected_gravity": actor["projected_gravity"]}
    if IM:
        actor["base_ang_vel"] = ObservationTermCfg(func=imu_gyro, params={"sensor_name": "robot/imu_ang_vel"}, noise=Unoise(n_min=-0.2, n_max=0.2))
        actor["projected_gravity"] = ObservationTermCfg(func=imu_gravity, noise=Unoise(n_min=-0.05, n_max=0.05))
    critic = {
        **actor,
        **true_imu,
        "joint_pos": ObservationTermCfg(func=mdp.joint_pos_rel),
        "base_lin_vel": ObservationTermCfg(func=mdp.builtin_sensor, params={"sensor_name": "robot/imu_lin_vel"}),
        "foot_height": ObservationTermCfg(func=mdp.foot_height, params={"sensor_name": "foot_height_scan"}),
        "foot_air_time": ObservationTermCfg(func=mdp.foot_air_time, params={"sensor_name": "feet_ground_contact"}),
        "foot_contact": ObservationTermCfg(func=mdp.foot_contact, params={"sensor_name": "feet_ground_contact"}),
        "foot_contact_forces": ObservationTermCfg(func=mdp.foot_contact_forces, params={"sensor_name": "feet_ground_contact"}),
    }
    cfg.observations = {"actor": ObservationGroupCfg(terms=actor, concatenate_terms=True, enable_corruption=not play),
                        "critic": ObservationGroupCfg(terms=critic, concatenate_terms=True, enable_corruption=False)}
    # ---- 사건
    p = T["push"]
    lag = Y["control"]["lag_steps"]
    cfg.events = {
        "reset_base": EventTermCfg(func=mdp.reset_root_state_uniform, mode="reset",
                                   params={"pose_range": {"x": (-0.3, 0.3), "y": (-0.3, 0.3), "z": (0.0, 0.005), "yaw": (-3.14, 3.14)}, "velocity_range": {}}),
        "reset_joints": EventTermCfg(func=mdp.reset_joints_by_offset, mode="reset",
                                     params={"position_range": (-0.05, 0.05), "velocity_range": (0.0, 0.0), "asset_cfg": SceneEntityCfg("robot", joint_names=(".*",))}),
        "hold_targets": EventTermCfg(func=hold_default_targets, mode="reset"),
        "servo": EventTermCfg(func=randomize_servo, mode="reset", params={"volts": tuple(Y["battery"]["volts_range"]), "nominal": Y["battery"]["volts"], "lag": tuple(lag),
                                                                         "gain": bool(Y.get("servo_model")), "spread": (Y.get("servo_model") or {}).get("spread")}),
        "foot_friction": EventTermCfg(mode="startup", func=dr.geom_friction,
                                      params={"asset_cfg": SceneEntityCfg("robot", geom_names=FOOT_GEOMS), "operation": "abs",
                                              "ranges": tuple((Y.get("contact") or {}).get("foot_friction", (0.4, 1.2))), "shared_random": True}),
        "encoder_bias": EventTermCfg(mode="startup", func=dr.encoder_bias, params={"asset_cfg": SceneEntityCfg("robot"), "bias_range": (-float(K.get("encoder_bias", 0.015)), float(K.get("encoder_bias", 0.015)))}),
        "armature": EventTermCfg(mode="startup", func=dr.joint_armature,
                                 params={"asset_cfg": SceneEntityCfg("robot", joint_names=(".*",)), "operation": "scale", "ranges": (0.8, 1.2)}),
        "joint_friction": EventTermCfg(mode="startup", func=dr.joint_friction,
                                       params={"asset_cfg": SceneEntityCfg("robot", joint_names=(".*",)), "operation": "scale", "ranges": (0.7, 1.5)}),
        "base_com": EventTermCfg(mode="startup", func=dr.body_com_offset,
                                 params={"asset_cfg": SceneEntityCfg("robot", body_names=("trunk",)), "operation": "add",
                                         "ranges": {0: (-0.006, 0.006), 1: (-0.006, 0.006), 2: (-0.006, 0.006)}}),
        "base_mass": EventTermCfg(mode="startup", func=dr.pseudo_inertia,
                                  params={"asset_cfg": SceneEntityCfg("robot", body_names=("trunk", "head")), "alpha_range": (0.5 * math.log(0.92), 0.5 * math.log(1.08))}),
    }
    if IM:
        cfg.events["imu_error"] = EventTermCfg(func=imu_error, mode="reset", params={"tilt": math.radians(float(IM["tilt_deg"])), "gyro_bias": float(IM["gyro_bias"])})
    if K.get("head_mass"):                                     # 머리(폰 + 받침)는 따로 넓게 — 폰마다 무게가 다르다
        lo, hi = K["head_mass"]
        cfg.events["base_mass"].params["asset_cfg"] = SceneEntityCfg("robot", body_names=("trunk",))
        cfg.events["head_mass"] = EventTermCfg(mode="startup", func=dr.pseudo_inertia,
                                               params={"asset_cfg": SceneEntityCfg("robot", body_names=("head",)), "alpha_range": (0.5 * math.log(lo), 0.5 * math.log(hi))})
    if push and not play:
        cfg.events["push_robot"] = EventTermCfg(func=mdp.push_by_setting_velocity, mode="interval", interval_range_s=tuple(p["interval_s"]),
                                                params={"velocity_range": {"x": (-p["v"], p["v"]), "y": (-p["v"], p["v"])}})
    # ---- 보상: mjlab 속도 추종 작업의 묶음에 작은 이족 로봇의 값(머리말 참고)
    r = cfg.rewards
    r["track_linear_velocity"].weight, r["track_linear_velocity"].params["std"] = 2.0, math.sqrt(0.1)
    r["track_angular_velocity"].weight, r["track_angular_velocity"].params["std"] = 2.0, math.sqrt(0.5)
    r["upright"].weight, r["upright"].params["std"] = 2.0, math.sqrt(0.05)
    r["upright"].params["asset_cfg"].body_names = ("trunk",)
    r["body_ang_vel"].params["asset_cfg"].body_names = ("trunk",)
    r["body_ang_vel"].weight = -0.05
    r["angular_momentum"].weight = -0.02
    r["pose"].params["walking_threshold"] = 0.01
    standing = {r".*hip_yaw": 0.1, r".*hip_roll": 0.05, r".*hip_pitch": 0.15, r".*knee": 0.15, r".*ankle.*": 0.1}
    walking = {r".*hip_yaw": 0.3, r".*hip_roll": 0.1, r".*hip_pitch": 0.4, r".*knee": 0.4, r".*ankle.*": 0.25}
    if legs_only:                                              # 자세 보상 · 관절 범위 벌점은 정책이 다루는 다리에만(팔 · 목은 몸짓이 움직인다)
        r["pose"].params["asset_cfg"] = SceneEntityCfg("robot", joint_names=(LEG_JOINTS,))
        r["dof_pos_limits"].params["asset_cfg"] = SceneEntityCfg("robot", joint_names=(LEG_JOINTS,))
    else:
        r["pose"].params["asset_cfg"] = SceneEntityCfg("robot", joint_names=(r"^(?!neck).*",))    # 목은 정책이 다루지 않는다
        standing.update({r".*shoulder.*": 0.15, r".*elbow": 0.15})
        walking.update({r".*shoulder_pitch": 0.3, r".*shoulder_roll": 0.15, r".*elbow": 0.3})
    r["pose"].params["std_standing"] = standing
    r["pose"].params["std_walking"] = walking
    r["pose"].params["std_running"] = walking
    r["air_time"].weight = 3.0
    r["air_time"].params.update({"command_threshold": 0.01, "threshold_min": 0.125, "threshold_max": 0.300})
    for k in ("foot_clearance", "foot_slip"):
        r[k].params["asset_cfg"].site_names = FOOT_SITES
    for k in ("foot_clearance", "foot_swing_height"):
        r[k].params.update({"command_threshold": 0.01, "target_height": T["foot_clearance"]})
    foot_stages = None
    if isinstance(K.get("foot"), dict):                        # 발 드는 높이 벌점의 무게(본 학습 — 처음 시험 e0의 꼴: 처음부터 같은 값)
        r["foot_clearance"].weight, r["foot_swing_height"].weight = float(K["foot"]["clearance"]), float(K["foot"]["swing"])
    elif K.get("foot"):                                        # [학습 번째, 발 높이(움직이는 동안) 무게, 발 높이(디딜 때) 무게] — 걸음을 뗀 뒤에 키운다
        foot_stages = K["foot"]
        r["foot_clearance"].weight, r["foot_swing_height"].weight = (float(x) for x in foot_stages[-1 if play else 0][1:3])
    r["foot_slip"].weight = -0.1
    r["foot_slip"].params["command_threshold"] = 0.01
    r.pop("soft_landing", None)
    if K.get("torque"):                                        # 다리 서보 토크의 제곱 합 벌점(본 학습) — 마찰이 걸린 힘에 비례하면 멈춘 관절이 큰 모터 토크를 문 채 서 있을 수 있다
        r["torque"] = RewardTermCfg(func=envs_mdp.joint_torques_l2, weight=float(K["torque"]), params={"asset_cfg": SceneEntityCfg("robot", actuator_names=(LEG_JOINTS,))})
    r["action_rate_l2"].weight = -0.1
    r["self_collisions"] = RewardTermCfg(func=mdp.self_collision_cost, weight=-1.0, params={"sensor_name": "self_collision", "force_threshold": 1.0})
    # ---- 끝남 · 교육 과정
    cfg.terminations = {
        "time_out": TerminationTermCfg(func=mdp.time_out, time_out=True),
        "fell_over": TerminationTermCfg(func=mdp.bad_orientation, params={"limit_angle": math.radians(70.0)}),
    }
    it = 24                                                    # 학습 한 번(iteration)의 환경 걸음 수 — train.runner_cfg의 num_steps_per_env
    cfg.curriculum = {} if play else {
        "action_rate": CurriculumTermCfg(func=envs_mdp.reward_curriculum, params={"reward_name": "action_rate_l2", "stages": [
            {"step": int(i * it), "weight": float(w)} for i, w in T["action_rate_stages"]]}),
        "standing": CurriculumTermCfg(func=standing_envs, params={"command_name": "twist", "stages": [
            {"step": int(i * it), "value": float(x)} for i, x in c["standing"]]}),
    }
    if foot_stages and not play:
        for key, col in (("foot_clearance", 1), ("foot_swing_height", 2)):
            cfg.curriculum[key] = CurriculumTermCfg(func=envs_mdp.reward_curriculum, params={"reward_name": key, "stages": [
                {"step": int(row[0] * it), "weight": float(row[col])} for row in foot_stages]})
    if M and M.get("load_stages") and not play:
        cfg.curriculum["load_friction"] = CurriculumTermCfg(func=load_friction, params={"action_name": "joint_pos", "stages": [
            {"step": int(i * it), "lo": float(a), "hi": float(b)} for i, a, b in M["load_stages"]]})
    if legs_only and K["gesture"].get("stages") and not play and (gesture is None or gesture):
        cfg.curriculum["gesture"] = CurriculumTermCfg(func=gesture_mix, params={"command_name": "gesture", "stages": [
            {"step": int(i * it), "still": float(a), "small": float(b)} for i, a, b in K["gesture"]["stages"]]})
    if K.get("track_std"):                                     # 속도 추종 보상의 폭을 좁혀 간다(본 학습)
        if play:
            r["track_linear_velocity"].params["std"], r["track_angular_velocity"].params["std"] = float(K["track_std"][-1][1]), float(K["track_std"][-1][2])
        else:
            cfg.curriculum["track_std"] = CurriculumTermCfg(func=track_std, params={"stages": [
                {"step": int(i * it), "lin": float(a), "ang": float(b)} for i, a, b in K["track_std"]]})
    if play:
        r["action_rate_l2"].weight = float(T["action_rate_stages"][-1][1])
    if play:
        cfg.episode_length_s = int(1e9)
    if command is not None:
        tw = cfg.commands["twist"]
        tw.rel_standing_envs = 0.0
        tw.ranges.lin_vel_x, tw.ranges.lin_vel_y, tw.ranges.ang_vel_z = ((float(x), float(x)) for x in command)
    return cfg
