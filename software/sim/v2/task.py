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
"""
from __future__ import annotations

import math

import mujoco
import torch
from mjlab.actuator.dc_actuator import DcMotorActuator, DcMotorActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.envs import mdp as envs_mdp
from mjlab.envs.mdp import dr
from mjlab.envs.mdp.actions import JointPositionActionCfg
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


def policy_joints(name: str, Y: dict | None = None) -> tuple:
    """정책이 다루는 관절(다리 + 팔) — 모델의 관절 순서 그대로(mjlab의 행동 항이 모델 순서로 건다)."""
    return tuple(j for j in sk.joints(sk.links(name, Y)) if not j.startswith("neck"))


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
    act = DcMotorActuatorCfg(target_names_expr=(".*",), stiffness=s["kp"], damping=s["kd"], effort_limit=s["limit"], saturation_effort=s["stall"],
                             velocity_limit=s["w0"], armature=s["armature"], frictionloss=s["friction"],
                             delay_min_lag=int(lag[0]), delay_max_lag=int(lag[1]), delay_hold_prob=1.0)
    pose = {j: float(st["joint_pos"].get(j, 0.0)) for j in sk.joints(sk.links(name, Y))}
    init = EntityCfg.InitialStateCfg(pos=(0.0, 0.0, st["base_z"] + 0.002), joint_pos=pose, joint_vel={".*": 0.0})
    return EntityCfg(init_state=init, spec_fn=lambda: mujoco.MjSpec.from_string(xml),
                     articulation=EntityArticulationInfoCfg(actuators=(act,), soft_joint_pos_limit_factor=0.95))


# ---------------------------------------------------------------- 사건
def hold_default_targets(env, env_ids) -> None:
    """다시 시작할 때 모든 관절의 위치 목표를 서기 자세로 둔다 — 정책이 다루지 않는 목 관절이 그 목표를 지킨다."""
    a = env.scene["robot"]
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    a.set_joint_position_target(a.data.default_joint_pos[env_ids], env_ids=env_ids)


def randomize_servo(env, env_ids, volts: tuple, nominal: float, lag: tuple) -> None:
    """벌마다 배터리 전압(스톨 토크와 무부하 속도가 전압에 비례)과 명령 지연(물리 단계 수)을 새로 뽑는다."""
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    n = len(env_ids)
    k = (torch.rand(n, device=env.device) * (volts[1] - volts[0]) + volts[0]) / nominal
    lags = torch.randint(int(lag[0]), int(lag[1]) + 1, (n,), device=env.device)
    for a in env.scene["robot"].actuators:
        if not isinstance(a, DcMotorActuator):
            continue
        if not hasattr(a, "_nominal_dc"):
            a._nominal_dc = (a.saturation_effort.clone(), a.velocity_limit_motor.clone())
        a.saturation_effort[env_ids] = a._nominal_dc[0][env_ids] * k[:, None]
        a.velocity_limit_motor[env_ids] = a._nominal_dc[1][env_ids] * k[:, None]
        if a.has_delay:
            a.set_lags(lags, env_ids)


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


def standing_envs(env, env_ids, command_name: str, stages: list) -> dict:
    """교육 과정: 서 있으라는 명령(속도 0)을 받는 벌의 비율을 학습 걸음 수에 따라 올린다. 처음부터 높으면 서 있기만 배운다."""
    cfg = env.command_manager.get_term(command_name).cfg
    for st in stages:
        if env.common_step_counter >= st["step"]:
            cfg.rel_standing_envs = st["value"]
    return {"rel_standing_envs": torch.tensor(cfg.rel_standing_envs)}


# ---------------------------------------------------------------- 환경
def make_env_cfg(name: str, num_envs: int = 4096, play: bool = False, command=None, push: bool = True, Y: dict | None = None):
    """play: 관측 잡음·밀기 없이(평가 — 벌마다 흔드는 값은 그대로 둔다). command = (vx, vy, wz)를 주면 그 명령만 낸다."""
    Y = Y or sk.sizing()
    T = Y["train"]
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
    cfg.actions = {"joint_pos": JointPositionActionCfg(entity_name="robot", actuator_names=pj, scale=Y["control"]["action_scale"], use_default_offset=True)}
    # ---- 명령
    c = T["command"]
    cfg.commands = {"twist": UniformVelocityCommandCfg(
        entity_name="robot", resampling_time_range=(3.0, 8.0), rel_standing_envs=c["standing"][-1][1] if play else c["standing"][0][1], rel_heading_envs=0.0,
        heading_command=False, debug_vis=False,
        ranges=UniformVelocityCommandCfg.Ranges(lin_vel_x=tuple(c["vx"]), lin_vel_y=tuple(c["vy"]), ang_vel_z=tuple(c["wz"])))}
    # ---- 관측: 행위자는 실물 보드가 재는 것만(자이로 · 중력 방향 · 엔코더 · 지난 행동 · 명령)
    actor = {
        "base_ang_vel": ObservationTermCfg(func=mdp.builtin_sensor, params={"sensor_name": "robot/imu_ang_vel"}, noise=Unoise(n_min=-0.2, n_max=0.2)),
        "projected_gravity": ObservationTermCfg(func=mdp.projected_gravity, noise=Unoise(n_min=-0.05, n_max=0.05)),
        "joint_pos": ObservationTermCfg(func=mdp.joint_pos_rel, params={"biased": True}, noise=Unoise(n_min=-0.01, n_max=0.01)),
        "joint_vel": ObservationTermCfg(func=mdp.joint_vel_rel, noise=Unoise(n_min=-1.5, n_max=1.5)),
        "actions": ObservationTermCfg(func=mdp.last_action),
        "command": ObservationTermCfg(func=mdp.generated_commands, params={"command_name": "twist"}),
    }
    critic = {
        **actor,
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
        "servo": EventTermCfg(func=randomize_servo, mode="reset", params={"volts": tuple(Y["battery"]["volts_range"]), "nominal": Y["battery"]["volts"], "lag": tuple(lag)}),
        "foot_friction": EventTermCfg(mode="startup", func=dr.geom_friction,
                                      params={"asset_cfg": SceneEntityCfg("robot", geom_names=FOOT_GEOMS), "operation": "abs", "ranges": (0.4, 1.2), "shared_random": True}),
        "encoder_bias": EventTermCfg(mode="startup", func=dr.encoder_bias, params={"asset_cfg": SceneEntityCfg("robot"), "bias_range": (-0.015, 0.015)}),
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
    r["pose"].params["asset_cfg"] = SceneEntityCfg("robot", joint_names=(r"^(?!neck).*",))        # 목은 정책이 다루지 않는다
    r["pose"].params["walking_threshold"] = 0.01
    r["pose"].params["std_standing"] = {r".*hip_yaw": 0.1, r".*hip_roll": 0.05, r".*hip_pitch": 0.15, r".*knee": 0.15, r".*ankle.*": 0.1,
                                        r".*shoulder.*": 0.15, r".*elbow": 0.15}
    walking = {r".*hip_yaw": 0.3, r".*hip_roll": 0.1, r".*hip_pitch": 0.4, r".*knee": 0.4, r".*ankle.*": 0.25, r".*shoulder_pitch": 0.3,
               r".*shoulder_roll": 0.15, r".*elbow": 0.3}
    r["pose"].params["std_walking"] = walking
    r["pose"].params["std_running"] = walking
    r["air_time"].weight = 3.0
    r["air_time"].params.update({"command_threshold": 0.01, "threshold_min": 0.125, "threshold_max": 0.300})
    for k in ("foot_clearance", "foot_slip"):
        r[k].params["asset_cfg"].site_names = FOOT_SITES
    for k in ("foot_clearance", "foot_swing_height"):
        r[k].params.update({"command_threshold": 0.01, "target_height": T["foot_clearance"]})
    r["foot_slip"].weight = -0.1
    r["foot_slip"].params["command_threshold"] = 0.01
    r.pop("soft_landing", None)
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
    if play:
        r["action_rate_l2"].weight = float(T["action_rate_stages"][-1][1])
    if play:
        cfg.episode_length_s = int(1e9)
    if command is not None:
        tw = cfg.commands["twist"]
        tw.rel_standing_envs = 0.0
        tw.ranges.lin_vel_x, tw.ranges.lin_vel_y, tw.ranges.ang_vel_z = ((float(x), float(x)) for x in command)
    return cfg
