"""학습 환경 구성(문서 'MuJoCo RL 설계'): 조건 B2~B5 × 발(flat·rocker) × 서보 구성.

mjlab의 속도 추종 작업 틀(make_velocity_env_cfg)에서 시작해 이 로봇에 맞게 바꾼다.
- 물리 2 ms, 정책 50 Hz(10단계). 바닥은 요철(±3 mm 높이장, 평평한 줄에서 시작하는 교육 과정) 또는 평지.
- 행동: 다리 12관절 + 어깨 피치 2의 위치 목표(기본 자세에 더하는 값, 변화율 제한) + 걸음 주기 조절 한 칸(±20%) — sim/walk/rl/action.py.
- 관측(행위자): 자이로, 중력 방향, 관절 각·속도, 지난 행동 2개, 명령, 걸음 위상 sin·cos, 포획점에서 두 발까지.
- 보상 묶음은 조건마다 켠다: 과제(속도 추종·생존·걸음 박자) · 효율·안전(모두), 포획 구조·옆 방향(B4부터), 낙하 모양(B5).
- 조건 B2는 서보 속도 한계가 없다(낮은 속도 상한까지 어느 속도에서나 낸다).
- 가설용 변형: hip_roll_scale(H5 — 고관절 롤 토크 한계 배율), fall_weight(H3 — 낙하 중인 시간에 주는 보상 가중치).
"""
from __future__ import annotations

import math

import yaml
from mjlab.envs import mdp as envs_mdp
from mjlab.envs.mdp import dr
from dataclasses import replace

import mjlab.terrains as terrain_gen
from mjlab.managers.curriculum_manager import CurriculumTermCfg
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.sensor import ContactMatch, ContactSensorCfg
from mjlab.tasks.velocity import mdp as vmdp
from mjlab.tasks.velocity.mdp import UniformVelocityCommandCfg
from mjlab.tasks.velocity.velocity_env_cfg import make_velocity_env_cfg
from mjlab.utils.noise import UniformNoiseCfg as Unoise

from mjlab.terrains.terrain_generator import TerrainGeneratorCfg

from sim.walk.rl import mdp
from sim.walk.rl.action import WalkActionCfg
from sim.walk.rl.robot import POLICY_JOINTS, ROOT, TABLE, robot_cfg

CONDS = ("B1", "B2", "B3", "B4", "B5")
FOOT_SITES = ("l_foot__sole", "r_foot__sole")


def walk_yaml() -> dict:
    """params/walk.yaml. 환경 변수 WALK_SET="rl.reward.track_tau=0.02,rl.reward.gait_clock=3"이 있으면 그 값만 바꿔 읽는다(시험 실행용 — 파일은 그대로)."""
    import os
    Y = yaml.safe_load((ROOT / "params" / "walk.yaml").read_text(encoding="utf-8"))
    for item in filter(None, os.environ.get("WALK_SET", "").split(",")):
        key, val = item.split("=")
        d = Y
        ks = key.strip().split(".")
        for k in ks[:-1]:
            d = d[k]
        d[ks[-1]] = yaml.safe_load(val)
    return Y


def rough_terrain(R: dict, Z: dict, seed: int = 0) -> TerrainGeneratorCfg:
    """요철 바닥(문서: 바닥 요철 ±3 mm, 평지 → 요철): 높이장 조각 rows × cols. 줄이 올라갈수록 요철이 커진다(0 → ±floor_mm)."""
    t = R["terrain"]
    amp = Z["floor_mm"] / 1000.0
    bump = terrain_gen.HfRandomUniformTerrainCfg(proportion=1.0, noise_range=(0.0, 2 * amp), noise_step=0.0005, horizontal_scale=t["cell"],
                                                 vertical_scale=0.0005, downsampled_scale=t["bump"], scale_with_difficulty=True)
    return TerrainGeneratorCfg(size=(t["size"], t["size"]), border_width=t["border"], num_rows=t["rows"], num_cols=t["cols"], curriculum=True, seed=seed,
                               sub_terrains={f"bumps{i}": replace(bump) for i in range(t["cols"])})


def make_env_cfg(cond="B3", foot="flat", option="R3", servo_set=None, num_envs=4096, play=False, nominal=False, command=None, terrain=None,
                 hip_roll_scale=1.0, fall_weight=0.0):
    """play: 관측 잡음·밀기·교육 과정 없이(평가). nominal: 거기에 더해 무작위화를 모두 끄고 기준 값·평지로(설계 환경 CPU 시뮬과 대조할 때).
    command = (vx, vy, wz)를 주면 그 명령만 낸다. terrain: "rough"(요철 높이장) 또는 "plane" — 주지 않으면 학습은 rough, play는 plane."""
    assert cond in CONDS
    Y = walk_yaml()
    R, Z = Y["rl"], Y["randomize"]
    servo_set = servo_set or Y["servo_model"]["default_set"]
    dt = R["dt"]
    lag = (int(round(Z["latency_ms"][0] / 1000 / dt)), int(round(Z["latency_ms"][1] / 1000 / dt)))
    if nominal:
        play, lag = True, (0, 0)
    terrain = terrain or ("plane" if play else "rough")
    cfg = make_velocity_env_cfg()
    rate = R["action_rate_limit_b2"] if cond == "B2" else R["action_rate_limit"]     # B2(서보 속도 한계 없음)는 목표 변화율도 사실상 풀어 둔다
    cfg.walk = {"cond": cond, "foot": foot, "option": option, "servo_set": servo_set, "step_width": R["step_width"], "terrain": terrain,
                "hip_roll_scale": hip_roll_scale, "fall_weight": fall_weight, "rate_limit": rate,
                "track": {**R["track"], "steps_per_iter": R["steps_per_iter"], "fixed": bool(play)}, "arm_tau": R["reward"]["arm_tau"],
                "stop_s": float(R.get("stop_s", 0.0))}
    # ---- 물리
    cfg.sim.mujoco.timestep = dt
    cfg.decimation = int(round(1.0 / R["policy_hz"] / dt))
    cfg.sim.mujoco.iterations, cfg.sim.mujoco.ls_iterations = 10, 20
    cfg.sim.nconmax, cfg.sim.njmax = (72, 400) if terrain == "plane" else (R["terrain"]["nconmax"], R["terrain"]["njmax"])
    leg_margin = float(R.get("leg_margin_mm", 0.0)) / 1000.0       # 단계 4-1: 두 다리 사이 여유(자기 충돌 감시) — 0이면 지금까지와 같다
    cfg.episode_length_s = R["episode_s"]
    # ---- 장면
    cfg.scene.num_envs = num_envs
    if terrain == "plane":
        cfg.scene.terrain.terrain_type = "plane"
        cfg.scene.terrain.terrain_generator = None
    else:
        cfg.scene.terrain.terrain_type = "generator"
        cfg.scene.terrain.terrain_generator = rough_terrain(R, Z)
        cfg.scene.terrain.max_init_terrain_level = None if play else 0
    cfg.scene.entities = {"robot": robot_cfg(foot, option, servo_set, speed_limit=cond != "B2", delay=lag, hip_roll_scale=hip_roll_scale, leg_margin=leg_margin)}
    feet = ContactSensorCfg(name="feet_ground_contact",
                            primary=ContactMatch(mode="subtree", pattern=r"^(l_foot|r_foot)$", entity="robot"),
                            secondary=ContactMatch(mode="body", pattern="terrain"), fields=("found", "force"), reduce="netforce",
                            num_slots=1, track_air_time=True)
    piece = lambda name, pat: ContactSensorCfg(name=name, primary=ContactMatch(mode="geom", pattern=pat, entity="robot"),
                                               secondary=ContactMatch(mode="body", pattern="terrain"), fields=("found",), reduce="netforce", num_slots=1)
    legs = ContactSensorCfg(name="leg_contact", primary=ContactMatch(mode="subtree", pattern="l_hip_yaw_link", entity="robot"),
                            secondary=ContactMatch(mode="subtree", pattern="r_hip_yaw_link", entity="robot"), fields=("found",), reduce="netforce", num_slots=1)
    cfg.scene.sensors = (feet, legs) + tuple(piece(f"{sd}_{nm}", rf"^{sd}_foot_{nm}.*$") for sd in ("l", "r") for nm in ("heel", "toe"))   # 발마다 뒤꿈치·앞꿈치 조각

    cfg.viewer.body_name = "base_link"
    cfg.viewer.distance = 1.2
    # ---- 행동
    cfg.actions = {"joint_pos": WalkActionCfg(entity_name="robot", actuator_names=POLICY_JOINTS, scale=R["action_scale"], use_default_offset=True,
                                              rate_limit=rate, period_range=R["period_range"])}
    # ---- 명령
    c = R["command"]
    cfg.commands = {"twist": UniformVelocityCommandCfg(
        entity_name="robot", resampling_time_range=(4.0, 8.0), rel_standing_envs=c["standing"], rel_heading_envs=0.0, heading_command=False,
        debug_vis=False, ranges=UniformVelocityCommandCfg.Ranges(lin_vel_x=tuple(c["stages"][0]["vx"]), lin_vel_y=tuple(c["vy"]),
                                                                 ang_vel_z=(-c["stages"][0]["wz"], c["stages"][0]["wz"])))}
    # ---- 관측
    n = R["obs_noise"]
    actor = {
        "gyro": ObservationTermCfg(func=mdp.gyro, noise=Unoise(n_min=-n["gyro"], n_max=n["gyro"])),
        "gravity": ObservationTermCfg(func=mdp.gravity, noise=Unoise(n_min=-n["gravity"], n_max=n["gravity"])),
        "joint_pos": ObservationTermCfg(func=mdp.policy_joint_pos, noise=Unoise(n_min=-n["joint_pos"], n_max=n["joint_pos"])),
        "joint_vel": ObservationTermCfg(func=mdp.policy_joint_vel, noise=Unoise(n_min=-n["joint_vel"], n_max=n["joint_vel"]), scale=0.1),
        "action": ObservationTermCfg(func=vmdp.last_action),
        "action_prev": ObservationTermCfg(func=mdp.prev_prev_action),
        "command": ObservationTermCfg(func=vmdp.generated_commands, params={"command_name": "twist"}),
        "phase": ObservationTermCfg(func=mdp.gait_phase),
        "capture": ObservationTermCfg(func=mdp.capture_point_obs, noise=Unoise(n_min=-n["capture"], n_max=n["capture"]), scale=10.0),
    }
    critic = {k: ObservationTermCfg(func=v.func, params=dict(v.params), scale=v.scale) for k, v in actor.items()}
    critic["capture"] = ObservationTermCfg(func=mdp.capture_point, scale=10.0)        # 비평가는 치우침 없는 참값
    critic.update({
        "base_lin_vel": ObservationTermCfg(func=vmdp.builtin_sensor, params={"sensor_name": "robot/imu_lin_vel"}),
        "com_vel": ObservationTermCfg(func=mdp.com_vel_b, scale=5.0),
        "foot_contact": ObservationTermCfg(func=vmdp.foot_contact, params={"sensor_name": "feet_ground_contact"}),
        "foot_force": ObservationTermCfg(func=mdp.foot_force_b, params={"sensor_name": "feet_ground_contact"}, scale=0.05),
        "servo": ObservationTermCfg(func=mdp.servo_scales),
        "world": ObservationTermCfg(func=mdp.world_params),
    })
    cfg.observations = {"actor": ObservationGroupCfg(terms=actor, concatenate_terms=True, enable_corruption=not play),
                        "critic": ObservationGroupCfg(terms=critic, concatenate_terms=True, enable_corruption=False)}
    # ---- 사건
    foot_geoms = (r"^[lr]_foot_.*$",)
    cfg.events = {
        "reset_base": EventTermCfg(func=vmdp.reset_root_state_uniform, mode="reset",
                                   params={"pose_range": {"x": (-0.3, 0.3), "y": (-0.3, 0.3), "z": (0.0, 0.004), "yaw": (-3.14, 3.14)}, "velocity_range": {}}),
        "reset_joints": EventTermCfg(func=vmdp.reset_joints_by_offset, mode="reset",
                                     params={"position_range": (-0.05, 0.05), "velocity_range": (0.0, 0.0), "asset_cfg": SceneEntityCfg("robot", joint_names=(".*",))}),
        "hold_targets": EventTermCfg(func=mdp.hold_default_targets, mode="reset"),
        "walk_state": EventTermCfg(func=mdp.reset_walk, mode="reset", params={"gyro_bias": Z["imu_bias"]["gyro"], "tilt_bias": Z["imu_bias"]["tilt"],
                                                                              "cap_bias": (0.0, 0.0) if play else tuple(float(Z.get("capture_bias_mm", {}).get(k, 0.0)) / 1000.0 for k in ("x", "y"))}),
        "servo": EventTermCfg(func=mdp.randomize_servo, mode="reset",
                              params={"strength": Z["strength"], "speed": Z["speed"], "volts": tuple(Z["volts"]), "kd": tuple(Z["kd"]), "lag": lag}),
        "foot_friction": EventTermCfg(mode="startup", func=dr.geom_friction,
                                      params={"asset_cfg": SceneEntityCfg("robot", geom_names=foot_geoms), "operation": "abs", "ranges": tuple(Z["friction"]),
                                              "shared_random": True}),
        "armature": EventTermCfg(mode="startup", func=dr.joint_armature,
                                 params={"asset_cfg": SceneEntityCfg("robot", joint_names=(".*",)), "operation": "scale", "ranges": tuple(Z["armature_scale"])}),
        "joint_friction": EventTermCfg(mode="startup", func=dr.joint_friction,
                                       params={"asset_cfg": SceneEntityCfg("robot", joint_names=(".*",)), "operation": "scale", "ranges": tuple(Z["joint_friction_scale"])}),
        "base_com": EventTermCfg(mode="startup", func=dr.body_com_offset,
                                 params={"asset_cfg": SceneEntityCfg("robot", body_names=("base_link",)), "operation": "add",
                                         "ranges": {0: (-Z["com_mm"] / 1000, Z["com_mm"] / 1000), 1: (-Z["com_mm"] / 1000, Z["com_mm"] / 1000), 2: (-0.005, 0.005)}}),
        # 질량 ±10%: 몸통·머리(전체의 절반쯤)의 밀도를 ±20% — 질량과 관성을 같이 바꾼다(e^{2α}배)
        "base_mass": EventTermCfg(mode="startup", func=dr.pseudo_inertia,
                                  params={"asset_cfg": SceneEntityCfg("robot", body_names=("base_link", "head")),
                                          "alpha_range": (0.5 * math.log(1 - 2 * Z["mass"]), 0.5 * math.log(1 + 2 * Z["mass"]))}),
        "encoder_bias": EventTermCfg(mode="startup", func=dr.encoder_bias, params={"asset_cfg": SceneEntityCfg("robot"), "bias_range": (-0.01, 0.01)}),
    }
    if nominal:
        for k in ("foot_friction", "armature", "joint_friction", "base_com", "base_mass", "encoder_bias"):
            del cfg.events[k]
        cfg.events["reset_base"].params["pose_range"] = {}
        cfg.events["reset_joints"].params["position_range"] = (0.0, 0.0)
        cfg.events["servo"].params.update({"strength": 0.0, "speed": 0.0, "volts": (TABLE["volts"], TABLE["volts"]), "kd": (1.0, 1.0)})
        cfg.events["walk_state"].params.update({"gyro_bias": 0.0, "tilt_bias": 0.0})
    if not play:
        p = R["push"]
        cfg.events["push"] = EventTermCfg(func=mdp.push, mode="interval", interval_range_s=tuple(p["interval_s"]),
                                          params={"v": p["v"], "ramp_steps": int(p["ramp_iter"] * R["steps_per_iter"])})
    # ---- 보상
    w = R["reward"]
    rew = {
        "track_lin_vel": RewardTermCfg(func=mdp.track_lin_vel, weight=w["track_lin_vel"], params={"std": w["lin_std"]}),
        "track_ang_vel": RewardTermCfg(func=mdp.track_ang_vel, weight=w["track_ang_vel"], params={"std": w["ang_std"]}),
        "track_yaw": RewardTermCfg(func=mdp.track_yaw, weight=w["track_yaw"], params={"std": w["yaw_std"]}),
        "alive": RewardTermCfg(func=envs_mdp.is_alive, weight=w["alive"]),
        "gait_clock": RewardTermCfg(func=mdp.gait_clock, weight=w["gait_clock"], params={"swing": R["clock_swing"], "by_load": float(R["clock_by_load"])}),
        "terminated": RewardTermCfg(func=envs_mdp.is_terminated, weight=w["terminated"]),
        "upright": RewardTermCfg(func=envs_mdp.flat_orientation_l2, weight=w["upright"]),
        "power": RewardTermCfg(func=mdp.electric_power, weight=w["power"]),
        "saturation": RewardTermCfg(func=mdp.torque_saturation, weight=w["saturation"]),
        "torque_use": RewardTermCfg(func=mdp.torque_use, weight=w["torque_use"]),
        "action_rate": RewardTermCfg(func=envs_mdp.action_rate_l2, weight=w["action_rate"]),
        "joint_limits": RewardTermCfg(func=envs_mdp.joint_pos_limits, weight=w["joint_limits"]),
        "foot_slip": RewardTermCfg(func=vmdp.feet_slip, weight=w["foot_slip"],
                                   params={"sensor_name": "feet_ground_contact", "command_name": "twist", "command_threshold": 0.03,
                                           "asset_cfg": SceneEntityCfg("robot", site_names=FOOT_SITES)}),
        "soft_landing": RewardTermCfg(func=vmdp.soft_landing, weight=w["soft_landing"],
                                      params={"sensor_name": "feet_ground_contact", "command_name": "twist", "command_threshold": 0.03}),
        "phone_shake": RewardTermCfg(func=mdp.phone_shake, weight=w["phone_shake"], params={"acc_weight": w["phone_acc"], "w_weight": w["phone_w"]}),
        "stand_still": RewardTermCfg(func=mdp.stand_still, weight=w["stand_still"]),
        "self_contact": RewardTermCfg(func=mdp.self_contact, weight=w["self_contact"]),
    }
    if w.get("stand_pose"):                                    # 단계 4-1: 멈추면 서기 자세로(기본 0 = 없음)
        rew["stand_pose"] = RewardTermCfg(func=mdp.stand_pose, weight=w["stand_pose"])
    if w.get("stand_stagger"):
        rew["stand_stagger"] = RewardTermCfg(func=mdp.stand_stagger, weight=w["stand_stagger"])
    # 팔 흔들기(문서 '넘을 기준' 표: 팔 흔들기 있음) — 모든 조건 같게. B1은 참조 동작의 팔이 가만히 있어 가운데 자리만 본다
    rew["arm_center"] = RewardTermCfg(func=mdp.arm_center, weight=w["arm_center"])
    rew["foot_yaw_center"] = RewardTermCfg(func=mdp.foot_yaw_center, weight=w["foot_yaw_center"])
    if w.get("foot_flat"):
        rew["foot_flat"] = RewardTermCfg(func=mdp.foot_flat, weight=w["foot_flat"])
    if w.get("servo_heat"):                                   # 서보 발열 벌점(마지막 정책의 조건 — 기본 0 = 없음)
        rew["servo_heat"] = RewardTermCfg(func=mdp.servo_heat, weight=w["servo_heat"])
    if cond != "B1" and w["arm_mode"] == "couple":
        rew["arm_swing"] = RewardTermCfg(func=mdp.arm_swing, weight=w["arm_swing"], params={"k": w["arm_k"]})
    elif cond != "B1" and w["arm_mode"] == "momentum":
        rew["arm_mirror"] = RewardTermCfg(func=mdp.arm_mirror, weight=w["arm_mirror"])
        rew["yaw_momentum"] = RewardTermCfg(func=mdp.yaw_momentum, weight=w["yaw_momentum"], params={"ref": w["yaw_momentum_ref"]})
    tm = w.get("track_mode", "avg")                          # 견줘 보는 시험용: 예전 추종 보상(순간 값) — root = 둘 다, lin_root·ang_root = 하나만
    if tm in ("root", "lin_root"):
        rew["track_lin_vel"] = RewardTermCfg(func=mdp.track_lin_vel_root, weight=w["track_lin_vel"], params={"std": w["lin_std"]})
    if tm in ("root", "ang_root"):
        rew["track_ang_vel"] = RewardTermCfg(func=vmdp.track_angular_velocity, weight=w["track_ang_vel"], params={"command_name": "twist", "std": w["ang_std"]})
    if cond == "B1":                                          # ToddlerBot식: ZMP 참조 동작 따라 하기
        rew["ref_joint_pos"] = RewardTermCfg(func=mdp.ref_joint_pos, weight=R["ref"]["weight"], params={"std": R["ref"]["std"]})
    if cond in ("B4", "B5"):                                 # 포획 구조 + 옆 방향
        rew.update({
            "capture_placement": RewardTermCfg(func=mdp.capture_placement, weight=w["capture_placement"], params={"std": w["capture_std"]}),
            "orbital_energy": RewardTermCfg(func=mdp.orbital_energy, weight=w["orbital_energy"], params={"std": w["energy_std"]}),
            "sway": RewardTermCfg(func=mdp.sway_velocity, weight=w["sway"]),
            "step_width": RewardTermCfg(func=mdp.step_width, weight=w["step_width"]),
            "hip_roll_torque": RewardTermCfg(func=mdp.hip_roll_torque, weight=w["hip_roll_torque"]),
        })
    if cond == "B5":                                          # 낙하 모양
        rew.update({
            "midstance_knee": RewardTermCfg(func=mdp.midstance_knee, weight=w["midstance_knee"]),
            "heel_first": RewardTermCfg(func=mdp.heel_first, weight=w["heel_first"]),
            "toe_last": RewardTermCfg(func=mdp.toe_last, weight=w["toe_last"]),
            "push_off": RewardTermCfg(func=mdp.push_off, weight=w["push_off"]),
        })
    if fall_weight:                                           # 가설 H3: 낙하 중인 시간에 보상(+)·벌점(−)
        rew["fall_ahead"] = RewardTermCfg(func=mdp.fall_ahead, weight=w["fall_ahead"] * fall_weight)
    cfg.rewards = rew
    # ---- 끝남
    cfg.terminations = {
        "time_out": TerminationTermCfg(func=vmdp.time_out, time_out=True),
        "fell_over": TerminationTermCfg(func=vmdp.bad_orientation, params={"limit_angle": math.radians(R["fall_deg"])}),
        "too_low": TerminationTermCfg(func=envs_mdp.root_height_below_minimum, params={"minimum_height": R["min_height"]}),
    }
    # ---- 교육 과정: 명령 속도
    it = R["steps_per_iter"]
    stages = [{"step": int(s["iter"] * it), "lin_vel_x": tuple(s["vx"]), "ang_vel_z": (-s["wz"], s["wz"])} for s in c["stages"]]
    cfg.curriculum = {} if play else {"command_vel": CurriculumTermCfg(func=vmdp.commands_vel, params={"command_name": "twist", "velocity_stages": stages})}
    if not play and R["penalty_ramp"]["iters"] > 0:
        pr = R["penalty_ramp"]
        cfg.curriculum["penalty_ramp"] = CurriculumTermCfg(func=mdp.penalty_ramp, params={"terms": tuple(pr["terms"]), "start": pr["start"],
                                                                                          "ramp_steps": int(pr["iters"] * it)})
    if terrain != "plane" and not play:
        cfg.curriculum["terrain_levels"] = CurriculumTermCfg(func=vmdp.terrain_levels_vel, params={"command_name": "twist"})
    cfg.metrics = {}
    if play:
        cfg.episode_length_s = int(1e9)
        cfg.commands["twist"].ranges.lin_vel_x = tuple(c["stages"][-1]["vx"])
        cfg.commands["twist"].ranges.ang_vel_z = (-c["stages"][-1]["wz"], c["stages"][-1]["wz"])
    if command is not None:
        tw = cfg.commands["twist"]
        tw.rel_standing_envs = 0.0
        tw.ranges.lin_vel_x, tw.ranges.lin_vel_y, tw.ranges.ang_vel_z = ((float(v), float(v)) for v in command)
    return cfg
