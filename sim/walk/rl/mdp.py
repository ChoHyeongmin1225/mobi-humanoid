"""학습 환경의 관측·보상·사건 항(문서 'MuJoCo RL 설계'). mjlab의 항과 같이 쓴다.

벌마다 이어지는 상태(걸음 위상, 지난 행동, 무작위화 배율)는 env._walk 하나에 모은다. 환경 한 걸음에 한 번만 갱신한다.
"""
from __future__ import annotations

import math

import torch
from mjlab.managers.scene_entity_config import SceneEntityCfg

from sim.walk.rl.robot import JOINTS, POLICY_JOINTS, TABLE, ServoActuator, servo_consts, zmp_ref

GRAV = 9.81
COM_H = 0.205                         # 포획점의 ω = √(g ÷ COM_H) — 서 있을 때 무게중심 높이(설계 환경 sim/walk/policy.py와 같은 값)
OMEGA = math.sqrt(GRAV / COM_H)
ROBOT = SceneEntityCfg("robot")
STAND_CMD = 0.03                      # 걸음 박자 속도가 이보다 작으면 서기(걸음 위상을 멈춘다)
WZ_ARM = 0.1                          # 걸음 박자에 쓰는 속도 = ‖v‖ + WZ_ARM × |ωz| (제자리 돌기도 걸음이 필요하다)


def gait_speed(cmd: torch.Tensor) -> torch.Tensor:
    return torch.linalg.norm(cmd[:, :2], dim=1) + WZ_ARM * cmd[:, 2].abs()


class Walk:
    """벌마다 이어지는 상태."""
    MIN_AIR = 0.3                     # 걸음으로 치는 닿음: 걸음 시간의 이 비율 넘게 떠 있다가 닿은 것
    MIN_GROUND = 0.6                  # 걸음으로 치는 떠남: 걸음 시간의 이 비율 넘게 디디고 있다가 떠난 것
    T_NOM = 0.35                      # 닿는·떠나는 걸음에만 주는 보상은 걸음 시간 ÷ T_NOM을 곱한다(걸음을 잦게 해 더 받지 못하게)

    def __init__(self, env):
        n, dev = env.num_envs, env.device
        self.step = -1
        self.phase = torch.rand(n, device=dev)
        asset = env.scene["robot"]
        self.pj, _ = asset.find_joints(POLICY_JOINTS, preserve_order=True)
        self.pj = torch.tensor(self.pj, device=dev, dtype=torch.long)
        self.prev_action = torch.zeros(n, env.action_manager.total_action_dim, device=dev)
        self.prev_prev_action = torch.zeros_like(self.prev_action)
        self.scale = {k: torch.ones(n, device=dev) for k in ("torque", "speed", "kd", "volts", "lag")}
        names = list(asset.joint_names)
        self.order = [names.index(j) for j in JOINTS]
        consts = servo_consts(env.cfg.walk["option"], env.cfg.walk["servo_set"])
        self.kt = torch.tensor([consts[j][0] for j in names], device=dev)
        self.R = torch.tensor([consts[j][1] for j in names], device=dev)
        self.groups = [(a, a.target_ids) for a in asset.actuators if isinstance(a, ServoActuator)]
        self.site = {s: asset.find_sites((f"{s}_foot__sole",))[0][0] for s in ("l", "r")}
        # 걸음 사건(닿음·떠남) 추적 — 포획 구조·옆 방향·낙하 모양 보상이 쓴다
        self.contact = torch.zeros(n, 2, dtype=torch.bool, device=dev)       # 왼발, 오른발(튐을 거른 접지 — 걸음 사건)
        self.raw = torch.ones(n, 2, dtype=torch.bool, device=dev)             # 거르지 않은 접지
        self.load = torch.ones(n, 2, device=dev)                              # 발마다 실린 무게(몸무게의 절반 = 1)
        self.weight = float(TABLE["mass"]) * GRAV
        self.touch = torch.zeros_like(self.contact)                           # 이번 걸음에 새로 닿음
        self.lift = torch.zeros_like(self.contact)                            # 이번 걸음에 떠남
        self.stance = torch.zeros(n, dtype=torch.long, device=dev)            # 가장 최근에 닿은 발(0 왼, 1 오른)
        self.xi = torch.zeros(n, 2, device=dev)                               # 포획점(세계 xy)
        self.xi_prev = torch.zeros(n, 2, device=dev)
        self.place_err = torch.zeros(n, 2, device=dev)                        # 닿는 순간 (발 자리 − 포획점) − 목표(몸통이 보는 쪽 x, 바깥쪽 y)
        self.width_err = torch.zeros(n, device=dev)
        self.heel_first = torch.zeros(n, device=dev)
        self.toe_last = torch.zeros(n, device=dev)
        self.heel_last_c = torch.zeros(n, 2, dtype=torch.bool, device=dev)    # 마지막으로 닿아 있던 걸음의 뒤꿈치·앞꿈치 조각 접촉
        self.toe_last_c = torch.zeros(n, 2, dtype=torch.bool, device=dev)
        self.off = torch.zeros(n, 2, dtype=torch.long, device=dev)            # 이어서 안 닿은 걸음 수(튐 거르기)
        self.air = torch.zeros(n, 2, dtype=torch.long, device=dev)            # 떠 있은 걸음 수
        self.ground = torch.zeros(n, 2, dtype=torch.long, device=dev)         # 디디고 있은 걸음 수
        self.knee = torch.tensor([names.index("l_knee"), names.index("r_knee")], device=dev)
        self.ankle = torch.tensor([names.index("l_ankle_pitch"), names.index("r_ankle_pitch")], device=dev)
        self.hip_roll = torch.tensor([names.index("l_hip_roll"), names.index("r_hip_roll")], device=dev)
        self.heat = torch.tensor([names.index(f"{s}_{j}") for s in ("l", "r") for j in ("hip_pitch", "knee", "ankle_pitch", "ankle_roll")], device=dev)   # 발열 벌점을 거는 관절
        self.toe = torch.tensor([asset.find_sites((f"{s}_toe",))[0][0] for s in ("l", "r")], device=dev)
        self.heel = torch.tensor([asset.find_sites((f"{s}_heel",))[0][0] for s in ("l", "r")], device=dev)
        self.term = env.action_manager.get_term("joint_pos")                  # 걸음 주기 조절(period_scale)을 읽는다
        self.T = torch.full((n,), 0.4, device=dev)                            # 지금 걸음 시간(s) = 사람 기준 × 정책의 조절
        self.moving = torch.zeros(n, dtype=torch.bool, device=dev)
        self.falling = torch.zeros(n, dtype=torch.bool, device=dev)           # 포획점이 지지 영역 앞 끝을 넘었는가(낙하 중)
        self.v_avg = torch.zeros(n, 2, device=dev)                            # 한 걸음쯤 고른 무게중심 수평 속도(몸통이 보는 쪽 기준) — 추종 보상
        self.wz_avg = torch.zeros(n, device=dev)                              # 고른 몸통 z 각속도
        ts = env.cfg.walk["track"]                                            # 추종 보상이 보는 속도의 고르기: 처음에는 순간 값, 갱신 start~end 사이에 tau까지 넓힌다
        self.track = (float(ts["tau0"]), float(ts["tau"]), float(ts["start_iter"]) * ts["steps_per_iter"], float(ts["end_iter"]) * ts["steps_per_iter"])
        self.track_k = 0.0 if not ts.get("fixed") else 1.0                    # 0 = 순간 값, 1 = 다 넓힘(평가·시험은 fixed)
        self.track_fixed = bool(ts.get("fixed"))
        self.gyro_bias = torch.zeros(n, 3, device=dev)                        # IMU 치우침(다시 시작할 때마다 뽑는다)
        self.tilt_bias = torch.zeros(n, 3, device=dev)
        self.cap_bias = torch.zeros(n, 2, device=dev)                         # 포획점 관측의 일정한 치우침(m, 몸통이 보는 쪽 x·y — 다시 시작할 때마다 뽑는다)
        self.stop_s = float(env.cfg.walk.get("stop_s", 0.0))                  # 멈춤 걸음: 서기 명령이 온 뒤에도 이만큼은 걸음 박자를 이어 간다(제자리에서 발을 모으게)
        self.stop_left = torch.zeros(n, device=dev)
        # 팔 흔들기 보상이 쓰는 값: 어깨 피치·고관절 피치(왼·오른)와 그 가운데 자리(천천히 고른 값), 세로 각운동량의 고른 값
        self.arm = torch.tensor([names.index("l_shoulder_pitch"), names.index("r_shoulder_pitch")], device=dev)
        self.hip = torch.tensor([names.index("l_hip_pitch"), names.index("r_hip_pitch")], device=dev)
        self.yaw = torch.tensor([names.index("l_hip_yaw"), names.index("r_hip_yaw")], device=dev)   # 발끝 방향(고관절 요)의 가운데 자리 — 팔자걸음을 막는 보상이 쓴다
        self.arm_tau = float(env.cfg.walk.get("arm_tau", 0.8))
        self.arm_mid = torch.zeros(n, 2, device=dev)
        self.hip_mid = torch.zeros(n, 2, device=dev)
        self.yaw_mid = torch.zeros(n, 2, device=dev)
        self.lz_mid = torch.zeros(n, device=dev)
        self.ref = None                                                       # 조건 B1: ZMP 참조 동작 표(정책 관절 순서)
        if env.cfg.walk["cond"] == "B1":
            z = zmp_ref()
            cols = [JOINTS.index(j) for j in POLICY_JOINTS]
            self.ref = {"q": torch.tensor(z["q"][:, :, cols], dtype=torch.float, device=dev), "stand": torch.tensor(z["stand"][cols], dtype=torch.float, device=dev),
                        "v": torch.tensor(z["speeds"], dtype=torch.float, device=dev), "T": float(z["T"]), "phase0": float(z["phase0"])}

    def ref_pose(self, env) -> torch.Tensor:
        """조건 B1: 지금 명령 속도·걸음 위상의 참조 관절각(정책 관절 순서, rad) — 속도와 위상 사이를 선형으로 잇는다. 서기 명령이면 참조의 서기 자세."""
        r = self.ref
        cmd = env.command_manager.get_command("twist")
        v = cmd[:, 0].clamp(float(r["v"][0]), float(r["v"][-1]))
        i1 = torch.searchsorted(r["v"], v.contiguous(), right=True).clamp(1, len(r["v"]) - 1)
        i0 = i1 - 1
        a = ((v - r["v"][i0]) / (r["v"][i1] - r["v"][i0])).unsqueeze(1)
        N = r["q"].shape[1]
        x = ((self.phase - r["phase0"]) % 1.0) * N
        k0 = x.floor().long() % N
        k1 = (k0 + 1) % N
        b = (x - x.floor()).unsqueeze(1)
        q = lambda i: (1 - b) * r["q"][i, k0] + b * r["q"][i, k1]
        out = (1 - a) * q(i0) + a * q(i1)
        moving = gait_speed(cmd) > STAND_CMD
        return torch.where(moving[:, None], out, r["stand"].expand_as(out))

    def reset(self, env_ids, gyro_bias: float = 0.0, tilt_bias: float = 0.0, cap_bias=(0.0, 0.0)):
        """다시 시작한 벌의 이어지는 상태를 지운다(사건 reset_walk)."""
        n, dev = len(env_ids), self.phase.device
        self.prev_action[env_ids] = 0.0
        self.prev_prev_action[env_ids] = 0.0
        self.phase[env_ids] = torch.rand(n, device=dev)
        self.contact[env_ids] = True
        self.raw[env_ids] = True
        self.touch[env_ids] = False
        self.lift[env_ids] = False
        self.heel_last_c[env_ids] = True
        self.toe_last_c[env_ids] = True
        self.off[env_ids] = 0
        self.air[env_ids] = 0
        self.ground[env_ids] = 0
        self.place_err[env_ids] = 0.0
        self.width_err[env_ids] = 0.0
        self.heel_first[env_ids] = 0.0
        self.toe_last[env_ids] = 0.0
        self.falling[env_ids] = False
        self.v_avg[env_ids] = 0.0
        self.wz_avg[env_ids] = 0.0
        self.gyro_bias[env_ids] = (torch.rand(n, 3, device=dev) * 2 - 1) * gyro_bias
        self.tilt_bias[env_ids, :2] = (torch.rand(n, 2, device=dev) * 2 - 1) * tilt_bias
        self.cap_bias[env_ids] = (torch.rand(n, 2, device=dev) * 2 - 1) * torch.tensor([float(cap_bias[0]), float(cap_bias[1])], device=dev)
        self.stop_left[env_ids] = 0.0

    def update(self, env):
        if self.step == env.common_step_counter:
            return self
        self.step = env.common_step_counter
        cmd = env.command_manager.get_command("twist")
        gs = gait_speed(cmd)
        self.moving = gs > STAND_CMD
        if self.stop_s > 0:                                                   # 멈춤 걸음(단계 4-1): 걷다가 서기 명령이 오면 stop_s 동안 더 디딘다
            self.stop_left = torch.where(self.moving, torch.full_like(gs, self.stop_s), (self.stop_left - env.step_dt).clamp(min=0.0))
            self.moving = self.moving | (self.stop_left > 0)
        if self.ref is not None:
            self.T = torch.full_like(gs, self.ref["T"])                       # 조건 B1: 참조 동작의 걸음 시간 그대로
        else:
            self.T = step_time(gs) * self.term.period_scale                   # 사람 기준(Froude) × 정책의 조절(±20%)
        self.phase = torch.where(self.moving, (self.phase + env.step_dt / (2.0 * self.T)) % 1.0, self.phase)
        # 지난 행동: 이 갱신은 보상 계산 때(물리 걸음 뒤, 다시 시작하기 전) 한 번 돈다. 다시 시작한 벌은 reset()이 0으로 지운다.
        self.prev_prev_action = self.prev_action
        self.prev_action = env.action_manager.action.clone()
        tau0, tau1, s0, s1 = self.track
        if not self.track_fixed:
            self.track_k = min(1.0, max(0.0, (env.common_step_counter - s0) / max(s1 - s0, 1.0)))
        k = min(1.0, env.step_dt / (tau0 + (tau1 - tau0) * self.track_k))
        rd = env.scene["robot"].data
        self.v_avg = self.v_avg + k * (_yaw_frame(env, rd.root_link_vel_w[:, :2]) - self.v_avg)        # 몸통(골반) 수평 속도, 몸통이 보는 쪽 기준
        self.wz_avg = self.wz_avg + k * (rd.root_link_ang_vel_b[:, 2] - self.wz_avg)
        fresh = env.episode_length_buf <= 1
        ka = env.step_dt / self.arm_tau                                       # 팔·다리 각의 가운데 자리(다시 시작한 걸음에는 지금 값으로)
        q = rd.joint_pos
        lz = env.scene["robot/root_angmom"].data[:, 2]
        self.arm_mid = torch.where(fresh[:, None], q[:, self.arm], self.arm_mid + ka * (q[:, self.arm] - self.arm_mid))
        self.hip_mid = torch.where(fresh[:, None], q[:, self.hip], self.hip_mid + ka * (q[:, self.hip] - self.hip_mid))
        self.yaw_mid = torch.where(fresh[:, None], q[:, self.yaw], self.yaw_mid + ka * (q[:, self.yaw] - self.yaw_mid))
        self.lz_mid = torch.where(fresh, lz, self.lz_mid + ka * (lz - self.lz_mid))
        self._events(env, cmd, self.T, fresh)
        return self

    def _events(self, env, cmd, T, fresh):
        """발 닿음·떠남과 그 순간의 포획 오차·걸음 폭·뒤꿈치 먼저·앞꿈치 나중.
        접지는 튐을 거른다: 두 걸음(40 ms) 이어서 안 닿아야 떠난 것. 걸음으로 치는 닿음은 걸음 시간의 min_air 비율 넘게 떠 있다가 닿은 것,
        떠남은 min_ground 비율 넘게 디디고 있다가 떠난 것뿐이다 — 첫 B5 시험에서 정책이 발을 살짝 뗐다 붙이며 닿을 때 주는 보상을 초당 13번 받았다."""
        a = env.scene["robot"]
        raw = (env.scene["feet_ground_contact"].data.found > 0).reshape(env.num_envs, -1)[:, :2]
        self.raw = raw | fresh[:, None]                                       # 거르지 않은 접지 — 걸음 박자 보상은 이것으로(잠깐 뗀 것도 그만큼 보상해야 발 떼기를 찾는다)
        fz = env.scene["feet_ground_contact"].data.force.reshape(env.num_envs, -1, 3)[:, :2, 2].abs()
        self.load = torch.where(raw, fz / (0.5 * self.weight), torch.zeros_like(fz)).clamp(max=1.0)   # 발마다 수직 반력 ÷ 몸무게의 절반(0 = 떠 있음, 1 = 절반 넘게 실림)
        self.off = torch.where(raw, torch.zeros_like(self.off), self.off + 1)
        c = (self.off < 2) | fresh[:, None]
        n_step = T / env.step_dt
        touch = c & ~self.contact
        lift = ~c & self.contact
        self.touch = touch & (self.air >= (self.MIN_AIR * n_step)[:, None])
        self.lift = lift & (self.ground >= (self.MIN_GROUND * n_step)[:, None])
        self.air = torch.where(c, torch.zeros_like(self.air), self.air + 1)
        self.ground = torch.where(c, self.ground + 1, torch.zeros_like(self.ground))
        self.contact = c
        com = env.scene["robot/com_pos"].data[:, :2]
        vel = env.scene["robot/com_vel"].data[:, :2]
        self.xi_prev = torch.where(fresh[:, None], com, self.xi)
        self.xi = com + vel / OMEGA
        # 낙하 중: 포획점이 닿아 있는 발들의 앞 끝(몸통이 보는 쪽)보다 앞에 있다
        toe_x = _yaw_frame(env, a.data.site_pos_w[:, self.toe, :2] - com[:, None, :])[..., 0]
        front = torch.where(c, toe_x, torch.full_like(toe_x, -1.0e3)).max(dim=1).values
        self.falling = (_yaw_frame(env, vel)[:, 0] / OMEGA > front) & ~fresh
        # 발 자리의 기준점은 뒤꿈치 끝 가운데(지표 metrics.py와 같다): 닿은 직후 압력 중심이 있는 곳 — 포획점은 지지 초반의 압력 중심에서 멀어진다
        feet = a.data.site_pos_w[:, self.heel, :2]                            # (벌, 2발, 2)
        any_touch = self.touch.any(dim=1)
        side = torch.where(self.touch[:, 0], 0, 1)                            # 새로 닿은 발(둘 다면 왼발)
        idx = torch.arange(env.num_envs, device=env.device)
        new, old = feet[idx, side], feet[idx, 1 - side]
        sg = torch.where(side == 0, 1.0, -1.0)                                 # 왼발 = +y 쪽
        # 포획 구조(Hof 2008): 꾸준한 걸음에서 닿는 발은 포획점보다 앞뒤로 v·T ÷ (e^{ωT} − 1) 뒤, 옆으로 w ÷ (e^{ωT} + 1) 바깥
        om = OMEGA
        e = torch.exp(om * T)
        v = cmd[:, 0]
        rel = _yaw_frame(env, new - self.xi_prev)
        want_x = -v * T / (e - 1.0)
        want_y = sg * env.cfg.walk["step_width"] / (e + 1.0)
        err = torch.stack([rel[:, 0] - want_x, rel[:, 1] - want_y], dim=1)
        self.place_err = torch.where(any_touch[:, None], err, torch.zeros_like(err))
        width = (_yaw_frame(env, new - old)[:, 1] * sg)
        self.width_err = torch.where(any_touch, width - env.cfg.walk["step_width"], torch.zeros_like(width))
        self.stance = torch.where(any_touch, side, self.stance)
        # 뒤꿈치 먼저 닿기·앞꿈치 나중 떠나기(발 조각 접촉 센서가 있을 때만)
        if "l_heel" in env.scene.sensors:
            piece = lambda nm: torch.stack([(env.scene[f"{sd}_{nm}"].data.found > 0).reshape(env.num_envs, -1).any(dim=1) for sd in ("l", "r")], dim=1)
            heel, toe = piece("heel"), piece("toe")
            self.heel_first = (self.touch & heel & ~toe).any(dim=1).float() - (self.touch & toe & ~heel).any(dim=1).float()
            self.toe_last = (self.lift & self.toe_last_c & ~self.heel_last_c).any(dim=1).float() - (self.lift & self.heel_last_c).any(dim=1).float()
            self.heel_last_c = torch.where(raw, heel, self.heel_last_c)          # 마지막으로 닿아 있던 걸음의 조각 접촉
            self.toe_last_c = torch.where(raw, toe, self.toe_last_c)

    def limits(self, env):
        """관절마다 지금 속도에서의 토크 한계(밀 때·끌려갈 때 가운데 실제 걸린 쪽)와 낮은 속도 상한 — (벌, 관절)."""
        asset = env.scene["robot"]
        vel, tau = asset.data.joint_vel, asset.data.qfrc_actuator
        lim, cap = torch.full_like(vel, 1e6), torch.full_like(vel, 1e6)
        for a, ids in self.groups:
            w = vel[:, ids].abs()
            line = a.cap + (a.tau_wmax - a.cap) * (w - a.w_cap) / (a.w_max - a.w_cap)
            drive = torch.clamp(torch.minimum(a.cap, line), min=0.0)
            drive = torch.where(w >= a.w_max, torch.zeros_like(drive), drive)
            braking = (tau[:, ids] * vel[:, ids] < 0) & (a.has_brake > 0.5)
            lim[:, ids] = torch.minimum(torch.where(braking, a.brake, drive), a.force_limit)
            cap[:, ids] = a.cap
        return lim, cap


def walk_state(env) -> Walk:
    """갱신하지 않고 상태만(없으면 만든다)."""
    w = getattr(env, "_walk", None)
    if w is None:
        w = env._walk = Walk(env)
    return w


def walk(env) -> Walk:
    return walk_state(env).update(env)


def step_time(v: torch.Tensor) -> torch.Tensor:
    """명령 속도에서 사람 기준(같은 프루드 수)의 걸음 시간(s). 활보 ÷ L = a·Fr^b (Alexander) → 걸음 길이 ÷ 속도, 0.2~0.6 s로 자른다."""
    L, h = TABLE["leg_m"], TABLE["human"]
    vv = v.clamp(min=0.02)
    s = 0.5 * h["a"] * (vv * vv / (GRAV * L)) ** h["b"] * L
    return (s / vv).clamp(0.2, 0.6)


# ---------------------------------------------------------------- 관측
def gait_phase(env) -> torch.Tensor:
    p = 2 * math.pi * walk(env).phase
    return torch.stack([torch.sin(p), torch.cos(p)], dim=1)


def gyro(env) -> torch.Tensor:
    """IMU 자이로(몸통 IMU 자리 좌표) + 치우침(다시 시작할 때마다 뽑는 상수)."""
    return env.scene["robot/imu_ang_vel"].data + walk(env).gyro_bias


def gravity(env) -> torch.Tensor:
    """몸통 좌표의 중력 방향 + 기울기 치우침(작은 회전 b × g — IMU 붙임 각·가속도계 치우침)."""
    g = env.scene["robot"].data.projected_gravity_b
    return g + torch.linalg.cross(walk(env).tilt_bias, g, dim=1)


def prev_prev_action(env) -> torch.Tensor:
    return walk(env).prev_prev_action


def policy_joint_pos(env) -> torch.Tensor:
    a = env.scene["robot"]
    ids = walk(env).pj
    return a.data.joint_pos_biased[:, ids] - a.data.default_joint_pos[:, ids]


def policy_joint_vel(env) -> torch.Tensor:
    a = env.scene["robot"]
    return a.data.joint_vel[:, walk(env).pj]


def _yaw_frame(env, vec_w):
    """세계 수평 벡터 (벌, …, 2)를 몸통이 보는 쪽 기준으로."""
    h = env.scene["robot"].data.heading_w
    c, s = torch.cos(h), torch.sin(h)
    x, y = vec_w[..., 0], vec_w[..., 1]
    while c.dim() < x.dim():
        c, s = c.unsqueeze(-1), s.unsqueeze(-1)
    return torch.stack([c * x + s * y, -s * x + c * y], dim=-1)


def capture_point(env) -> torch.Tensor:
    """포획점 ξ = 무게중심 + 속도 ÷ ω에서 두 발까지(몸통이 보는 쪽 기준 x·y, 왼발·오른발) — (벌, 4).
    실물에서는 기구학 + IMU로 추정하는 값이라 관측 잡음을 건다(env.py)."""
    w = walk(env)
    a = env.scene["robot"]
    com = env.scene["robot/com_pos"].data[:, :2]
    vel = env.scene["robot/com_vel"].data[:, :2]
    xi = com + vel / OMEGA
    feet = torch.stack([a.data.site_pos_w[:, w.site["l"], :2], a.data.site_pos_w[:, w.site["r"], :2]], dim=1)
    return _yaw_frame(env, xi[:, None, :] - feet).reshape(env.num_envs, 4)


def capture_point_obs(env) -> torch.Tensor:
    """정책(행위자)이 보는 포획점 칸: 참값 + 벌마다 일정한 치우침(WalkState.cap_bias — randomize.capture_bias_mm). 실물의 추정 값은 추정기가 모르는
    무게중심 오차와 IMU 기울기 치우침만큼 한쪽으로 어긋나 있다(단계 4-1: 앞으로 10 mm 어긋나면 느린 걸음이 멈추거나 넘어졌다). 비평가는 참값을 본다."""
    return capture_point(env) + walk(env).cap_bias.repeat(1, 2)


def com_vel_b(env) -> torch.Tensor:
    return _yaw_frame(env, env.scene["robot/com_vel"].data[:, :2])


def foot_force_b(env, sensor_name: str) -> torch.Tensor:
    """발마다 바닥 반력(몸통이 보는 쪽 기준 x·y와 세계 z, 왼발·오른발) — sign × log(1 + 크기) 눈금, (벌, 6). 비평가만 본다.
    센서의 힘은 세계 좌표라 그대로는 좌우 거울상을 만들 수 없다(대칭 증강 — symmetry.py)."""
    f = env.scene[sensor_name].data.force.reshape(env.num_envs, -1, 3)[:, :2]
    out = torch.cat([_yaw_frame(env, f[..., :2]), f[..., 2:3]], dim=-1).reshape(env.num_envs, 6)
    return torch.sign(out) * torch.log1p(out.abs())


def servo_scales(env) -> torch.Tensor:
    s = walk(env).scale
    return torch.stack([s["torque"], s["speed"], s["kd"], s["volts"], s["lag"]], dim=1)


def world_params(env) -> torch.Tensor:
    """비평가만 보는 값: 발 마찰, 몸통 질량 ÷ 기준 질량, IMU 치우침 — (벌, 7)."""
    w = walk(env)
    if not hasattr(w, "_wp"):
        a = env.scene["robot"]
        gid = a.indexing.geom_ids[a.find_geoms(("l_foot_mid1b",))[0][0]]
        bid = a.indexing.body_ids[a.find_bodies(("base_link",))[0][0]]
        w._wp = (int(gid), int(bid), float(env.sim.mj_model.body_mass[int(bid)]))
    gid, bid, m0 = w._wp
    fr = env.sim.model.geom_friction[:, gid, 0]
    ms = env.sim.model.body_mass[:, bid] / m0
    return torch.cat([fr[:, None].expand(env.num_envs, 1), ms[:, None].expand(env.num_envs, 1), w.gyro_bias * 10.0, w.tilt_bias[:, :2] * 10.0], dim=1)


# ---------------------------------------------------------------- 보상(효율·안전)
def electric_power(env) -> torch.Tensor:
    """서보 전기 일률(W): 관절마다 max(0, I²R + τω), I = |τ| ÷ kt. 대기 전류는 걸음과 상관없어 뺀다."""
    w = walk(env)
    a = env.scene["robot"]
    tau, qd = a.data.qfrc_actuator, a.data.joint_vel
    p = torch.clamp((tau / w.kt) ** 2 * w.R + tau * qd, min=0.0)
    out = p.sum(dim=1)
    env.extras["log"]["Metrics/power_w"] = out.mean()
    return out


def torque_saturation(env, frac: float = 0.98) -> torch.Tensor:
    """한계에 붙은 정책 관절의 비율(0~1)."""
    w = walk(env)
    lim, _cap = w.limits(env)
    tau = env.scene["robot"].data.qfrc_actuator
    sat = (tau.abs() >= frac * lim)[:, w.pj].float().mean(dim=1)
    env.extras["log"]["Metrics/saturation"] = sat.mean()
    return sat


def torque_use(env) -> torch.Tensor:
    """정책 관절의 (토크 ÷ 낮은 속도 상한)² 평균 — 한계에서 멀리 있게."""
    w = walk(env)
    _lim, cap = w.limits(env)
    tau = env.scene["robot"].data.qfrc_actuator
    return ((tau / cap)[:, w.pj] ** 2).mean(dim=1)


def servo_heat(env) -> torch.Tensor:
    """서보 발열 벌점: 고관절 피치·무릎·발목 피치·발목 롤의 (토크 ÷ 낮은 속도 상한)² 평균. 시간 평균이 (토크 RMS ÷ 상한)²이다.
    SPEC 4-2의 '발목 롤·무릎 10초 RMS 벌점'을 고관절 피치·발목 피치까지 넓힌 것 — W3 단계에서 배운 걸음은 이 관절들의 토크 RMS가 연속 한도(가정값 = 스톨의 20%)의
    1.1~1.9배였다(사용자 결정 5-1 가에 붙인 권고, 2026-11-17). 가중치(reward.servo_heat)가 0이면 이 항은 없다 — 지금까지의 조건은 모두 0이다."""
    w = walk(env)
    _lim, cap = w.limits(env)
    tau = env.scene["robot"].data.qfrc_actuator
    r2 = ((tau / cap)[:, w.heat] ** 2).mean(dim=1)
    env.extras["log"]["Metrics/heat_ratio"] = torch.sqrt(r2).mean()
    return r2


def phone_shake(env, acc_weight: float = 0.05, w_weight: float = 0.2, command_name: str = "twist") -> torch.Tensor:
    """머리(폰) 흔들림(문서 '효율·안전' 묶음): acc_weight × (가속도계 크기 − g)² + w_weight × 각속도².
    각속도는 **명령한 돌기를 뺀 값**이다 — 돌라는 명령(ωz)을 따르는 회전은 흔들림이 아니다. 빼지 않고 가중치를 1.0으로 올렸더니 1.2 rad/s 돌기 명령에
    벌점이 1.4나 걸려 돌기 추종이 91~97%에서 70%로 떨어졌다(2026-11-15)."""
    w = walk(env)
    a = env.scene["robot"]
    if not hasattr(w, "_phone_site"):
        w._phone_site = a.find_sites(("phone",))[0][0]
    gyro = env.scene["robot/phone_ang_vel"].data                              # 폰 자리 좌표
    acc = env.scene["robot/phone_acc"].data
    q = a.data.site_quat_w[:, w._phone_site]                                  # w·x·y·z
    up = torch.stack([2.0 * (q[:, 1] * q[:, 3] - q[:, 0] * q[:, 2]), 2.0 * (q[:, 2] * q[:, 3] + q[:, 0] * q[:, 1]), 1.0 - 2.0 * (q[:, 1] ** 2 + q[:, 2] ** 2)], dim=1)   # 세계 위쪽을 폰 자리 좌표로
    wz = env.command_manager.get_command(command_name)[:, 2]
    wn = ((gyro - wz[:, None] * up) ** 2).sum(dim=1)
    a2 = (torch.linalg.norm(acc, dim=1) - GRAV) ** 2
    env.extras["log"]["Metrics/face_w_rms_dps"] = torch.rad2deg(torch.sqrt(wn.mean()))
    env.extras["log"]["Metrics/face_a_rms"] = torch.sqrt(a2.mean())
    return acc_weight * a2 + w_weight * wn


def track_lin_vel(env, std: float, command_name: str = "twist") -> torch.Tensor:
    """명령 속도 추종 exp(−‖v − v_cmd‖²/σ²) — v = 몸통 수평 속도. 학습 처음에는 순간 값(걸음을 빨리 찾는다), 그 뒤 한 걸음쯤 고른 값으로 넓힌다
    (걸음 안에서 빨라졌다 느려지는 것 — 낙하와 포획 — 을 벌하지 않게). 고르기는 Walk.update."""
    w = walk(env)
    cmd = env.command_manager.get_command(command_name)
    err = ((cmd[:, :2] - w.v_avg) ** 2).sum(dim=1)
    env.extras["log"]["Metrics/speed_x"] = w.v_avg[:, 0].mean()
    env.extras["log"]["Curriculum/track_k"] = torch.tensor(w.track_k)
    return torch.exp(-err / std ** 2)


def track_lin_vel_root(env, std: float, command_name: str = "twist") -> torch.Tensor:
    """(견줘 보는 시험용) 예전 방식: 몸통(골반) 순간 수평 속도, 몸통 좌표."""
    cmd = env.command_manager.get_command(command_name)
    v = env.scene["robot"].data.root_link_lin_vel_b
    err = ((cmd[:, :2] - v[:, :2]) ** 2).sum(dim=1)
    env.extras["log"]["Metrics/speed_x"] = v[:, 0].mean()
    return torch.exp(-err / std ** 2)


def track_ang_vel(env, std: float, command_name: str = "twist") -> torch.Tensor:
    """각속도 추종 exp(−((ωz − ωz_cmd)² + ωx² + ωy²)/σ²) — 받아 쓴 보상(mjlab)과 같은 꼴: 롤·피치 각속도는 명령이 0인 축(몸통을 잔잔하게).
    ωz는 추종 보상의 고른 값(처음에는 순간 값이라 받아 쓴 보상과 같다). 이 항이 없으면 평발 조건이 걸음을 찾지 못했다."""
    w = walk(env)
    cmd = env.command_manager.get_command(command_name)
    err = (cmd[:, 2] - w.wz_avg) ** 2 + (env.scene["robot"].data.root_link_ang_vel_b[:, :2] ** 2).sum(dim=1)
    return torch.exp(-err / std ** 2)


def track_yaw(env, std: float, command_name: str = "twist") -> torch.Tensor:
    """돌기 명령만 따로 추종 exp(−(ωz − ωz_cmd)²/σ²) × 넓힘 정도(0 → 1). 위 항은 롤·피치 흔들림에 돌기 오차가 묻혀 돌기를 배우지 못했다 —
    걸음을 찾은 뒤(고르기를 넓히면서) 이 항을 켠다."""
    w = walk(env)
    cmd = env.command_manager.get_command(command_name)
    ez = (cmd[:, 2] - w.wz_avg) ** 2
    env.extras["log"]["Metrics/yaw_err"] = torch.sqrt(ez).mean()
    return w.track_k * torch.exp(-ez / std ** 2)


def self_contact(env, sensor_name: str = "leg_contact") -> torch.Tensor:
    """왼다리와 오른다리가 닿아 있는가(0 또는 1). 다리 형상을 부풀린 학습 모델(rl.leg_margin_mm)에서는 실제 부품이 그 여유 안으로 다가온 것이다."""
    hit = (env.scene[sensor_name].data.found > 0).reshape(env.num_envs, -1).any(dim=1).float()
    env.extras["log"]["Metrics/self_contact"] = hit.mean()
    return hit


def stand_still(env, command_name: str = "twist") -> torch.Tensor:
    """서기 명령일 때 관절 속도² — 제자리에서 흔들지 않게."""
    still = (~walk(env).moving).float()
    return still * (policy_joint_vel(env) ** 2).mean(dim=1)


def stand_pose(env) -> torch.Tensor:
    """서 있을 때(멈춤 걸음이 끝난 뒤) 정책 관절이 기본 자세(= 서기 자세)에서 벗어난 정도² — 멈추면 서기 자세로 돌아오게(단계 4-1: 펌웨어가 걷기에서
    서기·앉기·끄기 순서로 넘어가려면 두 발이 모인 서기 자세여야 한다. 이 항이 없던 정책은 두 발이 앞뒤로 30~58 mm 엇갈리고 몸통이 10° 숙은 채 멈췄다)."""
    still = (~walk(env).moving).float()
    return still * (policy_joint_pos(env) ** 2).mean(dim=1)


def stand_stagger(env) -> torch.Tensor:
    """서 있을 때 두 발바닥의 앞뒤 엇갈림(m, 몸통이 보는 쪽 기준 절댓값)."""
    w = walk(env)
    a = env.scene["robot"]
    d = a.data.site_pos_w[:, w.site["l"], :2] - a.data.site_pos_w[:, w.site["r"], :2]
    return (~w.moving).float() * _yaw_frame(env, d)[:, 0].abs()


def gait_clock(env, swing: float = 0.2, by_load: float = 0.5) -> torch.Tensor:
    """걸음 박자 지키기(과제): 걸음 위상에 맞는 접지 상태인 발의 비율(0~1).
    발마다 제 반 주기(왼발 위상 0~0.5, 오른발 0.5~1)의 가운데 swing 폭 동안은 떠 있어야 하고, 남의 반 주기에는 닿아 있어야 한다.
    그 사이(제 반 주기의 앞·뒤)는 자유 — 양발 지지 길이는 정하지 않는다. 서기 명령이면 두 발 모두 닿아 있어야 한다.
    by_load: 떠 있어야 하는 동안 아직 닿아 있는 발의 점수 = by_load × (1 − 수직 반력 ÷ 몸무게의 절반) — 무게를 옮기는 것부터 조금 보상한다.
    떠 있으면 1이다(by_load가 1이면 무게만 빼고 발을 떼지 않아도 거의 다 받는다 — 시험에서 그렇게 제자리에 머물렀다)."""
    w = walk(env)
    ph = torch.stack([w.phase, (w.phase + 0.5) % 1.0], dim=1)
    must_swing = (ph - 0.25).abs() < swing / 2
    must_stance = ph >= 0.5
    c = w.raw
    off = torch.where(c, float(by_load) * (1.0 - w.load), torch.ones_like(w.load))
    ok = torch.where(must_swing, off, torch.where(must_stance, c.float(), torch.ones_like(off)))
    ok = torch.where(w.moving[:, None], ok, c.float())
    log = env.extras["log"]
    mv = w.moving.float()
    log["Metrics/fall_ratio"] = (w.falling.float() * mv).sum() / mv.sum().clamp(min=1)
    log["Metrics/single_support"] = ((c.sum(dim=1) == 1).float() * mv).sum() / mv.sum().clamp(min=1)
    log["Metrics/period_scale"] = (w.term.period_scale * mv).sum() / mv.sum().clamp(min=1)
    return ok.mean(dim=1)


def fall_ahead(env) -> torch.Tensor:
    """낙하 중(포획점이 지지 영역 앞 끝을 넘음)인가 — 가설 H3에서 가중치를 바꿔 낙하 비율을 조절한다."""
    w = walk(env)
    return (w.falling & w.moving).float()


def ref_joint_pos(env, std: float) -> torch.Tensor:
    """조건 B1(ToddlerBot식): 관절각이 ZMP 참조 동작에 가까운가 — exp(−Σ(q − q_ref)²/σ²), 다리 12관절."""
    w = walk(env)
    a = env.scene["robot"]
    q = a.data.joint_pos[:, w.pj]
    leg = [i for i, j in enumerate(POLICY_JOINTS) if "shoulder" not in j]
    e2 = ((q - w.ref_pose(env))[:, leg] ** 2).sum(dim=1)
    env.extras["log"]["Metrics/ref_err_deg"] = torch.rad2deg(torch.sqrt(e2 / len(leg))).mean()
    return torch.exp(-e2 / std ** 2)


# ---------------------------------------------------------------- 사건
def hold_default_targets(env, env_ids) -> None:
    """다시 시작할 때 모든 관절의 위치 목표를 기본 자세로 둔다. 정책이 다루지 않는 관절(목, 어깨 롤, 팔꿈치)은 그 뒤로 이 목표를 지킨다
    (mjlab은 다시 시작할 때 목표를 0으로 지워, 그대로 두면 어깨 롤이 기본 10° 바깥이 아니라 0으로 간다)."""
    a = env.scene["robot"]
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    a.set_joint_position_target(a.data.default_joint_pos[env_ids], env_ids=env_ids)


def reset_walk(env, env_ids, gyro_bias: float = 0.0, tilt_bias: float = 0.0, cap_bias=(0.0, 0.0)) -> None:
    """다시 시작한 벌의 걸음 상태(지난 행동·위상·접지 기억)를 지우고 IMU 치우침을 새로 뽑는다."""
    w = getattr(env, "_walk", None) or walk(env)
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    w.reset(env_ids, gyro_bias, tilt_bias, cap_bias)


def push(env, env_ids, v: float, ramp_steps: int = 0) -> None:
    """밀기: 몸통 수평 속도를 ±v m/s 안에서 바꾼다. 교육 과정 — 처음 ramp_steps 환경 걸음 동안 0에서 v까지 키운다."""
    a = env.scene["robot"]
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    k = 1.0 if ramp_steps <= 0 else min(1.0, env.common_step_counter / float(ramp_steps))
    vel = a.data.root_link_vel_w[env_ids].clone()
    vel[:, :2] += (torch.rand(len(env_ids), 2, device=env.device) * 2 - 1) * v * k
    a.write_root_link_velocity_to_sim(vel, env_ids=env_ids)
    env.extras["log"]["Curriculum/push_v"] = torch.tensor(v * k)


def randomize_servo(env, env_ids, strength: float, speed: float, volts: tuple, kd: tuple, lag: tuple) -> None:
    """벌마다 서보 세기·속도 배율(1 ± 값), 전압(범위), 역기전력 감쇠 배율(범위), 명령 지연(물리 단계 수 범위)."""
    w = getattr(env, "_walk", None) or walk(env)
    if env_ids is None:
        env_ids = torch.arange(env.num_envs, device=env.device)
    n = len(env_ids)
    u = lambda lo, hi: torch.rand(n, device=env.device) * (hi - lo) + lo
    st, sp = u(1 - strength, 1 + strength), u(1 - speed, 1 + speed)
    vr = u(*volts) / TABLE["volts"]
    kdr = u(*kd)
    lags = torch.randint(int(lag[0]), int(lag[1]) + 1, (n,), device=env.device)
    for a, _ids in w.groups:
        a.randomize(env_ids, (st * vr)[:, None], (sp * vr)[:, None], kdr[:, None])
        if a.has_delay:
            a.set_lags(lags, env_ids)
    for k, val in (("torque", st * vr), ("speed", sp * vr), ("kd", kdr), ("volts", vr), ("lag", lags.float() / max(float(lag[1]), 1.0))):
        w.scale[k][env_ids] = val


# ---------------------------------------------------------------- 보상(팔 흔들기 — 모든 조건)
def arm_center(env) -> torch.Tensor:
    """두 팔의 가운데 자리(어깨 피치를 천천히 고른 값)가 기본 자세(아래로 늘어뜨림)에서 벗어난 제곱(rad²). 한 팔을 젖힌 채 걷지 않게."""
    w = walk(env)
    d0 = env.scene["robot"].data.default_joint_pos[:, w.arm]
    return ((w.arm_mid - d0) ** 2).sum(dim=1)


def foot_yaw_center(env) -> torch.Tensor:
    """두 발끝 방향(고관절 요)의 가운데 자리(천천히 고른 값)가 기본 자세(앞)에서 벗어난 제곱(rad²) — 발끝을 벌린 채(팔자) 걷지 않게.
    걸음마다 요를 쓰는 것(돌기)은 가운데 자리가 그대로라 벌하지 않는다. 첫 본 묶음의 정책은 왼발 9°·오른발 22°를 벌린 채 걸었다."""
    w = walk(env)
    d0 = env.scene["robot"].data.default_joint_pos[:, w.yaw]
    e = w.yaw_mid - d0
    env.extras["log"]["Metrics/foot_yaw_deg"] = torch.rad2deg(e.abs().mean())
    return (e ** 2).sum(dim=1)


def foot_flat(env) -> torch.Tensor:
    """디딘 발이 옆으로 기운 정도² — 발의 옆 축(y)이 수평에서 벗어난 sin²의 디딘 발 합. 앞뒤 기울기(뒤꿈치 닿기·앞꿈치 떠나기)는 보지 않는다.
    몸통을 덜 흔들게 하자 정책이 발 안쪽 모서리로 디뎠다(옆 기울기 4~9°) — 발바닥이 평평하게 닿으려면 무게중심을 디딘 발 쪽으로 조금 옮겨야 한다."""
    w = walk(env)
    if not hasattr(w, "_foot_bid"):
        a = env.scene["robot"]
        w._foot_bid = torch.tensor([a.find_bodies((f"{sd}_foot",))[0][0] for sd in ("l", "r")], device=env.device)
    q = env.scene["robot"].data.body_link_quat_w[:, w._foot_bid]              # (벌, 2, 4) w·x·y·z
    tilt = 2.0 * (q[..., 2] * q[..., 3] + q[..., 0] * q[..., 1])              # 발 y축의 위 성분 = sin(옆 기울기)
    c = w.contact.float()
    env.extras["log"]["Metrics/foot_tilt_deg"] = torch.rad2deg(torch.asin(tilt.clamp(-1.0, 1.0)).abs() * c).sum() / c.sum().clamp(min=1.0)
    return (tilt ** 2 * c).sum(dim=1)


def arm_swing(env, k: float = 0.7) -> torch.Tensor:
    """팔 흔들기(문서 '넘을 기준': 팔 흔들기 있음): 어깨 피치가 같은 쪽 고관절 피치와 반대로, 그 k배만큼 흔들리는가 —
    (팔의 흔들림 + k × 같은 쪽 다리의 흔들림)²의 두 팔 합(rad²). 흔들림 = 각 − 그 가운데 자리. 사람은 왼팔이 오른다리와 같이 앞으로 나간다."""
    w = walk(env)
    q = env.scene["robot"].data.joint_pos
    e = (q[:, w.arm] - w.arm_mid) + k * (q[:, w.hip] - w.hip_mid)
    a, h = q[:, w.arm] - w.arm_mid, q[:, w.hip] - w.hip_mid
    env.extras["log"]["Metrics/arm_leg_sync"] = -(a * h).sum() / ((a ** 2).sum().sqrt() * (h ** 2).sum().sqrt()).clamp(min=1e-6)   # 1 = 같은 쪽 다리와 정반대
    env.extras["log"]["Metrics/arm_amp_deg"] = torch.rad2deg(a.abs().mean()) * 1.57
    return (e ** 2).sum(dim=1) * w.moving.float()


def arm_mirror(env) -> torch.Tensor:
    """두 팔이 서로 반대로 흔들리는가 — (왼 어깨 피치 + 오른 어깨 피치)²(rad², 기본 자세 기준)."""
    w = walk(env)
    rd = env.scene["robot"].data
    return ((rd.joint_pos[:, w.arm] - rd.default_joint_pos[:, w.arm]).sum(dim=1)) ** 2


def yaw_momentum(env, ref: float = 0.01) -> torch.Tensor:
    """몸 전체의 세로(z) 각운동량이 흔들리는 크기² — (L_z − 그 고른 값)² ÷ ref². 다리가 만드는 세로 각운동량을 팔이 반대로 흔들려 지우면 준다."""
    w = walk(env)
    lz = env.scene["robot/root_angmom"].data[:, 2]
    return ((lz - w.lz_mid) / ref) ** 2


# ---------------------------------------------------------------- 교육 과정
def penalty_ramp(env, env_ids, terms: tuple, start: float, ramp_steps: int) -> dict:
    """움직임을 벌하는 효율·안전 항(전기 일률·행동 변화율·머리 가속도 등)의 가중치를 처음에는 start배로 두고 ramp_steps 환경 걸음 동안 1배까지 키운다.
    처음부터 다 걸면 탐색 잡음이 내는 떨림의 벌점 때문에 '가만히 서기'에 먼저 머문다(평발 조건이 600번 갱신까지 걷지 않았다)."""
    del env_ids
    k = start + (1.0 - start) * min(1.0, env.common_step_counter / float(max(ramp_steps, 1)))
    base = getattr(env, "_walk_base_w", None)
    if base is None:
        base = env._walk_base_w = {n: env.reward_manager.get_term_cfg(n).weight for n in terms if n in env.reward_manager._term_names}
    for n, w0 in base.items():
        env.reward_manager.get_term_cfg(n).weight = w0 * k
    return {"scale": torch.tensor(k)}


# ---------------------------------------------------------------- 보상(포획 구조 — B4부터)
def capture_placement(env, std: float) -> torch.Tensor:
    """닿는 순간 발 자리가 포획점에서 꾸준한 걸음의 거리만큼 떨어져 있는가(Hof 2008) — 닿는 걸음에만 exp(−오차²/σ²)."""
    w = walk(env)
    hit = w.touch.any(dim=1).float()
    e2 = (w.place_err ** 2).sum(dim=1)
    env.extras["log"]["Metrics/capture_err_mm"] = 1000.0 * (torch.sqrt(e2) * hit).sum() / hit.sum().clamp(min=1)
    env.extras["log"]["Metrics/steps_per_s"] = hit.mean() / env.step_dt
    return hit * torch.exp(-e2 / std ** 2) * w.T / w.T_NOM


def orbital_energy(env, std: float) -> torch.Tensor:
    """한발 지지 동안 궤도 에너지 E = ½ẋ² − ½ω²x²(x = 무게중심 − 디딘 발, 앞뒤)가 명령 속도의 꾸준한 걸음 값에 가까운가."""
    w = walk(env)
    a = env.scene["robot"]
    cmd = env.command_manager.get_command("twist")
    om = OMEGA
    T = w.T
    idx = torch.arange(env.num_envs, device=env.device)
    feet = torch.stack([a.data.site_pos_w[:, w.site["l"], :2], a.data.site_pos_w[:, w.site["r"], :2]], dim=1)
    x = _yaw_frame(env, env.scene["robot/com_pos"].data[:, :2] - feet[idx, w.stance])[:, 0]
    xd = _yaw_frame(env, env.scene["robot/com_vel"].data[:, :2])[:, 0]
    E = 0.5 * xd ** 2 - 0.5 * (om * x) ** 2
    v_mid = om * cmd[:, 0] * T / (2.0 * torch.sinh(om * T / 2.0))          # 걸음 길이 v·T, 발 가운데를 지날 때의 속도
    single = (w.contact.sum(dim=1) == 1).float() * (cmd[:, 0].abs() > STAND_CMD).float()
    return single * torch.exp(-((E - 0.5 * v_mid ** 2) / std) ** 2)


# ---------------------------------------------------------------- 보상(옆 방향 — B4부터)
def sway_velocity(env) -> torch.Tensor:
    """무게중심의 옆 속도²(몸통이 보는 쪽 기준) — 옆 흔들림."""
    return com_vel_b(env)[:, 1] ** 2


def step_width(env) -> torch.Tensor:
    """닿는 순간 걸음 폭이 목표에서 벗어난 제곱."""
    w = walk(env)
    return w.width_err ** 2 * w.T / w.T_NOM


def hip_roll_torque(env) -> torch.Tensor:
    w = walk(env)
    _lim, cap = w.limits(env)
    tau = env.scene["robot"].data.qfrc_actuator
    return ((tau / cap)[:, w.hip_roll] ** 2).sum(dim=1)


# ---------------------------------------------------------------- 보상(낙하 모양 — B5)
def midstance_knee(env, limit_deg: float = 10.0, low_deg: float = 3.0, window_m: float = 0.015) -> torch.Tensor:
    """한발 지지 가운데(무게중심이 디딘 발목 앞뒤 window 안)에서 디딘 무릎이 low~limit(문서: 지지 무릎 목표 3–10°, 0° 정지턱에 닿지 않게)을
    벗어난 만큼의 제곱(rad²)."""
    w = walk(env)
    a = env.scene["robot"]
    idx = torch.arange(env.num_envs, device=env.device)
    feet = torch.stack([a.data.site_pos_w[:, w.site["l"], :2], a.data.site_pos_w[:, w.site["r"], :2]], dim=1)
    x = _yaw_frame(env, env.scene["robot/com_pos"].data[:, :2] - feet[idx, w.stance])[:, 0]
    knee = a.data.joint_pos[idx, w.knee[w.stance]]
    mid = ((w.contact.sum(dim=1) == 1) & (x.abs() < window_m)).float()
    over = torch.clamp(knee - math.radians(limit_deg), min=0.0) + torch.clamp(math.radians(low_deg) - knee, min=0.0)
    env.extras["log"]["Metrics/midstance_knee_deg"] = torch.rad2deg((knee * mid).sum() / mid.sum().clamp(min=1))
    return mid * over ** 2


def heel_first(env) -> torch.Tensor:
    """닿는 걸음에 +1(뒤꿈치 조각만 먼저) 또는 −1(앞꿈치 조각이 먼저)."""
    w = walk(env)
    env.extras["log"]["Metrics/heel_first"] = w.heel_first.sum() / w.touch.any(dim=1).float().sum().clamp(min=1)
    return w.heel_first * w.T / w.T_NOM


def toe_last(env) -> torch.Tensor:
    """떠나는 걸음에 +1(앞꿈치 조각이 마지막) 또는 −1(뒤꿈치가 마지막까지 닿아 있음)."""
    w = walk(env)
    env.extras["log"]["Metrics/toe_last"] = w.toe_last.sum() / w.lift.any(dim=1).float().sum().clamp(min=1)
    return w.toe_last * w.T / w.T_NOM


def push_off(env, window: float = 0.25) -> torch.Tensor:
    """앞발이 닿기 전(걸음 위상의 마지막 window)에 디딘 발목이 발끝을 내리며 하는 양의 일률(W, 0.5 W에서 자름)."""
    w = walk(env)
    a = env.scene["robot"]
    idx = torch.arange(env.num_envs, device=env.device)
    j = w.ankle[w.stance]
    tau, qd = a.data.qfrc_actuator[idx, j], a.data.joint_vel[idx, j]
    p = torch.clamp(tau * qd, min=0.0) * (qd > 0).float()
    late = (((w.phase * 2.0) % 1.0) > 1.0 - window).float() * (w.contact.sum(dim=1) == 1).float()
    return late * torch.clamp(p, max=0.5)
