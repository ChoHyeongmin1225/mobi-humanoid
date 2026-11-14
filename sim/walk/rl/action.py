"""정책의 행동 항: 관절 위치 목표(기본 자세 + 배율 × 행동, 변화율 제한) + 걸음 주기 조절 한 칸.

문서 'MuJoCo RL 설계': 행동 = 다리 12 관절 + 어깨의 위치 목표(기본 자세에 더하는 잔차), 변화율 제한.
걸음 주기 = 명령 속도에서 사람 기준(Froude)으로 정한 값에서 시작, 정책이 ±20% 바꿀 수 있다.
설계 환경의 CPU 시뮬(sim/walk/policy.py)이 같은 계산을 한다.
"""
from __future__ import annotations

from dataclasses import dataclass

import torch
from mjlab.envs.mdp.actions import JointPositionActionCfg
from mjlab.envs.mdp.actions.actions import JointPositionAction

from sim.walk.rl.robot import POLICY_JOINTS, TABLE


@dataclass(kw_only=True)
class WalkActionCfg(JointPositionActionCfg):
    rate_limit: float = 6.0          # 위치 목표의 변화율 한계(rad/s) — 서보 무부하 속도 근처. 이보다 빨리 바뀌는 목표는 서보가 어차피 못 따라간다
    period_range: float = 0.2        # 걸음 주기 조절 폭: 주기 = 기준 × (1 + period_range × tanh(행동 마지막 칸))

    def build(self, env):
        return WalkAction(self, env)


class WalkAction(JointPositionAction):
    cfg: WalkActionCfg

    def __init__(self, cfg: WalkActionCfg, env):
        super().__init__(cfg=cfg, env=env)
        assert list(self._target_names) == list(POLICY_JOINTS), f"행동의 관절 순서가 POLICY_JOINTS와 다르다: {self._target_names}"
        n = self._num_targets
        self._action_dim = n + 1
        self._raw_actions = torch.zeros(self.num_envs, n + 1, device=self.device)
        self._default = self._entity.data.default_joint_pos[:, self._target_ids].clone()
        self._target = self._default.clone()
        self._dmax = float(cfg.rate_limit) * env.step_dt
        rng = torch.tensor([TABLE["joint_range"][j] for j in POLICY_JOINTS], dtype=torch.float, device=self.device)
        self._lo, self._hi = rng[:, 0], rng[:, 1]              # 명령 범위(펌웨어가 자르는 범위 = params joint_ranges — 설계 환경 Sim.command와 같다)
        self.period_scale = torch.ones(self.num_envs, device=self.device)

    def process_actions(self, actions: torch.Tensor):
        self._raw_actions[:] = actions
        base = self._offset
        if self._env.cfg.walk["cond"] == "B1":                 # ZMP 참조를 따라 하는 조건: 기본 자세 대신 참조 동작에 더하는 잔차
            from sim.walk.rl.mdp import walk_state
            base = walk_state(self._env).ref_pose(self._env)
        want = self._raw_actions[:, :-1] * self._scale + base
        want = torch.minimum(torch.maximum(want, self._target - self._dmax), self._target + self._dmax)
        self._target = torch.minimum(torch.maximum(want, self._lo), self._hi)
        self._processed_actions = self._target
        self.period_scale = 1.0 + self.cfg.period_range * torch.tanh(self._raw_actions[:, -1])

    def reset(self, env_ids=None) -> None:
        super().reset(env_ids)
        if env_ids is None:
            env_ids = slice(None)
        self._target[env_ids] = self._default[env_ids]
        self.period_scale[env_ids] = 1.0
