"""대칭 증강: PPO가 표본마다 좌우 거울상 표본을 같이 배운다(rsl_rl의 symmetry 확장이 부르는 함수). 규칙은 mirror.py.

    algorithm.symmetry_cfg = {"data_augmentation_func": "sim.walk.rl.symmetry:augment", "use_data_augmentation": True, ...}
"""
from __future__ import annotations

import torch

from sim.walk.rl import mirror
from sim.walk.rl.robot import POLICY_JOINTS

_MAPS: dict = {}


def _maps(env, device) -> dict:
    """관측 묶음마다·행동의 (perm, sign) 텐서 — 환경의 관측 항 목록에서 한 번 만든다."""
    key = (id(env), str(device))
    if key not in _MAPS:
        e = env.unwrapped
        om = e.observation_manager
        out = {}
        for group, names in om.active_terms.items():
            dims = [int(d[0]) if isinstance(d, (tuple, list, torch.Size)) else int(d) for d in om.group_obs_term_dim[group]]
            p, s = mirror.group_map(list(zip(names, dims)), POLICY_JOINTS)
            out[group] = (torch.tensor(p, device=device), torch.tensor(s, dtype=torch.float, device=device))
        p, s = mirror.action_map(POLICY_JOINTS, int(e.action_manager.total_action_dim))
        out["__action__"] = (torch.tensor(p, device=device), torch.tensor(s, dtype=torch.float, device=device))
        _MAPS[key] = out
    return _MAPS[key]


def augment(env, obs=None, actions=None):
    """(관측, 행동) → 원래 것 뒤에 거울상을 이어 붙인 것(표본 수 2배). 어느 쪽이든 None이면 None을 돌려준다."""
    dev = (obs.device if obs is not None else actions.device)
    M = _maps(env, dev)
    obs_aug = None
    if obs is not None:
        n = obs.batch_size[0]
        obs_aug = obs.repeat(2)
        for group in obs.keys():
            p, s = M[group]
            obs_aug[group][n:] = obs[group][:, p] * s
    act_aug = None
    if actions is not None:
        p, s = M["__action__"]
        act_aug = torch.cat([actions, actions[:, p] * s], dim=0)
    return obs_aug, act_aug
