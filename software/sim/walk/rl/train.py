"""W2 학습: .venv-rl/bin/python -m sim.walk.rl.train --cond B3 --foot flat --seed 1 --iters 1500

결과는 out/rl/<조건>_<발>_<서보 구성>_s<씨앗>/ (모델, 텐서보드 기록, 설정). 바깥 서비스로는 아무것도 올리지 않는다(wandb 끔).
"""
from __future__ import annotations

import argparse
import json
import os
import time
from dataclasses import asdict
from pathlib import Path

os.environ["WANDB_MODE"] = "disabled"
os.environ.setdefault("MUJOCO_GL", "egl")

from mjlab.envs import ManagerBasedRlEnv  # noqa: E402
from mjlab.rl import MjlabOnPolicyRunner, RslRlModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlVecEnvWrapper  # noqa: E402
from mjlab.utils.torch import configure_torch_backends  # noqa: E402

from sim.walk.rl.env import make_env_cfg, walk_yaml  # noqa: E402
from sim.walk.rl.robot import ROOT  # noqa: E402

OUT = Path(os.environ.get("WALK_OUT") or ROOT / "out" / "rl")     # 얼려 둔 코드 사본에서 돌릴 때 결과는 저장소의 out/rl로(환경 변수 WALK_OUT)


def runner_cfg(seed: int, iters: int, name: str) -> RslRlOnPolicyRunnerCfg:
    dist = {"class_name": "GaussianDistribution", "init_std": 0.5, "std_type": "scalar"}
    return RslRlOnPolicyRunnerCfg(
        actor=RslRlModelCfg(hidden_dims=(128, 128, 128), activation="elu", obs_normalization=True, distribution_cfg=dist),   # 문서: 작은 MLP 3 × 128(OpenCR)
        critic=RslRlModelCfg(hidden_dims=(256, 256, 128), activation="elu", obs_normalization=True),
        algorithm=RslRlPpoAlgorithmCfg(value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2, entropy_coef=0.005, num_learning_epochs=5,
                                       num_mini_batches=4, learning_rate=1.0e-3, schedule="adaptive", gamma=0.99, lam=0.95, desired_kl=0.01, max_grad_norm=1.0),
        seed=seed, experiment_name=name, save_interval=100, num_steps_per_env=24, max_iterations=iters, logger="tensorboard", upload_model=False)


def run_name(cond, foot, option, seed) -> str:
    return f"{cond}_{foot}_{option}_s{seed}"


def train(cond="B3", foot="flat", option="R3", seed=1, iters=1500, envs=4096, device="cuda:0", tag=None, terrain=None, hip_roll_scale=1.0, fall_weight=0.0):
    name = run_name(cond, foot, option, seed) + (f"_{tag}" if tag else "")
    log_dir = OUT / name
    cfg = make_env_cfg(cond, foot, option, num_envs=envs, terrain=terrain, hip_roll_scale=hip_roll_scale, fall_weight=fall_weight)
    cfg.seed = seed
    log_dir.mkdir(parents=True, exist_ok=True)
    (log_dir / "walk.json").write_text(json.dumps({**cfg.walk, "seed": seed, "iters": iters, "envs": envs, "walk_set": os.environ.get("WALK_SET", ""),
                                                   "symmetry": walk_yaml()["rl"].get("symmetry")},
                                                  ensure_ascii=False, indent=1), encoding="utf-8")
    agent = runner_cfg(seed, iters, name)
    configure_torch_backends()
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=device, render_mode=None), clip_actions=agent.clip_actions)
    agent_d = asdict(agent)
    sym = walk_yaml()["rl"].get("symmetry") or {}
    if sym.get("augment") or sym.get("mirror_loss"):         # 좌우 대칭: 표본마다 거울상 표본을 같이 배운다(+ 원하면 거울상 손실)
        from sim.walk.rl.symmetry import augment
        agent_d["algorithm"]["symmetry_cfg"] = {"data_augmentation_func": augment, "use_data_augmentation": bool(sym.get("augment")),
                                                "use_mirror_loss": bool(sym.get("mirror_loss")), "mirror_loss_coeff": float(sym.get("mirror_loss") or 0.0)}
    runner = MjlabOnPolicyRunner(env, agent_d, str(log_dir), device)
    t0 = time.time()
    runner.learn(num_learning_iterations=iters, init_at_random_ep_len=True)
    print(f"[walk] {name}: {iters}번 {time.time() - t0:.0f}s → {log_dir}")
    env.close()
    return log_dir


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cond", default="B3")
    ap.add_argument("--foot", default="flat")
    ap.add_argument("--option", default="R3")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--iters", type=int, default=1500)
    ap.add_argument("--envs", type=int, default=4096)
    ap.add_argument("--tag", default=None)
    ap.add_argument("--terrain", default=None, choices=("rough", "plane"))
    ap.add_argument("--hip-roll-scale", type=float, default=1.0)
    ap.add_argument("--fall-weight", type=float, default=0.0)
    a = ap.parse_args()
    train(a.cond, a.foot, a.option, a.seed, a.iters, a.envs, tag=a.tag, terrain=a.terrain, hip_roll_scale=a.hip_roll_scale, fall_weight=a.fall_weight)


if __name__ == "__main__":
    main()
