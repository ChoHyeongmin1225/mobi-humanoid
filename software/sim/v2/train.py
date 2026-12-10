"""v2 걷기 학습(mjlab): .venv-rl/bin/python -m sim.v2.train --body S --seed 1 [--iters 3000] [--profile e]

--profile e: 본 학습(단계 E)의 조건(stage_e.yaml)으로. 없으면 크기 정하기(단계 B)의 조건이다.

결과는 out/v2/rl/<몸>_s<씨앗>[_<꼬리표>]/ (모델, 텐서보드 기록, 그때의 sizing.yaml). 바깥 서비스로는 아무것도 올리지 않는다(wandb 끔).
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

from sim.v2 import skeleton as sk  # noqa: E402
from sim.v2.task import make_env_cfg, policy_joints, servo_values  # noqa: E402

OUT = sk.OUT / "rl"


def runner_cfg(seed: int, iters: int, name: str) -> RslRlOnPolicyRunnerCfg:
    """microban이 공개한 정책과 같은 크기의 그물(512-256-128), mjlab 속도 추종 작업의 PPO 값."""
    dist = {"class_name": "GaussianDistribution", "init_std": 1.0, "std_type": "scalar"}
    return RslRlOnPolicyRunnerCfg(
        actor=RslRlModelCfg(hidden_dims=(512, 256, 128), activation="elu", obs_normalization=True, distribution_cfg=dist),
        critic=RslRlModelCfg(hidden_dims=(512, 256, 128), activation="elu", obs_normalization=True),
        algorithm=RslRlPpoAlgorithmCfg(value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2, entropy_coef=0.01, num_learning_epochs=5,
                                       num_mini_batches=4, learning_rate=1.0e-3, schedule="adaptive", gamma=0.99, lam=0.95, desired_kl=0.01, max_grad_norm=1.0),
        seed=seed, experiment_name=name, save_interval=250, num_steps_per_env=24, max_iterations=iters, logger="tensorboard", upload_model=False)


def run_name(body: str, seed: int, tag: str | None = None) -> str:
    return f"{body}_s{seed}" + (f"_{tag}" if tag else "")


def train(body="S", seed=1, iters=None, envs=None, device="cuda:0", tag=None, profile=None):
    Y = sk.sizing(profile)
    iters = iters or Y["train"]["iters"]
    envs = envs or Y["train"]["envs"]
    name = run_name(body, seed, tag)
    log_dir = OUT / name
    log_dir.mkdir(parents=True, exist_ok=True)
    cfg = make_env_cfg(body, num_envs=envs, Y=Y)
    cfg.seed = seed
    (log_dir / "run.json").write_text(json.dumps({"body": body, "seed": seed, "iters": iters, "envs": envs, "profile": profile, "policy_joints": policy_joints(body, Y),
                                                  "servo": servo_values(body, Y), "summary": sk.summary(body, Y), "sizing": Y}, ensure_ascii=False, indent=1), encoding="utf-8")
    agent = runner_cfg(seed, iters, name)
    configure_torch_backends()
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=device, render_mode=None), clip_actions=agent.clip_actions)
    runner = MjlabOnPolicyRunner(env, asdict(agent), str(log_dir), device)
    t0 = time.time()
    runner.learn(num_learning_iterations=iters, init_at_random_ep_len=True)
    print(f"[v2] {name}: {iters}번 {time.time() - t0:.0f}s → {log_dir}", flush=True)
    env.close()
    return log_dir


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--body", default="S")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--iters", type=int, default=None)
    ap.add_argument("--envs", type=int, default=None)
    ap.add_argument("--tag", default=None)
    ap.add_argument("--profile", default=None)
    a = ap.parse_args()
    train(a.body, a.seed, a.iters, a.envs, tag=a.tag, profile=a.profile)


if __name__ == "__main__":
    main()
