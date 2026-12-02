"""학습 환경에서 정책을 고정 명령으로 돌려 기록한다 — 시뮬 대 시뮬 대조(설계 환경 CPU 시뮬과 같은 정책·같은 명령)와 학습 환경 쪽 걸음 확인.

    .venv-rl/bin/python -m sim.walk.rl.play out/rl/B3_flat_R3_s1 --vx 0.10 --seconds 10 [--nominal] [--envs 16]

정책 계산은 내보낸 파일(policy.npz)을 numpy로 한다 — 설계 환경(sim/walk/policy.py)과 같은 계산. 결과는 <run>/trace_<이름>.npz.
"""
from __future__ import annotations

import argparse
import os
from pathlib import Path

os.environ["WANDB_MODE"] = "disabled"
os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
import torch  # noqa: E402
from mjlab.envs import ManagerBasedRlEnv  # noqa: E402
from mjlab.utils.torch import configure_torch_backends  # noqa: E402

from sim.walk.policy_net import Policy  # noqa: E402
from sim.walk.rl.env import make_env_cfg  # noqa: E402
from sim.walk.rl.robot import JOINTS  # noqa: E402


def trace(run, vx=0.10, vy=0.0, wz=0.0, seconds=10.0, envs=16, nominal=True, device="cuda:0", seed=0, name=None, servo_set=None) -> Path:
    run = Path(run)
    pol = Policy(run)
    sp = pol.spec
    cfg = make_env_cfg(sp["cond"], sp["foot"], sp["option"], servo_set=servo_set, num_envs=envs, play=True, nominal=nominal, command=(vx, vy, wz))
    cfg.seed = seed
    configure_torch_backends()
    env = ManagerBasedRlEnv(cfg=cfg, device=device, render_mode=None)
    obs, _ = env.reset()
    a = env.scene["robot"]
    names = list(a.joint_names)
    order = [names.index(j) for j in JOINTS]
    n = int(round(seconds * sp["policy_hz"]))
    keep = {k: [] for k in ("obs", "act", "root", "quat", "q", "qd", "tau", "contact", "vel_b", "done")}
    for _ in range(n):
        o = obs["actor"].cpu().numpy()
        act = pol.act(o)
        keep["obs"].append(o)
        keep["act"].append(act)
        obs, _rew, term, trunc, _info = env.step(torch.as_tensor(act, dtype=torch.float, device=env.device))
        keep["root"].append(a.data.root_link_pos_w.cpu().numpy() - env.scene.env_origins.cpu().numpy())
        keep["quat"].append(a.data.root_link_quat_w.cpu().numpy())
        keep["q"].append(a.data.joint_pos[:, order].cpu().numpy())
        keep["qd"].append(a.data.joint_vel[:, order].cpu().numpy())
        keep["tau"].append(a.data.qfrc_actuator[:, order].cpu().numpy())
        keep["contact"].append((env.scene["feet_ground_contact"].data.found > 0).reshape(envs, -1)[:, :2].cpu().numpy())
        keep["vel_b"].append(a.data.root_link_lin_vel_b.cpu().numpy())
        keep["done"].append((term | trunc).cpu().numpy())
    env.close()
    out = run / f"trace_{name or ('nominal' if nominal else 'play')}_{vx:.2f}.npz"
    np.savez_compressed(out, joints=np.array(JOINTS), dt=1.0 / sp["policy_hz"], cmd=np.array([vx, vy, wz]), **{k: np.array(v) for k, v in keep.items()})
    return out


def summary(path) -> dict:
    """기록에서 벌마다 평균 속도·넘어짐·걸음 수(발 닿음 횟수)."""
    z = np.load(path)
    root, done, c = z["root"], z["done"], z["contact"]
    T = root.shape[0] * float(z["dt"])
    first = np.where(done.any(axis=0), done.argmax(axis=0), root.shape[0])
    ok = first == root.shape[0]
    half = root.shape[0] // 2
    v = (root[-1, :, 0] - root[half, :, 0]) / (T / 2)
    touch = (c[1:] & ~c[:-1]).sum(axis=(0, 2))
    return {"envs": int(root.shape[1]), "fell": int((~ok).sum()), "speed_x": [round(float(x), 3) for x in v[ok][:8]],
            "speed_mean": round(float(v[ok].mean()), 4) if ok.any() else None, "steps_per_s": round(float(touch[ok].mean() / T), 2) if ok.any() else None,
            "yaw_drift_deg": round(float(np.degrees(2 * np.arctan2(z["quat"][-1, ok, 3], z["quat"][-1, ok, 0])).std()), 1) if ok.any() else None}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--vx", type=float, default=0.10)
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--envs", type=int, default=16)
    ap.add_argument("--nominal", action="store_true")
    ap.add_argument("--set", default=None)
    ap.add_argument("--device", default="cuda:0")
    a = ap.parse_args()
    dev = ("cuda:0" if torch.cuda.is_available() else "cpu") if a.device == "auto" else a.device
    p = trace(a.run, a.vx, seconds=a.seconds, envs=a.envs, nominal=a.nominal, servo_set=a.set, device=dev)
    print(f"[play] {p.name}", summary(p))


if __name__ == "__main__":
    main()
