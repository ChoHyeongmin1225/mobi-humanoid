"""v2 크기 정하기 평가(mjlab): .venv-rl/bin/python -m sim.v2.evaluate out/v2/rl/S_s1 [--runs 512]

같은 잣대를 모든 후보에 댄다(벌마다 전압·마찰·질량을 흔든 채, 관측 잡음과 학습 때의 밀기는 끈다).
- 속도: 앞으로 가라는 명령마다 실제 속도와 넘어진 비율.
- 밀림: 0.2 m/s로 걷는 중에 몸 전체 속도를 한 번 v m/s만큼 바꾼다(수평, 방향 무작위). v마다 넘어진 비율. 서 있을 때도 같은 시험을 한다.
- 서보: 0.3 m/s로 걸을 때 다리 관절의 토크(상한 대비)와 속도(무부하 속도 대비).
결과는 <run>/eval.json.
"""
from __future__ import annotations

import argparse
import json
import os
from dataclasses import asdict
from pathlib import Path

os.environ["WANDB_MODE"] = "disabled"
os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np  # noqa: E402
import torch  # noqa: E402
from mjlab.envs import ManagerBasedRlEnv  # noqa: E402
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper  # noqa: E402
from mjlab.utils.torch import configure_torch_backends  # noqa: E402

from sim.v2 import skeleton as sk  # noqa: E402
from sim.v2.task import kick, make_env_cfg, servo_values  # noqa: E402
from sim.v2.train import runner_cfg  # noqa: E402

HZ = 50


def checkpoint(run: Path) -> Path:
    c = sorted(run.glob("model_*.pt"), key=lambda p: int(p.stem.split("_")[1]))
    if not c:
        raise FileNotFoundError(f"{run}에 model_*.pt 없음")
    return c[-1]


class Rig:
    """명령 하나에 대한 환경 + 정책."""

    def __init__(self, run: Path, body: str, command, runs: int, device: str, seed: int, Y: dict, gesture: bool | None = None):
        cfg = make_env_cfg(body, num_envs=runs, play=True, command=command, Y=Y, gesture=gesture)
        cfg.seed = seed
        agent = runner_cfg(seed, 1, "eval")
        self.env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=device, render_mode=None), clip_actions=agent.clip_actions)
        runner = MjlabOnPolicyRunner(self.env, asdict(agent), device=device)
        runner.load(str(checkpoint(run)), load_cfg={"actor": True}, strict=True, map_location=device)
        self.policy = runner.get_inference_policy(device=device)
        self.robot = self.env.unwrapped.scene["robot"]
        self.n = runs

    def roll(self, seconds: float, record=None) -> torch.Tensor:
        """seconds 동안 돌린다. 그동안 한 번이라도 넘어진 벌의 표시를 돌려준다. record(robot)가 있으면 걸음마다 부른다."""
        fell = torch.zeros(self.n, dtype=torch.bool, device=self.env.unwrapped.device)
        obs = self.env.get_observations()
        for _ in range(int(round(seconds * HZ))):
            with torch.no_grad():
                act = self.policy(obs)
            obs, _r, dones, extras = self.env.step(act)
            fell |= dones.bool()
            if record is not None:
                record(self.robot)
        return fell

    def close(self):
        self.env.close()


def evaluate(run, runs=None, device="cuda:0", seed=7, name="eval") -> dict:
    run = Path(run)
    meta = json.loads((run / "run.json").read_text(encoding="utf-8"))
    body = meta["body"]
    Y = sk.run_config(run)                                     # 그 정책을 학습한 조건(행동 관절 · 서보 값) + 지금의 평가 설정
    E = Y["evaluate"]
    runs = runs or E["runs"]
    sv = servo_values(body, Y)
    configure_torch_backends()
    out = {"run": run.name, "body": body, "checkpoint": checkpoint(run).name, "runs": runs, "speeds": [], "push_walk": [], "push_stand": []}
    # ---- 속도
    for vx in E["speeds"]:
        rig = Rig(run, body, (vx, 0.0, 0.0), runs, device, seed, Y)
        rig.env.reset()
        fell = rig.roll(4.0)
        keep = {"v": [], "tau": [], "w": []}

        def rec(a):
            keep["v"].append(a.data.root_link_lin_vel_b[:, 0].clone())
            if abs(vx - 0.3) < 1e-9:
                keep["tau"].append(a.data.qfrc_actuator.abs().clone())
                keep["w"].append(a.data.joint_vel.abs().clone())
        fell |= rig.roll(8.0, rec)
        v = torch.stack(keep["v"]).mean(0)
        ok = ~fell
        row = {"cmd": vx, "fell": float(fell.float().mean()), "speed": float(v[ok].mean()) if ok.any() else None,
               "speed_p10": float(v[ok].quantile(0.1)) if ok.any() else None}
        if keep["tau"] and ok.any():
            names = list(rig.robot.joint_names)
            tau = torch.stack(keep["tau"])[:, ok].cpu().numpy()
            w = torch.stack(keep["w"])[:, ok].cpu().numpy()
            per = {}
            for kname in sk.LEG:
                idx = [i for i, j in enumerate(names) if j.split("_", 1)[-1] == kname]
                t, ww = tau[:, :, idx].ravel(), w[:, :, idx].ravel()
                per[kname] = {"tau_mean": float(t.mean() / sv["limit"]), "tau_p99": float(np.quantile(t, 0.99) / sv["limit"]),
                              "at_limit": float((t > 0.95 * sv["limit"]).mean()), "w_p99": float(np.quantile(ww, 0.99) / sv["w0"])}
            out["servo_at_0.3"] = per
        out["speeds"].append(row)
        rig.close()
        print(f"[eval] {run.name} 속도 {vx:.2f}: 실제 {row['speed']}, 넘어짐 {100 * row['fell']:.1f}%", flush=True)
    # ---- 밀림(걷는 중 · 서 있을 때)
    for key, cmd in (("push_walk", (0.2, 0.0, 0.0)), ("push_stand", (0.0, 0.0, 0.0))):
        rig = Rig(run, body, cmd, runs, device, seed + 1, Y)
        for pv in E["push_v"]:
            rig.env.reset()
            before = rig.roll(4.0)
            kick(rig.env.unwrapped, None, pv)
            after = rig.roll(5.0)
            ok = ~before
            row = {"v": pv, "fell_before": float(before.float().mean()), "fell": float(after[ok].float().mean()) if ok.any() else None}
            out[key].append(row)
            print(f"[eval] {run.name} {key} {pv:.2f} m/s: 넘어짐 {None if row['fell'] is None else round(100 * row['fell'], 1)}%", flush=True)
        rig.close()
    out["servo_values"] = sv
    (run / f"{name}.json").write_text(json.dumps(out, indent=1, ensure_ascii=False), encoding="utf-8")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="+")
    ap.add_argument("--runs", type=int, default=None)
    ap.add_argument("--name", default="eval", help="결과 파일 이름(<run>/<name>.json) — 서보 값을 바꿔 평가할 때 다른 이름으로")
    a = ap.parse_args()
    for r in a.run:
        evaluate(r, a.runs, name=a.name)


if __name__ == "__main__":
    main()
