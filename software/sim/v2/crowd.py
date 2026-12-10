"""v2: 한꺼번에 도는 로봇들을 한 장면에 — 학습이 로봇 수천 대를 GPU에서 나란히 돌린다는 것을 그림으로.

    .venv-rl/bin/python -m sim.v2.crowd out/v2/rl/D_s1 [--n 6] [--seconds 4] [--gif]

학습 환경(GPU)에서 벌 n × n개를 무작위 명령으로 걷게 하고(벌마다 방향 · 속도 · 서보 값이 다르다), 그 자세를 실제 CAD 모양으로 한 장면에 그린다.
결과는 <run>/crowd.png(--gif면 crowd.gif도). 그림 속 로봇은 n × n대지만 학습은 같은 방법으로 4,096대를 돌린다.
"""
from __future__ import annotations

import argparse
import json
import os
import re
from dataclasses import asdict
from pathlib import Path

os.environ["WANDB_MODE"] = "disabled"
os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from mjlab.envs import ManagerBasedRlEnv  # noqa: E402
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper  # noqa: E402
from mjlab.utils.torch import configure_torch_backends  # noqa: E402
from PIL import Image  # noqa: E402

from sim.v2 import skeleton as sk  # noqa: E402
from sim.v2.evaluate import HZ, checkpoint  # noqa: E402
from sim.v2.task import make_env_cfg  # noqa: E402
from sim.v2.train import runner_cfg  # noqa: E402

SPACING = 0.50          # 로봇 사이(m)
FLOOR = ('<texture name="grid" type="2d" builtin="checker" rgb1="0.16 0.42 0.72" rgb2="0.16 0.42 0.72" mark="edge" markrgb="0.80 0.90 1.0" width="256" height="256"/>'
         '<material name="grid" texture="grid" texrepeat="{rep} {rep}" texuniform="false" reflectance="0.05"/>'
         '<texture type="skybox" builtin="flat" rgb1="0.16 0.42 0.72" rgb2="0.16 0.42 0.72" width="64" height="384"/>')


def rollout(run: Path, n: int, seconds: float, every: int, device="cuda:0", seed=5):
    """벌 n개의 자세 기록: (프레임, 벌, 7 + 관절 수) — 뿌리 자리는 벌마다의 원점 기준."""
    meta = json.loads((run / "run.json").read_text(encoding="utf-8"))
    body = meta["body"]
    Y = sk.run_config(run)
    cfg = make_env_cfg(body, num_envs=n, play=True, Y=Y, gesture=True if Y.get("task", {}).get("arms") == "gesture" else None)
    cfg.seed = seed
    cfg.events["reset_base"].params["pose_range"] = {"yaw": (-3.14, 3.14)}
    agent = runner_cfg(seed, 1, "crowd")
    configure_torch_backends()
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=device, render_mode=None), clip_actions=agent.clip_actions)
    runner = MjlabOnPolicyRunner(env, asdict(agent), device=device)
    runner.load(str(checkpoint(run)), load_cfg={"actor": True}, strict=True, map_location=device)
    policy = runner.get_inference_policy(device=device)
    robot = env.unwrapped.scene["robot"]
    names = list(robot.joint_names)
    order = [names.index(j) for j in sk.joints(sk.links(body, Y))]
    obs, _ = env.reset()
    frames = []
    for i in range(int(round(seconds * HZ))):
        with torch.no_grad():
            act = policy(obs)
        obs, _r, _d, _e = env.step(act)
        if i % every == 0:
            pos = (robot.data.root_link_pos_w - env.unwrapped.scene.env_origins).cpu().numpy()
            frames.append(np.concatenate([pos, robot.data.root_link_quat_w.cpu().numpy(), robot.data.joint_pos[:, order].cpu().numpy()], axis=1))
    env.close()
    return body, np.array(frames)


def crowd_xml(body: str, n: int) -> tuple:
    """로봇 n × n대가 선 장면: 보이는 모양(삼각망)은 한 번만 싣고, 몸 나무만 이름에 번호를 붙여 되풀이한다."""
    xml, st = sk.model_xml(body, sk.sizing(), visual=True)
    assets = re.search(r"<asset>(.*?)</asset>", xml, re.S).group(1)
    tree = re.search(r"<worldbody>(.*?)</worldbody>", xml, re.S).group(1)
    tree = re.sub(r"<site [^>]*/>\s*", "", tree)                         # 감지기 자리는 그림에 필요 없다
    half = (n - 1) / 2.0
    bodies, origins = [], []
    for i in range(n * n):
        gx, gy = (i % n - half) * SPACING, (i // n - half) * SPACING
        origins.append((gx, gy))
        t = re.sub(r' name="', f' name="r{i}_', tree)
        bodies.append(t)
    rep = max(2, int(round(n * SPACING / 0.25)))
    size = n * SPACING * 2.5
    out = (f'<mujoco model="crowd"><compiler angle="radian" autolimits="true"/><option timestep="0.005"/>'
           f'<visual><global offwidth="1600" offheight="900"/><quality shadowsize="8192" offsamples="4"/>'
           f'<headlight ambient="0.55 0.55 0.55" diffuse="0.55 0.55 0.55" specular="0.1 0.1 0.1"/><map znear="0.01" shadowclip="8" shadowscale="0.5"/></visual>'
           f'<default><geom type="box" group="2" condim="3"/></default>'
           f'<asset>{FLOOR.format(rep=rep * 5)}{assets}</asset>'
           f'<worldbody><light directional="true" castshadow="true" pos="0 0 3" dir="-0.4 -0.3 -1" diffuse="0.6 0.6 0.6"/>'
           f'<geom name="floor" type="plane" size="{size} {size} 0.05" material="grid" contype="0" conaffinity="0"/>{"".join(bodies)}</worldbody></mujoco>')
    return out, origins, st


def render(body: str, frames: np.ndarray, path: Path, gif: bool = False, size=(1600, 900)) -> Path:
    n = int(round(frames.shape[1] ** 0.5))
    xml, origins, st = crowd_xml(body, n)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, height=size[1], width=size[0], max_geom=20000)
    nq = frames.shape[2]
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [0.0, 0.0, st["height"] * 0.3]
    cam.azimuth, cam.elevation, cam.distance = 58.0, -24.0, 0.80 * n * SPACING + 0.7

    def shot(f):
        for i, (gx, gy) in enumerate(origins):
            q = frames[f, i].copy()
            q[0], q[1] = gx, gy                                    # 걸어간 거리는 빼고 제자리에 둔다(그림에서 서로 겹치지 않게 — 학습에서는 벌마다 따로 논다)
            d.qpos[i * nq:(i + 1) * nq] = q
        mujoco.mj_forward(m, d)
        r.update_scene(d, camera=cam)
        return Image.fromarray(r.render().copy())

    img = shot(frames.shape[0] - 1)
    img.save(path)
    if gif:
        ims = [shot(f).resize((size[0] // 2, size[1] // 2), Image.LANCZOS).quantize(colors=96, method=Image.Quantize.MEDIANCUT) for f in range(frames.shape[0])]
        ims[0].save(path.with_suffix(".gif"), save_all=True, append_images=ims[1:], duration=80, loop=0, optimize=True)
    r.close()
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--n", type=int, default=6)
    ap.add_argument("--seconds", type=float, default=4.0)
    ap.add_argument("--gif", action="store_true")
    a = ap.parse_args()
    run = Path(a.run)
    body, frames = rollout(run, a.n * a.n, a.seconds, every=4)
    out = render(body, frames, run / "crowd.png", gif=a.gif)
    print(f"[crowd] {out}  로봇 {a.n * a.n}대, 프레임 {frames.shape[0]}", flush=True)


if __name__ == "__main__":
    main()
