"""v2 크기 정하기: 학습한 정책이 걷는 모습을 움짤로.

    .venv-rl/bin/python -m sim.v2.play out/v2/rl/S_s1 [--vx 0.2] [--seconds 8] [--kick 0.4]

학습 환경(GPU)에서 한 벌을 돌려 자세를 기록하고, 같은 모델을 CPU MuJoCo로 그린다(오프스크린). 결과는 <run>/walk_<vx>[_kick<v>].gif.
--kick v: 가운데 시각에 몸 전체 속도를 옆으로 v m/s 바꾼다(밀림 회복을 눈으로 본다).
"""
from __future__ import annotations

import argparse
import json
import os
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
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

from sim.v2 import skeleton as sk  # noqa: E402
from sim.v2.evaluate import HZ, checkpoint  # noqa: E402
from sim.v2.task import make_env_cfg  # noqa: E402
from sim.v2.train import runner_cfg  # noqa: E402

FLOOR = ('<asset><texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="64" height="384"/>'
         '<texture name="grid" type="2d" builtin="checker" rgb1="1 1 1" rgb2="0.90 0.90 0.90" width="256" height="256"/>'
         '<material name="grid" texture="grid" texrepeat="10 10" texuniform="true"/></asset>\n'
         '  <visual><global offwidth="1280" offheight="1280"/><headlight ambient="0.75 0.75 0.75" diffuse="0.35 0.35 0.35" specular="0 0 0"/></visual>\n'
         '  <worldbody>\n    <geom name="floor" type="plane" size="0 0 0.05" material="grid" contype="0" conaffinity="0"/>')


def rollout(run: Path, vx: float, seconds: float, kick_v: float = 0.0, device="cuda:0", seed=3):
    meta = json.loads((run / "run.json").read_text(encoding="utf-8"))
    body = meta["body"]
    Y = sk.sizing()
    cfg = make_env_cfg(body, num_envs=1, play=True, command=(vx, 0.0, 0.0), Y=Y)
    cfg.seed = seed
    cfg.events["reset_base"].params["pose_range"] = {}            # 원점에서 앞(+x)을 보고 시작
    agent = runner_cfg(seed, 1, "play")
    configure_torch_backends()
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=device, render_mode=None), clip_actions=agent.clip_actions)
    runner = MjlabOnPolicyRunner(env, asdict(agent), device=device)
    runner.load(str(checkpoint(run)), load_cfg={"actor": True}, strict=True, map_location=device)
    policy = runner.get_inference_policy(device=device)
    robot = env.unwrapped.scene["robot"]
    names = list(robot.joint_names)
    order = [names.index(j) for j in sk.joints(sk.links(body, Y))]
    obs, _ = env.reset()
    n = int(round(seconds * HZ))
    q, fell = [], False
    for i in range(n):
        if kick_v and i == n // 2:
            vel = robot.data.root_link_vel_w.clone()
            vel[:, 1] += kick_v
            robot.write_root_link_velocity_to_sim(vel)
        with torch.no_grad():
            act = policy(obs)
        obs, _r, dones, _e = env.step(act)
        fell |= bool(dones.any())
        pos = (robot.data.root_link_pos_w - env.unwrapped.scene.env_origins)[0].cpu().numpy()
        quat = robot.data.root_link_quat_w[0].cpu().numpy()
        q.append(np.concatenate([pos, quat, robot.data.joint_pos[0, order].cpu().numpy()]))
    env.close()
    return body, np.array(q), fell


def gif(body: str, q: np.ndarray, path: Path, caption: str, every: int = 2, size=(520, 640), kick_frame=None):
    Y = sk.sizing()
    xml, st = sk.model_xml(body, Y)
    m = mujoco.MjModel.from_xml_string(xml.replace("<worldbody>", FLOOR))
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, height=size[1], width=size[0])
    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 22)
    frames = []
    for i in range(0, len(q), every):
        d.qpos[:] = q[i]
        mujoco.mj_forward(m, d)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [q[i][0], q[i][1], st["height"] * 0.5]
        cam.azimuth, cam.elevation, cam.distance = 130, -10, 0.85
        r.update_scene(d, camera=cam)
        im = Image.fromarray(r.render().copy())
        dr = ImageDraw.Draw(im)
        dr.text((12, 10), caption, fill=(20, 20, 20), font=font)
        dr.text((12, 38), f"t = {i / HZ:4.1f} s", fill=(90, 90, 90), font=font)
        if kick_frame is not None and kick_frame <= i < kick_frame + HZ // 2:
            dr.text((12, 66), "push!", fill=(200, 30, 30), font=font)
        frames.append(im.quantize(colors=64, method=Image.Quantize.MEDIANCUT))
    r.close()
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=int(1000 * every / HZ), loop=0, optimize=True)
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="+")
    ap.add_argument("--vx", type=float, default=0.2)
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--kick", type=float, default=0.0)
    a = ap.parse_args()
    for run in a.run:
        run = Path(run)
        body, q, fell = rollout(run, a.vx, a.seconds, a.kick)
        dist = float(q[-1][0] - q[0][0])
        cap = f"{run.name}  cmd {a.vx:.2f} m/s" + (f", push {a.kick:.1f} m/s" if a.kick else "")
        out = run / (f"walk_{a.vx:.2f}" + (f"_kick{a.kick:.1f}" if a.kick else "") + ".gif")
        gif(body, q, out, cap, kick_frame=len(q) // 2 if a.kick else None)
        print(f"[play] {out}  {dist:.2f} m in {a.seconds:.0f} s ({dist / a.seconds:.2f} m/s), 넘어짐 {fell}", flush=True)


if __name__ == "__main__":
    main()
