"""v2: 학습한 정책이 걷는 모습을 움짤로.

    .venv-rl/bin/python -m sim.v2.play out/v2/rl/S_s1 [--vx 0.2] [--vy 0] [--wz 0] [--seconds 8] [--kick 0.4] [--gesture] [--view front|side|quarter]

학습 환경(GPU)에서 한 벌을 돌려 자세를 기록하고, 같은 모델을 CPU MuJoCo로 그린다(오프스크린). 결과는 <run>/walk_<vx>[…].gif.
설계 모델 'D'는 실제 CAD 모양으로 그린다(out/v2/sim_mesh/의 삼각망 — python -m cad.v2.sim_export. 없으면 충돌 모양 그대로). 충돌은 그 부품들의 볼록 껍질이 한다.
--kick v: 가운데 시각에 몸 전체 속도를 옆으로 v m/s 바꾼다(밀림 회복을 눈으로 본다). --gesture: 팔 · 목이 무작위 몸짓을 한다(본 학습의 정책만).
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


def rollout(run: Path, vx: float, seconds: float, kick_v: float = 0.0, device="cuda:0", seed=3, command=None, gesture: bool | None = None):
    meta = json.loads((run / "run.json").read_text(encoding="utf-8"))
    body = meta["body"]
    Y = sk.run_config(run)
    cfg = make_env_cfg(body, num_envs=1, play=True, command=command or (vx, 0.0, 0.0), Y=Y, gesture=gesture)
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


VIEWS = {"quarter": (140.0, -10.0, 0.80), "front": (180.0, -6.0, 0.80), "side": (90.0, -6.0, 0.80)}      # 보는 방향: 방위각 · 올려본 각 · 거리


def gif(body: str, q: np.ndarray, path: Path, caption: str, every: int = 2, size=(520, 640), kick_frame=None, view: str = "quarter"):
    Y = sk.sizing()
    xml, st = sk.model_xml(body, Y, visual=True)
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
        cam.azimuth, cam.elevation, cam.distance = VIEWS[view]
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
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--gesture", action="store_true")
    ap.add_argument("--view", default="quarter", choices=sorted(VIEWS))
    ap.add_argument("--size", default="520x640", help="그림 크기(가로x세로)")
    ap.add_argument("--every", type=int, default=2, help="몇 걸음마다 한 장(2 = 초당 25장)")
    ap.add_argument("--out", default=None, help="저장할 파일(없으면 <run>/walk_….gif)")
    a = ap.parse_args()
    size = tuple(int(x) for x in a.size.split("x"))
    for run in a.run:
        run = Path(run)
        body, q, fell = rollout(run, a.vx, a.seconds, a.kick, command=(a.vx, a.vy, a.wz), gesture=True if a.gesture else None)
        dist = float(np.hypot(q[-1][0] - q[0][0], q[-1][1] - q[0][1]))
        cmd = f"{a.vx:.2f} m/s" + (f", side {a.vy:.2f}" if a.vy else "") + (f", turn {a.wz:.1f} rad/s" if a.wz else "")
        cap = f"{run.name}  cmd {cmd}" + (f", push {a.kick:.1f} m/s" if a.kick else "") + (", gestures" if a.gesture else "")
        tag = f"walk_{a.vx:.2f}" + (f"_y{a.vy:.2f}" if a.vy else "") + (f"_w{a.wz:.1f}" if a.wz else "") + (f"_kick{a.kick:.1f}" if a.kick else "") + ("_gesture" if a.gesture else "") \
            + ("" if a.view == "quarter" else f"_{a.view}")
        out = Path(a.out) if a.out else run / f"{tag}.gif"
        gif(body, q, out, cap, every=a.every, size=size, kick_frame=len(q) // 2 if a.kick else None, view=a.view)
        print(f"[play] {out}  {dist:.2f} m in {a.seconds:.0f} s ({dist / a.seconds:.2f} m/s), 넘어짐 {fell}", flush=True)


if __name__ == "__main__":
    main()
