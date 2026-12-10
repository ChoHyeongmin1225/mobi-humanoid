"""v2: 한꺼번에 도는 로봇들을 한 장면에 — 학습이 로봇 수천 대를 GPU에서 나란히 돌린다는 것을 그림으로.

    .venv-rl/bin/python -m sim.v2.crowd out/v2/rl/D_s1 [--n 6] [--seconds 4] [--gif]

학습 환경(GPU)에서 벌 n × n개를 무작위 명령으로 걷게 하고(벌마다 방향 · 속도 · 서보 값이 다르다), 그 자세를 실제 CAD 모양으로 한 장면에 그린다.
결과는 <run>/crowd.png(--gif면 crowd.gif도). 그림 속 로봇은 n × n대지만 학습은 같은 방법으로 4,096대를 돌린다.

    .venv-rl/bin/python -m sim.v2.crowd out/v2/rl/D_s1_e --mp4 [--n 64] [--before 0] [--out 파일.mp4]

--mp4: 학습 한 묶음 전체(64 × 64 = 4,096대)가 학습 때처럼 움직이는 영상 — 최신 저장본의 정책에 탐색 잡음을 더하고, 벌마다 무작위 걷기 명령 · 밀기 · 몸짓 · 관측 잡음 ·
서보와 IMU의 흔들림을 건다(교육 과정은 끝 값). 학습 프로세스에는 화면이 없으므로 같은 환경을 따로 띄워 그 저장본으로 돌린 것이다. --before N이면 앞에 N번째 저장본(0 = 학습 전)의
장면을 4초 붙인다. 로봇은 저마다 자기 칸 안에 붙들어 그린다(걸어간 거리의 느린 성분을 뺀다 — 학습에서는 벌마다 따로 논다). 로봇 한 대의 모델을 벌 수만큼 겹쳐 그린다(mjv_addGeoms).
"""
from __future__ import annotations

import argparse
import json
import math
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


# ---------------------------------------------------------------- 학습 한 묶음 전체의 영상(mp4)
def rollout_train(run: Path, n_envs: int, seconds: float, every: int = 2, ckpt: Path | None = None, skip_s: float = 0.0, device="cuda:0", seed=9):
    """학습 때처럼 굴린 기록: (프레임, 벌, 7 + 관절 수) float32와 '그 프레임에 다시 시작했는가'(프레임, 벌).

    평가 모드의 환경(교육 과정의 끝 값)에 학습의 것을 다시 건다 — 관측 잡음, 밀기, 무작위 몸짓, 그리고 정책 출력에 그 저장본의 탐색 잡음.
    """
    from sim.v2 import task as T
    meta = json.loads((run / "run.json").read_text(encoding="utf-8"))
    body = meta["body"]
    Y = sk.run_config(run)
    cfg = make_env_cfg(body, num_envs=n_envs, play=True, Y=Y, gesture=True if Y.get("task", {}).get("arms") == "gesture" else None)
    cfg.seed = seed
    cfg.events["reset_base"].params["pose_range"] = {"yaw": (-3.14, 3.14)}
    cfg.observations["actor"].enable_corruption = True
    pu = Y["train"]["push"]
    cfg.events["push_robot"] = T.EventTermCfg(func=T.mdp.push_by_setting_velocity, mode="interval", interval_range_s=tuple(pu["interval_s"]),
                                              params={"velocity_range": {"x": (-pu["v"], pu["v"]), "y": (-pu["v"], pu["v"])}})
    agent = runner_cfg(seed, 1, "crowd")
    configure_torch_backends()
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=device, render_mode=None), clip_actions=agent.clip_actions)
    runner = MjlabOnPolicyRunner(env, asdict(agent), device=device)
    ck = Path(ckpt) if ckpt else checkpoint(run)
    runner.load(str(ck), load_cfg={"actor": True}, strict=True, map_location=device)
    policy = runner.get_inference_policy(device=device)
    std = torch.load(ck, map_location=device, weights_only=False)["actor_state_dict"]["distribution.std_param"].flatten()
    robot = env.unwrapped.scene["robot"]
    names = list(robot.joint_names)
    order = [names.index(j) for j in sk.joints(sk.links(body, Y))]
    obs, _ = env.reset()
    frames, resets = [], []
    again = torch.zeros(n_envs, dtype=torch.bool, device=device)
    for i in range(int(round((seconds + skip_s) * HZ))):
        with torch.no_grad():
            act = policy(obs)
            act = act + std * torch.randn_like(act)                              # 학습 때의 탐색 잡음
        obs, _r, dones, _e = env.step(act)
        again |= dones.bool()
        if i >= int(round(skip_s * HZ)) and i % every == 0:
            pos = (robot.data.root_link_pos_w - env.unwrapped.scene.env_origins)
            frames.append(torch.cat([pos, robot.data.root_link_quat_w, robot.data.joint_pos[:, order]], dim=1).float().cpu().numpy())
            resets.append(again.cpu().numpy().copy())
            again[:] = False
    env.close()
    return body, np.array(frames), np.array(resets), ck


def _ease(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return x * x * (3 - 2 * x)


def video(run: Path, n: int = 64, path: Path | None = None, before: int | None = 0, seconds: float = 14.0, fps: int = 25, size=(1600, 900), spacing: float = 0.55, tau: float = 1.0) -> Path:
    """학습 한 묶음(n × n대)의 영상. 앞에 before번째 저장본의 장면 4초(없으면 건너뜀), 이어서 최신 저장본의 장면 seconds초 — 가까이에서 시작해 전체가 보이게 물러난다."""
    import imageio_ffmpeg
    from PIL import ImageDraw, ImageFont
    every = int(round(HZ / fps))
    segs = []
    total = json.loads((run / "run.json").read_text(encoding="utf-8")).get("iters")
    if before is not None and (run / f"model_{before}.pt").exists():
        body, F, R, ck = rollout_train(run, n * n, 4.0, every, ckpt=run / f"model_{before}.pt")
        segs.append((F, R, "before training - iteration 0" if before == 0 else f"early in training - iteration {before:,}"))
    body, F, R, ck = rollout_train(run, n * n, seconds, every, skip_s=2.0)
    it = int(re.findall(r"\d+", ck.name)[-1])
    segs.append((F, R, f"training now - iteration {it:,}" + (f" of {total:,}" if total else "")))
    # ---- 그림 모델: 로봇 한 대 + 바닥. 벌마다 자세를 넣고 장면에 겹쳐 그린다
    xml, st = sk.model_xml(body, sk.run_config(run), visual=True)
    head = (f'<visual><global offwidth="{size[0]}" offheight="{size[1]}"/><quality shadowsize="4096" offsamples="4"/>'
            f'<headlight ambient="0.55 0.55 0.55" diffuse="0.55 0.55 0.55" specular="0.1 0.1 0.1"/></visual>')
    xml = xml.replace("<asset>", head + "<asset>" + FLOOR.format(rep=8), 1)
    xml = xml.replace("<worldbody>", '<worldbody><light directional="true" castshadow="false" pos="0 0 3" dir="-0.4 -0.3 -1" diffuse="0.6 0.6 0.6"/>'
                      '<geom name="floor" type="plane" size="0 0 0.05" material="grid" contype="0" conaffinity="0"/>', 1)
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    N = n * n
    m.stat.extent = 1.0                                                          # 아래 거리 값들을 m 단위로 쓰려고
    m.vis.map.znear, m.vis.map.zfar = 0.05, 60.0 + 6.0 * n * spacing
    m.vis.map.fogstart, m.vis.map.fogend = 1.6 * n * spacing + 6.0, 50.0 + 5.0 * n * spacing      # 먼 바닥은 하늘 색으로 스민다(지평선에 격자 선이 뭉쳐 흰 띠가 된다)
    m.vis.rgba.fog[:] = [0.16, 0.42, 0.72, 1.0]
    half = (n - 1) / 2.0
    org = np.array([((i % n - half) * spacing, (i // n - half) * spacing) for i in range(N)])
    r = mujoco.Renderer(m, height=size[1], width=size[0], max_geom=60 * N + 1000)
    opt, pert = mujoco.MjvOption(), mujoco.MjvPerturb()
    r.scene.flags[mujoco.mjtRndFlag.mjRND_FOG] = True
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    L = n * spacing / 2
    az0 = 58.0
    ux, uy = math.cos(math.radians(az0)), math.sin(math.radians(az0))
    near, mid, far = np.array([-0.55 * L * ux, -0.55 * L * uy, 0.16]), np.array([-0.30 * L * ux, -0.30 * L * uy, 0.10]), np.array([0.0, 0.0, 0.10])
    wide = 0.62 * n * spacing + 2.5
    big = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 30)
    mid_f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24)
    small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 19)
    path = Path(path) if path else run / "crowd.mp4"
    wr = imageio_ffmpeg.write_frames(str(path), size, fps=fps, codec="libx264", pix_fmt_out="yuv420p", macro_block_size=2, quality=None,
                                     output_params=["-crf", "23", "-preset", "medium", "-movflags", "+faststart"])
    wr.send(None)
    for si, (F, R, label) in enumerate(segs):
        last = si == len(segs) - 1
        c = F[0, :, :2].copy()                                                   # 걸어간 거리의 느린 성분(칸 안에 붙들어 그리려고 뺀다)
        for f in range(F.shape[0]):
            t = f / fps
            dxy = F[f, :, :2]
            c += (dxy - c) * min(1.0, 1.0 / (fps * tau))
            c[R[f]] = dxy[R[f]]                                                  # 다시 시작한 벌은 제자리에서
            if last:                                                             # 가까이(4초) → 물러나며(6초) → 전체(나머지, 천천히 돈다)
                k = _ease((t - 4.0) / 6.0)
                look = near + (far - near) * k
                cam.distance = 2.4 + (wide - 2.4) * k ** 1.5
                cam.elevation = -11.0 + (-26.0 + 11.0) * k
                cam.azimuth = az0 + 5.0 * max(0.0, t - 10.0) / max(1e-6, F.shape[0] / fps - 10.0)
            else:
                look, cam.distance, cam.elevation, cam.azimuth = mid, 7.0, -17.0, az0
            cam.lookat[:] = look
            q = F[f].astype(np.float64)
            q[:, 0:2] = org + (dxy - c)
            d.qpos[:] = q[0]
            mujoco.mj_kinematics(m, d)
            r.update_scene(d, camera=cam)
            for i in range(1, N):
                d.qpos[:] = q[i]
                mujoco.mj_kinematics(m, d)
                mujoco.mjv_addGeoms(m, d, opt, pert, mujoco.mjtCatBit.mjCAT_DYNAMIC, r.scene)
            im = Image.fromarray(r.render())
            dr = ImageDraw.Draw(im)
            dr.text((28, 22), f"Mobi v2  -  {N:,} robots simulated in parallel (one training run)", fill=(255, 255, 255), font=big)
            dr.text((28, 64), label, fill=(190, 255, 235), font=mid_f)
            dr.text((28, size[1] - 40), "each robot: its own random walk command, pushes, arm/head gestures, servo friction, battery voltage, IMU error", fill=(225, 235, 250), font=small)
            wr.send(np.asarray(im).tobytes())
    wr.close()
    r.close()
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--n", type=int, default=None)
    ap.add_argument("--seconds", type=float, default=None)
    ap.add_argument("--gif", action="store_true")
    ap.add_argument("--mp4", action="store_true", help="학습 한 묶음 전체가 학습 때처럼 움직이는 영상")
    ap.add_argument("--before", type=int, default=0, help="--mp4: 앞에 붙일 저장본의 번째(0 = 학습 전, -1 = 붙이지 않음)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    run = Path(a.run)
    if a.mp4:
        out = video(run, a.n or 64, Path(a.out) if a.out else None, None if a.before < 0 else a.before, a.seconds or 14.0)
        print(f"[crowd] {out}", flush=True)
        return
    a.n, a.seconds = a.n or 6, a.seconds or 4.0
    body, frames = rollout(run, a.n * a.n, a.seconds, every=4)
    out = render(body, frames, run / "crowd.png", gif=a.gif)
    print(f"[crowd] {out}  로봇 {a.n * a.n}대, 프레임 {frames.shape[0]}", flush=True)


if __name__ == "__main__":
    main()
