"""v2: 내보낸 정책으로 한 편의 시연 영상 — 서기 + 몸짓 → 앞으로 → 돌기 → 옆걸음 → 밀림 → 서기. CPU만 쓴다(보드와 같은 계산 `policy_net` + `cpu_walk.Plant`).

    python -m sim.v2.demo software/sim/v2/policy [--out docs/reports/v2_walk/demo.gif] [--size 380x470] [--fps 12.5]

폰 앱이 할 일(걷기 명령 · 몸짓 목표를 보낸다)을 대본이 대신한다. 그림은 실제 CAD 모양(out/v2/sim_mesh — python -m cad.v2.sim_export)이고 글자는 영어다(그림 글꼴에 한글이 없다).
"""
from __future__ import annotations

import argparse
import math
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

from sim.v2 import skeleton as sk  # noqa: E402
from sim.v2.cpu_walk import Plant, _profile_config  # noqa: E402
from sim.v2.policy_net import Policy  # noqa: E402

# 대본: (시작 초, 걷기 명령(앞 · 옆 · 돌기), 글자, 몸짓, 미는 속도(앞 · 옆))
SCRIPT = [(0.0, (0.0, 0.0, 0.0), "stand - arms and head gesturing", True, None),
          (4.0, (0.25, 0.0, 0.0), "walk forward 0.25 m/s", True, None),
          (9.0, (0.0, 0.0, 0.8), "turn left 0.8 rad/s", True, None),
          (11.2, (0.0, 0.0, -0.8), "turn right 0.8 rad/s", True, None),
          (13.4, (0.0, 0.15, 0.0), "side step 0.15 m/s", False, None),
          (16.4, (0.2, 0.0, 0.0), "walk 0.2 m/s - pushed sideways 0.3 m/s", False, (0.0, 0.3)),
          (20.4, (0.0, 0.0, 0.0), "stand", False, None)]
END = 22.4
FLOOR = ('<asset><texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="64" height="384"/>'
         '<texture name="grid" type="2d" builtin="checker" rgb1="1 1 1" rgb2="0.90 0.90 0.90" width="256" height="256"/>'
         '<material name="grid" texture="grid" texrepeat="10 10" texuniform="true"/></asset>\n'
         '  <visual><global offwidth="1280" offheight="1280"/><headlight ambient="0.75 0.75 0.75" diffuse="0.35 0.35 0.35" specular="0 0 0"/></visual>\n'
         '  <worldbody>\n    <geom name="floor" type="plane" size="0 0 0.05" material="grid" contype="0" conaffinity="0"/>')


def run(folder, script=SCRIPT, end: float = END, seed: int = 4) -> dict:
    """대본대로 돌린다. 돌려주는 값: 프레임(qpos, 제어 주기마다) · 구간 글자 · 넘어졌는지 · 구간마다의 평균 속도."""
    pol = Policy(folder)
    S = pol.spec
    plant = Plant(S)
    hz, dec = S["policy_hz"], S["plant"]["decimation"]
    ges = S.get("gesture_joints", [])
    gid = [S["joints"].index(j) for j in ges]
    jid = [mujoco.mj_name2id(plant.m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in ges]
    lo, hi = plant.m.jnt_range[jid, 0] + 0.15, plant.m.jnt_range[jid, 1] - 0.15
    rest = pol.default[gid].astype(float)
    rng = np.random.default_rng(seed)
    g_cur, g_goal = rest.copy(), rest.copy()
    frames, labels, vel, fell = [], [], {}, False
    for k in range(int(round(end * hz))):
        t = k / hz
        seg = max(i for i, row in enumerate(script) if row[0] <= t + 1e-9)
        _t0, cmd, label, moving, kick = script[seg]
        if kick and abs(t - (script[seg][0] + 1.5)) < 0.5 / hz:                      # 구간이 시작하고 1.5초 뒤에 민다
            plant.push(kick)
        s = plant.read()
        plant.write(S["action_joints"], pol.step(s["gyro"], s["gravity"], s["q"], s["qd"], cmd, g_cur if ges else None))
        if ges:
            plant.write(ges, g_cur)
        for _ in range(dec):
            plant.step()
        if ges:                                                                    # 몸짓: 1.5초마다 새 목표(쉬는 구간에는 서기 자세로), 초당 2.5 rad씩 다가간다
            if k % int(1.5 * hz) == 0:
                g_goal = rest + 0.6 * (rng.uniform(lo, hi) - rest) if moving else rest
            g_cur = g_cur + np.clip(g_goal - g_cur, -2.5 / hz, 2.5 / hz)
        pos, vb, up = plant.base()
        vel.setdefault(seg, []).append([vb[0], vb[1], plant.d.qvel[5]])
        frames.append(plant.d.qpos.copy())
        labels.append(label + ("   << push" if kick and 0.0 <= t - (script[seg][0] + 1.5) < 0.6 else ""))
        if up < 0.5:
            fell = True
            break
    return {"frames": np.array(frames), "labels": labels, "fell": fell, "hz": hz, "body": S["body"], "spec": S,
            "speeds": {script[i][2]: [float(x) for x in np.mean(v[len(v) // 3:], axis=0)] for i, v in vel.items()}}


def render(R: dict, path: Path, size=(380, 470), fps: float = 12.5, view=(140.0, -10.0, 0.85), colors: int = 48) -> Path:
    xml, st = sk.model_xml(R["body"], _profile_config(R["spec"]), visual=True)
    m = mujoco.MjModel.from_xml_string(xml.replace("<worldbody>", FLOOR))
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, height=size[1], width=size[0])
    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 15)
    small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 12)
    every = max(1, int(round(R["hz"] / fps)))
    ims, look = [], None
    for i in range(0, len(R["frames"]), every):
        q = R["frames"][i]
        d.qpos[:] = q
        mujoco.mj_forward(m, d)
        look = q[:2].copy() if look is None else look + 0.25 * (q[:2] - look)        # 카메라는 로봇을 부드럽게 따라간다
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [look[0], look[1], st["height"] * 0.5]
        cam.azimuth, cam.elevation, cam.distance = view
        r.update_scene(d, camera=cam)
        im = Image.fromarray(r.render().copy())
        dr = ImageDraw.Draw(im)
        dr.text((10, 8), R["labels"][i], fill=(200, 30, 30) if "push" in R["labels"][i].split("<<")[-1] and "<<" in R["labels"][i] else (20, 20, 20), font=font)
        dr.text((10, 28), f"t = {i / R['hz']:4.1f} s   (simulation, exported policy on CPU)", fill=(110, 110, 110), font=small)
        ims.append(im.quantize(colors=colors, method=Image.Quantize.MEDIANCUT))
    r.close()
    ims[0].save(path, save_all=True, append_images=ims[1:], duration=int(round(1000 * every / R["hz"])), loop=0, optimize=True)
    return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--out", default=None)
    ap.add_argument("--size", default="380x470")
    ap.add_argument("--fps", type=float, default=12.5)
    a = ap.parse_args()
    R = run(a.folder)
    out = Path(a.out) if a.out else Path(a.folder) / "demo.gif"
    render(R, out, tuple(int(x) for x in a.size.split("x")), a.fps)
    print(f"[demo] {out}  {len(R['frames']) / R['hz']:.1f}초, 넘어짐 {R['fell']}")
    for label, v in R["speeds"].items():
        print(f"  {label:42s} 앞 {v[0]:+.2f} 옆 {v[1]:+.2f} 돌기 {v[2]:+.2f}")


if __name__ == "__main__":
    main()
