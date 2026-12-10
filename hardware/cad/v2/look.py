"""v2 겉모양 그림: 원근 카메라 + 바닥 그림자로 그린 '제품 사진' 같은 그림과 한 바퀴 도는 움짤.

    python -m cad.v2.look             # out/v2/look/hero.png · views.png · turn.gif
    python -m cad.v2.look --pose wave # 자세를 바꿔서(팔을 든 모습 등)

치수 검사용 그림(정사영 · 윤곽선)은 cad.render가 그리고, 이 파일은 모양을 보는 그림만 그린다. 이 파일의 숫자는 그림 설정(빛 · 카메라)이고 로봇 치수가 아니다.
"""
from __future__ import annotations

import os

os.environ.setdefault("MUJOCO_GL", "egl")

import copy
import math
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from cad import render
from cad.v2 import robot
from cad.v2.params import ROOT, load

OUT = ROOT / "out" / "v2" / "look"
MM = 0.001
GLOSS = {"phone": (0.9, 0.9, 0.25), "face": (0.0, 0.0, 0.0), "emblem": (0.0, 0.0, 0.0)}   # 이름 → (specular, shininess, reflectance)
GLOW = ("face", "emblem")                                             # 스스로 빛나는 것(화면의 눈, 가슴 장식) — 둘레에 빛 번짐을 더한다
FINE = {"tub": (0.005, 0.05), "lid": (0.008, 0.07)}                   # 이름 → 삼각망 허용 오차(mm) · 각(rad)
LIGHT = {"black": (0.46, 0.36, 0.80, 0.34), "white": (0.38, 0.30, 0.55, 0.16)}   # 색 묶음 → 둘레 빛 · 카메라 빛 · 주 조명 · 뒤쪽 조명(어두운 몸은 빛을 세게)


def scene_xml(items, tmp: Path, floor_z: float, size=(1200, 1500), ss: int = 2, theme: str = "black") -> str:
    bg = " ".join(f"{c:.3f}" for c in robot.THEMES[theme]["bg"])
    amb, head, key, rim = LIGHT[theme]
    assets, geoms = [], []
    for i, it in enumerate(items):
        tol, ang = FINE.get(it.name, (0.01, 0.10))                     # 곡면 몸통은 더 잘게 나눠야 얼룩이 없다(MuJoCo의 STL 한도는 면 20만 개)
        V, F = render.tessellate(copy.deepcopy(it.shape), tol, ang)   # 사본을 나눈다 — 한 번 잘게 나눈 형상은 다음에 굵게 나눠 달라고 해도 잘게 나온다
        if not len(V) or not len(F):
            continue
        p = tmp / f"m{i}.stl"
        render.write_stl(p, V, F)
        sp, sh, rf = GLOSS.get(it.name, (0.45, 0.45, 0.0) if theme == "black" else (0.35, 0.55, 0.0))
        glow = it.name in GLOW
        assets.append(f'<mesh name="m{i}" file="{p}" scale="{MM} {MM} {MM}" inertia="shell"/>')
        assets.append(f'<material name="c{i}" rgba="{" ".join(f"{c:.4g}" for c in it.rgba)}" specular="{sp}" shininess="{sh}" reflectance="{rf}" emission="{1 if glow else 0}"/>')
        geoms.append(f'<geom name="{"glow" if glow else "g"}{i}" type="mesh" mesh="m{i}" material="c{i}" contype="0" conaffinity="0"/>')
    return f"""
<mujoco>
  <compiler boundmass="1e-6" boundinertia="1e-12"/>
  <statistic extent="0.5" center="0 0 {(floor_z + 200) * MM:.4f}"/>
  <visual>
    <global offwidth="{size[0] * ss}" offheight="{size[1] * ss}"/>
    <map znear="0.02" zfar="60" shadowclip="1.2" shadowscale="0.7" haze="0"/>
    <quality shadowsize="8192" offsamples="8"/>
    <headlight ambient="{amb} {amb} {amb}" diffuse="{head} {head} {head}" specular="0.12 0.12 0.12"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="flat" rgb1="{bg}" rgb2="{bg}" width="32" height="192"/>
    <material name="floor" rgba="{bg} 1" specular="0.0" shininess="0.0" reflectance="0.10"/>
    {''.join(assets)}
  </asset>
  <worldbody>
    <light directional="true" castshadow="true" dir="-0.55 -0.45 -0.75" diffuse="{key} {key} {key}" specular="0.30 0.30 0.30"/>
    <light directional="true" castshadow="false" dir="0.6 0.5 -0.3" diffuse="{rim} {rim} {rim}" specular="0.10 0.10 0.10"/>
    <geom name="floor" type="plane" size="0 0 0.01" pos="0 0 {floor_z * MM:.5f}" material="floor" contype="0" conaffinity="0"/>
    {''.join(geoms)}
  </worldbody>
</mujoco>"""


class Studio:
    """장면 하나를 여러 방향에서 찍는다. 배경(하늘과 그림자 없는 바닥)은 한 색으로 맞춘다 — 바닥에는 그림자와 비친 모습만 남는다."""

    def __init__(self, items, floor_z: float, size=(1200, 1500), ss: int = 2, theme: str | None = None):
        self.size, self.ss, self.floor_z = size, ss, floor_z
        self.theme = theme or robot.THEME
        self.BG = np.array(robot.THEMES[self.theme]["bg"])
        self.glow_rgb = np.array(robot.THEMES[self.theme]["accent"][:3])
        with tempfile.TemporaryDirectory(prefix="v2_look_") as tmp:
            self.model = mujoco.MjModel.from_xml_string(scene_xml(items, Path(tmp), floor_z, size, ss, self.theme))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.renderer = mujoco.Renderer(self.model, size[1] * ss, size[0] * ss)
        self.floor_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self.glow_ids = [i for i in range(self.model.ngeom) if (mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, i) or "").startswith("glow")]

    def shot(self, azimuth: float, elevation: float = -12.0, distance: float = 1.30, look_z: float = 195.0, fovy: float = 22.0, look_xy=(0.0, 0.0)) -> Image.Image:
        """azimuth: 0 = 앞에서, 90 = 왼쪽에서(°). elevation: 음수면 위에서 내려다본다."""
        from PIL import ImageFilter
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [look_xy[0] * MM, look_xy[1] * MM, (self.floor_z + look_z) * MM]
        cam.distance, cam.azimuth, cam.elevation = distance, 180.0 + azimuth, elevation
        self.model.vis.global_.fovy = fovy
        self.renderer.update_scene(self.data, camera=cam)
        rgb = self.renderer.render().astype(float) / 255.0
        self.renderer.enable_segmentation_rendering()
        self.renderer.update_scene(self.data, camera=cam)
        seg = self.renderer.render()[..., 0]
        self.renderer.disable_segmentation_rendering()
        self.renderer.enable_depth_rendering()
        self.renderer.update_scene(self.data, camera=cam)
        depth = self.renderer.render()
        self.renderer.disable_depth_rendering()
        floor, sky = seg == self.floor_id, seg < 0
        sky = sky | (floor & (depth > distance + 1.2))                # 먼 바닥(지평선 쪽)은 배경색으로 — 그림자와 비친 모습은 로봇 둘레에만 있다
        floor = floor & ~sky
        if floor.any():
            ref = np.median(rgb[floor], axis=0)                       # 그림자 없는 바닥의 밝기
            d = rgb[floor] - ref
            d[np.abs(d).max(axis=1) < 0.03] = 0.0                     # 멀리 갈수록 조금씩 달라지는 바닥 밝기는 지운다
            rgb[floor] = np.clip(self.BG + d, 0.0, 1.0)
        rgb[sky] = self.BG
        glow = np.isin(seg, self.glow_ids)
        if glow.any():                                                # 빛 번짐: 빛나는 곳의 가림판을 흐리게 해서 그 색으로 더한다
            m = Image.fromarray((glow * 255).astype(np.uint8))
            wide = np.asarray(m.filter(ImageFilter.GaussianBlur(9 * self.ss))).astype(float) / 255.0
            tight = np.asarray(m.filter(ImageFilter.GaussianBlur(3 * self.ss))).astype(float) / 255.0
            halo = np.clip(0.75 * wide + 0.45 * tight, 0.0, 1.0)[..., None]
            rgb = rgb + halo * (self.glow_rgb - rgb) * 0.8
            rgb[glow] = np.clip(rgb[glow] * 0.35 + 0.65 * np.minimum(self.glow_rgb + 0.18, 1.0), 0.0, 1.0)
        img = Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8))
        return img.resize(self.size, Image.LANCZOS) if self.ss > 1 else img

    def close(self):
        self.renderer.close()


POSES = {
    "stand": {},
    "hello": {"r_shoulder_pitch": -142.0, "r_shoulder_roll": -30.0, "r_elbow": -32.0, "l_shoulder_roll": 8.0, "l_elbow": -18.0, "neck_pan": -10.0, "neck_tilt": -6.0,
              "l_hip_pitch": -8.0, "l_knee": 16.0, "l_ankle_pitch": -8.0, "r_hip_pitch": -8.0, "r_knee": 16.0, "r_ankle_pitch": -8.0},
    "walk": {"l_hip_pitch": -28.0, "l_knee": 34.0, "l_ankle_pitch": -6.0, "r_hip_pitch": 12.0, "r_knee": 10.0, "r_ankle_pitch": -22.0,
             "l_shoulder_pitch": 22.0, "l_elbow": -28.0, "r_shoulder_pitch": -24.0, "r_elbow": -34.0, "l_shoulder_roll": 6.0, "r_shoulder_roll": -6.0, "neck_tilt": -4.0},
}


def _scene(P, pose: str, sol=None, theme: str | None = None):
    sol = sol or (robot.posed_solids(P, POSES[pose]) if POSES[pose] else robot.solids(P))
    items = robot.look_items(P, sol, theme)
    if POSES[pose]:                                                   # 얼굴도 머리와 같이 움직인다
        from build123d import Pos, Rot
        from cad.v2 import upper
        jf = upper.joint_frames(P)
        loc = Pos(0, 0, 0)
        for j in upper.HEAD_JOINTS:
            ax, p = jf[j]
            ang = float(POSES[pose].get(j, 0.0))
            loc = loc * Pos(*p) * (Rot(Y=ang) if ax == 1 else Rot(Z=ang)) * Pos(*(-np.asarray(p)))
        items[-1] = render.Item("face", loc * upper.face(P), robot.THEMES[theme or robot.THEME]["face"])
    floor = min(s.bounding_box().min.Z for _, s, _ in sol)
    return sol, items, floor


def shots(P, pose: str = "stand", out: Path = OUT, sol=None, theme: str | None = None) -> dict:
    sol, items, floor = _scene(P, pose, sol, theme)
    out.mkdir(parents=True, exist_ok=True)
    tag = ("" if pose == "stand" else f"_{pose}") + ("" if (theme or robot.THEME) == robot.THEME else f"_{theme}")
    st = Studio(items, floor, theme=theme)
    paths = {"hero": out / f"hero{tag}.png"}
    st.shot(32.0, -10.0).save(paths["hero"])
    if pose == "stand":
        views = [st.shot(a, e) for a, e in ((0.0, -4.0), (32.0, -10.0), (90.0, -4.0), (148.0, -10.0), (180.0, -4.0))]
        W = sum(v.size[0] for v in views)
        sheet = Image.new("RGB", (W, views[0].size[1]), "white")
        x = 0
        for v in views:
            sheet.paste(v, (x, 0))
            x += v.size[0]
        paths["views"] = out / f"views{tag}.png"
        sheet.resize((W // 2, views[0].size[1] // 2), Image.LANCZOS).save(paths["views"])
        paths["front"] = out / f"front{tag}.png"
        st.shot(0.0, -2.0, distance=1.22, look_z=200.0).save(paths["front"])
    st.close()
    return paths


def arm_shots(P, out: Path = OUT, sol=None, theme: str | None = None) -> Path:
    """실제 색으로 왼팔(아래팔 소매 · 손)을 가까이서: 앞 · 앞 바깥 · 옆 · 뒤 안쪽 → arm.png."""
    from cad.v2 import upper
    sol, items, floor = _scene(P, "stand", sol, theme)
    g = upper.geom(P)
    zc = (g.R[2] + g.E[2] - P.arm.fore) / 2                           # 어깨에서 손끝까지의 가운데 높이
    st = Studio(items, floor, size=(700, 1000), ss=2, theme=theme)
    views = [st.shot(a, e, distance=0.56, look_z=zc - floor, look_xy=(float(g.E[0]), float(g.E[1]))) for a, e in ((0.0, -4.0), (40.0, -8.0), (90.0, -4.0), (205.0, -8.0))]
    st.close()
    W = sum(v.size[0] for v in views)
    sheet = Image.new("RGB", (W, views[0].size[1]), "white")
    x = 0
    for v in views:
        sheet.paste(v, (x, 0))
        x += v.size[0]
    out.mkdir(parents=True, exist_ok=True)
    path = out / "arm.png"
    sheet.resize((W * 3 // 4, views[0].size[1] * 3 // 4), Image.LANCZOS).save(path)
    return path


def turntable(P, pose: str = "stand", out: Path = OUT, frames: int = 48, sol=None, theme: str | None = None) -> Path:
    sol, items, floor = _scene(P, pose, sol, theme)
    st = Studio(items, floor, size=(480, 600), ss=2, theme=theme)
    ims = [st.shot(360.0 * i / frames, -10.0).convert("P", palette=Image.ADAPTIVE, colors=96) for i in range(frames)]
    st.close()
    tag = ("" if pose == "stand" else f"_{pose}") + ("" if (theme or robot.THEME) == robot.THEME else f"_{theme}")
    path = out / f"turn{tag}.gif"
    out.mkdir(parents=True, exist_ok=True)
    ims[0].save(path, save_all=True, append_images=ims[1:], duration=90, loop=0, optimize=True)
    return path


def sheets(out: Path = OUT) -> dict:
    """보고서에 싣는 묶음 그림 둘(이미 뽑아 둔 그림으로): poses.png = 앞 · 서 있는 모습 · 인사 · 걷는 자세, compare_ref.png = 처음 참고 그림과 나란히."""
    from cad.v2.params import ROOT

    def fit(path: Path, h: int, w: int) -> Image.Image:               # 높이 h로 줄이고 가운데 w만 남긴다
        im = Image.open(path).convert("RGB")
        im = im.resize((round(im.size[0] * h / im.size[1]), h), Image.LANCZOS)
        x = max((im.size[0] - w) // 2, 0)
        return im.crop((x, 0, x + min(w, im.size[0]), h))

    def row(ims: list) -> Image.Image:
        sheet = Image.new("RGB", (sum(i.size[0] for i in ims), ims[0].size[1]), "white")
        x = 0
        for i in ims:
            sheet.paste(i, (x, 0))
            x += i.size[0]
        return sheet

    paths = {"poses": out / "poses.png", "compare": out / "compare_ref.png"}
    row([fit(out / n, 828, 600) for n in ("front.png", "hero.png", "hero_hello.png", "hero_walk.png")]).save(paths["poses"])
    ref = Image.open(ROOT / "hardware" / "refs" / "front.png").convert("RGB")
    ref = ref.resize((round(ref.size[0] * 690 / ref.size[1]), 690), Image.LANCZOS)
    row([ref, fit(out / "front.png", 690, 500)]).save(paths["compare"])
    return paths


def main():
    if "sheets" in sys.argv:                                         # python -m cad.v2.look sheets — 세 자세를 다 뽑은 뒤에
        for k, p in sheets().items():
            print(k, p)
        return
    P = load()
    pose = sys.argv[sys.argv.index("--pose") + 1] if "--pose" in sys.argv else "stand"
    theme = sys.argv[sys.argv.index("--theme") + 1] if "--theme" in sys.argv else None
    sol, _, _ = _scene(P, pose, theme=theme)
    for k, p in shots(P, pose, sol=sol, theme=theme).items():
        print(k, p)
    if pose == "stand" and theme is None:
        print("arm", arm_shots(P, sol=sol))
    if "--no-turn" not in sys.argv:
        print("turn", turntable(P, pose, sol=sol, theme=theme))


if __name__ == "__main__":
    main()
