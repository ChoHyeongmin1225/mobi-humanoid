"""오프스크린 렌더(MuJoCo EGL, 정사영) + 윤곽선.

build123d 형상을 삼각망으로 바꿔 MuJoCo 장면에 넣고 색·깊이·분할 버퍼를 받는다.
깊이 단차, 면 꺾임, 부품 경계에 어두운 선을 그려 CAD 그림처럼 만든다.
화면 창은 띄우지 않는다(MUJOCO_GL=egl).

이 파일의 숫자는 그림 설정(픽셀, 빛, 선 굵기)이고 로봇 치수가 아니다.
"""
from __future__ import annotations

import os

os.environ.setdefault("MUJOCO_GL", "egl")

import tempfile
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

MM = 0.001  # MuJoCo 장면은 m 단위


@dataclass
class Item:
    """그릴 것 하나: 이름, build123d 형상(또는 (V, F) 배열), 색."""

    name: str
    shape: object
    rgba: tuple = (0.62, 0.64, 0.68, 1.0)


def tessellate(shape, tol: float = 0.02, ang: float = 0.15):
    """형상 → (꼭짓점 N×3, 삼각형 M×3). 이미 (V, F)면 그대로."""
    if isinstance(shape, tuple):
        return np.asarray(shape[0], float), np.asarray(shape[1], int)
    verts, tris = shape.tessellate(tol, ang)
    V = np.array([tuple(v) for v in verts], dtype=float)
    F = np.array(tris, dtype=int).reshape(-1, 3)
    return V, F


def write_stl(path, V, F) -> None:
    """이진 STL(float32)."""
    tri = V[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(n, axis=1)
    n[ln > 0] /= ln[ln > 0, None]
    rec = np.zeros(len(F), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"] = n
    rec["v"] = tri
    with open(path, "wb") as f:
        f.write(b"phone_humanoid".ljust(80, b" "))
        f.write(np.uint32(len(F)).tobytes())
        f.write(rec.tobytes())


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def view_basis(direction, up):
    """보는 방향(물체 → 카메라)과 화면 위쪽 → (화면 x, 화면 y, 카메라 z)."""
    d = _unit(direction)
    u = np.asarray(up, float)
    u = _unit(u - u.dot(d) * d)
    x = np.cross(u, d)
    return x, u, d


def _fmt(v):
    return " ".join(f"{c:.6g}" for c in v)


SHADOW_MAP = 8192          # 그림자 지도 한 변(텍셀)
SHADOW_SOFT = 0.75         # 바닥 그림자 진하기(0 = 없음, 1 = 바닥 밝기 비 그대로)


def render_view(items, direction, up, px: int = 900, margin: float = 0.08, ss: int = 2,
                edges: bool = True, bounds=None, ppm: float | None = None,
                shadow: bool = False, floor_z: float | None = None, light_dir=None):
    """한 방향 정사영 그림(H×W×3 uint8)과 정보(mm당 픽셀, 화면 원점)를 돌려준다.

    bounds: 화면에 담을 (min xyz, max xyz) mm. 없으면 items 전체.
    ppm: mm당 픽셀을 고정(여러 방향 그림의 축척을 맞출 때). 없으면 px에 맞춘다.
    shadow: 주 조명이 그림자를 드리운다(부품끼리). floor_z(mm)를 주면 그 높이 바닥에 진 그림자만 흰 배경 위에 얹는다
    (바닥 자체는 배경과 같은 흰색 — 바닥 밝기 비로 그림자만 남김). light_dir: 주 조명이 가는 방향(world).
    """
    pairs = [(tessellate(it.shape), it) for it in items]
    pairs = [(m, it) for m, it in pairs if len(m[0]) and len(m[1])]  # 빈 형상(잘라서 없어진 것)은 뺀다
    meshes, items = [m for m, _ in pairs], [it for _, it in pairs]
    allv = np.vstack([m[0].reshape(-1, 3) for m in meshes])
    if bounds is None:
        lo, hi = allv.min(0), allv.max(0)
    else:
        lo, hi = np.asarray(bounds[0], float), np.asarray(bounds[1], float)
    cx, cy, cz = view_basis(direction, up)
    corners = np.array([[a, b, c] for a in (lo[0], hi[0]) for b in (lo[1], hi[1]) for c in (lo[2], hi[2])])
    pu, pv = corners @ cx, corners @ cy
    w, h = pu.max() - pu.min(), pv.max() - pv.min()
    w, h = max(w, 1e-3), max(h, 1e-3)
    scale = ppm if ppm else px / max(w, h) / (1 + 2 * margin)  # px per mm (출력 해상도 기준)
    W = int(np.ceil(w * scale * (1 + 2 * margin)))
    H = int(np.ceil(h * scale * (1 + 2 * margin)))
    W += W % 2
    H += H % 2
    center = (lo + hi) / 2
    # 화면 중심이 투영 bbox 중심이 되게 맞춘다
    uc, vc = (pu.max() + pu.min()) / 2, (pv.max() + pv.min()) / 2
    center = center + cx * (uc - center @ cx) + cy * (vc - center @ cy)
    extent = float(np.linalg.norm(hi - lo)) + 1.0
    cam_pos = center + cz * (2.0 * extent)
    light_dir = -_unit(cz + 0.6 * cy - 0.45 * cx) if light_dir is None else _unit(np.asarray(light_dir, float))
    # 그림자 판은 머리 위 조명을 줄이고 주 조명을 세게(그림자가 보이게)
    amb, head, key = (0.30, 0.22, 0.62) if shadow else (0.42, 0.45, 0.32)
    floor = floor_z is not None

    with tempfile.TemporaryDirectory(prefix="ph_render_") as tmp:
        assets, geoms = [], []
        for i, ((V, F), it) in enumerate(zip(meshes, items)):
            p = Path(tmp) / f"m{i}.stl"
            write_stl(p, V, F)
            assets.append(f'<mesh name="m{i}" file="{p}" scale="{MM} {MM} {MM}" inertia="shell"/>')
            assets.append(f'<material name="c{i}" rgba="{_fmt(it.rgba)}" specular="0.15" shininess="0.25"/>')
            geoms.append(f'<geom name="g{i}" type="mesh" mesh="m{i}" material="c{i}" contype="0" conaffinity="0"/>')
        if floor:
            half = 4.0 * extent * MM
            assets.append('<material name="floor" rgba="1 1 1 1" specular="0" shininess="0"/>')
            geoms.append(f'<geom name="floor" type="plane" size="{half:.6g} {half:.6g} 0.001" '
                         f'pos="{_fmt(np.array([center[0], center[1], floor_z]) * MM)}" material="floor" contype="0" conaffinity="0"/>')
        Ws, Hs = W * ss, H * ss
        xml = f"""
<mujoco>
  <compiler boundmass="1e-6" boundinertia="1e-12"/>
  <statistic extent="{extent * MM:.6g}" center="{_fmt(center * MM)}"/>
  <visual>
    <global offwidth="{Ws}" offheight="{Hs}"/>
    <map znear="0.01" zfar="20"/>
    <quality shadowsize="{SHADOW_MAP if shadow else 0}"/>
    <headlight ambient="{amb} {amb} {amb}" diffuse="{head} {head} {head}" specular="0.05 0.05 0.05"/>
  </visual>
  <asset>{''.join(assets)}</asset>
  <worldbody>
    <light directional="true" castshadow="{'true' if shadow else 'false'}" dir="{_fmt(light_dir)}" diffuse="{key} {key} {key}" specular="0.05 0.05 0.05"/>
    <camera name="cam" pos="{_fmt(cam_pos * MM)}" xyaxes="{_fmt(cx)} {_fmt(cy)}" projection="orthographic" fovy="{H / scale * MM:.6g}"/>
    {''.join(geoms)}
  </worldbody>
</mujoco>"""
        model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, Hs, Ws) as r:
        r.update_scene(data, camera="cam")
        rgb = r.render().astype(float) / 255.0
        r.enable_depth_rendering()
        r.update_scene(data, camera="cam")
        depth = r.render().astype(float) / MM  # mm
        r.disable_depth_rendering()
        r.enable_segmentation_rendering()
        r.update_scene(data, camera="cam")
        seg = r.render()[..., 0].astype(int)
    bg = seg < 0
    rgb[bg] = 1.0
    fl = (seg == len(meshes)) if floor else np.zeros_like(bg)
    if floor and fl.any():
        # 바닥: 그림자 없는 바닥 밝기(밝은 쪽 99%) 대비 비 → 흰 배경에 그 비만큼 어둡게
        luma = rgb[fl].mean(axis=1)
        ref = max(float(np.percentile(luma, 99)), 1e-6)
        f = np.clip(luma / ref, 0.0, 1.0)
        rgb[fl] = (1.0 - SHADOW_SOFT * (1.0 - f))[:, None]
    if edges:
        mm_per_px = 1.0 / (scale * ss)
        e = _edge_mask(depth, seg, bg | fl, mm_per_px)
        rgb[e] = rgb[e] * 0.15 + 0.08
    img = Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8))
    if ss > 1:
        img = img.resize((W, H), Image.LANCZOS)
    info = {"px_per_mm": scale, "size": (W, H), "center": center, "cx": cx, "cy": cy}   # world_to_px로 점 → 픽셀
    return np.asarray(img), info


def _edge_mask(depth, seg, bg, mm_per_px, jump_mm: float = 0.25, crease_deg: float = 28.0):
    """깊이 단차·면 꺾임·부품 경계 → 선 마스크(전경 쪽 픽셀에 그림)."""
    with np.errstate(invalid="ignore"):
        return _edge_mask_inner(depth, seg, bg, mm_per_px, jump_mm, crease_deg)


def _edge_mask_inner(depth, seg, bg, mm_per_px, jump_mm, crease_deg):
    H, W = depth.shape
    e = np.zeros((H, W), bool)
    d = np.where(bg, np.inf, depth)
    for axis in (0, 1):
        a = d
        b = np.roll(d, -1, axis=axis)
        sa, sb = seg, np.roll(seg, -1, axis=axis)
        valid = np.ones_like(e)
        if axis == 0:
            valid[-1, :] = False
        else:
            valid[:, -1] = False
        jump = (np.abs(np.nan_to_num(a - b, posinf=1e9, neginf=-1e9)) > max(jump_mm, 2.5 * mm_per_px)) | (sa != sb)
        jump &= valid
        near_a = a <= b
        e |= jump & near_a & ~bg
        nb = np.roll(jump & ~near_a, 1, axis=axis)
        e |= nb & ~bg
    # 면 꺾임: 깊이 기울기로 법선을 구해 이웃과 각이 크면 선
    gy, gx = np.gradient(np.where(bg, np.nan, depth), mm_per_px)
    n = np.stack([-gx, -gy, np.ones_like(gx)], -1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    cos_thr = np.cos(np.radians(crease_deg))
    for axis in (0, 1):
        m = np.roll(n, -1, axis=axis)
        c = np.nansum(n * m, -1)
        bad = np.isnan(n[..., 0]) | np.isnan(m[..., 0])
        e |= (c < cos_thr) & ~bad & ~bg
    # 선을 한 픽셀 굵게
    g = e.copy()
    g[1:, :] |= e[:-1, :]
    g[:, 1:] |= e[:, :-1]
    return g & ~bg


VIEWS_ROBOT = {
    # 로봇 좌표계(x 앞, y 왼쪽, z 위)에서 본 방향(물체 → 카메라)과 화면 위쪽
    "front": ((1, 0, 0), (0, 0, 1)),
    "side": ((0, 1, 0), (0, 0, 1)),
    "top": ((0, 0, 1), (1, 0, 0)),
    "iso": ((1.0, 0.75, 0.6), (0, 0, 1)),
}


def save_png(arr, path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(arr).save(path, optimize=True)
    return path


def world_to_px(p, info):
    """render_mjcf가 돌려준 info로 world 점(mm) → 그림 픽셀(u 오른쪽, v 아래)."""
    p = np.asarray(p, float) - info["center"]
    return (info["size"][0] / 2 + p @ info["cx"] * info["px_per_mm"],
            info["size"][1] / 2 - p @ info["cy"] * info["px_per_mm"])


def render_mjcf(xml: str, direction, up, ppm: float, bounds, margin: float = 0.06, ss: int = 2,
                edges: bool = True, qpos=None):
    """MJCF 문자열을 정사영으로 그린다. bounds = world (최소, 최대) mm. qpos를 주면 그 자세.

    돌려주는 것: (그림 H×W×3, 모델 마스크 H×W, info). info로 world_to_px를 쓴다.
    """
    lo, hi = np.asarray(bounds[0], float), np.asarray(bounds[1], float)
    cx, cy, cz = view_basis(direction, up)
    corners = np.array([[a, b, c] for a in (lo[0], hi[0]) for b in (lo[1], hi[1]) for c in (lo[2], hi[2])])
    pu, pv = corners @ cx, corners @ cy
    w, h = max(pu.max() - pu.min(), 1e-3), max(pv.max() - pv.min(), 1e-3)
    W = int(np.ceil(w * ppm * (1 + 2 * margin)))
    H = int(np.ceil(h * ppm * (1 + 2 * margin)))
    W += W % 2
    H += H % 2
    center = (lo + hi) / 2
    uc, vc = (pu.max() + pu.min()) / 2, (pv.max() + pv.min()) / 2
    center = center + cx * (uc - center @ cx) + cy * (vc - center @ cy)
    extent = float(np.linalg.norm(hi - lo)) + 1.0
    cam_pos = center + cz * (2.0 * extent)
    cam = (f'<camera name="_view" pos="{_fmt(cam_pos * MM)}" xyaxes="{_fmt(cx)} {_fmt(cy)}" '
           f'projection="orthographic" fovy="{H / ppm * MM:.6g}"/>')
    Ws, Hs = W * ss, H * ss
    import re
    xml2 = re.sub(r'offwidth="\d+"', f'offwidth="{max(Ws, 64)}"', xml)
    xml2 = re.sub(r'offheight="\d+"', f'offheight="{max(Hs, 64)}"', xml2)
    xml2 = xml2.replace("<worldbody>", "<worldbody>\n    " + cam, 1)
    xml2 = xml2.replace('<map znear', '<map znear') if '<map' in xml2 else xml2.replace(
        "<visual>", f'<visual><map znear="0.002" zfar="50"/>', 1)
    model = mujoco.MjModel.from_xml_string(xml2)
    model.stat.extent = extent * MM
    data = mujoco.MjData(model)
    if qpos is not None:
        data.qpos[:] = qpos
    mujoco.mj_forward(model, data)
    with mujoco.Renderer(model, Hs, Ws) as r:
        r.update_scene(data, camera="_view")
        rgb = r.render().astype(float) / 255.0
        r.enable_depth_rendering()
        r.update_scene(data, camera="_view")
        depth = r.render().astype(float) / MM
        r.disable_depth_rendering()
        r.enable_segmentation_rendering()
        r.update_scene(data, camera="_view")
        seg = r.render()[..., 0].astype(int)
    bg = seg < 0
    rgb[bg] = 1.0
    if edges:
        e = _edge_mask(depth, seg, bg, 1.0 / (ppm * ss))
        rgb[e] = rgb[e] * 0.15 + 0.08
    img = Image.fromarray((np.clip(rgb, 0, 1) * 255).astype(np.uint8))
    mask = Image.fromarray((~bg).astype(np.uint8) * 255)
    if ss > 1:
        img = img.resize((W, H), Image.LANCZOS)
        mask = mask.resize((W, H), Image.BILINEAR)
    info = {"px_per_mm": ppm, "size": (W, H), "center": center, "cx": cx, "cy": cy}
    return np.asarray(img), np.asarray(mask) > 127, info
