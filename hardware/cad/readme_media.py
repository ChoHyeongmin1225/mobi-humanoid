"""README media: the inline 3D preview, the walking GIFs and the design-evolution strip (2026-12-02, user request:
a README like a project page — design philosophy, from sketch to robot, a 3D model that loads in the page, walking videos).

    python -m cad.readme_media            # everything below
    python -m cad.readme_media preview    # 3D preview → the ```stl block between the markers in README.md
    python -m cad.readme_media gifs       # docs/media/walk_*.gif from the walking clips in out/walk_report/vid
    python -m cad.readme_media evolution  # docs/media/evolution/*.jpg

The preview is the robot's primitive model (software/sim/mjcf/robot_stage2.xml — the boxes and cylinders the CAD parts are
built from, at the zero pose) written as ASCII STL, because GitHub renders an ```stl block as an interactive 3D viewer.
Only primitives above PREVIEW_MIN_MM3 are kept so the README stays small; the full-detail model is
hardware/exports/mobi_assembly.stl (python -m cad.exports). The GIFs crop away the caption band of the Korean clips.
"""
from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

import numpy as np

from cad import ROOT

README = ROOT / "README.md"
MEDIA = ROOT / "docs" / "media"
MJCF = ROOT / "software" / "sim" / "mjcf" / "robot_stage2.xml"
VID = ROOT / "out" / "walk_report" / "vid"
BEGIN, END = "<!-- 3d-preview:begin -->", "<!-- 3d-preview:end -->"

PREVIEW_MIN_MM3 = 1000.0        # primitives smaller than this are left out of the preview (95 % of the volume stays)
CYL_SEGMENTS = 10               # sides of a cylinder in the preview
PREVIEW_TURN_DEG = -60.0        # turn about z so GitHub's default camera (side-on) sees the robot's front three-quarter
# walking clips (960 × 592: two views over a caption band) → GIF without the band
GIFS = {
    "walk_firmware": ("S41_fw_walk.mp4", None),          # the robot's own firmware in the loop: stand → 0.30 m/s → stop → stand
    "walk_policy": ("B5_plate_R3_s1_v035.mp4", None),    # the learned walking policy at a 0.35 m/s command
}
GIF_CROP = (960, 506, 0, 0)     # w, h, x, y — everything above the view labels and the caption band
GIF_WIDTH, GIF_FPS = 560, 10


# ------------------------------------------------------------------ 3D preview
def _box(size):
    sx, sy, sz = size
    c = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)], float)
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    F = [(a, b, c_) for a, b, c_, d in quads] + [(a, c_, d) for a, b, c_, d in quads]
    return c, np.array(F)


def _cylinder(r, h, n=CYL_SEGMENTS):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.stack([r * np.cos(t), r * np.sin(t)], 1)
    V = np.vstack([np.c_[ring, np.full(n, -h)], np.c_[ring, np.full(n, h)], [[0, 0, -h], [0, 0, h]]])
    F = []
    for i in range(n):
        j = (i + 1) % n
        F += [(i, j, n + j), (i, n + j, n + i), (2 * n, j, i), (2 * n + 1, n + i, n + j)]
    return V, np.array(F)


def preview_mesh(min_mm3: float = PREVIEW_MIN_MM3, segments: int = CYL_SEGMENTS, skip=frozenset()):
    """Visible primitives of the stage-2 model at the zero pose, standing on the floor → (V mm, F). `skip` = part names
    (geom name without its `__k` suffix) to leave out."""
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(MJCF))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    Vs, Fs, n = [], [], 0
    for i in range(m.ngeom):
        if m.geom_group[i] != 0:                     # group 1 = electronics and keep-out boxes inside the torso
            continue
        if re.sub(r"__\d+$", "", mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or "") in skip:
            continue
        s = m.geom_size[i] * 1000.0
        if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX:
            vol, (V, F) = 8 * s[0] * s[1] * s[2], _box(s)
        elif m.geom_type[i] == mujoco.mjtGeom.mjGEOM_CYLINDER:
            vol, (V, F) = np.pi * s[0] ** 2 * 2 * s[1], _cylinder(s[0], s[1], segments)
        else:
            continue
        if vol < min_mm3:
            continue
        R = d.geom_xmat[i].reshape(3, 3)
        Vs.append(V @ R.T + d.geom_xpos[i] * 1000.0)
        Fs.append(F + n)
        n += len(V)
    return np.vstack(Vs), np.vstack(Fs)


def ascii_stl(V, F, name="mobi") -> str:
    tri = V[F]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(nrm, axis=1)
    keep = ln > 1e-9
    tri, nrm = tri[keep], nrm[keep] / ln[keep, None]

    def f(x):                                     # whole millimetres are plenty for a preview and keep the README small
        return str(int(round(x)))

    out = [f"solid {name}"]
    for t, nv in zip(tri, nrm):
        out.append("facet normal " + " ".join(f"{c:.2f}".rstrip("0").rstrip(".") or "0" for c in nv))
        out.append("outer loop")
        out += ["vertex " + " ".join(f(c) for c in v) for v in t]
        out.append("endloop")
        out.append("endfacet")
    out.append(f"endsolid {name}")
    return "\n".join(out) + "\n", len(tri)


def preview(log=print) -> dict:
    V, F = preview_mesh()
    a = np.radians(PREVIEW_TURN_DEG)
    V = V @ np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]).T
    text, n = ascii_stl(V, F)
    readme = README.read_text(encoding="utf-8")
    if "cad.v2.readme_media" in readme:              # the top-level README is the v2 page now — its preview is v2's
        raise SystemExit("README.md is the v2 page — its 3D preview comes from python -m cad.v2.readme_media preview")
    if BEGIN not in readme or END not in readme:
        raise SystemExit(f"README.md has no {BEGIN} … {END} markers")
    head, rest = readme.split(BEGIN, 1)
    _, tail = rest.split(END, 1)
    README.write_text(head + BEGIN + "\n```stl\n" + text + "```\n" + END + tail, encoding="utf-8")
    size = len(text.encode())
    log(f"README 3D preview: {n} triangles, {size / 1024:.0f} KB, height {np.ptp(V[:, 2]):.0f} mm")
    return {"triangles": int(n), "bytes": size}


# ------------------------------------------------------------------ GIFs
def _ffmpeg() -> str:
    import imageio_ffmpeg
    return imageio_ffmpeg.get_ffmpeg_exe()


def gifs(log=print) -> dict:
    MEDIA.mkdir(parents=True, exist_ok=True)
    w, h, x, y = GIF_CROP
    res = {}
    for name, (clip, _) in GIFS.items():
        src = VID / clip
        if not src.exists():
            raise SystemExit(f"missing {src.relative_to(ROOT)} — python -m sim.sil.video / sim.walk.video clip first")
        dst = MEDIA / f"{name}.gif"
        vf = (f"crop={w}:{h}:{x}:{y},fps={GIF_FPS},scale={GIF_WIDTH}:-1:flags=lanczos,split[a][b];"
              "[a]palettegen=max_colors=64:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle")
        subprocess.run([_ffmpeg(), "-v", "error", "-y", "-i", str(src), "-vf", vf, "-loop", "0", str(dst)], check=True)
        res[name] = dst.stat().st_size
        log(f"{dst.relative_to(ROOT)}: {res[name] / 1e6:.1f} MB")
    return res


# ------------------------------------------------------------------ design evolution
def _fit(im, box=(240, 320), bg=(255, 255, 255)):
    from PIL import Image
    im = im.convert("RGB")
    im.thumbnail((box[0] - 16, box[1] - 16), Image.LANCZOS)
    out = Image.new("RGB", box, bg)
    out.paste(im, ((box[0] - im.width) // 2, (box[1] - im.height) // 2))
    return out


def _ink_bbox(im, thr=245, region=None, pad=6):
    """Bounding box of the largest blob of non-background pixels inside region = (x0, y0, x1, y1) — the robot,
    not the panel titles or axis ticks around it."""
    from scipy import ndimage
    a = np.asarray(im.convert("L"), float)
    x0, y0, x1, y1 = region or (0, 0, a.shape[1], a.shape[0])
    ink = ndimage.binary_closing(a[y0:y1, x0:x1] < thr, iterations=3)
    lab, n = ndimage.label(ink)
    if n == 0:
        return (x0, y0, x1, y1)
    big = 1 + int(np.argmax(ndimage.sum(ink, lab, range(1, n + 1))))
    ys, xs = np.nonzero(lab == big)
    return (max(x0 + xs.min() - pad, 0), max(y0 + ys.min() - pad, 0), min(x0 + xs.max() + pad, a.shape[1]), min(y0 + ys.max() + pad, a.shape[0]))


def _whiten(im, above=212):
    """Light backdrop (sky band, floor) → white, so the tiles share one background; shadows and the robot stay."""
    a = np.asarray(im.convert("RGB")).copy()
    a[a.min(axis=2) > above] = 255
    from PIL import Image
    return Image.fromarray(a)


def evolution(log=print) -> list:
    from PIL import Image
    out = MEDIA / "evolution"
    out.mkdir(parents=True, exist_ok=True)
    tiles = []
    concept = Image.open(ROOT / "hardware" / "refs" / "front.png")
    W, H = concept.size
    tiles.append(("1_concept", concept.crop((int(W * 0.17), 0, int(W * 0.83), int(H * 0.93)))))
    for name, path in (("2_box_model", "docs/reports/stage1/box_model.png"), ("3_part_cad", "docs/reports/stage2/robot.png")):
        im = Image.open(ROOT / path).convert("RGB")
        w, h = im.size
        tiles.append((name, im.crop(_ink_bbox(im, region=(int(w * 0.75), int(h * 0.12), w, h)))))
    sk = Image.open(ROOT / "docs" / "reports" / "stage35_skeleton" / "skeleton_iso_color_shadow.png").convert("RGB")
    tiles.append(("4_final_cad", sk.crop(_ink_bbox(sk, thr=250))))
    frame = MEDIA / "evolution" / "_frame.png"
    subprocess.run([_ffmpeg(), "-v", "error", "-y", "-ss", "5", "-i", str(VID / GIFS["walk_firmware"][0]), "-frames:v", "1", str(frame)], check=True)
    fr = Image.open(frame).convert("RGB")
    fr = _whiten(fr.crop((482, 0, 960, 506)))
    tiles.append(("5_simulation", fr.crop(_ink_bbox(fr, thr=235))))
    frame.unlink()
    names = []
    for name, im in tiles:
        p = out / f"{name}.jpg"
        _fit(im).save(p, quality=88)
        names.append(p.name)
        log(f"{p.relative_to(ROOT)}")
    return names


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    if what in ("all", "evolution"):
        evolution()
    if what in ("all", "gifs"):
        gifs()
    if what in ("all", "preview"):
        preview()


if __name__ == "__main__":
    main()
