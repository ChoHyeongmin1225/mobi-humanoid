"""README media for Mobi v2: the walking GIFs, the look renders, the sketch-to-robot strip, the whole-robot 3D preview
and the generated blocks of README.md (walking results, numbers from the CAD).

    python -m cad.v2.readme_media            # everything below, in this order (≈ 6 min; CPU + light off-screen rendering)
    python -m cad.v2.readme_media facts      # docs/media/v2/facts.json — height and masses from the CAD (≈ 1 min)
    python -m cad.v2.readme_media look       # docs/media/v2/views.png · turn.gif · evolution/4_cad.jpg
    python -m cad.v2.readme_media walk       # docs/media/v2/walk_hero.gif · walk_demo.gif · evolution/5_simulation.jpg
    python -m cad.v2.readme_media strip      # docs/media/v2/evolution/2_sizing.jpg · 3_first_cad.jpg (from committed report figures)
    python -m cad.v2.readme_media preview    # whole-robot ASCII STL → the ```stl block between the markers in README.md
    python -m cad.v2.readme_media tables     # walking results → the block between the v2-walk markers in README.md

Sources. The walking GIFs run the exported policy (software/sim/v2/policy) with NumPy on CPU MuJoCo through the scripted
demo of `sim.v2.demo` — the same computation the board does; no training environment and no GPU work. The walking numbers
come from docs/reports/v2_robust/summary.json (python -m sim.v2.robust_report) and the training ranges from policy.json, so
after the policy is replaced, run `walk` and `tables` again (tests/test_v2_readme.py compares the README with both files).

Bought parts. Everything drawn here is our own CAD: the servos are the envelope of `cad.v2.hd1910` (a box and two
cylinders), the phone is a rounded plate, the boards and the battery are boxes — no manufacturer mesh is used, so the
preview STL and the renders carry no third-party geometry. The concept sketch tile is the image already in the repository
(docs/media/evolution/1_concept.jpg, credited in hardware/refs/README.md); it is not regenerated here.
"""
from __future__ import annotations

import os

os.environ.setdefault("MUJOCO_GL", "egl")

import copy
import json
import math
import re
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np

from cad.v2.params import ROOT, load

README = ROOT / "README.md"
MEDIA = ROOT / "docs" / "media" / "v2"
EVO = MEDIA / "evolution"
FACTS = MEDIA / "facts.json"
POLICY = ROOT / "software" / "sim" / "v2" / "policy"
SUMMARY = ROOT / "docs" / "reports" / "v2_robust" / "summary.json"   # 보드에 올린 정책의 보고서(python -m sim.v2.robust_report) — 단계 E 보고서(v2_walk)는 그때의 기록
MODEL = ROOT / "software" / "sim" / "v2" / "model_cad.json"
PRINT_MASS = ROOT / "hardware" / "cad" / "v2" / "print_mass.json"
BEGIN, END = "<!-- 3d-preview:begin -->", "<!-- 3d-preview:end -->"          # same markers as v1 (cad.readme_media)
WALK_BEGIN, WALK_END = "<!-- v2-walk:begin -->", "<!-- v2-walk:end -->"
FW_BEGIN, FW_END = "<!-- v2-fw:begin -->", "<!-- v2-fw:end -->"
FIRMWARE = ROOT / "docs" / "reports" / "v2_robust" / "firmware.json"     # 펌웨어 묶음 시험이 지금 정책으로 잰 값(python -m sim.v2.fw.record)

GIF_MAX = 5_000_000            # bytes — keep each GIF light enough for a README
STL_MAX = 10_000_000           # GitHub's 3D viewer limit
PREVIEW_TOL, PREVIEW_ANG = 0.8, 0.7          # coarse tessellation (mm, rad) — the preview only needs the silhouette
PREVIEW_SNAP = 2.0             # mm grid the surface points are snapped to before each part's convex hull
PREVIEW_TURN_DEG = -60.0       # as v1: GitHub's default camera looks from the side; turn so it sees the front three-quarter
HERO_SPAN = (4.0, 13.4)        # seconds of the demo script used for the hero GIF: walk forward, turn left, turn right
TILE = (240, 320)              # sketch-to-robot tiles, as v1


# ------------------------------------------------------------------ helpers
@lru_cache(maxsize=1)
def _cad():
    """(params, zero-pose solids) — built once (≈ 1 min)."""
    from cad.v2 import robot
    P = load()
    return P, robot.solids(P)


def _json(p: Path) -> dict:
    return json.loads(p.read_text(encoding="utf-8"))


def _replace_block(text: str, begin: str, end: str, body: str) -> str:
    if begin not in text or end not in text:
        raise SystemExit(f"README.md has no {begin} … {end} markers")
    head, rest = text.split(begin, 1)
    _, tail = rest.split(end, 1)
    return head + begin + "\n" + body + end + tail


def _fit(im, box=TILE, bg=(255, 255, 255)):
    from PIL import Image
    im = im.convert("RGB")
    im.thumbnail((box[0] - 16, box[1] - 16), Image.LANCZOS)
    out = Image.new("RGB", box, bg)
    out.paste(im, ((box[0] - im.width) // 2, (box[1] - im.height) // 2))
    return out


def _ink_bbox(im, region, thr=245, pad=8):
    """Bounding box of the largest blob of non-background pixels inside region (x0, y0, x1, y1)."""
    from scipy import ndimage
    a = np.asarray(im.convert("L"), float)
    x0, y0, x1, y1 = region
    ink = ndimage.binary_closing(a[y0:y1, x0:x1] < thr, iterations=4)
    lab, n = ndimage.label(ink)
    if n == 0:
        return region
    big = 1 + int(np.argmax(ndimage.sum(ink, lab, range(1, n + 1))))
    ys, xs = np.nonzero(lab == big)
    return (max(x0 + xs.min() - pad, 0), max(y0 + ys.min() - pad, 0), min(x0 + xs.max() + pad, a.shape[1]), min(y0 + ys.max() + pad, a.shape[0]))


def _ink_union(im, region, thr=245, pad=10):
    """Bounding box of all non-background pixels inside region — for figures whose robot is drawn in separate pieces."""
    a = np.asarray(im.convert("L"), float)
    x0, y0, x1, y1 = region
    ys, xs = np.nonzero(a[y0:y1, x0:x1] < thr)
    return (max(x0 + xs.min() - pad, 0), max(y0 + ys.min() - pad, 0), min(x0 + xs.max() + pad, a.shape[1]), min(y0 + ys.max() + pad, a.shape[0]))


def _hours(t: str) -> float:
    return sum(int(a) * {"h": 3600, "m": 60, "s": 1}[u] for a, u in re.findall(r"(\d+)([hms])", t)) / 3600.0


# ------------------------------------------------------------------ facts
def facts(log=print) -> dict:
    """Height and masses of the current CAD, the simulation model's mass and the print totals → docs/media/v2/facts.json."""
    from cad.v2 import robot
    P, sol = _cad()
    t = robot.table(P, sol)
    pm = _json(PRINT_MASS)
    parts = pm["parts"]
    F = {"source": "python -m cad.v2.readme_media facts",
         "params_version": P.version,
         "height_mm": round(robot.height(P, sol), 1),
         "cad_mass_g": {k: round(v, 1) for k, v in t["total"].items()} | {"sum": round(t["sum"], 1)},
         "sim_mass_g": round(_json(MODEL)["total_mass"] * 1000.0, 1),
         "phone_g": float(P.head.phone_mass),
         "servo_g": float(P.servo.mass),
         "printed": {"designs": len(parts), "pieces": sum(v["count"] for v in parts.values()),
                     "g": pm["total_g"], "hours": round(sum(v["count"] * _hours(v["time"]) for v in parts.values()), 1),
                     "support_g": round(sum(v["count"] * v["support_g"] for v in parts.values()), 1),
                     "all_fit_bed": all(v.get("fits_bed", False) for v in parts.values()), "bed_mm": list(P.print.bed)}}
    MEDIA.mkdir(parents=True, exist_ok=True)
    FACTS.write_text(json.dumps(F, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    log(f"{FACTS.relative_to(ROOT)}: height {F['height_mm']} mm, CAD {F['cad_mass_g']['sum']} g, sim model {F['sim_mass_g']} g")
    return F


# ------------------------------------------------------------------ look renders
def look(log=print) -> dict:
    """Four views on one sheet, a turntable GIF and the CAD tile of the strip — the 'product photo' renderer of cad.v2.look."""
    from PIL import Image
    from cad.v2 import look as lk
    P, sol = _cad()
    _, items, floor = lk._scene(P, "stand", sol)
    st = lk.Studio(items, floor, size=(600, 750), ss=2)
    shots = [st.shot(a, e) for a, e in ((0.0, -4.0), (32.0, -10.0), (90.0, -4.0), (148.0, -10.0))]
    st.close()
    W = sum(s.size[0] for s in shots)
    sheet = Image.new("RGB", (W, shots[0].size[1]), "white")
    x = 0
    for s in shots:
        sheet.paste(s, (x, 0))
        x += s.size[0]
    MEDIA.mkdir(parents=True, exist_ok=True)
    EVO.mkdir(parents=True, exist_ok=True)
    out = {"views": MEDIA / "views.png", "tile": EVO / "4_cad.jpg"}
    sheet.resize((W * 3 // 4, shots[0].size[1] * 3 // 4), Image.LANCZOS).save(out["views"], optimize=True)
    hero = shots[1]
    _fit(hero.crop(_ink_bbox(hero, (0, 0) + hero.size, thr=200)), bg=tuple(int(255 * c) for c in st.BG)).save(out["tile"], quality=88)
    out["turn"] = lk.turntable(P, "stand", out=MEDIA, sol=sol)
    for k, p in out.items():
        log(f"{p.relative_to(ROOT)}: {p.stat().st_size / 1e6:.2f} MB")
    if out["turn"].stat().st_size > GIF_MAX:
        raise SystemExit(f"{out['turn']} is over {GIF_MAX / 1e6:.0f} MB")
    return out


# ------------------------------------------------------------------ walking GIFs
def _clip(R: dict, t0: float, t1: float) -> dict:
    a, b = int(round(t0 * R["hz"])), int(round(t1 * R["hz"]))
    return {**R, "frames": R["frames"][a:b], "labels": R["labels"][a:b]}


def _label(cmd, moving: bool, kick, long: bool = False) -> str:
    """Short caption of one demo segment, written from its command — sim.v2.demo's own captions do not fit a 340 px GIF.
    long = the README's wording (says which way the push goes)."""
    vx, vy, wz = cmd
    if kick:
        way = "sideways " if long and abs(kick[1]) > abs(kick[0]) else ""
        return f"walk {vx:g} m/s + {way}push {math.hypot(*kick):g} m/s"
    if wz:
        return f"turn {'left' if wz > 0 else 'right'} {abs(wz):g} rad/s"
    if vy:
        return f"side step {abs(vy):g} m/s"
    if vx:
        return f"walk {'forward' if vx > 0 else 'back'} {abs(vx):g} m/s"
    return "stand, arms and head gesturing" if moving else "stand"


def script():
    """sim.v2.demo.SCRIPT (times, commands, gestures, pushes unchanged) with the short captions of _label."""
    from sim.v2 import demo
    return [(t, cmd, _label(cmd, moving, kick), moving, kick) for t, cmd, _, moving, kick in demo.SCRIPT]


def walk(log=print) -> dict:
    """The scripted demo (sim.v2.demo) with the committed policy: the whole script, and a larger hero clip of its walking part."""
    from PIL import Image
    from sim.v2 import demo
    R = demo.run(str(POLICY), script=script())
    if R["fell"]:
        raise SystemExit("the demo fell — not a README picture; check the policy (python -m sim.v2.demo software/sim/v2/policy)")
    MEDIA.mkdir(parents=True, exist_ok=True)
    EVO.mkdir(parents=True, exist_ok=True)
    out = {"demo": MEDIA / "walk_demo.gif", "hero": MEDIA / "walk_hero.gif"}
    demo.render(R, out["demo"], (340, 420), 10.0, colors=48)
    demo.render(_clip(R, *HERO_SPAN), out["hero"], (440, 500), 12.5, colors=40)
    for k in ("demo", "hero"):
        if out[k].stat().st_size > GIF_MAX:
            raise SystemExit(f"{out[k]} is {out[k].stat().st_size / 1e6:.1f} MB — over {GIF_MAX / 1e6:.0f} MB")
    # strip tile: one frame of the hero clip (walking forward), floor and captions whitened, cropped to the robot
    g = Image.open(out["hero"])
    g.seek(int(round(3.0 * 12.5)))
    a = np.asarray(g.convert("RGB")).astype(int)
    a[:52] = 255                                                             # the caption lines at the top
    grey = (a.max(axis=2) - a.min(axis=2)) < 24
    a[grey & (a.min(axis=2) > 120)] = 255                                    # the light checker floor → white (robot is dark, the eyes are mint)
    fr = Image.fromarray(a.astype(np.uint8))
    out["tile"] = EVO / "5_simulation.jpg"
    _fit(fr.crop(_ink_bbox(fr, (0, 52, fr.size[0], fr.size[1]), thr=200))).save(out["tile"], quality=88)
    info = {"seconds": round(len(R["frames"]) / R["hz"], 1), "fell": R["fell"], "policy": R["spec"]["run"],
            "speeds": {k: [round(x, 3) for x in v] for k, v in R["speeds"].items()}}
    (MEDIA / "walk_demo.json").write_text(json.dumps(info, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    for k, p in out.items():
        log(f"{p.relative_to(ROOT)}: {p.stat().st_size / 1e6:.2f} MB")
    return out


# ------------------------------------------------------------------ sketch-to-robot strip (tiles 2 and 3)
def strip(log=print) -> list:
    """Tiles from committed report figures: the chosen sizing box model (candidate S — docs/reports/v2_sizing/candidates.png;
    the yardstick panel of that figure is not used) and the first full CAD draft (docs/reports/v2_sizing/robot_draft.png)."""
    from PIL import Image
    EVO.mkdir(parents=True, exist_ok=True)
    out = []
    im = Image.open(ROOT / "docs" / "reports" / "v2_sizing" / "candidates.png").convert("RGB")
    w, h = im.size                                                          # six panels of equal width: ref · S · M · L · S0 · D
    pw = w // 6
    box = _ink_union(im, (pw, int(h * 0.12), pw + int(pw * 0.55), int(h * 0.948)), thr=240)    # down to the soles, above the floor line
    p = EVO / "2_sizing.jpg"
    _fit(im.crop(box)).save(p, quality=88)
    out.append(p)
    im = Image.open(ROOT / "docs" / "reports" / "v2_sizing" / "robot_draft.png").convert("RGB")
    w, h = im.size                                                          # four views; the second is the front-left one
    box = _ink_bbox(im, (int(w * 0.30), int(h * 0.13), int(w * 0.555), h), thr=240)
    p = EVO / "3_first_cad.jpg"
    _fit(im.crop(box)).save(p, quality=88)
    out.append(p)
    for p in out:
        log(f"{p.relative_to(ROOT)}")
    return out


# ------------------------------------------------------------------ 3D preview
def preview_mesh(tol: float = PREVIEW_TOL, ang: float = PREVIEW_ANG, snap: float = PREVIEW_SNAP):
    """Outside of the robot at the zero pose (the parts the renders show, without the face rings), each part simplified to
    the convex hull of its surface points snapped to a `snap` mm grid — the full CAD triangulation is ~50,000 triangles,
    far too many for a README — standing on the floor, centred, turned for GitHub's default camera → (V mm, F)."""
    from scipy.spatial import ConvexHull
    from cad import render
    from cad.v2 import robot
    P, sol = _cad()
    Vs, Fs, n = [], [], 0
    for it in robot.look_items(P, sol):
        if it.name == "face":
            continue
        for t, a in ((tol, ang), (tol / 3, ang / 2), (0.05, 0.2)):      # very coarse settings fail on a few small curved faces
            try:
                V, _ = render.tessellate(copy.deepcopy(it.shape), t, a)
                break
            except AttributeError:
                continue
        else:
            raise SystemExit(f"cannot triangulate {it.name}")
        pts = np.unique(np.round(V / snap) * snap, axis=0)
        h = ConvexHull(pts)
        F = h.simplices.copy()
        c = pts[h.vertices].mean(axis=0)
        tri = pts[F]
        out = np.einsum("ij,ij->i", np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), tri.mean(axis=1) - c) < 0
        F[out] = F[out][:, ::-1]                                          # qhull's order is arbitrary — make every normal point outward
        Vs.append(pts)
        Fs.append(F + n)
        n += len(pts)
    V, F = np.vstack(Vs), np.vstack(Fs)
    V[:, :2] -= (V[:, :2].max(axis=0) + V[:, :2].min(axis=0)) / 2
    V[:, 2] -= V[:, 2].min()
    a = np.radians(PREVIEW_TURN_DEG)
    V = V @ np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]).T
    return V, F


def _num(c: float) -> str:
    s = f"{c:.2f}".rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s


def ascii_stl(V, F, name: str = "mobi") -> tuple:
    """ASCII STL with whole-millimetre vertices (plenty for a preview). Triangles that collapse when rounded are dropped."""
    Vr = np.round(V).astype(int)
    tri, tri_r = V[F], Vr[F]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(nrm, axis=1)
    nrm_r = np.cross(tri_r[:, 1] - tri_r[:, 0], tri_r[:, 2] - tri_r[:, 0]).astype(float)
    area_r = np.linalg.norm(nrm_r, axis=1)
    # 반올림으로 납작해지거나 뒤집힌 가는 삼각형은 뺀다(반올림 전후의 법선이 60° 넘게 다르면) — 적는 법선은 반올림한 꼭짓점의 것
    agree = np.einsum("ij,ij->i", nrm, nrm_r) > 0.5 * ln * np.maximum(area_r, 1e-12)
    keep = (ln > 1e-9) & (area_r > 0) & agree
    tri_r, nrm = tri_r[keep], nrm_r[keep] / area_r[keep, None]
    out = [f"solid {name}"]
    for t, nv in zip(tri_r, nrm):
        out.append("facet normal " + " ".join(_num(c) for c in nv))
        out.append("outer loop")
        out += ["vertex " + " ".join(str(int(c)) for c in v) for v in t]
        out.append("endloop")
        out.append("endfacet")
    out.append(f"endsolid {name}")
    return "\n".join(out) + "\n", int(len(tri_r))


def preview(log=print) -> dict:
    V, F = preview_mesh()
    text, n = ascii_stl(V, F)
    size = len(text.encode())
    if size > STL_MAX:
        raise SystemExit(f"preview STL is {size / 1e6:.1f} MB — over GitHub's viewer limit")
    README.write_text(_replace_block(README.read_text(encoding="utf-8"), BEGIN, END, "```stl\n" + text + "```\n"), encoding="utf-8")
    log(f"README 3D preview: {n} triangles, {size / 1024:.0f} KB, height {np.ptp(V[:, 2]):.0f} mm")
    return {"triangles": n, "bytes": size}


# ------------------------------------------------------------------ walking block
def _pct(x: float) -> str:
    return f"{100.0 * x:.0f}%"


def _pick(S: dict) -> dict:
    run = S["policy"]["run"]
    return next(r for r in S["main"]["runs"] if r["run"] == run)


def walk_block(S: dict | None = None, spec: dict | None = None, mass_kg: float | None = None) -> str:
    """The README's walking results, written from summary.json (evaluation) and policy.json (training ranges)."""
    S = S or _json(SUMMARY)
    spec = spec or _json(POLICY / "policy.json")
    mass_kg = mass_kg or _json(MODEL)["total_mass"]
    if spec["run"] != S["policy"]["run"]:
        raise SystemExit(f"policy.json is {spec['run']} but summary.json describes {S['policy']['run']} — python -m sim.v2.robust_report first")
    r = _pick(S)
    runs = S["main"]["runs"]
    tw, pl = spec["trained_with"], spec["plant"]
    fr, ff = pl["friction_model"]["load_scale"], pl["contact"]["foot_friction"]
    it = int(re.search(r"(\d+)", spec["ckpt"]).group(1)) + 1
    cmds = ("0.1", "0.2", "0.3", "0.4")
    pushes = ("0.3", "0.4", "0.5", "0.6")
    gest = max(r["gesture_fell"].values())
    cpu = S["policy"]["cpu"]
    lag = S["sensitivity"]["sweeps"]["lag"]["rows"]
    lag_n = lag["35"]["n"]
    no_imu = cpu["no_imu"]["앞 0.2"]
    from sim.v2 import demo
    steps = " → ".join(_label(cmd, moving, kick, long=True) for _, cmd, _, moving, kick in demo.SCRIPT)
    rng = lambda a: f"{a[0]:g}–{a[1]:g}"                                    # noqa: E731
    lines = [
        f"| Check — policy `{r['run']}` | Result |",
        "| --- | --- |",
        f"| Walking speed at {' · '.join(cmds)} m/s commands | {' · '.join(f'{r['speed'][c]:.2f}' for c in cmds)} m/s |",
        f"| Falls after a push while walking at 0.2 m/s — pushes of {' · '.join(pushes)} m/s | {' · '.join(_pct(r['push_walk'][p]) for p in pushes)} |",
        f"| Falls after the same pushes while standing | {' · '.join(_pct(r['push_stand'][p]) for p in pushes)} |",
        f"| Falls while the arms and head make random gestures (standing, walking, turning) | {_pct(gest)} |",
        f"| Leg servo torque at the hardest 1% of moments, share of the servo's limit | {_pct(r['tau_p99'])} |",
    ]
    new = [x for x in runs if not x.get("old_shape")]
    if r.get("old_shape"):          # 다리 보강 전 모양에서 배운 후보를 고른 때(스스로 정한 것 204)
        first = (f"The board's walking policy is `{r['run']}` ({it:,} training iterations). It was trained before the legs were reinforced and "
                 f"then measured again on the reinforced legs: it passed all four criteria of the walking report there, and in the same CPU push "
                 f"tests (with and without 3° servo zero errors, and again with a fresh set of pushes) it fell less often than any of the "
                 f"{len(new)} runs retrained on the new legs (" + (f"all {len(new)} of which passed the criteria too). " if all(x["all"] for x in new)
                 else f"{sum(x['all'] for x in new)} of which passed the criteria). "))
    else:
        first = (f"The board's walking policy is `{r['run']}`, picked from {len(new)} training runs of {it:,} iterations "
                 f"({sum(x['all'] for x in new)} of {len(new)} passed all four criteria of the walking report; the pick fell least in the same CPU push "
                 f"tests, with and without 3° servo zero errors). ")
    text = [
        first +
        f"The numbers below come from the training simulator (MuJoCo Warp, 512 runs per condition) at the end of the training "
        f"curriculum, where every robot is drawn at random within: servo gear friction {rng(fr)} ×, command delay {rng(tw['lag_ms'])} ms, "
        f"battery {rng(tw['volts'])} V, foot–floor friction {rng(ff)}, IMU mounted up to ±{tw['imu']['tilt_deg']:g}° off, "
        f"servo zero offsets up to ±{math.degrees(tw['encoder_bias_rad']):.1f}° per joint, "
        f"head (phone) mass {rng(tw['head_mass'])} × the design value. A push changes the whole body's velocity at once by that "
        f"amount in a random direction; a 0.3 m/s push is about {mass_kg * 0.3:.1f} N·s on the {mass_kg:.1f} kg robot.",
        "",
        *lines,
        "",
        f"- **The same exported policy on CPU** — NumPy for the network, CPU MuJoCo with the servo model (delay, motor curve, "
        f"load-dependent friction), i.e. the computation the board does: {cpu['walk']['앞 0.2']['vx']:.2f} m/s at a 0.2 m/s command, "
        f"{cpu['walk']['돌기 0.8']['wz']:.2f} rad/s at a 0.8 rad/s turn, no falls; with the worst end of the training ranges "
        f"(35 ms delay, 1.2 × friction, 6.4 V) plus a 2° IMU error, a 0.3 m/s push while walking made "
        f"{_pct(cpu['push']['나쁜 끝 + IMU 2°'])} fall.",
        f"- **Delay matters most.** With a 0.3 m/s push while walking (CPU, {lag_n} runs each): {_pct(lag['35']['fell'])} fell at 35 ms "
        f"from sensor reading to servo command, {_pct(lag['50']['fell'])} at 50 ms and {_pct(lag['70']['fell'])} at 70 ms — so the "
        f"firmware has to stay under 35 ms.",
        f"- **The IMU is required.** With the IMU inputs held at 'upright and still' the robot stands, but falls "
        f"{no_imu['seconds']:.1f} s after it starts walking.",
        f"- The GIF: {steps} — commands as the phone app would send them, written in a script.",
        "",
    ]
    return "\n".join(text)


def fw_block(F: dict | None = None, spec: dict | None = None) -> str:
    """The README's firmware-in-the-loop numbers, written from firmware.json (the firmware tests run with the board's policy)."""
    F = F or _json(FIRMWARE)
    spec = spec or _json(POLICY / "policy.json")
    if spec["run"] != F["policy"]:
        raise SystemExit(f"policy.json is {spec['run']} but firmware.json was measured with {F['policy']} — python -m sim.v2.fw.record first")
    v = F["values"]
    lines = [
        f"- A 0.2 m/s walk command gives {v['walk_vx']:.3f} m/s; a 0.3 m/s push while walking "
        f"{'makes it fall' if v['push03_fallen'] else 'does not make it fall'}.",
        f"- A lost phone link brings it to a stand after {v['heartbeat_stand_s']:.2f} s; servos that stop answering switch the torque off "
        f"after {v['servo_silent_off_ms'] / 1000.0:.2f} s.",
        f"- One cycle, servo read to servo write, takes {v['lat_max_ms']:.1f} ms in the simulation, assuming {F['policy_ms']:.0f} ms for the "
        "policy — the real\n  policy time is measured on the board at start-up.",
        "- Servo power may arrive after the board has started (USB first, switch later): the core keeps looking for missing\n"
        f"  servos and accepts a stand command {v['late_ready_s']:.1f} s after their power comes on (re-zeroing the gyro included). "
        "It never switches the torque on by itself.",
        "",
    ]
    return "\n".join(lines)


def tables(log=print) -> str:
    body = walk_block()
    text = _replace_block(README.read_text(encoding="utf-8"), WALK_BEGIN, WALK_END, body)
    fw = fw_block()
    README.write_text(_replace_block(text, FW_BEGIN, FW_END, fw), encoding="utf-8")
    log(f"README walking block: {len(body.splitlines())} lines from {SUMMARY.relative_to(ROOT)}; firmware block from {FIRMWARE.relative_to(ROOT)}")
    return body


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    steps = {"facts": facts, "look": look, "walk": walk, "strip": strip, "preview": preview, "tables": tables}
    if what != "all" and what not in steps:
        raise SystemExit(f"usage: python -m cad.v2.readme_media [all|{'|'.join(steps)}]")
    for name, fn in steps.items():
        if what in ("all", name):
            fn()


if __name__ == "__main__":
    main()
