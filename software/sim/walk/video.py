"""보행 연구 영상('보행 개발 보고' 페이지용): 정책이나 지금 걸음(B0)이 판정 모델에서 걷는 모습을 실제 부품 모양으로 그려 mp4로 남긴다.

    python -m sim.walk.video clip out/rl/B5_rocker_R3_s1 --vx 0.20       # → out/walk_report/vid/B5_rocker_R3_s1_v020.mp4 + 표지 .jpg + .json
    python -m sim.walk.video b0 --vx 0.10                                 # 지금 걸음(W0에서 그 속도에 가장 나았던 걸음새, 실물 값 서보)
    python -m sim.walk.video progress out/rl/B5_rocker_R3_s1 --vx 0.20    # 학습 중간 저장본마다 → 걸음이 바뀌어 가는 모습(…_it0100_v020.mp4)

그림 모델은 단계 3.6 영상의 것(부품 CAD 메시 + 실제 색 + 격자 바닥 — sim/stage3/video36.py)을 쓴다. 설계 그대로의 발(굴림 발판 설계면 plate)은
CAD 메시 그대로, 그 밖의 발 종류(이상 굴림 발·앞꿈치 굴림 발·평발·rl.soles의 후보)는 CAD가 없어 발판 대신 그 발바닥의 옆모습을 밀어낸 덩어리를
그린다(77번). 창을 띄우지 않는다(오프스크린 EGL). 영상은 커밋하지 않는다(out/).
"""
from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
from pathlib import Path

import mujoco
import numpy as np

from cad import ROOT
from sim import walk

OUT = ROOT / "out" / "walk_report" / "vid"
RL = ROOT / "out" / "rl"
FPS = 30
W, H = 960, 540
CAMS = (("side", -90.0, -4.0, "왼쪽 옆"), ("iso", 135.0, -15.0, "앞에서 비스듬히"))
CAM_DIST, LOOK_Z, LOOK_TAU = 0.78, 0.20, 0.12
BAND = 52                          # 영상 아래 글자 띠 높이(px) — 글자가 로봇을 가리지 않게 그림 밖에 둔다


# ---------------------------------------------------------------- 그림 모델
def _extrude(pts, y0: float, y1: float, base: int = 0) -> tuple:
    """옆모습 다각형 pts[(x, z)](뒤 아래 → 앞 아래 → 앞 위 → 뒤 위 순서)를 y0~y1로 민 덩어리의 (꼭짓점, 삼각형 — 번호는 base부터)."""
    n = len(pts)
    V = [[x, y, zz] for y in (y0, y1) for x, zz in pts]
    F = [[0, k + 1, k] for k in range(1, n - 1)] + [[n, n + k, n + k + 1] for k in range(1, n - 1)]
    for k in range(n):
        a, b = k, (k + 1) % n
        F += [[a, b, n + b], [a, n + b, n + a]]
    return V, [[base + i for i in f] for f in F]


def _sole_mesh(kind: str, side: str, m) -> Path:
    """발바닥 덩어리 메시(mm, 발 좌표): 옆모습(아래는 그 발 종류의 접촉면, 위는 평평)을 발 폭만큼 밀어낸다.
    rocker·toe = 이상 모양(rl.rocker), flat = 평평한 판, rl.soles의 후보 = cad.parts.leg.sole_pieces의 조각마다 기둥 하나(판정 모델의 접촉 상자와 같은 조각)."""
    from cad import render
    from sim.stage3 import video36 as v36
    from sim.walk import rl_model
    from sim.walk.record import sole_rect
    x0, x1, y0, y1, z = sole_rect(m, side)
    top = z + 0.008
    V, F = [], []
    if kind in rl_model.SOLES:
        from cad.parts.leg import sole_pieces
        P = walk.robot_params()
        sgn = 1.0 if side == "l" else -1.0
        dy = 0.5 * (y0 + y1) - sgn * float(P.foot.offset_out) / 1000.0     # 발판을 옮긴 판이면 그만큼
        for pc in sole_pieces(P, rl_model.sole_shape(kind)):
            (ax, ah), (bx, bh) = pc["a"], pc["b"]
            ya, yb = sorted((sgn * pc["y"][0] / 1000.0 + dy, sgn * pc["y"][1] / 1000.0 + dy))
            hi = max(top, z + max(ah, bh) / 1000.0 + 0.002)                  # 띄운 앞 끝·바깥 띠는 그 높이의 얇은 판
            v, f = _extrude([(ax / 1000.0, z + ah / 1000.0), (bx / 1000.0, z + bh / 1000.0), (bx / 1000.0, hi), (ax / 1000.0, hi)], ya, yb, len(V))
            V += v
            F += f
    else:
        pts = []
        if kind == "flat":
            pts += [(x0, z), (x1, z)]
        else:
            r = walk.cfg()["rl"]["rocker"]
            R = r["r"]
            if kind == "rocker":
                a0 = math.asin(min((r["x_heel"] - x0) / R, 0.95))
                pts += [(r["x_heel"] - R * math.sin(a), z + R * (1 - math.cos(a))) for a in np.linspace(a0, 0, 7)]
            else:
                pts += [(x0, z)]
            a1 = math.asin(min((x1 - r["x_toe"]) / R, 0.95))
            pts += [(r["x_toe"] + R * math.sin(a), z + R * (1 - math.cos(a))) for a in np.linspace(0, a1, 9)]
        hi = max(top, max(p[1] for p in pts) + 0.002)
        pts += [(pts[-1][0], hi), (pts[0][0], hi)]
        V, F = _extrude(pts, y0, y1)
    f = v36.MESH / f"walk_sole_{kind}_{side}.stl"
    f.parent.mkdir(parents=True, exist_ok=True)
    render.write_stl(f, np.array(V) * 1000.0, np.array(F))
    return f


def _bracket_geoms(txt: str, side: str, keep_plate_top: bool) -> list:
    """발 부품의 기본 형상 가운데 발판 윗면 위에 선 것(발목 브래킷 — 혼 판·앞 받침판·원판·정지 갈비)의 이름. 덩어리로 그리는 발에서 이것만 보이게 한다.
    keep_plate_top=False면 발판 윗면에 낮게 붙은 것(굴림 발판의 덧살·앞 턱 — 그 발판에만 있는 것)은 뺀다."""
    P = walk.robot_params()
    m = mujoco.MjModel.from_xml_string(txt)
    bid = m.body(f"{side}_foot").id
    R = np.zeros(9)
    rows, z_sole = [], np.inf
    for g in range(m.ngeom):
        nm = m.geom(g).name or ""
        if m.geom_bodyid[g] != bid or m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH or not nm.startswith(f"{side}_foot__"):
            continue
        mujoco.mju_quat2Mat(R, m.geom_quat[g])
        zs = [float((m.geom_pos[g] + R.reshape(3, 3) @ (m.geom_size[g] * np.array([sx, sy, sz])))[2]) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        if nm.startswith(f"{side}_foot__sole"):
            z_sole = min(z_sole, min(zs))
        elif re.fullmatch(rf"{side}_foot__[0-9]+", nm):
            rows.append((nm, min(zs), max(zs)))
    z_pad = z_sole + float(P.foot.sole_pad) / 1000.0                                 # 발판 아랫면(패드 붙는 면)
    z_top = max(hi for _nm, lo, hi in rows if lo < z_pad + 0.0005 and hi - lo < 0.010)   # 발판 윗면 = 아랫면에서 시작하는 얇은 판들의 윗면
    low = 0.0 if keep_plate_top else 0.0075                                          # 덧살·앞 턱의 높이(6 mm)까지는 발판에 붙은 것
    return [nm for nm, lo, hi in rows if lo > z_top - 0.001 and hi > z_top + low]


def visual_xml(foot: str = "flat") -> str:
    """그림 모델 글자. 설계 그대로의 발(평발 설계면 flat, 굴림 발판 설계면 plate)은 단계 3.6의 그림 모델 그대로(CAD 메시),
    그 밖의 발 종류는 발판·패드 메시를 지우고 그 발바닥의 덩어리와 발목 브래킷을 그린다."""
    from sim.stage3 import video36 as v36
    from sim.walk import rl_model
    P = walk.robot_params()
    kind, spacing = rl_model.split_variant(foot)
    newest = max(f.stat().st_mtime for f in [ROOT / "params" / "robot.yaml", *(ROOT / "hardware" / "cad" / "parts").glob("*.py")])
    if not v36.VIS.exists() or v36.VIS.stat().st_mtime < newest:      # 설계가 바뀌면 그림 모델(CAD 메시)을 다시 만든다(30초)
        v36.prepare(P)
    txt = v36.VIS.read_text(encoding="utf-8")
    txt = txt.replace(f'offwidth="{v36.W}" offheight="{v36.H}"', f'offwidth="{W}" offheight="{H}"')
    txt = txt.replace('<headlight ambient="0.38 0.38 0.38" diffuse="0.35 0.35 0.35"', '<headlight ambient="0.62 0.62 0.62" diffuse="0.55 0.55 0.55"')   # 어두운 부품의 팔·다리가 보이게 밝게
    if spacing:
        txt = rl_model.shift_foot_y(txt, rl_model.foot_shift(spacing))
        dy = rl_model.foot_shift(spacing)
        for s, sg in (("l", 1.0), ("r", -1.0)):                      # 발판 메시는 자리표가 없어 형상에 pos를 단다
            for nm in ("foot", "foot_pad"):
                txt = txt.replace(f'<geom name="vis_{s}_{nm}" type="mesh"', f'<geom name="vis_{s}_{nm}" pos="0 {sg * dy:.6g} 0" type="mesh"', 1)
    if kind == rl_model.own_kind():
        return txt
    m = mujoco.MjModel.from_xml_path(str(rl_model.design_xml(spacing)))
    col = " ".join(f"{c:.3f}" for c in v36.REAL["print"])
    assets = []
    show = {s: _bracket_geoms(txt, s, kind in rl_model.SOLES) for s in ("l", "r")}
    for s in ("l", "r"):
        f = _sole_mesh(kind, s, m)
        assets.append(f'    <mesh name="walk_sole_{s}" file="{f}" scale="0.001 0.001 0.001" inertia="shell"/>')
        for nm in ("foot", "foot_pad"):
            txt, n = re.subn(rf'[ \t]*<geom name="vis_{s}_{nm}" [^>]*?/>\n', "", txt, count=1)
            assert n == 1, nm
        txt = re.sub(rf'(<geom name="{s}_foot__sole[a-z_]*" )', r'\1group="1" ', txt)                      # 설계 발판의 접촉 조각(다른 발바닥이므로 숨긴다)
        for g in show[s]:                                                                             # 발목 브래킷(기본 형상)을 보이게
            txt, n = re.subn(rf'(<geom name="{g}" [^>]*?)group="1" rgba="[^"]*"', rf'\1group="0" rgba="{col}"', txt, count=1)
            assert n == 1, g
        anchor = f'<site name="{s}_foot__sole"'
        assert anchor in txt
        txt = txt.replace(anchor, f'<geom name="vis_{s}_sole" type="mesh" mesh="walk_sole_{s}" rgba="{col}" contype="0" conaffinity="0" group="0" mass="0"/>\n' + anchor, 1)
    return txt.replace("  </asset>", "\n".join(assets) + "\n  </asset>", 1)


# ---------------------------------------------------------------- 기록
class Frames:
    """물리 단계마다 불려 1/FPS마다 qpos를 남긴다."""

    def __init__(self, sim, chain=None):
        self.rows, self.t0, self.next, self.chain = [], sim.d.time, 0.0, chain

    def __call__(self, sim):
        t = sim.d.time - self.t0
        if t + 1e-9 >= self.next:
            self.rows.append((t, sim.d.qpos.copy()))
            self.next += 1.0 / FPS
        if self.chain is not None:
            self.chain(sim)


def record_policy(run, vx: float, seconds: float, wz: float = 0.0, model: str = "judge") -> tuple:
    """정책을 걸려 (프레임, 정보). model: judge(판정 모델) 또는 train(학습용 CPU 모델)."""
    from sim.walk import w2
    from sim.walk.policy import Runner
    foot = json.loads((Path(run) / "policy.json").read_text(encoding="utf-8"))["foot"]
    r = Runner(run, xml_path=w2.judge_xml(foot) if model == "judge" else None)
    fr = {}

    def on_start(sim, _r):
        fr["f"] = Frames(sim, chain=sim.on_step)
        sim.on_step = fr["f"]
    ok, _lg = r.run(vx, 0.0, wz, seconds=seconds, on_start=on_start, every=1000, stop_when_fallen=False)
    rows = fr["f"].rows
    info = {"fell": not ok, "fell_at": None if ok else round(float(r.fell_at), 2), "foot": r.spec["foot"], "cond": r.spec["cond"], "run": r.spec["run"]}
    return rows, info


def record_b0(vx: float, seconds: float, servo_set: str = "sysid") -> tuple:
    """지금 걸음(B0)을 판정 모델에서 — W0에서 그 속도에 가장 나았던 걸음새."""
    from sim.stage3 import servo as sv
    from sim.walk import w2, zmp
    P = walk.robot_params()
    w0 = json.loads((ROOT / "docs" / "reports" / "walk_w0" / "summary.json").read_text(encoding="utf-8"))
    row = min((r for r in w0["sweep"]["rows"] if r.get("gp")), key=lambda r: abs(r["vx"] - vx))
    sv.MODEL_OVERRIDE[P.stage3.options[walk.cfg()["robot"]["option"]].variant] = w2.judge_xml(w2.base_name())      # 설계 그대로의 발(굴림 발판 설계면 plate)
    fr = {}

    def on_start(sim, _w):
        fr["f"] = Frames(sim, chain=sim.on_step)
        sim.on_step = fr["f"]
    info, _lg = zmp.run(P, float(row["vx"]), row["gp"], seconds=seconds, on_start=on_start, every=1000, servo_set=servo_set)
    return fr["f"].rows, {"fell": not info.get("ok"), "fell_at": info.get("fell_at"), "foot": w2.base_name(), "cond": "B0", "run": f"B0_{servo_set}", "vx": float(row["vx"])}


# ---------------------------------------------------------------- 그리기
def render(rows, path: Path, title: str, sub: str, foot: str = "flat", vx_cmd: float | None = None, notes: list | None = None, poster_at: float | None = None) -> dict:
    """프레임들을 두 방향(옆·비스듬히 앞)으로 그려 mp4와 표지 그림(가운데 프레임)을 쓴다. → {속도, 길이}.
    notes = [(시각, 글)]을 주면 아래 띠 둘째 줄에 속도 대신 그 시각까지의 마지막 글을 쓴다(단계 4-1 영상 — 펌웨어 상태가 바뀌는 때). poster_at = 표지로 쓸 시각(없으면 가운데)."""
    import imageio_ffmpeg
    from PIL import Image, ImageDraw
    from cad import scene
    m = mujoco.MjModel.from_xml_string(visual_xml(foot))
    d = mujoco.MjData(m)
    rd = mujoco.Renderer(m, height=H, width=W // 2)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[0] = 1
    cams = []
    for _k, az, el, label in CAMS:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.azimuth, cam.elevation, cam.distance = az, el, CAM_DIST
        cams.append((cam, label))
    path.parent.mkdir(parents=True, exist_ok=True)
    proc = subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H + BAND}", "-r", str(FPS),
                             "-i", "-", "-c:v", "libx264", "-preset", "slow", "-crf", "27", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)],
                            stdin=subprocess.PIPE)
    f_big, f_small = scene.font(19), scene.font(14)
    look = None
    a = 1.0 - math.exp(-1.0 / FPS / LOOK_TAU)
    T = rows[-1][0]
    half = len(rows) // 2
    speed = float(np.hypot(*(rows[-1][1][:2] - rows[half][1][:2])) / max(rows[-1][0] - rows[half][0], 1e-6))
    poster = None
    for n, (t, q) in enumerate(rows):
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_camlight(m, d)
        look = q[:2].copy() if look is None else look + a * (q[:2] - look)
        panes = []
        for cam, _label in cams:
            cam.lookat[:] = [look[0], look[1], LOOK_Z]
            rd.update_scene(d, camera=cam, scene_option=opt)
            panes.append(rd.render())
        img = Image.new("RGB", (W, H + BAND), (252, 252, 251))
        img.paste(Image.fromarray(np.hstack(panes)), (0, 0))
        dr = ImageDraw.Draw(img, "RGBA")
        k0 = max(0, n - FPS)
        v_now = float(np.hypot(*(q[:2] - rows[k0][1][:2])) / max(t - rows[k0][0], 1e-6)) if n > 5 else 0.0
        dr.text((16, H + 5), f"{title} — {sub}", font=f_big, fill=(20, 20, 20))
        if notes is not None:
            now = [x for tt, x in notes if tt <= t + 1e-9]
            dr.text((16, H + 30), f"{t:4.1f} s · " + (now[-1] if now else ""), font=f_small, fill=(70, 70, 70))
        else:
            dr.text((16, H + 30), f"{t:4.1f} s · 지금 속도 {v_now:.2f} m/s" + (f" · 명령 {vx_cmd:.2f} m/s" if vx_cmd is not None else ""), font=f_small, fill=(70, 70, 70))
        for i, (_cam, label) in enumerate(cams):
            dr.text((i * W // 2 + W // 2 - 14 - dr.textlength(label, font=f_small), H - 26), label, font=f_small, fill=(90, 90, 90))
        dr.line((W // 2, 0, W // 2, H), fill=(205, 205, 205), width=2)
        rgb = img.convert("RGB")
        proc.stdin.write(np.asarray(rgb).tobytes())
        if poster is None and (n == half if poster_at is None else t >= poster_at):
            poster = rgb
    proc.stdin.close()
    proc.wait()
    rd.close()
    if poster is not None:
        poster.save(path.with_suffix(".jpg"), quality=82)
    return {"speed": round(speed, 3), "seconds": round(float(T), 1), "file": path.name, "poster": path.with_suffix(".jpg").name, "bytes": path.stat().st_size}


COND_KO = {"B0": "B0 지금 걸음(ZMP 열린 루프)", "B1": "B1 ZMP 참조 따라 하기", "B2": "B2 서보 속도 한계 없이 학습", "B3": "B3 정확한 서보 한계",
           "B4": "B4 + 포획 구조·옆 방향", "B5": "B5 + 낙하 모양"}
FOOT_KO = {"flat": "평발", "rocker": "굴림 발", "toe": "앞꿈치 굴림 발", "plate": "설계 발판(굴림)", "solea": "발판 후보 A(뒤꿈치 호 R36)", "soleb": "발판 후보 B(뒤꿈치 호 R27)",
           "solec": "발판 후보 B′", "soled": "앞꿈치 호 R40", "solee": "앞꿈치 호 R80", "solef": "뒤꿈치 호 R20", "soleg": "발 앞쪽 10 mm 짧게", "soleh": "발 앞쪽 10 mm 길게"}


def _foot_ko(foot: str) -> str:
    from sim.walk import rl_model
    kind, spacing = rl_model.split_variant(foot)
    return FOOT_KO.get(kind, kind) + (f" · 발 간격 {spacing:.0f} mm" if spacing else "")


def clip(run, vx: float, seconds: float = 8.0, wz: float = 0.0, out: Path | None = None, label: str | None = None, ckpt: str | None = None,
         title: str | None = None) -> dict:
    """ckpt: 그 정책이 나온 저장본 이름(적어 두면 standard()가 같은 정책의 영상을 다시 찍지 않는다). title: 조건 이름 자리에 쓸 말(변형 실행 — 없으면 조건 이름)."""
    run = Path(run)
    rows, info = record_policy(run, vx, seconds, wz)
    name = f"{run.name}_v{int(round(vx * 100)):03d}" + (f"_w{int(round(abs(wz) * 10)):02d}" if wz else "")
    path = (out or OUT) / f"{name}.mp4"
    title = f"{title or COND_KO.get(info['cond'], info['cond'])} · {_foot_ko(info['foot'])}"
    seed = re.search("_s([0-9]+)", run.name)
    sub = (label or ("씨앗 " + seed.group(1) if seed else run.name)) + (f" · 돌기 명령 {wz:.1f} rad/s" if wz else "")
    res = render(rows, path, title, sub, info["foot"], vx)
    res.update(info, vx=vx, wz=wz, name=name, title=title, ckpt=ckpt)
    path.with_suffix(".json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    return res


def b0(vx: float, seconds: float = 8.0, servo_set: str = "sysid", out: Path | None = None) -> dict:
    rows, info = record_b0(vx, seconds, servo_set)
    own = info["foot"]
    name = f"B0_{servo_set}" + ("" if own == "flat" else f"_{own}") + f"_v{int(round(info['vx'] * 100)):03d}"      # 평발 설계 때의 영상(B0_sysid_v010)과 이름이 겹치지 않게
    path = (out or OUT) / f"{name}.mp4"
    title = f"{COND_KO['B0']} · {_foot_ko(own)}"
    res = render(rows, path, title, "서보 값: " + ("실물로 맞춘 값" if servo_set == "sysid" else "사양서 값"), own, info["vx"])
    res.update(info, wz=0.0, name=name, title=title)
    path.with_suffix(".json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    return res


def progress(run, vx: float, iters=(100, 300, 700, 1100, 1999), seconds: float = 6.0, out: Path | None = None) -> list:
    """학습 중간 저장본마다 같은 명령으로 걷는 영상 — 걸음이 바뀌어 가는 모습. 저장본은 학습 환경(.venv-rl)의 export가 임시 폴더에 내보낸다
    (실행 폴더의 마지막 정책 파일은 건드리지 않는다)."""
    import os
    import tempfile
    run = Path(run)
    res = []
    env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "LD_LIBRARY_PATH", "VIRTUAL_ENV")}
    env["PYTHONPATH"] = os.pathsep.join(str(ROOT / d) for d in ("hardware", "software")) + os.pathsep + str(ROOT)     # 코드는 hardware/·software/에 있다
    with tempfile.TemporaryDirectory(prefix="walk_ck_", dir=str(ROOT / "out")) as tmp:
        for it in iters:
            ck = run / f"model_{it}.pt"
            if not ck.exists():
                continue
            d = Path(tmp) / f"it{it}" / run.name                   # 실행 이름을 그대로 둔 폴더(정책 파일만)
            cp = subprocess.run([str(ROOT / ".venv-rl" / "bin" / "python"), "-m", "sim.walk.rl.export", str(run), "--ckpt", ck.name, "--out", str(d)],
                                cwd=ROOT, capture_output=True, text=True, env=env)
            if cp.returncode != 0:
                raise RuntimeError(cp.stderr[-400:])
            rows, info = record_policy(d, vx, seconds)
            n_it = it + 1 if it % 100 else it
            name = f"{run.name}_it{n_it:04d}_v{int(round(vx * 100)):03d}"
            path = (out or OUT) / f"{name}.mp4"
            title = f"{COND_KO.get(info['cond'], info['cond'])} · {_foot_ko(info['foot'])}"
            r = render(rows, path, title, f"갱신 {n_it}번째 정책", info["foot"], vx)
            r.update(info, vx=vx, wz=0.0, name=name, title=title, iter=int(n_it))
            path.with_suffix(".json").write_text(json.dumps(r, ensure_ascii=False, indent=1), encoding="utf-8")
            res.append(r)
    return res


def _one(args):
    kind, a, kw = args
    try:
        if kind == "clip":
            return clip(*a, **kw)
        if kind == "b0":
            return b0(*a, **kw)
        return progress(*a, **kw)
    except Exception as e:                                         # 영상 하나가 안 되어도 나머지는 찍는다
        return {"error": f"{kind} {a}: {e!r}"[:300]}


def standard(speeds=(0.10, 0.20, 0.30), jobs: int = 6, progress_for=("B3_flat_R3", "B5_rocker_R3"), force: bool = False, turn=(0.15, 1.2)) -> list:
    """페이지에 올릴 기본 묶음: 지금 걸음(B0) 둘 + 끝난 본 실행의 묶음(조건 × 발 × 변형)마다 가장 낮은 씨앗의 정책을 speeds로 + 고른 묶음(progress_for)의
    학습 진행 영상과 방향 전환 영상(turn = 걷는 속도, 돌기 명령). 이미 같은 정책(저장본 이름)으로 찍은 영상은 건너뛴다(force면 다시)."""
    import multiprocessing as mp
    from sim.walk import w2
    names = w2.runs()
    first = {}
    for n in names:
        first.setdefault(w2.group(n), n)                           # 이름 순서라 가장 낮은 씨앗
    tasks = []

    def fresh(name: str, ckpt: str | None) -> bool:
        p = OUT / f"{name}.json"
        if force or not p.exists() or not (OUT / f"{name}.mp4").exists():
            return True
        return ckpt is not None and json.loads(p.read_text(encoding="utf-8")).get("ckpt") != ckpt
    for vx in (0.10, 0.16):
        if fresh(f"B0_sysid_v{int(round(vx * 100)):03d}", None):
            tasks.append(("b0", (vx,), {}))
    for g, n in sorted(first.items()):
        ck = w2.spec_of(n)["ckpt"]
        for vx in speeds:
            if fresh(f"{n}_v{int(round(vx * 100)):03d}", ck):
                tasks.append(("clip", (str(RL / n), vx), {"ckpt": ck}))
        if g in progress_for and fresh(f"{n}_it2000_v020", None):
            tasks.append(("progress", (str(RL / n), 0.20), {}))
        if g in progress_for and turn and fresh(f"{n}_v{int(round(turn[0] * 100)):03d}_w{int(round(abs(turn[1]) * 10)):02d}", ck):
            tasks.append(("clip", (str(RL / n), turn[0]), {"ckpt": ck, "wz": turn[1]}))
    with mp.get_context("spawn").Pool(jobs) as pool:
        res = pool.map(_one, tasks, chunksize=1)
    out = []
    for r in res:
        out += r if isinstance(r, list) else [r]
    for r in out:
        print(r.get("error") or f"{r['file']} {r['speed']:.2f} m/s" + (" 넘어짐" if r.get("fell") else ""), flush=True)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("clip", "b0", "progress", "standard"))
    ap.add_argument("run", nargs="?")
    ap.add_argument("--vx", type=float, default=0.20)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--set", default="sysid")
    ap.add_argument("--label", default=None)                 # 영상 아래 글과 페이지 묶음 제목에 붙는 말(시험 학습·고치기 전 정책 등)
    ap.add_argument("--title", default=None)                 # 조건 이름 자리에 쓸 말(보상을 하나씩만 켠 변형처럼 조건 이름으로는 모자랄 때)
    a = ap.parse_args()
    if a.cmd == "clip":
        res = clip(a.run, a.vx, a.seconds, a.wz, label=a.label, title=a.title)
        if a.label:                                          # 페이지가 묶음 제목에 쓰도록 적어 둔다
            p = OUT / f"{res['name']}.json"
            p.write_text(json.dumps({**res, "label": a.label}, ensure_ascii=False, indent=1), encoding="utf-8")
        print(res)
    elif a.cmd == "b0":
        print(b0(a.vx, a.seconds, a.set))
    elif a.cmd == "standard":
        standard()
    else:
        for r in progress(a.run, a.vx, seconds=a.seconds):
            print(r)


if __name__ == "__main__":
    main()
