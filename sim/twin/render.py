"""트윈 영상 — 폰 화면에 얼굴이 보이는 그림 모델(단계 3.6·보행 영상의 CAD 메시 모델 + 화면 텍스처 + 사람 자리 표시)로 프레임을 그린다.

화면 = 폰 앞면 바로 앞의 얇은 판에 2D 텍스처를 입히고, 프레임마다 얼굴 그림(sim.twin.face.draw)으로 바꿔 올린다(mjr_uploadTexture).
두 화면을 나란히: 왼쪽 = 장면(로봇과 사람 자리, 세계에 고정된 방향), 오른쪽 = 얼굴 쪽에서 가까이(몸의 방향을 따라 돈다).
"""
from __future__ import annotations

import math
import re
import subprocess
from pathlib import Path

import mujoco
import numpy as np

from sim.twin import face as fc

PW, PH = 640, 560                 # 화면 하나의 크기
BAND = 56
FPS = 30
PERSONS = 2                       # 그림 모델에 넣어 두는 사람 표시 수
SCENE = {"azimuth": 24.0, "elevation": -20.0, "distance": 0.95, "per_m": 0.55, "max": 1.9, "look_z": 0.25}       # 장면 카메라: 로봇의 뒤 위에서(사람이 카메라와 로봇 사이에 서지 않게) 로봇과 사람의 가운데를 보고, 둘 사이가 멀수록 물러난다
PERSON_GROUP = 3                  # 사람 표시는 장면 화면에만(가까이 화면에서는 카메라와 로봇 사이에 서게 된다)
CLOSE = {"azimuth": 180.0 - 28.0, "elevation": -4.0, "distance": 0.62, "above": 0.01}


def visual_xml() -> str:
    """보행 영상의 그림 모델 + 얼굴 화면 + 사람 자리 표시(움직이는 mocap 몸체)."""
    from cad.params import load
    from sim.walk import video as wv
    P = load()
    txt = wv.visual_xml("plate")
    txt = re.sub(r'offwidth="\d+" offheight="\d+"', f'offwidth="{PW}" offheight="{PH}"', txt, count=1)
    m = re.search(r'<geom name="phone__0" type="box" size="([^"]+)" pos="([^"]+)"', txt)
    hx, hy, hz = (float(v) for v in m.group(1).split())
    px, py, pz = (float(v) for v in m.group(2).split())
    b = float(P.phone.screen_border) / 1000.0
    asset = (f'    <texture name="face" type="2d" builtin="flat" width="{fc.W}" height="{fc.H}" rgb1="0 0 0"/>\n'
             '    <material name="face" texture="face" texuniform="false" texrepeat="1 1" emission="1" specular="0" shininess="0" reflectance="0"/>\n'
             '    <material name="person" rgba="0.96 0.72 0.50 1" specular="0.1" shininess="0.2" reflectance="0"/>\n'
             '    <material name="person_body" rgba="0.78 0.80 0.84 0.55" specular="0" shininess="0" reflectance="0"/>\n')
    txt = txt.replace("  </asset>", asset + "  </asset>", 1)
    # 화면 판: 판의 x·y·z = 머리의 y(왼쪽)·z(위)·x(화면 법선) — 2D 텍스처는 판의 xy에 입혀진다
    screen = (f'<geom name="face_screen" type="box" size="{hy - b:.5f} {hz - b:.5f} 0.0002" pos="{px + hx + 0.0004:.6f} {py:.6f} {pz:.6f}" quat="0.5 0.5 0.5 0.5" '
              'material="face" contype="0" conaffinity="0" group="0" mass="0"/>\n          ')
    txt = txt.replace('<geom name="phone__0" type="box"', screen + '<geom name="phone__0" type="box"', 1)
    people = ""
    for i in range(PERSONS):
        people += (f'    <body name="person{i}" mocap="true" pos="0 0 -5">\n'
                   f'      <geom type="sphere" size="0.07" material="person" contype="0" conaffinity="0" group="{PERSON_GROUP}"/>\n'
                   f'      <geom type="capsule" fromto="0 0 -0.11 0 0 -0.50" size="0.03" material="person_body" contype="0" conaffinity="0" group="{PERSON_GROUP}"/>\n'
                   '    </body>\n')
    return txt.replace("  <worldbody>\n", "  <worldbody>\n" + people, 1)


def _yaw(q) -> float:
    w, x, y, z = q[3:7]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def render(frames, path: Path, title: str, notes=None, cmds=None, poster_at=None, slow: int = 1) -> dict:
    """frames = [(시각, qpos, Face, {사람: 자리})] → mp4 + 표지 jpg. notes·cmds = [(시각, 글)]: 아래 띠 첫 줄에 설명, 둘째 줄에 폰이 보낸 명령.
    slow = 2면 프레임마다 두 번 써서 두 배 느리게 보인다(시각 글자는 실제 시각)."""
    import imageio_ffmpeg
    from PIL import Image, ImageDraw
    from cad import scene
    m = mujoco.MjModel.from_xml_string(visual_xml())
    d = mujoco.MjData(m)
    rd = mujoco.Renderer(m, height=PH, width=PW)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[0] = 1
    opt_scene = mujoco.MjvOption()
    opt_scene.geomgroup[:] = 0
    opt_scene.geomgroup[0] = opt_scene.geomgroup[PERSON_GROUP] = 1
    tid = m.texture("face").id
    adr, n_tex = int(m.tex_adr[tid]), fc.W * fc.H * 3
    head = m.body("head").id
    mocap = [int(m.body_mocapid[m.body(f"person{i}").id]) for i in range(PERSONS)]
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    path.parent.mkdir(parents=True, exist_ok=True)
    Wt, Ht = 2 * PW, PH + BAND
    proc = subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{Wt}x{Ht}", "-r", str(FPS),
                             "-i", "-", "-c:v", "libx264", "-preset", "slow", "-crf", "26", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)], stdin=subprocess.PIPE)
    f_big, f_small = scene.font(19), scene.font(14)
    look, yaw_s = None, None
    a_look = 1.0 - math.exp(-1.0 / FPS / 0.35)
    poster, last_face = None, None
    half = len(frames) // 2
    notes, cmds = notes or [], cmds or []
    for n, (t, q, face, persons) in enumerate(frames):
        d.qpos[:] = q
        for i, mid in enumerate(mocap):
            p = list(persons.values())[i] if i < len(persons) else None
            d.mocap_pos[mid] = p if p is not None else [0.0, 0.0, -5.0]
        mujoco.mj_kinematics(m, d)
        mujoco.mj_camlight(m, d)
        key = (face.emotion, round(face.intensity, 2), round(face.eye[0], 2), round(face.eye[1], 2), round(face.blink, 2), round(face.mouth, 2))
        if key != last_face:                                  # 얼굴이 바뀐 프레임에만 텍스처를 다시 올린다
            m.tex_data[adr:adr + n_tex] = fc.draw(face).reshape(-1)
            rd._gl_context.make_current()
            mujoco.mjr_uploadTexture(m, rd._mjr_context, tid)
            last_face = key
        yaw = _yaw(q)
        near = [p for p in persons.values() if np.hypot(*(p[:2] - q[:2])) < 2.5]
        tgt = np.append(q[:2] if not near else 0.5 * (q[:2] + near[0][:2]), SCENE["distance"] + SCENE["per_m"] * (np.hypot(*(near[0][:2] - q[:2])) if near else 0.0))
        look = tgt.copy() if look is None else look + a_look * (tgt - look)
        yaw_s = yaw if yaw_s is None else yaw_s + a_look * ((yaw - yaw_s + math.pi) % (2.0 * math.pi) - math.pi)
        panes = []
        cam.azimuth, cam.elevation, cam.distance = SCENE["azimuth"], SCENE["elevation"], min(float(look[2]), SCENE["max"])
        cam.lookat[:] = [look[0], look[1], SCENE["look_z"]]
        rd.update_scene(d, camera=cam, scene_option=opt_scene)
        panes.append(rd.render().copy())
        hp = d.xpos[head]
        cam.azimuth, cam.elevation, cam.distance = CLOSE["azimuth"] + math.degrees(yaw_s), CLOSE["elevation"], CLOSE["distance"]
        cam.lookat[:] = [hp[0], hp[1], max(0.12, hp[2] + CLOSE["above"])]
        rd.update_scene(d, camera=cam, scene_option=opt)
        panes.append(rd.render().copy())
        img = Image.new("RGB", (Wt, Ht), (252, 252, 251))
        img.paste(Image.fromarray(np.hstack(panes)), (0, 0))
        dr = ImageDraw.Draw(img, "RGBA")
        note = [x for tt, x in notes if tt <= t + 1e-9]
        cmd = [(tt, x) for tt, x in cmds if tt <= t + 1e-9]
        dr.text((16, PH + 6), f"{title}" + (f" — {note[-1]}" if note else ""), font=f_big, fill=(20, 20, 20))
        line = f"{t:5.1f} s"
        if cmd:
            recent = [x for tt, x in cmd[-3:] if t - tt < 4.0]
            line += " · 폰 → 보드: " + "  |  ".join(recent) if recent else ""
        dr.text((16, PH + 32), line, font=f_small, fill=(70, 70, 70))
        for i, label in enumerate(("장면(뒤에서)", "얼굴 쪽에서")):
            dr.text((i * PW + PW - 14 - dr.textlength(label, font=f_small), PH - 24), label, font=f_small, fill=(90, 90, 90))
        dr.line((PW, 0, PW, PH), fill=(205, 205, 205), width=2)
        rgb = img.convert("RGB")
        for _ in range(max(1, int(slow))):
            proc.stdin.write(np.asarray(rgb).tobytes())
        if poster is None and (n == half if poster_at is None else t >= float(poster_at)):
            poster = rgb
    proc.stdin.close()
    proc.wait()
    rd.close()
    if poster is not None:
        poster.save(path.with_suffix(".jpg"), quality=84)
    return {"file": path.name, "poster": path.with_suffix(".jpg").name, "seconds": round(float(frames[-1][0]), 1) if frames else 0.0, "bytes": path.stat().st_size, "frames": len(frames)}


def still(q, face, persons=None, path: Path | None = None, camera=None, size=(PW, PH)):
    """한 장면만(시험·보고서 그림). camera = {"azimuth", "elevation", "distance", "lookat"} — 없으면 얼굴 쪽에서."""
    from PIL import Image
    m = mujoco.MjModel.from_xml_string(visual_xml())
    d = mujoco.MjData(m)
    rd = mujoco.Renderer(m, height=size[1], width=size[0])
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 0
    opt.geomgroup[0] = 1
    tid = m.texture("face").id
    adr = int(m.tex_adr[tid])
    m.tex_data[adr:adr + fc.W * fc.H * 3] = fc.draw(face).reshape(-1)
    rd._gl_context.make_current()
    mujoco.mjr_uploadTexture(m, rd._mjr_context, tid)
    d.qpos[:] = q
    for i in range(PERSONS):
        p = list((persons or {}).values())[i] if i < len(persons or {}) else None
        d.mocap_pos[int(m.body_mocapid[m.body(f"person{i}").id])] = p if p is not None else [0.0, 0.0, -5.0]
    mujoco.mj_kinematics(m, d)
    mujoco.mj_camlight(m, d)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    hp = d.xpos[m.body("head").id]
    c = camera or {}
    cam.azimuth = c.get("azimuth", CLOSE["azimuth"] + math.degrees(_yaw(q)))
    cam.elevation, cam.distance = c.get("elevation", CLOSE["elevation"]), c.get("distance", CLOSE["distance"])
    cam.lookat[:] = c.get("lookat", [hp[0], hp[1], hp[2] + CLOSE["above"]])
    rd.update_scene(d, camera=cam, scene_option=opt)
    img = rd.render().copy()
    rd.close()
    if path is not None:
        Image.fromarray(img).save(path, quality=88)
    return img


class LiveView:
    """실시간 보기(sim.twin.server): 지금 자세·얼굴을 한 장씩 그려 JPEG로. 한 스레드에서만 쓴다(그리는 문맥이 스레드에 묶인다)."""

    def __init__(self, size=(PW, PH)):
        self.m = mujoco.MjModel.from_xml_string(visual_xml())
        self.d = mujoco.MjData(self.m)
        self.rd = mujoco.Renderer(self.m, height=size[1], width=size[0])
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[:] = 0
        self.opt.geomgroup[0] = self.opt.geomgroup[PERSON_GROUP] = 1
        self.tid = self.m.texture("face").id
        self.adr = int(self.m.tex_adr[self.tid])
        self.mocap = [int(self.m.body_mocapid[self.m.body(f"person{i}").id]) for i in range(PERSONS)]
        self.head = self.m.body("head").id
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.yaw = None
        self.key = None

    def jpeg(self, q, face, persons=None, quality: int = 72) -> bytes:
        import io
        from PIL import Image
        m, d = self.m, self.d
        d.qpos[:] = q
        ps = list((persons or {}).values())
        for i, mid in enumerate(self.mocap):
            d.mocap_pos[mid] = ps[i] if i < len(ps) else [0.0, 0.0, -5.0]
        mujoco.mj_kinematics(m, d)
        mujoco.mj_camlight(m, d)
        key = (face.emotion, round(face.intensity, 2), round(face.eye[0], 2), round(face.eye[1], 2), round(face.blink, 2), round(face.mouth, 2))
        if key != self.key:
            m.tex_data[self.adr:self.adr + fc.W * fc.H * 3] = fc.draw(face).reshape(-1)
            self.rd._gl_context.make_current()
            mujoco.mjr_uploadTexture(m, self.rd._mjr_context, self.tid)
            self.key = key
        yaw = _yaw(q)
        self.yaw = yaw if self.yaw is None else self.yaw + 0.15 * ((yaw - self.yaw + math.pi) % (2.0 * math.pi) - math.pi)
        hp = d.xpos[self.head]
        self.cam.azimuth, self.cam.elevation, self.cam.distance = CLOSE["azimuth"] + math.degrees(self.yaw), -8.0, 0.95
        self.cam.lookat[:] = [hp[0], hp[1], max(0.15, hp[2] - 0.10)]
        self.rd.update_scene(d, camera=self.cam, scene_option=self.opt)
        buf = io.BytesIO()
        Image.fromarray(self.rd.render()).save(buf, format="JPEG", quality=quality)
        return buf.getvalue()
