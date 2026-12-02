"""단계 4-3 보고서 그림(docs/reports/stage43/) — 몸짓 자세, 얼굴 표정, '눈이 먼저', 끄기 동작.

    python -m sim.twin.figures            # 모두(약 1분)
    python -m sim.twin.figures gestures   # 하나만: gestures · faces · eyes · shutdown · bowfall

몸짓 자세는 시뮬 없이 그린다(펌웨어 재생기와 같은 계산으로 낸 목표 자세 — sim.sil.gestures.values/targets). 나머지는 트윈을 한 번 돌려 그 프레임에서 뽑는다.
"""
from __future__ import annotations

import math
import sys

import numpy as np

from cad import ROOT
from sim.twin import face as fc

OUT = ROOT / "docs" / "reports" / "stage43"
KO = {"wave": "흔들기", "point": "가리키기", "hug": "안기", "bow": "인사", "nod": "끄덕임", "talk": "말할 때의 작은 몸짓"}


def _label(img, text, size=17):
    from PIL import Image, ImageDraw
    from cad import scene
    im = Image.fromarray(img)
    dr = ImageDraw.Draw(im, "RGBA")
    f = scene.font(size)
    w = dr.textlength(text, font=f)
    dr.rectangle((6, 6, 16 + w, 12 + size + 6), fill=(255, 255, 255, 215))
    dr.text((11, 9), text, font=f, fill=(20, 20, 20))
    return np.asarray(im)


def _sheet(rows, path):
    from PIL import Image
    OUT.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.vstack([np.hstack(r) for r in rows])).save(path, quality=86)
    return path


def standing_qpos(q_deg: dict) -> np.ndarray:
    """관절 각(deg)으로 선 자세의 qpos — 발바닥이 바닥에 평평하게 놓이도록 몸통을 숙이고(−(고관절 + 무릎 + 발목)) 높이를 맞춘다."""
    import mujoco
    from sim.walk import w2
    m = mujoco.MjModel.from_xml_path(str(w2.judge_xml(w2.base_name())))
    d = mujoco.MjData(m)
    d.qpos[:] = m.qpos0
    for j, v in q_deg.items():
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = math.radians(v)
    pitch = -math.radians(q_deg["l_hip_pitch"] + q_deg["l_knee"] + q_deg["l_ankle_pitch"])
    d.qpos[3:7] = [math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0]
    mujoco.mj_kinematics(m, d)
    d.qpos[2] -= min(float(d.site_xpos[m.site(f"{s}_foot__sole").id][2]) for s in ("l", "r"))
    return d.qpos.copy()


def gestures(size=(420, 470)):
    """몸짓마다 가장 뻗은 순간의 목표 자세 — 앞에서 비스듬히와 옆에서."""
    from sim.sil import gestures as G
    from sim.twin import render
    peak = {"wave": (2.2, 1, fc.Face("joy", 0.8)), "point": (2.0, 1, fc.Face("neutral", 0.6)), "hug": (3.0, 0, fc.Face("joy", 1.0)),
            "bow": (1.6, 0, fc.Face("joy", 0.5)), "nod": (0.25, 0, fc.Face("joy", 0.4)), "talk": (1.1, 0, fc.Face("neutral", 0.6, mouth=0.7))}
    tiles = []
    for name, (t, side, face) in peak.items():
        row = min(G.values(name), key=lambda r: abs(r[0] - t))[1]
        q = standing_qpos(G.targets(name, row, side))
        look = [float(q[0]), float(q[1]), 0.25]
        a = render.still(q, face, camera={"azimuth": 180.0 - 30.0, "elevation": -6.0, "distance": 0.95, "lookat": look}, size=size)
        b = render.still(q, face, camera={"azimuth": -90.0, "elevation": -4.0, "distance": 0.95, "lookat": look}, size=size)
        tiles.append((_label(a, f"{KO[name]}({name})"), b))
    rows = [[tiles[0][0], tiles[0][1], tiles[1][0], tiles[1][1]], [tiles[2][0], tiles[2][1], tiles[3][0], tiles[3][1]], [tiles[4][0], tiles[4][1], tiles[5][0], tiles[5][1]]]
    return _sheet(rows, OUT / "gestures.jpg")


def faces():
    """화면 얼굴(자리값): 표정 여섯 × (보통 · 옆을 봄 · 말하는 중)."""
    from PIL import Image
    rows = []
    for emo in fc.EMOTIONS:
        row = [fc.draw(fc.Face(emo, 0.8)), fc.draw(fc.Face(emo, 0.8, eye=(0.9, 0.2))), fc.draw(fc.Face(emo, 0.8, mouth=0.8))]
        row = [np.asarray(Image.fromarray(x).resize((384, 180), Image.LANCZOS)) for x in row]
        row[0] = _label(row[0], emo, 15)
        rows.append([np.pad(x, ((3, 3), (3, 3), (0, 0)), constant_values=255) for x in row])
    return _sheet(rows, OUT / "faces.jpg")


def _twin(script, persons):
    from sim.twin.twin import Twin
    tw = Twin(persons=persons)
    tw.play(script)
    return tw


def _at(tw, t):
    return min(tw.frames, key=lambda f: abs(f[0] - t))


def eyes(size=(400, 330)):
    """눈이 먼저, 고개가 따라간다: 대상이 오른쪽 40°에서 왼쪽 40°로 옮겨 간 뒤 0·0.07·0.2·0.35·0.6초."""
    from sim.twin import render
    tw = _twin([{"t": 0.3, "mode": "stand"}, {"t": 3.6, "do": {"gaze": {"target": "person:1"}}}, {"t": 5.0, "person": "person:1", "pos": [0.9, 0.75, 0.58]}, {"t": 6.2, "end": True}],
               {"person:1": [0.9, -0.75, 0.58]})
    row = []
    for dt in (-0.40, 0.10, 0.20, 0.35, 0.70):
        t, q, face, _p = _at(tw, 5.0 + dt)
        img = render.still(q, face, camera={"azimuth": 180.0, "elevation": -3.0, "distance": 0.42}, size=size)
        row.append(_label(img, f"{dt:+.2f} s" if dt > 0 else "옮겨 가기 전", 15))
    return _sheet([row], OUT / "eyes_first.jpg")


def shutdown(size=(380, 250)):
    """끄기 동작: 옆에서 본 여덟 순간."""
    from sim.twin import render
    tw = _twin([{"t": 0.3, "mode": "stand"}, {"t": 4.2, "mode": "off"}, {"t": 4.2, "do": {"face": {"emotion": "sleepy", "intensity": 0.9}}}, {"t": 25.5, "end": True}], {})
    notes = [(2.6, "앉기"), (4.4, "팔을 뒤로, 깊이 앉기"), (6.0, "뒤로 넘어가 아래팔로 받침"), (10.5, "다리를 반쯤 폄"), (13.6, "팔을 옆으로 벌리며(35°)"), (15.8, "70° — 몸통이 내려간다"), (17.4, "80° — 다 내려놓음"), (20.3, "팔을 몸 옆으로, 토크 끔")]
    tiles = []
    for dt, text in notes:
        t, q, face, _p = _at(tw, 4.2 + dt)
        img = render.still(q, face, camera={"azimuth": -90.0, "elevation": -9.0, "distance": 0.95, "lookat": [float(q[0]) - 0.07, float(q[1]), 0.11]}, size=size)
        tiles.append(_label(img, f"{dt:.1f} s  {text}", 14))
    return _sheet([tiles[:4], tiles[4:]], OUT / "shutdown.jpg")


def bowfall(size=(380, 300)):
    """인사 도중 천천히 밀려 넘어짐: 숙임 → 밀림 → 목 반사 → 누운 뒤."""
    from sim.twin import render
    tw = _twin([{"t": 0.3, "mode": "stand"}, {"t": 5.0, "do": {"gesture": {"name": "bow", "speed": 50}, "face": {"emotion": "joy", "intensity": 0.6}}},
                {"t": 7.6, "push": [3.4, 0, 0], "seconds": 2.5}, {"t": 12.5, "end": True}], {})
    tilt = lambda q: math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (q[4] ** 2 + q[5] ** 2)))))
    t45 = next((t for t, q, _f, _p in tw.frames if t > 7.6 and tilt(q) > 45.0), 9.0)
    row = []
    for t_, text in ((7.4, "인사(몸통 25°)"), (t45 - 0.25, "밀려 기운다"), (t45 + 0.12, "목 반사 — 고개를 옆으로"), (t45 + 0.45, "바닥에 닿음"), (12.0, "누운 뒤")):
        t, q, face, _p = _at(tw, t_)
        img = render.still(q, face, camera={"azimuth": -65.0, "elevation": -10.0, "distance": 1.0, "lookat": [float(q[0]) + 0.08, float(q[1]), 0.13]}, size=size)
        row.append(_label(img, text, 14))
    return _sheet([row], OUT / "bow_fall.jpg")


ALL = {"gestures": gestures, "faces": faces, "eyes": eyes, "shutdown": shutdown, "bowfall": bowfall}

if __name__ == "__main__":
    names = sys.argv[1:] or list(ALL)
    if len(names) > 1:                                         # 트윈을 돌리는 그림은 하나씩 따로 프로세스로(펌웨어 한 벌은 프로세스에 하나)
        import subprocess
        for n in names:
            subprocess.run([sys.executable, "-m", "sim.twin.figures", n], check=True)
    else:
        print(ALL[names[0]]())
