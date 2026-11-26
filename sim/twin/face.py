"""폰 화면의 얼굴 — 트윈이 그리는 것(단계 6 앱의 얼굴이 정해지기 전의 자리값. 표정 이름도 정의서 v0의 예 'joy' 말고는 여기서 정했다).

    from sim.twin.face import Face, draw
    f = Face(emotion="joy", intensity=0.7, eye=(0.5, 0.0))
    img = draw(f)                      # (240, 512, 3) uint8 — 화면 텍스처

눈은 화면에서 왼쪽·오른쪽으로 움직여 보는 쪽을 가리킨다(eye x + = 화면 오른쪽 = 로봇의 왼쪽 = 목 팬 +, y + = 위). 빠르게 볼 때 고개보다 눈이 먼저 간다(SPEC 6장).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

EMOTIONS = ("neutral", "joy", "sad", "surprise", "angry", "sleepy")
W, H = 512, 240
BG = (9, 11, 16)
INK = (120, 228, 255)
SS = 2                              # 그릴 때의 배율(가장자리를 부드럽게)


@dataclass
class Face:
    emotion: str = "neutral"
    intensity: float = 0.6          # 0~1
    eye: tuple = (0.0, 0.0)         # 눈이 보는 쪽(−1~1)
    blink: float = 0.0              # 0 뜸 ~ 1 감음
    mouth: float = 0.0              # 0 다묾 ~ 1 벌림(말하는 중)
    talking: bool = False

    def clamped(self) -> "Face":
        c = lambda v, lo=-1.0, hi=1.0: min(max(float(v), lo), hi)
        return replace(self, emotion=self.emotion if self.emotion in EMOTIONS else "neutral", intensity=c(self.intensity, 0.0), eye=(c(self.eye[0]), c(self.eye[1])),
                       blink=c(self.blink, 0.0), mouth=c(self.mouth, 0.0))


def blend(a: Face, b: Face, k: float) -> Face:
    """a에서 b로 k(0~1)만큼. 표정 이름은 반을 넘으면 바뀐다(눈·입 크기는 세기로 이어진다)."""
    m = lambda x, y: (1.0 - k) * x + k * y
    emo = b.emotion if k >= 0.5 else a.emotion
    inten = m(a.intensity, b.intensity) if a.emotion == b.emotion else (b.intensity * (2.0 * k - 1.0) if k >= 0.5 else a.intensity * (1.0 - 2.0 * k))
    return Face(emo, inten, (m(a.eye[0], b.eye[0]), m(a.eye[1], b.eye[1])), m(a.blink, b.blink), m(a.mouth, b.mouth), b.talking)


def draw(face: Face, w: int = W, h: int = H) -> np.ndarray:
    from PIL import Image, ImageDraw
    f = face.clamped()
    s = SS
    img = Image.new("RGB", (w * s, h * s), BG)
    dr = ImageDraw.Draw(img)
    k = f.intensity
    emo = f.emotion
    ex, ey = f.eye
    # 눈: 둥근 네모 둘. 보는 쪽으로 통째로 옮기고, 깜박이면 납작해진다
    ew, eh = 0.165 * w, 0.44 * h
    if emo == "surprise":
        ew, eh = ew * (1.0 + 0.12 * k), eh * (1.0 + 0.16 * k)
    cy = 0.43 * h - ey * 0.11 * h
    open_ = max(0.06, 1.0 - f.blink)
    if emo == "sleepy":
        open_ *= 1.0 - 0.55 * k
    for sgn in (-1.0, 1.0):                       # −1 = 화면 왼쪽 눈
        cx = 0.5 * w + sgn * 0.205 * w + ex * 0.085 * w
        x0, x1 = cx - ew / 2, cx + ew / 2
        y0, y1 = cy - eh / 2 * open_, cy + eh / 2 * open_
        r = min(ew, y1 - y0) * 0.42
        dr.rounded_rectangle((x0 * s, y0 * s, x1 * s, y1 * s), radius=r * s, fill=INK)
        if open_ > 0.5 and emo != "joy":           # 눈 속 반짝임 — 보는 쪽으로 조금 더 간다(눈꺼풀이 그 위를 덮는다)
            hx, hy = cx + ex * 0.02 * w - 0.22 * ew, cy - 0.20 * eh * open_
            dr.ellipse(((hx - 0.07 * ew) * s, (hy - 0.07 * ew) * s, (hx + 0.07 * ew) * s, (hy + 0.07 * ew) * s), fill=(235, 250, 255))
        if emo == "joy" and k > 0.05:              # 웃는 눈: 아래를 둥글게 가려 초승달로
            lift = eh * (0.30 + 0.45 * k) * open_
            dr.ellipse(((x0 - 0.12 * ew) * s, (y1 - lift) * s, (x1 + 0.12 * ew) * s, (y1 + lift * 1.25) * s), fill=BG)
        elif emo in ("sad", "angry") and k > 0.05:   # 눈꺼풀을 비스듬히: 슬픔은 바깥이 처지고, 화남은 안쪽이 내려온다
            drop = eh * (0.18 + 0.42 * k) * open_
            inner_low = emo == "angry"
            xin, xout = (x1, x0) if sgn < 0 else (x0, x1)      # 안쪽 = 화면 가운데 쪽
            ya, yb = (y0 + drop, y0 - 2) if inner_low else (y0 - 2, y0 + drop)
            dr.polygon([(xin * s, (y0 - 6) * s), (xout * s, (y0 - 6) * s), (xout * s, yb * s), (xin * s, ya * s)], fill=BG)
    # 입
    mx, my = 0.5 * w + ex * 0.03 * w, 0.80 * h - ey * 0.03 * h
    mw = 0.13 * w
    lw = max(2, int(0.022 * h * s))
    if f.mouth > 0.03:                             # 말하는 중: 벌린 만큼의 둥근 입
        oh = (0.03 + 0.15 * f.mouth) * h
        ow = mw * (0.55 + 0.25 * (1.0 - f.mouth))
        dr.rounded_rectangle(((mx - ow / 2) * s, (my - oh / 2) * s, (mx + ow / 2) * s, (my + oh / 2) * s), radius=min(ow, oh) * 0.45 * s, fill=INK)
    elif emo == "surprise" and k > 0.05:
        rr = (0.035 + 0.045 * k) * h
        dr.ellipse(((mx - rr) * s, (my - rr) * s, (mx + rr) * s, (my + rr) * s), outline=INK, width=lw)
    else:
        curve = {"neutral": 0.25, "joy": 0.45 + 0.55 * k, "sad": -(0.25 + 0.6 * k), "angry": -0.15 * k, "sleepy": 0.1}.get(emo, 0.25)
        ww = mw * (1.0 + (0.35 * k if emo == "joy" else 0.0))
        if abs(curve) < 0.06:
            dr.line(((mx - ww / 2) * s, my * s, (mx + ww / 2) * s, my * s), fill=INK, width=lw)
        else:
            d_ = abs(curve) * 0.11 * h                 # 입꼬리와 가운데의 높이 차
            R = (ww * ww / 4 + d_ * d_) / (2 * d_)       # 그 호의 반지름
            half = math.degrees(math.asin(min(1.0, ww / 2 / R)))
            if curve > 0:                              # 웃음: 원의 아래쪽 호
                c = (mx, my + d_ / 2 - R)
                a0, a1 = 90 - half, 90 + half
            else:                                      # 처진 입: 위쪽 호
                c = (mx, my - d_ / 2 + R)
                a0, a1 = 270 - half, 270 + half
            dr.arc(((c[0] - R) * s, (c[1] - R) * s, (c[0] + R) * s, (c[1] + R) * s), a0, a1, fill=INK, width=lw)
    return np.asarray(img.resize((w, h), Image.LANCZOS))


def blink_amount(t: float, seed: int = 0) -> float:
    """저절로 깜박임: 3~5초에 한 번, 0.16초 동안."""
    period = 3.6 + 1.3 * math.sin(0.37 * t + seed)
    ph = (t + 0.7 * seed) % period
    return max(0.0, 1.0 - abs(ph - 0.08) / 0.08) if ph < 0.16 else 0.0


def mouth_for(text: str, t: float, rate: float = 5.5) -> float:
    """말하는 중의 입 벌림(0~1): 글자마다 다른 크기로(글에서 정해진다 — 같은 글이면 같은 입 모양). rate = 초당 음절."""
    chars = [c for c in text if not c.isspace()]
    if not chars:
        return 0.0
    i = t * rate
    n = int(i)
    if n >= len(chars):
        return 0.0
    c = chars[n]
    if c in ".,!?~…":
        return 0.0
    level = 0.35 + 0.65 * ((ord(c) * 2654435761) % 1000) / 1000.0
    return level * (0.5 - 0.5 * math.cos(2.0 * math.pi * (i - n)))


def say_seconds(text: str, rate: float = 5.5) -> float:
    return max(0.6, len([c for c in text if not c.isspace()]) / rate)
