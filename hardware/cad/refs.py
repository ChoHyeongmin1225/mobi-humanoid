"""참고 그림(refs/) 축척 맞추기와 모델 겹침(단계 1).

SPEC 4장처럼 정면도는 머리 폭을 refs_mm.head[0](175 mm)로 놓고 축척을 정한다. 측면도는 정면도에서 잰 키로,
위 그림은 머리 폭으로 맞춘다. 실루엣은 밝은 모눈 바탕 위의 어두운 픽셀이고, 그림 아래 글자는 뺀다.
"""
from __future__ import annotations

import numpy as np
from PIL import Image

from cad import ROOT

FILES = {"front": "hardware/refs/front.png", "side": "hardware/refs/left_side.png", "top": "hardware/refs/top.png"}
DARK = 90  # 실루엣으로 볼 밝기(0~255) 기준 — 그림 처리 설정
MIN_RUN = 3  # 한 줄에 이만큼 넘게 어두운 픽셀이 있어야 실루엣 줄로 본다
CAPTION_GAP = 15  # 실루엣과 아래 글자 사이 빈 줄 수 기준
HEAD_BAND = 0.22  # 정면도 맨 위에서 이 비율 안의 줄을 머리로 본다
LEG_BAND = (0.82, 0.92)  # 측면도에서 정강이~발목으로 보는 줄 범위(키 비율)
TOP_HEAD_BAND = 0.2  # 위 그림 맨 아래(앞)에서 이 비율 안의 줄을 머리로 본다
HEAD_FRONT_FRAC = 0.8  # 위 그림에서 머리 폭의 이 비율 넘게 남은 마지막 줄 = 머리 앞면


def load_rgb(view):
    return np.asarray(Image.open(ROOT / FILES[view]).convert("RGB"))


def robot_mask(rgb):
    """어두운 픽셀 실루엣(아래 글자 줄 제외)과 (맨 위 줄, 맨 아래 줄)."""
    m = rgb.astype(float).mean(axis=2) < DARK
    rows = np.where(m.sum(axis=1) > MIN_RUN)[0]
    gaps = np.where(np.diff(rows) > CAPTION_GAP)[0]
    bottom = rows[gaps[0]] if len(gaps) else rows.max()
    m[bottom + 1:] = False
    return m, int(rows.min()), int(bottom)


def _runs(row):
    """한 줄에서 MIN_RUN보다 길게 이어진 어두운 구간들 [(시작, 끝)] — 치수선(1~2 px)은 빠진다."""
    xs = np.where(row)[0]
    if not len(xs):
        return []
    cuts = np.where(np.diff(xs) > 1)[0]
    starts = np.concatenate([[xs[0]], xs[cuts + 1]])
    ends = np.concatenate([xs[cuts], [xs[-1]]])
    return [(int(a), int(b)) for a, b in zip(starts, ends) if b - a + 1 > MIN_RUN]


def _row_extent(m, rows):
    """줄 범위에서 긴 구간만 모은 가장 왼쪽·오른쪽 열."""
    lo, hi = None, None
    for k in range(rows.start, rows.stop):
        for a, b in _runs(m[k]):
            lo = a if lo is None else min(lo, a)
            hi = b if hi is None else max(hi, b)
    return lo, hi


def _row_width(m, k):
    r = _runs(m[k])
    return (r[-1][1] - r[0][0], r[0][0], r[-1][1]) if r else (0, None, None)


def _max_row_width(m, rows):
    """줄 하나 안에서 잰 폭의 최댓값(폭, 왼쪽, 오른쪽, 줄)."""
    return max((*_row_width(m, k), k) for k in rows)


def calibrate(P, height_mm=None) -> dict:
    """보기마다 {ppm, anchor_px, 잰 값}. anchor_px는 world 기준점이 놓일 픽셀."""
    head_w = P.refs_mm.head[0]
    out = {}
    rgb = load_rgb("front")
    m, top, bot = robot_mask(rgb)
    hb = top + int((bot - top) * HEAD_BAND)
    w, l, r, _ = _max_row_width(m, range(top, hb))
    ppm = w / head_w
    cx = (l + r) / 2
    full = _max_row_width(m, range(top, bot + 1))
    out["front"] = {"ppm": ppm, "anchor_px": (cx, bot), "height_mm": (bot - top) / ppm,
                    "max_width_mm": full[0] / ppm, "max_width_row_mm": (bot - full[3]) / ppm, "mask": m}
    h_mm = height_mm or out["front"]["height_mm"]
    rgb = load_rgb("side")
    m, top, bot = robot_mask(rgb)
    ppm_s = (bot - top) / h_mm
    r0, r1 = top + int((bot - top) * LEG_BAND[0]), top + int((bot - top) * LEG_BAND[1])
    centers = [np.where(m[k])[0].mean() for k in range(r0, r1) if m[k].any()]
    out["side"] = {"ppm": ppm_s, "anchor_px": (float(np.median(centers)), bot), "height_mm": h_mm, "mask": m}
    rgb = load_rgb("top")
    m, top, bot = robot_mask(rgb)
    # 머리 띠에서 구간이 하나뿐인 줄(손이 안 섞인 줄)만 머리로 본다
    hb = bot - int((bot - top) * TOP_HEAD_BAND)
    single = [(rr[0][1] - rr[0][0], rr[0][0], rr[0][1], k) for k in range(hb, bot + 1)
              if len(rr := _runs(m[k])) == 1]
    w, l, r, _ = max(single)
    ppm_t = w / head_w
    front_row = max(k for ww, _, _, k in single if ww >= HEAD_FRONT_FRAC * w)
    out["top"] = {"ppm": ppm_t, "anchor_px": ((l + r) / 2, front_row), "mask": m,
                  "max_width_mm": _max_row_width(m, range(top, bot + 1))[0] / ppm_t}
    return out


def overlay(ref_rgb, model_rgb, model_mask, ref_anchor, model_anchor, fade=0.5, alpha=0.55):
    """참고 그림 위에 모델을 기준점끼리 맞춰 반투명으로 겹친다(그림 크기 = 참고 그림)."""
    H, W = ref_rgb.shape[:2]
    base = ref_rgb.astype(float) * (1 - fade) + 255.0 * fade
    dx = int(round(ref_anchor[0] - model_anchor[0]))
    dy = int(round(ref_anchor[1] - model_anchor[1]))
    mh, mw = model_mask.shape
    ys, xs = slice(max(dy, 0), min(dy + mh, H)), slice(max(dx, 0), min(dx + mw, W))
    sy, sx = slice(ys.start - dy, ys.stop - dy), slice(xs.start - dx, xs.stop - dx)
    mm = model_mask[sy, sx]
    tint = model_rgb[sy, sx].astype(float) * np.array([0.55, 0.7, 1.0]) + np.array([0, 20, 60])
    region = base[ys, xs]
    region[mm] = region[mm] * (1 - alpha) + tint[mm] * alpha
    edge = mm & ~(np.roll(mm, 1, 0) & np.roll(mm, -1, 0) & np.roll(mm, 1, 1) & np.roll(mm, -1, 1))
    region[edge] = (214, 39, 40)
    base[ys, xs] = region
    return np.clip(base, 0, 255).astype(np.uint8)
